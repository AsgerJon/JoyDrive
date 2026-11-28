//! TCP game server: runs the physics and streams body poses to Godot
//!
//! Client to server (24 bytes, little endian):
//!   u8 cmd, u8 mode, i8 gear, u8 scene, f32 throttle, brake, steer,
//!   clutch, extra
//! Server to client: u32 length, u8 type (0 scene json, 1 frame), data
use simcore::car::*;
use simcore::joint::JKind;
use simcore::scenes::*;
use simcore::sim::*;
use simcore::*;
use std::io::{Read, Write};
use std::net::{TcpListener, TcpStream};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

#[derive(Clone, Copy, Default)]
struct Input {
  cmd: u8,
  mode: u8,
  gear: i8,
  scene: u8,
  throttle: f32,
  brake: f32,
  steer: f32,
  clutch: f32,
}

fn f3(v: V3) -> String {
  format!("[{:.5},{:.5},{:.5}]", v.x, v.y, v.z)
}
fn fq(q: Q) -> String {
  format!("[{:.6},{:.6},{:.6},{:.6}]", q.w, q.x, q.y, q.z)
}

fn shape_json(s: &Shape) -> String {
  match s.geo {
    Geo::Box(h) => format!(
      "{{\"t\":\"box\",\"s\":{},\"p\":{},\"q\":{}}}",
      f3(h * 2.0),
      f3(s.pos),
      fq(s.rot)
    ),
    Geo::Sphere(r) => {
      format!("{{\"t\":\"sph\",\"r\":{:.5},\"p\":{}}}", r, f3(s.pos))
    }
    Geo::Plane => "{\"t\":\"plane\"}".to_string(),
  }
}

fn cyl(r: f64, l: f64) -> String {
  format!("{{\"t\":\"cyl\",\"r\":{:.4},\"l\":{:.4}}}", r, l)
}
fn boxv(sx: f64, sy: f64, sz: f64) -> String {
  format!("{{\"t\":\"box\",\"s\":[{sx:.4},{sy:.4},{sz:.4}]}}")
}

fn body_entry(
  i: usize,
  b: &Body,
  vis: Vec<String>,
  col: [f64; 3],
) -> String {
  format!(
    "{{\"i\":{},\"name\":\"{}\",\"vis\":[{}],\"col\":[{:.3},{:.3},{:.3}]}}",
    i,
    b.name,
    vis.join(","),
    col[0],
    col[1],
    col[2]
  )
}

fn toy_color(name: &str, i: usize) -> [f64; 3] {
  match name {
    "jenga" => [0.76, 0.58, 0.34],
    "ball" => {
      if i % 2 == 0 {
        [0.62, 0.64, 0.68]
      } else {
        [0.2, 0.35, 0.8]
      }
    }
    "die" => [0.95, 0.94, 0.9],
    "cup" => [0.45, 0.28, 0.16],
    "ramp" => [0.35, 0.35, 0.4],
    "wreck" => [0.8, 0.2, 0.15],
    _ => [0.5, 0.55, 0.5],
  }
}

struct Toy {
  w: World,
  kind: u8,
  cup: usize,
  base: V3,
  t: f64,
  cup_t0: f64,
  rng: Rng,
  steps: usize,
}

impl Toy {
  fn new(kind: u8, seed: u64) -> Toy {
    let mut w = World::new();
    let mut rng = Rng(seed);
    ground(&mut w, 0.7);
    let mut cup_id = 0;
    let base = v3(0.0, 0.0, 0.16);
    let steps = match kind {
      1 => {
        w.margin = 0.004;
        w.substeps = 16;
        w.contact_hertz = 200.0;
        jenga(&mut w, 18, &mut rng);
        2
      }
      2 => {
        w.margin = 0.03;
        w.substeps = 16;
        w.contact_hertz = 120.0;
        balls(&mut w, 30, &mut rng);
        2
      }
      _ => {
        w.margin = 0.004;
        w.substeps = 12;
        w.contact_hertz = 200.0;
        cup_id = cup(&mut w, base);
        dice(&mut w, base, 5, &mut rng);
        4
      }
    };
    Toy {
      w,
      kind,
      cup: cup_id,
      base,
      t: 0.0,
      cup_t0: 0.0,
      rng,
      steps,
    }
  }

  fn dt(&self) -> f64 {
    1.0 / 120.0 / (self.steps as f64 / 2.0)
  }

  fn command(&mut self, cmd: u8) {
    match (self.kind, cmd) {
      (1, 2) => {
        let a = self.rng.range(-0.3, 0.3);
        let mut b =
          Body::solid_sphere("wreck", v3(-0.7, 0.05 * a, 0.18), 0.04, 0.6);
        b.vel = v3(3.2, 0.0, 1.0);
        self.w.add_body(b);
      }
      (3, 2) => {
        self.cup_t0 = self.t;
      }
      _ => {}
    }
  }

  fn step(&mut self) {
    let dt = self.dt();
    for _ in 0..self.steps {
      if self.kind == 3 {
        let (p, q) = cup_pose(self.t - self.cup_t0, self.base);
        kinematic_to(&mut self.w.bodies[self.cup], p, q, dt);
      }
      self.w.step(dt);
      self.t += dt;
    }
  }

  fn scene_json(&self) -> String {
    let mut bodies = Vec::new();
    for (i, b) in self.w.bodies.iter().enumerate() {
      let vis: Vec<String> = b.shapes.iter().map(shape_json).collect();
      bodies.push(body_entry(i, b, vis, toy_color(&b.name, i)));
    }
    format!(
      "{{\"kind\":\"toy\",\"id\":{},\"bodies\":[{}]}}",
      self.kind,
      bodies.join(",")
    )
  }
}

struct CarGame {
  sim: Sim,
}

impl CarGame {
  fn new(seed: u64) -> CarGame {
    CarGame {
      sim: Sim::new(seed, true),
    }
  }

  fn scene_json(&self) -> String {
    let sim = &self.sim;
    let w = &sim.w;
    let car = &sim.car;
    let t = &sim.track;
    let mut bodies = Vec::new();
    let steel = [0.55, 0.57, 0.6];
    let dark = [0.2, 0.2, 0.22];
    for (i, b) in w.bodies.iter().enumerate() {
      let n = b.name.as_str();
      let (vis, col): (Vec<String>, [f64; 3]) = if n == "ground" {
        (vec![], [0.3, 0.4, 0.3])
      } else if n == "chassis" {
        let mut v: Vec<String> =
          vec!["{\"t\":\"mesh\",\"name\":\"car_body\"}".into()];
        // welded brackets such as the shock towers
        for (_, r, p) in car.arm_pts.iter().filter(|(k, _, _)| *k == i) {
          v.push(format!(
            "{{\"t\":\"poly\",\"r\":{:.4},\"pts\":[{}]}}",
            r,
            p.iter().map(|q| f3(*q)).collect::<Vec<_>>().join(",")
          ));
        }
        (v, [0.7, 0.05, 0.05])
      } else if n.starts_with("strut_") {
        let mut v: Vec<String> = Vec::new();
        for (_, r, p) in car.arm_pts.iter().filter(|(k, _, _)| *k == i) {
          v.push(format!(
            "{{\"t\":\"poly\",\"r\":{:.4},\"pts\":[{}]}}",
            r,
            p.iter().map(|q| f3(*q)).collect::<Vec<_>>().join(",")
          ));
        }
        (v, [0.3, 0.3, 0.33])
      } else if n.starts_with("wheel_") {
        let front = n.ends_with("FL") || n.ends_with("FR");
        let mesh = if front { "wheel_front" } else { "wheel_rear" };
        // the brake disc turns with the wheel; its hat sits on the
        // inboard side, which is local -z on the left and +z on the right
        let rotor = if n.ends_with("FL") || n.ends_with("RL") {
          "rotor_L"
        } else {
          "rotor_R"
        };
        (
          vec![
            format!("{{\"t\":\"mesh\",\"name\":\"{}\"}}", mesh),
            format!("{{\"t\":\"mesh\",\"name\":\"{}\"}}", rotor),
          ],
          dark,
        )
      } else if n.starts_with("arm_lo_")
        || n.starts_with("arm_hi_")
        || n.starts_with("upright_")
      {
        // wishbones and knuckles are modelled in Blender, one mesh per
        // body, authored in the body's own frame
        (
          vec![format!("{{\"t\":\"mesh\",\"name\":\"{}\"}}", n)],
          [0.75, 0.75, 0.78],
        )
      } else if n == "flywheel" {
        (vec![cyl(0.14, 0.05)], [0.4, 0.4, 0.45])
      } else if n == "input" {
        (vec![cyl(0.03, 1.9)], steel)
      } else if n == "lay" || n == "main" {
        (vec![cyl(0.03, 0.28)], steel)
      } else if n.starts_with("gear") {
        let g: usize = n[4..].parse().unwrap_or(1);
        let r = 0.03 + 0.0012 * car.spec.tooth.free[g - 1];
        (vec![cyl(r, 0.018)], [0.8, 0.65, 0.2])
      } else if n == "carrier" {
        (vec![cyl(0.11, 0.05)], [0.45, 0.45, 0.5])
      } else if n.starts_with("side_") {
        (vec![cyl(0.05, 0.03)], [0.8, 0.65, 0.2])
      } else if n.starts_with("dpin") {
        (vec![cyl(0.025, 0.04)], [0.8, 0.65, 0.2])
      } else if n == "rack" {
        (vec![boxv(0.03, 0.5, 0.03)], steel)
      } else if n == "steering_wheel" {
        (vec![cyl(0.012, 0.25)], steel)
      } else if n.contains(".ball") {
        (
          vec![format!(
            "{{\"t\":\"sph\",\"r\":{:.5},\"p\":[0,0,0]}}",
            0.00635
          )],
          [0.85, 0.85, 0.9],
        )
      } else if n.ends_with(".cage") {
        (vec![], dark)
      } else {
        (vec![], dark)
      };
      bodies.push(body_entry(i, b, vis, col));
    }
    // dynamic links: springs, dampers, tie rods
    let mut links = Vec::new();
    for j in w.joints.iter() {
      if let JKind::Rod { la, lb, spring, .. } = &j.kind {
        let ty = match spring {
          Some((k, _)) if *k >= 2.0e5 => "rod",
          Some((k, _)) if *k > 0.0 => "spring",
          Some(_) => "damper",
          None => "rod",
        };
        links.push(format!(
          "{{\"a\":{},\"la\":{},\"b\":{},\"lb\":{},\"t\":\"{}\"}}",
          j.a,
          f3(*la),
          j.b,
          f3(*lb),
          ty
        ));
      }
    }
    // rear half-shafts: a plunging shaft from the final drive output to a
    // universal joint at each hub, drawn between the chassis and upright
    {
      let ch = &w.bodies[car.chassis];
      for (k, sy) in [(RL, 1.0), (RR, -1.0)] {
        let pa_c = v3(-1.30, sy * 0.12, 0.24 - 0.30);
        let pb_c = v3(-1.30, sy * 0.535, 0.405 - 0.30);
        let up = &w.bodies[car.upright[k]];
        let pb_u = up.local_point(ch.world_point(pb_c));
        for (ty, f) in [("shaft", 1.0), ("pot", 0.42)] {
          links.push(format!(
            "{{\"a\":{},\"la\":{},\"b\":{},\"lb\":{},\"t\":\"{}\",\"f\":{}}}",
            car.chassis,
            f3(pa_c),
            car.upright[k],
            f3(pb_u),
            ty,
            f
          ));
        }
      }
    }
    let step = 4;
    let pts3 = |v: &Vec<[f64; 2]>, zf: &dyn Fn(usize) -> f64| {
      v.iter()
        .enumerate()
        .step_by(step)
        .map(|(i, p)| format!("[{:.2},{:.2},{:.2}]", p[0], p[1], zf(i)))
        .collect::<Vec<_>>()
        .join(",")
    };
    let zc = |i: usize| t.terrain.height(t.c[i][0], t.c[i][1]);
    let zl = |i: usize| t.terrain.height(t.line[i][0], t.line[i][1]);
    // coarse ground mesh for the renderer, heights in decimetres
    let (gx0, gy0, gs) = {
      let (mut x0, mut y0, mut x1, mut y1) =
        (1e9f64, 1e9f64, -1e9f64, -1e9f64);
      for p in &t.c {
        x0 = x0.min(p[0]);
        y0 = y0.min(p[1]);
        x1 = x1.max(p[0]);
        y1 = y1.max(p[1]);
      }
      let _ = (x1, y1);
      (x0 - 250.0, y0 - 250.0, 20.0)
    };
    let (mut xmax, mut ymax) = (-1e9f64, -1e9f64);
    for p in &t.c {
      xmax = xmax.max(p[0]);
      ymax = ymax.max(p[1]);
    }
    let gnx = ((xmax + 250.0 - gx0) / gs) as usize + 1;
    let gny = ((ymax + 250.0 - gy0) / gs) as usize + 1;
    let mut gh = Vec::with_capacity(gnx * gny);
    for j in 0..gny {
      for i in 0..gnx {
        let h = t.terrain.height(gx0 + i as f64 * gs, gy0 + j as f64 * gs);
        gh.push(format!("{}", (h * 10.0).round() as i64));
      }
    }
    let balls: Vec<String> = w
      .bodies
      .iter()
      .enumerate()
      .filter(|(_, b)| b.name.contains(".ball") || b.name.ends_with(".cage"))
      .map(|(i, _)| i.to_string())
      .collect();
    format!(
      "{{\"kind\":\"car\",\"bodies\":[{}],\"links\":[{}],\"track\":{{\"width\":{},\"centre\":[{}],\"line\":[{}]}},\"terrain\":{{\"x0\":{},\"y0\":{},\"step\":{},\"nx\":{},\"ny\":{},\"h\":[{}]}},\"car\":{{\"chassis\":{},\"steer_body\":{},\"wheels\":[{},{},{},{}],\"hub_parts\":[{}]}}}}",
      bodies.join(","),
      links.join(","),
      t.width,
      pts3(&t.c, &zc),
      pts3(&t.line, &zl),
      gx0,
      gy0,
      gs,
      gnx,
      gny,
      gh.join(","),
      car.chassis,
      car.steer_body,
      car.wheel[0],
      car.wheel[1],
      car.wheel[2],
      car.wheel[3],
      balls.join(",")
    )
  }

  fn step(&mut self, inp: &Input) {
    let sim = &mut self.sim;
    sim.mode = match inp.mode {
      0 => Mode::Auto,
      1 => Mode::Assist,
      _ => Mode::Manual,
    };
    let ctl = Controls {
      throttle: inp.throttle as f64,
      brake: inp.brake as f64,
      steer: inp.steer as f64,
      clutch: inp.clutch as f64,
      gear: inp.gear as i32,
    };
    for _ in 0..2 {
      sim.step(ctl);
    }
  }
}

enum Game {
  Car(Box<CarGame>),
  Toy(Box<Toy>),
}

impl Game {
  fn make(scene: u8) -> Game {
    if scene == 0 {
      Game::Car(Box::new(CarGame::new(
        std::time::SystemTime::now()
          .duration_since(std::time::UNIX_EPOCH)
          .map(|d| d.as_nanos() as u64)
          .unwrap_or(5),
      )))
    } else {
      Game::Toy(Box::new(Toy::new(scene, 11)))
    }
  }
  fn bodies(&self) -> &[Body] {
    match self {
      Game::Car(c) => &c.sim.w.bodies,
      Game::Toy(t) => &t.w.bodies,
    }
  }
  fn scene_json(&self) -> String {
    match self {
      Game::Car(c) => c.scene_json(),
      Game::Toy(t) => t.scene_json(),
    }
  }
  fn time(&self) -> f64 {
    match self {
      Game::Car(c) => c.sim.w.time,
      Game::Toy(t) => t.t,
    }
  }
}

fn put_f32(v: &mut Vec<u8>, x: f32) {
  v.extend_from_slice(&x.to_le_bytes());
}

fn frame_bytes(g: &mut Game, timescale: f64, inp: &Input) -> Vec<u8> {
  let mut out = vec![1u8];
  out.extend_from_slice(&g.time().to_le_bytes());
  let bs = g.bodies();
  out.extend_from_slice(&(bs.len() as u32).to_le_bytes());
  for b in bs {
    out.push(b.active as u8);
    for x in [
      b.pos.x, b.pos.y, b.pos.z, b.rot.w, b.rot.x, b.rot.y, b.rot.z,
    ] {
      put_f32(&mut out, x as f32);
    }
  }
  let mut tel = [0.0f32; 24];
  tel[14] = timescale as f32;
  if let Game::Car(c) = g {
    let sim = &mut c.sim;
    let st = sim.state;
    tel[0] = st.speed as f32;
    tel[1] = st.rpm as f32;
    tel[2] = st.gear as f32;
    tel[3] = sim.car.ctl.throttle as f32;
    tel[4] = sim.car.ctl.brake as f32;
    tel[5] = sim.car.ctl.steer as f32;
    tel[6] = sim.car.ctl.clutch as f32;
    tel[7] = inp.mode as f32;
    tel[8] = if sim.car.lod == Lod::Balls { 0.0 } else { 1.0 };
    tel[9] = sim.driver.lap as f32;
    tel[10] = sim.driver.lap_time as f32;
    tel[11] = sim.driver.last_lap as f32;
    tel[12] = if sim.driver.best_lap > 1e6 {
      0.0
    } else {
      sim.driver.best_lap as f32
    };
    tel[13] = sim.driver.cross_track as f32;
    tel[15] = st.road_steer as f32;
    let sj = sim.car.servo_j;
    if let JKind::Hinge(h) = &sim.w.joints[sj].kind {
      tel[16] = h.angle as f32;
    }
    tel[17] = match sim.driver.shifter.phase {
      simcore::driver::Phase::Standing => 0.0,
      simcore::driver::Phase::Launch => 1.0,
      simcore::driver::Phase::Drive => 2.0,
      simcore::driver::Phase::Shift => 3.0,
    };
  }
  for x in tel {
    put_f32(&mut out, x);
  }
  out
}

fn send(s: &mut TcpStream, payload: &[u8]) -> std::io::Result<()> {
  s.write_all(&(payload.len() as u32).to_le_bytes())?;
  s.write_all(payload)
}

fn reader(mut s: TcpStream, shared: Arc<Mutex<(Input, u8)>>) {
  let mut buf = [0u8; 24];
  while s.read_exact(&mut buf).is_ok() {
    let f = |o: usize| f32::from_le_bytes(buf[o..o + 4].try_into().unwrap());
    let mut g = shared.lock().unwrap();
    let pending = g.0.cmd;
    g.0 = Input {
      cmd: if buf[0] != 0 { buf[0] } else { pending },
      mode: buf[1],
      gear: buf[2] as i8,
      scene: buf[3],
      throttle: f(4),
      brake: f(8),
      steer: f(12),
      clutch: f(16),
    };
    g.1 = 1;
  }
}

fn main() {
  let port = std::env::args().nth(1).unwrap_or("7878".into());
  let first: u8 = std::env::args()
    .nth(2)
    .map(|s| s.parse().unwrap())
    .unwrap_or(0);
  let listener = TcpListener::bind(format!("127.0.0.1:{port}")).unwrap();
  println!("serving on 127.0.0.1:{port}, first scene {first}");
  for conn in listener.incoming() {
    let mut s = match conn {
      Ok(s) => s,
      Err(_) => continue,
    };
    s.set_nodelay(true).ok();
    let shared = Arc::new(Mutex::new((
      Input {
        mode: 1,
        ..Input::default()
      },
      0u8,
    )));
    let rs = s.try_clone().unwrap();
    let sh = shared.clone();
    std::thread::spawn(move || reader(rs, sh));
    println!("client connected");
    let mut scene = first;
    let mut game = Game::make(scene);
    let mut ts = 1.0;
    'session: loop {
      let mut js = vec![0u8];
      js.extend_from_slice(game.scene_json().as_bytes());
      if send(&mut s, &js).is_err() {
        break;
      }
      loop {
        let t0 = Instant::now();
        let inp = {
          let mut g = shared.lock().unwrap();
          let i = g.0;
          g.0.cmd = 0;
          i
        };
        if inp.scene != scene && shared.lock().unwrap().1 == 1 {
          scene = inp.scene;
          game = Game::make(scene);
          continue 'session;
        }
        if inp.cmd == 1 {
          game = Game::make(scene);
          continue 'session;
        }
        match &mut game {
          Game::Car(c) => c.step(&inp),
          Game::Toy(t) => {
            if inp.cmd != 0 {
              t.command(inp.cmd);
            }
            t.step();
          }
        }
        let fb = frame_bytes(&mut game, ts, &inp);
        if send(&mut s, &fb).is_err() {
          println!("client left");
          break 'session;
        }
        let spent = t0.elapsed().as_secs_f64();
        let frame = 1.0 / 60.0;
        if spent < frame {
          std::thread::sleep(Duration::from_secs_f64(frame - spent));
          ts = 1.0;
        } else {
          ts = frame / spent;
        }
      }
    }
  }
}
