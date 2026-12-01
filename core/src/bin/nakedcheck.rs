//! Checks of the new car (core/src/naked.rs): that its weight is the one
//! mass.json gives, that it stands as it is drawn, that it steers, starts,
//! stops and gets round the ring. Run with "handling" to corner and brake
//! it hard too, and with "lap" to drive the lap
use std::sync::Arc;

use simcore::car::*;
use simcore::driver::Phase;
use simcore::naked::{self, Files, Weight, CORNERS};
use simcore::scenes::ground;
use simcore::sim::*;
use simcore::terrain::Terrain;
use simcore::tire::*;
use simcore::*;

/// Counts the checks that fail
struct Report {
  failed: usize,
}

impl Report {
  fn check(&mut self, name: &str, ok: bool, what: String) {
    let mark = if ok { "ok  " } else { "FAIL" };
    println!("{mark} {name}: {what}");
    if !ok {
      self.failed += 1;
    }
  }
}

/// Every body of the car as a weight in the car's axes
fn weights(w: &World, car: &Car) -> Vec<Weight> {
  let at = &w.bodies[car.chassis];
  let back = at.rot.conj();
  w.bodies
    .iter()
    .skip(1)
    .map(|b| {
      let turn = back.mul(b.rot).to_m3();
      Weight {
        m: b.mass,
        c: back.rot(b.pos),
        i: turn.mul_m(&b.tensor()).mul_m(&turn.transpose()),
      }
    })
    .collect()
}

fn flat() -> (World, Car) {
  let mut w = World::new();
  ground(&mut w, 0.8);
  w.bodies[0].shapes.clear();
  let surf: Surface = Arc::new(|_, _| 1.0);
  let car = naked::build(
    &mut w,
    V3::ZERO,
    0.0,
    surf,
    Arc::new(Terrain::flat()),
    naked::spec(),
  );
  w.substeps = 32;
  w.contact_hertz = 60.0;
  w.contact_zeta = 10.0;
  w.joint_hertz = 1000.0;
  w.joint_zeta = 2.0;
  (w, car)
}

const DT: f64 = 1.0 / 120.0;

fn run(w: &mut World, car: &mut Car, ctl: Controls, seconds: f64) {
  for _ in 0..(seconds / DT).round() as usize {
    car.apply(w, ctl, DT);
    w.step(DT);
  }
}

fn held() -> Controls {
  Controls {
    clutch: 1.0,
    brake: 1.0,
    ..Controls::default()
  }
}

fn weight_check(r: &mut Report) {
  let files = Files::read();
  let (w, car) = flat();
  let got = Weight::sum(&weights(&w, &car));
  let want = files.weight("empty_with_occupants");
  r.check(
    "mass",
    (got.m - want.m).abs() < 0.02,
    format!("{:.3} kg, table {:.3}", got.m, want.m),
  );
  let off = (got.c - want.c).len();
  r.check(
    "centre of mass",
    off < 0.001,
    format!(
      "({:.4}, {:.4}, {:.4}), {:.2} mm from the table",
      got.c.x,
      got.c.y,
      got.c.z,
      1000.0 * off
    ),
  );
  let mut worst = 0.0f64;
  for i in 0..3 {
    for j in 0..3 {
      worst = worst.max((got.i.r[i][j] - want.i.r[i][j]).abs());
    }
  }
  r.check(
    "inertia",
    worst < 0.1,
    format!(
      "diagonal ({:.2}, {:.2}, {:.2}), xz {:.2}; worst difference {:.3}",
      got.i.r[0][0], got.i.r[1][1], got.i.r[2][2], got.i.r[0][2], worst
    ),
  );
  // the corners of mass.json, built again from the rig's parts
  for name in CORNERS {
    let (mine, table) = (files.lump(name), files.unsprung(name));
    let mut worst = 0.0f64;
    for i in 0..3 {
      for j in 0..3 {
        worst = worst.max((mine.i.r[i][j] - table.i.r[i][j]).abs());
      }
    }
    r.check(
      &format!("{name} corner from its parts"),
      (mine.m - table.m).abs() < 0.02
        && (mine.c - table.c).len() < 0.001
        && worst < 0.01,
      format!("{:.2} kg, table {:.2}", mine.m, table.m),
    );
  }
  let all: Vec<Weight> = files
    .glb
    .mesh_nodes()
    .iter()
    .map(|n| files.part(n))
    .collect();
  println!(
    "     the rig's parts add to {:.2} kg, mass.json's car with both aboard \
     is {:.2}",
    Weight::sum(&all).m,
    want.m
  );
  // the rig gives each part's weight to 10 g: what that rounding can
  // leave of a sum is three times its spread over so many parts
  let rounding = 3.0 * 0.01 / 12f64.sqrt() * (all.len() as f64).sqrt();
  r.check(
    "the parts add up",
    (Weight::sum(&all).m - want.m).abs() < rounding,
    format!(
      "{:+.3} kg from the table; {} parts each rounded to 10 g may differ \
       by {rounding:.3}",
      Weight::sum(&all).m - want.m,
      all.len()
    ),
  );
  // the two figures, each from its own parts
  for who in ["driver", "passenger"] {
    let drawn: Vec<Weight> = files
      .glb
      .mesh_nodes()
      .iter()
      .filter(|n| n.starts_with(who))
      .map(|n| files.part(n))
      .collect();
    let (mine, table) = (Weight::sum(&drawn), files.occupant(who));
    r.check(
      &format!("the {who}'s weight"),
      (mine.m - table.m).abs() < 0.05 && (mine.c - table.c).len() < 0.002,
      format!(
        "{:.1} kg in {} parts, table {:.1}",
        mine.m,
        drawn.len(),
        table.m
      ),
    );
  }
  // the springs as drawn against the design section, and this core's
  // linkage against the designer's
  for (k, end) in [(0, "front"), (2, "rear")] {
    let name = CORNERS[k];
    let said = |key: &str| files.design(&["springs", end, key]).num();
    let node = format!("spring_{name}");
    let a = files.at(&node, "pivot");
    let u = (files.at(&node, "aims_at") - a).norm();
    let (mut least, mut most) = (f64::MAX, 0.0f64);
    for p in files.all(&node).into_iter().flatten() {
      let d = p - a;
      let out = (d - u * d.dot(u)).len();
      least = least.min(out);
      most = most.max(out);
    }
    let (wire, mean) = (most - least, most + least);
    r.check(
      &format!("{name} coil as drawn"),
      (wire - said("wire_dia")).abs() < 0.0003
        && (mean - said("mean_dia")).abs() < 0.001,
      format!(
        "wire {:.1} mm, mean coil {:.1} mm",
        1000.0 * wire,
        1000.0 * mean
      ),
    );
    let unit = naked::unit(&files, k);
    let at_wheel = unit.rate * unit.ratio * unit.ratio;
    let ride =
      (at_wheel / said("corner_sprung_mass")).sqrt() / std::f64::consts::TAU;
    r.check(
      &format!("{name} linkage"),
      (unit.ratio - said("motion_ratio_at_rest")).abs() < 0.01
        && (ride - said("ride_hz")).abs() < 0.04,
      format!(
        "motion ratio {:.3}, designer {:.3}; ride {:.2} Hz, designer {:.2}",
        unit.ratio,
        said("motion_ratio_at_rest"),
        ride,
        said("ride_hz")
      ),
    );
    println!(
      "     {name}: spring {:.1} kN/m, dampers {:.0} in and {:.0} out \
       N s/m, stops at {:+.0} and {:+.0} mm of damper",
      unit.rate / 1000.0,
      unit.bump,
      unit.rebound,
      1000.0 * (unit.shortest - unit.drawn),
      1000.0 * (unit.longest - unit.drawn)
    );
  }
}

/// What turns the car as the game has it, with both aboard and no fuel,
/// into the car under the load its springs are designed for: a weight,
/// which may be less than nothing, and where it acts
fn design_load(files: &Files) -> (f64, V3) {
  let have = Weight::sum(&[
    files.weight("sprung_empty"),
    files.occupant("driver"),
    files.occupant("passenger"),
  ]);
  let (want, centre) = naked::design_sprung(files);
  let more = want - have.m;
  assert!(more.abs() > 1.0, "the two loads are too close to place one");
  (more, (centre * want - have.c * have.m) * (1.0 / more))
}

/// Settle on flat ground. Under the load the springs are designed for (the
/// driver and half the fuel, made up from the game's car by a weight's pull
/// alone) it must stand as drawn; how the game's car stands is printed
fn stance_check(r: &mut Report, laden: bool) {
  let files = Files::read();
  let (mut w, mut car) = flat();
  let own = naked::chassis_weight(&files).c;
  let start = w.bodies[car.chassis].pos;
  let (more, load_at) = design_load(&files);
  for _ in 0..(6.0 / DT) as usize {
    car.apply(&mut w, held(), DT);
    if laden {
      let ch = &mut w.bodies[car.chassis];
      let arm = ch.rot.rot(load_at - own);
      let pull = v3(0.0, 0.0, -9.81 * more);
      ch.force += pull;
      ch.torque += arm.cross(pull);
    }
    w.step(DT);
  }
  let ch = w.bodies[car.chassis].clone();
  let sink = ch.pos.z - start.z;
  let up = ch.rot.rot(V3::X);
  let left = ch.rot.rot(V3::Y);
  let pitch = up.z.asin().to_degrees();
  let roll = left.z.asin().to_degrees();
  let how = if laden {
    "design load"
  } else {
    "as in the game"
  };
  r.check(
    &format!("at rest, {how}"),
    ch.vel.len() < 0.01 && ch.ang.len() < 0.01,
    format!(
      "speed {:.4} m/s, turning {:.4} rad/s",
      ch.vel.len(),
      ch.ang.len()
    ),
  );
  let stance = format!(
    "body at its centre of mass {:+.1} mm from as drawn, nose {:+.3} deg, \
     left side {:+.3} deg",
    1000.0 * sink,
    pitch,
    roll
  );
  if laden {
    r.check(
      "ride height as drawn under the design load",
      sink.abs() < 0.004 && pitch.abs() < 0.25 && roll.abs() < 0.15,
      stance,
    );
  } else {
    println!("     as in the game: {stance}");
  }
  let mut total = 0.0;
  for k in 0..4 {
    let hub = w.bodies[car.wheel[k]].pos;
    let drawn = files.at(&format!("wheel_{}", CORNERS[k]), "pivot");
    let fz = w.element::<Tire>(car.tire_el[k]).fz;
    total += fz;
    println!(
      "     {}: hub {:+.1} mm from as drawn, tyre load {:.0} N",
      CORNERS[k],
      1000.0 * (hub.z - drawn.z),
      fz
    );
    if laden {
      r.check(
        &format!("{} hub height", CORNERS[k]),
        (hub.z - drawn.z).abs() < 0.002,
        format!("{:.4} m, drawn {:.4}", hub.z, drawn.z),
      );
    }
  }
  let mass =
    files.weight("empty_with_occupants").m + if laden { more } else { 0.0 };
  r.check(
    &format!("tyres carry the weight, {how}"),
    (total - mass * 9.81).abs() < 0.01 * mass * 9.81,
    format!("{total:.0} N of {:.0}", mass * 9.81),
  );
}

/// With the chassis held, lift one front wheel: the anti-roll bar must twist
/// as much for each metre as its designer has it
fn bar_check(r: &mut Report) {
  let files = Files::read();
  let (mut w, mut car) = flat();
  for b in w.bodies.iter_mut().skip(1) {
    b.pos.z += 5.0;
  }
  w.bodies[car.chassis].set_mass(0.0, V3::ZERO);
  let bar = car.bar.expect("the new car has an anti-roll bar");
  let (chassis, wheels) = (car.chassis, car.wheel);
  let read = move |w: &World| {
    let held = w.bodies[chassis].rot.conj();
    let turn = |i: usize| {
      let q = held.mul(w.bodies[i].rot);
      wrap_pi(2.0 * q.y.atan2(q.w))
    };
    (
      turn(bar[0]) - turn(bar[1]),
      w.bodies[wheels[0]].pos.z - w.bodies[wheels[1]].pos.z,
    )
  };
  // the push that holds a front wheel about where it is drawn: its
  // spring's force at the wheel, and its own weight
  let unit = naked::unit(&files, 0);
  let level =
    unit.rate * unit.squeeze * unit.ratio + files.unsprung("FL").m * 9.81;
  let mut seen = Vec::new();
  for push in [level - 350.0, level + 350.0] {
    for _ in 0..480 {
      w.bodies[car.upright[0]].force += v3(0.0, 0.0, push);
      w.bodies[car.upright[1]].force += v3(0.0, 0.0, level);
      car.apply(&mut w, held(), DT);
      w.bodies[car.chassis].force = V3::ZERO;
      w.bodies[car.chassis].torque = V3::ZERO;
      w.step(DT);
    }
    seen.push(read(&w));
  }
  let rise = seen[1].1 - seen[0].1;
  let per_metre = (seen[1].0 - seen[0].0) / rise;
  let said = files
    .design(&[
      "roll",
      "front_anti_roll_bar",
      "twist_per_wheel_rise_rad_per_m",
    ])
    .num();
  r.check(
    "anti-roll bar",
    rise > 0.01 && (per_metre.abs() - said).abs() < 0.1 * said,
    format!(
      "twists {:.2} rad for each metre one wheel rises over the other \
       (designer {said:.2}), over {:.0} mm about ride height; {:.0} N m/rad",
      per_metre,
      1000.0 * rise,
      naked::bar_rate(&files)
    ),
  );
}

/// Twist the standing car with a pure roll moment: the roll its springs and
/// bar allow must be what its designer has
fn roll_check(r: &mut Report) {
  let files = Files::read();
  let at = |keys: &[&str]| files.design(keys).num();
  let said = at(&["roll", "springs_front_N_m_per_rad"])
    + at(&["roll", "springs_rear_N_m_per_rad"])
    + at(&["roll", "front_anti_roll_bar", "roll_stiffness_N_m_per_rad"]);
  const MOMENT: f64 = 600.0;
  let mut got = [0.0; 2];
  for (n, way) in [-1.0, 1.0].into_iter().enumerate() {
    let (mut w, mut car) = flat();
    let free = Controls {
      clutch: 1.0,
      ..Controls::default()
    };
    for _ in 0..(8.0 / DT) as usize {
      car.apply(&mut w, free, DT);
      w.bodies[car.chassis].torque += v3(way * MOMENT, 0.0, 0.0);
      w.step(DT);
    }
    let hubs: Vec<V3> = (0..4).map(|k| w.bodies[car.wheel[k]].pos).collect();
    let tilt = |a: V3, b: V3| ((a.z - b.z) / (a - b).len()).asin();
    let axles = 0.5 * (tilt(hubs[0], hubs[1]) + tilt(hubs[2], hubs[3]));
    got[n] = w.bodies[car.chassis].rot.rot(V3::Y).z.asin() - axles;
  }
  let stiffness = 2.0 * MOMENT / (got[1] - got[0]).abs();
  r.check(
    "roll stiffness",
    (stiffness - said).abs() < 0.08 * said,
    format!("{stiffness:.0} N m/rad on springs and bar, designer {said:.0}"),
  );
}

/// With the chassis held, push the wheels up and pull them down hard: the
/// stops must hold them near the travel the designer gave
fn travel_check(r: &mut Report) {
  let files = Files::read();
  for (push, way) in [(6000.0, 1.0), (-2000.0, -1.0)] {
    let (mut w, mut car) = flat();
    for b in w.bodies.iter_mut().skip(1) {
      b.pos.z += 5.0;
    }
    w.bodies[car.chassis].set_mass(0.0, V3::ZERO);
    for _ in 0..360 {
      for k in 0..4 {
        w.bodies[car.upright[k]].force += v3(0.0, 0.0, push);
      }
      car.apply(&mut w, held(), DT);
      w.bodies[car.chassis].force = V3::ZERO;
      w.bodies[car.chassis].torque = V3::ZERO;
      w.step(DT);
    }
    let mut rises = [0.0; 4];
    for k in 0..4 {
      let drawn = files.at(&format!("wheel_{}", CORNERS[k]), "pivot");
      let hub = w.bodies[car.wheel[k]].pos;
      let base = w.bodies[car.chassis].pos - naked::chassis_weight(&files).c;
      rises[k] = hub.z - base.z - drawn.z;
    }
    // where the designer's travel ends, bump or droop
    let end = if way > 0.0 { 1 } else { 0 };
    let travel = files
      .design(&["springs", "front", "wheel_travel_stops"])
      .arr()[end]
      .num()
      .abs();
    let ok = rises.iter().all(|x| {
      let past = way * x - travel;
      past > -0.0025 && past < 0.0015
    });
    let mm: Vec<String> = rises
      .iter()
      .map(|x| format!("{:+.0}", 1000.0 * x))
      .collect();
    r.check(
      if way > 0.0 {
        "bump stops"
      } else {
        "droop stops"
      },
      ok,
      format!("hubs at {} mm", mm.join(", ")),
    );
  }
}

/// Turn the wheel to full lock at a walk and see which way it goes
fn steering_check(r: &mut Report) {
  let (mut w, mut car) = flat();
  run(&mut w, &mut car, held(), 2.0);
  let rack0 = w.bodies[car.chassis].local_point(w.bodies[car.rack].pos);
  for (steer, name) in [(1.0, "left"), (-1.0, "right")] {
    let ctl = Controls { steer, ..held() };
    run(&mut w, &mut car, ctl, 3.0);
    let travel =
      w.bodies[car.chassis].local_point(w.bodies[car.rack].pos) - rack0;
    let road = car.steer_angle(&w).to_degrees();
    r.check(
      &format!("full lock {name}"),
      road * steer > 15.0,
      format!(
        "front left wheel {:+.1} deg, rack {:+.1} mm",
        road,
        1000.0 * travel.y
      ),
    );
  }
}

/// A standing start with the driver working clutch and gears, then a stop
fn launch_check(r: &mut Report) {
  let (mut w, mut car) = flat();
  run(&mut w, &mut car, held(), 2.0);
  let mut driver = simcore::driver::Driver::new(7, car.spec.clone());
  let mut t = 0.0;
  let mut to_100 = None;
  let (mut top_roll, mut low) = (0.0f64, f64::MAX);
  while t < 12.0 {
    let st = car.state(&mut w);
    let go = Controls {
      throttle: 1.0,
      ..Controls::default()
    };
    let c = driver.assist(&st, go, DT);
    car.apply(&mut w, c, DT);
    w.step(DT);
    t += DT;
    if to_100.is_none() && st.speed > 100.0 / 3.6 {
      to_100 = Some(t);
    }
    let ch = &w.bodies[car.chassis];
    top_roll = top_roll.max(ch.rot.rot(V3::Y).z.abs());
    low = low.min(ch.pos.z);
  }
  let st = car.state(&mut w);
  let off = w.bodies[car.chassis].pos.y;
  r.check(
    "launch",
    // 860 kg with both aboard and 87 kW: about 8 s at best, and two gear
    // changes through the synchromesh on the way
    to_100.is_some_and(|t| t < 10.0) && off.abs() < 15.0,
    format!(
      "0 to 100 km/h in {} s, {:.0} km/h and gear {} after 12 s, {:+.1} m \
       off line",
      to_100.map_or("never".into(), |t| format!("{t:.1}")),
      st.speed * 3.6,
      st.gear,
      off
    ),
  );
  let x0 = w.bodies[car.chassis].pos.x;
  let v0 = st.speed;
  let mut t = 0.0;
  while t < 15.0 {
    let st = car.state(&mut w);
    if st.speed < 0.5 {
      break;
    }
    let stop = Controls {
      brake: 0.6,
      ..Controls::default()
    };
    let c = driver.assist(&st, stop, DT);
    car.apply(&mut w, c, DT);
    w.step(DT);
    t += DT;
  }
  let dist = w.bodies[car.chassis].pos.x - x0;
  let g = v0 * v0 / (2.0 * dist.max(1.0)) / 9.81;
  let _ = Phase::Standing;
  r.check(
    "braking",
    t < 14.0 && g > 0.5,
    format!("from {:.0} km/h in {:.0} m, {:.2} g", v0 * 3.6, dist, g),
  );
}

/// What a steady corner looked like
#[derive(Clone, Copy, Debug)]
struct Corner {
  /// Sideways acceleration, in g
  g: f64,
  /// Lean of the body against the line through the wheel hubs, degrees,
  /// and against the road
  roll: f64,
  lean: f64,
  /// Mean slip angle of each axle's tyres, degrees
  front: f64,
  rear: f64,
  speed: f64,
  /// Sideways push of the tyres over the load on them
  grip: f64,
  /// The starting handle's swing, radians, + to the outside of the corner
  crank: f64,
}

/// Hold a speed on flat ground and wind the wheel on slowly until the car
/// will corner no harder, or slides round
fn wind_on(kmh: f64, side: f64) -> (Vec<Corner>, bool) {
  let (mut w, mut car) = flat();
  run(&mut w, &mut car, held(), 2.0);
  let mut driver = simcore::driver::Driver::new(7, car.spec.clone());
  let want = kmh / 3.6;
  let mut out: Vec<Corner> = Vec::new();
  let (mut t, mut steer, mut best, mut since) =
    (0.0f64, 0.0f64, 0.0f64, 0.0);
  let mut sum = [0.0f64; 8];
  let mut n = 0;
  let mut course: Option<f64> = None;
  let mut spun = false;
  // up to speed first, then the wheel
  let mut settled = None;
  while t < 90.0 {
    let st = car.state(&mut w);
    if settled.is_none() && st.speed > want - 0.5 {
      settled = Some(t + 2.0);
    }
    if settled.is_some_and(|s| t > s) {
      steer += side * 0.006 * DT;
    }
    let throttle = clamp((want - st.speed) * 0.4 + 0.25, 0.0, 1.0);
    let ask = Controls {
      throttle,
      steer,
      ..Controls::default()
    };
    let c = driver.assist(&st, ask, DT);
    car.apply(&mut w, c, DT);
    w.step(DT);
    t += DT;
    if !settled.is_some_and(|s| t > s) {
      continue;
    }
    let ch = w.bodies[car.chassis].clone();
    let v = ch.vel.x.hypot(ch.vel.y);
    // the turn of the path, not of the nose, which turns faster in a slide
    let now_going = ch.vel.y.atan2(ch.vel.x);
    let Some(was) = course.replace(now_going) else {
      continue;
    };
    let g = side * v * wrap_pi(now_going - was) / DT / 9.81;
    // what the tyres push across the path, against the whole weight
    let across_path = v3(-now_going.sin(), now_going.cos(), 0.0);
    let hubs: Vec<V3> = (0..4).map(|k| w.bodies[car.wheel[k]].pos).collect();
    let tilt = |a: V3, b: V3| ((a.z - b.z) / (a - b).len()).asin();
    let axles = 0.5 * (tilt(hubs[0], hubs[1]) + tilt(hubs[2], hubs[3]));
    let lean = ch.rot.rot(V3::Y).z.asin();
    let mut slip = [0.0f64; 2];
    let (mut pushed, mut weight) = (0.0, 0.0);
    for k in 0..4 {
      let tyre = w.element::<Tire>(car.tire_el[k]);
      let (fx, fy, fz) = (tyre.fx, tyre.fy, tyre.fz);
      let wheel = w.bodies[car.wheel[k]].clone();
      let axle = wheel.rot.rot(V3::Z);
      let ahead = axle.cross(V3::Z).norm();
      // the tyre's own axes: ahead, and to its left on the flat
      let leftward = V3::Z.cross(ahead);
      pushed += (ahead * fx + leftward * fy).dot(across_path) * side;
      weight += fz;
      let along = wheel.vel.dot(ahead);
      let across = wheel.vel.dot(V3::Z.cross(ahead));
      slip[k / 2] += 0.5 * (across / along.abs().max(1.0)).atan().abs();
    }
    let now = [
      g,
      (side * (lean - axles)).to_degrees(),
      (side * lean).to_degrees(),
      slip[0].to_degrees(),
      slip[1].to_degrees(),
      v * 3.6,
      pushed / weight,
      // against the road, as the pendulum hangs; outward is positive
      -side * (swung(&w, &car) + lean),
    ];
    for (s, x) in sum.iter_mut().zip(now) {
      *s += x;
    }
    n += 1;
    if n == 60 {
      let m = sum.map(|s| s / 60.0);
      out.push(Corner {
        g: m[0],
        roll: m[1],
        lean: m[2],
        front: m[3],
        rear: m[4],
        speed: m[5],
        grip: m[6],
        crank: m[7],
      });
      sum = [0.0; 8];
      n = 0;
    }
    // slid round: far sideways at the back
    let nose = ch.rot.rot(V3::X);
    let heading = nose.y.atan2(nose.x);
    let going = ch.vel.y.atan2(ch.vel.x);
    if wrap_pi(heading - going).abs() > 0.45 {
      spun = true;
      break;
    }
    let held_g = out.last().map_or(0.0, |c| c.g);
    if held_g > best + 0.005 {
      best = held_g;
      since = t;
    } else if best > 0.2 && t - since > 6.0 {
      break;
    }
  }
  (out, spun)
}

/// The slope of the line through the origin's neighbourhood best fitting
/// the points: least squares with an intercept
fn slope(points: &[(f64, f64)]) -> f64 {
  let n = points.len() as f64;
  let mx = points.iter().map(|p| p.0).sum::<f64>() / n;
  let my = points.iter().map(|p| p.1).sum::<f64>() / n;
  let top: f64 = points.iter().map(|p| (p.0 - mx) * (p.1 - my)).sum();
  let under: f64 = points.iter().map(|p| (p.0 - mx).powi(2)).sum();
  top / under
}

fn cornering_check(r: &mut Report) {
  let files = Files::read();
  let said = files.design(&["roll", "gradient_deg_per_g"]).num();
  // the designer's figure for roll in a corner counts the body's weight
  // alone: here the wheels and carriers are flung out too, which rolls the
  // body further, so it is only printed beside it
  println!("     designer: {said:.2} deg of roll for each g");
  {
    let mut limits = [0.0; 2];
    let how = "both aboard";
    for (side, name) in [(1.0, "left"), (-1.0, "right")] {
      let (seen, spun) = wind_on(90.0, side);
      let most = seen.iter().map(|c| c.g).fold(0.0, f64::max);
      limits[usize::from(side < 0.0)] = most;
      let apart = seen
        .iter()
        .map(|c| (c.g - c.grip).abs())
        .fold(0.0, f64::max);
      if let Some(c) = seen.iter().find(|c| c.g >= 0.5) {
        // a pendulum hangs along gravity and the corner's pull together
        let want = c.g.atan();
        r.check(
          &format!("starting handle in a corner to the {name}"),
          (c.crank - want).abs() < 0.25 * want,
          format!(
            "swung {:.1} deg outward at {:.2} g, a pendulum {:.1}",
            c.crank.to_degrees(),
            c.g,
            want.to_degrees()
          ),
        );
      }
      r.check(
        &format!("cornering force, {how}, {name}"),
        apart < 0.04,
        format!(
          "the path's bend and the tyres' push differ by {apart:.3} g"
        ),
      );
      let steady: Vec<Corner> = seen
        .iter()
        .copied()
        .filter(|c| c.g > 0.2 && c.g < 0.7)
        .collect();
      assert!(steady.len() > 5, "too few steady points to fit");
      let roll =
        slope(&steady.iter().map(|c| (c.g, c.roll)).collect::<Vec<_>>());
      let lean =
        slope(&steady.iter().map(|c| (c.g, c.lean)).collect::<Vec<_>>());
      println!(
        "     {how}, to the {name}: most {:.2} g; roll {:.2} deg/g on the \
         springs, {:.2} with the tyres; {}",
        most,
        roll,
        lean,
        if spun {
          "ends by sliding round"
        } else {
          "ends pushing wide"
        }
      );
      for share in [0.5, 0.8, 0.95] {
        if let Some(c) = seen.iter().find(|c| c.g >= share * most) {
          println!(
            "       at {:.2} g (tyres {:.2}), {:.0} km/h: front tyres slip \
             {:.1} deg, rear {:.1}",
            c.g, c.grip, c.speed, c.front, c.rear
          );
        }
      }
    }
    r.check(
      &format!("grip both ways, {how}"),
      (limits[0] - limits[1]).abs() < 0.05,
      format!("{:.2} g left, {:.2} g right", limits[0], limits[1]),
    );
  }
}

/// Full braking from speed in a straight line, hands still
fn stop_check(r: &mut Report) {
  for (pedal, strength) in [(0.6, 1.0), (1.0, 1.0)] {
    let (mut w2, mut car2) = flat();
    car2.brakes.as_mut().expect("brakes").foot_most *= strength;
    let foot = pedal * car2.brakes.as_ref().unwrap().foot_most;
    run(&mut w2, &mut car2, held(), 2.0);
    let mut d2 = simcore::driver::Driver::new(7, car2.spec.clone());
    let mut t = 0.0;
    while t < 40.0 && car2.state(&mut w2).speed < 150.0 / 3.6 {
      let st = car2.state(&mut w2);
      let go = Controls {
        throttle: 1.0,
        ..Controls::default()
      };
      let c = d2.assist(&st, go, DT);
      car2.apply(&mut w2, c, DT);
      w2.step(DT);
      t += DT;
    }
    let from = w2.bodies[car2.chassis].pos;
    let v0 = car2.state(&mut w2).speed;
    let nose = car2.yaw(&w2);
    let mut locked: [Option<f64>; 4] = [None; 4];
    let mut turned = 0.0f64;
    let mut t = 0.0;
    while t < 20.0 {
      let st = car2.state(&mut w2);
      if st.speed < 3.0 {
        break;
      }
      let stop = Controls {
        brake: pedal,
        clutch: 1.0,
        gear: st.gear,
        ..Controls::default()
      };
      car2.apply(&mut w2, stop, DT);
      w2.step(DT);
      t += DT;
      for k in 0..4 {
        let wheel = &w2.bodies[car2.wheel[k]];
        let spin = wheel.ang.dot(wheel.rot.rot(V3::Z));
        let rolling = spin * car2.spec.r_front / st.speed.max(1.0);
        if locked[k].is_none() && st.speed > 6.0 && rolling < 0.3 {
          locked[k] = Some(t);
        }
      }
      turned = turned.max(wrap_pi(car2.yaw(&w2) - nose).abs());
    }
    let to = w2.bodies[car2.chassis].pos;
    let dist = (to - from).len();
    let v1 = car2.state(&mut w2).speed;
    let g = (v0 * v0 - v1 * v1) / (2.0 * dist) / 9.81;
    let when: Vec<String> = (0..4)
      .map(|k| match locked[k] {
        Some(t) => format!("{} at {t:.2} s", CORNERS[k]),
        None => format!("{} never", CORNERS[k]),
      })
      .collect();
    r.check(
      &format!("straight stop, foot {foot:.0} N"),
      turned < 0.15 && g > 0.5,
      format!(
        "from {:.0} km/h in {:.0} m, {:.2} g; nose swung {:.1} deg; locked: \
         {}",
        v0 * 3.6,
        dist,
        g,
        turned.to_degrees(),
        when.join(", ")
      ),
    );
  }
}

/// The brakes' parts at work with the car standing: how far the pedal goes
/// and what the line holds, the fluid kept, nothing without a mechanism to
/// make it, and everything let go again
fn brake_check(r: &mut Report) {
  let files = Files::read();
  let (mut w, mut car) = flat();
  let rest = Controls {
    clutch: 1.0,
    ..Controls::default()
  };
  run(&mut w, &mut car, rest, 1.0);
  let r_pad =
    |b: &simcore::brakes::BrakeSystem| b.pedal.travel(b.pedal_angle);
  let mut full = 0.0;
  for u in [0.25, 0.5, 1.0] {
    run(&mut w, &mut car, Controls { brake: u, ..rest }, 1.0);
    full = car.brakes.as_ref().unwrap().pressure;
    let b = car.brakes.as_ref().expect("the new car's brakes");
    let c = b.calipers;
    let out = c.master_area * b.pedal.piston(b.pedal_angle);
    let kept = c.take_up() + 4.0 * c.compliance * b.pressure;
    let (f, rr) = (b.torque[0], b.torque[2]);
    println!(
      "     pedal control {u:.2}: foot {:.0} N, pad travel {:.1} mm ({:.1} \
       deg), line {:.2} MPa, discs hold {:.0} N m front and {:.0} rear; the \
       designer's own sums {:.0} and {:.0}",
      u * b.foot_most,
      1000.0 * r_pad(b),
      b.pedal_angle.to_degrees(),
      b.pressure / 1.0e6,
      f,
      rr,
      u * naked::check_only_torque(&files, true),
      u * naked::check_only_torque(&files, false)
    );
    r.check(
      &format!("brake fluid kept, control {u:.2}"),
      b.pressure > 0.0 && (out - kept).abs() < 0.005 * kept,
      format!(
        "the master cylinder gave {:.3} cm3, calipers and line hold {:.3}",
        1.0e6 * out,
        1.0e6 * kept
      ),
    );
  }
  // the drawn pushrod's leverage falls as the pedal goes in, which the
  // designer's sums, with one ratio, leave out. What must hold whatever the
  // linkage is energy: all the foot's work goes into the fluid and the
  // spring, or is taken by the damping
  run(&mut w, &mut car, rest, 1.0);
  let (mut by_foot, mut stored) = (0.0, 0.0);
  let read = |car: &Car| {
    let b = car.brakes.as_ref().unwrap();
    let s = b.pedal.piston(b.pedal_angle);
    let back = b.pressure * b.calipers.master_area
      + b.loose.spring_force
      + b.loose.spring_rate * s;
    (b.pedal.travel(b.pedal_angle), s, back, b.foot_most)
  };
  let mut was = read(&car);
  let damped_before = car.brakes.as_ref().unwrap().damped;
  for step in 0..360 {
    let u = (step + 1) as f64 / 360.0;
    car.apply(&mut w, Controls { brake: u, ..rest }, DT);
    w.step(DT);
    let now = read(&car);
    by_foot += u * now.3 * (now.0 - was.0);
    stored += 0.5 * (now.2 + was.2) * (now.1 - was.1);
    was = now;
  }
  let damped = car.brakes.as_ref().unwrap().damped - damped_before;
  r.check(
    "the foot's work is all accounted for",
    (by_foot - stored - damped).abs() < 0.03 * by_foot,
    format!(
      "pressing to the full over 3 s: foot {by_foot:.2} J, into fluid and \
       spring {stored:.2} J, taken by the damping {damped:.2} J"
    ),
  );
  {
    let b = car.brakes.as_ref().unwrap();
    let lever = |angle: f64| {
      let step = 1.0e-5;
      let per = (b.pedal.piston(angle + step)
        - b.pedal.piston(angle - step))
        / (2.0 * step);
      b.pedal.travel(1.0) / per
    };
    println!(
      "     the pad moves {:.2} times as far as the master cylinder's \
       piston at rest, {:.2} with the pedal down (the designer's sums take \
       {:.2})",
      lever(0.0),
      lever(b.pedal_angle),
      files.design(&["brakes", "pedal_ratio"]).num()
    );
  }
  // how fast the line comes up when the foot comes down
  run(&mut w, &mut car, rest, 1.0);
  let off = car.brakes.as_ref().unwrap();
  r.check(
    "brakes let go",
    off.pedal_angle < 0.003 && off.pressure == 0.0 && off.torque == [0.0; 4],
    format!(
      "pedal {:.2} deg, line {:.3} MPa",
      off.pedal_angle.to_degrees(),
      off.pressure / 1.0e6
    ),
  );
  let mut up = None;
  for step in 0..60 {
    car.apply(&mut w, Controls { brake: 1.0, ..rest }, DT);
    w.step(DT);
    if up.is_none() && car.brakes.as_ref().unwrap().pressure > 0.9 * full {
      up = Some((step + 1) as f64 * DT);
    }
  }
  r.check(
    "the line comes up quickly",
    up.is_some_and(|t| t < 0.15),
    format!("90 % of full pressure after {:?} s", up),
  );
  // with the pads far from their discs, the pedal goes to the floor and
  // nothing brakes: no torque comes from the control itself
  run(&mut w, &mut car, rest, 1.0);
  car.brakes.as_mut().unwrap().calipers.clearance = 0.02;
  run(&mut w, &mut car, Controls { brake: 1.0, ..rest }, 1.0);
  let b = car.brakes.as_ref().unwrap();
  r.check(
    "no pads, no brakes",
    b.torque == [0.0; 4] && b.pedal.piston(b.pedal_angle) > 0.0299,
    format!(
      "pads 20 mm off: the piston goes {:.1} mm to its stop and the discs \
       hold nothing",
      1000.0 * b.pedal.piston(b.pedal_angle)
    ),
  );
  // the handbrake, pulled on slowly over 3 s: the hand's work must go into
  // squeezing the pads, lifting the lever and its damping
  let (mut w, mut car) = flat();
  run(&mut w, &mut car, rest, 1.0);
  let mut by_hand = 0.0;
  let read = |car: &Car| {
    let b = car.brakes.as_ref().unwrap();
    let l = b.lever;
    let grip = (l.grip - l.pivot).x.hypot((l.grip - l.pivot).z);
    let weight = Q::from_axis_angle(V3::Y, b.lever_angle)
      .rot(l.cg - l.pivot)
      .z
      * l.mass
      * 9.81;
    (b.lever_angle, grip, weight, b.lever_damped)
  };
  let first = read(&car);
  let mut was = first.0;
  for step in 0..360 {
    let u = (step + 1) as f64 / 360.0;
    let pull = Controls {
      handbrake: u,
      ..rest
    };
    car.apply(&mut w, pull, DT);
    w.step(DT);
    let now = read(&car);
    let b = car.brakes.as_ref().unwrap();
    by_hand += u * b.hand_most * now.1 * (now.0 - was);
    was = now.0;
  }
  let last = read(&car);
  {
    let b = car.brakes.as_ref().unwrap();
    let c = b.calipers;
    // two rear calipers, a pad on each face, each squeezed from touching
    let squeeze =
      b.lever.pull(b.lever_angle) / c.hand_ratio / 2.0 - c.clearance;
    let in_pads = 4.0 * 0.5 * c.rear_give() * squeeze.max(0.0).powi(2);
    let lifted = last.2 - first.2;
    let damped = last.3 - first.3;
    // the lever's return spring pulls back at the grip all the way
    let spring = b.loose.lever_spring * last.1 * (last.0 - first.0);
    r.check(
      "the hand's work is all accounted for",
      (by_hand - in_pads - lifted - damped - spring).abs() < 0.04 * by_hand,
      format!(
        "hand {by_hand:.2} J, into the pads {in_pads:.2}, lifting the lever \
         {lifted:.2}, against its return spring {spring:.2}, damping \
         {damped:.2}"
      ),
    );
  }
  run(
    &mut w,
    &mut car,
    Controls {
      handbrake: 1.0,
      ..rest
    },
    1.0,
  );
  let b = car.brakes.as_ref().unwrap();
  let grip = (b.lever.grip - b.lever.pivot)
    .x
    .hypot((b.lever.grip - b.lever.pivot).z);
  r.check(
    "handbrake lever",
    b.lever_angle > 0.02
      && b.lever_angle.to_degrees() < 30.0
      && b.torque[2] > 0.0
      && b.torque[0] == 0.0,
    format!(
      "stops at {:.1} deg ({:.0} mm at the grip) with the hand's whole \
       {:.0} N: rear discs hold {:.0} N m each (the designer's sum {:.0}), \
       front {:.0}",
      b.lever_angle.to_degrees(),
      1000.0 * grip * b.lever_angle,
      b.hand_most,
      b.torque[2],
      naked::check_only_handbrake(&files),
      b.torque[0]
    ),
  );
  run(&mut w, &mut car, rest, 2.0);
  let b = car.brakes.as_ref().unwrap();
  r.check(
    "handbrake let off",
    b.lever_angle < 0.01 && b.torque == [0.0; 4],
    format!("lever {:.1} deg", b.lever_angle.to_degrees()),
  );
}

/// Coasting with the clutch down, pull the handbrake: the car must slow by
/// what its torque at the two rear wheels gives, with the front ones free
fn handbrake_check(r: &mut Report) {
  let files = Files::read();
  let (mut w, mut car) = flat();
  run(&mut w, &mut car, held(), 2.0);
  let mut driver = simcore::driver::Driver::new(7, car.spec.clone());
  let mut t = 0.0;
  while t < 30.0 && car.state(&mut w).speed < 60.0 / 3.6 {
    let st = car.state(&mut w);
    let go = Controls {
      throttle: 1.0,
      ..Controls::default()
    };
    let c = driver.assist(&st, go, DT);
    car.apply(&mut w, c, DT);
    w.step(DT);
    t += DT;
  }
  let mut slowing = [0.0; 2];
  for (n, pulled) in [0.0, 1.0].into_iter().enumerate() {
    let ctl = Controls {
      clutch: 1.0,
      handbrake: pulled,
      ..Controls::default()
    };
    run(&mut w, &mut car, ctl, 0.5);
    let v0 = car.speed(&w);
    run(&mut w, &mut car, ctl, 1.0);
    slowing[n] = v0 - car.speed(&w);
  }
  let mass = files.weight("empty_with_occupants").m;
  let held = car.brakes.as_ref().expect("brakes").torque[2];
  let want = 2.0 * held / car.spec.r_rear / mass;
  let got = slowing[1] - slowing[0];
  r.check(
    "handbrake",
    (got - want).abs() < 0.2 * want,
    format!(
      "slows the car {got:.2} m/s2 more than coasting, its torque gives \
       {want:.2}"
    ),
  );
}

/// How far the starting handle has swung from hanging, radians, + toward
/// the car's left
fn swung(w: &World, car: &Car) -> f64 {
  let handle = car.crank.expect("the new car has a starting handle").body;
  let q = w.bodies[car.chassis].rot.conj().mul(w.bodies[handle].rot);
  wrap_pi(2.0 * q.x.atan2(q.w))
}

/// Lift the starting handle and let go: it must hang again as the rig's
/// overdamped pendulum does, without swinging past
fn crank_check(r: &mut Report) {
  let files = Files::read();
  let at = |key: &str| files.control(&["crank", "free_swing", key]).num();
  let (mut w, mut car) = flat();
  run(&mut w, &mut car, held(), 2.0);
  let hanging = swung(&w, &car);
  let handle = car.crank.expect("a starting handle").body;
  let line = files.at("starting_handle", "pivot");
  let own = naked::chassis_weight(&files).c;
  let c = files.part("starting_handle").c;
  let frame = w.bodies[car.chassis].clone();
  let pivot = frame.world_point(v3(c.x, line.y, line.z) - own);
  let shaft = frame.rot.rot(V3::X);
  let lift = Q::from_axis_angle(shaft, 1.0);
  let b = &mut w.bodies[handle];
  b.pos = pivot + lift.rot(b.pos - pivot);
  b.rot = lift.mul(b.rot);
  b.update_inv_iw();
  let start = swung(&w, &car);
  let mut lowest = f64::MAX;
  let mut after = 0.0;
  for step in 0..(3.0 / DT) as usize {
    car.apply(&mut w, held(), DT);
    w.step(DT);
    let th = swung(&w, &car) - hanging;
    lowest = lowest.min(th);
    if step + 1 == (1.0 / DT) as usize {
      after = th;
    }
  }
  let (wn, z) = (at("natural_rad_per_s"), at("damping_ratio"));
  let slow = wn * (z - (z * z - 1.0).sqrt());
  let fast = wn * (z + (z * z - 1.0).sqrt());
  let let_go = start - hanging;
  let want =
    let_go * (fast * (-slow).exp() - slow * (-fast).exp()) / (fast - slow);
  let end = swung(&w, &car) - hanging;
  r.check(
    "starting handle let go",
    hanging.abs() < 0.02
      && (after - want).abs() < 0.25 * want
      && lowest > -0.01
      && end.abs() < 0.005,
    format!(
      "from {:.2} rad: {after:.3} after 1 s (pendulum {want:.3}), lowest \
       {lowest:+.3}, {end:+.3} after 3 s; at rest {hanging:+.3}",
      let_go
    ),
  );
}

/// The autopilot round the ring from a standing start
fn lap_check(r: &mut Report) {
  let t0 = std::time::Instant::now();
  let mut sim = Sim::naked(1);
  let (mut worst, mut off, mut t) = (0.0f64, 0.0, 0.0);
  let mut lowest = f64::MAX;
  let mut next = 0.0;
  let half = 0.5 * sim.track.width;
  while t < 900.0 && sim.driver.lap < 2 {
    sim.step(Controls::default());
    t += sim.dt;
    let ch = &sim.w.bodies[sim.car.chassis];
    assert!(
      ch.pos.x.is_finite() && ch.vel.len() < 150.0,
      "the car blew up at {t:.1} s"
    );
    let ground = sim.track.terrain.height(ch.pos.x, ch.pos.y);
    lowest = lowest.min(ch.pos.z - ground);
    let e = sim.driver.cross_track.abs();
    worst = worst.max(e);
    if e > half {
      off += sim.dt;
    }
    let up = ch.rot.rot(V3::Z).z;
    assert!(up > 0.3, "the car is over on its side at {t:.1} s");
    if t >= next {
      println!(
        "     t {:5.0} s  at {:5} m  {:3.0} km/h  {:+5.1} m from the line",
        t,
        (sim.driver.idx as f64 * sim.track.ds).round(),
        sim.state.speed * 3.6,
        sim.driver.cross_track
      );
      next += 30.0;
    }
  }
  r.check(
    "a lap of the ring",
    sim.driver.lap >= 2 && off < 2.0,
    format!(
      "lap time {:.1} s; worst {:.1} m from the line; {:.1} s off the road; \
       body no lower than {:.3} m; {:.0} s to compute {:.0} s",
      sim.driver.last_lap,
      worst,
      off,
      lowest,
      t0.elapsed().as_secs_f64(),
      t
    ),
  );
}

fn main() {
  let mut r = Report { failed: 0 };
  weight_check(&mut r);
  stance_check(&mut r, true);
  stance_check(&mut r, false);
  bar_check(&mut r);
  travel_check(&mut r);
  roll_check(&mut r);
  steering_check(&mut r);
  launch_check(&mut r);
  brake_check(&mut r);
  handbrake_check(&mut r);
  crank_check(&mut r);
  if std::env::args().any(|a| a == "handling") {
    cornering_check(&mut r);
    stop_check(&mut r);
  }
  if std::env::args().any(|a| a == "lap") {
    lap_check(&mut r);
  }
  println!("{} checks failed", r.failed);
  std::process::exit(if r.failed == 0 { 0 } else { 1 });
}
