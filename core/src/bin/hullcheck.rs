//! Which drawn parts without ground contact can leave the contact hull?
//!
//! Flat ground, in any attitude of the car, first meets whatever reaches
//! furthest toward it. A part needs contact of its own if in some pose it
//! reaches further than everything that has contact: the chassis surface
//! and the four tyres. The poses come from the physics itself, with the
//! chassis held still while the wheels are pushed through their travel and
//! the steering turned lock to lock. For a part at one corner the other
//! three wheels are taken wherever they help least. Prints, for each kind
//! of part, how far it ever comes out (negative: it stays inside), and
//! whether a part that comes out has ground contact of its own. Exits non
//! zero if one comes out that has none and is not awaited.
use simcore::car::*;
use simcore::glb::*;
use simcore::joint::JKind;
use simcore::json::Json;
use simcore::link_contact::LinkContact;
use simcore::mesh_contact::MeshContact;
use simcore::scenes::*;
use simcore::tire::*;
use simcore::*;
use std::collections::{BTreeMap, HashSet};
use std::f64::consts::{PI, TAU};
use std::sync::Arc;

const DIRECTIONS: usize = 4000;
const SPRINGS: &str = "coil springs";
const WISHBONES: &str = "front wishbones";
/// Kinds that still wait for contact. The arms are posed only by the front
/// end, so their contact needs the driver's rig in the core first
const AWAITED: [&str; 1] = ["driver arms and gloves"];

/// Directions spread over the sphere, straight down first
fn directions() -> Vec<V3> {
  let golden = PI * (3.0 - 5.0f64.sqrt());
  let mut out = vec![-V3::Z];
  for k in 0..DIRECTIONS {
    let z = 1.0 - 2.0 * (k as f64 + 0.5) / DIRECTIONS as f64;
    let r = (1.0 - z * z).sqrt();
    let a = k as f64 * golden;
    out.push(v3(r * a.cos(), r * a.sin(), z));
  }
  out
}

fn reach(pts: &[V3], d: V3) -> f64 {
  pts.iter().map(|p| p.dot(d)).fold(f64::MIN, f64::max)
}

/// The points of a set that are furthest along some direction
fn extremes(pts: &[V3], dirs: &[V3]) -> Vec<V3> {
  let mut keep = HashSet::new();
  for d in dirs {
    let mut best = (f64::MIN, 0);
    for (k, p) in pts.iter().enumerate() {
      let v = p.dot(*d);
      if v > best.0 {
        best = (v, k);
      }
    }
    keep.insert(best.1);
  }
  let mut ids: Vec<usize> = keep.into_iter().collect();
  ids.sort_unstable();
  ids.into_iter().map(|k| pts[k]).collect()
}

/// Both end rims of a drawn cylinder between two points
fn cylinder(a: V3, b: V3, r: f64) -> Vec<V3> {
  let axis = (b - a).norm();
  let u = axis.perp();
  let v = axis.cross(u);
  let mut out = Vec::new();
  for k in 0..24 {
    let (s, c) = (TAU * k as f64 / 24.0).sin_cos();
    let off = (u * c + v * s) * r;
    out.push(a + off);
    out.push(b + off);
  }
  out
}

/// The torus of one tyre: centre, axle, ring radius and tube radius
#[derive(Clone, Copy)]
struct Hoop {
  c: V3,
  a: V3,
  ring: f64,
  tube: f64,
}

impl Hoop {
  fn reach(&self, d: V3) -> f64 {
    let along = self.a.dot(d);
    self.c.dot(d) + self.ring * (1.0 - along * along).max(0.0).sqrt()
      + self.tube
  }
}

/// One drawn part in one pose: its name, its corner (4 for none) and the
/// points that bound it, all in the chassis frame
struct Part {
  name: &'static str,
  corner: usize,
  pts: Vec<V3>,
}

struct Pose {
  steer: f64,
  /// Travel of each wheel from the drawn pose, up positive, metres
  travel: [f64; 4],
  hoops: [Hoop; 4],
  parts: Vec<Part>,
}

/// One pose of one arm, in the chassis frame, as the game poses it
struct ArmPose {
  /// +1 left, -1 right
  side: f64,
  shoulder: V3,
  elbow: V3,
  wrist: V3,
  hand: V3,
  grip: V3,
  cuff: V3,
  /// The torso's own shoulder ball and where the joint has taken it
  ball: [V3; 2],
}

/// Every arm pose, from the very code the game poses the arms with: runs
/// godot/test_arms.gd headless, which also fails if a pose is not a human
/// one. godot must be installed
fn game_poses() -> Vec<ArmPose> {
  let project = concat!(env!("CARGO_MANIFEST_DIR"), "/../godot");
  let dump = std::env::temp_dir()
    .join(format!("joydrive-arm-poses-{}.json", std::process::id()));
  let done = std::process::Command::new("godot")
    .args(["--headless", "--path", project, "--script"])
    .arg("res://test_arms.gd")
    .env("DUMP", &dump)
    .output()
    .expect("godot is needed for the arm poses and could not be run");
  assert!(
    done.status.success(),
    "godot/test_arms.gd failed:\n{}",
    String::from_utf8_lossy(&done.stdout)
  );
  let text = std::fs::read_to_string(&dump).expect("no arm poses written");
  std::fs::remove_file(&dump).expect("cannot remove the pose file");
  let point = |j: &Json| {
    let a = j.arr();
    v3(a[0].num(), a[1].num(), a[2].num())
  };
  Json::parse(&text)
    .arr()
    .iter()
    .map(|j| {
      let at = |key: &str| point(j.get(key));
      let side = j.get("side").num();
      // where the model puts the shoulder ball from the joint, leaning
      // with the torso: main.gd SHOULDER_BALL
      let lean = Q::from_axis_angle(V3::Y, j.get("pitch").num())
        .mul(Q::from_axis_angle(V3::X, j.get("roll").num()));
      let off = lean.rot(v3(0.0, -side * 0.020, 0.010));
      ArmPose {
        side,
        shoulder: at("shoulder"),
        elbow: at("elbow"),
        wrist: at("wrist"),
        hand: at("hand"),
        grip: at("grip"),
        cuff: at("cuff"),
        ball: [at("rest") + off, at("shoulder") + off],
      }
    })
    .collect()
}

/// How far the arm, glove and moving shoulder of one pose reach along d.
/// gloves holds the outline of the left and right glove about their own
/// origins
fn arm_reach(pose: &ArmPose, gloves: &[Vec<V3>; 2], d: V3) -> f64 {
  let tube = |a: V3, b: V3, r: f64| {
    let along = (b - a).norm().dot(d);
    a.dot(d).max(b.dot(d)) + r * (1.0 - along * along).max(0.0).sqrt()
  };
  let ball = |c: V3, r: f64| c.dot(d) + r;
  let side = pose.cuff.cross(pose.grip);
  // the direction as the glove sees it
  let seen = v3(pose.grip.dot(d), side.dot(d), pose.cuff.dot(d));
  let glove = &gloves[(pose.side < 0.0) as usize];
  // the sleeves at their thick ends, which hides their taper
  tube(pose.shoulder, pose.elbow, 0.040)
    .max(tube(pose.elbow, pose.wrist, 0.033))
    .max(ball(pose.elbow, 0.041))
    .max(ball(pose.ball[0], 0.070))
    .max(ball(pose.ball[1], 0.070))
    .max(pose.hand.dot(d) + reach(glove, seen))
}

fn corner_of(p: V3) -> usize {
  match (p.x > 0.0, p.y > 0.0) {
    (true, true) => FL,
    (true, false) => FR,
    (false, true) => RL,
    (false, false) => RR,
  }
}

/// The kinds that the car as built gives ground contact of their own: a
/// kind counts only if every one of its parts is covered. That the contact
/// then reports the right thing is tested by bin/meshcheck
fn with_contact(w: &mut World, car: &Car) -> Vec<&'static str> {
  let mut out = Vec::new();
  let held = w.element::<LinkContact>(car.spring_el).links.clone();
  let mut springs = 0;
  let mut covered = 0;
  for j in &w.joints {
    if let JKind::Rod { la, lb, spring, .. } = &j.kind {
      let (kind, r) = drawn_link(*spring);
      if kind != "spring" {
        continue;
      }
      springs += 1;
      covered += held.iter().any(|l| {
        (l.a, l.b, l.r) == (j.a, j.b, r) && l.la == *la && l.lb == *lb
      }) as usize;
    }
  }
  if springs > 0 && covered == springs {
    out.push(SPRINGS);
  }
  let bodies: Vec<usize> = car
    .wishbone_els
    .clone()
    .into_iter()
    .map(|e| w.element::<MeshContact>(e).body)
    .collect();
  let arms = [car.arm_lo, car.arm_hi];
  if arms
    .iter()
    .all(|a| bodies.contains(&a[FL]) && bodies.contains(&a[FR]))
  {
    out.push(WISHBONES);
  }
  out
}

/// Drive the car through its poses with the chassis held, and record them
fn sweep(dirs: &[V3]) -> (Vec<Pose>, Vec<V3>, Vec<&'static str>) {
  let mut w = World::new();
  ground(&mut w, 0.6);
  let surf: Surface = Arc::new(|_x, _y| 1.0);
  let mut car =
    Car::build(&mut w, v3(0.0, 0.0, 0.0), 0.0, surf, CarSpec::default());
  car.set_lod(&mut w, Lod::Hinge);
  w.substeps = 32;
  w.contact_hertz = 60.0;
  w.joint_hertz = 1000.0;
  w.joint_zeta = 2.0;
  let skin = w
    .element::<MeshContact>(car.skin_el)
    .points()
    .to_vec();
  let contact = with_contact(&mut w, &car);
  // lift clear of the ground and hold the chassis where it is
  for b in w.bodies.iter_mut().skip(1) {
    b.pos.z += 5.0;
  }
  let ch = car.chassis;
  w.bodies[ch].set_mass(0.0, V3::ZERO);
  let model = Glb::read(CAR_GLB);
  // these meshes ride on a body of their own: the front end places the
  // mesh at the body, without the node transform of the file
  let mesh = |name: &str| -> Vec<V3> {
    let all: Vec<V3> =
      model.mesh_triangles(name).into_iter().flatten().collect();
    extremes(&all, dirs)
  };
  let corners = ["FL", "FR", "RL", "RR"];
  let uprights: Vec<Vec<V3>> = corners
    .iter()
    .map(|c| mesh(&format!("upright_{c}")))
    .collect();
  let wishbones: Vec<(usize, usize, Vec<V3>)> = [
    (FL, car.arm_lo[FL], "arm_lo_FL"),
    (FR, car.arm_lo[FR], "arm_lo_FR"),
    (FL, car.arm_hi[FL], "arm_hi_FL"),
    (FR, car.arm_hi[FR], "arm_hi_FR"),
  ]
  .iter()
  .map(|&(k, b, n)| (k, b, mesh(n)))
  .collect();
  let discs = [mesh("rotor_L"), mesh("rotor_R")];
  let home = |w: &World, b: usize| w.bodies[ch].local_point(w.bodies[b].pos);
  let drawn_at: Vec<V3> = (0..4).map(|k| home(&w, car.wheel[k])).collect();
  let dt = 1.0 / 120.0;
  let mut poses = Vec::new();
  // how the push is shared: together, side against side, end against end
  let shares: [[f64; 4]; 4] = [
    [1.0, 1.0, 1.0, 1.0],
    [1.0, -0.5, 1.0, -0.5],
    [-0.5, 1.0, -0.5, 1.0],
    [1.0, 1.0, -0.5, -0.5],
  ];
  for steer in [0.0, 0.5, 1.0, -0.5, -1.0] {
    for share in shares {
      for level in [
        -4000.0, -1500.0, 0.0, 1500.0, 3000.0, 6000.0, 10_000.0, 15_000.0,
      ] {
        let ctl = Controls {
          clutch: 1.0,
          brake: 1.0,
          steer,
          ..Controls::default()
        };
        for _ in 0..90 {
          for k in 0..4 {
            w.bodies[car.upright[k]].force += v3(0.0, 0.0, level * share[k]);
          }
          car.apply(&mut w, ctl, dt);
          // no wind on a held car
          w.bodies[ch].force = V3::ZERO;
          w.bodies[ch].torque = V3::ZERO;
          w.step(dt);
        }
        let travel =
          [0, 1, 2, 3].map(|k| home(&w, car.wheel[k]).z - drawn_at[k].z);
        let chassis = &w.bodies[ch];
        let into = |p: V3| chassis.local_point(p);
        let posed = |b: usize, pts: &[V3]| -> Vec<V3> {
          pts.iter().map(|p| into(w.bodies[b].world_point(*p))).collect()
        };
        let hoops = [0, 1, 2, 3].map(|k| {
          let (r, width) = if k < 2 { (0.375, 0.14) } else { (0.405, 0.19) };
          let b = &w.bodies[car.wheel[k]];
          Hoop {
            c: into(b.pos),
            a: chassis.rot.inv_rot(b.rot.rot(V3::Z)),
            ring: r - 0.5 * width,
            tube: 0.5 * width,
          }
        });
        let mut parts = Vec::new();
        for k in 0..4 {
          parts.push(Part {
            name: if k < 2 {
              "front uprights with calipers"
            } else {
              "rear uprights with calipers"
            },
            corner: k,
            pts: posed(car.upright[k], &uprights[k]),
          });
          parts.push(Part {
            name: "brake discs",
            corner: k,
            pts: posed(car.wheel[k], &discs[k % 2]),
          });
        }
        for (k, b, pts) in &wishbones {
          parts.push(Part {
            name: WISHBONES,
            corner: *k,
            pts: posed(*b, pts),
          });
        }
        // links drawn between bodies, at the radii the server sends
        for j in &w.joints {
          if let JKind::Rod { la, lb, spring, .. } = &j.kind {
            let a = into(w.bodies[j.a].world_point(*la));
            let b = into(w.bodies[j.b].world_point(*lb));
            let (kind, r) = drawn_link(*spring);
            let name = match kind {
              "spring" => SPRINGS,
              "damper" => "dampers",
              "rod" => "rods and radius arms",
              other => panic!("unknown kind of link: {other}"),
            };
            parts.push(Part {
              name,
              corner: corner_of((a + b) * 0.5),
              pts: cylinder(a, b, r),
            });
          }
        }
        for (k, sy) in [(RL, 1.0), (RR, -1.0)] {
          let a = v3(-1.30, sy * 0.12, 0.24 - 0.30);
          // the hub end moves with the upright, as built
          let end = car.half_shaft_end(&w, k);
          let b = into(w.bodies[car.upright[k]].world_point(end));
          parts.push(Part {
            name: "rear half shafts",
            corner: k,
            pts: cylinder(a, b, 0.018),
          });
          parts.push(Part {
            name: "half shaft plunge joints",
            corner: k,
            pts: cylinder(a, a + (b - a) * 0.42, 0.034),
          });
        }
        for (bi, r, pts) in &car.arm_pts {
          if !w.bodies[*bi].name.starts_with("strut_") {
            continue;
          }
          for seg in pts.windows(2) {
            let a = into(w.bodies[*bi].world_point(seg[0]));
            let b = into(w.bodies[*bi].world_point(seg[1]));
            parts.push(Part {
              name: "rear strut tubes",
              corner: corner_of(b),
              pts: cylinder(a, b, *r),
            });
          }
        }
        let rack = &w.bodies[car.rack];
        let mut corners_of_rack = Vec::new();
        for x in [-0.015, 0.015] {
          for y in [-0.25, 0.25] {
            for z in [-0.015, 0.015] {
              corners_of_rack.push(into(rack.world_point(v3(x, y, z))));
            }
          }
        }
        parts.push(Part {
          name: "steering rack",
          corner: 4,
          pts: corners_of_rack,
        });
        poses.push(Pose {
          steer,
          travel,
          hoops,
          parts,
        });
      }
    }
  }
  (poses, skin, contact)
}

fn main() {
  let arm_poses = game_poses();
  println!("ok  {} arm poses from godot/test_arms.gd", arm_poses.len());
  let dirs = directions();
  let (poses, skin, contact) = sweep(&dirs);
  let chassis: Vec<f64> = {
    let few = extremes(&skin, &dirs);
    dirs.iter().map(|&d| reach(&few, d)).collect()
  };
  // each wheel where it helps least, direction by direction
  let weakest: Vec<[f64; 4]> = dirs
    .iter()
    .map(|&d| {
      [0, 1, 2, 3].map(|k| {
        poses
          .iter()
          .map(|p| p.hoops[k].reach(d))
          .fold(f64::MAX, f64::min)
      })
    })
    .collect();
  let (mut lo, mut hi) = ([f64::MAX; 4], [f64::MIN; 4]);
  for p in &poses {
    for k in 0..4 {
      lo[k] = lo[k].min(p.travel[k]);
      hi[k] = hi[k].max(p.travel[k]);
    }
  }
  println!("{} poses, steering lock to lock", poses.len());
  for (k, name) in ["FL", "FR", "RL", "RR"].iter().enumerate() {
    println!(
      "wheel {name} travel {:+.0} to {:+.0} mm from the drawn pose",
      1000.0 * lo[k],
      1000.0 * hi[k]
    );
  }
  // worst excess of each kind: (metres, steer, travel, direction)
  let mut worst: BTreeMap<&str, (f64, f64, f64, V3)> = BTreeMap::new();
  let cover = |pose: &Pose, corner: usize, i: usize, d: V3| -> f64 {
    let mut most = chassis[i];
    for k in 0..4 {
      most = most.max(if k == corner {
        pose.hoops[k].reach(d)
      } else {
        weakest[i][k]
      });
    }
    most
  };
  for pose in &poses {
    // what covers a part, worked out once for each corner
    let covers: Vec<Vec<f64>> = (0..5)
      .map(|c| {
        dirs
          .iter()
          .enumerate()
          .map(|(i, &d)| cover(pose, c, i, d))
          .collect()
      })
      .collect();
    for part in &pose.parts {
      let e = worst
        .entry(part.name)
        .or_insert((f64::MIN, 0.0, 0.0, V3::Z));
      for (i, &d) in dirs.iter().enumerate() {
        let out = reach(&part.pts, d) - covers[part.corner][i];
        if out > e.0 {
          let t = if part.corner < 4 {
            pose.travel[part.corner]
          } else {
            0.0
          };
          *e = (out, pose.steer, t, d);
        }
      }
    }
  }
  // the arms move with steering and gears, not with the wheels
  let model = Glb::read(CAR_GLB);
  let gloves = ["driver_glove_L", "driver_glove_R"].map(|name| {
    // the glove mesh itself, about its own origin
    let all: Vec<V3> =
      model.mesh_triangles(name).into_iter().flatten().collect();
    extremes(&all, &dirs)
  });
  let mut a = (f64::MIN, 0.0, 0.0, V3::Z);
  for (i, &d) in dirs.iter().enumerate() {
    let mut most = chassis[i];
    for k in 0..4 {
      most = most.max(weakest[i][k]);
    }
    let out = arm_poses
      .iter()
      .map(|pose| arm_reach(pose, &gloves, d))
      .fold(f64::MIN, f64::max)
      - most;
    if out > a.0 {
      a = (out, 0.0, 0.0, d);
    }
  }
  worst.insert("driver arms and gloves", a);
  println!("how far each part comes out past everything with contact:");
  let mut rows: Vec<_> = worst.into_iter().collect();
  rows.sort_by(|x, y| y.1 .0.total_cmp(&x.1 .0));
  let mut missing = 0;
  for (name, (out, steer, travel, d)) in rows {
    let state = if out <= 0.0 {
      "inside     "
    } else if contact.contains(&name) {
      "out, has it"
    } else if AWAITED.contains(&name) {
      "OUT, waits "
    } else {
      missing += 1;
      "OUT, BAD   "
    };
    println!(
      "{state} {name:30} {:+7.1} mm  (steer {steer:+.1}, its wheel at \
       {:+4.0} mm, ground {:3.0} deg from level)",
      1000.0 * out,
      1000.0 * travel,
      (-d.z).clamp(-1.0, 1.0).acos().to_degrees()
    );
  }
  println!(
    "--- parts coming out with no contact and none awaited: {missing}"
  );
  if missing > 0 {
    std::process::exit(1);
  }
}
