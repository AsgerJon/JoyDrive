//! Drop the car on flat ground in several attitudes. It must come to
//! rest on what can be seen: no drawn corner of the chassis, of a front
//! wishbone, of a coil spring or of the steel at a wheel (rim, brake disc,
//! spinner, upright) may sink far into the ground and nothing may blow
//! up. The judge is its own reading of the model file, so it does
//! not share the contact code's view of what there is to hit. Exits non
//! zero on failure. The drop on two wheels fails without the rim contact.
//! It does not show that the wishbone and spring contact is there: these
//! drops stay within the limits without it too. That, and each contact by
//! itself, is tested by bin/meshcheck.
use simcore::car::*;
use simcore::glb::*;
use simcore::joint::JKind;
use simcore::scenes::*;
use simcore::tire::*;
use simcore::*;
use std::f64::consts::FRAC_PI_2;
use std::sync::Arc;

/// Deepest a drawn corner may go during an impact, metres
const SINK_LIMIT: f64 = 0.03;
/// Deepest it may be once at rest
const REST_SINK: f64 = 0.003;
/// A car resting on its chassis shows no wider gap than this under it
const REST_GAP: f64 = 0.005;
/// The meshes that ride on the chassis, listed here on purpose apart from
/// the list in car.rs
const JUDGED: [&str; 6] = [
  "car_body",
  "steer_rim",
  "driver_head",
  "driver_torso",
  "driver_legs",
  "gear_lever",
];
/// Radius of a drawn coil spring, listed apart from car.rs likewise
const SPRING_R: f64 = 0.030;

/// Drawn points that ride on bodies of their own: body and its points
type Riders = Vec<(usize, Vec<V3>)>;

/// The steel at the four wheels, read apart from car.rs: the rim and brake
/// disc and spinner on each wheel, and each upright
fn wheel_steel(model: &Glb, car: &Car) -> Riders {
  let flat = |tris: Vec<[V3; 3]>| -> Vec<V3> {
    tris.into_iter().flatten().collect()
  };
  let mut out = Vec::new();
  for (k, corner, axle, side) in [
    (FL, "FL", "wheel_front", "L"),
    (FR, "FR", "wheel_front", "R"),
    (RL, "RL", "wheel_rear", "L"),
    (RR, "RR", "wheel_rear", "R"),
  ] {
    let mut turning = flat(model.material_triangles(axle, "rim"));
    turning.extend(flat(model.mesh_triangles(&format!("rotor_{side}"))));
    turning.extend(flat(model.mesh_triangles(&format!("spinner_{side}"))));
    out.push((car.wheel[k], turning));
    let still = flat(model.mesh_triangles(&format!("upright_{corner}")));
    out.push((car.upright[k], still));
  }
  out
}

struct Outcome {
  sink: f64,
  /// Closest the contact points came to the ground during the run
  nearest: f64,
  low: f64,
  speed: f64,
  finite: bool,
  chassis_z: f64,
}

/// Lowest drawn corner of the chassis above the ground
fn lowest(pts: &[V3], w: &World, car: &Car) -> f64 {
  let ch = &w.bodies[car.chassis];
  pts
    .iter()
    .map(|p| ch.world_point(*p).z)
    .fold(f64::MAX, f64::min)
}

/// Lowest of the points that ride on their own bodies
fn lowest_riders(riders: &[(usize, Vec<V3>)], w: &World) -> f64 {
  let mut low = f64::MAX;
  for (b, pts) in riders {
    for p in pts {
      low = low.min(w.bodies[*b].world_point(*p).z);
    }
  }
  low
}

/// Lowest drawn point of the parts that move on the chassis: the front
/// wishbones and the two end rims of every coil spring
fn lowest_moving(arms: &[(usize, Vec<V3>)], w: &World) -> f64 {
  let mut low = lowest_riders(arms, w);
  let mut springs = 0;
  for j in &w.joints {
    if let JKind::Rod { la, lb, spring, .. } = &j.kind {
      // coil springs are soft; a rubber bushed rod is far stiffer
      if !matches!(spring, Some((k, _)) if *k > 0.0 && *k < 2.0e5) {
        continue;
      }
      springs += 1;
      let a = w.bodies[j.a].world_point(*la);
      let b = w.bodies[j.b].world_point(*lb);
      let axis = (b - a).norm();
      let drop = SPRING_R * (1.0 - axis.z * axis.z).max(0.0).sqrt();
      low = low.min(a.z.min(b.z) - drop);
    }
  }
  // one at each wheel: more or fewer means the test above picks wrong
  assert!(springs == 4, "found {springs} coil springs, not 4");
  low
}

/// Both end rims of every drawn drive line cylinder, in the chassis frame
/// as built, at every degree
fn rims(w: &World, car: &Car) -> Vec<V3> {
  let ch = &w.bodies[car.chassis];
  let mut out = Vec::new();
  for &(b, r, len) in &car.drawn {
    let centre = ch.local_point(w.bodies[b].pos);
    let axis = ch.rot.inv_rot(w.bodies[b].rot.rot(V3::Z));
    let u = axis.perp();
    for deg in 0..360 {
      let (s, c) = f64::from(deg).to_radians().sin_cos();
      let side = (u * c + axis.cross(u) * s) * r;
      for end in [-0.5, 0.5] {
        out.push(centre + axis * (end * len) + side);
      }
    }
  }
  out
}

fn drop(turn: Q, lift: f64) -> Outcome {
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
  // turn the whole assembly rigidly about the chassis, then raise it
  let pivot = w.bodies[car.chassis].pos;
  for b in w.bodies.iter_mut().skip(1) {
    b.pos = pivot + turn.rot(b.pos - pivot) + v3(0.0, 0.0, lift);
    b.rot = turn.mul(b.rot);
    b.ang = turn.rot(b.ang);
    b.update_inv_iw();
  }
  let dt = 1.0 / 120.0;
  let ctl = Controls {
    clutch: 1.0,
    brake: 1.0,
    ..Controls::default()
  };
  let model = Glb::read(CAR_GLB);
  let mut pts: Vec<V3> = JUDGED
    .iter()
    .flat_map(|name| model.triangles(name))
    .flatten()
    .collect();
  pts.extend(rims(&w, &car));
  // these meshes ride on a body of their own, without the node transform
  let arms: Vec<(usize, Vec<V3>)> = [
    (car.arm_lo[FL], "arm_lo_FL"),
    (car.arm_lo[FR], "arm_lo_FR"),
    (car.arm_hi[FL], "arm_hi_FL"),
    (car.arm_hi[FR], "arm_hi_FR"),
  ]
  .into_iter()
  .map(|(b, name)| {
    let pts = model.mesh_triangles(name).into_iter().flatten().collect();
    (b, pts)
  })
  .collect();
  let steel = wheel_steel(&model, &car);
  let judge = |w: &World, car: &Car| {
    lowest(&pts, w, car)
      .min(lowest_moving(&arms, w))
      .min(lowest_riders(&steel, w))
  };
  let mut sink = 0.0f64;
  let mut nearest = f64::MAX;
  let mut finite = true;
  for _ in 0..(6.0 / dt) as usize {
    car.apply(&mut w, ctl, dt);
    w.step(dt);
    let now = judge(&w, &car);
    nearest = nearest.min(now);
    sink = sink.max(-now);
    finite &= w.bodies.iter().all(|b| b.pos.len().is_finite());
  }
  let low = judge(&w, &car);
  let ch = &w.bodies[car.chassis];
  Outcome {
    sink,
    nearest,
    low,
    speed: ch.vel.len(),
    finite,
    chassis_z: ch.pos.z,
  }
}

fn main() {
  // the chassis starts 0.30 above ground, so turned cars need more room
  // name, turn, lift, and whether it ends up lying on the chassis
  let cases = [
    ("upright, from 0.5 m", Q::IDENT, 0.5, false),
    // high enough to bottom out on the belly and the drive line
    ("upright, from 3 m", Q::IDENT, 3.0, false),
    // lands on the wheels of one side, hard enough to reach their rims
    (
      "on two wheels, 6 m",
      Q::from_axis_angle(V3::X, 0.5),
      6.0,
      false,
    ),
    (
      "upside down",
      Q::from_axis_angle(V3::X, 2.0 * FRAC_PI_2),
      0.8,
      true,
    ),
    ("on its side", Q::from_axis_angle(V3::X, FRAC_PI_2), 1.0, false),
    ("nose first", Q::from_axis_angle(V3::Y, 1.1), 1.8, false),
    ("tail first", Q::from_axis_angle(V3::Y, -1.1), 1.8, false),
  ];
  let mut bad = 0;
  for (name, turn, lift, on_chassis) in cases {
    let o = drop(turn, lift);
    let ok = o.finite
      && o.sink < SINK_LIMIT
      && o.speed < 0.5
      && o.low > -REST_SINK
      && (!on_chassis || o.low < REST_GAP);
    if !ok {
      bad += 1;
    }
    println!(
      "{} {name:20} closest {:+7.1} mm, deepest {:5.1} mm, at rest \
       lowest point {:+7.1} mm, chassis z {:.3} m, speed {:.3} m/s, \
       finite {}",
      if ok { "ok " } else { "BAD" },
      1000.0 * o.nearest,
      1000.0 * o.sink,
      1000.0 * o.low,
      o.chassis_z,
      o.speed,
      o.finite
    );
  }
  println!("--- problems: {bad}");
  if bad > 0 {
    std::process::exit(1);
  }
}
