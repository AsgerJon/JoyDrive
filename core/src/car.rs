//! An early grand prix car assembled from rigid bodies and joints
//!
//! Frame: X forward, Y left, Z up. Wheels are numbered FL, FR, RL, RR.
//! Only the engine is a direct torque source. Everything after it is
//! mechanical: clutch, four speed gearbox, final drive, bevel
//! differential with a preload clutch pack, constant velocity couplings,
//! double wishbone suspension, rack and pinion steering and hub bearings
//! built from individual steel balls (or a hinge when far from rest).
use std::any::Any;
use std::f64::consts::{FRAC_PI_2, TAU};
use std::sync::Arc;

use crate::bearing::*;
use crate::body::*;
use crate::glb::*;
use crate::joint::*;
use crate::link_contact::*;
use crate::math::*;
use crate::mesh_contact::MeshContact;
use crate::rim_contact::RimContact;
use crate::terrain::*;
use crate::tire::*;
use crate::world::*;

pub const FL: usize = 0;
pub const FR: usize = 1;
pub const RL: usize = 2;
pub const RR: usize = 3;

#[derive(Clone, Copy, Debug, Default)]
pub struct Controls {
  pub throttle: f64,
  pub brake: f64,
  /// -1 right, +1 left
  pub steer: f64,
  /// 0 pedal up (engaged), 1 pedal down
  pub clutch: f64,
  /// 0 neutral, 1 to 4
  pub gear: i32,
  /// 0 off, 1 pulled hard; works the rear brakes
  pub handbrake: f64,
}

/// The one thing allowed to appear from nowhere: engine torque
pub struct Engine {
  pub fly: usize,
  pub chassis: usize,
  pub throttle: f64,
  pub rpm: f64,
  pub torque: f64,
  pub idle_rpm: f64,
  pub limit_rpm: f64,
  curve: Vec<(f64, f64)>,
}

impl Engine {
  /// An engine with a full throttle torque curve of (rpm, N m)
  pub fn new(
    fly: usize,
    chassis: usize,
    idle_rpm: f64,
    limit_rpm: f64,
    curve: Vec<(f64, f64)>,
  ) -> Engine {
    Engine {
      fly,
      chassis,
      throttle: 0.0,
      rpm: 0.0,
      torque: 0.0,
      idle_rpm,
      limit_rpm,
      curve,
    }
  }

  /// 1.5 litre supercharged straight eight, about 350 hp at 7500 rpm
  pub fn gp1500(fly: usize, chassis: usize) -> Engine {
    Engine::new(
      fly,
      chassis,
      1400.0,
      8000.0,
      vec![
        (0.0, 120.0),
        (1000.0, 140.0),
        (2000.0, 200.0),
        (3000.0, 262.0),
        (4000.0, 312.0),
        (5000.0, 350.0),
        (6000.0, 362.0),
        (7000.0, 348.0),
        (7500.0, 335.0),
        (8000.0, 300.0),
        (9000.0, 200.0),
      ],
    )
  }

  fn curve_at(&self, rpm: f64) -> f64 {
    let c = &self.curve;
    if rpm <= c[0].0 {
      return c[0].1;
    }
    for i in 1..c.len() {
      if rpm <= c[i].0 {
        let t = (rpm - c[i - 1].0) / (c[i].0 - c[i - 1].0);
        return c[i - 1].1 + t * (c[i].1 - c[i - 1].1);
      }
    }
    c[c.len() - 1].1
  }
}

impl Element for Engine {
  fn pre_substep(&mut self, bs: &mut [Body], _h: f64) {
    let axis = bs[self.fly].rot.rot(V3::Z);
    let w = bs[self.fly].ang.dot(axis);
    let rpm = w * 60.0 / TAU;
    self.rpm = rpm;
    let drag = -(15.0 + 0.006 * rpm.abs()) * rpm.signum();
    let thr = clamp(self.throttle, 0.0, 1.0);
    let mut t = thr * self.curve_at(rpm.max(0.0)) + (1.0 - thr) * drag;
    if rpm < self.idle_rpm {
      t += clamp(0.25 * (self.idle_rpm - rpm), 0.0, 140.0);
    }
    if rpm > self.limit_rpm && t > 0.0 {
      t *= clamp((self.limit_rpm + 150.0 - rpm) / 150.0, 0.0, 1.0);
    }
    self.torque = t;
    bs[self.fly].storque += axis * t;
    bs[self.chassis].storque -= axis * t;
  }
  fn as_any(&mut self) -> &mut dyn Any {
    self
  }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Lod {
  Balls,
  Hinge,
}

pub struct Car {
  pub chassis: usize,
  pub fly: usize,
  pub input: usize,
  pub lay: usize,
  pub main: usize,
  pub free: [usize; 6],
  pub carrier: usize,
  pub side: [usize; 2],
  pub pin: [usize; 2],
  pub wheel: [usize; 4],
  pub upright: [usize; 4],
  pub arm_lo: [usize; 4],
  pub arm_hi: [usize; 4],
  pub rack: usize,
  pub steer_body: usize,
  /// Bearing element indices, two per wheel
  pub bearings: Vec<usize>,
  pub hub_hinge: [usize; 4],
  pub clutch_j: usize,
  pub sel_j: [usize; 6],
  pub brake_j: [usize; 4],
  pub lsd_j: usize,
  pub servo_j: usize,
  pub engine_el: usize,
  /// Element for ground contact with what is drawn on the chassis
  pub skin_el: usize,
  /// Elements for ground contact of the front wishbones and of the coil
  /// springs: bin/hullcheck shows that these can leave the rest of the
  /// contact hull
  pub wishbone_els: Vec<usize>,
  pub spring_el: usize,
  /// Elements for the hard contact of each wheel's rim and brake disc,
  /// met once the tyre has given way that far
  pub rim_els: [usize; 4],
  /// Elements for ground contact of the uprights and the wheel spinners,
  /// which the ground can reach once a tyre has given way
  pub upright_els: [usize; 4],
  pub spinner_els: [usize; 4],
  /// Drive line parts as drawn: body, radius, length about its local Z
  pub drawn: Vec<(usize, f64, f64)>,
  pub tire_el: [usize; 4],
  pub lod: Lod,
  /// Gear currently locked to the main shaft, 0 for neutral
  pub engaged: i32,
  pub synced: bool,
  pub spec: CarSpec,
  pub ctl: Controls,
  /// The two arms of a front anti-roll bar, on the new car
  pub bar: Option<[usize; 2]>,
  /// The new car's brakes, whose parts do the braking. None on the old
  /// car, whose brake control sets each wheel's brake torque outright
  pub brakes: Option<Box<crate::brakes::BrakeSystem>>,
  /// The grip of a starting handle that swings free, on the new car, for
  /// the wind to push
  pub crank: Option<CrankGrip>,
  /// Local outline points of the wishbones, for drawing
  pub arm_pts: Vec<(usize, f64, Vec<V3>)>,
  /// Air movement, stepped each control update
  pub wind: crate::env::Wind,
  /// For the new car: how each part of its model sits on the bodies. None
  /// for the old car, which the server describes itself
  pub look: Option<Box<crate::naked::Look>>,
  /// The new car's clutch, whose parts set what the disc can carry. None
  /// on the old car, whose clutch control sets that outright
  pub clutch: Option<Box<crate::clutch::ClutchSystem>>,
  /// The element that works the new car's gearbox. None on the old car,
  /// whose gears are picked by number
  pub gearbox: Option<usize>,
  /// The new car's torsion damper in the clutch's disc: the element, and
  /// the hub's body, which the disc turns through it
  pub damper: Option<(usize, usize)>,
}

/// A point of a swinging part that the air pushes across the car
#[derive(Clone, Copy, Debug)]
pub struct CrankGrip {
  pub body: usize,
  /// In that body's frame
  pub at: V3,
  /// Drag coefficient times area, m^2
  pub drag_area: f64,
}

#[derive(Clone, Debug)]
pub struct CarSpec {
  pub wheelbase_front: f64,
  pub wheelbase_rear: f64,
  pub clutch_torque: f64,
  pub brake_front: f64,
  pub brake_rear: f64,
  /// What the handbrake adds at each rear wheel when pulled hard, N m
  pub handbrake: f64,
  /// Engine throttle opening at places of the pedal, both 0 to 1; empty
  /// where the pedal opens the throttle one to one
  pub throttle_map: Vec<(f64, f64)>,
  pub lsd_preload: f64,
  pub max_steer_wheel: f64,
  pub tooth: GearTeeth,
  /// Rolling radius of the wheels, for what the driver reckons with
  pub r_front: f64,
  pub r_rear: f64,
  /// Road wheel angle at full steering lock, for the same
  pub road_lock: f64,
  /// Drag area, m^2, side force area times its slope, m^2, and where the
  /// side force acts, from the chassis body's centre of mass
  pub cd_area: f64,
  pub side_area: f64,
  pub side_at: V3,
  /// Engine speeds the driver changes gear by
  pub shifts: Shifts,
  /// The share of the planned speeds the autopilot goes for
  pub auto_pace: f64,
  /// Whether the autopilot also eases the brakes when the rear wheels near
  /// locking, as it always does for the front ones
  pub watch_rear_lock: bool,
  /// How long the driver waits for a gear to go in before letting the
  /// clutch up regardless, s
  pub shift_wait: f64,
  /// What the driver knows of the clutch: the pedal's place, 0 to 1, below
  /// which the disc begins to carry, and what it carries with the pedal
  /// up, N m. With the bite at 1 the pedal works over its whole travel
  pub clutch_bite: f64,
  pub clutch_full: f64,
  /// For a standing start with the clutch slipped to hold the engine's
  /// speed: that speed, rpm, and the torque the engine gives there, N m.
  /// Without it the clutch is let up at a set rate
  pub launch: Option<(f64, f64)>,
}

#[derive(Clone, Copy, Debug)]
pub struct Shifts {
  /// Change up above this at first, and above the second ever after
  pub first_up: f64,
  pub up: f64,
  /// Change down below this
  pub down: f64,
  /// Or, braking, below the second if the lower gear would turn the engine
  /// slower than the first
  pub braking: (f64, f64),
  /// Never into a gear that would turn the engine faster than this
  pub most: f64,
}

#[derive(Clone, Debug)]
pub struct GearTeeth {
  pub input: f64,
  pub lay_in: f64,
  pub lay: [f64; 6],
  pub free: [f64; 6],
  pub pinion: f64,
  pub ring: f64,
  pub side: f64,
  pub dpin: f64,
}

impl Default for CarSpec {
  fn default() -> CarSpec {
    CarSpec {
      wheelbase_front: 1.20,
      wheelbase_rear: 1.30,
      clutch_torque: 800.0,
      brake_front: 1100.0,
      brake_rear: 750.0,
      handbrake: 0.0,
      throttle_map: Vec::new(),
      lsd_preload: 140.0,
      max_steer_wheel: 6.0,
      r_front: 0.37,
      r_rear: 0.40,
      road_lock: 0.42,
      cd_area: 0.73,
      side_area: 1.5,
      side_at: v3(-0.25, 0.0, 0.15),
      shifts: Shifts {
        first_up: 7200.0,
        up: 7100.0,
        down: 4000.0,
        braking: (7000.0, 5600.0),
        most: 7600.0,
      },
      auto_pace: 0.97,
      watch_rear_lock: false,
      shift_wait: 0.3,
      clutch_bite: 1.0,
      clutch_full: 0.0,
      launch: None,
      tooth: GearTeeth {
        input: 24.0,
        lay_in: 36.0,
        // five forward gears, then reverse (index 5) which meshes through
        // an idler, so its teeth are fitted with the opposite sense
        lay: [30.0, 30.0, 30.0, 30.0, 30.0, 30.0],
        free: [59.0, 46.0, 35.0, 27.0, 21.0, 50.0],
        pinion: 10.0,
        ring: 37.0,
        side: 16.0,
        dpin: 10.0,
      },
    }
  }
}

impl CarSpec {
  /// The engine throttle's opening with the pedal at p, both 0 to 1
  pub fn opening(&self, p: f64) -> f64 {
    let map = &self.throttle_map;
    if map.is_empty() {
      return p;
    }
    let p = clamp(p, map[0].0, map[map.len() - 1].0);
    for pair in map.windows(2) {
      let ((a, x), (b, y)) = (pair[0], pair[1]);
      if p <= b {
        return x + (p - a) / (b - a) * (y - x);
      }
    }
    map[map.len() - 1].1
  }

  /// Overall ratio of a gear including the final drive
  pub fn overall(&self, g: usize) -> f64 {
    let t = &self.tooth;
    (t.lay_in / t.input) * (t.free[g] / t.lay[g]) * (t.ring / t.pinion)
  }
}

/// Index of a gear in the box: 1 to 5 forward, -1 reverse (the sixth pair)
pub fn gear_index(g: i32) -> usize {
  if g < 0 {
    5
  } else {
    (g - 1) as usize
  }
}

pub struct Frame {
  pub origin: V3,
  pub q: Q,
}

impl Frame {
  pub fn p(&self, x: f64, y: f64, z: f64) -> V3 {
    self.origin + self.q.rot(v3(x, y, z))
  }
  pub fn d(&self, v: V3) -> V3 {
    self.q.rot(v)
  }
}

/// How a rod joint is drawn between its two ends: its kind and its radius.
/// The server sends the radius, and contact uses the same one
pub fn drawn_link(spring: Option<(f64, f64)>) -> (&'static str, f64) {
  match spring {
    Some((k, _)) if k >= 2.0e5 => ("rod", 0.012),
    Some((k, _)) if k > 0.0 => ("spring", 0.030),
    Some(_) => ("damper", 0.020),
    None => ("rod", 0.012),
  }
}

/// Meshes of the front wishbones, each on its own body: wheel and mesh name
const WISHBONES: [(usize, &str); 4] = [
  (FL, "arm_lo_FL"),
  (FR, "arm_lo_FR"),
  (FL, "arm_hi_FL"),
  (FR, "arm_hi_FR"),
];

/// Meshes of the car model that ride rigidly on the chassis
const CHASSIS_MESHES: [&str; 6] = [
  "car_body",
  "steer_rim",
  "driver_head",
  "driver_torso",
  "driver_legs",
  "gear_lever",
];

/// Sides of a drawn cylinder, the radial_segments of godot/main.gd
const CYL_SIDES: usize = 24;

/// The sizes at which the drive line is drawn. The contact surface comes
/// from the same list, so what shows is what can touch
fn drive_line(
  teeth: &GearTeeth,
  single: [usize; 6],
  free: &[usize; 6],
  side: &[usize; 2],
  pin: &[usize; 2],
) -> Vec<(usize, f64, f64)> {
  let [fly, input, lay, main, carrier, steer] = single;
  let mut out = vec![
    (fly, 0.14, 0.05),
    (input, 0.03, 1.9),
    (lay, 0.03, 0.28),
    (main, 0.03, 0.28),
    (carrier, 0.11, 0.05),
    (steer, 0.012, 0.25),
  ];
  for g in 0..6 {
    out.push((free[g], 0.03 + 0.0012 * teeth.free[g], 0.018));
  }
  for k in 0..2 {
    out.push((side[k], 0.05, 0.03));
    out.push((pin[k], 0.025, 0.04));
  }
  out
}

/// Where the turning parts between the engine and the half shafts sit, in
/// the car's frame, and the weight of the engine's rotating assembly
pub struct DriveLayout {
  pub fly: V3,
  pub input: V3,
  pub lay: V3,
  pub main: V3,
  pub free: [V3; 6],
  pub carrier: V3,
  pub side: [V3; 2],
  pub pin: [V3; 2],
  pub fly_mass: f64,
  pub fly_inertia: f64,
}

/// The bodies and joints that make up the drive line
pub struct DriveTrain {
  pub fly: usize,
  pub input: usize,
  pub lay: usize,
  pub main: usize,
  pub free: [usize; 6],
  pub carrier: usize,
  pub side: [usize; 2],
  pub pin: [usize; 2],
  pub clutch_j: usize,
  pub sel_j: [usize; 6],
  pub lsd_j: usize,
}

/// Engine shaft, clutch, gearbox, final drive and bevel differential
pub fn drive_train(
  w: &mut World,
  f: &Frame,
  chassis: usize,
  spec: &CarSpec,
  at: &DriveLayout,
) -> DriveTrain {
  let qx = f.q.mul(Q::from_axis_angle(V3::Y, FRAC_PI_2));
  let qy = f.q.mul(Q::from_axis_angle(V3::X, -FRAC_PI_2));
  let (ex, ey) = (f.d(V3::X), f.d(V3::Y));
  let t = spec.tooth.clone();
  let place = |p: V3| f.p(p.x, p.y, p.z);

  // engine rotating assembly, clutch, shafts
  let fly = add_shaft(
    w,
    "flywheel",
    place(at.fly),
    qx,
    at.fly_mass,
    at.fly_inertia,
  );
  let input = add_shaft(w, "input", place(at.input), qx, 8.0, 0.010);
  let lay = add_shaft(w, "lay", place(at.lay), qx, 5.0, 0.004);
  let main = add_shaft(w, "main", place(at.main), qx, 4.0, 0.003);
  let mut free = [0usize; 6];
  for g in 0..6 {
    let p = place(at.free[g]);
    free[g] = add_shaft(w, &format!("gear{}", g + 1), p, qx, 0.6, 0.0015);
  }
  let carrier = add_shaft(w, "carrier", place(at.carrier), qy, 9.0, 0.04);
  let mut side = [0usize; 2];
  let mut pin = [0usize; 2];
  for k in 0..2 {
    side[k] = add_shaft(
      w,
      if k == 0 { "side_l" } else { "side_r" },
      place(at.side[k]),
      qy,
      1.5,
      0.004,
    );
  }
  for k in 0..2 {
    pin[k] = add_shaft(
      w,
      if k == 0 { "dpin1" } else { "dpin2" },
      place(at.pin[k]),
      qx,
      0.3,
      0.0004,
    );
  }
  // hinge everything to the chassis on its axis
  let hinge_ch = |w: &mut World, b: usize, ax: V3| {
    let p = w.bodies[b].pos;
    let j = Joint::hinge(&w.bodies, chassis, b, p, ax);
    w.add_joint(j);
  };
  for &b in [fly, input, lay, main].iter() {
    hinge_ch(w, b, ex);
  }
  for &b in free.iter() {
    hinge_ch(w, b, ex);
  }
  hinge_ch(w, carrier, ey);
  hinge_ch(w, side[0], ey);
  hinge_ch(w, side[1], ey);
  for &b in pin.iter() {
    let p = w.bodies[b].pos;
    let j = Joint::hinge(&w.bodies, carrier, b, p, ex);
    w.add_joint(j);
  }

  // clutch and gear train
  let j = Joint::lock(&w.bodies, fly, input, NONE, ex, ex, 0.0);
  let clutch_j = w.add_joint(j);
  let mesh = |w: &mut World,
              a: usize,
              b: usize,
              c: usize,
              ax: V3,
              bx: V3,
              ra: f64,
              rb: f64| {
    let j = Joint::gear(&w.bodies, a, b, c, ax, bx, ra, rb);
    w.add_joint(j);
  };
  mesh(w, input, lay, chassis, ex, ex, t.input, t.lay_in);
  let mut sel_j = [0usize; 6];
  for g in 0..6 {
    // reverse runs through an idler: same sense instead of opposite
    let teeth = if g == 5 { -t.free[g] } else { t.free[g] };
    mesh(w, lay, free[g], chassis, ex, ex, t.lay[g], teeth);
    let j = Joint::lock(&w.bodies, free[g], main, NONE, ex, ex, 0.0);
    sel_j[g] = w.add_joint(j);
  }
  // final drive: pinion on the main shaft, ring on the carrier
  mesh(w, main, carrier, chassis, ex, -ey, t.pinion, t.ring);
  // bevel differential
  for (ks, s) in side.iter().enumerate() {
    for (kp, p) in pin.iter().enumerate() {
      let sg = match (ks, kp) {
        (0, 0) | (1, 1) => 1.0,
        _ => -1.0,
      };
      mesh(w, *s, *p, carrier, ey, ex, t.side, sg * t.dpin);
    }
  }
  let j =
    Joint::lock(&w.bodies, side[0], side[1], NONE, ey, ey, spec.lsd_preload);
  let lsd_j = w.add_joint(j);
  DriveTrain {
    fly,
    input,
    lay,
    main,
    free,
    carrier,
    side,
    pin,
    clutch_j,
    sel_j,
    lsd_j,
  }
}

/// All that is drawn rigidly on the chassis, as triangles in its frame:
/// the model's own meshes at their drawn pose, then the drive line
/// cylinders. A cylinder looks the same however it has spun, so they ride
/// on the chassis here; ground friction on them does not reach the shafts
fn chassis_surface(
  bs: &[Body],
  chassis: usize,
  drawn: &[(usize, f64, f64)],
) -> Vec<[V3; 3]> {
  let model = Glb::read(CAR_GLB);
  let mut out = Vec::new();
  for name in CHASSIS_MESHES {
    out.extend(model.triangles(name));
  }
  for &(b, r, len) in drawn {
    let centre = bs[chassis].local_point(bs[b].pos);
    let axis = bs[chassis].rot.inv_rot(bs[b].rot.rot(V3::Z));
    let u = axis.perp();
    let v = axis.cross(u);
    let rim = |end: f64, k: usize| {
      let (s, c) = (TAU * k as f64 / CYL_SIDES as f64).sin_cos();
      centre + axis * (end * len) + (u * c + v * s) * r
    };
    for k in 0..CYL_SIDES {
      let (a0, a1) = (rim(-0.5, k), rim(-0.5, k + 1));
      let (b0, b1) = (rim(0.5, k), rim(0.5, k + 1));
      out.push([a0, a1, b1]);
      out.push([a0, b1, b0]);
      out.push([centre - axis * (0.5 * len), a1, a0]);
      out.push([centre + axis * (0.5 * len), b0, b1]);
    }
  }
  out
}

pub(crate) fn add_shaft(
  w: &mut World,
  name: &str,
  pos: V3,
  rot: Q,
  mass: f64,
  spin_inertia: f64,
) -> usize {
  let i = spin_inertia;
  w.add_body(
    Body::new(name, pos)
      .with_rot(rot)
      .with_mass(mass, v3(i, i, i)),
  )
}

impl Car {
  /// An empty shell used while a simulation is being put together
  pub fn build_placeholder() -> Car {
    Car {
      chassis: 0,
      fly: 0,
      input: 0,
      lay: 0,
      main: 0,
      free: [0; 6],
      carrier: 0,
      side: [0; 2],
      pin: [0; 2],
      wheel: [0; 4],
      upright: [0; 4],
      arm_lo: [0; 4],
      arm_hi: [0; 4],
      rack: 0,
      steer_body: 0,
      bearings: vec![],
      hub_hinge: [0; 4],
      clutch_j: 0,
      sel_j: [0; 6],
      brake_j: [0; 4],
      lsd_j: 0,
      servo_j: 0,
      engine_el: 0,
      skin_el: 0,
      wishbone_els: vec![],
      spring_el: 0,
      rim_els: [0; 4],
      upright_els: [0; 4],
      spinner_els: [0; 4],
      drawn: vec![],
      tire_el: [0; 4],
      lod: Lod::Balls,
      engaged: 0,
      synced: true,
      spec: CarSpec::default(),
      ctl: Controls::default(),
      bar: None,
      crank: None,
      brakes: None,
      arm_pts: vec![],
      wind: crate::env::Wind::calm(),
      look: None,
      clutch: None,
      gearbox: None,
      damper: None,
    }
  }

  pub fn build(
    w: &mut World,
    origin: V3,
    yaw: f64,
    surface: Surface,
    spec: CarSpec,
  ) -> Car {
    Car::build_on(w, origin, yaw, surface, Arc::new(Terrain::flat()), spec)
  }

  /// Build on a terrain. Body 0 of the world is taken to be the ground.
  pub fn build_on(
    w: &mut World,
    origin: V3,
    yaw: f64,
    surface: Surface,
    terrain: Arc<Terrain>,
    spec: CarSpec,
  ) -> Car {
    let f = Frame {
      origin,
      q: Q::from_axis_angle(V3::Z, yaw),
    };
    let qy = f.q.mul(Q::from_axis_angle(V3::X, -FRAC_PI_2));
    let (ex, ey, ez) = (f.d(V3::X), f.d(V3::Y), f.d(V3::Z));

    // no collision shape: the chassis meets the ground only through points
    // on its visible surfaces, added further down
    let ch = Body::new("chassis", f.p(0.0, 0.0, 0.30))
      .with_rot(f.q)
      .with_mass(540.0, v3(120.0, 560.0, 600.0));
    let chassis = w.add_body(ch);
    let shaft_z = 0.24;
    let at = |x: f64, y: f64, z: f64| v3(x, y, z);
    let layout = DriveLayout {
      fly: at(0.75, 0.0, 0.30),
      input: at(-0.2, 0.0, 0.30),
      lay: at(-1.05, 0.07, shaft_z),
      main: at(-1.05, 0.0, shaft_z),
      free: std::array::from_fn(|g| {
        at(-1.05 + 0.03 * (g as f64 - 2.5), 0.0, shaft_z)
      }),
      carrier: at(-1.30, 0.0, shaft_z),
      side: [at(-1.30, 0.12, shaft_z), at(-1.30, -0.12, shaft_z)],
      pin: [at(-1.25, 0.0, shaft_z), at(-1.35, 0.0, shaft_z)],
      fly_mass: 25.0,
      fly_inertia: 0.12,
    };
    let DriveTrain {
      fly,
      input,
      lay,
      main,
      free,
      carrier,
      side,
      pin,
      clutch_j,
      sel_j,
      lsd_j,
    } = drive_train(w, &f, chassis, &spec, &layout);

    // four corners
    let mut wheel = [0usize; 4];
    let mut upright = [0usize; 4];
    let mut arm_lo = [0usize; 4];
    let mut arm_hi = [0usize; 4];
    let mut bearings = Vec::new();
    let mut hub_hinge = [0usize; 4];
    let mut brake_j = [0usize; 4];
    let mut tire_el = [0usize; 4];
    let mut arm_pts: Vec<(usize, f64, Vec<V3>)> = Vec::new();
    let mut lo_edge = [(V3::ZERO, V3::ZERO); 4];
    // steering gear
    let xr = spec.wheelbase_front - 0.14;
    let rack = w.add_body(
      Body::new("rack", f.p(xr, 0.0, 0.30))
        .with_rot(f.q)
        .with_mass(3.0, v3(0.05, 0.05, 0.05)),
    );
    let steer_body =
      add_shaft(w, "steering_wheel", f.p(xr, 0.0, 0.34), f.q, 1.5, 0.03);
    let servo_j = {
      let p = w.bodies[rack].pos;
      let j = Joint::slider(&w.bodies, chassis, rack, p, ey);
      w.add_joint(j);
      let p = w.bodies[steer_body].pos;
      let mut j = Joint::hinge(&w.bodies, chassis, steer_body, p, ez);
      j.hinge_mut().servo = Some(Servo {
        target: 0.0,
        k: 400.0,
        c: 40.0,
        max_torque: 160.0,
      });
      let servo_j = w.add_joint(j);
      let j = Joint::rack_pinion(
        &w.bodies, rack, steer_body, chassis, -ey, ez, 0.010,
      );
      w.add_joint(j);
      servo_j
    };
    for k in 0..4 {
      let front = k < 2;
      let sy = if k % 2 == 0 { 1.0 } else { -1.0 };
      let xw = if front {
        spec.wheelbase_front
      } else {
        -spec.wheelbase_rear
      };
      let (rad, width) = if front { (0.375, 0.14) } else { (0.405, 0.19) };
      let wc = f.p(xw, sy * 0.65, rad);
      let (wm, wi) = if front { (12.0, 0.65) } else { (15.0, 0.95) };
      let wname = ["wheel_FL", "wheel_FR", "wheel_RL", "wheel_RR"][k];
      wheel[k] = w.add_body(
        Body::new(wname, wc)
          .with_rot(qy)
          .with_mass(wm, v3(0.5 * wi, 0.5 * wi, wi)),
      );
      let uname =
        ["upright_FL", "upright_FR", "upright_RL", "upright_RR"][k];
      upright[k] = w.add_body(
        Body::new(uname, wc)
          .with_rot(qy)
          .with_mass(4.0, v3(0.03, 0.03, 0.03)),
      );
      // ball joints sit just inboard of the tyre, on the upright
      let yi = 0.65 - 0.5 * width - 0.025;
      let lb = f.p(xw, sy * yi, rad - 0.20);
      let ub = f.p(xw, sy * (yi - 0.025), rad + 0.17);
      let hub_in = wc - ey * (sy * 0.095);
      let lname = ["arm_lo_FL", "arm_lo_FR", "arm_lo_RL", "arm_lo_RR"][k];
      let hname = ["arm_hi_FL", "arm_hi_FR", "arm_hi_RL", "arm_hi_RR"][k];
      let (sa, sb, k_s, c_s);
      if front {
        let lp1 = f.p(xw + 0.24, sy * 0.16, rad - 0.18);
        let lp2 = f.p(xw - 0.24, sy * 0.16, rad - 0.18);
        let up1 = f.p(xw + 0.14, sy * 0.30, rad + 0.14);
        let up2 = f.p(xw - 0.14, sy * 0.30, rad + 0.14);
        lo_edge[k] = (lp1, lb);
        arm_lo[k] = w.add_body(
          Body::new(lname, (lp1 + lp2 + lb * 2.0) * 0.25)
            .with_rot(f.q)
            .with_mass(2.4, v3(0.02, 0.02, 0.02)),
        );
        arm_hi[k] = w.add_body(
          Body::new(hname, (up1 + up2 + ub * 2.0) * 0.25)
            .with_rot(f.q)
            .with_mass(1.8, v3(0.02, 0.02, 0.02)),
        );
        for (arm, pts) in
          [(arm_lo[k], [lp1, lb, lp2]), (arm_hi[k], [up1, ub, up2])]
        {
          let loc: Vec<V3> =
            pts.iter().map(|p| w.bodies[arm].local_point(*p)).collect();
          arm_pts.push((arm, 0.011, loc));
        }
        let j = Joint::hinge(&w.bodies, chassis, arm_lo[k], lp1, lp2 - lp1);
        w.add_joint(j);
        let j = Joint::hinge(&w.bodies, chassis, arm_hi[k], up1, up2 - up1);
        w.add_joint(j);
        let j = Joint::ball(&w.bodies, arm_lo[k], upright[k], lb);
        w.add_joint(j);
        let j = Joint::ball(&w.bodies, arm_hi[k], upright[k], ub);
        w.add_joint(j);
        // tie rod from the rack
        let tie_out = f.p(xw - 0.14, sy * yi, rad - 0.10);
        let inner = f.p(xr, sy * 0.20, rad - 0.10);
        let j = Joint::rod(&w.bodies, rack, upright[k], inner, tie_out);
        w.add_joint(j);
        let ul: Vec<V3> = [lb, hub_in, ub, tie_out]
          .iter()
          .map(|p| w.bodies[upright[k]].local_point(*p))
          .collect();
        arm_pts.push((upright[k], 0.014, vec![ul[0], ul[1], ul[2]]));
        arm_pts.push((upright[k], 0.010, vec![ul[1], ul[3]]));
        // coilover on the lower arm, on a spring perch: a cross bar
        // welded between the two legs so the coilover touches real steel
        let t = 0.72;
        let c1 = lp1 + (lb - lp1) * t;
        let c2 = lp2 + (lb - lp2) * t;
        sa = (c1 + c2) * 0.5;
        sb = f.p(xw, sy * 0.26, rad + 0.18);
        let loc: Vec<V3> = [c1, c2]
          .iter()
          .map(|p| w.bodies[arm_lo[k]].local_point(*p))
          .collect();
        arm_pts.push((arm_lo[k], 0.011, loc));
        k_s = 100_000.0;
        c_s = 4_700.0;
      } else {
        // Rear: the Lotus 12 "Chapman strut". A tall spring strut is part
        // of the hub carrier and slides on a damper rod pinned to the
        // chassis; the fixed length half-shaft, with a universal joint at
        // each end, is the only lateral link; one forward radius arm takes
        // the fore and aft loads and the brake torque. No wishbones.
        let t_top = f.p(xw, sy * 0.40, rad + 0.46);
        let h_end = f.p(xw, sy * 0.535, rad);
        let p_in = f.p(xw, sy * 0.12, 0.24);
        let r_o = f.p(xw + 0.28, sy * yi, rad - 0.09);
        let r_i = f.p(xw + 0.78, sy * 0.06, rad - 0.17);
        let sname = ["strut_FL", "strut_FR", "strut_RL", "strut_RR"][k];
        let strut = w.add_body(
          Body::new(sname, t_top)
            .with_rot(f.q)
            .with_mass(1.0, v3(0.004, 0.004, 0.004)),
        );
        arm_lo[k] = strut;
        arm_hi[k] = strut;
        lo_edge[k] = (t_top, ub);
        let j =
          Joint::hinge(&w.bodies, chassis, strut, t_top, f.q.rot(V3::X));
        w.add_joint(j);
        let axis = t_top - ub;
        let j = Joint::slider(&w.bodies, strut, upright[k], ub, axis);
        w.add_joint(j);
        // the half-shaft as a rigid lateral link
        let j = Joint::rod(&w.bodies, chassis, upright[k], p_in, h_end);
        w.add_joint(j);
        // rubber bushed radius arm: a stiff spring so that it does not
        // fight the hinged strut top over the fore and aft position
        let l_r = (r_i - r_o).len();
        let j = Joint::spring_damper(
          &w.bodies, chassis, upright[k], r_i, r_o, l_r, 250_000.0, 2_500.0,
        );
        w.add_joint(j);
        let ul = |p: V3| w.bodies[upright[k]].local_point(p);
        let (a1, a2, a3) = (ul(hub_in), ul(ub), ul(r_o));
        arm_pts.push((upright[k], 0.014, vec![a1, a2]));
        arm_pts.push((upright[k], 0.010, vec![a1, a3]));
        let a4 = ul(h_end);
        arm_pts.push((upright[k], 0.012, vec![a1, a4]));
        sa = ub;
        sb = t_top;
        k_s = 73_000.0;
        c_s = 3_400.0;
      }
      // the shock towers and outriggers welded to the chassis are part
      // of the car_body mesh, so only moving parts are outlined here
      if !front {
        // the strut tube itself, from the top eye down into the sleeve of
        // the upright. It stops short of the lower joint: a tail showing
        // below the boot would lie inside the brace to the hub. This end
        // stays hidden from 80 mm of droop to about 100 mm of bump
        let dir = (ub - sb).norm();
        let tip = ub - dir * 0.03;
        let st = arm_lo[k];
        let loc: Vec<V3> = [sb, tip]
          .iter()
          .map(|p| w.bodies[st].local_point(*p))
          .collect();
        arm_pts.push((st, 0.016, loc));
      }
      let l0 = (sb - sa).len();
      let j = Joint::spring_damper(
        &w.bodies,
        if front { arm_lo[k] } else { upright[k] },
        chassis,
        sa,
        sb,
        l0 + 0.035,
        k_s,
        c_s,
      );
      w.add_joint(j);
      // hub: hinge for the far LOD
      let j = Joint::hinge(&w.bodies, upright[k], wheel[k], wc, ey);
      let hj = w.add_joint(j);
      w.joints[hj].enabled = false;
      hub_hinge[k] = hj;
      // two ball bearings, upright is the stationary outer race
      for off in [-0.06, 0.06] {
        let c = wc + ey * off;
        let e = Bearing::build(
          w,
          BearingSpec::b6208(),
          wheel[k],
          upright[k],
          off,
          off,
          c,
          &format!("hub{}", k),
        );
        bearings.push(e);
      }
      // brake between wheel and upright
      let j =
        Joint::lock(&w.bodies, upright[k], wheel[k], NONE, ey, ey, 0.0);
      brake_j[k] = w.add_joint(j);
      // constant velocity coupling on the driven pair
      if !front {
        let s = side[if sy > 0.0 { 0 } else { 1 }];
        let j =
          Joint::gear(&w.bodies, s, wheel[k], chassis, ey, -ey, 1.0, 1.0);
        w.add_joint(j);
      }
      let spec_t = TireSpec::racing(rad, width);
      let el = w.add_element(Box::new(
        Tire::new(wheel[k], spec_t, surface.clone())
          .with_terrain(terrain.clone()),
      ));
      tire_el[k] = el;
    }
    // anti roll bars: two lever halves on the chassis, joined by a torsion
    // spring, each lever linked to its lower wishbone by a drop link
    let bar_k = [1500.0, 1000.0];
    for axle in 0..1 {
      let mut halves = [0usize; 2];
      for side in 0..2 {
        let k = axle * 2 + side;
        let (lp1, lb) = lo_edge[k];
        let pa = lp1 + (lb - lp1) * 0.35;
        let tip = pa + ez * 0.13;
        let hp = tip - ex * 0.12;
        let name = ["arb_FL", "arb_FR", "arb_RL", "arb_RR"][k];
        let bar = w.add_body(
          Body::new(name, hp)
            .with_rot(f.q)
            .with_mass(0.8, v3(0.004, 0.004, 0.004)),
        );
        let j = Joint::hinge(&w.bodies, chassis, bar, hp, ey);
        w.add_joint(j);
        let j = Joint::rod(&w.bodies, bar, arm_lo[k], tip, pa);
        w.add_joint(j);
        let loc: Vec<V3> = [hp, tip]
          .iter()
          .map(|p| w.bodies[bar].local_point(*p))
          .collect();
        arm_pts.push((bar, 0.009, loc));
        halves[side] = bar;
      }
      w.add_element(Box::new(TorsionBar {
        chassis,
        a: halves[0],
        b: halves[1],
        k: bar_k[axle],
        c: 2.0,
      }));
    }
    // parts the front end draws as plain cylinders, at these sizes
    let drawn = drive_line(
      &spec.tooth,
      [fly, input, lay, main, carrier, steer_body],
      &free,
      &side,
      &pin,
    );
    // flat or uneven, the ground meets exactly what is drawn
    let skin = chassis_surface(&w.bodies, chassis, &drawn);
    let contact =
      MeshContact::new(w, chassis, 0, terrain.clone(), skin, 0.4);
    let skin_el = w.add_element(Box::new(contact));
    let model = Glb::read(CAR_GLB);
    let mut wishbone_els = Vec::new();
    for (k, name) in WISHBONES {
      let body = if name.starts_with("arm_lo") {
        arm_lo[k]
      } else {
        arm_hi[k]
      };
      // the front end places this mesh at its body, as it stands in file
      let tris = model.mesh_triangles(name);
      let c = MeshContact::new(w, body, 0, terrain.clone(), tris, 0.4);
      wishbone_els.push(w.add_element(Box::new(c)));
    }
    let springs: Vec<Link> = w
      .joints
      .iter()
      .filter_map(|j| match j.kind {
        JKind::Rod { la, lb, spring, .. } => {
          let (kind, r) = drawn_link(spring);
          (kind == "spring").then_some(Link {
            a: j.a,
            la,
            b: j.b,
            lb,
            r,
          })
        }
        _ => None,
      })
      .collect();
    let c = LinkContact::new(w, 0, terrain.clone(), springs, 0.4);
    let spring_el = w.add_element(Box::new(c));
    let mut rim_els = [0usize; 4];
    let mut upright_els = [0usize; 4];
    let mut spinner_els = [0usize; 4];
    for k in 0..4 {
      let corner = ["FL", "FR", "RL", "RR"][k];
      let side = if k % 2 == 0 { "L" } else { "R" };
      for (els, body, mesh) in [
        (&mut upright_els, upright[k], format!("upright_{corner}")),
        (&mut spinner_els, wheel[k], format!("spinner_{side}")),
      ] {
        let tris = model.mesh_triangles(&mesh);
        let c = MeshContact::new(w, body, 0, terrain.clone(), tris, 0.4);
        els[k] = w.add_element(Box::new(c));
      }
      // the meshes the front end puts on this wheel that reach furthest
      let axle = if k < 2 { "wheel_front" } else { "wheel_rear" };
      let rotor = if k % 2 == 0 { "rotor_L" } else { "rotor_R" };
      let mut steel = model.material_triangles(axle, "rim");
      steel.extend(model.mesh_triangles(rotor));
      let points: Vec<V3> = steel.into_iter().flatten().collect();
      let c = RimContact::new(wheel[k], terrain.clone(), &points);
      rim_els[k] = w.add_element(Box::new(c));
    }
    let engine_el = w.add_element(Box::new(Engine::gp1500(fly, chassis)));
    w.bodies[fly].ang = ex * (1500.0 * TAU / 60.0);
    w.bodies[fly].ang_damp = 0.0;
    let _ = Arc::strong_count(&surface);
    Car {
      chassis,
      fly,
      input,
      lay,
      main,
      free,
      carrier,
      side,
      pin,
      wheel,
      upright,
      arm_lo,
      arm_hi,
      rack,
      steer_body,
      bearings,
      hub_hinge,
      clutch_j,
      sel_j,
      brake_j,
      lsd_j,
      servo_j,
      engine_el,
      skin_el,
      wishbone_els,
      spring_el,
      rim_els,
      upright_els,
      spinner_els,
      drawn,
      tire_el,
      lod: Lod::Balls,
      engaged: 0,
      synced: true,
      spec,
      ctl: Controls::default(),
      bar: None,
      crank: None,
      brakes: None,
      arm_pts,
      wind: crate::env::Wind::calm(),
      look: None,
      clutch: None,
      gearbox: None,
      damper: None,
    }
  }

  /// The hub end of a rear half shaft in the frame of its upright: where
  /// the rod joint that stands for the shaft in the physics holds it
  pub fn half_shaft_end(&self, w: &World, k: usize) -> V3 {
    w.joints
      .iter()
      .find_map(|j| match j.kind {
        JKind::Rod {
          lb, spring: None, ..
        } if j.a == self.chassis && j.b == self.upright[k] => Some(lb),
        _ => None,
      })
      .expect("a rear wheel has a half shaft")
  }

  /// Switch between ball by ball hub bearings and a plain hinge
  pub fn set_lod(&mut self, w: &mut World, lod: Lod) {
    if lod == self.lod {
      return;
    }
    let balls = lod == Lod::Balls;
    for k in 0..4 {
      if balls {
        self.seat_balls(w, k);
      }
      w.joints[self.hub_hinge[k]].enabled = !balls;
    }
    for &e in self.bearings.iter() {
      let br = w.element::<Bearing>(e);
      br.enabled = balls;
      let (cage, balls_v) = (br.cage, br.balls.clone());
      w.bodies[cage].active = balls;
      for b in balls_v {
        w.bodies[b].active = balls;
      }
    }
    self.lod = lod;
  }

  /// Place the balls and cage of both hub bearings of a wheel so that
  /// they match the present relative motion of wheel and upright
  fn seat_balls(&self, w: &mut World, k: usize) {
    let (inner, outer) = (self.wheel[k], self.upright[k]);
    let axis = w.bodies[outer].rot.rot(V3::Z);
    let w_rel = (w.bodies[inner].ang - w.bodies[outer].ang).dot(axis);
    let sp = BearingSpec::b6208();
    let (ri, ro) = (sp.inner_bottom(), sp.outer_bottom());
    let w_cage = w_rel * ri / (ri + ro);
    let pr = sp.pitch_r();
    let w_ball = -w_cage * pr / sp.ball_r();
    for bi in 0..2 {
      let e = self.bearings[k * 2 + bi];
      let br = w.element::<Bearing>(e);
      let (cage, balls, zo) = (br.cage, br.balls.clone(), br.z_outer);
      let o = w.bodies[outer].clone();
      let centre = o.pos + o.rot.rot(v3(0.0, 0.0, zo));
      let phase = 0.0;
      let cg = &mut w.bodies[cage];
      cg.pos = centre;
      cg.rot = o.rot;
      cg.vel = o.vel + o.ang.cross(centre - o.pos);
      cg.ang = o.ang + axis * w_cage;
      for (i, b) in balls.iter().enumerate() {
        let th = TAU * i as f64 / sp.n_balls as f64 + phase;
        let rl = v3(pr * th.cos(), pr * th.sin(), 0.0);
        let rw = o.rot.rot(rl);
        let bd = &mut w.bodies[*b];
        bd.pos = centre + rw;
        bd.rot = o.rot;
        let tang = axis.cross(rw);
        bd.vel = o.vel + o.ang.cross(centre + rw - o.pos) + tang * w_cage;
        bd.ang = o.ang + axis * w_ball;
        bd.update_inv_iw();
      }
    }
  }

  fn lock_torque(&self, w: &mut World, j: usize, t: f64) {
    w.joints[j].set_lock_torque(t);
  }

  /// Apply pedals, wheel and shifter to the mechanism (call each step)
  pub fn apply(&mut self, w: &mut World, ctl: Controls, dt: f64) {
    self.ctl = ctl;
    // aerodynamics against the air, not the ground: drag along the
    // relative wind (CdA 0.73 m^2) and a crosswind side force with its
    // centre of pressure behind the origin, which yaws the car
    {
      let wv = self.wind.step(dt);
      let b = &mut w.bodies[self.chassis];
      let rel = b.vel - wv;
      let q = 0.5 * 1.2;
      b.force -= rel * (q * self.spec.cd_area * rel.len());
      let fwd = b.rot.rot(V3::X);
      let left = b.rot.rot(V3::Y);
      let (u, vy) = (rel.dot(fwd), rel.dot(left));
      // side force opposes the lateral relative velocity, ~1.5 m^2 * slope
      let beta = vy.atan2(u.abs().max(5.0));
      let fs = -q * (u * u + vy * vy) * self.spec.side_area * beta.sin();
      let f = left * fs;
      let cp = b.rot.rot(self.spec.side_at);
      b.force += f;
      b.torque += cp.cross(f);
      if let Some(grip) = self.crank {
        let left = w.bodies[self.chassis].rot.rot(V3::Y);
        let handle = &mut w.bodies[grip.body];
        let arm = handle.rot.rot(grip.at);
        let across = (wv - handle.point_vel(arm)).dot(left);
        let push = left * (q * grip.drag_area * across * across.abs());
        handle.force += push;
        handle.torque += arm.cross(push);
      }
    }
    let open = self.spec.opening(ctl.throttle);
    w.element::<Engine>(self.engine_el).throttle = open;
    if let Some(mut clutch) = self.clutch.take() {
      // the new car's clutch control is the driver's foot: see clutch.rs
      let ch = &w.bodies[self.chassis];
      let (velocity, turn) = (ch.vel, ch.rot);
      let (hold, drag) =
        clutch.step(ctl.clutch, w.gravity, velocity, turn, dt);
      w.joints[self.clutch_j].set_friction(hold, drag);
      self.clutch = Some(clutch);
    } else {
      // clutch plate capacity falls off with pedal travel
      let e = clamp(1.0 - ctl.clutch, 0.0, 1.0);
      let cap = self.spec.clutch_torque * e * e;
      self.lock_torque(w, self.clutch_j, cap);
    }
    // the new car's brake control is the driver's foot, and the parts do
    // the rest: see brakes.rs
    if let Some(mut brakes) = self.brakes.take() {
      let ch = &w.bodies[self.chassis];
      let (velocity, turn) = (ch.vel, ch.rot);
      let held =
        brakes.step(ctl.brake, ctl.handbrake, w.gravity, velocity, turn, dt);
      for k in 0..4 {
        self.lock_torque(w, self.brake_j[k], held[k]);
      }
      self.brakes = Some(brakes);
    }
    // the old car: brake torques straight from the control, a front bias
    let b = clamp(ctl.brake, 0.0, 1.0);
    for k in 0..if self.brakes.is_some() { 0 } else { 4 } {
      let tmax = if k < 2 {
        self.spec.brake_front
      } else {
        self.spec.brake_rear
      };
      let hand = if k < 2 {
        0.0
      } else {
        clamp(ctl.handbrake, 0.0, 1.0) * self.spec.handbrake
      };
      self.lock_torque(w, self.brake_j[k], b * tmax + hand);
    }
    // steering wheel angle target
    let tgt = clamp(ctl.steer, -1.0, 1.0) * self.spec.max_steer_wheel;
    if let JKind::Hinge(h) = &mut w.joints[self.servo_j].kind {
      if let Some(s) = &mut h.servo {
        s.target = tgt;
      }
    }
    match self.gearbox {
      Some(el) => {
        // the new car's gear control is the driver's hand on the lever
        let gearbox = w.element::<crate::gearbox::Gearbox>(el);
        gearbox.want(ctl.gear, dt);
        self.engaged = gearbox.gear();
        self.synced = self.engaged == ctl.gear;
      }
      None => self.shift(w, ctl.gear, dt),
    }
  }

  /// Selector: friction cone first, rigid dogs once speeds match
  fn shift(&mut self, w: &mut World, want: i32, _dt: f64) {
    if want != self.engaged {
      if self.engaged != 0 {
        let g = gear_index(self.engaged);
        self.lock_torque(w, self.sel_j[g], 0.0);
        self.engaged = 0;
      }
      if want != 0 {
        self.engaged = want;
        self.synced = false;
      }
    }
    if self.engaged != 0 {
      let g = gear_index(self.engaged);
      let ax = w.bodies[self.main].rot.rot(V3::Z);
      let dw =
        (w.bodies[self.free[g]].ang - w.bodies[self.main].ang).dot(ax);
      if !self.synced && dw.abs() < 4.0 {
        self.synced = true;
      }
      let t = if self.synced { 1.0e6 } else { 220.0 };
      self.lock_torque(w, self.sel_j[g], t);
    }
  }

  pub fn rpm(&self, w: &mut World) -> f64 {
    w.element::<Engine>(self.engine_el).rpm
  }

  /// Chassis speed along its own forward axis (m/s)
  pub fn speed(&self, w: &World) -> f64 {
    let b = &w.bodies[self.chassis];
    b.vel.dot(b.rot.rot(V3::X))
  }

  pub fn yaw(&self, w: &World) -> f64 {
    let f = w.bodies[self.chassis].rot.rot(V3::X);
    f.y.atan2(f.x)
  }

  /// Current road wheel steer angle of the front left wheel
  pub fn steer_angle(&self, w: &World) -> f64 {
    let a = w.bodies[self.upright[FL]].rot.rot(V3::Z);
    let c = w.bodies[self.chassis].rot;
    let al = c.inv_rot(a);
    (-al.x).atan2(al.y)
  }
}

/// A snapshot of what a driver can feel and see
#[derive(Clone, Copy, Debug, Default)]
pub struct CarState {
  pub x: f64,
  pub y: f64,
  pub yaw: f64,
  pub speed: f64,
  pub vy: f64,
  pub yaw_rate: f64,
  pub rpm: f64,
  pub gear: i32,
  pub synced: bool,
  pub w_rear: f64,
  pub w_front: f64,
  pub road_steer: f64,
  pub clutch_slip: f64,
}

impl Car {
  pub fn state(&self, w: &mut World) -> CarState {
    let ch = &w.bodies[self.chassis];
    let fwd = ch.rot.rot(V3::X);
    let left = ch.rot.rot(V3::Y);
    let up = ch.rot.rot(V3::Z);
    let spin = |b: &Body| b.ang.dot(b.rot.rot(V3::Z));
    let (w_rear, w_front) = (
      0.5
        * (spin(&w.bodies[self.wheel[RL]])
          + spin(&w.bodies[self.wheel[RR]])),
      0.5
        * (spin(&w.bodies[self.wheel[FL]])
          + spin(&w.bodies[self.wheel[FR]])),
    );
    let ch = &w.bodies[self.chassis];
    let ax = w.bodies[self.fly].rot.rot(V3::Z);
    let slip = (w.bodies[self.fly].ang - w.bodies[self.input].ang).dot(ax);
    CarState {
      x: ch.pos.x,
      y: ch.pos.y,
      yaw: fwd.y.atan2(fwd.x),
      speed: ch.vel.dot(fwd),
      vy: ch.vel.dot(left),
      yaw_rate: ch.ang.dot(up),
      rpm: 0.0,
      gear: self.engaged,
      synced: self.synced,
      w_rear,
      w_front,
      road_steer: self.steer_angle(w),
      clutch_slip: slip,
    }
    .with_rpm(self.rpm(w))
  }
}

impl CarState {
  fn with_rpm(mut self, rpm: f64) -> CarState {
    self.rpm = rpm;
    self
  }
}

/// Torsion section of an anti roll bar: couples the two lever halves
pub struct TorsionBar {
  pub chassis: usize,
  pub a: usize,
  pub b: usize,
  pub k: f64,
  pub c: f64,
}

impl TorsionBar {
  fn angle(&self, bs: &[Body], i: usize) -> f64 {
    let rel = bs[self.chassis].rot.conj().mul(bs[i].rot);
    wrap_pi(2.0 * rel.y.atan2(rel.w))
  }
}

impl Element for TorsionBar {
  fn pre_substep(&mut self, bs: &mut [Body], _h: f64) {
    let ax = bs[self.chassis].rot.rot(V3::Y);
    let ch = bs[self.chassis].ang;
    let dth = self.angle(bs, self.a) - self.angle(bs, self.b);
    let dw = (bs[self.a].ang - bs[self.b].ang).dot(ax);
    let _ = ch;
    let t = self.k * dth + self.c * dw;
    bs[self.a].storque -= ax * t;
    bs[self.b].storque += ax * t;
  }

  fn as_any(&mut self) -> &mut dyn Any {
    self
  }
}
