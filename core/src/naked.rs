//! The naked car: Richy's finished design, put together as rigid bodies
//!
//! One box: the hardpoints, every part's mass and inertia and the ground
//! contact come from the three files in godot/naked/, and the front end
//! draws the same model file. Frame: X forward, Y left, Z up from the
//! ground at rest.
//!
//! The files do not give everything the physics needs. The rest is in the
//! modules `designer` and `assumed` below, and nowhere else.
//!
//! The brakes work through their parts (brakes.rs); no brake torque is
//! taken from anywhere else. So do the clutch (clutch.rs) and the gearbox
//! (gearbox.rs), which are Richy's finished components: their own specs
//! are read beside the car's files, and every shaft and gear of theirs is
//! a body here, with the mass and inertia it is drawn with.
//!
//! The driver and passenger are drawn, so they weigh: each rides on the
//! chassis as it is drawn. The driver's limbs and the controls' linkages
//! move with the controls only to the eye: their weight and what of them
//! meets the ground stay where they are drawn. No fuel is carried. The
//! starting handle alone swings freely on its shaft, a body of its own
use std::any::Any;
use std::sync::Arc;

use crate::body::*;
use crate::brakes::{BrakeSystem, Calipers, HandLever, Loose, Pedal};
use crate::car::*;
use crate::clutch::{ClutchLaw, ClutchLine, ClutchSystem, TorsionDamper};
use crate::gearbox::{Gearbox, Hub, Idler, Slot, Synchro, Works};
use crate::glb::Glb;
use crate::joint::*;
use crate::json::Json;
use crate::link_contact::*;
use crate::math::*;
use crate::mesh_contact::MeshContact;
use crate::rim_contact::RimContact;
use crate::terrain::*;
use crate::tire::*;
use crate::world::*;

const DIR: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/../godot/naked/");

/// Figures from the car's designer (Richy, chat messages 174 and 175 of
/// 2026-11-30) that are not in the files as numbers to read. The engine
/// and drag are the designer's stand ins until the owner decides. Springs,
/// dampers, stops, anti-roll bar, brakes, steering and the design load
/// are read from the rig's design section, the clutch and the gearbox
/// from their own specs
pub mod designer {
  /// A 1.5 litre V12 of 87 kW (118 bhp) at 6800 rpm: full throttle torque,
  /// N m at rpm, from 2500 up
  pub const TORQUE: [(f64, f64); 7] = [
    (2500.0, 100.0),
    (3500.0, 120.0),
    (4500.0, 132.0),
    (5200.0, 135.0),
    (6000.0, 128.0),
    (6800.0, 122.0),
    (7500.0, 108.0),
  ];
  pub const LIMIT_RPM: f64 = 7500.0;

  /// Drag area of the bare car with nobody in it, m^2
  pub const CD_AREA: f64 = 0.9;
}

/// Stand ins of this physics core, which nobody has given
pub mod assumed {
  /// Engine torque below the designer's figures, N m at rpm, and above
  pub const TORQUE_LOW: [(f64, f64); 3] =
    [(0.0, 55.0), (1000.0, 75.0), (2000.0, 92.0)];
  pub const TORQUE_OVER: (f64, f64) = (8500.0, 70.0);
  pub const IDLE_RPM: f64 = 1200.0;
  /// The share of the planned speeds, made for the old car, that the
  /// autopilot goes for. At the old car's 0.97 this one leaves the road,
  /// for 21 s of a lap. (With the first drop of the car, which braked half
  /// at each end, it spun trail braking into a bend about 6.6 km round,
  /// where 0.97 also runs the old car off the road)
  pub const AUTO_PACE: f64 = 0.93;
  /// The travel stops, at the damper: stiffness and damping, and how far
  /// before the end of the wheel's travel they are met, so that a hard push
  /// leaves the hub at the end and not past it
  pub const STOP_EARLY: f64 = 0.003;
  pub const STOP_K: f64 = 3_000_000.0;
  pub const STOP_C: f64 = 6_000.0;
  /// Damping at the brake pedal's hinge, of the driver's leg and the
  /// cylinder's seals, N m s/rad: about 0.7 of critical on a firm pedal.
  /// The clutch pedal's the same
  pub const PEDAL_DAMPING: f64 = 1.4;
  /// The same at the handbrake's hinge, and the furthest the lever goes,
  /// degrees
  pub const LEVER_DAMPING: f64 = 1.0;
  pub const LEVER_MOST_DEG: f64 = 35.0;
  /// The anti-roll bar's own damping, N m s/rad
  pub const BAR_DAMPING: f64 = 2.0;
  /// The engine speed the driver slips the clutch to hold at a standing
  /// start, rpm, and the torque he reckons the engine gives there, N m
  pub const LAUNCH: (f64, f64) = (5200.0, 125.0);
  /// The driver's shove on the gear knob along the gate, N, and how fast
  /// the hand takes the lever across it, planes of the gate a second
  pub const DRIVER_SHIFT: f64 = 150.0;
  pub const HAND_ACROSS: f64 = 10.0;
  /// How long the driver's hand takes from the wheel to the gear knob, s
  pub const HAND_REACH: f64 = 0.18;
}

/// How one node of the model is carried by the bodies
#[derive(Clone, Debug)]
pub enum Part {
  /// Rides rigidly on a body
  Fixed { node: String, body: usize },
  /// Pivots at a point of body a and points at a point of body b; points
  /// are given where they are in the model, in the car's frame
  Aim {
    node: String,
    a: usize,
    b: usize,
    pivot: V3,
    aim: V3,
    stretch: bool,
  },
  /// Moved on body by the driver's controls as the rig's "motion" for it
  /// says, to the eye only; the front end reads the same file
  Control { node: String, body: usize },
  /// Rides on a body and is moved on it by what a mechanism reports: slid
  /// along an axis by one of the car's `works` figures times a factor,
  /// and turned about an axis through a pivot by another's. Axes and
  /// pivot are as drawn, in the car's frame
  Works {
    node: String,
    body: usize,
    slide: Option<(V3, usize, f64)>,
    turn: Option<(V3, V3, usize, f64)>,
  },
}

/// The places in the car's `works` figures: what the clutch's and the
/// gearbox's mechanisms report, for drawing their parts where they are
pub mod works {
  /// The clutch pedal's turn, rad
  pub const CLUTCH_PEDAL: usize = 0;
  /// The release bearing's travel toward the flywheel, m, the fork's turn,
  /// rad, and the pressure plate's lift off the disc, m
  pub const BEARING: usize = 1;
  pub const FORK: usize = 2;
  pub const LIFT: usize = 3;
  /// The gear lever: across the gate, planes, and its turn along it, rad,
  /// + the knob forward
  pub const ACROSS: usize = 4;
  pub const ALONG: usize = 5;
  /// The shift rod's slide, m, + back along the car
  pub const ROD: usize = 6;
  /// Each rail's slide, m, + back along the car, in the spec's order of
  /// hubs
  pub const RAIL: usize = 7;
  /// The reverse idler's slide toward mesh, m, and its rocker's turn, rad
  pub const IDLER: usize = 10;
  pub const ROCKER: usize = 11;
  /// 1 while the driver's hand is on the gear knob
  pub const HAND: usize = 12;
  /// Each differential spider's turn on the cross pin, rad
  pub const SPIDER: usize = 13;
  /// The shift shaft's turn about the car's +X, rad: the rod and the
  /// gearbox's selector turn as it does
  pub const SELECT: usize = 14;
  /// Each hub's shift keys' slide, m, + back along the car, in the spec's
  /// order of hubs: with the sleeve as far as the ring
  pub const KEYS: usize = 15;
  pub const COUNT: usize = 20;
}

/// Where a body stood in the car's frame when the car was put together,
/// which is how the model is drawn
#[derive(Clone, Copy, Debug)]
pub struct Rest {
  pub body: usize,
  pub p: V3,
  pub q: Q,
}

/// What the front end needs to draw the car
#[derive(Clone, Debug)]
pub struct Look {
  pub parts: Vec<Part>,
  pub rests: Vec<Rest>,
  /// Lever arms as drawn, m: the clutch fork's from its pivot to the
  /// release bearing, the gear lever's from its ball to its foot, the
  /// reverse rocker's from its pivot to the rail, and the shift shaft's
  /// crank arm from its axis to the socket the lever's foot sits in
  pub fork_arm: f64,
  pub lever_foot: f64,
  pub rocker_top: f64,
  pub crank_arm: f64,
  /// The gear lever's turn across the gate for each plane, rad
  pub across: f64,
  /// How far a sleeve takes its shift keys before the ring stops them, m
  pub keys_reach: f64,
}

/// One end of the anti-roll bar: its arm, and the drop link that ties the
/// arm's end to the foot on a lower wishbone
#[derive(Clone, Copy, Debug)]
struct BarEnd {
  /// Shows where the arm is; it has no mass of its own
  arm: usize,
  lower: usize,
  /// In the chassis frame: the arm's pivot, and from it to its end as drawn
  pivot: V3,
  reach: V3,
  /// The foot on the lower wishbone, in that body's frame
  foot: V3,
  link: f64,
  turn: f64,
}

/// The front anti-roll bar. An arm held by the bar's bearings and tied by
/// one drop link has just one place for each place of the wishbone, so it
/// is worked out exactly. As bodies of their own the arms, light and with
/// their ends well to one side, gave way in the soft joints and lost a
/// quarter of the bar. The twist between the arms turns into a pull along
/// each drop link; the bearings pass its other end to the frame
pub struct AntiRollBar {
  chassis: usize,
  ends: [BarEnd; 2],
  /// N m/rad and N m s/rad
  pub rate: f64,
  damping: f64,
  last: [f64; 2],
}

impl AntiRollBar {
  /// Where an end's foot is, in the chassis frame, and the arm's turn that
  /// puts its end a drop link away from it, found from its turn before
  fn solve(bs: &[Body], chassis: usize, e: &BarEnd) -> (V3, f64) {
    let foot = bs[chassis].local_point(bs[e.lower].world_point(e.foot));
    let mut th = e.turn;
    for _ in 0..20 {
      let r = Q::from_axis_angle(V3::Y, th).rot(e.reach);
      let d = foot - e.pivot - r;
      let off = d.len2() - e.link * e.link;
      let slope = -2.0 * d.dot(V3::Y.cross(r));
      assert!(slope.abs() > 1.0e-6, "the drop link has folded flat");
      let step = off / slope;
      th -= step;
      if step.abs() < 1.0e-12 {
        break;
      }
    }
    let r = Q::from_axis_angle(V3::Y, th).rot(e.reach);
    assert!(
      ((foot - e.pivot - r).len() - e.link).abs() < 1.0e-6,
      "the drop link does not reach"
    );
    (foot, th)
  }

  /// Put each arm's body where the arm is
  fn pose(&self, bs: &mut [Body]) {
    let frame = bs[self.chassis].clone();
    for e in &self.ends {
      let turn = Q::from_axis_angle(V3::Y, e.turn);
      let b = &mut bs[e.arm];
      b.pos = frame.world_point(e.pivot);
      b.rot = frame.rot.mul(turn);
      b.vel = frame.point_vel(b.pos - frame.pos);
      b.ang = frame.ang;
    }
  }
}

impl Element for AntiRollBar {
  fn pre_substep(&mut self, bs: &mut [Body], h: f64) {
    let mut feet = [V3::ZERO; 2];
    for k in 0..2 {
      let (foot, th) = AntiRollBar::solve(bs, self.chassis, &self.ends[k]);
      feet[k] = foot;
      self.last[k] = self.ends[k].turn;
      self.ends[k].turn = th;
    }
    let twist = self.ends[0].turn - self.ends[1].turn;
    let rate = twist - (self.last[0] - self.last[1]);
    let torque = self.rate * twist + self.damping * rate / h;
    let frame = bs[self.chassis].clone();
    let axis = frame.rot.rot(V3::Y);
    for (k, on_arm) in [(0, -torque), (1, torque)] {
      let e = self.ends[k];
      let r = Q::from_axis_angle(V3::Y, e.turn).rot(e.reach);
      let along = (feet[k] - e.pivot - r).norm();
      // the drop link's pull on the arm's end that holds the bar's torque
      let lever = r.cross(along).dot(V3::Y);
      let pull = frame.rot.rot(along) * (-on_arm / lever);
      let foot = frame.world_point(feet[k]);
      let lower = &mut bs[e.lower];
      lower.sforce -= pull;
      lower.storque -= (foot - lower.pos).cross(pull);
      // the arm passes its end's pull to the frame at the bearings, with
      // the part of its moment that does not twist the bar
      let pivot = frame.world_point(e.pivot);
      let moment = frame.rot.rot(r).cross(pull);
      let held = moment - axis * moment.dot(axis);
      let ch = &mut bs[self.chassis];
      ch.sforce += pull;
      ch.storque += (pivot - frame.pos).cross(pull) + held;
    }
    self.pose(bs);
  }

  fn as_any(&mut self) -> &mut dyn Any {
    self
  }
}

/// The starting handle, not pushed in, hangs free on its shaft: gravity and
/// the car's own movements swing it, and this damps it, as the rig says
pub struct CrankDamper {
  chassis: usize,
  handle: usize,
  /// N m s/rad about the shaft
  damping: f64,
}

impl Element for CrankDamper {
  fn pre_substep(&mut self, bs: &mut [Body], _h: f64) {
    let shaft = bs[self.chassis].rot.rot(V3::X);
    let turning = (bs[self.handle].ang - bs[self.chassis].ang).dot(shaft);
    let t = shaft * (-self.damping * turning);
    bs[self.handle].storque += t;
    bs[self.chassis].storque -= t;
  }

  fn as_any(&mut self) -> &mut dyn Any {
    self
  }
}

/// The three files that describe the car
pub struct Files {
  pub glb: Glb,
  rig: Json,
  mass: Json,
  /// Richy's finished components, as their own specs describe them
  pub clutch: Json,
  pub gearbox: Json,
}

fn point(a: &Json) -> V3 {
  let a = a.arr();
  assert!(a.len() == 3, "a point has three numbers");
  v3(a[0].num(), a[1].num(), a[2].num())
}

fn matrix(a: &Json) -> M3 {
  let mut m = M3::ZERO;
  for (i, row) in a.arr().iter().enumerate() {
    let p = point(row);
    m.r[i] = [p.x, p.y, p.z];
  }
  m
}

/// A weight: its mass, centre and tensor about that centre, in car axes
#[derive(Clone, Copy, Debug)]
pub struct Weight {
  pub m: f64,
  pub c: V3,
  pub i: M3,
}

/// The tensor about a point d away of a mass at its centre
fn shifted(m: f64, d: V3) -> M3 {
  let q = d.len2();
  M3 {
    r: [
      [m * (q - d.x * d.x), -m * d.x * d.y, -m * d.x * d.z],
      [-m * d.x * d.y, m * (q - d.y * d.y), -m * d.y * d.z],
      [-m * d.x * d.z, -m * d.y * d.z, m * (q - d.z * d.z)],
    ],
  }
}

impl Weight {
  /// All the given weights as one
  pub fn sum(parts: &[Weight]) -> Weight {
    let m: f64 = parts.iter().map(|p| p.m).sum();
    let mut c = V3::ZERO;
    for p in parts {
      c += p.c * (p.m / m);
    }
    let mut i = M3::ZERO;
    for p in parts {
      i = i.add(&p.i).add(&shifted(p.m, p.c - c));
    }
    Weight { m, c, i }
  }

  /// What is left of this weight when the given parts are taken out of it
  pub fn less(&self, parts: &[Weight]) -> Weight {
    let m = self.m - parts.iter().map(|p| p.m).sum::<f64>();
    let mut c = self.c * (self.m / m);
    for p in parts {
      c = c - p.c * (p.m / m);
    }
    let mut i = self.i.sub(&shifted(m, c - self.c));
    for p in parts {
      i = i.sub(&p.i).sub(&shifted(p.m, p.c - self.c));
    }
    Weight { m, c, i }
  }

  fn read(j: &Json) -> Weight {
    Weight {
      m: j.get("mass").num(),
      c: point(j.get("cg")),
      i: matrix(j.get("inertia_about_cg")),
    }
  }
}

impl Files {
  pub fn read() -> Files {
    let text = |name: &str| {
      let path = format!("{DIR}{name}");
      let s = std::fs::read_to_string(&path)
        .unwrap_or_else(|e| panic!("cannot read {path}: {e}"));
      Json::parse(&s)
    };
    let rig = text("car_lhd_rig.json");
    let spec =
      |name: &str| text(rig.get("components").get(name).get("spec").text());
    Files {
      glb: Glb::read(&format!("{DIR}car_lhd.glb")),
      clutch: spec("clutch"),
      gearbox: spec("gearbox"),
      rig,
      mass: text("mass.json"),
    }
  }

  /// The nodes the rig says a control moves, other than the steering wheel
  /// and the starting handle, which are bodies of their own
  pub fn moved_by_controls(&self) -> Vec<String> {
    self
      .glb
      .mesh_nodes()
      .into_iter()
      .filter(|name| name != "steering_wheel" && name != "starting_handle")
      .filter(|name| self.rig.get("nodes").get(name).opt("motion").is_some())
      .collect()
  }

  /// A figure of the rig's controls section, by its path
  pub fn control(&self, path: &[&str]) -> &Json {
    path
      .iter()
      .fold(self.rig.get("controls"), |j, key| j.get(key))
  }

  /// The weight of "driver" or "passenger"
  pub fn occupant(&self, who: &str) -> Weight {
    Weight::read(self.mass.get("occupants").get(who))
  }

  /// A figure of the rig's design section, by its path
  pub fn design(&self, path: &[&str]) -> &Json {
    path
      .iter()
      .fold(self.rig.get("design"), |j, key| j.get(key))
  }

  /// A point of a node in the rig: its pivot, ball, aim and so on
  pub fn at(&self, node: &str, key: &str) -> V3 {
    point(self.rig.get("nodes").get(node).get(key))
  }

  /// A figure of a node in the rig
  pub fn at_num(&self, node: &str, key: &str) -> f64 {
    self.rig.get("nodes").get(node).get(key).num()
  }

  /// A weight of mass.json: "empty" or "sprung_empty"
  pub fn weight(&self, name: &str) -> Weight {
    Weight::read(self.mass.get(name))
  }

  /// The weight of one node of the model, from the rig
  pub fn part(&self, node: &str) -> Weight {
    Weight::read(self.rig.get("nodes").get(node).get("mass"))
  }

  /// Half of it: what each end of a link or a damper carries
  fn half(&self, node: &str) -> Weight {
    let w = self.part(node);
    Weight {
      m: 0.5 * w.m,
      c: w.c,
      i: w.i.scale(0.5),
    }
  }

  /// The unsprung weight of a corner
  pub fn unsprung(&self, corner: &str) -> Weight {
    Weight::read(self.mass.get("unsprung").get(corner))
  }

  pub fn spin_inertia(&self, corner: &str) -> f64 {
    self.mass.get("wheel_spin_inertia").get(corner).num()
  }

  /// A corner's unsprung weight as mass.json counts it, from the rig's
  /// parts: carrier and wheel whole, the arms and all that spans to the
  /// frame by half
  pub fn lump(&self, corner: &str) -> Weight {
    let mut all = vec![
      self.part(&format!("carrier_{corner}")),
      self.part(&format!("wheel_{corner}")),
    ];
    for name in self.glb.mesh_nodes() {
      let spans = [
        "upper_arm",
        "lower_arm",
        "tie_rod",
        "toe_link",
        "damper_body",
        "damper_rod",
        "spring",
        "drive_shaft",
        "brake_hose",
        "handbrake_cable",
        "drop_link",
      ];
      if spans.iter().any(|s| name == format!("{s}_{corner}")) {
        all.push(self.half(&name));
      }
    }
    Weight::sum(&all)
  }

  /// All the triangles of a node, in the car's frame
  pub fn all(&self, node: &str) -> Vec<[V3; 3]> {
    self.glb.car_triangles(node, &|_| true)
  }

  /// The tyre's outer radius and half width, as drawn about the axle
  pub fn tyre(&self, corner: &str) -> (f64, f64) {
    let node = format!("wheel_{corner}");
    let hub = self.at(&node, "pivot");
    let tris = self
      .glb
      .car_triangles(&node, &|m| m.starts_with("wheel_tyre"));
    let (mut r, mut half) = (0.0f64, 0.0f64);
    for p in tris.into_iter().flatten() {
      let d = p - hub;
      r = r.max((d.x * d.x + d.z * d.z).sqrt());
      half = half.max(d.y.abs());
    }
    (r, half)
  }

  /// How far the node reaches from the line between two points of it
  fn girth(&self, node: &str, a: V3, b: V3) -> f64 {
    let u = b - a;
    self
      .all(node)
      .into_iter()
      .flatten()
      .map(|p| {
        let t = clamp((p - a).dot(u) / u.len2(), 0.0, 1.0);
        (p - a - u * t).len()
      })
      .fold(0.0, f64::max)
  }
}

pub const CORNERS: [&str; 4] = ["FL", "FR", "RL", "RR"];

/// A coil over damper unit as the car needs it: rate, damping each way,
/// the spring's squeeze with the car as drawn, and the lengths at which the
/// stops meet it
#[derive(Clone, Copy, Debug)]
pub struct Unit {
  pub rate: f64,
  pub bump: f64,
  pub rebound: f64,
  pub squeeze: f64,
  pub drawn: f64,
  pub shortest: f64,
  pub longest: f64,
  /// Damper travel for each unit of wheel travel
  pub ratio: f64,
}

/// A corner's wishbones seen from the front, where they are a four bar
/// linkage since both pivot about lines along the car: the damper's length
/// with the hub raised by rise from where it is drawn
pub fn damper_length(files: &Files, k: usize, rise: f64) -> f64 {
  let name = CORNERS[k];
  let flat = |node: String, key: &str| {
    let p = files.at(&node, key);
    (p.y, p.z)
  };
  let lo = flat(format!("lower_arm_{name}"), "pivot");
  let lb = flat(format!("lower_arm_{name}"), "ball");
  let up = flat(format!("upper_arm_{name}"), "pivot");
  let ub = flat(format!("upper_arm_{name}"), "ball");
  let hub = flat(format!("wheel_{name}"), "pivot");
  let damper = format!("damper_body_{name}");
  let eye = flat(damper.clone(), "pivot");
  let top = flat(damper, "aims_at");
  let sub = |a: (f64, f64), b: (f64, f64)| (a.0 - b.0, a.1 - b.1);
  let add = |a: (f64, f64), b: (f64, f64)| (a.0 + b.0, a.1 + b.1);
  let size = |a: (f64, f64)| a.0.hypot(a.1);
  let angle = |a: (f64, f64)| a.1.atan2(a.0);
  let turn = |a: (f64, f64), by: f64| {
    let (s, c) = by.sin_cos();
    (a.0 * c - a.1 * s, a.0 * s + a.1 * c)
  };
  let upper_r = size(sub(ub, up));
  let apart = size(sub(ub, lb));
  // with the lower arm turned by th: how far the others have turned
  let pose = |th: f64| {
    let lower = add(lo, turn(sub(lb, lo), th));
    // the upper ball, where its circle meets the carrier's
    let d = sub(up, lower);
    let far = size(d);
    let along =
      (apart * apart - upper_r * upper_r + far * far) / (2.0 * far);
    let off = (apart * apart - along * along).sqrt();
    let u = (d.0 / far, d.1 / far);
    let foot = add(lower, (u.0 * along, u.1 * along));
    let a = add(foot, (-u.1 * off, u.0 * off));
    let b = add(foot, (u.1 * off, -u.0 * off));
    let upper = if size(sub(a, ub)) < size(sub(b, ub)) {
      a
    } else {
      b
    };
    let carrier = angle(sub(upper, lower)) - angle(sub(ub, lb));
    let upper_turn = angle(sub(upper, up)) - angle(sub(ub, up));
    let hub_now = add(lower, turn(sub(hub, lb), carrier));
    (hub_now.1 - hub.1, wrap_pi(upper_turn))
  };
  // the turn of the lower arm that lifts the hub by rise
  let (mut a, mut b) = (-0.6, 0.6);
  let way = (pose(b).0 - pose(a).0).signum();
  assert!(
    (pose(a).0 - rise) * way < 0.0 && (pose(b).0 - rise) * way > 0.0,
    "corner {name} cannot reach {rise} m of travel"
  );
  for _ in 0..60 {
    let m = 0.5 * (a + b);
    if (pose(m).0 - rise) * way < 0.0 {
      a = m;
    } else {
      b = m;
    }
  }
  let th = 0.5 * (a + b);
  // front dampers stand on the lower arm, rear ones on the upper
  let now = if k < 2 {
    add(lo, turn(sub(eye, lo), th))
  } else {
    add(up, turn(sub(eye, up), pose(th).1))
  };
  size(sub(top, now))
}

/// The sprung weight and its centre with the load aboard that the springs
/// are designed for
pub fn design_sprung(files: &Files) -> (f64, V3) {
  let j = files.design(&["design_load_sprung"]);
  (j.get("mass").num(), point(j.get("cg")))
}

/// The car's weight and its centre's x with the design load aboard
pub fn design_weight(files: &Files) -> (f64, f64) {
  let (mut m, centre) = design_sprung(files);
  let mut mx = m * centre.x;
  for name in CORNERS {
    let u = files.unsprung(name);
    m += u.m;
    mx += u.m * u.c.x;
  }
  (m, mx / m)
}

/// The share of a weight with its centre at x that the front wheels bear
fn front_share(files: &Files, x: f64) -> f64 {
  let x_front = files.at("wheel_FL", "pivot").x;
  let x_rear = files.at("wheel_RL", "pivot").x;
  (x - x_rear) / (x_front - x_rear)
}

/// A corner's spring, damper and stops, from the rig's design section
pub fn unit(files: &Files, k: usize) -> Unit {
  let end = if k < 2 { "front" } else { "rear" };
  let at = |key: &str| files.design(&["springs", end, key]).num();
  let drawn = damper_length(files, k, 0.0);
  let ratio = (damper_length(files, k, -0.005)
    - damper_length(files, k, 0.005))
    / 0.01;
  assert!(ratio > 0.2, "the damper must shorten as the wheel rises");
  let stops = files.design(&["springs", end, "wheel_travel_stops"]).arr();
  Unit {
    rate: at("rate_N_per_m"),
    bump: at("damper_bump_N_s_per_m"),
    rebound: at("damper_rebound_N_s_per_m"),
    squeeze: at("free_length") - at("installed_coil_length"),
    drawn,
    shortest: damper_length(files, k, stops[1].num() - assumed::STOP_EARLY),
    longest: damper_length(files, k, stops[0].num() + assumed::STOP_EARLY),
    ratio,
  }
}

/// The twist rate of the front anti-roll bar, N m/rad, from the diameter
/// and the length of steel that twist
pub fn bar_rate(files: &Files) -> f64 {
  let at =
    |key: &str| files.design(&["roll", "front_anti_roll_bar", key]).num();
  let polar = std::f64::consts::PI * at("diameter").powi(4) / 32.0;
  79.3e9 * polar / at("active_length")
}

/// What the designer's own sums give for the brake torque a wheel, front or
/// rear, with the control fully on, N m. Only for checking: the brakes make
/// their torque from their parts
pub fn check_only_torque(files: &Files, front: bool) -> f64 {
  let end = if front { "front" } else { "rear" };
  files.design(&["brakes", "pedal_force_N_at_1"]).num()
    * files
      .design(&["brakes", "check_only_torque_per_wheel_per_N_pedal", end])
      .num()
}

/// The same designer's figure for the handbrake, at each rear wheel
pub fn check_only_handbrake(files: &Files) -> f64 {
  let key = "check_only_torque_per_rear_wheel_N_m_at_1";
  files.design(&["brakes", "handbrake", key]).num()
}

/// A point of a control node's "motion" in the rig
fn motion(files: &Files, node: &str, keys: &[&str]) -> V3 {
  let mut j = files.rig.get("nodes").get(node).get("motion");
  for k in keys {
    j = j.get(k);
  }
  point(j)
}

/// A part's mass, centre and inertia about a hinge across the car, with
/// any weight that rides at a point of it
fn hinged(
  files: &Files,
  node: &str,
  pivot: V3,
  rides: Option<(f64, V3)>,
) -> (f64, V3, f64) {
  let w = files.part(node);
  let far = |p: V3| (p.x - pivot.x).powi(2) + (p.z - pivot.z).powi(2);
  let (mut m, mut c) = (w.m, w.c * w.m);
  let mut i = w.i.r[1][1] + w.m * far(w.c);
  if let Some((extra, p)) = rides {
    m += extra;
    c += p * extra;
    i += extra * far(p);
  }
  (m, c * (1.0 / m), i)
}

/// A pedal as drawn, "brake" or "clutch", with the half of its pushrod
/// that goes with it. The foot pushes on the middle of its pad's face
fn pedal(files: &Files, which: &str) -> Pedal {
  let node = format!("pedal_{which}");
  let rod = format!("pushrod_{which}");
  let pivot = motion(files, &node, &["pivot"]);
  let rod_a = motion(files, &rod, &["end_a", "at"]);
  let half_rod = 0.5 * files.part(&rod).m;
  let (mass, cg, inertia) =
    hinged(files, &node, pivot, Some((half_rod, rod_a)));
  Pedal {
    pivot,
    pad: point(files.design(&[
      "brakes",
      "pedal_pads",
      which,
      "face_centre_at_rest",
    ])),
    rod_a,
    rod_b: motion(files, &rod, &["end_b", "at"]),
    mass,
    cg,
    inertia,
  }
}

/// The brakes as drawn: pedal, pushrod and handbrake from where the model
/// has them, the cylinders, calipers and pads from the rig's design section
pub fn brakes(files: &Files) -> BrakeSystem {
  use assumed::*;
  let at = |keys: &[&str]| files.design(keys).num();
  let pedal = pedal(files, "brake");
  let pivot = motion(files, "handbrake_lever", &["pivot"]);
  let (mass, cg, inertia) = hinged(files, "handbrake_lever", pivot, None);
  let lever = HandLever {
    pivot,
    grip: motion(files, "driver_hand_right", &["geometry", "hbgrip0"]),
    cable: motion(files, "handbrake_wire_lever", &["end_a", "at"]),
    guide: motion(files, "handbrake_wire_lever", &["end_b", "at"]),
    mass,
    cg,
    inertia,
  };
  let bore = |d: f64| 0.25 * std::f64::consts::PI * d * d;
  let face = |end: &str| {
    at(&["brakes", &format!("{end}_pistons_per_side")])
      * bore(at(&["brakes", &format!("{end}_piston_dia")]))
  };
  let calipers = Calipers {
    master_area: bore(at(&["brakes", "master_cylinder_bore"])),
    stroke: at(&["brakes", "master_cylinder_stroke"]),
    piston_area: [face("front"), face("rear")],
    clearance: at(&["brakes", "pad_clearance_per_face"]),
    compliance: at(&["brakes", "line_compliance_m3_per_Pa_per_caliper"]),
    mu: at(&["brakes", "pad_mu"]),
    radius: [
      at(&["brakes", "front_pad_radius"]),
      at(&["brakes", "rear_pad_radius"]),
    ],
    hand_ratio: at(&["brakes", "handbrake", "caliper_lever_ratio"]),
  };
  let spring = "master_cylinder_return_spring";
  let loose = Loose {
    spring_force: at(&["brakes", spring, "preload_N"]),
    spring_rate: at(&["brakes", spring, "rate_N_per_m"]),
    pedal_damping: PEDAL_DAMPING,
    lever_damping: LEVER_DAMPING,
    lever_spring: at(&[
      "brakes",
      "handbrake",
      "lever_return_spring_N_at_grip",
    ]),
    lever_most: LEVER_MOST_DEG.to_radians(),
  };
  // the driver's foot and hand with the controls fully on, as designed
  let foot = at(&["brakes", "pedal_force_N_at_1"]);
  let hand = at(&["brakes", "handbrake", "grip_force_N_at_1"]);
  BrakeSystem::new(pedal, lever, calipers, loose, foot, hand)
}

/// The clutch as drawn: the pedal, pushrod and master cylinder from the
/// car's rig, the rest from the clutch's own spec
pub fn clutch(files: &Files) -> ClutchSystem {
  let c = &files.clutch;
  let (f, s, r) = (c.get("facings"), c.get("springs"), c.get("release"));
  let bore = |d: f64| 0.25 * std::f64::consts::PI * d * d;
  let rate = s.get("n").num() * s.get("rate_N_per_m").num();
  let law = ClutchLaw {
    mu_static: f.get("mu_static").num(),
    mu_kinetic: f.get("mu_kinetic").num(),
    mean_radius: f.get("mean_radius").num(),
    faces: f.get("faces").num(),
    spring_rate: rate,
    clamp_home: rate * (s.get("free").num() - s.get("installed").num()),
    fork: r.get("fork_ratio").num(),
    lever: r.get("lever_ratio").num(),
    free_play: r.get("bearing_free_play").num(),
    lift_most: r.get("plate_lift_when_free").num(),
    slave_area: bore(r.get("slave_bore").num()),
  };
  let at = |keys: &[&str]| files.design(keys).num();
  assert!(
    at(&["clutch", "slave_bore"]) == r.get("slave_bore").num(),
    "the car's clutch slave is not the clutch's own"
  );
  let spring = "master_cylinder_return_spring";
  let line = ClutchLine {
    master_area: bore(at(&["clutch", "master_cylinder_bore"])),
    stroke: at(&["clutch", "master_cylinder_stroke_at_full_pedal"]),
    compliance: at(&["clutch", "line_compliance_m3_per_Pa"]),
    spring_force: at(&["clutch", spring, "preload_N"]),
    spring_rate: at(&["clutch", spring, "rate_N_per_m"]),
  };
  ClutchSystem::new(
    pedal(files, "clutch"),
    law,
    line,
    at(&["clutch", "pedal_force_N_at_1"]),
    assumed::PEDAL_DAMPING,
  )
}

/// How far the throttle linkage opens the engine's throttles at each place
/// of the pedal, both from 0 to 1
pub fn throttle_map(files: &Files) -> Vec<(f64, f64)> {
  let stop = files.control(&["throttle", "throttle_deg_at_stop"]).num();
  files
    .control(&["throttle", "throttle_deg_by_input"])
    .arr()
    .iter()
    .map(|row| {
      let row = row.arr();
      (row[0].num(), row[1].num() / stop)
    })
    .collect()
}

/// Which gear a spec's "1" to "5" names, as an index from 0
fn gear_number(j: &Json) -> usize {
  let n: usize = j.text().parse().expect("a gear's number");
  assert!((1..=5).contains(&n), "no gear {n}");
  n - 1
}

/// Teeth of each forward pair, input then output, in gear order, and of
/// the reverse train's input, idler and output gears
fn teeth(files: &Files) -> ([(f64, f64); 5], [f64; 3]) {
  let gb = &files.gearbox;
  let mut pairs = [(0.0, 0.0); 5];
  for p in gb.get("pairs").arr() {
    pairs[gear_number(p.get("gear"))] =
      (p.get("input_teeth").num(), p.get("output_teeth").num());
  }
  assert!(pairs.iter().all(|p| p.0 > 0.0), "a gear has no pair");
  let rev = gb.get("reverse");
  let z = |k: &str| rev.get(k).num();
  (
    pairs,
    [z("input_teeth"), z("idler_teeth"), z("output_teeth")],
  )
}

/// The new car's figures where they differ from the old car's
pub fn spec() -> CarSpec {
  use designer::*;
  let files = Files::read();
  let hub = files.at("wheel_FL", "pivot");
  let old = CarSpec::default();
  // the gearbox's own teeth, set out so that the driver reckons each
  // gear's ratio as output over input teeth times the final drive
  let (pairs, rev) = teeth(&files);
  let (mut lay, mut free) = ([1.0; 6], [1.0; 6]);
  for g in 0..5 {
    (lay[g], free[g]) = pairs[g];
  }
  (lay[5], free[5]) = (rev[0], rev[2]);
  let fd = files.gearbox.get("final_drive");
  let diff = files.gearbox.get("differential");
  let grip = clutch(&files);
  CarSpec {
    wheelbase_front: hub.x,
    wheelbase_rear: -files.at("wheel_RL", "pivot").x,
    // the old car's clutch and brake figures: this car's are in clutch()
    // and brakes()
    clutch_torque: 0.0,
    brake_front: 0.0,
    brake_rear: 0.0,
    handbrake: 0.0,
    throttle_map: throttle_map(&files),
    max_steer_wheel: files
      .design(&["steering", "wheel_turns_to_lock"])
      .num()
      * std::f64::consts::TAU,
    tooth: GearTeeth {
      input: 1.0,
      lay_in: 1.0,
      lay,
      free,
      pinion: fd.get("pinion_teeth").num(),
      ring: fd.get("crown_teeth").num(),
      side: diff.get("side_teeth").num(),
      dpin: diff.get("spider_teeth").num(),
    },
    r_front: hub.z,
    r_rear: files.at("wheel_RL", "pivot").z,
    road_lock: files
      .design(&["steering", "road_lock_deg"])
      .num()
      .to_radians(),
    cd_area: CD_AREA,
    side_at: v3(-0.25, 0.0, 0.05),
    shifts: Shifts {
      first_up: 7100.0,
      up: 7000.0,
      down: 3800.0,
      braking: (6600.0, 5000.0),
      most: 7000.0,
    },
    auto_pace: assumed::AUTO_PACE,
    watch_rear_lock: true,
    shift_wait: f64::INFINITY,
    clutch_bite: grip.foot_to_free() / grip.foot_most,
    clutch_full: grip.law.capacity(grip.law.clamp_home).0,
    launch: Some(assumed::LAUNCH),
    ..old
  }
}

/// A turning part of the drive line: the nodes that spin as one
#[derive(Clone, Copy, Debug)]
pub struct Shaft {
  /// As it is built: its mass at its centre, with a tensor that is even
  /// all round its axis, in the car's frame
  pub weight: Weight,
  /// The way it turns with the car driven forward, in the car's frame
  pub axis: V3,
  /// Its moments of inertia about the axis and across it
  pub spin: f64,
  pub across: f64,
}

/// The nodes that turn as one about a line along axis, with any more
/// inertia about it that the model does not draw
fn shaft(files: &Files, nodes: &[&str], axis: V3, more: f64) -> Shaft {
  let parts: Vec<Weight> = nodes.iter().map(|n| files.part(n)).collect();
  let mut spin = more;
  let mut out_of_balance = V3::ZERO;
  for (n, p) in nodes.iter().zip(&parts) {
    let own = files.at(n, "axis").norm();
    assert!(
      own.cross(axis).len() < 0.02,
      "{n} does not spin along {axis:?}"
    );
    // its own moment about its own axis, and what its centre adds if it
    // goes round off the axis, as a differential's spider does
    let off = p.c - files.at(n, "pivot");
    let off = off - own * off.dot(own);
    spin += own.dot(p.i.mul_v(own)) + p.m * off.len2();
    out_of_balance += off * p.m;
  }
  let sum = Weight::sum(&parts);
  // what turns is balanced: its centre is on its axis
  let far = out_of_balance.len() / sum.m;
  assert!(far < 1.0e-3, "{nodes:?} are {far} m out of balance");
  let i = &sum.i.r;
  let trace = i[0][0] + i[1][1] + i[2][2];
  let across = 0.5 * (trace - axis.dot(sum.i.mul_v(axis)));
  let mut even = M3::diag(v3(across, across, across));
  for r in 0..3 {
    for c in 0..3 {
      even.r[r][c] += (spin - across) * axis.get(r) * axis.get(c);
    }
  }
  Shaft {
    weight: Weight {
      m: sum.m,
      c: sum.c,
      i: even,
    },
    axis,
    spin,
    across,
  }
}

/// Every turning part of the drive line
pub struct Shafts {
  /// The engine's turning parts with the crank's pulley and the clutch's
  /// flywheel, cover, pressure plate, springs and levers
  pub fly: Shaft,
  /// The fan on the water pump, which a belt turns from the crank
  pub fan: Shaft,
  /// The clutch's disc: its facings, plates and damper springs
  pub disc: Shaft,
  /// The disc's hub, with the clutch's shaft it is splined to
  pub hub: Shaft,
  pub prop: Shaft,
  /// The gearbox's input shaft with its gears
  pub input: Shaft,
  /// The five gears that ride free on the output shaft
  pub free: [Shaft; 5],
  /// The output shaft with its hubs, sleeves, rings and pinion
  pub output: Shaft,
  pub idler: Shaft,
  /// The differential's carrier with the crown wheel and the spiders
  pub carrier: Shaft,
  /// Each side gear, left then right, with its half shaft's spin
  pub side: [Shaft; 2],
}

/// The drive line's turning parts from the car's, the clutch's and the
/// gearbox's nodes. The crank turns clockwise seen from the front, so it
/// and all up to the gearbox's input turn about the car's -X; the output
/// shaft and its gears turn against them in the forward gears, and the
/// carrier and side gears turn as the wheels do
pub fn shafts(files: &Files) -> Shafts {
  let (back, left) = (v3(-1.0, 0.0, 0.0), V3::Y);
  let gb = &files.gearbox;
  let mut on_output: Vec<String> = vec!["gbx_output".into()];
  for h in gb.get("hubs").arr() {
    on_output.push(format!("gbx_sleeve_{}", h.get("name").text()));
  }
  for g in 1..=5 {
    on_output.push(format!("gbx_ring_{g}"));
  }
  let on_output: Vec<&str> = on_output.iter().map(|n| n.as_str()).collect();
  // the half shafts are drawn as parts that stretch from frame to hub;
  // each turns with its side gear
  let half = |corner: &str| {
    files
      .design(&["drivetrain", "half_shaft_spin_inertia_kg_m2", corner])
      .num()
  };
  assert!(
    files.part("gbx_side_left").c.y > 0.0,
    "the left side gear is on the right"
  );
  // the crank, rods and cams are inside the closed block and not drawn
  let hidden = files
    .design(&["engine", "crank_train_declared", "total"])
    .num();
  let on_crank = [
    "clu_flywheel",
    "clu_plate",
    "clu_springs",
    "clu_levers",
    "crank_pulley",
  ];
  Shafts {
    fly: shaft(files, &on_crank, back, hidden),
    fan: shaft(files, &["fan"], back, 0.0),
    disc: shaft(files, &["clu_disc"], back, 0.0),
    hub: shaft(files, &["clu_disc_hub", "clu_shaft"], back, 0.0),
    prop: shaft(files, &["propshaft"], files.at("propshaft", "axis"), 0.0),
    input: shaft(files, &["gbx_input"], back, 0.0),
    free: std::array::from_fn(|g| {
      shaft(files, &[&format!("gbx_gear_{}", g + 1)], V3::X, 0.0)
    }),
    output: shaft(files, &on_output, V3::X, 0.0),
    idler: shaft(files, &["gbx_idler"], V3::X, 0.0),
    carrier: shaft(
      files,
      &["gbx_carrier", "gbx_spider_upper", "gbx_spider_lower"],
      left,
      0.0,
    ),
    side: [
      shaft(files, &["gbx_side_left"], left, half("RL")),
      shaft(files, &["gbx_side_right"], left, half("RR")),
    ],
  }
}

/// The engine's own turning parts at the crank, kg m^2, as built: what
/// the designer's sum for them should come to
pub fn engine_inertia(files: &Files) -> f64 {
  let s = shafts(files);
  let belt = files.at_num("fan", "speed_per_crank");
  let clutch: f64 =
    ["clu_flywheel", "clu_plate", "clu_springs", "clu_levers"]
      .iter()
      .map(|n| shaft(files, &[n], s.fly.axis, 0.0).spin)
      .sum();
  s.fly.spin - clutch + s.fan.spin * belt * belt
}

/// The bodies and joints of the drive line
pub struct Line {
  pub fly: usize,
  pub fan: usize,
  pub disc: usize,
  pub hub: usize,
  pub prop: usize,
  pub input: usize,
  pub free: [usize; 5],
  pub output: usize,
  pub idler: usize,
  pub carrier: usize,
  pub side: [usize; 2],
  pub clutch_j: usize,
  /// The torsion damper's element
  pub damper: usize,
  pub diff_j: usize,
  pub works: Works,
}

/// A turning part as a body on its hinge to the chassis; returns the body
/// and the hinge
fn spun(
  w: &mut World,
  f: &Frame,
  chassis: usize,
  name: &str,
  s: &Shaft,
) -> (usize, usize) {
  let c = s.weight.c;
  let b = w.add_body(
    Body::new(name, f.p(c.x, c.y, c.z))
      .with_rot(f.q.mul(Q::between(V3::Z, s.axis)))
      .with_mass(s.weight.m, v3(s.across, s.across, s.spin)),
  );
  let at = w.bodies[b].pos;
  let j = Joint::hinge(&w.bodies, chassis, b, at, f.d(s.axis));
  (b, w.add_joint(j))
}

/// The engine's shaft, clutch, gearbox, final drive and differential, as
/// the clutch's and gearbox's specs have them. Gears in mesh, dogs in
/// mesh and the differential are rows the world solves all at once; the
/// clutch's disc and the synchromesh cones are friction
fn drive_line(
  w: &mut World,
  f: &Frame,
  chassis: usize,
  files: &Files,
) -> Line {
  let all = shafts(files);
  let (fly, _) = spun(w, f, chassis, "flywheel", &all.fly);
  let (fan, _) = spun(w, f, chassis, "fan", &all.fan);
  let (disc, _) = spun(w, f, chassis, "clutch_disc", &all.disc);
  let (hub, _) = spun(w, f, chassis, "clutch_hub", &all.hub);
  let (prop, _) = spun(w, f, chassis, "propshaft", &all.prop);
  let (input, in_hinge) = spun(w, f, chassis, "input", &all.input);
  let mut free = [0usize; 5];
  for g in 0..5 {
    let name = format!("gear{}", g + 1);
    free[g] = spun(w, f, chassis, &name, &all.free[g]).0;
  }
  let (output, out_hinge) = spun(w, f, chassis, "output", &all.output);
  let (idler, idler_hinge) = spun(w, f, chassis, "idler", &all.idler);
  let (carrier, _) = spun(w, f, chassis, "carrier", &all.carrier);
  let side = [
    spun(w, f, chassis, "side_l", &all.side[0]).0,
    spun(w, f, chassis, "side_r", &all.side[1]).0,
  ];
  let (ex, ey) = (f.d(V3::X), f.d(V3::Y));
  let gb = &files.gearbox;
  let loss = gb.get("losses");
  let bearings = loss.get("bearing_torque_N_m").num()
    * loss.get("bearings_per_shaft").num();
  let free_drag = loss.get("free_gear_drag_N_m").num();
  w.joints[in_hinge].hinge_mut().drag = bearings;
  w.joints[out_hinge].hinge_mut().drag = bearings;
  // the idler on its shaft drags as a free gear does on its
  w.joints[idler_hinge].hinge_mut().drag = free_drag;
  // the clutch's disc, between the flywheel and the clutch's shaft
  let j = Joint::lock(&w.bodies, fly, disc, NONE, ex, ex, 0.0);
  let clutch_j = w.add_joint(j);
  // the disc turns its hub through the torsion damper: coil springs, the
  // washers' friction against the twist, and stops either way
  let td = files.clutch.get("torsion_damper");
  let j = Joint::lock(
    &w.bodies,
    disc,
    hub,
    NONE,
    ex,
    ex,
    td.get("hysteresis_N_m").num(),
  );
  w.add_joint(j);
  let j =
    Joint::stops(&w.bodies, disc, hub, ex, td.get("travel_rad").num());
  let stops_j = w.add_joint(j);
  let springs = TorsionDamper::new(
    &w.bodies,
    disc,
    hub,
    stops_j,
    td.get("rate_N_m_per_rad").num(),
  );
  let damper = w.add_element(Box::new(springs));
  let mesh = |w: &mut World,
              a: usize,
              b: usize,
              axes: (V3, V3),
              z: (f64, f64),
              on: bool| {
    let mut j =
      Joint::gear(&w.bodies, a, b, chassis, axes.0, axes.1, z.0, z.1);
    j.exact = true;
    j.enabled = on;
    w.add_joint(j)
  };
  // the belt turns the fan as the crank turns, faster by the pulleys
  let belt = files.at_num("fan", "speed_per_crank");
  mesh(w, fly, fan, (ex, -ex), (belt, 1.0), true);
  // the propeller shaft's joints, taken as straight: each end turns as
  // the shaft it is flanged to
  let along = f.d(all.prop.axis);
  mesh(w, hub, prop, (ex, along), (1.0, 1.0), true);
  mesh(w, prop, input, (along, ex), (1.0, 1.0), true);
  let (pairs, rev) = teeth(files);
  let mut sel_j = [0usize; 5];
  for g in 0..5 {
    mesh(w, input, free[g], (ex, ex), pairs[g], true);
    // what joins the gear to the output shaft: its drag on the shaft,
    // the ring's cone, or the dogs (see gearbox.rs)
    let mut j = Joint::lock(&w.bodies, free[g], output, NONE, ex, ex, 0.0);
    j.exact = true;
    sel_j[g] = w.add_joint(j);
  }
  // reverse: through the idler the output turns as the input does. The
  // tie is between the two shafts themselves, and the idler follows the
  // input, so that the light idler does not have to pass the torque
  let tie = mesh(w, input, output, (ex, -ex), (rev[0], rev[2]), false);
  let follow = mesh(w, input, idler, (ex, ex), (rev[0], rev[1]), false);
  let fd = gb.get("final_drive");
  let z = (fd.get("pinion_teeth").num(), fd.get("crown_teeth").num());
  let fd_j = mesh(w, output, carrier, (ex, -ey), z, true);
  let mut j = Joint::differential(&w.bodies, carrier, side[0], side[1], ey);
  j.exact = true;
  let diff_j = w.add_joint(j);
  Line {
    fly,
    fan,
    disc,
    hub,
    prop,
    input,
    free,
    output,
    idler,
    carrier,
    side,
    clutch_j,
    damper,
    diff_j,
    works: Works {
      chassis,
      input,
      output,
      free,
      sel_j,
      rev_j: [tie, follow],
      out_hinge,
      fd_j,
      pinion: z.0,
      rev_out: rev[2],
    },
  }
}

/// What moves with a sleeve besides its own rail and fork: the shift
/// shaft and rod, one to one, and the gear lever through its foot's reach
/// from its ball
pub fn shift_mass(files: &Files) -> f64 {
  let ball = motion(files, "gear_lever", &["pivot"]);
  let foot = files.at("shift_rod", "a");
  let lever = files.part("gear_lever");
  let d = lever.c - ball;
  let about = lever.i.r[1][1] + lever.m * (d.x * d.x + d.z * d.z);
  files.part("shift_rod").m
    + files.part("shift_shaft").m
    + about / (foot - ball).len2()
}

/// The gearbox's selector as its spec has it, with the car's gate and
/// lever
pub fn gearbox(files: &Files, works: Works) -> Gearbox {
  let gb = &files.gearbox;
  let s = gb.get("synchro");
  let n = |k: &str| s.get(k).num();
  let syn = Synchro::new(
    n("sleeve_travel"),
    n("ring_contact_at"),
    n("dogs_meet_at"),
    (n("detent_force_N"), n("detent_width")),
    (
      n("cone_mean_radius"),
      n("cone_half_angle_deg"),
      n("cone_mu"),
    ),
    n("dog_mean_radius"),
    (
      n("dog_teeth"),
      n("dog_tooth_fraction"),
      n("dog_chamfer_deg"),
      n("dog_mu"),
    ),
  );
  let shift = shift_mass(files);
  let number = |j: &Json| match j {
    Json::Null => None,
    j => Some(gear_number(j)),
  };
  let hubs: Vec<Hub> = gb
    .get("hubs")
    .arr()
    .iter()
    .map(|h| {
      let name = h.get("name").text();
      let mass = files.part(&format!("gbx_sleeve_{name}")).m
        + files.part(&format!("gbx_rail_{name}")).m
        + files.part("gbx_selector").m
        + shift;
      let gears =
        [number(h.get("gear_ahead")), number(h.get("gear_behind"))];
      Hub::new(name, gears, mass)
    })
    .collect();
  assert!(
    hubs.len() == 3,
    "the works figures have room for three rails"
  );
  let hub_of = |rail: &str| {
    hubs
      .iter()
      .position(|h| h.name == rail)
      .unwrap_or_else(|| panic!("no rail {rail}"))
  };
  // the gate: the gearbox says which rail and which way, the car's lever
  // which plane of the gate the rail is in
  let planes = match files.control(&["gear", "rails_by_plane"]) {
    Json::Obj(m) => m,
    _ => panic!("rails_by_plane is not a table"),
  };
  let plane_of = |rail: &str| -> f64 {
    planes
      .iter()
      .find(|(_, v)| v.text() == rail)
      .map(|(k, _)| k.parse().expect("a plane's number"))
      .unwrap_or_else(|| panic!("rail {rail} has no plane"))
  };
  let names = ["1", "2", "3", "4", "5", "R"];
  let gate: [Slot; 6] = std::array::from_fn(|k| {
    let g = gb.get("gate").get(names[k]);
    let rail = g.get("rail").text();
    let slot = Slot {
      hub: hub_of(rail),
      way: g.get("direction").num(),
      plane: plane_of(rail),
    };
    let lever = files.control(&["gear", "gate", names[k]]);
    assert!(
      lever.get("plane").num() == slot.plane
        && lever.get("along").num() == slot.way,
      "the car's gate and the gearbox's differ at {}",
      names[k]
    );
    slot
  });
  let l = gb.get("losses");
  let mu = l.get("tooth_friction_mu").num();
  let lost = |z: &[f64]| {
    mu * std::f64::consts::PI * z.iter().map(|z| 1.0 / z).sum::<f64>()
  };
  let (pairs, rev) = teeth(files);
  let mut loss = [0.0; 7];
  for g in 0..5 {
    loss[g] = lost(&[pairs[g].0, pairs[g].1]);
  }
  loss[5] = lost(&[rev[0], rev[1], rev[1], rev[2]]);
  let fd = gb.get("final_drive");
  loss[6] =
    lost(&[fd.get("pinion_teeth").num(), fd.get("crown_teeth").num()]);
  let r = gb.get("reverse");
  let idler = Idler {
    rocker: r.get("rocker").get("ratio").num(),
    mesh_at: r.get("mesh_starts_at").num(),
    clash_v: r.get("clash_speed_m_s").num(),
    r_in: r.get("pitch_radii").get("input").num(),
    r_out: r.get("pitch_radii").get("output").num(),
    clashing: false,
  };
  let rev_hub = gate[5].hub;
  let mut out = Gearbox::new(syn, hubs, rev_hub, idler, gate, works);
  out.loss = loss;
  out.bearing_drag =
    l.get("bearing_torque_N_m").num() * l.get("bearings_per_shaft").num();
  out.free_drag = l.get("free_gear_drag_N_m").num();
  out.hand_force =
    assumed::DRIVER_SHIFT * files.control(&["gear", "lever_ratio"]).num();
  out.across_rate = assumed::HAND_ACROSS;
  out.reach = assumed::HAND_REACH;
  out
}

/// What the clutch and the gearbox report for drawing their parts: see
/// the works module
pub fn works_now(car: &Car, w: &mut World) -> [f64; works::COUNT] {
  use works::*;
  let mut out = [0.0; COUNT];
  let look = car.look.as_ref().expect("only the new car has works");
  if let Some(c) = &car.clutch {
    let bearing = c.slave_travel() / c.law.fork;
    out[CLUTCH_PEDAL] = c.pedal_angle;
    out[BEARING] = bearing;
    out[FORK] = bearing / look.fork_arm;
    out[LIFT] = c.lift();
  }
  if let Some(el) = car.gearbox {
    let g = w.element::<Gearbox>(el);
    let x = g.along();
    out[ACROSS] = g.across;
    out[ALONG] = (x / look.lever_foot).asin();
    out[ROD] = x;
    for n in 0..3 {
      out[RAIL + n] = g.hubs[n].x;
    }
    let back = g.hubs[g.rev_hub].x.max(0.0);
    out[IDLER] = g.idler.slid(back);
    out[ROCKER] = (back / look.rocker_top).asin();
    out[HAND] = if g.on_knob() { 1.0 } else { 0.0 };
    // the lever's foot is a ball in the socket of the shift shaft's
    // crank arm: across the gate it swings the arm, and the shaft, the
    // rod and the selector turn. The lever turns against the plane's
    // sign about +X, and its tilt along the gate shortens the foot's
    // reach across
    let lean = -look.across * g.across;
    let aside = look.lever_foot * out[ALONG].cos() * lean.sin();
    out[SELECT] = -(aside / look.crank_arm).asin();
    for n in 0..3 {
      out[KEYS + n] = g.hubs[n].x.clamp(-look.keys_reach, look.keys_reach);
    }
  }
  // the spiders turn by the right side gear's turn on the left one, times
  // side over spider teeth, halved. Both side gears' own axes run along
  // their turn, so the turn between them is about that axis
  let (l, r) = (w.bodies[car.side[0]].rot, w.bodies[car.side[1]].rot);
  let between = l.conj().mul(r);
  let apart = 2.0 * between.z.atan2(between.w);
  out[SPIDER] = 0.5 * apart * car.spec.tooth.side / car.spec.tooth.dpin;
  out
}

/// A body whose axes are given from the car's, with a weight in car axes
fn weighed(name: &str, f: &Frame, turn: Q, wt: Weight) -> Body {
  let r = turn.to_m3();
  let own = r.transpose().mul_m(&wt.i).mul_m(&r);
  // rounding must not leave the tensor lopsided
  let own = own.add(&own.transpose()).scale(0.5);
  Body::new(name, f.p(wt.c.x, wt.c.y, wt.c.z))
    .with_rot(f.q.mul(turn))
    .with_tensor(wt.m, own)
}

/// The bodies that stand for one corner's moving parts
pub struct Corner {
  pub wheel: Weight,
  pub carrier: Weight,
  pub lower: Weight,
  pub upper: Weight,
}

/// Each body's weight from the rig's parts. A link or a damper has no body
/// of its own: each of the two it joins carries half of it
pub fn corner_weights(files: &Files, k: usize) -> Corner {
  let name = CORNERS[k];
  let front = k < 2;
  let node = |what: &str| format!("{what}_{name}");
  let mut carrier = vec![
    files.part(&node("carrier")),
    files.half(&node(if front { "tie_rod" } else { "toe_link" })),
    files.half(&node("brake_hose")),
  ];
  if !front {
    carrier.push(files.half(&node("drive_shaft")));
    carrier.push(files.half(&node("handbrake_cable")));
  }
  let mut lower = vec![files.part(&node("lower_arm"))];
  let mut upper = vec![files.part(&node("upper_arm"))];
  let damper = [
    files.half(&node("damper_body")),
    files.half(&node("damper_rod")),
    files.half(&node("spring")),
  ];
  if front {
    lower.extend(damper);
    lower.push(files.half(&node("drop_link")));
  } else {
    upper.extend(damper);
  }
  Corner {
    wheel: files.part(&node("wheel")),
    carrier: Weight::sum(&carrier),
    lower: Weight::sum(&lower),
    upper: Weight::sum(&upper),
  }
}

/// The rack, with the half of each tie rod that it carries
fn rack_weight(files: &Files) -> Weight {
  Weight::sum(&[
    files.part("rack"),
    files.half("tie_rod_FL"),
    files.half("tie_rod_FR"),
  ])
}

/// What is left for the chassis body: the car with both aboard less every
/// part that has a body of its own
pub fn chassis_weight(files: &Files) -> Weight {
  let s = shafts(files);
  let mut apart = vec![
    s.fly.weight,
    s.fan.weight,
    s.disc.weight,
    s.hub.weight,
    s.prop.weight,
    s.input.weight,
    s.output.weight,
    s.idler.weight,
    s.carrier.weight,
    s.side[0].weight,
    s.side[1].weight,
  ];
  apart.extend(s.free.iter().map(|g| g.weight));
  apart.push(rack_weight(files));
  apart.push(files.part("steering_wheel"));
  apart.push(files.part("starting_handle"));
  for k in 0..4 {
    let c = corner_weights(files, k);
    apart.extend([c.wheel, c.carrier, c.lower, c.upper]);
  }
  files.weight("empty_with_occupants").less(&apart)
}

/// Put the new car into the world. Body 0 is taken to be the ground
pub fn build(
  w: &mut World,
  origin: V3,
  yaw: f64,
  surface: Surface,
  terrain: Arc<Terrain>,
  spec: CarSpec,
) -> Car {
  let files = Files::read();
  let f = Frame {
    origin,
    q: Q::from_axis_angle(V3::Z, yaw),
  };
  let place = |p: V3| f.p(p.x, p.y, p.z);
  let (ex, ey) = (f.d(V3::X), f.d(V3::Y));
  // the turn from car axes to those of a body whose Z lies along the axle
  let axle = Q::from_axis_angle(V3::X, -std::f64::consts::FRAC_PI_2);

  let body = chassis_weight(&files);
  let chassis = w.add_body(weighed("chassis", &f, Q::IDENT, body));
  let line = drive_line(w, &f, chassis, &files);

  // steering: the rack across, the wheel on its column, and the pinion
  let held = rack_weight(&files);
  let rack = w.add_body(weighed("rack", &f, Q::IDENT, held));
  let wheel_at = files.at("steering_wheel", "pivot");
  // the wheel's weight is taken at its pivot, so that the hinge on the
  // column goes through it
  let rim = Weight {
    c: wheel_at,
    ..files.part("steering_wheel")
  };
  let steer_body = w.add_body(weighed("steering_wheel", &f, Q::IDENT, rim));
  let p = w.bodies[rack].pos;
  let j = Joint::slider(&w.bodies, chassis, rack, p, ey);
  w.add_joint(j);
  // the column's axis taken towards the driver, so that a positive turn is
  // to the left as the driver sees it
  let column = -f.d(files.at("steering_wheel", "axis"));
  let p = w.bodies[steer_body].pos;
  let mut j = Joint::hinge(&w.bodies, chassis, steer_body, p, column);
  j.hinge_mut().servo = Some(Servo {
    target: 0.0,
    k: 400.0,
    c: 40.0,
    max_torque: 160.0,
  });
  let servo_j = w.add_joint(j);
  // the steering arms lead the axle: the rack goes left to steer left
  let travel = files.design(&["steering", "rack_travel_to_lock_m"]).num();
  let ratio = travel / spec.max_steer_wheel;
  let j = Joint::rack_pinion(
    &w.bodies, rack, steer_body, chassis, ey, column, ratio,
  );
  w.add_joint(j);

  let mut wheel = [0usize; 4];
  let mut upright = [0usize; 4];
  let mut arm_lo = [0usize; 4];
  let mut arm_hi = [0usize; 4];
  let mut hub_hinge = [0usize; 4];
  let mut brake_j = [0usize; 4];
  let mut tire_el = [0usize; 4];
  let mut parts = Vec::new();
  let mut links = Vec::new();
  for k in 0..4 {
    let name = CORNERS[k];
    let front = k < 2;
    let node = |what: &str| format!("{what}_{name}");
    let wts = corner_weights(&files, k);
    wheel[k] = w.add_body(weighed(&node("wheel"), &f, axle, wts.wheel));
    upright[k] =
      w.add_body(weighed(&node("carrier"), &f, axle, wts.carrier));
    arm_lo[k] =
      w.add_body(weighed(&node("lower_arm"), &f, Q::IDENT, wts.lower));
    arm_hi[k] =
      w.add_body(weighed(&node("upper_arm"), &f, Q::IDENT, wts.upper));
    // wishbones: a hinge on the frame, a ball joint on the carrier
    for (arm, which) in [(arm_lo[k], "lower_arm"), (arm_hi[k], "upper_arm")]
    {
      let n = node(which);
      let a = place(files.at(&n, "pivot"));
      let b = place(files.at(&n, "axis_to"));
      let j = Joint::hinge(&w.bodies, chassis, arm, a, b - a);
      w.add_joint(j);
      let ball = place(files.at(&n, "ball"));
      let j = Joint::ball(&w.bodies, arm, upright[k], ball);
      w.add_joint(j);
    }
    // the link that sets the wheel's heading: the tie rod from the rack in
    // front, the toe link from the frame at the rear
    let (link_node, inner_body) = if front {
      (node("tie_rod"), rack)
    } else {
      (node("toe_link"), chassis)
    };
    let inner = files.at(&link_node, "pivot");
    let outer = files.at(&link_node, "aims_at");
    let j = Joint::rod(
      &w.bodies,
      inner_body,
      upright[k],
      place(inner),
      place(outer),
    );
    w.add_joint(j);
    // coil over damper: from an arm to the frame, the lower arm in front
    // and the upper one at the rear
    let arm = if front { arm_lo[k] } else { arm_hi[k] };
    let damper = node("damper_body");
    let low = files.at(&damper, "pivot");
    let top = files.at(&damper, "aims_at");
    let u = unit(&files, k);
    assert!(
      ((top - low).len() - u.drawn).abs() < 1.0e-6,
      "damper {name} is not where the linkage puts it"
    );
    let mut j = Joint::spring_damper(
      &w.bodies,
      arm,
      chassis,
      place(low),
      place(top),
      u.drawn + u.squeeze,
      u.rate,
      u.bump,
    );
    j.coil = Some(Coil {
      rebound: u.rebound,
      shortest: u.shortest,
      longest: u.longest,
      stop_k: assumed::STOP_K,
      stop_c: assumed::STOP_C,
    });
    w.add_joint(j);
    // hub bearing, as a plain hinge, and the brake
    let hub = files.at(&node("wheel"), "pivot");
    let j = Joint::hinge(&w.bodies, upright[k], wheel[k], place(hub), ey);
    hub_hinge[k] = w.add_joint(j);
    let j = Joint::lock(&w.bodies, upright[k], wheel[k], NONE, ey, ey, 0.0);
    brake_j[k] = w.add_joint(j);
    if !front {
      // the half shaft: the wheel turns as its side gear does
      let s = line.side[k - 2];
      let mut j =
        Joint::gear(&w.bodies, s, wheel[k], chassis, ey, -ey, 1.0, 1.0);
      j.exact = true;
      w.add_joint(j);
    }
    // the tyre as drawn, stiff enough that the design load squashes it to
    // the height it is drawn at
    let (radius, half) = files.tyre(name);
    let (heavy, centre) = design_weight(&files);
    let ahead = front_share(&files, centre);
    let share = if front { ahead } else { 1.0 - ahead };
    let load = heavy * 9.81 * share * 0.5;
    let mut tyre = TireSpec::racing(radius, 2.0 * half);
    tyre.kz = load / (radius - hub.z);
    tire_el[k] = w.add_element(Box::new(
      Tire::new(wheel[k], tyre, surface.clone())
        .with_terrain(terrain.clone()),
    ));

    // what is drawn on this corner
    let mut fixed = |what: &str, body: usize| {
      parts.push(Part::Fixed {
        node: node(what),
        body,
      })
    };
    fixed("wheel", wheel[k]);
    fixed("carrier", upright[k]);
    fixed("lower_arm", arm_lo[k]);
    fixed("upper_arm", arm_hi[k]);
    let mut aim = |what: &str, a: usize, b: usize, stretch: bool| {
      let n = node(what);
      let pivot = files.at(&n, "pivot");
      let to = files.at(&n, "aims_at");
      parts.push(Part::Aim {
        node: n.clone(),
        a,
        b,
        pivot,
        aim: to,
        stretch,
      });
      (n, a, b, pivot, to)
    };
    let mut solid = Vec::new();
    solid.push(aim("damper_body", arm, chassis, false));
    solid.push(aim("damper_rod", chassis, arm, false));
    aim("spring", arm, chassis, true);
    if front {
      solid.push(aim("tie_rod", rack, upright[k], false));
    } else {
      solid.push(aim("toe_link", chassis, upright[k], false));
      solid.push(aim("drive_shaft", chassis, upright[k], true));
      aim("handbrake_cable", chassis, upright[k], true);
    }
    aim("brake_hose", chassis, upright[k], true);
    // the stiff members also meet the ground, at the thickness drawn
    for (n, a, b, from, to) in solid {
      links.push(Link {
        a,
        la: w.bodies[a].local_point(place(from)),
        b,
        lb: w.bodies[b].local_point(place(to)),
        r: files.girth(&n, from, to),
      });
    }
  }
  // the front anti-roll bar: see AntiRollBar
  let mut bar = [0usize; 2];
  let mut ends = Vec::new();
  for k in 0..2 {
    let name = CORNERS[k];
    let arm = format!("arb_arm_{name}");
    let drop = format!("drop_link_{name}");
    let at = files.at(&arm, "pivot");
    let (end, foot) = (files.at(&drop, "pivot"), files.at(&drop, "aims_at"));
    bar[k] = w.add_body(Body::new(&arm, place(at)).with_rot(f.q));
    ends.push(BarEnd {
      arm: bar[k],
      lower: arm_lo[k],
      pivot: w.bodies[chassis].local_point(place(at)),
      reach: end - at,
      foot: w.bodies[arm_lo[k]].local_point(place(foot)),
      link: (foot - end).len(),
      turn: 0.0,
    });
    parts.push(Part::Fixed {
      node: arm,
      body: bar[k],
    });
    parts.push(Part::Aim {
      node: drop,
      a: bar[k],
      b: arm_lo[k],
      pivot: end,
      aim: foot,
      stretch: false,
    });
  }
  w.add_element(Box::new(AntiRollBar {
    chassis,
    ends: [ends[0], ends[1]],
    rate: bar_rate(&files),
    damping: assumed::BAR_DAMPING,
    last: [0.0; 2],
  }));
  parts.push(Part::Fixed {
    node: "body".into(),
    body: chassis,
  });
  parts.push(Part::Fixed {
    node: "rack".into(),
    body: rack,
  });
  parts.push(Part::Fixed {
    node: "steering_wheel".into(),
    body: steer_body,
  });
  for who in ["driver", "passenger"] {
    parts.push(Part::Fixed {
      node: who.into(),
      body: chassis,
    });
  }
  // the clutch's and the gearbox's parts: each on the shaft it turns
  // with, or on the frame. The rig's axis for a part that slides runs
  // back along the car
  {
    let on = |node: &str, body: usize| Part::Fixed {
      node: node.into(),
      body,
    };
    let slid =
      |node: &str, body: usize, place: usize, by: f64| Part::Works {
        node: node.into(),
        body,
        slide: Some((files.at(node, "axis"), place, by)),
        turn: None,
      };
    let turned = |node: &str, place: usize, by: f64| Part::Works {
      node: node.into(),
      body: chassis,
      slide: None,
      turn: Some((
        files.at(node, "pivot"),
        files.at(node, "axis"),
        place,
        by,
      )),
    };
    for node in ["clu_bell", "gbx_case", "gbx_idler_shaft"] {
      parts.push(on(node, chassis));
    }
    let on_crank = ["clu_flywheel", "clu_springs", "clu_levers"];
    for node in on_crank.into_iter().chain(["crank_pulley"]) {
      parts.push(on(node, line.fly));
    }
    parts.push(on("fan", line.fan));
    parts.push(slid("clu_plate", line.fly, works::LIFT, 1.0));
    parts.push(on("clu_disc", line.disc));
    for node in ["clu_disc_hub", "clu_shaft"] {
      parts.push(on(node, line.hub));
    }
    parts.push(on("propshaft", line.prop));
    parts.push(on("gbx_input", line.input));
    parts.push(slid("clu_bearing", chassis, works::BEARING, -1.0));
    // the fork's inner end pushes the bearing forward: about the rig's
    // axis for it that is a turn backward
    parts.push(turned("clu_fork", works::FORK, -1.0));
    parts.push(on("gbx_output", line.output));
    for g in 0..5 {
      parts.push(on(&format!("gbx_gear_{}", g + 1), line.free[g]));
      parts.push(on(&format!("gbx_ring_{}", g + 1), line.output));
    }
    for (n, h) in files.gearbox.get("hubs").arr().iter().enumerate() {
      let name = h.get("name").text();
      let rail = works::RAIL + n;
      parts.push(slid(
        &format!("gbx_sleeve_{name}"),
        line.output,
        rail,
        1.0,
      ));
      parts.push(slid(&format!("gbx_rail_{name}"), chassis, rail, 1.0));
      // the shift keys go with the sleeve as far as the ring
      parts.push(slid(
        &format!("gbx_keys_{name}"),
        line.output,
        works::KEYS + n,
        1.0,
      ));
    }
    parts.push(slid("gbx_idler", line.idler, works::IDLER, -1.0));
    // its fork slides with it and does not turn
    parts.push(slid("gbx_idler_fork", chassis, works::IDLER, -1.0));
    parts.push(turned("gbx_rocker", works::ROCKER, 1.0));
    parts.push(on("gbx_carrier", line.carrier));
    // the spiders go round with the carrier, their weight a part of it,
    // and turn on the cross pin as the side gears differ
    for node in ["gbx_spider_upper", "gbx_spider_lower"] {
      parts.push(Part::Works {
        node: node.into(),
        body: line.carrier,
        slide: None,
        turn: Some((
          files.at(node, "pivot"),
          files.at(node, "turns_about"),
          works::SPIDER,
          1.0,
        )),
      });
    }
    parts.push(on("gbx_side_left", line.side[0]));
    parts.push(on("gbx_side_right", line.side[1]));
    // the selector slides with the shift rod and turns with it to the
    // rail's jaw. Its axis in the rig runs back along the car
    let back = files.at("gbx_selector", "axis");
    assert!(
      (back - v3(-1.0, 0.0, 0.0)).len() < 1.0e-9,
      "the selector's axis does not run back along the car"
    );
    parts.push(Part::Works {
      node: "gbx_selector".into(),
      body: chassis,
      slide: Some((back, works::ROD, 1.0)),
      turn: Some((
        files.at("gbx_selector", "pivot"),
        back,
        works::SELECT,
        -1.0,
      )),
    });
  }
  let controlled = files.moved_by_controls();
  for node in &controlled {
    parts.push(Part::Control {
      node: node.clone(),
      body: chassis,
    });
  }
  // the starting handle: a pendulum on the crank's line, which runs along
  // the car through the rig's pivot
  let swing = |key: &str| files.control(&["crank", "free_swing", key]).num();
  let hang = files.part("starting_handle");
  let handle = w.add_body(weighed("starting_handle", &f, Q::IDENT, hang));
  let through = files.at("starting_handle", "pivot");
  let on_line = v3(hang.c.x, through.y, through.z);
  let j = Joint::hinge(&w.bodies, chassis, handle, place(on_line), ex);
  w.add_joint(j);
  w.add_element(Box::new(CrankDamper {
    chassis,
    handle,
    damping: swing("damping_N_m_s_per_rad"),
  }));
  let grip = on_line - v3(0.0, 0.0, swing("grip_lever"));
  let grip = CrankGrip {
    body: handle,
    at: w.bodies[handle].local_point(place(grip)),
    drag_area: swing("grip_cd") * swing("grip_area_m2"),
  };
  parts.push(Part::Fixed {
    node: "starting_handle".into(),
    body: handle,
  });
  // no part of the model may go undrawn, or be drawn twice
  let mut claimed: Vec<&str> = parts
    .iter()
    .map(|p| match p {
      Part::Fixed { node, .. }
      | Part::Aim { node, .. }
      | Part::Control { node, .. }
      | Part::Works { node, .. } => node.as_str(),
    })
    .collect();
  claimed.sort_unstable();
  let mut drawn = files.glb.mesh_nodes();
  drawn.sort_unstable();
  assert!(
    claimed == drawn,
    "parts {claimed:?} are not the model's {drawn:?}"
  );

  // the ground meets exactly what is drawn
  let touching = |w: &mut World, body: usize, tris: Vec<[V3; 3]>| {
    let own = tris
      .into_iter()
      .map(|t| t.map(|p| w.bodies[body].local_point(f.p(p.x, p.y, p.z))))
      .collect();
    let c = MeshContact::new(w, body, 0, terrain.clone(), own, 0.4);
    w.add_element(Box::new(c))
  };
  let mut on_chassis = Vec::new();
  // (the starting handle meets the ground as it hangs at rest)
  for node in ["body", "driver", "passenger", "starting_handle"] {
    on_chassis.extend(files.all(node));
  }
  // of the clutch and the gearbox, their housings: the rest is inside
  for node in ["clu_bell", "gbx_case"] {
    on_chassis.extend(files.all(node));
  }
  // what the controls move, where it is drawn
  for node in &controlled {
    on_chassis.extend(files.all(node));
  }
  let skin_el = touching(w, chassis, on_chassis);
  let mut wishbone_els = Vec::new();
  for k in 0..4 {
    for (body, what) in [(arm_lo[k], "lower_arm"), (arm_hi[k], "upper_arm")]
    {
      let tris = files.all(&format!("{what}_{}", CORNERS[k]));
      wishbone_els.push(touching(w, body, tris));
    }
  }
  wishbone_els.push(touching(w, rack, files.all("rack")));
  // the bar arms' ends and the drop links move with the wishbones, to a few
  // millimetres, so they meet the ground as parts of those
  for k in 0..2 {
    let mut tris = files.all(&format!("arb_arm_{}", CORNERS[k]));
    tris.extend(files.all(&format!("drop_link_{}", CORNERS[k])));
    wishbone_els.push(touching(w, arm_lo[k], tris));
  }
  wishbone_els.push(touching(w, steer_body, files.all("steering_wheel")));
  let mut upright_els = [0usize; 4];
  let mut spinner_els = [0usize; 4];
  let mut rim_els = [0usize; 4];
  for k in 0..4 {
    let name = CORNERS[k];
    let tris = files.all(&format!("carrier_{name}"));
    upright_els[k] = touching(w, upright[k], tris);
    let node = format!("wheel_{name}");
    let hub = files.glb.car_triangles(&node, &|m| {
      m.starts_with("wheel_hub") || m.starts_with("chrome")
    });
    spinner_els[k] = touching(w, wheel[k], hub);
    let mut steel = files
      .glb
      .car_triangles(&node, &|m| m.starts_with("wheel_alloy"));
    steel.extend(files.glb.car_triangles(&node, &|m| m.starts_with("disc")));
    let points: Vec<V3> = steel
      .into_iter()
      .flatten()
      .map(|p| w.bodies[wheel[k]].local_point(place(p)))
      .collect();
    let c = RimContact::new(wheel[k], terrain.clone(), &points);
    rim_els[k] = w.add_element(Box::new(c));
  }
  let c = LinkContact::new(w, 0, terrain.clone(), links, 0.4);
  let spring_el = w.add_element(Box::new(c));
  let mut curve = assumed::TORQUE_LOW.to_vec();
  curve.extend(designer::TORQUE);
  curve.push(assumed::TORQUE_OVER);
  let engine = Engine::new(
    line.fly,
    chassis,
    assumed::IDLE_RPM,
    designer::LIMIT_RPM,
    curve,
  );
  let engine_el = w.add_element(Box::new(engine));
  // the engine runs, with the clutch up and the box in neutral: the input
  // shaft and the gears on the output turn with it
  let running = 1500.0 * std::f64::consts::TAU / 60.0;
  let (pairs, _) = teeth(&files);
  for b in [line.fly, line.disc, line.hub, line.prop, line.input] {
    w.bodies[b].ang = w.bodies[b].rot.rot(V3::Z) * running;
  }
  let belt = files.at_num("fan", "speed_per_crank");
  w.bodies[line.fan].ang =
    w.bodies[line.fan].rot.rot(V3::Z) * (running * belt);
  for g in 0..5 {
    let b = line.free[g];
    let turns = running * pairs[g].0 / pairs[g].1;
    w.bodies[b].ang = w.bodies[b].rot.rot(V3::Z) * turns;
  }
  let gearbox_el = w.add_element(Box::new(gearbox(&files, line.works)));

  let mut carrying = vec![chassis, rack, steer_body, handle, bar[0], bar[1]];
  carrying.extend([line.fly, line.fan, line.disc, line.hub, line.prop]);
  carrying.extend([line.input, line.output, line.idler]);
  carrying.extend(line.free);
  carrying.extend([line.carrier, line.side[0], line.side[1]]);
  for k in 0..4 {
    carrying.extend([wheel[k], upright[k], arm_lo[k], arm_hi[k]]);
  }
  let rests = carrying
    .into_iter()
    .map(|body| {
      let b = &w.bodies[body];
      Rest {
        body,
        p: f.q.inv_rot(b.pos - origin),
        q: f.q.conj().mul(b.rot),
      }
    })
    .collect();

  let mut car = Car::build_placeholder();
  car.chassis = chassis;
  car.fly = line.fly;
  // what the clutch's disc turns: the far side of the clutch from the
  // flywheel
  car.input = line.disc;
  // the old car's layshaft, sixth gear and differential pins have no like
  // here: the gears are on the input shaft, reverse has an idler, and the
  // spiders ride the carrier
  car.lay = line.input;
  car.main = line.output;
  for g in 0..5 {
    car.free[g] = line.free[g];
    car.sel_j[g] = line.works.sel_j[g];
  }
  car.free[5] = line.idler;
  car.sel_j[5] = line.works.rev_j[0];
  car.carrier = line.carrier;
  car.side = line.side;
  car.pin = [line.carrier; 2];
  car.clutch_j = line.clutch_j;
  car.lsd_j = line.diff_j;
  car.clutch = Some(Box::new(clutch(&files)));
  car.gearbox = Some(gearbox_el);
  car.damper = Some((line.damper, line.hub));
  car.wheel = wheel;
  car.upright = upright;
  car.arm_lo = arm_lo;
  car.arm_hi = arm_hi;
  car.bar = Some(bar);
  car.crank = Some(grip);
  car.brakes = Some(Box::new(brakes(&files)));
  car.rack = rack;
  car.steer_body = steer_body;
  car.hub_hinge = hub_hinge;
  car.brake_j = brake_j;
  car.servo_j = servo_j;
  car.engine_el = engine_el;
  car.skin_el = skin_el;
  car.wishbone_els = wishbone_els;
  car.spring_el = spring_el;
  car.rim_els = rim_els;
  car.upright_els = upright_els;
  car.spinner_els = spinner_els;
  car.tire_el = tire_el;
  // plain hinges for the hubs: the model draws no bearing balls
  car.lod = Lod::Hinge;
  car.spec = spec;
  // the fork's arm from its pivot to the release bearing
  let fork = files.clutch.get("interfaces").get("fork_arms").arr()[0].num();
  let rocker = files.gearbox.get("reverse").get("rocker");
  let ball = motion(&files, "gear_lever", &["pivot"]);
  let foot = files.at("shift_rod", "a");
  let shaft = motion(&files, "shift_shaft", &["pivot"]);
  let look = Look {
    parts,
    rests,
    fork_arm: fork,
    lever_foot: (foot - ball).len(),
    rocker_top: rocker.get("top_z").num() - rocker.get("pivot_z").num(),
    crank_arm: foot.z - shaft.z,
    across: files
      .control(&["gear", "deg_across_per_plane"])
      .num()
      .to_radians(),
    keys_reach: files
      .gearbox
      .get("synchro")
      .get("ring_contact_at")
      .num(),
  };
  // the lever across the gate must bring the selector's finger to each
  // rail's jaw: the turn drawn from the lever is the gearbox's own. The
  // gearbox's +X runs back along the car, so its turns are the other way
  // round from the car's
  let by_rail = files
    .gearbox
    .get("node_axes")
    .get("gbx_selector")
    .get("turn_by_rail");
  for (plane, rail) in [(1.0, "1R"), (0.0, "23"), (-1.0, "45")] {
    assert!(
      files.control(&["gear", "rails_by_plane", &format!("{plane}")]).text()
        == rail,
      "plane {plane} of the gate is not rail {rail}"
    );
    let lean: f64 = -look.across * plane;
    let turn = -(look.lever_foot * lean.sin() / look.crank_arm).asin();
    assert!(
      (turn + by_rail.get(rail).num()).abs() < 2.0e-3,
      "the lever turns the selector {turn:.4} rad to rail {rail}, the \
       gearbox wants {:.4}",
      -by_rail.get(rail).num()
    );
  }
  car.look = Some(Box::new(look));
  car
}
