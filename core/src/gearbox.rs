//! The new car's gearbox selector: sleeves, rings, dogs and the reverse
//! idler, as Richy's gearbox component has them (its physics/synchro_hub.py
//! and reverse_idler.py, 2026-11-30)
//!
//! The shafts and gears are bodies of the world, and gears in mesh are
//! rows of its solver. This element works what joins a free gear to the
//! output shaft. A sleeve is a mass on its rail, pushed by the driver's
//! hand through the lever. From neutral toward a gear it first leaves the
//! detent, then meets the brass ring: its push presses the ring's cone on
//! the gear's, a friction face between gear and shaft, and the ring blocks
//! the sleeve until the two turn together. Then it goes on to the gear's
//! dogs. If its teeth do not face gaps, the dogs' chamfers turn the gear
//! until they do. Past that the gear is locked to the shaft, rigidly.
//! Reverse has no ring: the rail slides an idler into mesh, and its teeth
//! clash if either gear is turning.
//!
//! The losses are friction too: each shaft's bearings drag, each free
//! gear drags on the output, and a loaded mesh loses a share of what it
//! passes.
//!
//! The hand is the driver's: it brings a rail to neutral, moves the lever
//! across the gate when every rail is in neutral (the interlock), and
//! pushes toward the gear until the sleeve is home.
use std::any::Any;

use crate::body::*;
use crate::joint::*;
use crate::math::*;
use crate::world::*;

/// Metres: at a stop
const TOL: f64 = 1.0e-7;

/// The synchromesh's figures, from the gearbox's spec
#[derive(Clone, Copy, Debug)]
pub struct Synchro {
  /// The sleeve's travel from neutral to its end stop
  pub travel: f64,
  /// Where it meets the ring, and the dogs
  pub ring_at: f64,
  pub dogs_at: f64,
  /// The detents: the force to leave one, and its width
  pub detent_f: f64,
  pub detent_w: f64,
  /// Cone torque for each newton pressing the ring
  pub cone_k: f64,
  /// The dogs' mean radius and friction
  pub dog_r: f64,
  pub dog_mu: f64,
  /// The dogs' pitch, rad, and how far off a gap's middle they still pass
  pub pitch: f64,
  pub phi_free: f64,
  /// Tangential force for each newton along the shaft on a chamfer's face
  pub chamfer_k: f64,
}

impl Synchro {
  /// From the spec's figures: cone mean radius, half angle (deg) and
  /// friction; dog teeth, the share of the pitch a tooth takes, chamfer
  /// (deg, included) and friction
  #[allow(clippy::too_many_arguments)]
  pub fn new(
    travel: f64,
    ring_at: f64,
    dogs_at: f64,
    detent: (f64, f64),
    cone: (f64, f64, f64),
    dog_r: f64,
    dogs: (f64, f64, f64, f64),
  ) -> Synchro {
    let (cone_r, half_deg, cone_mu) = cone;
    let (teeth, fraction, chamfer_deg, dog_mu) = dogs;
    let pitch = std::f64::consts::TAU / teeth;
    let b = 0.5 * chamfer_deg.to_radians();
    Synchro {
      travel,
      ring_at,
      dogs_at,
      detent_f: detent.0,
      detent_w: detent.1,
      cone_k: cone_mu * cone_r / half_deg.to_radians().sin(),
      dog_r,
      dog_mu,
      pitch,
      phi_free: 0.5 * pitch * (1.0 - 2.0 * fraction),
      chamfer_k: (b.cos() - dog_mu * b.sin()) / (b.sin() + dog_mu * b.cos()),
    }
  }
}

/// What a sleeve presses on
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Press {
  Nothing,
  /// The ring's cone on a gear's: the gear, and the torque it can pass
  Cone(usize, f64),
  /// The dogs' chamfers: the gear, and the torque on it against the shaft
  Chamfer(usize, f64),
}

/// What happened in the box
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Event {
  /// The sleeve has met a gear's ring, which blocks it
  Ring(usize),
  Synced(usize),
  Engaged(usize),
  Released(usize),
  ReverseIn,
  ReverseOut,
  ReverseClash,
}

/// One synchro hub's sleeve with its rail and fork
#[derive(Clone, Debug)]
pub struct Hub {
  pub name: String,
  /// The gears ahead of the hub (-X of the gearbox, toward the engine's
  /// end of it) and behind it (+X), as indices 0 to 4 for first to fifth
  pub gears: [Option<usize>; 2],
  /// All that moves with the sleeve, reflected to it, kg
  pub mass: f64,
  /// Where the sleeve is along the gearbox's X, from neutral, and its rate
  pub x: f64,
  pub v: f64,
  pub locked: Option<usize>,
  /// Whether each side's ring has let the sleeve by
  released: [bool; 2],
}

/// 0 for the side ahead (-X), 1 for the side behind
fn side_index(s: f64) -> usize {
  if s > 0.0 {
    1
  } else {
    0
  }
}

impl Hub {
  pub fn new(name: &str, gears: [Option<usize>; 2], mass: f64) -> Hub {
    assert!(mass > 0.0, "the sleeve's mass must be positive");
    Hub {
      name: name.into(),
      gears,
      mass,
      x: 0.0,
      v: 0.0,
      locked: None,
      released: [false; 2],
    }
  }

  /// Which way the sleeve is or, at neutral, is pushed: -1, 0 or 1
  fn side(&self, push: f64) -> f64 {
    if self.x.abs() > TOL {
      self.x.signum()
    } else if push > 0.0 {
      1.0
    } else if push < 0.0 {
      -1.0
    } else {
      0.0
    }
  }

  /// The detents' force on the sleeve along +X
  pub fn detent(&self, syn: &Synchro) -> f64 {
    let u = self.x.abs();
    let s = if self.x >= 0.0 { 1.0 } else { -1.0 };
    let k = syn.detent_f / syn.detent_w;
    if u < syn.detent_w {
      -k * self.x
    } else if u > syn.travel - syn.detent_w {
      s * k * (syn.travel - u)
    } else {
      0.0
    }
  }

  /// What the sleeve presses on, with the rail's force along +X and each
  /// gear's dog offset
  pub fn presses(&self, syn: &Synchro, force: f64, phi: &[f64; 5]) -> Press {
    if self.locked.is_some() {
      return Press::Nothing;
    }
    let push = force + self.detent(syn);
    let s = self.side(push);
    if s == 0.0 {
      return Press::Nothing;
    }
    let Some(g) = self.gears[side_index(s)] else {
      return Press::Nothing;
    };
    let (u, p) = (s * self.x, s * push);
    if p <= 0.0 {
      return Press::Nothing;
    }
    if (u - syn.ring_at).abs() < TOL && !self.released[side_index(s)] {
      Press::Cone(g, p * syn.cone_k)
    } else if (u - syn.dogs_at).abs() < TOL && phi[g].abs() > syn.phi_free {
      let torque = p * syn.dog_r * syn.chamfer_k;
      Press::Chamfer(g, -torque.copysign(phi[g]))
    } else {
      Press::Nothing
    }
  }

  /// Move the sleeve on by dt. synced says, for each gear, whether its
  /// cone held in the last step; dog_torque is what the locked gear's dogs
  /// carry; plus_limit is how far the sleeve may go on a side without a
  /// gear (the reverse idler, clashing, holds the rail)
  #[allow(clippy::too_many_arguments)]
  pub fn advance(
    &mut self,
    syn: &Synchro,
    dt: f64,
    force: f64,
    synced: &[bool; 5],
    dog_torque: f64,
    phi: &[f64; 5],
    plus_limit: Option<f64>,
    events: &mut Vec<Event>,
  ) {
    let mut push = force + self.detent(syn);
    if self.locked.is_some() {
      // the dogs' flanks hold against pulling out under load
      let s = self.side(0.0);
      let hold = syn.dog_mu * dog_torque.abs() / syn.dog_r;
      if s * push < 0.0 {
        if push.abs() <= hold {
          push = 0.0;
        } else {
          push -= hold.copysign(push);
        }
      }
    }
    self.v += push / self.mass * dt;
    let (x0, mut x1) = (self.x, self.x + self.v * dt);
    let s = if x1 > 0.0 || (x1 == 0.0 && x0 > 0.0) {
      1.0
    } else {
      -1.0
    };
    let k = side_index(s);
    let (u0, u1) = (s * x0, s * x1);
    let g = self.gears[k];
    let mut stop: Option<f64> = None;
    if let (Some(g), None) = (g, self.locked) {
      if u0 <= syn.ring_at + TOL && u1 > syn.ring_at && !self.released[k] {
        if synced[g] {
          self.released[k] = true;
          events.push(Event::Synced(g));
        } else {
          if u0 < syn.ring_at - TOL {
            events.push(Event::Ring(g));
          }
          stop = Some(syn.ring_at);
        }
      }
      if stop.is_none()
        && u0 <= syn.dogs_at + TOL
        && u1 > syn.dogs_at
        && phi[g].abs() > syn.phi_free
      {
        stop = Some(syn.dogs_at);
      }
    } else if g.is_none() && s > 0.0 {
      if let Some(limit) = plus_limit {
        if u1 > limit {
          stop = Some(limit);
        }
      }
    }
    if u1 > syn.travel {
      stop = Some(stop.map_or(syn.travel, |at| at.min(syn.travel)));
    }
    if let Some(at) = stop {
      if u1 >= at {
        x1 = s * at;
        self.v = 0.0;
      }
    }
    self.x = x1;
    let u = self.x.abs();
    if let Some(g) = g {
      if self.locked.is_none() && u > syn.dogs_at + 1.0e-4 {
        self.locked = Some(g);
        events.push(Event::Engaged(g));
      }
      if self.locked == Some(g) && u < syn.dogs_at {
        self.locked = None;
        events.push(Event::Released(g));
      }
    }
    if u < syn.ring_at - 2.0e-4 {
      // back toward neutral: the rings block again next time
      self.released = [false; 2];
    }
  }
}

/// The reverse idler: slid into mesh by a rocker off the first and reverse
/// rail, with no synchromesh
#[derive(Clone, Copy, Debug)]
pub struct Idler {
  /// How far the idler slides for each metre the rail is drawn back
  pub rocker: f64,
  /// How far it has slid when its teeth start into mesh
  pub mesh_at: f64,
  /// The pitch line speed of either gear above which the teeth clash
  pub clash_v: f64,
  /// Pitch radii of the input's and the output's reverse gears
  pub r_in: f64,
  pub r_out: f64,
  pub clashing: bool,
}

impl Idler {
  /// The idler's slide toward mesh for the rail's place
  pub fn slid(&self, rail_x: f64) -> f64 {
    self.rocker * rail_x.max(0.0)
  }

  /// Whether its teeth are far enough in mesh to carry torque
  pub fn engaged(&self, rail_x: f64) -> bool {
    self.slid(rail_x) >= self.mesh_at + 0.001
  }

  /// How far the rail may go back: to the teeth's first touch while they
  /// would clash, else as far as it likes
  pub fn rail_limit(
    &mut self,
    rail_x: f64,
    w_in: f64,
    w_out: f64,
  ) -> Option<f64> {
    if self.engaged(rail_x) {
      self.clashing = false;
      return None;
    }
    let v = (w_in.abs() * self.r_in).max(w_out.abs() * self.r_out);
    self.clashing = v > self.clash_v;
    self.clashing.then_some(self.mesh_at / self.rocker)
  }
}

/// What the driver's hand is doing with the lever
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Hand {
  /// Off the knob
  Away,
  /// Bringing a rail to neutral and holding it there
  Centre(usize),
  /// Moving the lever across the gate
  Across,
  /// Pushing a rail toward a gear, + back along the gearbox
  Push(usize, f64),
}

/// A place in the gate: the rail and the way along it, + the knob forward,
/// which draws the rail back
#[derive(Clone, Copy, Debug)]
pub struct Slot {
  pub hub: usize,
  pub way: f64,
  /// Which plane of the gate the rail's lever slot is in
  pub plane: f64,
}

/// The bodies and joints of the world the selector works
#[derive(Clone, Copy, Debug)]
pub struct Works {
  pub chassis: usize,
  pub input: usize,
  pub output: usize,
  pub free: [usize; 5],
  /// The friction lock between each free gear and the output
  pub sel_j: [usize; 5],
  /// The reverse train's rows, on while the idler is in mesh
  pub rev_j: [usize; 2],
  /// The output shaft's hinge, whose drag takes the meshes' losses
  pub out_hinge: usize,
  /// The final drive's mesh, with the output shaft its first body, and
  /// the pinion's teeth
  pub fd_j: usize,
  pub pinion: f64,
  /// Teeth of the output's reverse gear
  pub rev_out: f64,
}

pub struct Gearbox {
  pub syn: Synchro,
  pub hubs: Vec<Hub>,
  /// The hub whose rail works the reverse idler
  pub rev_hub: usize,
  pub idler: Idler,
  /// The gate's places for first to fifth, then reverse
  pub gate: [Slot; 6],
  /// The share of its torque a loaded mesh loses: first to fifth, reverse,
  /// final drive
  pub loss: [f64; 7],
  /// What the output's bearings drag with, and each free gear on the shaft
  pub bearing_drag: f64,
  pub free_drag: f64,
  pub works: Works,
  /// Each gear's dog offset from the middle of a gap, rad, and what it is
  /// with the car as drawn
  pub phi: [f64; 5],
  pub phi_drawn: [f64; 5],
  /// The hand's most push at the rail, N, its rate across the gate, planes
  /// a second, the time it takes from the wheel to the knob, s, and what
  /// it is doing
  pub hand_force: f64,
  pub across_rate: f64,
  pub reach: f64,
  pub hand: Hand,
  reached: f64,
  coming: bool,
  /// Where the lever is across the gate, in planes
  pub across: f64,
  /// The cone torque asked of each gear's lock in the last substep
  cone: [f64; 5],
  /// How fast the input and output shafts turned in the last substep,
  /// rad/s
  pub turning: (f64, f64),
  pub time: f64,
  /// What has happened, with the time of each; the oldest are dropped
  pub events: Vec<(f64, Event)>,
}

impl Gearbox {
  /// A box in neutral with the hand off the lever. The losses, the hand's
  /// force and rate, and the dogs' drawn offsets are zero until set
  pub fn new(
    syn: Synchro,
    hubs: Vec<Hub>,
    rev_hub: usize,
    idler: Idler,
    gate: [Slot; 6],
    works: Works,
  ) -> Gearbox {
    Gearbox {
      syn,
      hubs,
      rev_hub,
      idler,
      gate,
      loss: [0.0; 7],
      bearing_drag: 0.0,
      free_drag: 0.0,
      works,
      phi: [0.0; 5],
      phi_drawn: [0.0; 5],
      hand_force: 0.0,
      across_rate: 0.0,
      reach: 0.0,
      hand: Hand::Away,
      reached: 0.0,
      coming: false,
      across: 0.0,
      cone: [0.0; 5],
      turning: (0.0, 0.0),
      time: 0.0,
      events: Vec::new(),
    }
  }

  /// The gear locked to the output: 1 to 5, -1 for reverse, 0 for none
  pub fn gear(&self) -> i32 {
    for h in &self.hubs {
      if let Some(g) = h.locked {
        return g as i32 + 1;
      }
    }
    if self.idler.engaged(self.hubs[self.rev_hub].x) {
      -1
    } else {
      0
    }
  }

  /// The rail that is out of neutral, if one is
  pub fn out_of_neutral(&self) -> Option<usize> {
    self.hubs.iter().position(|h| h.x.abs() > self.syn.detent_w)
  }

  /// The rail whose slot the lever's foot is in
  pub fn under(&self) -> Option<usize> {
    self
      .gate
      .iter()
      .find(|s| (s.plane - self.across).abs() < 1.0e-9)
      .map(|s| s.hub)
  }

  /// How far the rail under the lever's foot stands from neutral, + back
  pub fn along(&self) -> f64 {
    self.under().map_or(0.0, |n| self.hubs[n].x)
  }

  /// Whether the sleeve or the idler is home in the wanted gear
  pub fn home(&self, want: i32) -> bool {
    if want == 0 {
      return self.out_of_neutral().is_none();
    }
    let slot = self.slot(want);
    let h = &self.hubs[slot.hub];
    slot.way * h.x >= self.syn.travel - 1.0e-5
  }

  fn slot(&self, gear: i32) -> Slot {
    match gear {
      1..=5 => self.gate[(gear - 1) as usize],
      -1 => self.gate[5],
      _ => panic!("no gear {gear}"),
    }
  }

  /// The driver's hand, once each control step: toward the gear wanted,
  /// 1 to 5, -1 for reverse, 0 for neutral
  pub fn want(&mut self, want: i32, dt: f64) {
    let across = self.across;
    self.decide(want, dt);
    if self.hand == Hand::Away {
      // nothing to do: the hand is on the wheel, or goes back to it
      self.reached = 0.0;
      self.coming = false;
    } else if self.reached < self.reach {
      // the hand is on its way to the knob: nothing moves yet
      self.reached += dt;
      self.coming = true;
      self.hand = Hand::Away;
      self.across = across;
    } else {
      self.coming = false;
    }
  }

  /// Whether the driver's hand is on the knob, or on its way there
  pub fn on_knob(&self) -> bool {
    self.coming || self.hand != Hand::Away
  }

  /// What the hand would do now toward the gear wanted
  fn decide(&mut self, want: i32, dt: f64) {
    // reverse has no synchromesh. With the car at rest and the input shaft
    // still turning, the driver stops the shaft on first's cone before he
    // goes for reverse: both are on one rail
    let mut want = want;
    if want == -1 && self.gear() != -1 {
      let v_in = self.turning.0.abs() * self.idler.r_in;
      let v_out = self.turning.1.abs() * self.idler.r_out;
      if v_in > self.idler.clash_v && v_out <= self.idler.clash_v {
        want = 1;
      }
    }
    let out = self.out_of_neutral();
    let slot = (want != 0).then(|| self.slot(want));
    if let Some(slot) = slot {
      if self.under() == Some(slot.hub) {
        self.hand = if self.home(want) {
          Hand::Away
        } else {
          Hand::Push(slot.hub, slot.way)
        };
        return;
      }
    }
    // a rail out of neutral comes back first, and is steadied there
    if let Some(n) = out {
      self.hand = Hand::Centre(n);
      return;
    }
    if let Hand::Centre(n) = self.hand {
      let h = &self.hubs[n];
      if h.x.abs() > 1.0e-4 || h.v.abs() > 1.0e-3 {
        return;
      }
    }
    match slot {
      None => self.hand = Hand::Away,
      Some(slot) => {
        // the interlock lets the lever across only with every rail in
        self.hand = Hand::Across;
        let step = self.across_rate * dt;
        self.across += clamp(slot.plane - self.across, -step, step);
      }
    }
  }

  /// The force the hand puts on a rail now, along +X
  fn rail_force(&self, n: usize) -> f64 {
    let f = self.hand_force;
    match self.hand {
      Hand::Centre(k) if k == n => {
        // the hand brings it back and steadies it there
        let h = &self.hubs[n];
        clamp(-3.0e5 * h.x - 2.0e3 * h.v, -f, f)
      }
      Hand::Push(k, way) if k == n => way * f,
      _ => 0.0,
    }
  }
}

impl Element for Gearbox {
  fn govern(&mut self, bs: &mut [Body], js: &mut [Joint], h: f64) {
    let wk = self.works;
    let frame = bs[wk.chassis].ang;
    let spin = |b: usize| (bs[b].ang - frame).dot(bs[b].rot.rot(V3::Z));
    let (w_in, w_out) = (spin(wk.input), spin(wk.output));
    self.turning = (w_in, w_out);
    let locked =
      |hubs: &[Hub], g: usize| hubs.iter().any(|hub| hub.locked == Some(g));
    // the dogs' offsets are the gears' own turn on the shaft: the model
    // draws them facing gaps, and a gear's axis and the shaft's are one
    let mut synced = [false; 5];
    let shaft = bs[wk.output].rot;
    for g in 0..5 {
      let on = shaft.conj().mul(bs[wk.free[g]].rot);
      let turn = 2.0 * on.z.atan2(on.w) + self.phi_drawn[g];
      let p = turn + 0.5 * self.syn.pitch;
      self.phi[g] = p.rem_euclid(self.syn.pitch) - 0.5 * self.syn.pitch;
      // a cone that carried less than it could has brought them together
      synced[g] = self.cone[g] > 0.0 && js[wk.sel_j[g]].lock_holds();
    }
    // the sleeves move
    let mut events = Vec::new();
    let was_in = self.idler.engaged(self.hubs[self.rev_hub].x);
    for n in 0..self.hubs.len() {
      let force = self.rail_force(n);
      let mut limit = None;
      if n == self.rev_hub {
        let x = self.hubs[n].x;
        limit = self.idler.rail_limit(x, w_in, w_out);
        if let Some(at) = limit {
          if force > 0.0 && x >= at - 1.0e-9 {
            events.push(Event::ReverseClash);
          }
        }
      }
      let carried = match self.hubs[n].locked {
        Some(g) => js[wk.sel_j[g]].imp[0],
        None => 0.0,
      };
      let syn = self.syn;
      let phi = self.phi;
      self.hubs[n].advance(
        &syn,
        h,
        force,
        &synced,
        carried,
        &phi,
        limit,
        &mut events,
      );
    }
    let now_in = self.idler.engaged(self.hubs[self.rev_hub].x);
    if now_in != was_in {
      events.push(if now_in {
        Event::ReverseIn
      } else {
        Event::ReverseOut
      });
    }
    // what joins each gear to the shaft in this substep
    let mut hold = [self.free_drag; 5];
    self.cone = [0.0; 5];
    for n in 0..self.hubs.len() {
      if let Some(g) = self.hubs[n].locked {
        hold[g] = RIGID;
        continue;
      }
      match self.hubs[n].presses(&self.syn, self.rail_force(n), &self.phi) {
        Press::Cone(g, torque) => {
          hold[g] += torque;
          self.cone[g] = torque;
        }
        Press::Chamfer(g, torque) => {
          let axis = bs[wk.output].rot.rot(V3::Z);
          bs[wk.free[g]].storque += axis * torque;
          bs[wk.output].storque -= axis * torque;
        }
        Press::Nothing => {}
      }
    }
    for g in 0..5 {
      js[wk.sel_j[g]].set_lock_torque(hold[g]);
    }
    for j in wk.rev_j {
      if js[j].enabled && !now_in {
        js[j].imp = [0.0; 8];
      }
      js[j].enabled = now_in;
    }
    // the loaded meshes' losses, as more drag on the output shaft
    let mut drag = self.bearing_drag;
    for g in 0..5 {
      if locked(&self.hubs, g) {
        drag += self.loss[g] * js[wk.sel_j[g]].imp[0].abs();
      }
    }
    if now_in {
      drag += self.loss[5] * js[wk.rev_j[0]].imp[0].abs() * wk.rev_out;
    }
    drag += self.loss[6] * js[wk.fd_j].imp[0].abs() * wk.pinion;
    js[wk.out_hinge].hinge_mut().drag = drag;

    self.time += h;
    for e in events {
      self.events.push((self.time, e));
    }
    if self.events.len() > 512 {
      self.events.drain(0..256);
    }
  }

  fn as_any(&mut self) -> &mut dyn Any {
    self
  }
}
