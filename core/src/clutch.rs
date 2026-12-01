//! The new car's clutch, each part doing its own work
//!
//! Richy's clutch component (its physics/clutch_law.py, 2026-11-30): a
//! single dry plate clamped between flywheel and pressure plate by coil
//! springs. The foot pushes the pedal's pad, the pedal drives the master
//! cylinder's piston through its pushrod, and the line is the one piece of
//! magic, as for the brakes: its pressure is the piston's force over its
//! bore, the same at the slave, and the fluid's volume is kept. The
//! slave's piston works the fork, the fork the release bearing, and the
//! bearing the levers, which pull the pressure plate off against the
//! springs.
//!
//! The facings are drawn rigid, with no cushion springs. So once the
//! bearing has taken up its free play the clamp falls with the slave's
//! force and nothing moves, until the levers' pull beats the springs and
//! the plate lifts.
//!
//! What the disc can carry is friction: mu times the clamp times the
//! facings' mean radius, on two faces. It holds with the static figure and
//! drags with the kinetic one while it slips. Those two go to the lock
//! between the flywheel and the input shaft.
use crate::body::Body;
use crate::brakes::{reach, weighs, Pedal};
use crate::joint::twist;
use crate::math::*;
use crate::world::Element;
use std::any::Any;

/// Parts of a step the pedal is solved in
const PARTS: usize = 64;

/// The clutch's own figures, from its spec
#[derive(Clone, Copy, Debug)]
pub struct ClutchLaw {
  pub mu_static: f64,
  pub mu_kinetic: f64,
  /// The facings' mean radius, and how many faces rub
  pub mean_radius: f64,
  pub faces: f64,
  /// All the springs' rate together, and their clamp with the plate home
  pub spring_rate: f64,
  pub clamp_home: f64,
  /// Fork and lever ratios: bearing force over slave force, and the pull
  /// on the plate over the bearing's force
  pub fork: f64,
  pub lever: f64,
  /// The bearing's free play, and the plate's lift at the slave's stop
  pub free_play: f64,
  pub lift_most: f64,
  pub slave_area: f64,
}

impl ClutchLaw {
  /// The springs' clamp on the disc under the slave's force
  pub fn clamp(&self, slave: f64) -> f64 {
    assert!(slave >= 0.0, "the slave cannot pull");
    (self.clamp_home - self.lever * self.fork * slave).max(0.0)
  }

  /// The torque the disc holds with that clamp, and drags with slipping
  pub fn capacity(&self, clamp: f64) -> (f64, f64) {
    let grip = clamp * self.mean_radius * self.faces;
    (self.mu_static * grip, self.mu_kinetic * grip)
  }

  /// How far the pressure plate is lifted off under the slave's force
  pub fn lift(&self, slave: f64) -> f64 {
    let pull = self.lever * self.fork * slave;
    clamp(
      (pull - self.clamp_home) / self.spring_rate,
      0.0,
      self.lift_most,
    )
  }

  /// Where the slave's piston stands under its force: through the free
  /// play at any force at all, then still while the plate holds, then on
  /// as the plate lifts, to its stop
  pub fn slave_travel(&self, slave: f64) -> f64 {
    if slave <= 0.0 {
      return 0.0;
    }
    self.fork * (self.free_play + self.lever * self.lift(slave))
  }
}

/// The clutch's master cylinder and line
#[derive(Clone, Copy, Debug)]
pub struct ClutchLine {
  pub master_area: f64,
  /// The master cylinder piston's travel with the pedal on its stop
  pub stroke: f64,
  /// Fluid the line takes up for each pascal, m^3/Pa
  pub compliance: f64,
  /// The master cylinder's return spring: force at rest, and rate
  pub spring_force: f64,
  pub spring_rate: f64,
}

#[derive(Clone, Debug)]
pub struct ClutchSystem {
  pub pedal: Pedal,
  pub law: ClutchLaw,
  pub line: ClutchLine,
  /// The driver's foot on the pad with the control fully on, N
  pub foot_most: f64,
  /// Damping at the pedal's hinge, N m s/rad
  pub damping: f64,
  /// The pedal's turn from drawn, and its rate
  pub pedal_angle: f64,
  pedal_rate: f64,
  /// The line's pressure, Pa, and the slave piston's force, N
  pub pressure: f64,
  pub slave: f64,
  /// The springs' clamp on the disc now, N
  pub clamp: f64,
  /// Energy the pedal's damping has taken up so far, J
  pub damped: f64,
  pedal_end: f64,
  went: Option<V3>,
}

impl ClutchSystem {
  pub fn new(
    pedal: Pedal,
    law: ClutchLaw,
    line: ClutchLine,
    foot_most: f64,
    damping: f64,
  ) -> ClutchSystem {
    // the pedal's turn at the end of the master cylinder's stroke
    let (mut a, mut b) = (0.0, 1.4);
    assert!(
      pedal.piston(b) > line.stroke,
      "the clutch pedal stops short"
    );
    for _ in 0..60 {
      let m = 0.5 * (a + b);
      if pedal.piston(m) < line.stroke {
        a = m;
      } else {
        b = m;
      }
    }
    let clamp = law.clamp_home;
    ClutchSystem {
      pedal,
      law,
      line,
      foot_most,
      damping,
      pedal_angle: 0.0,
      pedal_rate: 0.0,
      pressure: 0.0,
      slave: 0.0,
      clamp,
      damped: 0.0,
      pedal_end: a,
      went: None,
    }
  }

  /// The furthest the pedal turns
  pub fn pedal_end(&self) -> f64 {
    self.pedal_end
  }

  /// The line's pressure when the master cylinder has pushed out volume:
  /// the slave takes its travel times its bore, the line its compliance
  pub fn pressure_at(&self, volume: f64) -> f64 {
    let law = &self.law;
    let give = self.line.compliance;
    // fluid for each metre the plate lifts, and to take up the free play
    let per_lift = law.slave_area * law.fork * law.lever;
    let free = law.slave_area * law.fork * law.free_play;
    if volume <= free {
      return 0.0;
    }
    // the plate holds
    let p = (volume - free) / give;
    if p * per_lift <= law.clamp_home {
      return p;
    }
    // the plate lifts against its springs
    let p = (volume - free + per_lift * law.clamp_home / law.spring_rate)
      / (give + per_lift * per_lift / law.spring_rate);
    let at_stop = law.clamp_home + law.spring_rate * law.lift_most;
    if p * per_lift <= at_stop {
      return p;
    }
    // the slave is on its stop
    (volume - free - per_lift * law.lift_most) / give
  }

  /// The turning force on the pedal about its hinge, + pressing
  fn pedal_force(&self, angle: f64, foot: f64, pull: V3) -> f64 {
    let p = &self.pedal;
    let step = 1.0e-6;
    let per_rad =
      (p.piston(angle + step) - p.piston(angle - step)) / (2.0 * step);
    let s = p.piston(angle);
    let line = self.pressure_at(self.line.master_area * s);
    let back = line * self.line.master_area
      + self.line.spring_force
      + self.line.spring_rate * s;
    foot * reach(p.pivot, p.pad) + weighs(p.pivot, p.cg, angle, p.mass, pull)
      - back * per_rad
  }

  /// Move the pedal on by dt with the driver's foot at 0 to 1. pull is
  /// gravity less the car's own acceleration, in the car's frame. Returns
  /// what the disc holds and what it drags with, N m
  fn solve(&mut self, foot: f64, pull: V3, dt: f64) -> (f64, f64) {
    let h = dt / PARTS as f64;
    let foot = clamp(foot, 0.0, 1.0) * self.foot_most;
    for _ in 0..PARTS {
      // implicit in the stiffness, as the brake pedal is
      let d = 1.0e-6;
      let q = self.pedal_force(self.pedal_angle, foot, pull);
      let slope =
        (self.pedal_force(self.pedal_angle + d, foot, pull) - q) / d;
      let i = self.pedal.inertia;
      self.pedal_rate = (i * self.pedal_rate + h * q)
        / (i + h * self.damping - h * h * slope.min(0.0));
      self.damped += h * self.damping * self.pedal_rate.powi(2);
      self.pedal_angle += h * self.pedal_rate;
      if self.pedal_angle <= 0.0 {
        self.pedal_angle = 0.0;
        self.pedal_rate = self.pedal_rate.max(0.0);
      } else if self.pedal_angle >= self.pedal_end {
        self.pedal_angle = self.pedal_end;
        self.pedal_rate = self.pedal_rate.min(0.0);
      }
    }
    let s = self.pedal.piston(self.pedal_angle);
    self.pressure = self.pressure_at(self.line.master_area * s);
    self.slave = self.pressure * self.law.slave_area;
    self.clamp = self.law.clamp(self.slave);
    self.law.capacity(self.clamp)
  }

  /// The same, finding what weighs on the pedal from how the car moves
  pub fn step(
    &mut self,
    foot: f64,
    gravity: V3,
    velocity: V3,
    turn: Q,
    dt: f64,
  ) -> (f64, f64) {
    let was = self.went.replace(velocity).unwrap_or(velocity);
    let pull = turn.inv_rot(gravity - (velocity - was) * (1.0 / dt));
    self.solve(foot, pull, dt)
  }

  /// The foot's push on the pad that just frees the disc, with the pedal
  /// held still, N
  pub fn foot_to_free(&self) -> f64 {
    let law = &self.law;
    let slave = law.clamp_home / (law.lever * law.fork);
    let pressure = slave / law.slave_area;
    // the pedal's turn at which the line has come up to that
    let (mut a, mut b) = (0.0, self.pedal_end);
    for _ in 0..60 {
      let m = 0.5 * (a + b);
      let s = self.pedal.piston(m);
      if self.pressure_at(self.line.master_area * s) < pressure {
        a = m;
      } else {
        b = m;
      }
    }
    let pull = v3(0.0, 0.0, -9.81);
    -self.pedal_force(b, 0.0, pull) / reach(self.pedal.pivot, self.pedal.pad)
  }

  /// How far the pressure plate is off the disc, and the slave's piston
  /// out, now
  pub fn lift(&self) -> f64 {
    self.law.lift(self.slave)
  }

  pub fn slave_travel(&self) -> f64 {
    // the free play is taken up as the fluid comes, before any force
    let s = self.pedal.piston(self.pedal_angle);
    let free = self.law.fork * self.law.free_play;
    let came = self.line.master_area * s / self.law.slave_area;
    if self.slave <= 0.0 {
      came.min(free)
    } else {
      self.law.slave_travel(self.slave)
    }
  }
}

/// The springs of the disc's torsion damper: the disc's facings turn
/// against its hub, on the clutch's shaft, by winding coil springs between
/// them. The washers' friction and the stops are joints of the world
/// (a Lock and Stops between the same two bodies); the springs' torque is
/// put on here, each substep, from the twist the two bodies have.
///
/// The torque comes from the twist at the substep's start, and the world
/// then moves the bodies with the speeds it has just found. That keeps
/// the springs' energy without gain or loss over a swing; a torque taken
/// at the substep's end or middle would lose energy each swing in this
/// world, whose turns are stepped with the new speed alone
pub struct TorsionDamper {
  pub disc: usize,
  pub hub: usize,
  /// The stops' joint, which tells whether a stop carries
  pub stops_j: usize,
  /// How the two stood to each other when put together: untwisted
  rest: Q,
  /// N m per rad of twist
  pub rate: f64,
  /// The hub's turn against the disc about their axis, rad, as the last
  /// substep began
  pub twist: f64,
}

impl TorsionDamper {
  pub fn new(
    bs: &[Body],
    disc: usize,
    hub: usize,
    stops_j: usize,
    rate: f64,
  ) -> TorsionDamper {
    TorsionDamper {
      disc,
      hub,
      stops_j,
      rest: bs[disc].rot.conj().mul(bs[hub].rot),
      rate,
      twist: 0.0,
    }
  }

  /// What the springs hold wound up, J
  pub fn energy(&self) -> f64 {
    0.5 * self.rate * self.twist * self.twist
  }
}

impl Element for TorsionDamper {
  fn pre_substep(&mut self, bs: &mut [Body], _h: f64) {
    self.twist = twist(bs, self.disc, self.hub, self.rest, V3::Z);
    let about = bs[self.hub].rot.rot(V3::Z);
    let t = self.rate * self.twist;
    bs[self.hub].storque -= about * t;
    bs[self.disc].storque += about * t;
  }

  fn as_any(&mut self) -> &mut dyn Any {
    self
  }
}
