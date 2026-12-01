//! The new car's brakes, each part doing its own work
//!
//! The foot pushes on the brake pedal's pad. The pedal turns on its hinge
//! and drives the master cylinder's piston along its bore through the
//! pushrod. One thing is magic, as the owner has ruled: the hydraulic line.
//! The pressure is the piston's force over its bore, the same at every
//! caliper at once, and the fluid's volume is kept. The caliper pistons
//! then push the pads onto both faces of each disc, after taking up the
//! pads' clearance, and the pads' friction on the disc is what brakes.
//! The handbrake is all mechanical: the hand pulls the lever, the lever a
//! cable, an equaliser shares it between the rear calipers, and their
//! levers press the same pads. The cable is the owner's other magic: in an
//! ideal sleeve it never sags, so it has no free play, and it can only
//! pull. How far the lever goes comes from the pads' clearance and give.
//!
//! The pedal and the lever are light and their linkages stiff, so each is
//! solved exactly, as one body turning on its hinge with the rest of its
//! linkage placed by the drawn geometry. In the solver's soft joints such
//! light parts give way, as the anti-roll bar's arms did.
//!
//! The pads' friction limit goes to the lock between each wheel and its
//! carrier. A friction contact is solved just so: it holds what it can up
//! to mu times the force that presses it, either way.
use crate::math::*;

/// Parts of a step the linkages are solved in
const PARTS: usize = 64;

/// The brake pedal, pushrod and master cylinder piston, in the car's frame
/// as drawn
#[derive(Clone, Copy, Debug)]
pub struct Pedal {
  /// The hinge, whose axis runs across the car
  pub pivot: V3,
  /// Where the foot presses the pad
  pub pad: V3,
  /// The pushrod's end on the pedal, and its end in the bore
  pub rod_a: V3,
  pub rod_b: V3,
  /// Mass, centre, and inertia about the hinge, of the pedal and the half
  /// of the pushrod that goes with it
  pub mass: f64,
  pub cg: V3,
  pub inertia: f64,
}

/// The handbrake's lever, its cable and the guide the cable runs to
#[derive(Clone, Copy, Debug)]
pub struct HandLever {
  pub pivot: V3,
  /// Where the hand holds it
  pub grip: V3,
  /// The cable's end on the lever, and the guide on the frame
  pub cable: V3,
  pub guide: V3,
  pub mass: f64,
  pub cg: V3,
  pub inertia: f64,
}

/// What the hydraulic line, calipers and pads are made like
#[derive(Clone, Copy, Debug)]
pub struct Calipers {
  /// Area of the master cylinder's bore, and its piston's longest travel
  pub master_area: f64,
  pub stroke: f64,
  /// Area of the caliper pistons on one face of a disc, front and rear
  pub piston_area: [f64; 2],
  /// Each pad's gap to its disc when let go
  pub clearance: f64,
  /// Fluid one caliper and its line take up for each pascal, m^3/Pa
  pub compliance: f64,
  pub mu: f64,
  /// Where the pads bear, out from the axle, front and rear
  pub radius: [f64; 2],
  /// How much further the caliper's handbrake lever's end moves than its
  /// two pads close
  pub hand_ratio: f64,
}

/// The figures nobody has drawn or given
#[derive(Clone, Copy, Debug)]
pub struct Loose {
  /// The master cylinder's return spring: force at rest and rate
  pub spring_force: f64,
  pub spring_rate: f64,
  /// Damping at the pedal's hinge (the driver's leg and the seals) and at
  /// the lever's, N m s/rad
  pub pedal_damping: f64,
  pub lever_damping: f64,
  /// The lever's return spring, as a force at the grip, N, and how far
  /// the lever can go, rad
  pub lever_spring: f64,
  pub lever_most: f64,
}

#[derive(Clone, Debug)]
pub struct BrakeSystem {
  pub pedal: Pedal,
  pub lever: HandLever,
  pub calipers: Calipers,
  pub loose: Loose,
  /// The driver's foot on the pad and hand on the grip with the controls
  /// fully on, N
  pub foot_most: f64,
  pub hand_most: f64,
  /// The pedal's and lever's turns from drawn, and their rates
  pub pedal_angle: f64,
  pedal_rate: f64,
  pub lever_angle: f64,
  lever_rate: f64,
  /// The line's pressure now, Pa
  pub pressure: f64,
  /// Force pressing the pads on each face of each disc, N
  pub clamp: [f64; 4],
  /// What each disc's pads can hold, N m
  pub torque: [f64; 4],
  /// Energy the damping at the pedal, and at the lever, has taken up so
  /// far, J
  pub damped: f64,
  pub lever_damped: f64,
  pedal_end: f64,
  went: Option<V3>,
}

/// A point turned about the axis across the car through pivot
fn about(pivot: V3, p: V3, angle: f64) -> V3 {
  pivot + Q::from_axis_angle(V3::Y, angle).rot(p - pivot)
}

/// How far from the hinge's axis a point is
pub(crate) fn reach(pivot: V3, p: V3) -> f64 {
  let d = p - pivot;
  d.x.hypot(d.z)
}

/// A weight's turning force about the hinge's axis under a pull per kg
pub(crate) fn weighs(
  pivot: V3,
  cg: V3,
  angle: f64,
  mass: f64,
  pull: V3,
) -> f64 {
  (about(pivot, cg, angle) - pivot).cross(pull * mass).y
}

impl Pedal {
  /// How far the master cylinder's piston has gone in with the pedal
  /// turned by angle: the pushrod keeps its length and its far end keeps to
  /// the bore, which runs along the car
  pub fn piston(&self, angle: f64) -> f64 {
    let a = about(self.pivot, self.rod_a, angle);
    let w = self.rod_b - a;
    let long = (self.rod_b - self.rod_a).len2();
    let root = w.x * w.x - (w.len2() - long);
    assert!(root > 0.0, "the pushrod does not reach its bore");
    -w.x + root.sqrt()
  }

  /// How far the foot has moved the pad
  pub fn travel(&self, angle: f64) -> f64 {
    angle * reach(self.pivot, self.pad)
  }
}

impl HandLever {
  /// How far the cable is drawn out of the guide with the lever turned
  pub fn pull(&self, angle: f64) -> f64 {
    (about(self.pivot, self.cable, angle) - self.guide).len()
      - (self.cable - self.guide).len()
  }
}

impl Calipers {
  /// The fluid the pads' clearance takes before any presses
  pub fn take_up(&self) -> f64 {
    // two calipers an end, a pad on each face of each
    let front = 2.0 * 2.0 * self.piston_area[0];
    let rear = 2.0 * 2.0 * self.piston_area[1];
    (front + rear) * self.clearance
  }

  /// The line's pressure when the master cylinder has pushed out volume
  pub fn pressure(&self, volume: f64) -> f64 {
    ((volume - self.take_up()) / (4.0 * self.compliance)).max(0.0)
  }

  /// How stiffly a rear caliper's pads press back, N a metre of each pad:
  /// what gives in the caliper is what the line's compliance says
  pub fn rear_give(&self) -> f64 {
    2.0 * self.piston_area[1].powi(2) / self.compliance
  }

  /// The force pressing each rear pad when the equaliser has drawn the
  /// caliper levers pulled metres
  pub fn hand_clamp(&self, pulled: f64) -> f64 {
    let each = pulled.max(0.0) / self.hand_ratio / 2.0;
    self.rear_give() * (each - self.clearance).max(0.0)
  }

  /// The torque the pads of one disc can hold, clamped with force a face
  pub fn friction(&self, end: usize, force: f64) -> f64 {
    2.0 * self.mu * force * self.radius[end]
  }
}

impl BrakeSystem {
  pub fn new(
    pedal: Pedal,
    lever: HandLever,
    calipers: Calipers,
    loose: Loose,
    foot_most: f64,
    hand_most: f64,
  ) -> BrakeSystem {
    // the pedal's turn at the end of the master cylinder's stroke
    let (mut a, mut b) = (0.0, 1.4);
    assert!(pedal.piston(b) > calipers.stroke, "the pedal stops short");
    for _ in 0..60 {
      let m = 0.5 * (a + b);
      if pedal.piston(m) < calipers.stroke {
        a = m;
      } else {
        b = m;
      }
    }
    BrakeSystem {
      pedal,
      lever,
      calipers,
      loose,
      foot_most,
      hand_most,
      pedal_angle: 0.0,
      pedal_rate: 0.0,
      lever_angle: 0.0,
      lever_rate: 0.0,
      pressure: 0.0,
      clamp: [0.0; 4],
      torque: [0.0; 4],
      damped: 0.0,
      lever_damped: 0.0,
      pedal_end: a,
      went: None,
    }
  }

  /// The turning force on the pedal about its hinge, + pressing
  fn pedal_force(&self, angle: f64, foot: f64, pull: V3) -> f64 {
    let p = &self.pedal;
    let step = 1.0e-6;
    let per_rad =
      (p.piston(angle + step) - p.piston(angle - step)) / (2.0 * step);
    let s = p.piston(angle);
    let line = self.calipers.pressure(self.calipers.master_area * s);
    // the piston pushes back with the line's pressure and its spring
    let back = line * self.calipers.master_area
      + self.loose.spring_force
      + self.loose.spring_rate * s;
    // the foot pushes square to the pad
    foot * reach(p.pivot, p.pad) + weighs(p.pivot, p.cg, angle, p.mass, pull)
      - back * per_rad
  }

  /// The turning force on the handbrake's lever, + pulling it on
  fn lever_force(&self, angle: f64, hand: f64, pull: V3) -> f64 {
    let l = &self.lever;
    let step = 1.0e-6;
    let per_rad =
      (l.pull(angle + step) - l.pull(angle - step)) / (2.0 * step);
    // the cable can only pull: slack the other way, it does nothing
    let clamp = self.calipers.hand_clamp(l.pull(angle));
    let tension = 2.0 * clamp / self.calipers.hand_ratio;
    hand * reach(l.pivot, l.grip)
      + weighs(l.pivot, l.cg, angle, l.mass, pull)
      - tension * per_rad
  }

  /// Move the pedal and lever on by dt with the driver's foot and hand at
  /// 0 to 1, and press the pads. pull is gravity less the car's own
  /// acceleration, in the car's frame: what weighs on a part of it. The
  /// returned torques are what the four discs' pads can hold
  fn solve(&mut self, foot: f64, hand: f64, pull: V3, dt: f64) -> [f64; 4] {
    let h = dt / PARTS as f64;
    let foot = clamp(foot, 0.0, 1.0) * self.foot_most;
    let hand = clamp(hand, 0.0, 1.0);
    for _ in 0..PARTS {
      // each turns by its own equation of motion, taken implicitly in the
      // stiffness so that the firm pedal does not ring
      let d = 1.0e-6;
      let q = self.pedal_force(self.pedal_angle, foot, pull);
      let slope =
        (self.pedal_force(self.pedal_angle + d, foot, pull) - q) / d;
      let i = self.pedal.inertia;
      self.pedal_rate = (i * self.pedal_rate + h * q)
        / (i + h * self.loose.pedal_damping - h * h * slope.min(0.0));
      self.damped += h * self.loose.pedal_damping * self.pedal_rate.powi(2);
      self.pedal_angle += h * self.pedal_rate;
      if self.pedal_angle <= 0.0 {
        self.pedal_angle = 0.0;
        self.pedal_rate = self.pedal_rate.max(0.0);
      } else if self.pedal_angle >= self.pedal_end {
        self.pedal_angle = self.pedal_end;
        self.pedal_rate = self.pedal_rate.min(0.0);
      }
      // the hand pulls as asked, against the lever's return spring: it
      // is a fly-off lever, which drops when the hand lets go
      let push = hand * self.hand_most - self.loose.lever_spring;
      let q = self.lever_force(self.lever_angle, push, pull);
      let slope =
        (self.lever_force(self.lever_angle + d, push, pull) - q) / d;
      let i = self.lever.inertia;
      self.lever_rate = (i * self.lever_rate + h * q)
        / (i + h * self.loose.lever_damping - h * h * slope.min(0.0));
      self.lever_damped +=
        h * self.loose.lever_damping * self.lever_rate.powi(2);
      self.lever_angle += h * self.lever_rate;
      if self.lever_angle <= 0.0 {
        self.lever_angle = 0.0;
        self.lever_rate = self.lever_rate.max(0.0);
      } else if self.lever_angle >= self.loose.lever_most {
        self.lever_angle = self.loose.lever_most;
        self.lever_rate = self.lever_rate.min(0.0);
      }
    }
    let s = self.pedal.piston(self.pedal_angle);
    self.pressure = self.calipers.pressure(self.calipers.master_area * s);
    let by_hand =
      self.calipers.hand_clamp(self.lever.pull(self.lever_angle));
    for k in 0..4 {
      let end = k / 2;
      let mut force = self.pressure * self.calipers.piston_area[end];
      if end == 1 {
        force += by_hand;
      }
      self.clamp[k] = force;
      self.torque[k] = self.calipers.friction(end, force);
    }
    self.torque
  }

  /// The same, finding what weighs on the parts from how the car moves:
  /// its velocity now, its turn, and the gravity about it
  pub fn step(
    &mut self,
    foot: f64,
    hand: f64,
    gravity: V3,
    velocity: V3,
    turn: Q,
    dt: f64,
  ) -> [f64; 4] {
    let was = self.went.replace(velocity).unwrap_or(velocity);
    let pull = turn.inv_rot(gravity - (velocity - was) * (1.0 / dt));
    self.solve(foot, hand, pull, dt)
  }
}
