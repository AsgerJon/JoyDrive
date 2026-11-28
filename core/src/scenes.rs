//! Toy scenes: jenga tower, rolling balls, dice in a cup
use crate::body::*;
use crate::math::*;
use crate::world::*;

/// xorshift64 random numbers, no dependencies
#[derive(Clone, Debug)]
pub struct Rng(pub u64);

impl Rng {
  pub fn next_u64(&mut self) -> u64 {
    let mut x = self.0;
    x ^= x << 13;
    x ^= x >> 7;
    x ^= x << 17;
    self.0 = x;
    x
  }
  /// Uniform in [0, 1)
  pub fn uni(&mut self) -> f64 {
    (self.next_u64() >> 11) as f64 / (1u64 << 53) as f64
  }
  pub fn range(&mut self, lo: f64, hi: f64) -> f64 {
    lo + (hi - lo) * self.uni()
  }
  pub fn normal(&mut self) -> f64 {
    let u = self.uni().max(1e-12);
    let v = self.uni();
    (-2.0 * u.ln()).sqrt() * (std::f64::consts::TAU * v).cos()
  }
  pub fn quat(&mut self) -> Q {
    let q = Q {
      w: self.normal(),
      x: self.normal(),
      y: self.normal(),
      z: self.normal(),
    };
    q.normalized()
  }
}

pub fn ground(w: &mut World, mu: f64) -> usize {
  w.add_body(Body::static_plane("ground", mu))
}

/// Real size jenga tower, returns the block indices
pub fn jenga(w: &mut World, levels: usize, rng: &mut Rng) -> Vec<usize> {
  let (l, wd, ht) = (0.075, 0.025, 0.015);
  let half = v3(l / 2.0, wd / 2.0, ht / 2.0);
  let mass = 0.017;
  let mut ids = Vec::new();
  for lv in 0..levels {
    let z = ht / 2.0 + lv as f64 * ht;
    for k in -1..=1 {
      let off = k as f64 * wd;
      let jx = rng.range(-0.0004, 0.0004);
      let jy = rng.range(-0.0003, 0.0003);
      let (pos, q) = if lv % 2 == 0 {
        (v3(jx, off + jy, z), Q::IDENT)
      } else {
        (
          v3(off + jy, jx, z),
          Q::from_axis_angle(V3::Z, std::f64::consts::FRAC_PI_2),
        )
      };
      let mut b = Body::solid_box("jenga", pos, half, mass).with_rot(q);
      b.shapes[0].mu = 0.45;
      b.shapes[0].e = 0.05;
      ids.push(w.add_body(b));
    }
  }
  ids
}

/// A heap of steel and rubber balls dropped on a ramp and a floor
pub fn balls(w: &mut World, n: usize, rng: &mut Rng) -> Vec<usize> {
  let mut ids = Vec::new();
  // ramp: a tilted slab
  let tilt = Q::from_axis_angle(V3::Y, 0.35);
  let mut ramp = Body::new("ramp", v3(0.0, 0.0, 0.8)).with_rot(tilt);
  ramp.shapes.push(Shape::new(Geo::Box(v3(1.6, 1.0, 0.03))));
  w.add_body(ramp);
  for i in 0..n {
    let r = rng.range(0.02, 0.05);
    let dens = if i % 2 == 0 { 7800.0 } else { 1100.0 };
    let m = dens * 4.0 / 3.0 * std::f64::consts::PI * r * r * r;
    let p = v3(
      rng.range(-1.2, -0.4),
      rng.range(-0.8, 0.8),
      rng.range(1.4, 3.5),
    );
    let mut b = Body::solid_sphere("ball", p, r, m);
    b.shapes[0].mu = 0.4;
    b.shapes[0].e = if i % 2 == 0 { 0.5 } else { 0.7 };
    b.ang_damp = 0.15;
    b.lin_damp = 0.02;
    ids.push(w.add_body(b));
  }
  ids
}

/// Kinematic cup made of five thin boxes, open at the top
pub fn cup(w: &mut World, pos: V3) -> usize {
  let (r, hgt, t) = (0.04, 0.09, 0.004);
  let mut b = Body::new("cup", pos);
  b.kinematic = true;
  let mu = 0.5;
  let sh = |h: V3, p: V3| Shape::new(Geo::Box(h)).at(p).with_mu(mu, 0.2);
  b.shapes
    .push(sh(v3(r + t, r + t, t / 2.0), v3(0.0, 0.0, 0.0)));
  b.shapes.push(sh(
    v3(t / 2.0, r + t, hgt / 2.0),
    v3(r + t / 2.0, 0.0, hgt / 2.0),
  ));
  b.shapes.push(sh(
    v3(t / 2.0, r + t, hgt / 2.0),
    v3(-r - t / 2.0, 0.0, hgt / 2.0),
  ));
  b.shapes.push(sh(
    v3(r + t, t / 2.0, hgt / 2.0),
    v3(0.0, r + t / 2.0, hgt / 2.0),
  ));
  b.shapes.push(sh(
    v3(r + t, t / 2.0, hgt / 2.0),
    v3(0.0, -r - t / 2.0, hgt / 2.0),
  ));
  w.add_body(b)
}

/// Six dice (16 mm, 5 g) dropped into the cup
pub fn dice(
  w: &mut World,
  cup_pos: V3,
  n: usize,
  rng: &mut Rng,
) -> Vec<usize> {
  let mut ids = Vec::new();
  let half = 0.008;
  for i in 0..n {
    let p = cup_pos
      + v3(
        rng.range(-0.02, 0.02),
        rng.range(-0.02, 0.02),
        0.02 + i as f64 * 0.02,
      );
    let mut b = Body::solid_box("die", p, v3(half, half, half), 0.005)
      .with_rot(rng.quat());
    b.shapes[0].mu = 0.4;
    b.shapes[0].e = 0.35;
    ids.push(w.add_body(b));
  }
  ids
}

/// Drive a kinematic body to a pose over dt
pub fn kinematic_to(b: &mut Body, pos: V3, rot: Q, dt: f64) {
  b.vel = (pos - b.pos) / dt;
  let mut dq = rot.mul(b.rot.conj());
  if dq.w < 0.0 {
    dq = Q {
      w: -dq.w,
      x: -dq.x,
      y: -dq.y,
      z: -dq.z,
    };
  }
  let s = (dq.x * dq.x + dq.y * dq.y + dq.z * dq.z).sqrt();
  let ang = 2.0 * s.atan2(dq.w);
  b.ang = if s > 1e-12 {
    v3(dq.x, dq.y, dq.z) / s * (ang / dt)
  } else {
    V3::ZERO
  };
}

/// Scripted cup motion: shake, then tip over and pour
pub fn cup_pose(t: f64, base: V3) -> (V3, Q) {
  let shake_end = 1.6;
  if t < shake_end {
    let a = 0.03;
    let w = 2.0 * std::f64::consts::TAU;
    let p = base
      + v3(
        a * (w * t).sin(),
        0.4 * a * (1.7 * w * t).sin(),
        0.02 * (w * t).cos(),
      );
    (p, Q::IDENT)
  } else {
    let u = ((t - shake_end) / 0.8).min(1.0);
    let s = u * u * (3.0 - 2.0 * u);
    let ang = s * 2.5;
    let q = Q::from_axis_angle(V3::Y, ang);
    (base + v3(0.04 * s, 0.0, 0.03 * s), q)
  }
}
