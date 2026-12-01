//! Scalar constraint rows solved with soft sequential impulses
use crate::body::*;
use crate::math::*;

#[derive(Clone, Copy, Debug)]
pub enum Soft {
  /// Velocity level, no position correction
  Hard,
  /// Joint softness from the world parameters
  Joint,
  /// Contact softness with speculative separation
  Contact,
  /// Implicit spring, stiffness k and damping c
  Spring(f64, f64),
}

#[derive(Clone, Copy, Debug)]
pub enum Owner {
  None,
  Joint(u32, u8),
  Contact(u32),
  Analytic(u32),
}

/// One scalar constraint touching up to three bodies
#[derive(Clone, Copy, Debug)]
pub struct Row {
  pub b: [usize; 3],
  pub jl: [V3; 3],
  pub ja: [V3; 3],
  pub c: f64,
  pub tgt: f64,
  pub lo: f64,
  pub hi: f64,
  pub acc: f64,
  pub kind: Soft,
  pub inv_k: f64,
  /// Index of the normal row whose impulse bounds this row
  pub fric: usize,
  pub mu: f64,
  pub owner: Owner,
  /// One of the rows the world solves all at once: see World::solve_exact
  pub exact: bool,
}

impl Row {
  pub fn new(kind: Soft) -> Row {
    Row {
      b: [NONE; 3],
      jl: [V3::ZERO; 3],
      ja: [V3::ZERO; 3],
      c: 0.0,
      tgt: 0.0,
      lo: f64::NEG_INFINITY,
      hi: f64::INFINITY,
      acc: 0.0,
      kind,
      inv_k: 0.0,
      fric: NONE,
      mu: 0.0,
      owner: Owner::None,
      exact: false,
    }
  }

  pub fn set(&mut self, slot: usize, body: usize, jl: V3, ja: V3) {
    self.b[slot] = body;
    self.jl[slot] = jl;
    self.ja[slot] = ja;
  }

  /// Compute the effective mass; returns false for a dead row
  pub fn finish(&mut self, bodies: &[Body]) -> bool {
    let mut k = 0.0;
    for i in 0..3 {
      let bi = self.b[i];
      if bi == NONE {
        continue;
      }
      let bd = &bodies[bi];
      k += bd.inv_m * self.jl[i].len2()
        + self.ja[i].dot(bd.inv_iw.mul_v(self.ja[i]));
    }
    self.inv_k = if k > 1e-300 { 1.0 / k } else { 0.0 };
    k > 1e-300
  }

  pub fn apply(&self, bodies: &mut [Body], lambda: f64) {
    for i in 0..3 {
      let bi = self.b[i];
      if bi == NONE {
        continue;
      }
      let bd = &mut bodies[bi];
      bd.vel += self.jl[i] * (bd.inv_m * lambda);
      bd.ang += bd.inv_iw.mul_v(self.ja[i]) * lambda;
    }
  }

  pub fn cdot(&self, bodies: &[Body]) -> f64 {
    let mut s = -self.tgt;
    for i in 0..3 {
      let bi = self.b[i];
      if bi == NONE {
        continue;
      }
      s += self.jl[i].dot(bodies[bi].vel) + self.ja[i].dot(bodies[bi].ang);
    }
    s
  }
}

#[derive(Clone, Copy, Debug)]
pub struct SoftCoef {
  pub bias_rate: f64,
  pub mass_scale: f64,
  pub impulse_scale: f64,
}

pub fn make_soft(hertz: f64, zeta: f64, h: f64) -> SoftCoef {
  if hertz <= 0.0 {
    return SoftCoef {
      bias_rate: 0.0,
      mass_scale: 1.0,
      impulse_scale: 0.0,
    };
  }
  let omega = std::f64::consts::TAU * hertz;
  let a1 = 2.0 * zeta + h * omega;
  let a2 = h * omega * a1;
  let a3 = 1.0 / (1.0 + a2);
  SoftCoef {
    bias_rate: omega / a1,
    mass_scale: a2 * a3,
    impulse_scale: a3,
  }
}

pub struct SolveParams {
  pub h: f64,
  pub joint: SoftCoef,
  pub contact: SoftCoef,
  pub push_out: f64,
}

/// One Gauss Seidel visit of a row
pub fn solve_row(
  rows: &mut [Row],
  i: usize,
  bodies: &mut [Body],
  bias_on: bool,
  p: &SolveParams,
) {
  let row = rows[i];
  if row.inv_k == 0.0 {
    return;
  }
  let cdot = row.cdot(bodies);
  let (bias, ms, is) = match row.kind {
    Soft::Hard => (0.0, 1.0, 0.0),
    Soft::Joint => {
      if bias_on {
        (
          p.joint.bias_rate * row.c,
          p.joint.mass_scale,
          p.joint.impulse_scale,
        )
      } else {
        (0.0, 1.0, 0.0)
      }
    }
    Soft::Contact => {
      if row.c > 0.0 {
        (row.c / p.h, 1.0, 0.0)
      } else if bias_on {
        (
          (p.contact.bias_rate * row.c).max(-p.push_out),
          p.contact.mass_scale,
          p.contact.impulse_scale,
        )
      } else {
        (0.0, 1.0, 0.0)
      }
    }
    Soft::Spring(k, c) => {
      let den = c + p.h * k;
      if den <= 0.0 {
        (0.0, 1.0, 0.0)
      } else {
        let gamma = 1.0 / (p.h * den);
        let beta = p.h * k / den;
        let g = gamma * row.inv_k;
        (beta / p.h * row.c, 1.0 / (1.0 + g), g / (1.0 + g))
      }
    }
  };
  let (lo, hi) = if row.fric != NONE {
    let m = row.mu * rows[row.fric].acc;
    (-m, m)
  } else {
    (row.lo, row.hi)
  };
  let lambda = -row.inv_k * ms * (cdot + bias) - is * row.acc;
  let new = (row.acc + lambda).max(lo).min(hi);
  let applied = new - row.acc;
  rows[i].acc = new;
  if applied != 0.0 {
    row.apply(bodies, applied);
  }
}
