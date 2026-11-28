//! Physical sources of randomness: surface texture, road bumps and wind
use crate::math::*;
use crate::scenes::Rng;

/// Smooth seeded value noise in two dimensions, range about -1..1
#[derive(Clone, Copy, Debug)]
pub struct Noise2 {
  seed: u64,
}

impl Noise2 {
  pub fn new(seed: u64) -> Noise2 {
    Noise2 {
      seed: seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1,
    }
  }

  fn lattice(&self, i: i64, j: i64) -> f64 {
    let mut z = (i as u64).wrapping_mul(0x9E37_79B9_7F4A_7C15)
      ^ (j as u64).wrapping_mul(0xC2B2_AE3D_27D4_EB4F)
      ^ self.seed;
    z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
    z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
    z ^= z >> 31;
    (z >> 11) as f64 / (1u64 << 53) as f64 * 2.0 - 1.0
  }

  /// Noise with feature size `scale` metres
  pub fn at(&self, x: f64, y: f64, scale: f64) -> f64 {
    let (u, v) = (x / scale, y / scale);
    let (i, j) = (u.floor(), v.floor());
    let (fu, fv) = (u - i, v - j);
    let s = |t: f64| t * t * (3.0 - 2.0 * t);
    let (su, sv) = (s(fu), s(fv));
    let (i, j) = (i as i64, j as i64);
    let a = self.lattice(i, j);
    let b = self.lattice(i + 1, j);
    let c = self.lattice(i, j + 1);
    let d = self.lattice(i + 1, j + 1);
    a * (1.0 - su) * (1.0 - sv)
      + b * su * (1.0 - sv)
      + c * (1.0 - su) * sv
      + d * su * sv
  }
}

/// Wind: a steady drift plus mean reverting gusts, in the world frame
#[derive(Clone, Debug)]
pub struct Wind {
  mean: V3,
  gust: V3,
  rng: Rng,
  pub gust_sigma: f64,
  pub tau: f64,
}

impl Wind {
  pub fn calm() -> Wind {
    Wind {
      mean: V3::ZERO,
      gust: V3::ZERO,
      rng: Rng(1),
      gust_sigma: 0.0,
      tau: 3.0,
    }
  }

  pub fn new(seed: u64) -> Wind {
    let mut rng = Rng(seed.wrapping_mul(0xD6E8_FEB8_6659_FD93) | 1);
    for _ in 0..4 {
      rng.next_u64();
    }
    let dir = rng.range(0.0, std::f64::consts::TAU);
    let speed = rng.range(0.0, 4.0);
    Wind {
      mean: v3(dir.cos() * speed, dir.sin() * speed, 0.0),
      gust: V3::ZERO,
      rng,
      gust_sigma: 1.8,
      tau: 3.0,
    }
  }

  /// Advance the gusts and return the wind velocity
  pub fn step(&mut self, dt: f64) -> V3 {
    let k = (2.0 * dt / self.tau).sqrt() * self.gust_sigma;
    self.gust.x += -self.gust.x / self.tau * dt + k * self.rng.normal();
    self.gust.y += -self.gust.y / self.tau * dt + k * self.rng.normal();
    self.mean + self.gust
  }
}
