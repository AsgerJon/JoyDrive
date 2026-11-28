//! Small f64 vector, quaternion and 3x3 matrix library
use std::ops::{Add, AddAssign, Div, Mul, MulAssign, Neg, Sub, SubAssign};

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct V3 {
  pub x: f64,
  pub y: f64,
  pub z: f64,
}

pub const fn v3(x: f64, y: f64, z: f64) -> V3 {
  V3 { x, y, z }
}

impl V3 {
  pub const ZERO: V3 = v3(0.0, 0.0, 0.0);
  pub const X: V3 = v3(1.0, 0.0, 0.0);
  pub const Y: V3 = v3(0.0, 1.0, 0.0);
  pub const Z: V3 = v3(0.0, 0.0, 1.0);

  pub fn dot(self, o: V3) -> f64 {
    self.x * o.x + self.y * o.y + self.z * o.z
  }
  pub fn cross(self, o: V3) -> V3 {
    v3(
      self.y * o.z - self.z * o.y,
      self.z * o.x - self.x * o.z,
      self.x * o.y - self.y * o.x,
    )
  }
  pub fn len2(self) -> f64 {
    self.dot(self)
  }
  pub fn len(self) -> f64 {
    self.len2().sqrt()
  }
  /// Unit vector, or zero when the length is negligible
  pub fn norm(self) -> V3 {
    let l = self.len();
    if l < 1e-300 {
      V3::ZERO
    } else {
      self / l
    }
  }
  /// Some unit vector perpendicular to self
  pub fn perp(self) -> V3 {
    let a = if self.x.abs() < 0.7 { V3::X } else { V3::Y };
    self.cross(a).norm()
  }
  pub fn get(self, i: usize) -> f64 {
    match i {
      0 => self.x,
      1 => self.y,
      _ => self.z,
    }
  }
  pub fn set(&mut self, i: usize, v: f64) {
    match i {
      0 => self.x = v,
      1 => self.y = v,
      _ => self.z = v,
    }
  }
  pub fn mul_el(self, o: V3) -> V3 {
    v3(self.x * o.x, self.y * o.y, self.z * o.z)
  }
  pub fn lerp(self, o: V3, t: f64) -> V3 {
    self + (o - self) * t
  }
}

impl Add for V3 {
  type Output = V3;
  fn add(self, o: V3) -> V3 {
    v3(self.x + o.x, self.y + o.y, self.z + o.z)
  }
}
impl Sub for V3 {
  type Output = V3;
  fn sub(self, o: V3) -> V3 {
    v3(self.x - o.x, self.y - o.y, self.z - o.z)
  }
}
impl Neg for V3 {
  type Output = V3;
  fn neg(self) -> V3 {
    v3(-self.x, -self.y, -self.z)
  }
}
impl Mul<f64> for V3 {
  type Output = V3;
  fn mul(self, s: f64) -> V3 {
    v3(self.x * s, self.y * s, self.z * s)
  }
}
impl Mul<V3> for f64 {
  type Output = V3;
  fn mul(self, v: V3) -> V3 {
    v * self
  }
}
impl Div<f64> for V3 {
  type Output = V3;
  fn div(self, s: f64) -> V3 {
    v3(self.x / s, self.y / s, self.z / s)
  }
}
impl AddAssign for V3 {
  fn add_assign(&mut self, o: V3) {
    *self = *self + o;
  }
}
impl SubAssign for V3 {
  fn sub_assign(&mut self, o: V3) {
    *self = *self - o;
  }
}
impl MulAssign<f64> for V3 {
  fn mul_assign(&mut self, s: f64) {
    *self = *self * s;
  }
}

/// Unit quaternion, w first
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Q {
  pub w: f64,
  pub x: f64,
  pub y: f64,
  pub z: f64,
}

impl Default for Q {
  fn default() -> Q {
    Q::IDENT
  }
}

impl Q {
  pub const IDENT: Q = Q {
    w: 1.0,
    x: 0.0,
    y: 0.0,
    z: 0.0,
  };

  pub fn from_axis_angle(axis: V3, ang: f64) -> Q {
    let a = axis.norm();
    let (s, c) = (0.5 * ang).sin_cos();
    Q {
      w: c,
      x: a.x * s,
      y: a.y * s,
      z: a.z * s,
    }
  }
  pub fn conj(self) -> Q {
    Q {
      w: self.w,
      x: -self.x,
      y: -self.y,
      z: -self.z,
    }
  }
  pub fn mul(self, o: Q) -> Q {
    Q {
      w: self.w * o.w - self.x * o.x - self.y * o.y - self.z * o.z,
      x: self.w * o.x + self.x * o.w + self.y * o.z - self.z * o.y,
      y: self.w * o.y - self.x * o.z + self.y * o.w + self.z * o.x,
      z: self.w * o.z + self.x * o.y - self.y * o.x + self.z * o.w,
    }
  }
  pub fn normalized(self) -> Q {
    let l = (self.w * self.w
      + self.x * self.x
      + self.y * self.y
      + self.z * self.z)
      .sqrt();
    Q {
      w: self.w / l,
      x: self.x / l,
      y: self.y / l,
      z: self.z / l,
    }
  }
  pub fn rot(self, v: V3) -> V3 {
    let u = v3(self.x, self.y, self.z);
    let t = 2.0 * u.cross(v);
    v + self.w * t + u.cross(t)
  }
  pub fn inv_rot(self, v: V3) -> V3 {
    self.conj().rot(v)
  }
  /// Advance by world angular velocity w over time h
  pub fn integrate(self, w: V3, h: f64) -> Q {
    let wq = Q {
      w: 0.0,
      x: w.x,
      y: w.y,
      z: w.z,
    };
    let d = wq.mul(self);
    Q {
      w: self.w + 0.5 * h * d.w,
      x: self.x + 0.5 * h * d.x,
      y: self.y + 0.5 * h * d.y,
      z: self.z + 0.5 * h * d.z,
    }
    .normalized()
  }
  pub fn to_m3(self) -> M3 {
    let (x, y, z) = (self.rot(V3::X), self.rot(V3::Y), self.rot(V3::Z));
    M3 {
      r: [[x.x, y.x, z.x], [x.y, y.y, z.y], [x.z, y.z, z.z]],
    }
  }
  /// Rotation taking unit vector a to unit vector b
  pub fn between(a: V3, b: V3) -> Q {
    let d = a.dot(b);
    if d > 0.999999 {
      return Q::IDENT;
    }
    if d < -0.999999 {
      return Q::from_axis_angle(a.perp(), std::f64::consts::PI);
    }
    let c = a.cross(b);
    Q {
      w: 1.0 + d,
      x: c.x,
      y: c.y,
      z: c.z,
    }
    .normalized()
  }
}

/// Row-major 3x3 matrix
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct M3 {
  pub r: [[f64; 3]; 3],
}

impl M3 {
  pub const ZERO: M3 = M3 { r: [[0.0; 3]; 3] };
  pub const IDENT: M3 = M3 {
    r: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
  };
  pub fn diag(d: V3) -> M3 {
    M3 {
      r: [[d.x, 0.0, 0.0], [0.0, d.y, 0.0], [0.0, 0.0, d.z]],
    }
  }
  pub fn skew(v: V3) -> M3 {
    M3 {
      r: [[0.0, -v.z, v.y], [v.z, 0.0, -v.x], [-v.y, v.x, 0.0]],
    }
  }
  pub fn mul_v(&self, v: V3) -> V3 {
    let r = &self.r;
    v3(
      r[0][0] * v.x + r[0][1] * v.y + r[0][2] * v.z,
      r[1][0] * v.x + r[1][1] * v.y + r[1][2] * v.z,
      r[2][0] * v.x + r[2][1] * v.y + r[2][2] * v.z,
    )
  }
  pub fn mul_m(&self, o: &M3) -> M3 {
    let mut m = M3::ZERO;
    for i in 0..3 {
      for j in 0..3 {
        for k in 0..3 {
          m.r[i][j] += self.r[i][k] * o.r[k][j];
        }
      }
    }
    m
  }
  pub fn transpose(&self) -> M3 {
    let mut m = M3::ZERO;
    for i in 0..3 {
      for j in 0..3 {
        m.r[i][j] = self.r[j][i];
      }
    }
    m
  }
  pub fn add(&self, o: &M3) -> M3 {
    let mut m = *self;
    for i in 0..3 {
      for j in 0..3 {
        m.r[i][j] += o.r[i][j];
      }
    }
    m
  }
  pub fn sub(&self, o: &M3) -> M3 {
    let mut m = *self;
    for i in 0..3 {
      for j in 0..3 {
        m.r[i][j] -= o.r[i][j];
      }
    }
    m
  }
  pub fn scale(&self, s: f64) -> M3 {
    let mut m = *self;
    for i in 0..3 {
      for j in 0..3 {
        m.r[i][j] *= s;
      }
    }
    m
  }
  pub fn inverse(&self) -> M3 {
    let r = &self.r;
    let c00 = r[1][1] * r[2][2] - r[1][2] * r[2][1];
    let c01 = r[1][2] * r[2][0] - r[1][0] * r[2][2];
    let c02 = r[1][0] * r[2][1] - r[1][1] * r[2][0];
    let det = r[0][0] * c00 + r[0][1] * c01 + r[0][2] * c02;
    let id = if det.abs() < 1e-300 { 0.0 } else { 1.0 / det };
    M3 {
      r: [
        [
          c00 * id,
          (r[0][2] * r[2][1] - r[0][1] * r[2][2]) * id,
          (r[0][1] * r[1][2] - r[0][2] * r[1][1]) * id,
        ],
        [
          c01 * id,
          (r[0][0] * r[2][2] - r[0][2] * r[2][0]) * id,
          (r[0][2] * r[1][0] - r[0][0] * r[1][2]) * id,
        ],
        [
          c02 * id,
          (r[0][1] * r[2][0] - r[0][0] * r[2][1]) * id,
          (r[0][0] * r[1][1] - r[0][1] * r[1][0]) * id,
        ],
      ],
    }
  }
}

/// Wrap an angle to (-pi, pi]
pub fn wrap_pi(a: f64) -> f64 {
  let tau = std::f64::consts::TAU;
  let mut x = a % tau;
  if x > std::f64::consts::PI {
    x -= tau;
  } else if x <= -std::f64::consts::PI {
    x += tau;
  }
  x
}

pub fn clamp(x: f64, lo: f64, hi: f64) -> f64 {
  if x < lo {
    lo
  } else if x > hi {
    hi
  } else {
    x
  }
}
