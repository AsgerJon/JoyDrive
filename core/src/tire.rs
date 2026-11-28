//! Pneumatic tire: a compliant torus on a flat ground with a
//! Magic Formula style friction law and slip relaxation
use std::any::Any;
use std::sync::Arc;

use crate::body::*;
use crate::math::*;
use crate::terrain::Terrain;
use crate::world::*;

#[derive(Clone, Copy, Debug)]
pub struct TireSpec {
  /// Outer radius and tube (section half width) radius
  pub r: f64,
  pub rt: f64,
  /// Vertical stiffness and damping
  pub kz: f64,
  pub cz: f64,
  /// Peak friction coefficient on a surface with grip 1
  pub mu: f64,
  pub b: f64,
  pub c: f64,
  pub e: f64,
  /// Lateral slip stiffness scale
  pub ky: f64,
  pub crr: f64,
  /// Relaxation length
  pub sigma: f64,
}

impl TireSpec {
  pub fn racing(r: f64, width: f64) -> TireSpec {
    TireSpec {
      r,
      rt: 0.5 * width,
      kz: 230_000.0,
      cz: 1800.0,
      mu: 1.05,
      b: 9.0,
      c: 1.5,
      e: -0.4,
      ky: 0.9,
      crr: 0.012,
      sigma: 0.25,
    }
  }
}

pub type Surface = Arc<dyn Fn(f64, f64) -> f64 + Send + Sync>;

pub struct Tire {
  pub body: usize,
  pub spec: TireSpec,
  pub surface: Surface,
  pub terrain: Arc<Terrain>,
  pub fz: f64,
  pub fx: f64,
  pub fy: f64,
  pub slip_x: f64,
  pub slip_y: f64,
  pub contact: bool,
  sx: f64,
  sy: f64,
}

impl Tire {
  pub fn with_terrain(mut self, t: Arc<Terrain>) -> Tire {
    self.terrain = t;
    self
  }

  pub fn new(body: usize, spec: TireSpec, surface: Surface) -> Tire {
    Tire {
      body,
      spec,
      surface,
      terrain: Arc::new(Terrain::flat()),
      fz: 0.0,
      fx: 0.0,
      fy: 0.0,
      slip_x: 0.0,
      slip_y: 0.0,
      contact: false,
      sx: 0.0,
      sy: 0.0,
    }
  }
}

impl Element for Tire {
  fn pre_substep(&mut self, bs: &mut [Body], h: f64) {
    let sp = self.spec;
    let b = &mut bs[self.body];
    let n = if self.terrain.is_flat() {
      V3::Z
    } else {
      self.terrain.normal(b.pos.x, b.pos.y)
    };
    let a = b.rot.rot(V3::Z);
    let down = -(n - a * a.dot(n));
    let dl = down.len();
    self.contact = false;
    self.fz = 0.0;
    self.fx = 0.0;
    self.fy = 0.0;
    if dl < 1e-6 {
      return;
    }
    let core = b.pos + down / dl * (sp.r - sp.rt);
    let gh = self.terrain.height(core.x, core.y);
    let dist = (core.z - gh) * n.z;
    let pen = sp.rt - dist;
    if pen <= 0.0 {
      return;
    }
    let p = core - n * dist;
    let rr = p - b.pos;
    let vp = b.vel + b.ang.cross(rr);
    let f_dir = a.cross(n).norm();
    if f_dir.len2() < 0.5 {
      return;
    }
    let l_dir = n.cross(f_dir);
    let fz = (sp.kz * pen - sp.cz * vp.dot(n)).max(0.0);
    let vx = vp.dot(f_dir);
    let vy = vp.dot(l_dir);
    let vc = b.vel.dot(f_dir);
    let vref = vc.abs().max(2.0);
    let tx = -vx / vref;
    let ty = -vy / vref;
    let al = (h * vref / sp.sigma).min(1.0);
    self.sx += (tx - self.sx) * al;
    self.sy += (ty - self.sy) * al;
    let sxv = self.sx;
    let syv = self.sy * sp.ky;
    let mag = (sxv * sxv + syv * syv).sqrt();
    let grip = (self.surface)(p.x, p.y);
    let mut fx = 0.0;
    let mut fy = 0.0;
    if mag > 1e-9 {
      let bm = sp.b * mag;
      let f = sp.mu
        * grip
        * fz
        * (sp.c * (bm - sp.e * (bm - bm.atan())).atan()).sin();
      fx = f * sxv / mag;
      fy = f * syv / mag;
    }
    // stability: a force may not reverse the slip within one substep
    let lim = b.mass * 0.5 / h;
    fx = clamp(fx, -(lim * vx.abs()), lim * vx.abs());
    fy = clamp(fy, -(lim * vy.abs()), lim * vy.abs());
    let frr = -sp.crr * fz * (vc / 0.5).tanh();
    let f = n * fz + f_dir * (fx + frr) + l_dir * fy;
    b.sforce += f;
    b.storque += rr.cross(f);
    self.contact = true;
    self.fz = fz;
    self.fx = fx + frr;
    self.fy = fy;
    self.slip_x = sxv;
    self.slip_y = self.sy;
  }

  fn as_any(&mut self) -> &mut dyn Any {
    self
  }
}
