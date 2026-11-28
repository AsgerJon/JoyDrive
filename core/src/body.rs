//! Rigid bodies and their collision shapes
use crate::math::*;

pub const NONE: usize = usize::MAX;

#[derive(Clone, Copy, Debug)]
pub enum Geo {
  Sphere(f64),
  /// Half extents
  Box(V3),
  /// Infinite half space, local +Z is the outward normal
  Plane,
}

#[derive(Clone, Copy, Debug)]
pub struct Shape {
  pub geo: Geo,
  pub pos: V3,
  pub rot: Q,
  pub mu: f64,
  pub e: f64,
}

impl Shape {
  pub fn new(geo: Geo) -> Shape {
    Shape {
      geo,
      pos: V3::ZERO,
      rot: Q::IDENT,
      mu: 0.5,
      e: 0.1,
    }
  }
  pub fn at(mut self, pos: V3) -> Shape {
    self.pos = pos;
    self
  }
  pub fn with_mu(mut self, mu: f64, e: f64) -> Shape {
    self.mu = mu;
    self.e = e;
    self
  }
}

#[derive(Clone, Debug)]
pub struct Body {
  pub name: String,
  pub active: bool,
  pub pos: V3,
  pub rot: Q,
  pub vel: V3,
  pub ang: V3,
  pub mass: f64,
  pub inertia: V3,
  pub inv_m: f64,
  pub inv_i: V3,
  pub inv_iw: M3,
  pub force: V3,
  pub torque: V3,
  /// Substep forces from elements, cleared every substep
  pub sforce: V3,
  pub storque: V3,
  pub shapes: Vec<Shape>,
  pub gravity_scale: f64,
  pub lin_damp: f64,
  pub ang_damp: f64,
  pub group: u32,
  pub mask: u32,
  /// Kinematic bodies follow their velocity and ignore forces
  pub kinematic: bool,
}

impl Body {
  pub fn new(name: &str, pos: V3) -> Body {
    Body {
      name: name.to_string(),
      active: true,
      pos,
      rot: Q::IDENT,
      vel: V3::ZERO,
      ang: V3::ZERO,
      mass: 0.0,
      inertia: V3::ZERO,
      inv_m: 0.0,
      inv_i: V3::ZERO,
      inv_iw: M3::ZERO,
      force: V3::ZERO,
      torque: V3::ZERO,
      sforce: V3::ZERO,
      storque: V3::ZERO,
      shapes: Vec::new(),
      gravity_scale: 1.0,
      lin_damp: 0.0,
      ang_damp: 0.0,
      group: 1,
      mask: u32::MAX,
      kinematic: false,
    }
  }

  pub fn with_mass(mut self, mass: f64, inertia: V3) -> Body {
    self.set_mass(mass, inertia);
    self
  }

  pub fn set_mass(&mut self, mass: f64, inertia: V3) {
    self.mass = mass;
    self.inertia = inertia;
    if mass > 0.0 {
      self.inv_m = 1.0 / mass;
      self.inv_i = v3(1.0 / inertia.x, 1.0 / inertia.y, 1.0 / inertia.z);
    } else {
      self.inv_m = 0.0;
      self.inv_i = V3::ZERO;
    }
    self.update_inv_iw();
  }

  pub fn with_rot(mut self, q: Q) -> Body {
    self.rot = q;
    self.update_inv_iw();
    self
  }

  pub fn with_shape(mut self, s: Shape) -> Body {
    self.shapes.push(s);
    self
  }

  pub fn update_inv_iw(&mut self) {
    let r = self.rot.to_m3();
    self.inv_iw = r.mul_m(&M3::diag(self.inv_i)).mul_m(&r.transpose());
  }

  pub fn solid_box(name: &str, pos: V3, half: V3, mass: f64) -> Body {
    let d = half * 2.0;
    let i = v3(
      mass / 12.0 * (d.y * d.y + d.z * d.z),
      mass / 12.0 * (d.x * d.x + d.z * d.z),
      mass / 12.0 * (d.x * d.x + d.y * d.y),
    );
    Body::new(name, pos)
      .with_mass(mass, i)
      .with_shape(Shape::new(Geo::Box(half)))
  }

  pub fn solid_sphere(name: &str, pos: V3, r: f64, mass: f64) -> Body {
    let i = 0.4 * mass * r * r;
    Body::new(name, pos)
      .with_mass(mass, v3(i, i, i))
      .with_shape(Shape::new(Geo::Sphere(r)))
  }

  /// Shapeless cylinder about local Z (shafts, gears, races)
  pub fn cylinder_z(
    name: &str,
    pos: V3,
    r: f64,
    len: f64,
    mass: f64,
  ) -> Body {
    let iz = 0.5 * mass * r * r;
    let ix = mass * (3.0 * r * r + len * len) / 12.0;
    Body::new(name, pos).with_mass(mass, v3(ix, ix, iz))
  }

  pub fn static_plane(name: &str, mu: f64) -> Body {
    Body::new(name, V3::ZERO)
      .with_shape(Shape::new(Geo::Plane).with_mu(mu, 0.0))
  }

  pub fn world_point(&self, local: V3) -> V3 {
    self.pos + self.rot.rot(local)
  }

  pub fn local_point(&self, world: V3) -> V3 {
    self.rot.inv_rot(world - self.pos)
  }

  pub fn point_vel(&self, r: V3) -> V3 {
    self.vel + self.ang.cross(r)
  }

  pub fn kinetic_energy(&self) -> f64 {
    let w = self.rot.inv_rot(self.ang);
    0.5 * self.mass * self.vel.len2()
      + 0.5
        * (self.inertia.x * w.x * w.x
          + self.inertia.y * w.y * w.y
          + self.inertia.z * w.z * w.z)
  }
}
