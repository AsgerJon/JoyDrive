//! Hard ground contact of the steel on a wheel, for when the tyre has
//! given way down to the rim
//!
//! What is drawn of the rim and the brake disc is a solid of revolution
//! about the axle. On smooth ground only the corners of its profile's
//! convex hull can touch, each a circle, so those circles are the contact.
//! The force is a stiff spring and damper applied each substep like the
//! tyre's: a contact row would be as soft as the light wheel is, since the
//! solver gives a row no stiffer a spring than the mass in it allows.
use std::any::Any;
use std::f64::consts::TAU;
use std::sync::Arc;

use crate::body::*;
use crate::math::*;
use crate::terrain::Terrain;
use crate::world::*;

/// Stiffness and damping at each point that touches. At the longest
/// substep used, 260 us, no strike adds energy (bin/meshcheck). A lone
/// wheel starts to gain energy at about 420 us, so the margin is only 1.6
pub const RIM_K: f64 = 3.0e7;
pub const RIM_C: f64 = 6800.0;
/// Friction of steel on the ground
pub const RIM_MU: f64 = 0.4;
/// Points looked at on each circle, evenly from the lowest one. Three hold
/// a wheel that lies flat
const AROUND: usize = 3;

/// A point of one circle where it is, or would be, closest to the ground
#[derive(Clone, Copy, Debug)]
pub struct RimPoint {
  /// How deep in the ground along its normal, negative when above
  pub pen: f64,
  pub n: V3,
  pub p: V3,
}

pub struct RimContact {
  pub body: usize,
  pub terrain: Arc<Terrain>,
  /// Circles about the axle: place along local Z, and radius
  pub circles: Vec<(f64, f64)>,
  /// Stiffness and damping at each point
  pub k: f64,
  pub c: f64,
  /// Sum of the normal forces of the last substep, newtons
  pub load: f64,
}

/// The circles that bound a solid of revolution, from points of its
/// surface in a frame whose Z is the axle: the upper convex hull of
/// (place along the axle, distance from it)
pub fn hull_circles(points: &[V3]) -> Vec<(f64, f64)> {
  let mut prof: Vec<(f64, f64)> = points
    .iter()
    .map(|p| (p.z, (p.x * p.x + p.y * p.y).sqrt()))
    .collect();
  prof.sort_by(|a, b| a.0.total_cmp(&b.0));
  // points at one place along the axle: the widest covers the rest
  let mut places: Vec<(f64, f64)> = Vec::new();
  for p in prof {
    match places.last_mut() {
      Some(last) if p.0 - last.0 < 1.0e-5 => last.1 = last.1.max(p.1),
      _ => places.push(p),
    }
  }
  let mut hull: Vec<(f64, f64)> = Vec::new();
  for p in places {
    while hull.len() > 1 {
      let (a, b) = (hull[hull.len() - 2], hull[hull.len() - 1]);
      let turn = (b.0 - a.0) * (p.1 - a.1) - (b.1 - a.1) * (p.0 - a.0);
      if turn < -1.0e-9 {
        break;
      }
      hull.pop();
    }
    hull.push(p);
  }
  hull
}

impl RimContact {
  /// The surface points are given in the frame of the wheel body
  pub fn new(
    body: usize,
    terrain: Arc<Terrain>,
    drawn: &[V3],
  ) -> RimContact {
    RimContact {
      body,
      terrain,
      circles: hull_circles(drawn),
      k: RIM_K,
      c: RIM_C,
      load: 0.0,
    }
  }

  /// The points of the circles that may touch, if the wheel is low enough
  /// for any of them to
  pub fn points(&self, b: &Body) -> Vec<RimPoint> {
    let size = self
      .circles
      .iter()
      .map(|(z, r)| (z * z + r * r).sqrt())
      .fold(0.0, f64::max);
    let top = self.terrain.max_height(
      b.pos.x - size,
      b.pos.x + size,
      b.pos.y - size,
      b.pos.y + size,
    );
    if b.pos.z - size > top {
      return Vec::new();
    }
    let axle = b.rot.rot(V3::Z);
    let mut out = Vec::with_capacity(AROUND * self.circles.len());
    for &(z, r) in &self.circles {
      let c = b.pos + axle * z;
      let n = self.terrain.normal_over(c.x, c.y, 0.01);
      let toward = axle * n.dot(axle) - n;
      let down = if toward.len() > 1.0e-9 {
        toward.norm()
      } else {
        axle.perp()
      };
      let side = axle.cross(down);
      for k in 0..AROUND {
        let (s, cos) = (TAU * k as f64 / AROUND as f64).sin_cos();
        let p = c + (down * cos + side * s) * r;
        let n = self.terrain.normal_over(p.x, p.y, 0.01);
        let pen = (self.terrain.height(p.x, p.y) - p.z) * n.z;
        out.push(RimPoint { pen, n, p });
      }
    }
    out
  }
}

impl Element for RimContact {
  fn pre_substep(&mut self, bs: &mut [Body], h: f64) {
    self.load = 0.0;
    let mut found = self.points(&bs[self.body]);
    found.retain(|t| t.pen > 0.0);
    let touching = found.len().max(1) as f64;
    let b = &mut bs[self.body];
    for t in found {
      let arm = t.p - b.pos;
      let v = b.vel + b.ang.cross(arm);
      let vn = v.dot(t.n);
      let push = (self.k * t.pen - self.c * vn).max(0.0);
      // sliding friction, but never so much that the points touching
      // could together turn the sliding round within a substep
      let slide = v - t.n * vn;
      let most = b.mass / (4.0 * h * touching);
      let drag = if slide.len() > 1.0e-9 {
        slide * -(RIM_MU * push / slide.len()).min(most)
      } else {
        V3::ZERO
      };
      let f = t.n * push + drag;
      b.sforce += f;
      b.storque += arm.cross(f);
      self.load += push;
    }
  }

  fn as_any(&mut self) -> &mut dyn Any {
    self
  }
}
