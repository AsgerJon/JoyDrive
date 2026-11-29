//! Ground contact of the cylinders drawn between two bodies
use std::any::Any;
use std::sync::Arc;

use crate::body::*;
use crate::math::*;
use crate::terrain::Terrain;
use crate::world::*;

/// A surface point closer to the ground than this makes a contact
const NEAR: f64 = 0.02;
/// No cross section is looked at when the whole link is this far above the
/// highest ground under it
const REACH: f64 = 0.08;
/// Largest distance along the axis between cross sections looked at. Both
/// ends are always among them, which is all that flat ground can meet
const STEP: f64 = 0.05;

/// A cylinder from a point of body a to a point of body b
#[derive(Clone, Copy, Debug)]
pub struct Link {
  pub a: usize,
  pub la: V3,
  pub b: usize,
  pub lb: V3,
  pub r: f64,
}

pub struct LinkContact {
  pub ground: usize,
  pub terrain: Arc<Terrain>,
  pub links: Vec<Link>,
  pub mu: f64,
  slot: usize,
}

impl LinkContact {
  pub fn new(
    w: &mut World,
    ground: usize,
    terrain: Arc<Terrain>,
    links: Vec<Link>,
    mu: f64,
  ) -> LinkContact {
    // one warm starting slot for each half of each link
    let slot = w.alloc_slots(2 * links.len());
    LinkContact {
      ground,
      terrain,
      links,
      mu,
      slot,
    }
  }

  /// For each half of a link the point of its surface lowest above the
  /// ground: (height above the ground straight below, the point)
  pub fn lowest(&self, bs: &[Body], l: &Link) -> Option<[(f64, V3); 2]> {
    let pa = bs[l.a].world_point(l.la);
    let pb = bs[l.b].world_point(l.lb);
    let top = self.terrain.max_height(
      pa.x.min(pb.x) - l.r,
      pa.x.max(pb.x) + l.r,
      pa.y.min(pb.y) - l.r,
      pa.y.max(pb.y) + l.r,
    );
    if pa.z.min(pb.z) - l.r - top > REACH {
      return None;
    }
    let span = pb - pa;
    let axis = span.norm();
    let steps = (0.5 * span.len() / STEP).ceil().max(1.0) as usize;
    let mut out = [(f64::MAX, V3::ZERO); 2];
    for (half, best) in out.iter_mut().enumerate() {
      for k in 0..=steps {
        let t = 0.5 * (half as f64 + k as f64 / steps as f64);
        let q = pa + span * t;
        let n = self.terrain.normal_over(q.x, q.y, 0.01);
        // the point of this cross section furthest into the ground
        let toward = axis * n.dot(axis) - n;
        let down = if toward.len() > 1.0e-9 {
          toward.norm()
        } else {
          axis.perp()
        };
        let p = q + down * l.r;
        let gap = p.z - self.terrain.height(p.x, p.y);
        if gap < best.0 {
          *best = (gap, p);
        }
      }
    }
    Some(out)
  }
}

impl Element for LinkContact {
  fn contacts(&mut self, bs: &[Body], out: &mut Vec<Contact>) {
    for (i, l) in self.links.iter().enumerate() {
      let Some(halves) = self.lowest(bs, l) else {
        continue;
      };
      // a link weighs nothing here: what the ground does to it goes to
      // the body at the nearer end, at the point that touches
      for (half, (gap, p)) in halves.into_iter().enumerate() {
        let n = self.terrain.normal_over(p.x, p.y, 0.01);
        let dist = gap * n.z;
        if dist >= NEAR {
          continue;
        }
        let body = if half == 0 { l.a } else { l.b };
        let mut c = Contact::from_points(
          bs,
          self.ground,
          body,
          n,
          p - n * dist,
          p,
          self.mu,
        );
        c.slot = self.slot + 2 * i + half;
        out.push(c);
      }
    }
  }

  fn as_any(&mut self) -> &mut dyn Any {
    self
  }
}
