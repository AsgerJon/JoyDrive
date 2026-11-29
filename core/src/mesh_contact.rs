//! Ground contact of a body through its drawn surface, flat or not
use std::any::Any;
use std::collections::HashSet;
use std::sync::Arc;

use crate::body::*;
use crate::math::*;
use crate::point_tree::PointTree;
use crate::terrain::Terrain;
use crate::world::*;

/// Largest distance between neighbouring samples along a triangle. Every
/// corner is a sample, so flat ground meets the drawn surface itself; a
/// crest of radius R can slip about SPACING^2 / (8 R) between samples
pub const SPACING: f64 = 0.05;
/// A surface point closer to the ground than this makes a contact
const NEAR: f64 = 0.02;
/// Only points lower than this above the ground below them are looked at.
/// A point can be NEAR while higher only on ground steeper than 75 degrees,
/// and never while it is in the ground
const REACH: f64 = 4.0 * NEAR;
/// Of all low points within one cell of the body, only the lowest above the
/// ground goes to the solver
const CELL: f64 = 0.2;
/// Half width over which the ground normal at a contact is taken, small so
/// that it agrees with the height the contact was found against
const NORMAL_STEP: f64 = 0.01;

/// Every corner of every triangle, and points inside the large ones, no
/// further apart than spacing. All of them lie on the drawn surface
pub fn sample_surface(tris: &[[V3; 3]], spacing: f64) -> Vec<V3> {
  let mut seen = HashSet::new();
  let mut out = Vec::new();
  for &[a, b, c] in tris {
    let longest = (a - b).len().max((b - c).len()).max((c - a).len());
    let n = (longest / spacing).ceil().max(1.0) as usize;
    for i in 0..=n {
      for j in 0..=n - i {
        let p = a + (b - a) * (i as f64 / n as f64)
          + (c - a) * (j as f64 / n as f64);
        // one copy of points shared between triangles, to 0.1 mm
        let key = |v: f64| (v * 1.0e4).round() as i64;
        if seen.insert((key(p.x), key(p.y), key(p.z))) {
          out.push(p);
        }
      }
    }
  }
  out
}

/// A surface point close enough to the ground to make a contact
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Touch {
  pub cell: usize,
  /// Height above the ground along its normal, negative when inside
  pub dist: f64,
  /// The point in the world
  pub p: V3,
  /// Ground normal below it
  pub n: V3,
}

/// The lowest point found so far in one cell
#[derive(Clone, Copy)]
struct Low {
  /// Height above the ground straight below
  gap: f64,
  /// Index of the sample, which settles ties the same way in any order
  at: usize,
  p: V3,
}

pub struct MeshContact {
  pub body: usize,
  pub ground: usize,
  pub terrain: Arc<Terrain>,
  pub mu: f64,
  tris: Vec<[V3; 3]>,
  tree: PointTree,
  slot: usize,
}

impl MeshContact {
  /// Surface triangles are given in the frame of the body
  pub fn new(
    w: &mut World,
    body: usize,
    ground: usize,
    terrain: Arc<Terrain>,
    tris: Vec<[V3; 3]>,
    mu: f64,
  ) -> MeshContact {
    let tree = PointTree::new(sample_surface(&tris, SPACING), CELL);
    // one warm starting slot for each cell
    let slot = w.alloc_slots(tree.cells());
    MeshContact {
      body,
      ground,
      terrain,
      mu,
      tris,
      tree,
      slot,
    }
  }

  /// The surface samples in the frame of the body
  pub fn points(&self) -> &[V3] {
    &self.tree.pts
  }

  /// The drawn triangles the samples were taken from
  pub fn triangles(&self) -> &[[V3; 3]] {
    &self.tris
  }

  /// Keep sample at if it is the lowest yet in its cell
  fn consider(
    &self,
    b: &Body,
    at: usize,
    cell: usize,
    best: &mut [Option<Low>],
  ) {
    let p = b.world_point(self.tree.pts[at]);
    let gap = p.z - self.terrain.height(p.x, p.y);
    if gap >= REACH {
      return;
    }
    let better = match best[cell] {
      Some(o) => gap < o.gap || (gap == o.gap && at < o.at),
      None => true,
    };
    if better {
      best[cell] = Some(Low { gap, at, p });
    }
  }

  /// Contacts from the lowest point of each cell
  fn finish(&self, best: &[Option<Low>]) -> Vec<Touch> {
    let mut out = Vec::new();
    for (cell, low) in best.iter().enumerate() {
      let Some(low) = low else {
        continue;
      };
      let n = self.terrain.normal_over(low.p.x, low.p.y, NORMAL_STEP);
      let dist = low.gap * n.z;
      if dist < NEAR {
        out.push(Touch {
          cell,
          dist,
          p: low.p,
          n,
        });
      }
    }
    out
  }

  /// The contact of every cell that has one, in cell order
  pub fn touches(&self, b: &Body) -> Vec<Touch> {
    let m = b.rot.to_m3();
    // a box of the body, as an axis aligned box in the world: no point in
    // it is nearer the ground than its bottom above the ground's ceiling
    let bound = |lo: V3, hi: V3| -> (f64, f64) {
      let centre = b.world_point((lo + hi) * 0.5);
      let h = (hi - lo) * 0.5;
      let ext = |r: &[f64; 3]| {
        r[0].abs() * h.x + r[1].abs() * h.y + r[2].abs() * h.z
      };
      let (ex, ey, ez) = (ext(&m.r[0]), ext(&m.r[1]), ext(&m.r[2]));
      let top = self.terrain.max_height(
        centre.x - ex,
        centre.x + ex,
        centre.y - ey,
        centre.y + ey,
      );
      // the small allowance keeps rounding from hiding a tie
      (centre.z - ez - top - 1.0e-9, top)
    };
    let mut best: Vec<Option<Low>> = vec![None; self.tree.cells()];
    self.tree.search(
      &mut best,
      bound,
      |best, cell, low| {
        low < REACH
          && cell
            .and_then(|c| best[c])
            .is_none_or(|o| low <= o.gap)
      },
      |best, start, end, cell, top| {
        for at in start..end {
          // cheap test against the ceiling before the exact height
          let limit = best[cell].map_or(REACH, |o| o.gap);
          if b.world_point(self.tree.pts[at]).z - top <= limit + 1.0e-9 {
            self.consider(b, at, cell, best);
          }
        }
      },
    );
    self.finish(&best)
  }

  /// The same as touches, looking at every sample without the tree. Slow:
  /// it is there to show that the search passes over nothing that matters
  pub fn touches_by_force(&self, b: &Body) -> Vec<Touch> {
    let mut best: Vec<Option<Low>> = vec![None; self.tree.cells()];
    for (at, &local) in self.tree.pts.iter().enumerate() {
      self.consider(b, at, self.tree.cell_of(local), &mut best);
    }
    self.finish(&best)
  }
}

impl Element for MeshContact {
  fn contacts(&mut self, bs: &[Body], out: &mut Vec<Contact>) {
    for t in self.touches(&bs[self.body]) {
      let pa = t.p - t.n * t.dist;
      let mut c = Contact::from_points(
        bs,
        self.ground,
        self.body,
        t.n,
        pa,
        t.p,
        self.mu,
      );
      c.slot = self.slot + t.cell;
      out.push(c);
    }
  }

  fn as_any(&mut self) -> &mut dyn Any {
    self
  }
}
