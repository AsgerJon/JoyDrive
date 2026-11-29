//! A tree of bounding boxes over points, so that whole regions of a mesh
//! can be passed over when they cannot matter. Every leaf lies within one
//! cell of a grid. It only orders the points: nothing is left out.
use crate::math::*;

const LEAF: usize = 24;

struct Node {
  lo: V3,
  hi: V3,
  start: usize,
  end: usize,
  /// Index of the first of two children, 0 for a leaf
  kids: usize,
  /// The cell holding every point of the box, if one does
  cell: Option<usize>,
}

pub struct PointTree {
  pub pts: Vec<V3>,
  nodes: Vec<Node>,
  origin: V3,
  size: f64,
  /// Number of cells along each axis
  grid: [usize; 3],
}

impl PointTree {
  /// A tree over the points, with cells of the given size
  pub fn new(pts: Vec<V3>, size: f64) -> PointTree {
    assert!(!pts.is_empty(), "a point tree needs points");
    let (lo, hi) = extent(&pts);
    let count = |a: usize| ((hi.get(a) - lo.get(a)) / size) as usize + 1;
    let n = pts.len();
    let mut tree = PointTree {
      pts,
      nodes: Vec::new(),
      origin: lo,
      size,
      grid: [count(0), count(1), count(2)],
    };
    tree.nodes.push(Node {
      lo: V3::ZERO,
      hi: V3::ZERO,
      start: 0,
      end: n,
      kids: 0,
      cell: None,
    });
    tree.split(0);
    tree
  }

  pub fn cells(&self) -> usize {
    self.grid[0] * self.grid[1] * self.grid[2]
  }

  /// Grid coordinates of the cell of a point
  fn place(&self, p: V3) -> [usize; 3] {
    let at = |a: usize| {
      (((p.get(a) - self.origin.get(a)) / self.size) as usize)
        .min(self.grid[a] - 1)
    };
    [at(0), at(1), at(2)]
  }

  pub fn cell_of(&self, p: V3) -> usize {
    let [i, j, k] = self.place(p);
    (k * self.grid[1] + j) * self.grid[0] + i
  }

  fn split(&mut self, i: usize) {
    let (start, end) = (self.nodes[i].start, self.nodes[i].end);
    let (lo, hi) = extent(&self.pts[start..end]);
    self.nodes[i].lo = lo;
    self.nodes[i].hi = hi;
    let (first, last) = (self.place(lo), self.place(hi));
    let mid = if first == last {
      // all in one cell: halve by number until the leaf is small
      self.nodes[i].cell = Some(self.cell_of(lo));
      if end - start <= LEAF {
        return;
      }
      let d = hi - lo;
      let axis = if d.x >= d.y && d.x >= d.z {
        0
      } else if d.y >= d.z {
        1
      } else {
        2
      };
      let mid = (start + end) / 2;
      self.pts[start..end].select_nth_unstable_by(mid - start, |a, b| {
        a.get(axis).total_cmp(&b.get(axis))
      });
      mid
    } else {
      // several cells: cut between two of them
      let axis = (0..3).max_by_key(|&a| last[a] - first[a]).unwrap();
      let cut = (first[axis] + last[axis] + 1) / 2;
      let mut left = start;
      for k in start..end {
        if self.place(self.pts[k])[axis] < cut {
          self.pts.swap(k, left);
          left += 1;
        }
      }
      left
    };
    assert!(start < mid && mid < end, "point tree: an empty half");
    let kids = self.nodes.len();
    for (s, e) in [(start, mid), (mid, end)] {
      self.nodes.push(Node {
        lo: V3::ZERO,
        hi: V3::ZERO,
        start: s,
        end: e,
        kids: 0,
        cell: None,
      });
    }
    self.nodes[i].kids = kids;
    self.split(kids);
    self.split(kids + 1);
  }

  /// Best first search. bound gives, for the corners of a box, a value no
  /// point in it can beat from below, and one more number handed on to
  /// leaf. A box is opened while worth says so for its cell and bound;
  /// of two halves the one with the lower bound goes first
  pub fn search<S>(
    &self,
    state: &mut S,
    bound: impl Fn(V3, V3) -> (f64, f64),
    worth: impl Fn(&S, Option<usize>, f64) -> bool,
    mut leaf: impl FnMut(&mut S, usize, usize, usize, f64),
  ) {
    let root = bound(self.nodes[0].lo, self.nodes[0].hi);
    let mut stack = vec![(0usize, root.0, root.1)];
    while let Some((i, low, extra)) = stack.pop() {
      let n = &self.nodes[i];
      if !worth(state, n.cell, low) {
        continue;
      }
      if n.kids == 0 {
        let cell = n.cell.expect("every leaf lies within one cell");
        leaf(state, n.start, n.end, cell, extra);
        continue;
      }
      let of = |k: usize| {
        let (low, extra) = bound(self.nodes[k].lo, self.nodes[k].hi);
        (k, low, extra)
      };
      let (a, b) = (of(n.kids), of(n.kids + 1));
      if a.1 <= b.1 {
        stack.push(b);
        stack.push(a);
      } else {
        stack.push(a);
        stack.push(b);
      }
    }
  }
}

/// Smallest and largest coordinates of a set of points
fn extent(pts: &[V3]) -> (V3, V3) {
  let mut lo = pts[0];
  let mut hi = lo;
  for p in pts {
    lo = v3(lo.x.min(p.x), lo.y.min(p.y), lo.z.min(p.z));
    hi = v3(hi.x.max(p.x), hi.y.max(p.y), hi.z.max(p.z));
  }
  (lo, hi)
}
