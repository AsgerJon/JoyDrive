//! The ground: one surface of triangles, simulated and drawn alike.
//! Nodes 4 m apart carry heights sampled along the road, extruded sideways
//! and blended into a soft far field. Cells near the road are divided into
//! 1 m cells that carry the road bumps, how far each point is from the
//! road and the wear of the surface. core/src/ground_wire.rs sends exactly
//! these triangles to the front end. Flat by default.
use crate::env::Noise2;
use crate::math::*;

/// Height of the road undulation and of the ripple on it
const UNDULATION: f64 = 0.03;
const RIPPLE: f64 = 0.012;
/// Feature sizes of the two, metres
const UNDULATION_SIZE: f64 = 14.0;
const RIPPLE_SIZE: f64 = 2.5;
/// A cell near the road is divided SUB by SUB
pub const SUB: usize = 4;
/// Full bumps up to this far from the centre line, none from BUMP_END on
const BUMP_FULL: f64 = 15.0;
const BUMP_END: f64 = 20.0;
/// A cell is divided when its middle is this close to the centre line.
/// More than BUMP_END by over half a cell diagonal, so that bumps and road
/// grip have ended before a divided cell meets an undivided one
const DIVIDE: f64 = 23.0;
/// The ground this close to the centre line keeps its sampled height. It
/// is more than half the road plus the diagonal of a cell, so no corner of
/// a cell holding tarmac ever moves
const KEEP: f64 = 10.3;
/// Away from the road, no two neighbouring triangles of the 4 m surface may
/// turn more than this from each other, radians (6 degrees, leaving room
/// for the bumps). Where road heights meet in the extruded ground it would
/// otherwise fold into cliffs
const FOLD: f64 = 0.105;
/// Passes of unfolding; the number still moving settles by about 300
const SOFTEN_PASSES: usize = 400;
/// Marks a cell that is not divided
pub const WHOLE: u32 = u32::MAX;
/// Grip on the tarmac, on the shoulder, on the verge and beyond it
pub const GRIP_ROAD: f64 = 1.0;
pub const GRIP_SHOULDER: f64 = 0.8;
pub const GRIP_VERGE: f64 = 0.6;
pub const GRIP_WILD: f64 = 0.45;
/// Widths of the shoulder and of the verge outside the tarmac, metres
pub const SHOULDER: f64 = 1.2;
pub const VERGE: f64 = 14.0;

/// What is painted on a node of a divided cell
#[derive(Clone, Copy, Debug)]
pub struct Mark {
  /// Distance from the centre line, metres, never negative: it sets the
  /// zones. A signed one would pass through zero halfway between two
  /// stretches of road and paint tarmac there
  pub centre: f32,
  /// The same with a sign, left positive: places the centre line stripe
  pub side: f32,
  /// Signed distance from the racing line
  pub line: f32,
  /// Grip factor from rubber, dust and damp, about 1
  pub wear: f32,
  /// How far round the lap the nearest of the centre line is, as a share
  /// of it, 0 to 1: places the tarmac's picture. It does not touch grip
  pub lap: f32,
}

pub struct Terrain {
  pub x0: f64,
  pub y0: f64,
  pub cell: f64,
  pub nx: usize,
  pub ny: usize,
  /// Node heights, nx by ny
  pub h: Vec<f32>,
  /// For each of the (nx - 1) by (ny - 1) cells, the first of its fine
  /// nodes, or WHOLE
  pub divided: Vec<u32>,
  /// Heights of the (SUB + 1)^2 nodes of each divided cell, row by row
  pub fine: Vec<f32>,
  pub marks: Vec<Mark>,
  /// Which road samples are near each divided cell, in the order of fine
  near: Vec<Vec<u32>>,
  centre: Vec<[f64; 2]>,
  line: Vec<[f64; 2]>,
  pub road_width: f64,
}

/// Height at (u, v) in a unit square with these corners, split into two
/// flat triangles along the diagonal from (0, 0) to (1, 1)
pub fn split_square(c: [f64; 4], u: f64, v: f64) -> f64 {
  let [h00, h10, h01, h11] = c;
  if u >= v {
    h00 + (h10 - h00) * u + (h11 - h10) * v
  } else {
    h00 + (h11 - h01) * u + (h01 - h00) * v
  }
}

/// Highest the two triangles get over the rectangle u0..u1 by v0..v1:
/// flat pieces are highest at a corner of what the rectangle cuts from them
fn split_max(c: [f64; 4], u0: f64, u1: f64, v0: f64, v1: f64) -> f64 {
  let mut top = f64::MIN;
  for u in [u0, u1] {
    for v in [v0, v1] {
      top = top.max(split_square(c, u, v));
    }
  }
  let (a, b) = (u0.max(v0), u1.min(v1));
  if a <= b {
    top = top.max(split_square(c, a, a)).max(split_square(c, b, b));
  }
  top
}

/// Gradient of one of the two triangles of cell (i, j)
fn slope_of(
  h: &[f32],
  nx: usize,
  cell: f64,
  i: usize,
  j: usize,
  lower: bool,
) -> V3 {
  let at = |a: usize, b: usize| f64::from(h[b * nx + a]);
  let (gx, gy) = if lower {
    (at(i + 1, j) - at(i, j), at(i + 1, j + 1) - at(i + 1, j))
  } else {
    (at(i + 1, j + 1) - at(i, j + 1), at(i, j + 1) - at(i, j))
  };
  v3(-gx / cell, -gy / cell, 1.0).norm()
}

/// Unfold the ground: while two neighbouring triangles turn more than FOLD
/// from each other, move the free nodes of both toward the mean of their
/// neighbours. Nodes marked keep never move. Where two stretches of road at
/// different heights leave little free ground between them, unfolding it
/// creates new folds at the border of the kept ground, up to about 17
/// degrees: milder than the cliffs of up to 65 degrees it removes there,
/// but above RIDGE_LIMIT_DEG in bin/groundcheck. More passes do not remove
/// them. Folds far from the road, no worse than 7 degrees, remain unsettled
fn soften(h: &mut [f32], nx: usize, ny: usize, cell: f64, keep: &[bool]) {
  let limit = FOLD.cos();
  // the two triangles of a cell, and of the cells to its left and below
  let folded = |h: &[f32], i: usize, j: usize| -> bool {
    let t = |a: usize, b: usize, low: bool| slope_of(h, nx, cell, a, b, low);
    t(i, j, true).dot(t(i, j, false)) < limit
      || (i > 0 && t(i - 1, j, true).dot(t(i, j, false)) < limit)
      || (j > 0 && t(i, j - 1, false).dot(t(i, j, true)) < limit)
  };
  let mut look: Vec<usize> = (0..(nx - 1) * (ny - 1)).collect();
  let threads = std::thread::available_parallelism().map_or(1, |n| n.get());
  for _ in 0..SOFTEN_PASSES {
    // looking is shared among threads; the results are joined and sorted,
    // so the ground comes out the same whatever their number
    let share = look.len().div_ceil(threads).max(1);
    let seen: &[f32] = h;
    let mut moving: Vec<usize> = std::thread::scope(|s| {
      let workers: Vec<_> = look
        .chunks(share)
        .map(|part| {
          s.spawn(move || {
            let mut found = Vec::new();
            for &id in part {
              let (i, j) = (id % (nx - 1), id / (nx - 1));
              if !folded(seen, i, j) {
                continue;
              }
              for b in j.saturating_sub(1)..=j + 1 {
                for a in i.saturating_sub(1)..=i + 1 {
                  let n = b * nx + a;
                  let inner =
                    a > 0 && b > 0 && a < nx - 1 && b < ny - 1;
                  if inner && !keep[n] {
                    found.push(n);
                  }
                }
              }
            }
            found
          })
        })
        .collect();
      workers
        .into_iter()
        .flat_map(|w| w.join().expect("a smoothing thread died"))
        .collect()
    });
    if moving.is_empty() {
      return;
    }
    moving.sort_unstable();
    moving.dedup();
    let mut next = Vec::new();
    for &n in &moving {
      let around = h[n - 1] + h[n + 1] + h[n - nx] + h[n + nx];
      h[n] += 0.8 * (0.25 * around - h[n]);
      // look again at every cell that this node touches, and beside them
      let (a, b) = (n % nx, n / nx);
      for j in b.saturating_sub(2)..=(b + 1).min(ny - 2) {
        for i in a.saturating_sub(2)..=(a + 1).min(nx - 2) {
          next.push(j * (nx - 1) + i);
        }
      }
    }
    next.sort_unstable();
    next.dedup();
    look = next;
    for j in 0..ny {
      for i in 0..nx {
        let (a, b) = (i.clamp(1, nx - 2), j.clamp(1, ny - 2));
        if (a, b) != (i, j) {
          h[j * nx + i] = h[b * nx + a];
        }
      }
    }
  }
}

/// Signed distance to a closed line, searched around the listed samples:
/// the nearest of them first, then the two segments that meet there
fn offset_from(
  line: &[[f64; 2]],
  near: &[u32],
  x: f64,
  y: f64,
) -> (f64, f64) {
  let n = line.len();
  let away = |i: usize| (x - line[i][0]).powi(2) + (y - line[i][1]).powi(2);
  let at = near
    .iter()
    .map(|&i| i as usize)
    .min_by(|&a, &b| away(a).total_cmp(&away(b)))
    .expect("a divided cell has road samples near it");
  let mut best = (f64::MAX, 0.0, 0.0);
  for (a, b) in [((at + n - 1) % n, at), (at, (at + 1) % n)] {
    let (p, q) = (line[a], line[b]);
    let (dx, dy) = (q[0] - p[0], q[1] - p[1]);
    let len2 = (dx * dx + dy * dy).max(1.0e-12);
    let t = (((x - p[0]) * dx + (y - p[1]) * dy) / len2).clamp(0.0, 1.0);
    let (ex, ey) = (x - p[0] - dx * t, y - p[1] - dy * t);
    let d = ex.hypot(ey);
    if d < best.0 {
      best = (d, (dx * ey - dy * ex).signum(), a as f64 + t);
    }
  }
  // the signed distance, and the place along the line in samples
  (best.0 * best.1, best.2)
}

impl Terrain {
  pub fn flat() -> Terrain {
    Terrain {
      x0: 0.0,
      y0: 0.0,
      cell: 1.0,
      nx: 0,
      ny: 0,
      h: vec![],
      divided: vec![],
      fine: vec![],
      marks: vec![],
      near: vec![],
      centre: vec![],
      line: vec![],
      road_width: 0.0,
    }
  }

  /// Build from road samples: position, normal (left), racing line and
  /// height. Cells within `reach` of the road take the height of the
  /// nearest road sample, the rest is filled outwards and blurred.
  #[allow(clippy::too_many_arguments)]
  pub fn from_road(
    c: &[[f64; 2]],
    tan: &[[f64; 2]],
    line: &[[f64; 2]],
    z: &[f64],
    ds: f64,
    width: f64,
    reach: f64,
    pad: f64,
    cell: f64,
  ) -> Terrain {
    let (mut xmin, mut xmax, mut ymin, mut ymax) =
      (1e9f64, -1e9f64, 1e9f64, -1e9f64);
    for p in c {
      xmin = xmin.min(p[0]);
      xmax = xmax.max(p[0]);
      ymin = ymin.min(p[1]);
      ymax = ymax.max(p[1]);
    }
    let (x0, y0) = (xmin - pad, ymin - pad);
    let nx = ((xmax - xmin + 2.0 * pad) / cell) as usize + 2;
    let ny = ((ymax - ymin + 2.0 * pad) / cell) as usize + 2;
    let mut h = vec![f32::NAN; nx * ny];
    let mut dist = vec![f32::MAX; nx * ny];
    let m = c.len();
    let span = (reach / cell).ceil() as i64;
    for i in 0..m {
      let slope = (z[(i + 1) % m] - z[(i + m - 1) % m]) / (2.0 * ds);
      let ci = ((c[i][0] - x0) / cell).round() as i64;
      let cj = ((c[i][1] - y0) / cell).round() as i64;
      for dj in -span..=span {
        for di in -span..=span {
          let (a, b) = (ci + di, cj + dj);
          if a < 0 || b < 0 || a >= nx as i64 || b >= ny as i64 {
            continue;
          }
          let dx = x0 + a as f64 * cell - c[i][0];
          let dy = y0 + b as f64 * cell - c[i][1];
          let d2 = dx * dx + dy * dy;
          let id = b as usize * nx + a as usize;
          if d2 < reach * reach && (d2 as f32) < dist[id] {
            dist[id] = d2 as f32;
            let along = dx * tan[i][0] + dy * tan[i][1];
            h[id] = (z[i] + slope * along) as f32;
          }
        }
      }
    }
    for d in dist.iter_mut() {
      if *d < f32::MAX {
        *d = d.sqrt();
      }
    }
    // fill outwards: each pass gives empty cells the mean of neighbours
    let mut far = vec![0.0f32; nx * ny];
    for id in 0..nx * ny {
      far[id] = if h[id].is_nan() { f32::MAX } else { dist[id] };
    }
    loop {
      let mut changed = false;
      let prev = h.clone();
      let pd = far.clone();
      for j in 1..ny - 1 {
        for i in 1..nx - 1 {
          let id = j * nx + i;
          if !prev[id].is_nan() {
            continue;
          }
          let mut s = 0.0f32;
          let mut n = 0.0f32;
          let mut dm = f32::MAX;
          for (di, dj) in [(-1i32, 0i32), (1, 0), (0, -1), (0, 1)] {
            let k =
              ((j as i32 + dj) as usize) * nx + (i as i32 + di) as usize;
            if !prev[k].is_nan() {
              s += prev[k];
              n += 1.0;
              dm = dm.min(pd[k]);
            }
          }
          if n > 0.0 {
            h[id] = s / n;
            far[id] = dm + cell as f32;
            changed = true;
          }
        }
      }
      if !changed {
        break;
      }
    }
    // the filling stops short of the outermost nodes: they take the
    // height of the node inside them, or the map would end in a wall
    for j in 0..ny {
      for i in 0..nx {
        let (a, b) = (i.clamp(1, nx - 2), j.clamp(1, ny - 2));
        if (a, b) != (i, j) {
          h[j * nx + i] = h[b * nx + a];
        }
      }
    }
    assert!(h.iter().all(|v| !v.is_nan()), "ground nodes left unfilled");
    // blurred copy, blended in away from the road
    let mut b = h.clone();
    for _ in 0..6 {
      let src = b.clone();
      for j in 1..ny - 1 {
        for i in 1..nx - 1 {
          let id = j * nx + i;
          b[id] = 0.2 * src[id]
            + 0.2
              * (src[id - 1] + src[id + 1] + src[id - nx] + src[id + nx]);
        }
      }
    }
    for id in 0..nx * ny {
      let t = ((far[id] as f64 - 14.0) / 40.0).clamp(0.0, 1.0);
      let t = t * t * (3.0 - 2.0 * t);
      h[id] = h[id] + (b[id] - h[id]) * t as f32;
    }
    let keep: Vec<bool> =
      dist.iter().map(|&d| f64::from(d) <= KEEP).collect();
    soften(&mut h, nx, ny, cell, &keep);
    let mut ground = Terrain {
      x0,
      y0,
      cell,
      nx,
      ny,
      h,
      divided: vec![WHOLE; (nx - 1) * (ny - 1)],
      fine: vec![],
      marks: vec![],
      near: vec![],
      centre: c.to_vec(),
      line: line.to_vec(),
      road_width: width,
    };
    ground.divide();
    ground.survey();
    ground.shape(None, None);
    ground
  }

  /// Find the cells near the road and the road samples around each
  fn divide(&mut self) {
    let cell = self.cell;
    // samples this close to a cell's middle can be nearest to its nodes
    let gather = DIVIDE + cell;
    let span = (gather / cell).ceil() as i64;
    let (cx, cy) = (self.nx - 1, self.ny - 1);
    let mut close: Vec<(f64, Vec<u32>)> = vec![(f64::MAX, vec![]); cx * cy];
    for (s, p) in self.centre.iter().enumerate() {
      let ci = ((p[0] - self.x0) / cell).floor() as i64;
      let cj = ((p[1] - self.y0) / cell).floor() as i64;
      for j in (cj - span).max(0)..=(cj + span).min(cy as i64 - 1) {
        for i in (ci - span).max(0)..=(ci + span).min(cx as i64 - 1) {
          let mx = self.x0 + (i as f64 + 0.5) * cell;
          let my = self.y0 + (j as f64 + 0.5) * cell;
          let d = (p[0] - mx).hypot(p[1] - my);
          if d < gather {
            let e = &mut close[j as usize * cx + i as usize];
            e.0 = e.0.min(d);
            e.1.push(s as u32);
          }
        }
      }
    }
    let nodes = (SUB + 1) * (SUB + 1);
    for (id, (d, list)) in close.into_iter().enumerate() {
      if d < DIVIDE {
        self.divided[id] = (self.near.len() * nodes) as u32;
        self.near.push(list);
      }
    }
  }

  /// Where each fine node stands relative to the centre and racing lines
  fn survey(&mut self) {
    let nodes = (SUB + 1) * (SUB + 1);
    let blank = Mark {
      centre: 0.0,
      side: 0.0,
      line: 0.0,
      wear: 1.0,
      lap: 0.0,
    };
    self.fine = vec![0.0; self.near.len() * nodes];
    self.marks = vec![blank; self.fine.len()];
    let cx = self.nx - 1;
    for (id, &base) in self.divided.iter().enumerate() {
      if base == WHOLE {
        continue;
      }
      let (i, j) = (id % cx, id / cx);
      let near = &self.near[base as usize / nodes];
      for b in 0..=SUB {
        for a in 0..=SUB {
          let (x, y) = self.node_at(i, j, a, b);
          let mark = &mut self.marks[base as usize + b * (SUB + 1) + a];
          let (side, place) = offset_from(&self.centre, near, x, y);
          let side = side as f32;
          mark.centre = side.abs();
          mark.side = side;
          mark.lap = (place / self.centre.len() as f64).fract() as f32;
          mark.line = offset_from(&self.line, near, x, y).0 as f32;
        }
      }
    }
  }

  /// World position of fine node (a, b) of cell (i, j)
  pub fn node_at(
    &self,
    i: usize,
    j: usize,
    a: usize,
    b: usize,
  ) -> (f64, f64) {
    let (fu, fv) = (a as f64 / SUB as f64, b as f64 / SUB as f64);
    (
      self.x0 + (i as f64 + fu) * self.cell,
      self.y0 + (j as f64 + fv) * self.cell,
    )
  }

  /// Set the fine nodes: the coarse surface plus bumps, and the wear
  fn shape(&mut self, bumps: Option<Noise2>, wear: Option<Noise2>) {
    let cx = self.nx - 1;
    for id in 0..self.divided.len() {
      let base = self.divided[id];
      if base == WHOLE {
        continue;
      }
      let (i, j) = (id % cx, id / cx);
      let corners = self.coarse_corners(i, j);
      for b in 0..=SUB {
        for a in 0..=SUB {
          let (fu, fv) = (a as f64 / SUB as f64, b as f64 / SUB as f64);
          let (x, y) = self.node_at(i, j, a, b);
          let k = base as usize + b * (SUB + 1) + a;
          // bumps and wear fade out before the divided cells end
          let near = ((BUMP_END - f64::from(self.marks[k].centre))
            / (BUMP_END - BUMP_FULL))
            .clamp(0.0, 1.0);
          let mut z = split_square(corners, fu, fv);
          if let Some(n) = &bumps {
            z += near
              * (UNDULATION * n.at(x, y, UNDULATION_SIZE)
                + RIPPLE * n.at(x + 91.0, y, RIPPLE_SIZE));
          }
          self.fine[k] = z as f32;
          self.marks[k].wear = wear.map_or(1.0, |n| {
            // rubber and dust texture, and rare large damp patches
            let tex =
              0.05 * n.at(x, y, 10.0) + 0.02 * n.at(x, y + 37.0, 2.5);
            let damp = (n.at(x + 500.0, y, 70.0) - 0.55).max(0.0) / 0.45;
            (1.0 + near * (tex - 0.15 * damp)) as f32
          });
        }
      }
    }
  }

  /// Seed the road bumps and the wear of the surface
  pub fn set_environment(&mut self, bump_seed: u64, wear_seed: u64) {
    if self.nx > 0 {
      self.shape(
        Some(Noise2::new(bump_seed)),
        Some(Noise2::new(wear_seed)),
      );
    }
  }

  fn coarse_corners(&self, i: usize, j: usize) -> [f64; 4] {
    let at = |a: usize, b: usize| f64::from(self.h[b * self.nx + a]);
    [at(i, j), at(i + 1, j), at(i, j + 1), at(i + 1, j + 1)]
  }

  /// Position in cells, held inside the grid
  fn grid(&self, v: f64, origin: f64, n: usize) -> f64 {
    ((v - origin) / self.cell).clamp(0.0, (n - 1) as f64)
  }

  /// The cell holding (x, y), the place within it, and its fine nodes
  fn locate(&self, x: f64, y: f64) -> (usize, usize, f64, f64, u32) {
    let u = self.grid(x, self.x0, self.nx);
    let v = self.grid(y, self.y0, self.ny);
    let i = (u as usize).min(self.nx - 2);
    let j = (v as usize).min(self.ny - 2);
    let base = self.divided[j * (self.nx - 1) + i];
    (i, j, u - i as f64, v - j as f64, base)
  }

  /// The small square within a divided cell: the indices of its corners
  /// and the place within it
  fn small(base: u32, fu: f64, fv: f64) -> ([usize; 4], f64, f64) {
    let (su, sv) = (fu * SUB as f64, fv * SUB as f64);
    let a = (su as usize).min(SUB - 1);
    let b = (sv as usize).min(SUB - 1);
    let k = base as usize + b * (SUB + 1) + a;
    let ids = [k, k + 1, k + SUB + 1, k + SUB + 2];
    (ids, su - a as f64, sv - b as f64)
  }

  pub fn height(&self, x: f64, y: f64) -> f64 {
    if self.nx == 0 {
      return 0.0;
    }
    let (i, j, fu, fv, base) = self.locate(x, y);
    if base == WHOLE {
      return split_square(self.coarse_corners(i, j), fu, fv);
    }
    let (ids, u, v) = Terrain::small(base, fu, fv);
    split_square(ids.map(|k| f64::from(self.fine[k])), u, v)
  }

  /// Grip at (x, y), from the same marks that are painted: interpolated
  /// over the same triangles, then read the way the front end colours it
  pub fn grip(&self, x: f64, y: f64) -> f64 {
    if self.nx == 0 {
      return GRIP_ROAD;
    }
    let (_, _, fu, fv, base) = self.locate(x, y);
    if base == WHOLE {
      return GRIP_WILD;
    }
    let (ids, u, v) = Terrain::small(base, fu, fv);
    let mix = |f: &dyn Fn(&Mark) -> f32| {
      split_square(ids.map(|k| f64::from(f(&self.marks[k]))), u, v)
    };
    let out = mix(&|m| m.centre) - 0.5 * self.road_width;
    let zone = if out <= 0.0 {
      GRIP_ROAD
    } else if out <= SHOULDER {
      GRIP_SHOULDER
    } else if out <= VERGE {
      GRIP_VERGE
    } else {
      GRIP_WILD
    };
    zone * mix(&|m| m.wear)
  }

  /// Distance to the centre line, known only in divided cells, which cover
  /// everything within BUMP_END of it
  pub fn road_distance(&self, x: f64, y: f64) -> Option<f64> {
    if self.nx == 0 {
      return None;
    }
    let (_, _, fu, fv, base) = self.locate(x, y);
    if base == WHOLE {
      return None;
    }
    let (ids, u, v) = Terrain::small(base, fu, fv);
    let c = ids.map(|k| f64::from(self.marks[k].centre));
    Some(split_square(c, u, v))
  }

  /// No height within the rectangle is above this: it is the highest
  /// point of the ground inside it
  pub fn max_height(&self, x0: f64, x1: f64, y0: f64, y1: f64) -> f64 {
    if self.nx == 0 {
      return 0.0;
    }
    let (u0, u1) =
      (self.grid(x0, self.x0, self.nx), self.grid(x1, self.x0, self.nx));
    let (v0, v1) =
      (self.grid(y0, self.y0, self.ny), self.grid(y1, self.y0, self.ny));
    let mut top = f64::MIN;
    // the part of the rectangle inside the unit square starting at (a, b)
    let part = |lo: f64, hi: f64, a: f64| {
      ((lo - a).clamp(0.0, 1.0), (hi - a).clamp(0.0, 1.0))
    };
    let cells = |lo: f64, hi: f64, n: usize| {
      (lo as usize).min(n - 2)..=(hi as usize).min(n - 2)
    };
    for j in cells(v0, v1, self.ny) {
      for i in cells(u0, u1, self.nx) {
        let (a0, a1) = part(u0, u1, i as f64);
        let (b0, b1) = part(v0, v1, j as f64);
        let base = self.divided[j * (self.nx - 1) + i];
        if base == WHOLE {
          let c = self.coarse_corners(i, j);
          top = top.max(split_max(c, a0, a1, b0, b1));
          continue;
        }
        let s = SUB as f64;
        let last = |v: f64| ((v * s) as usize).min(SUB - 1);
        for b in last(b0)..=last(b1) {
          for a in last(a0)..=last(a1) {
            let k = base as usize + b * (SUB + 1) + a;
            let c = [k, k + 1, k + SUB + 1, k + SUB + 2]
              .map(|k| f64::from(self.fine[k]));
            let (p0, p1) = part(a0 * s, a1 * s, a as f64);
            let (q0, q1) = part(b0 * s, b1 * s, b as f64);
            top = top.max(split_max(c, p0, p1, q0, q1));
          }
        }
      }
    }
    top
  }

  /// Upward unit normal, smoothed over about the length of a tyre contact
  pub fn normal(&self, x: f64, y: f64) -> V3 {
    self.normal_over(x, y, 0.6)
  }

  /// Upward unit normal from heights a distance e to either side
  pub fn normal_over(&self, x: f64, y: f64, e: f64) -> V3 {
    if self.nx == 0 {
      return V3::Z;
    }
    let dzx = (self.height(x + e, y) - self.height(x - e, y)) / (2.0 * e);
    let dzy = (self.height(x, y + e) - self.height(x, y - e)) / (2.0 * e);
    v3(-dzx, -dzy, 1.0).norm()
  }

  pub fn is_flat(&self) -> bool {
    self.nx == 0
  }
}
