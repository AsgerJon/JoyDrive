//! The ground as sent to the front end: the very nodes the physics uses.
//!
//! A chunk of ground well away from the road holds only whole cells, which
//! the front end draws by moving one shared grid to the node heights. Every
//! other chunk is sent as a finished mesh of all its cells. Where a whole
//! cell meets a divided one, its two triangles are cut into fans that take
//! in every node of the shared edge, so no edge has a node on one side only
//! and nothing needs hiding. The fans lie in the planes of the triangles
//! they replace: the surface does not change.
//!
//! All little endian. Header: u32 nx, u32 ny, f32 x0, f32 y0, f32 cell,
//! f32 road width, f32 shoulder, f32 verge, u32 cells per chunk side.
//! Then nx * ny f32 node heights; for each chunk, row by row, f32 lowest
//! node, f32 highest node and f32 1 if it is sent as a mesh, 0 if the grid
//! draws it; u32 count of meshes; and for each u32 vertices, u32 indices,
//! positions and normals (three f32 each), two f32 (distance from the
//! centre line, the same signed), two f32 (signed distance from the racing
//! line, wear), two f32 (sine and cosine of the share of the lap, as an
//! angle, so that it blends rightly where the lap closes), and i32
//! indices.
use std::collections::HashMap;

use crate::math::*;
use crate::terrain::*;

/// Cells along each side of one chunk of ground
pub const CHUNK: usize = 64;
/// Road distance painted on whole cells: just beyond every zone. It must
/// not be far beyond what a divided cell has at the edge they share (about
/// 20 m), or the front end blends zone colours across the jump
const FAR_OFF: f32 = 25.0;

fn put(out: &mut Vec<u8>, x: f32) {
  out.extend_from_slice(&x.to_le_bytes());
}

fn put_u32(out: &mut Vec<u8>, x: usize) {
  out.extend_from_slice(&u32::try_from(x).expect("too large").to_le_bytes());
}

fn is_divided(g: &Terrain, i: usize, j: usize) -> bool {
  g.divided[j * (g.nx - 1) + i] != WHOLE
}

/// The divided cell on the other side of an edge of whole cell (i, j):
/// 0 lower, 1 right, 2 upper, 3 left
fn beyond(g: &Terrain, i: usize, j: usize, edge: usize) -> bool {
  let (cx, cy) = (g.nx - 1, g.ny - 1);
  match edge {
    0 => j > 0 && is_divided(g, i, j - 1),
    1 => i + 1 < cx && is_divided(g, i + 1, j),
    2 => j + 1 < cy && is_divided(g, i, j + 1),
    _ => i > 0 && is_divided(g, i - 1, j),
  }
}

/// One mesh being put together. Vertices are known by their place on the
/// 1 m lattice, so each is made once
#[derive(Default)]
struct Mesh {
  known: HashMap<(usize, usize), usize>,
  pos: Vec<[f32; 3]>,
  normal: Vec<V3>,
  road: Vec<[f32; 2]>,
  rest: Vec<[f32; 2]>,
  lap: Vec<[f32; 2]>,
  index: Vec<i32>,
}

impl Mesh {
  /// Vertex at lattice place (p, q), SUB places to a cell. The position
  /// is worked out exactly as the front end's grid shader works out a
  /// node, so that chunks drawn either way meet without a hair between
  fn vertex(
    &mut self,
    g: &Terrain,
    p: usize,
    q: usize,
    z: f32,
    mark: Option<Mark>,
  ) -> usize {
    if let Some(&k) = self.known.get(&(p, q)) {
      return k;
    }
    let step = g.cell as f32 / SUB as f32;
    let x = g.x0 as f32 + p as f32 * step;
    let y = g.y0 as f32 + q as f32 * step;
    // for the light only: at a node among whole cells the same slope the
    // grid shader takes, elsewhere the slope close by
    let (i, j) = (p / SUB, q / SUB);
    let among_whole = p % SUB == 0
      && q % SUB == 0
      && (j.saturating_sub(1)..=j.min(g.ny - 2)).all(|b| {
        (i.saturating_sub(1)..=i.min(g.nx - 2))
          .all(|a| !is_divided(g, a, b))
      });
    let normal = if among_whole {
      let at = |a: usize, b: usize| {
        f64::from(g.h[b.min(g.ny - 1) * g.nx + a.min(g.nx - 1)])
      };
      v3(
        at(i.saturating_sub(1), j) - at(i + 1, j),
        at(i, j.saturating_sub(1)) - at(i, j + 1),
        2.0 * g.cell,
      )
      .norm()
    } else {
      g.normal_over(f64::from(x), f64::from(y), 0.5)
    };
    let k = self.pos.len();
    self.pos.push([x, y, z]);
    self.normal.push(normal);
    match mark {
      Some(m) => {
        self.road.push([m.centre, m.side]);
        self.rest.push([m.line, m.wear]);
        let turn = std::f32::consts::TAU * m.lap;
        self.lap.push([turn.sin(), turn.cos()]);
      }
      None => {
        self.road.push([FAR_OFF, FAR_OFF]);
        self.rest.push([FAR_OFF, 1.0]);
        self.lap.push([0.0, 1.0]);
      }
    }
    self.known.insert((p, q), k);
    k
  }

  fn triangle(&mut self, k: [usize; 3]) {
    for v in k {
      self.index.push(i32::try_from(v).expect("index too large"));
    }
  }

  /// The fine nodes of divided cell (i, j) and its 32 triangles
  fn divided(&mut self, g: &Terrain, i: usize, j: usize) {
    let base = g.divided[j * (g.nx - 1) + i] as usize;
    let mut at = [[0usize; SUB + 1]; SUB + 1];
    for b in 0..=SUB {
      for a in 0..=SUB {
        let k = base + b * (SUB + 1) + a;
        let (p, q) = (i * SUB + a, j * SUB + b);
        at[b][a] = self.vertex(g, p, q, g.fine[k], Some(g.marks[k]));
      }
    }
    for b in 0..SUB {
      for a in 0..SUB {
        let (p00, p10) = (at[b][a], at[b][a + 1]);
        let (p01, p11) = (at[b + 1][a], at[b + 1][a + 1]);
        // the diagonal of split_square; clockwise seen from above
        self.triangle([p01, p11, p00]);
        self.triangle([p00, p11, p10]);
      }
    }
  }

  /// A node of a whole cell, with the paint the divided neighbour has
  /// there if one shares it
  fn corner(&mut self, g: &Terrain, i: usize, j: usize) -> usize {
    self.vertex(g, i * SUB, j * SUB, g.h[j * g.nx + i], None)
  }

  /// Whole cell (i, j): two triangles, or fans toward their middles where
  /// an outer edge is shared with a divided cell
  fn whole(&mut self, g: &Terrain, i: usize, j: usize) {
    // corners clockwise seen from above, and for each the edge that leads
    // to the next: Some(side), or None along the diagonal
    let lower = [((0, 0), None), ((1, 1), Some(1)), ((1, 0), Some(0))];
    let upper = [((0, 1), Some(2)), ((1, 1), None), ((0, 0), Some(3))];
    for tri in [upper, lower] {
      let cut =
        |side: Option<usize>| side.is_some_and(|e| beyond(g, i, j, e));
      if !tri.iter().any(|&(_, side)| cut(side)) {
        let k = tri.map(|((a, b), _)| self.corner(g, i + a, j + b));
        self.triangle(k);
        continue;
      }
      let mut rim = Vec::new();
      for n in 0..3 {
        let ((a, b), side) = tri[n];
        rim.push(self.corner(g, i + a, j + b));
        if !cut(side) {
          continue;
        }
        let (c, d) = tri[(n + 1) % 3].0;
        let side = side.expect("a cut edge is an outer one");
        // the divided cell across this edge, whose nodes are taken over
        let (oi, oj) = match side {
          0 => (i, j - 1),
          1 => (i + 1, j),
          2 => (i, j + 1),
          _ => (i - 1, j),
        };
        let base = g.divided[oj * (g.nx - 1) + oi] as usize;
        for s in 1..SUB {
          let along = |from: usize, to: usize| {
            (from * SUB * (SUB - s) + to * SUB * s) / SUB
          };
          let (p, q) = (i * SUB + along(a, c), j * SUB + along(b, d));
          let (u, v) = (p - oi * SUB, q - oj * SUB);
          let k = base + v * (SUB + 1) + u;
          rim.push(self.vertex(g, p, q, g.fine[k], Some(g.marks[k])));
        }
      }
      // the middle of the triangle, in its plane
      let z: f32 = tri
        .iter()
        .map(|&((a, b), _)| g.h[(j + b) * g.nx + i + a])
        .sum::<f32>()
        / 3.0;
      let sum = tri
        .iter()
        .fold((0, 0), |s, &((a, b), _)| (s.0 + a, s.1 + b));
      let middle = self.middle(g, i, j, sum, z);
      for n in 0..rim.len() {
        self.triangle([middle, rim[n], rim[(n + 1) % rim.len()]]);
      }
    }
  }

  /// A vertex a third of the way into cell (i, j), off the lattice. sum
  /// holds the corner offsets of its triangle added up
  fn middle(
    &mut self,
    g: &Terrain,
    i: usize,
    j: usize,
    sum: (usize, usize),
    z: f32,
  ) -> usize {
    let cell = g.cell as f32;
    let x = g.x0 as f32 + (i as f32 + sum.0 as f32 / 3.0) * cell;
    let y = g.y0 as f32 + (j as f32 + sum.1 as f32 / 3.0) * cell;
    let k = self.pos.len();
    self.pos.push([x, y, z]);
    self.normal
      .push(g.normal_over(f64::from(x), f64::from(y), 0.5));
    self.road.push([FAR_OFF, FAR_OFF]);
    self.rest.push([FAR_OFF, 1.0]);
    self.lap.push([0.0, 1.0]);
    k
  }

  fn write(&self, out: &mut Vec<u8>) {
    put_u32(out, self.pos.len());
    put_u32(out, self.index.len());
    for p in &self.pos {
      for &x in p {
        put(out, x);
      }
    }
    for n in &self.normal {
      for x in [n.x, n.y, n.z] {
        put(out, x as f32);
      }
    }
    for list in [&self.road, &self.rest, &self.lap] {
      for pair in list {
        put(out, pair[0]);
        put(out, pair[1]);
      }
    }
    for k in &self.index {
      out.extend_from_slice(&k.to_le_bytes());
    }
  }
}

pub fn encode(g: &Terrain) -> Vec<u8> {
  assert!(!g.is_flat(), "flat ground is not sent as a surface");
  let (cx, cy) = (g.nx - 1, g.ny - 1);
  let mut out = Vec::new();
  put_u32(&mut out, g.nx);
  put_u32(&mut out, g.ny);
  for x in [g.x0, g.y0, g.cell, g.road_width, SHOULDER, VERGE] {
    put(&mut out, x as f32);
  }
  put_u32(&mut out, CHUNK);
  for z in &g.h {
    put(&mut out, *z);
  }
  let (kx, ky) = (cx.div_ceil(CHUNK), cy.div_ceil(CHUNK));
  let cells_of = |p: usize, q: usize| {
    let rows = q * CHUNK..((q + 1) * CHUNK).min(cy);
    rows.flat_map(move |j| {
      (p * CHUNK..((p + 1) * CHUNK).min(cx)).map(move |i| (i, j))
    })
  };
  let mut meshed = Vec::new();
  for q in 0..ky {
    for p in 0..kx {
      let (mut lo, mut hi) = (f32::MAX, f32::MIN);
      for j in q * CHUNK..=((q + 1) * CHUNK).min(cy) {
        for i in p * CHUNK..=((p + 1) * CHUNK).min(cx) {
          lo = lo.min(g.h[j * g.nx + i]);
          hi = hi.max(g.h[j * g.nx + i]);
        }
      }
      let mesh = cells_of(p, q).any(|(i, j)| {
        is_divided(g, i, j) || (0..4).any(|e| beyond(g, i, j, e))
      });
      if mesh {
        meshed.push((p, q));
      }
      for x in [lo, hi, if mesh { 1.0 } else { 0.0 }] {
        put(&mut out, x);
      }
    }
  }
  put_u32(&mut out, meshed.len());
  for (p, q) in meshed {
    let mut mesh = Mesh::default();
    // divided cells first: their paint wins at the nodes they share
    for (i, j) in cells_of(p, q) {
      if is_divided(g, i, j) {
        mesh.divided(g, i, j);
      }
    }
    for (i, j) in cells_of(p, q) {
      if !is_divided(g, i, j) {
        mesh.whole(g, i, j);
      }
    }
    mesh.write(&mut out);
  }
  out
}
