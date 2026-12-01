//! Is the drawn ground the simulated ground? Reads the bytes sent to the
//! front end with its own decoder, rebuilds the triangles as the front end
//! does, and compares height and grip with the physics at many points,
//! including the seams between divided and whole cells. Checks that the
//! drawn surface is watertight: every edge of a mesh is shared by exactly
//! two triangles, except where a chunk drawn by the grid carries on. Also
//! reports the sharpest ridges of the ground. With the argument "folds" it
//! lists every ridge over the limit. Exits non zero on failure.
use simcore::ground_wire::*;
use simcore::terrain::WHOLE;
use simcore::scenes::Rng;
use simcore::track::Track;
use std::collections::HashMap;

const HEIGHT_LIMIT: f64 = 0.001;
/// Most the lap's place may be off where it is sent for a tarmac vertex,
/// metres: the rounding of its sine and cosine and of the position
const LAP_LIMIT: f64 = 0.02;
const SEED: u64 = 5;
/// Largest distance from the drawn car surface to a contact sample
const HOLE: f64 = 0.0246;
/// A ridge turning more than this lets the car in further than an edge of
/// 0.3 m radius would, about 2 mm
const RIDGE_LIMIT_DEG: f64 = 9.3;
/// Most the centre line may turn between samples a metre apart, and the
/// least their straight distance may be, as a share of that spacing
const TURN_LIMIT_DEG: f64 = 8.0;
const CHORD_LIMIT: f64 = 0.98;

struct Sent {
  nx: usize,
  x0: f64,
  y0: f64,
  cell: f64,
  road: f64,
  shoulder: f64,
  verge: f64,
  h: Vec<f32>,
  /// Whether each chunk is sent as a mesh
  meshed: Vec<bool>,
  /// For each cell of a meshed chunk its triangles: three corners of x, y,
  /// z, centre offset, wear
  tris: Vec<Vec<[[f64; 5]; 3]>>,
  /// Mesh edges used by one triangle only, and edges used more than twice
  open: Vec<([f32; 3], [f32; 3])>,
  overused: usize,
  /// Each mesh vertex on the tarmac: x, y, distance from the centre line,
  /// and the lap's sine and cosine
  paved: Vec<[f64; 5]>,
}

fn decode(data: &[u8]) -> Sent {
  let mut at = 0usize;
  let mut word = || {
    let w: [u8; 4] = data[at..at + 4].try_into().unwrap();
    at += 4;
    w
  };
  let nx = u32::from_le_bytes(word()) as usize;
  let ny = u32::from_le_bytes(word()) as usize;
  let mut head = [0.0f64; 6];
  for v in head.iter_mut() {
    *v = f64::from(f32::from_le_bytes(word()));
  }
  let [x0, y0, cell, road, shoulder, verge] = head;
  let chunk = u32::from_le_bytes(word()) as usize;
  assert!(chunk == CHUNK, "chunk size");
  let h: Vec<f32> =
    (0..nx * ny).map(|_| f32::from_le_bytes(word())).collect();
  let (cx, cy) = (nx - 1, ny - 1);
  let meshed: Vec<bool> = (0..cx.div_ceil(CHUNK) * cy.div_ceil(CHUNK))
    .map(|_| {
      word();
      word();
      f32::from_le_bytes(word()) > 0.5
    })
    .collect();
  let u = |at: &mut usize| {
    let v = u32::from_le_bytes(data[*at..*at + 4].try_into().unwrap());
    *at += 4;
    v as usize
  };
  let f = |o: usize| {
    f64::from(f32::from_le_bytes(data[o..o + 4].try_into().unwrap()))
  };
  let mut tris: Vec<Vec<[[f64; 5]; 3]>> = vec![Vec::new(); cx * cy];
  let mut paved = Vec::new();
  // every mesh edge, by the exact bits of its two ends, and its users
  let mut edges: HashMap<[u32; 6], usize> = HashMap::new();
  for _ in 0..u(&mut at) {
    let nv = u(&mut at);
    let ni = u(&mut at);
    let (pos, _normal) = (at, at + 12 * nv);
    let (uv, uv2) = (at + 24 * nv, at + 32 * nv);
    let lap = at + 40 * nv;
    let idx = at + 48 * nv;
    at = idx + 4 * ni;
    for k in 0..nv {
      let away = f(uv + 8 * k);
      if away <= 0.5 * road {
        paved.push([
          f(pos + 12 * k),
          f(pos + 12 * k + 4),
          away,
          f(lap + 8 * k),
          f(lap + 8 * k + 4),
        ]);
      }
    }
    let vertex = |k: usize| {
      [
        f(pos + 12 * k),
        f(pos + 12 * k + 4),
        f(pos + 12 * k + 8),
        f(uv + 8 * k),
        f(uv2 + 8 * k + 4),
      ]
    };
    for t in 0..ni / 3 {
      let corner = |c: usize| {
        let o = idx + 12 * t + 4 * c;
        let k = i32::from_le_bytes(data[o..o + 4].try_into().unwrap());
        vertex(k as usize)
      };
      let tri = [corner(0), corner(1), corner(2)];
      let mx = (tri[0][0] + tri[1][0] + tri[2][0]) / 3.0;
      let my = (tri[0][1] + tri[1][1] + tri[2][1]) / 3.0;
      let i = ((mx - x0) / cell) as usize;
      let j = ((my - y0) / cell) as usize;
      let kx = cx.div_ceil(CHUNK);
      let chunk = (j / CHUNK) * kx + i / CHUNK;
      assert!(meshed[chunk], "triangle in a chunk the grid draws");
      tris[j * cx + i].push(tri);
      for e in 0..3 {
        let bits = |c: &[f64; 5]| {
          [c[0], c[1], c[2]].map(|v| (v as f32).to_bits())
        };
        let (a, b) = (bits(&tri[e]), bits(&tri[(e + 1) % 3]));
        let (a, b) = if a <= b { (a, b) } else { (b, a) };
        *edges
          .entry([a[0], a[1], a[2], b[0], b[1], b[2]])
          .or_default() += 1;
      }
    }
  }
  assert!(at == data.len(), "bytes left over");
  let real = |k: &[u32]| [k[0], k[1], k[2]].map(f32::from_bits);
  let open = edges
    .iter()
    .filter(|(_, &n)| n == 1)
    .map(|(k, _)| (real(&k[..3]), real(&k[3..])))
    .collect();
  let overused = edges.values().filter(|&&n| n > 2).count();
  Sent {
    paved,
    nx,
    x0,
    y0,
    cell,
    road,
    shoulder,
    verge,
    h,
    meshed,
    tris,
    open,
    overused,
  }
}

impl Sent {
  fn meshed_cell(&self, i: usize, j: usize) -> bool {
    let kx = (self.nx - 1).div_ceil(CHUNK);
    self.meshed[(j / CHUNK) * kx + i / CHUNK]
  }

  /// Open mesh edges that are not a whole cell side shared with a grid
  /// chunk or lying on the edge of the map
  fn gaps(&self, ny: usize) -> usize {
    let (x0, y0) = (self.x0 as f32, self.y0 as f32);
    let cell = self.cell as f32;
    let (cx, cy) = ((self.nx - 1) as i64, (ny - 1) as i64);
    self
      .open
      .iter()
      .filter(|(a, b)| {
        // both ends must be grid nodes, bit for bit as the grid shader
        // computes them, one cell apart
        let node = |p: &[f32; 3]| {
          let i = ((p[0] - x0) / cell).round() as i64;
          let j = ((p[1] - y0) / cell).round() as i64;
          let exact = x0 + i as f32 * cell == p[0]
            && y0 + j as f32 * cell == p[1]
            && i >= 0
            && j >= 0
            && i <= cx
            && j <= cy
            && self.h[j as usize * self.nx + i as usize] == p[2];
          exact.then_some((i, j))
        };
        let (Some(p), Some(q)) = (node(a), node(b)) else {
          return true;
        };
        if (p.0 - q.0).abs() + (p.1 - q.1).abs() != 1 {
          return true;
        }
        // the two cells that share this side
        let (i, j) = (p.0.min(q.0), p.1.min(q.1));
        let pair = if p.0 == q.0 {
          [(i - 1, j), (i, j)]
        } else {
          [(i, j - 1), (i, j)]
        };
        let meshed = pair
          .iter()
          .filter(|c| c.0 >= 0 && c.1 >= 0 && c.0 < cx && c.1 < cy)
          .map(|c| self.meshed_cell(c.0 as usize, c.1 as usize))
          .collect::<Vec<_>>();
        // fine only if exactly one side is a mesh, or it is the map edge
        !(meshed.len() == 1 || meshed[0] != meshed[1])
      })
      .count()
  }

  /// Height and grip of the drawn ground in cell (i, j) at (x, y)
  fn in_cell(&self, i: usize, j: usize, x: f64, y: f64) -> (f64, f64) {
    if !self.meshed_cell(i, j) {
      let at = |a: usize, b: usize| f64::from(self.h[b * self.nx + a]);
      let u = (x - self.x0) / self.cell - i as f64;
      let v = (y - self.y0) / self.cell - j as f64;
      // the two triangles of the front end's grid mesh
      let (h00, h11) = (at(i, j), at(i + 1, j + 1));
      let z = if u >= v {
        let h10 = at(i + 1, j);
        h00 + (h10 - h00) * u + (h11 - h10) * v
      } else {
        let h01 = at(i, j + 1);
        h00 + (h11 - h01) * u + (h01 - h00) * v
      };
      return (z, 0.45);
    }
    // the triangle that holds the point, or the one it is least outside
    let mut best = (f64::MIN, 0.0, 0.0);
    for t in &self.tris[j * (self.nx - 1) + i] {
      let [a, b, c] = t;
      let det = (b[0] - a[0]) * (c[1] - a[1])
        - (c[0] - a[0]) * (b[1] - a[1]);
      let wb = ((x - a[0]) * (c[1] - a[1])
        - (c[0] - a[0]) * (y - a[1]))
        / det;
      let wc = ((b[0] - a[0]) * (y - a[1])
        - (x - a[0]) * (b[1] - a[1]))
        / det;
      let wa = 1.0 - wb - wc;
      let inside = wa.min(wb).min(wc);
      if inside > best.0 {
        let mix = |k: usize| wa * a[k] + wb * b[k] + wc * c[k];
        let out = mix(3) - 0.5 * self.road;
        let zone = if out <= 0.0 {
          1.0
        } else if out <= self.shoulder {
          0.8
        } else if out <= self.verge {
          0.6
        } else {
          0.45
        };
        best = (inside, mix(2), zone * mix(4));
      }
    }
    (best.1, best.2)
  }
}

fn main() {
  let mut track = Track::nordschleife();
  track.set_environment(SEED);
  let g = &track.terrain;
  let data = encode(g);
  let sent = decode(&data);
  let (cx, cy) = (g.nx - 1, g.ny - 1);
  println!(
    "sent {:.1} MB: {} by {} cells of {} m, {} divided, {} of {} chunks \
     sent as meshes",
    data.len() as f64 / 1.0e6,
    cx,
    cy,
    g.cell,
    g.divided.iter().filter(|d| **d != WHOLE).count(),
    sent.meshed.iter().filter(|m| **m).count(),
    sent.meshed.len()
  );
  let gaps = sent.gaps(g.ny);
  println!(
    "{} watertight: {} mesh edges have one triangle, {gaps} of them where \
     no grid chunk or map edge takes over; {} edges have more than two",
    if gaps == 0 && sent.overused == 0 {
      "ok "
    } else {
      "BAD"
    },
    sent.open.len(),
    sent.overused
  );
  let mut rng = Rng(0x6D0);
  let (mut worst, mut grip_off, mut grip_n) = (0.0f64, 0usize, 0usize);
  let samples = 600_000;
  for k in 0..samples {
    let (x, y) = if k % 3 == 2 {
      // anywhere on the map
      (
        g.x0 + rng.range(0.0, cx as f64 * g.cell),
        g.y0 + rng.range(0.0, cy as f64 * g.cell),
      )
    } else {
      // across the road and up to 30 m beside it
      let i = (rng.uni() * track.n() as f64) as usize % track.n();
      let d = rng.range(-1.0, 1.0) * if k % 3 == 0 { 6.0 } else { 30.0 };
      (
        track.c[i][0] + track.nrm[i][0] * d,
        track.c[i][1] + track.nrm[i][1] * d,
      )
    };
    let i = ((x - g.x0) / g.cell) as usize;
    let j = ((y - g.y0) / g.cell) as usize;
    let (z, grip) = sent.in_cell(i.min(cx - 1), j.min(cy - 1), x, y);
    worst = worst.max((z - g.height(x, y)).abs());
    grip_n += 1;
    grip_off += ((grip - g.grip(x, y)).abs() > 0.01) as usize;
  }
  // seams: the same edge seen from the cell on each side
  let divided = |i: usize, j: usize| g.divided[j * cx + i] != WHOLE;
  let mut crack = 0.0f64;
  let mut seams = 0;
  for j in 1..cy - 1 {
    for i in 1..cx - 1 {
      let here = divided(i, j);
      for (di, dj) in [(1usize, 0usize), (0, 1)] {
        if here == divided(i + di, j + dj) {
          continue;
        }
        seams += 1;
        for s in 0..=16 {
          let t = f64::from(s) / 16.0;
          let u = if di == 1 { 1.0 } else { t };
          let v = if dj == 1 { 1.0 } else { t };
          let x = sent.x0 + (i as f64 + u) * sent.cell;
          let y = sent.y0 + (j as f64 + v) * sent.cell;
          let a = sent.in_cell(i, j, x, y).0;
          let b = sent.in_cell(i + di, j + dj, x, y).0;
          crack = crack.max((a - b).abs());
        }
      }
    }
  }
  // the sharpest ridges: how far the surface turns across each edge
  let mut ridge = [(0.0f64, 0.0, 0.0); 3];
  let mut over = [0usize; 3];
  let list = std::env::args().nth(1).is_some_and(|a| a == "folds");
  let mut folds = Vec::new();
  for j in 1..cy - 1 {
    for i in 1..cx - 1 {
      let n = if divided(i, j) { 4 } else { 1 };
      let step = g.cell / n as f64;
      for b in 0..n {
        for a in 0..n {
          let x = g.x0 + i as f64 * g.cell + a as f64 * step;
          let y = g.y0 + j as f64 * g.cell + b as f64 * step;
          // middle of the left, lower and diagonal edge, and across it
          for (mx, my, ax, ay) in [
            (x, y + 0.5 * step, 1.0, 0.0),
            (x + 0.5 * step, y, 0.0, 1.0),
            (x + 0.5 * step, y + 0.5 * step, -0.7071, 0.7071),
          ] {
            let d = 1.0e-3;
            let (p, q) =
              ((mx - ax * d, my - ay * d), (mx + ax * d, my + ay * d));
            let (hp, hm, hq) =
              (g.height(p.0, p.1), g.height(mx, my), g.height(q.0, q.1));
            if hm - 0.5 * (hp + hq) <= 0.0 {
              continue;
            }
            let turn = g
              .normal_over(p.0, p.1, 2.0e-4)
              .dot(g.normal_over(q.0, q.1, 2.0e-4))
              .clamp(-1.0, 1.0)
              .acos();
            let zone = match g.road_distance(mx, my) {
              Some(off) if off <= 0.5 * track.width => 0,
              Some(off) if off <= 20.0 => 1,
              _ => 2,
            };
            over[zone] += (turn.to_degrees() > RIDGE_LIMIT_DEG) as usize;
            if list && turn.to_degrees() > RIDGE_LIMIT_DEG {
              folds.push((turn, mx, my, g.road_distance(mx, my)));
            }
            if turn > ridge[zone].0 {
              ridge[zone] = (turn, mx, my);
            }
          }
        }
      }
    }
  }
  // the centre line, which the road, the racing line and the speed plan
  // are all built from: it must run on, never back or round a kink
  let n = track.n();
  let (mut turn_most, mut chord_least) = (0.0f64, f64::MAX);
  let step = |i: usize| {
    let (a, b) = (track.c[i % n], track.c[(i + 1) % n]);
    (b[0] - a[0], b[1] - a[1])
  };
  for i in 0..n {
    let (u, v) = (step(i), step(i + 1));
    let turn = (u.0 * v.1 - u.1 * v.0).atan2(u.0 * v.0 + u.1 * v.1);
    turn_most = turn_most.max(turn.abs().to_degrees());
    chord_least = chord_least.min(u.0.hypot(u.1) / track.ds);
  }
  let ok_line =
    turn_most <= TURN_LIMIT_DEG && chord_least >= CHORD_LIMIT;
  println!(
    "{} centre line: from one sample to the next it turns at most \
     {turn_most:.1} deg, and no two are closer than {chord_least:.3} of \
     their spacing",
    if ok_line { "ok " } else { "BAD" }
  );
  let ok_height = worst <= HEIGHT_LIMIT && crack <= HEIGHT_LIMIT;
  println!(
    "{} height: drawn against simulated differs by at most {:.3} mm at \
     {samples} points; {seams} seam edges, widest step {:.3} mm",
    if ok_height { "ok " } else { "BAD" },
    1000.0 * worst,
    1000.0 * crack
  );
  // the tarmac's picture: at the share of the lap sent with a vertex, the
  // centre line must lie just as far from it as the distance painted on it
  let n = track.n();
  let mut lap_off = 0.0f64;
  for v in &sent.paved {
    let share = (v[3].atan2(v[4]) / std::f64::consts::TAU).rem_euclid(1.0);
    let place = share * n as f64;
    let (a, t) = (place.floor() as usize % n, place.fract());
    let b = (a + 1) % n;
    let x = track.c[a][0] + (track.c[b][0] - track.c[a][0]) * t;
    let y = track.c[a][1] + (track.c[b][1] - track.c[a][1]) * t;
    lap_off = lap_off.max(((v[0] - x).hypot(v[1] - y) - v[2]).abs());
  }
  let ok_lap = !sent.paved.is_empty() && lap_off <= LAP_LIMIT;
  println!(
    "{} lap place: at {} tarmac vertices, the centre line at the sent share \
     of the lap is off its painted distance by at most {:.1} mm",
    if ok_lap { "ok " } else { "BAD" },
    sent.paved.len(),
    1000.0 * lap_off
  );
  let share = grip_off as f64 / grip_n as f64;
  let ok_grip = share < 1.0e-4;
  // no tarmac grip may appear away from the road, as between two stretches
  let mut stray = 0;
  for _ in 0..400_000 {
    let i = (rng.uni() * track.n() as f64) as usize % track.n();
    let d = rng.range(-1.0, 1.0) * 30.0;
    let x = track.c[i][0] + track.nrm[i][0] * d;
    let y = track.c[i][1] + track.nrm[i][1] * d;
    if g.road_distance(x, y).is_some_and(|v| v <= 0.5 * track.width) {
      let j = track.locate_global_within(x, y, 0.5 * track.width + 1.5);
      stray += (!j) as usize;
    }
  }
  println!(
    "{} stray tarmac: {stray} points painted as road lie well off every \
     stretch of it",
    if stray == 0 { "ok " } else { "BAD" }
  );
  println!(
    "{} grip: {grip_off} of {grip_n} points differ by more than 0.01",
    if ok_grip { "ok " } else { "BAD" }
  );
  let names = ["on the tarmac", "within 20 m", "beyond 20 m"];
  println!(
    "ridge edges turning over {RIDGE_LIMIT_DEG} deg, by zone: {over:?}"
  );
  for (name, (turn, x, y)) in names.iter().zip(ridge) {
    // a ridge midway between two samples HOLE away slips in this far
    println!(
      "sharpest ridge {name:13} turns {:5.2} deg at ({x:.0}, {y:.0}); \
       the car's sample holes let it in {:.2} mm",
      turn.to_degrees(),
      1000.0 * HOLE * (0.5 * turn).sin()
    );
  }
  folds.sort_by(|a, b| b.0.total_cmp(&a.0));
  for (k, (turn, x, y, off)) in folds.iter().enumerate() {
    let near = track.locate_global(*x, *y);
    println!(
      "fold {:2}: x {x:8.1} y {y:8.1}, {} from the centre line, track \
       sample {near:5}, turns {:5.2} deg, lets the car in {:.2} mm",
      k + 1,
      off.map_or("over 20 m".into(), |d| format!("{d:4.1} m")),
      turn.to_degrees(),
      1000.0 * HOLE * (0.5 * turn).sin()
    );
  }
  if !(ok_height && ok_grip && ok_line && ok_lap)
    || stray != 0
    || gaps != 0
    || sent.overused > 0
  {
    std::process::exit(1);
  }
}
