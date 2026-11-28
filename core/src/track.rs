//! A closed circuit: centre line, racing line, speed profile, grip map
use std::sync::Arc;

use crate::env::Noise2;
use crate::math::*;
use crate::terrain::Terrain;
use crate::tire::Surface;

pub struct Track {
  pub c: Vec<[f64; 2]>,
  /// Road height at each centre sample
  pub z: Vec<f64>,
  pub terrain: Arc<Terrain>,
  pub tan: Vec<[f64; 2]>,
  pub nrm: Vec<[f64; 2]>,
  pub s: Vec<f64>,
  pub kappa: Vec<f64>,
  pub width: f64,
  pub length: f64,
  pub ds: f64,
  /// Racing line samples sharing the index of the centre line
  pub line: Vec<[f64; 2]>,
  pub line_off: Vec<f64>,
  pub line_head: Vec<f64>,
  pub line_kappa: Vec<f64>,
  /// Planned speed at each sample, built for a given grip level
  pub vprof: Vec<f64>,
  grid: Arc<Grid>,
  grip_noise: Option<Noise2>,
}

pub struct Grid {
  x0: f64,
  y0: f64,
  cell: f64,
  nx: usize,
  ny: usize,
  v: Vec<f32>,
}

impl Grid {
  pub fn at(&self, x: f64, y: f64) -> f64 {
    let i = ((x - self.x0) / self.cell).floor();
    let j = ((y - self.y0) / self.cell).floor();
    if i < 0.0 || j < 0.0 || i >= self.nx as f64 || j >= self.ny as f64 {
      return 0.45;
    }
    self.v[j as usize * self.nx + i as usize] as f64
  }
}

fn catmull(
  p0: [f64; 3],
  p1: [f64; 3],
  p2: [f64; 3],
  p3: [f64; 3],
  t: f64,
) -> [f64; 3] {
  let t2 = t * t;
  let t3 = t2 * t;
  let mut o = [0.0; 3];
  for k in 0..3 {
    o[k] = 0.5
      * ((2.0 * p1[k])
        + (-p0[k] + p2[k]) * t
        + (2.0 * p0[k] - 5.0 * p1[k] + 4.0 * p2[k] - p3[k]) * t2
        + (-p0[k] + 3.0 * p1[k] - 3.0 * p2[k] + p3[k]) * t3);
  }
  o
}

impl Track {
  /// The first circuit: a long straight, a sweeper, a chicane, a hairpin
  pub fn circuit_one() -> Track {
    let pts: Vec<[f64; 2]> = vec![
      [0.0, 0.0],
      [250.0, 0.0],
      [520.0, -10.0],
      [650.0, 60.0],
      [690.0, 170.0],
      [620.0, 260.0],
      [500.0, 270.0],
      [420.0, 330.0],
      [300.0, 360.0],
      [150.0, 340.0],
      [40.0, 280.0],
      [-40.0, 180.0],
      [-60.0, 80.0],
    ];
    Track::from_points(&pts, 11.0)
  }

  /// The Nordschleife: OpenStreetMap layout, smoothed SRTM heights
  pub fn nordschleife() -> Track {
    let pts: Vec<[f64; 3]> = include_str!("nordschleife.csv")
      .lines()
      .filter_map(|l| {
        let v: Vec<f64> =
          l.split(',').filter_map(|t| t.trim().parse().ok()).collect();
        if v.len() == 3 {
          Some([v[0], v[1], v[2]])
        } else {
          None
        }
      })
      .collect();
    Track::from_points3(&pts, 9.0)
  }

  pub fn from_points(pts: &[[f64; 2]], width: f64) -> Track {
    let p3: Vec<[f64; 3]> = pts.iter().map(|p| [p[0], p[1], 0.0]).collect();
    Track::from_points3(&p3, width)
  }

  pub fn from_points3(pts: &[[f64; 3]], width: f64) -> Track {
    let n = pts.len();
    let mut dense: Vec<[f64; 3]> = Vec::new();
    for i in 0..n {
      let (p0, p1, p2, p3) = (
        pts[(i + n - 1) % n],
        pts[i],
        pts[(i + 1) % n],
        pts[(i + 2) % n],
      );
      for k in 0..80 {
        dense.push(catmull(p0, p1, p2, p3, k as f64 / 80.0));
      }
    }
    // resample uniformly in arc length
    let ds = 1.0;
    let m = dense.len();
    let mut cum = vec![0.0; m + 1];
    for i in 0..m {
      let a = dense[i];
      let b = dense[(i + 1) % m];
      cum[i + 1] = cum[i] + ((b[0] - a[0]).hypot(b[1] - a[1]));
    }
    let total = cum[m];
    let cnt = (total / ds).round() as usize;
    let step = total / cnt as f64;
    let mut c = Vec::with_capacity(cnt);
    let mut zs = Vec::with_capacity(cnt);
    let mut j = 0;
    for i in 0..cnt {
      let target = i as f64 * step;
      while cum[j + 1] < target {
        j += 1;
      }
      let t = (target - cum[j]) / (cum[j + 1] - cum[j]).max(1e-12);
      let a = dense[j];
      let b = dense[(j + 1) % m];
      c.push([a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t]);
      zs.push(a[2] + (b[2] - a[2]) * t);
    }
    let mut tr = Track {
      c,
      z: zs,
      terrain: Arc::new(Terrain::flat()),
      tan: vec![],
      nrm: vec![],
      s: vec![],
      kappa: vec![],
      width,
      length: total,
      ds: step,
      line: vec![],
      line_off: vec![],
      line_head: vec![],
      line_kappa: vec![],
      vprof: vec![],
      grid: Arc::new(Grid {
        x0: 0.0,
        y0: 0.0,
        cell: 1.0,
        nx: 0,
        ny: 0,
        v: vec![],
      }),
      grip_noise: None,
    };
    tr.derive();
    tr.build_line();
    tr.build_grid();
    if tr.z.iter().any(|v| v.abs() > 1e-9) {
      tr.terrain = Arc::new(Terrain::from_road(
        &tr.c, &tr.tan, &tr.z, tr.ds, 40.0, 400.0, 4.0,
      ));
    }
    tr.plan_speeds(7.2, 7.0, 75.0);
    tr
  }

  pub fn n(&self) -> usize {
    self.c.len()
  }

  fn derive(&mut self) {
    let n = self.n();
    self.tan.clear();
    self.nrm.clear();
    self.s.clear();
    self.kappa.clear();
    for i in 0..n {
      let a = self.c[(i + n - 1) % n];
      let b = self.c[(i + 1) % n];
      let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
      let l = dx.hypot(dy);
      self.tan.push([dx / l, dy / l]);
      self.nrm.push([-dy / l, dx / l]);
      self.s.push(i as f64 * self.ds);
    }
    for i in 0..n {
      let h0 = self.tan[(i + n - 1) % n];
      let h1 = self.tan[(i + 1) % n];
      let a0 = h0[1].atan2(h0[0]);
      let a1 = h1[1].atan2(h1[0]);
      self.kappa.push(wrap_pi(a1 - a0) / (2.0 * self.ds));
    }
  }

  /// Elastic band: pull every point towards the straight line through
  /// its neighbours while staying on the tarmac
  fn build_line(&mut self) {
    let n = self.n();
    let lim = 0.5 * self.width - 2.2;
    let mut off = vec![0.0f64; n];
    let pos =
      |off: &Vec<f64>, c: &Vec<[f64; 2]>, nr: &Vec<[f64; 2]>, i: usize| {
        [c[i][0] + nr[i][0] * off[i], c[i][1] + nr[i][1] * off[i]]
      };
    let hop = 6;
    for _ in 0..4000 {
      for i in 0..n {
        let a = pos(&off, &self.c, &self.nrm, (i + n - hop) % n);
        let b = pos(&off, &self.c, &self.nrm, (i + hop) % n);
        let mid = [0.5 * (a[0] + b[0]), 0.5 * (a[1] + b[1])];
        let d = (mid[0] - self.c[i][0]) * self.nrm[i][0]
          + (mid[1] - self.c[i][1]) * self.nrm[i][1];
        off[i] += 0.3 * (clamp(d, -lim, lim) - off[i]);
      }
    }
    self.line_off = off.clone();
    self.line = (0..n).map(|i| pos(&off, &self.c, &self.nrm, i)).collect();
    self.line_head.clear();
    self.line_kappa.clear();
    for i in 0..n {
      let a = self.line[(i + n - 1) % n];
      let b = self.line[(i + 1) % n];
      self.line_head.push((b[1] - a[1]).atan2(b[0] - a[0]));
    }
    for i in 0..n {
      let dl = (self.line[(i + 1) % n][0] - self.line[(i + n - 1) % n][0])
        .hypot(self.line[(i + 1) % n][1] - self.line[(i + n - 1) % n][1]);
      let dh = wrap_pi(
        self.line_head[(i + 1) % n] - self.line_head[(i + n - 1) % n],
      );
      self.line_kappa.push(dh / dl.max(1e-6));
    }
    // light smoothing of curvature
    let k0 = self.line_kappa.clone();
    for i in 0..n {
      let mut s = 0.0;
      for d in -4i32..=4 {
        s += k0[((i as i32 + d + n as i32) as usize) % n];
      }
      self.line_kappa[i] = s / 9.0;
    }
  }

  fn build_grid(&mut self) {
    let (mut xmin, mut xmax, mut ymin, mut ymax) =
      (1e9f64, -1e9f64, 1e9f64, -1e9f64);
    for p in &self.c {
      xmin = xmin.min(p[0]);
      xmax = xmax.max(p[0]);
      ymin = ymin.min(p[1]);
      ymax = ymax.max(p[1]);
    }
    let pad = 60.0;
    let (x0, y0) = (xmin - pad, ymin - pad);
    let cell = 1.0;
    let nx = ((xmax - xmin + 2.0 * pad) / cell) as usize + 1;
    let ny = ((ymax - ymin + 2.0 * pad) / cell) as usize + 1;
    let mut v = vec![0.45f32; nx * ny];
    let half = 0.5 * self.width;
    // far to near so that the nearer zone wins
    let zones: [(f64, f32); 4] = [
      (half + 14.0, 0.6),
      (half + 1.2, 0.8),
      (half + 0.0, 1.0),
      (0.0, 1.0),
    ];
    for (reach, g) in zones.iter() {
      let steps = (*reach / 0.4).ceil() as i32;
      for i in 0..self.n() {
        for k in -steps..=steps {
          let d = k as f64 * 0.4;
          let x = self.c[i][0] + self.nrm[i][0] * d;
          let y = self.c[i][1] + self.nrm[i][1] * d;
          let ci = ((x - x0) / cell) as usize;
          let cj = ((y - y0) / cell) as usize;
          if ci < nx && cj < ny {
            v[cj * nx + ci] = *g;
          }
        }
      }
    }
    self.grid = Arc::new(Grid {
      x0,
      y0,
      cell,
      nx,
      ny,
      v,
    });
  }

  /// Seed the physical randomness of the surface: grip texture, damp
  /// patches and road bumps
  pub fn set_environment(&mut self, seed: u64) {
    self.grip_noise = Some(Noise2::new(seed ^ 0xA5A5_5A5A));
    if let Some(t) = Arc::get_mut(&mut self.terrain) {
      t.set_bumps(seed ^ 0x1234_5678);
    }
  }

  pub fn surface(&self) -> Surface {
    let g = self.grid.clone();
    let noise = self.grip_noise;
    Arc::new(move |x, y| {
      let base = g.at(x, y);
      match noise {
        None => base,
        Some(n) => {
          // rubber and dust texture, and rare large damp or oily patches
          let tex = 0.05 * n.at(x, y, 10.0) + 0.02 * n.at(x, y + 37.0, 2.5);
          let damp = (n.at(x + 500.0, y, 70.0) - 0.55).max(0.0) / 0.45;
          base * (1.0 + tex - 0.15 * damp)
        }
      }
    })
  }

  /// Speed plan: lateral limit, crest limit, engine limited push and
  /// braking pull, with gravity along the slope
  pub fn plan_speeds(&mut self, a_lat: f64, a_brk: f64, v_top: f64) {
    let n = self.n();
    let g = 9.81;
    let ds = self.ds;
    let slope: Vec<f64> = (0..n)
      .map(|i| (self.z[(i + 1) % n] - self.z[(i + n - 1) % n]) / (2.0 * ds))
      .collect();
    let mut v: Vec<f64> = (0..n)
      .map(|i| {
        let mut lim = (a_lat / self.line_kappa[i].abs().max(1e-5))
          .sqrt()
          .min(v_top);
        // stay on the ground over crests
        let kz = (self.z[(i + 1) % n] - 2.0 * self.z[i]
          + self.z[(i + n - 1) % n])
          / (ds * ds);
        if kz < -1e-5 {
          lim = lim.min((0.7 * g / -kz).sqrt());
        }
        lim
      })
      .collect();
    let dsl = ds;
    let acc = |vv: f64, lat: f64, sl: f64| -> f64 {
      let base = (300_000.0 / (690.0 * vv.max(8.0))).min(5.5);
      let used = (lat / a_lat).min(1.0);
      (base * (1.0 - used * used).max(0.0).sqrt()
        - g * sl
        - 0.000635 * vv * vv)
        .max(0.3)
    };
    for _ in 0..3 {
      for i in 0..2 * n {
        let a = i % n;
        let b = (i + 1) % n;
        let lat = v[a] * v[a] * self.line_kappa[a].abs();
        let vn = (v[a] * v[a] + 2.0 * acc(v[a], lat, slope[a]) * dsl).sqrt();
        if vn < v[b] {
          v[b] = vn;
        }
      }
      for i in (0..2 * n).rev() {
        let b = i % n;
        let a = (b + n - 1) % n;
        let lat = v[b] * v[b] * self.line_kappa[b].abs();
        let used = (lat / a_lat).min(1.0);
        let br = a_brk * (1.0 - used * used).max(0.0).sqrt() + g * slope[b];
        let vn = (v[b] * v[b] + 2.0 * br.max(1.0) * dsl).sqrt();
        if vn < v[a] {
          v[a] = vn;
        }
      }
    }
    self.vprof = v;
  }

  /// Closest centre line sample to (x, y) near a hint, searching a window
  pub fn locate(&self, x: f64, y: f64, hint: usize, win: usize) -> usize {
    let n = self.n();
    let mut best = hint;
    let mut bd = f64::MAX;
    for k in 0..=2 * win {
      let i = (hint + n + k - win) % n;
      let d = (self.c[i][0] - x).powi(2) + (self.c[i][1] - y).powi(2);
      if d < bd {
        bd = d;
        best = i;
      }
    }
    best
  }

  pub fn locate_global(&self, x: f64, y: f64) -> usize {
    let mut best = 0;
    let mut bd = f64::MAX;
    for i in 0..self.n() {
      let d = (self.c[i][0] - x).powi(2) + (self.c[i][1] - y).powi(2);
      if d < bd {
        bd = d;
        best = i;
      }
    }
    best
  }

  /// Signed lateral offset of a point from the centre line (left +)
  pub fn lateral(&self, x: f64, y: f64, i: usize) -> f64 {
    (x - self.c[i][0]) * self.nrm[i][0] + (y - self.c[i][1]) * self.nrm[i][1]
  }

  pub fn heading(&self, i: usize) -> f64 {
    self.tan[i][1].atan2(self.tan[i][0])
  }
}
