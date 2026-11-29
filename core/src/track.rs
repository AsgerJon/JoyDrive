//! A closed circuit: centre line, racing line, speed profile, grip map
use std::sync::Arc;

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
}

/// One point of the centripetal Catmull-Rom curve from p1 to p2, t from
/// 0 to 1. The knots are spaced by the square root of the distance across
/// the ground between neighbours, which never makes a loop or a cusp
/// within a span, however unevenly the points are spaced
fn catmull(
  p0: [f64; 3],
  p1: [f64; 3],
  p2: [f64; 3],
  p3: [f64; 3],
  t: f64,
) -> [f64; 3] {
  let gap = |a: [f64; 3], b: [f64; 3]| {
    let g = (b[0] - a[0]).hypot(b[1] - a[1]).sqrt();
    assert!(g > 0.0, "two neighbouring track points coincide");
    g
  };
  let t0 = 0.0;
  let t1 = t0 + gap(p0, p1);
  let t2 = t1 + gap(p1, p2);
  let t3 = t2 + gap(p2, p3);
  let u = t1 + t * (t2 - t1);
  let mix = |a: [f64; 3], b: [f64; 3], ta: f64, tb: f64| {
    let w = (u - ta) / (tb - ta);
    [0, 1, 2].map(|k| a[k] + (b[k] - a[k]) * w)
  };
  let a1 = mix(p0, p1, t0, t1);
  let a2 = mix(p1, p2, t1, t2);
  let a3 = mix(p2, p3, t2, t3);
  let b1 = mix(a1, a2, t0, t2);
  let b2 = mix(a2, a3, t1, t3);
  mix(b1, b2, t1, t2)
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
    };
    tr.derive();
    tr.build_line();
    tr.terrain = Arc::new(Terrain::from_road(
      &tr.c, &tr.tan, &tr.line, &tr.z, tr.ds, width, 40.0, 400.0, 4.0,
    ));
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

  /// Seed the physical randomness of the surface: grip texture, damp
  /// patches and road bumps. Must come before the ground is shared
  pub fn set_environment(&mut self, seed: u64) {
    Arc::get_mut(&mut self.terrain)
      .expect("the ground is already shared and cannot be reshaped")
      .set_environment(seed ^ 0x1234_5678, seed ^ 0xA5A5_5A5A);
  }

  pub fn surface(&self) -> Surface {
    let ground = self.terrain.clone();
    Arc::new(move |x, y| ground.grip(x, y))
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

  /// Whether any centre line sample is within reach of (x, y)
  pub fn locate_global_within(&self, x: f64, y: f64, reach: f64) -> bool {
    self
      .c
      .iter()
      .any(|c| (c[0] - x).powi(2) + (c[1] - y).powi(2) < reach * reach)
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
