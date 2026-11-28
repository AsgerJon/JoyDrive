//! Smooth ground height: sampled along the road, extruded sideways and
//! blended into a soft far field. Flat by default.
use std::any::Any;
use std::sync::Arc;

use crate::body::*;
use crate::env::Noise2;
use crate::math::*;
use crate::world::*;

pub struct Terrain {
  x0: f64,
  y0: f64,
  cell: f64,
  nx: usize,
  ny: usize,
  h: Vec<f32>,
  bump: Option<Noise2>,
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
      bump: None,
    }
  }

  /// Build from road samples: position, normal (left) and height.
  /// Cells within `reach` of the road take the height of the nearest
  /// road sample, the rest is filled outwards and blurred.
  pub fn from_road(
    c: &[[f64; 2]],
    tan: &[[f64; 2]],
    z: &[f64],
    ds: f64,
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
    for v in h.iter_mut() {
      if v.is_nan() {
        *v = 0.0;
      }
    }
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
    Terrain {
      x0,
      y0,
      cell,
      nx,
      ny,
      h,
      bump: None,
    }
  }

  pub fn height(&self, x: f64, y: f64) -> f64 {
    if self.nx == 0 {
      return 0.0;
    }
    let u = ((x - self.x0) / self.cell).clamp(0.0, (self.nx - 2) as f64);
    let v = ((y - self.y0) / self.cell).clamp(0.0, (self.ny - 2) as f64);
    let (i, j) = (u as usize, v as usize);
    let (fu, fv) = (u - i as f64, v - j as f64);
    let at = |a: usize, b: usize| self.h[b * self.nx + a] as f64;
    let base = at(i, j) * (1.0 - fu) * (1.0 - fv)
      + at(i + 1, j) * fu * (1.0 - fv)
      + at(i, j + 1) * (1.0 - fu) * fv
      + at(i + 1, j + 1) * fu * fv;
    match &self.bump {
      // road roughness: undulation over 14 m, ripple over 2.5 m
      Some(n) => {
        base + 0.03 * n.at(x, y, 14.0) + 0.012 * n.at(x + 91.0, y, 2.5)
      }
      None => base,
    }
  }

  pub fn set_bumps(&mut self, seed: u64) {
    if self.nx > 0 {
      self.bump = Some(Noise2::new(seed));
    }
  }

  /// Upward unit normal
  pub fn normal(&self, x: f64, y: f64) -> V3 {
    if self.nx == 0 {
      return V3::Z;
    }
    let e = 0.6;
    let dzx = (self.height(x + e, y) - self.height(x - e, y)) / (2.0 * e);
    let dzy = (self.height(x, y + e) - self.height(x, y - e)) / (2.0 * e);
    v3(-dzx, -dzy, 1.0).norm()
  }

  pub fn is_flat(&self) -> bool {
    self.nx == 0
  }
}

/// The skid plate of a body against the terrain surface
pub struct SkidContact {
  pub body: usize,
  pub ground: usize,
  pub terrain: Arc<Terrain>,
  pub pts: Vec<V3>,
  pub slot: usize,
  pub mu: f64,
}

impl Element for SkidContact {
  fn contacts(&mut self, bs: &[Body], out: &mut Vec<Contact>) {
    for (i, lp) in self.pts.iter().enumerate() {
      let p = bs[self.body].world_point(*lp);
      let h = self.terrain.height(p.x, p.y);
      let n = self.terrain.normal(p.x, p.y);
      let dist = (p.z - h) * n.z;
      if dist < 0.02 {
        let pa = p - n * dist;
        let mut c = Contact::from_points(
          bs,
          self.ground,
          self.body,
          n,
          pa,
          p,
          self.mu,
        );
        c.slot = self.slot + i;
        out.push(c);
      }
    }
  }

  fn as_any(&mut self) -> &mut dyn Any {
    self
  }
}
