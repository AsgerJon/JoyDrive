//! Narrow phase: sphere, box and plane manifolds
use crate::body::*;
use crate::math::*;

/// Contact manifold; n points from shape A to shape B and each pair
/// holds (point on A, point on B) in world space
pub struct Manifold {
  pub n: V3,
  pub pts: Vec<(V3, V3)>,
}

#[derive(Clone, Copy)]
pub struct Pose {
  pub p: V3,
  pub q: Q,
}

pub fn shape_pose(b: &Body, s: &Shape) -> Pose {
  Pose {
    p: b.pos + b.rot.rot(s.pos),
    q: b.rot.mul(s.rot),
  }
}

fn flip(m: Manifold) -> Manifold {
  Manifold {
    n: -m.n,
    pts: m.pts.into_iter().map(|(a, b)| (b, a)).collect(),
  }
}

pub fn collide(
  ga: &Geo,
  a: Pose,
  gb: &Geo,
  b: Pose,
  margin: f64,
) -> Option<Manifold> {
  match (ga, gb) {
    (Geo::Plane, Geo::Sphere(r)) => plane_sphere(a, b, *r, margin),
    (Geo::Sphere(_), Geo::Plane) => collide(gb, b, ga, a, margin).map(flip),
    (Geo::Plane, Geo::Box(h)) => plane_box(a, b, *h, margin),
    (Geo::Box(_), Geo::Plane) => collide(gb, b, ga, a, margin).map(flip),
    (Geo::Sphere(ra), Geo::Sphere(rb)) => {
      sphere_sphere(a, *ra, b, *rb, margin)
    }
    (Geo::Box(h), Geo::Sphere(r)) => box_sphere(a, *h, b, *r, margin),
    (Geo::Sphere(_), Geo::Box(_)) => collide(gb, b, ga, a, margin).map(flip),
    (Geo::Box(ha), Geo::Box(hb)) => box_box(a, *ha, b, *hb, margin),
    (Geo::Plane, Geo::Plane) => None,
  }
}

fn plane_sphere(pl: Pose, s: Pose, r: f64, margin: f64) -> Option<Manifold> {
  let n = pl.q.rot(V3::Z);
  let dist = n.dot(s.p - pl.p);
  if dist - r > margin {
    return None;
  }
  Some(Manifold {
    n,
    pts: vec![(s.p - n * dist, s.p - n * r)],
  })
}

fn plane_box(pl: Pose, bx: Pose, h: V3, margin: f64) -> Option<Manifold> {
  let n = pl.q.rot(V3::Z);
  let mut pts: Vec<(f64, V3)> = Vec::with_capacity(8);
  for sx in [-1.0, 1.0] {
    for sy in [-1.0, 1.0] {
      for sz in [-1.0, 1.0] {
        let c = bx.p + bx.q.rot(v3(sx * h.x, sy * h.y, sz * h.z));
        let d = n.dot(c - pl.p);
        if d < margin {
          pts.push((d, c));
        }
      }
    }
  }
  if pts.is_empty() {
    return None;
  }
  pts.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap());
  pts.truncate(4);
  Some(Manifold {
    n,
    pts: pts.into_iter().map(|(d, c)| (c - n * d, c)).collect(),
  })
}

fn sphere_sphere(
  a: Pose,
  ra: f64,
  b: Pose,
  rb: f64,
  margin: f64,
) -> Option<Manifold> {
  let d = b.p - a.p;
  let l = d.len();
  if l - ra - rb > margin {
    return None;
  }
  let n = if l > 1e-12 { d / l } else { V3::Z };
  Some(Manifold {
    n,
    pts: vec![(a.p + n * ra, b.p - n * rb)],
  })
}

fn box_sphere(
  bx: Pose,
  h: V3,
  s: Pose,
  r: f64,
  margin: f64,
) -> Option<Manifold> {
  let c = bx.q.inv_rot(s.p - bx.p);
  let q = v3(
    clamp(c.x, -h.x, h.x),
    clamp(c.y, -h.y, h.y),
    clamp(c.z, -h.z, h.z),
  );
  let diff = c - q;
  let d = diff.len();
  if d > 1e-12 {
    if d - r > margin {
      return None;
    }
    let n = bx.q.rot(diff / d);
    return Some(Manifold {
      n,
      pts: vec![(bx.p + bx.q.rot(q), s.p - n * r)],
    });
  }
  // centre inside the box: leave through the nearest face
  let mut best = 0;
  let mut bd = f64::MAX;
  for i in 0..3 {
    let dd = h.get(i) - c.get(i).abs();
    if dd < bd {
      bd = dd;
      best = i;
    }
  }
  let mut nl = V3::ZERO;
  let sg = if c.get(best) < 0.0 { -1.0 } else { 1.0 };
  nl.set(best, sg);
  let mut ql = c;
  ql.set(best, sg * h.get(best));
  let n = bx.q.rot(nl);
  Some(Manifold {
    n,
    pts: vec![(bx.p + bx.q.rot(ql), s.p - n * r)],
  })
}

fn clip_poly(poly: &[V3], n: V3, d: f64) -> Vec<V3> {
  // keep the part with n.p <= d
  let mut out = Vec::with_capacity(poly.len() + 2);
  let m = poly.len();
  for i in 0..m {
    let p = poly[i];
    let q = poly[(i + 1) % m];
    let dp = n.dot(p) - d;
    let dq = n.dot(q) - d;
    if dp <= 0.0 {
      out.push(p);
    }
    if (dp < 0.0 && dq > 0.0) || (dp > 0.0 && dq < 0.0) {
      let t = dp / (dp - dq);
      out.push(p + (q - p) * t);
    }
  }
  out
}

fn box_box(
  a: Pose,
  ha: V3,
  b: Pose,
  hb: V3,
  margin: f64,
) -> Option<Manifold> {
  let ua = [a.q.rot(V3::X), a.q.rot(V3::Y), a.q.rot(V3::Z)];
  let ub = [b.q.rot(V3::X), b.q.rot(V3::Y), b.q.rot(V3::Z)];
  let d = b.p - a.p;
  let proj = |u: &[V3; 3], h: V3, l: V3| -> f64 {
    h.x * u[0].dot(l).abs()
      + h.y * u[1].dot(l).abs()
      + h.z * u[2].dot(l).abs()
  };
  // face axes: (owner 0 = A, 1 = B), index, normal A to B
  let mut face_sep = f64::MIN;
  let mut face = (0usize, 0usize, V3::Z);
  for i in 0..6 {
    let (owner, k) = (i / 3, i % 3);
    let l0 = if owner == 0 { ua[k] } else { ub[k] };
    let s = l0.dot(d);
    let l = if s < 0.0 { -l0 } else { l0 };
    let sep = s.abs() - proj(&ua, ha, l) - proj(&ub, hb, l);
    if sep > margin {
      return None;
    }
    if sep > face_sep {
      face_sep = sep;
      face = (owner, k, l);
    }
  }
  let mut edge_sep = f64::MIN;
  let mut edge = (0usize, 0usize, V3::Z);
  for i in 0..3 {
    for j in 0..3 {
      let c = ua[i].cross(ub[j]);
      let cl = c.len();
      if cl < 1e-6 {
        continue;
      }
      let l0 = c / cl;
      let s = l0.dot(d);
      let l = if s < 0.0 { -l0 } else { l0 };
      let sep = s.abs() - proj(&ua, ha, l) - proj(&ub, hb, l);
      if sep > margin {
        return None;
      }
      if sep > edge_sep {
        edge_sep = sep;
        edge = (i, j, l);
      }
    }
  }
  if edge_sep > face_sep + 0.002 {
    // edge to edge contact
    let (i, j, l) = edge;
    let mut pa = a.p;
    for k in 0..3 {
      if k != i {
        let sg = if ua[k].dot(l) < 0.0 { -1.0 } else { 1.0 };
        pa += ua[k] * (sg * ha.get(k));
      }
    }
    let mut pb = b.p;
    for k in 0..3 {
      if k != j {
        let sg = if ub[k].dot(l) > 0.0 { -1.0 } else { 1.0 };
        pb += ub[k] * (sg * hb.get(k));
      }
    }
    let (d1, d2) = (ua[i], ub[j]);
    let r = pa - pb;
    let (aa, bb, cc) = (d1.dot(d1), d1.dot(d2), d2.dot(d2));
    let (dd, ee) = (d1.dot(r), d2.dot(r));
    let den = aa * cc - bb * bb;
    if den.abs() < 1e-12 {
      return None;
    }
    let t1 = (bb * ee - cc * dd) / den;
    let t2 = (aa * ee - bb * dd) / den;
    return Some(Manifold {
      n: l,
      pts: vec![(pa + d1 * t1, pb + d2 * t2)],
    });
  }
  // face contact: clip the incident face against the reference face
  let (owner, k, l) = face;
  let (rp, ru, rh, ip, iu, ih, nref) = if owner == 0 {
    (a.p, ua, ha, b.p, ub, hb, l)
  } else {
    (b.p, ub, hb, a.p, ua, ha, -l)
  };
  // incident face: most anti parallel to the reference normal
  let mut j = 0;
  let mut bestd = 0.0;
  for m in 0..3 {
    let dd = iu[m].dot(nref).abs();
    if dd > bestd {
      bestd = dd;
      j = m;
    }
  }
  let sg = if iu[j].dot(nref) > 0.0 { -1.0 } else { 1.0 };
  let (j1, j2) = ((j + 1) % 3, (j + 2) % 3);
  let c = ip + iu[j] * (sg * ih.get(j));
  let e1 = iu[j1] * ih.get(j1);
  let e2 = iu[j2] * ih.get(j2);
  let mut poly = vec![c + e1 + e2, c - e1 + e2, c - e1 - e2, c + e1 - e2];
  let (k1, k2) = ((k + 1) % 3, (k + 2) % 3);
  for (axis, ext) in [(ru[k1], rh.get(k1)), (ru[k2], rh.get(k2))] {
    poly = clip_poly(&poly, axis, axis.dot(rp) + ext);
    poly = clip_poly(&poly, -axis, -axis.dot(rp) + ext);
    if poly.is_empty() {
      return None;
    }
  }
  let plane_d = nref.dot(rp) + rh.get(k);
  let mut pts: Vec<(f64, V3, V3)> = Vec::new();
  for p in poly {
    let dist = nref.dot(p) - plane_d;
    if dist <= margin {
      let on_ref = p - nref * dist;
      if owner == 0 {
        pts.push((dist, on_ref, p));
      } else {
        pts.push((dist, p, on_ref));
      }
    }
  }
  if pts.is_empty() {
    return None;
  }
  if pts.len() > 4 {
    pts = reduce4(pts, ru[k1], ru[k2]);
  }
  Some(Manifold {
    n: l,
    pts: pts.into_iter().map(|t| (t.1, t.2)).collect(),
  })
}

/// Keep four points: the extremes along the two face tangents
fn reduce4(pts: Vec<(f64, V3, V3)>, t1: V3, t2: V3) -> Vec<(f64, V3, V3)> {
  let mut keep: Vec<usize> = Vec::new();
  for dir in [t1, -t1, t2, -t2] {
    let mut bi = 0;
    let mut bv = f64::MIN;
    for (i, p) in pts.iter().enumerate() {
      let v = dir.dot(p.1);
      if v > bv {
        bv = v;
        bi = i;
      }
    }
    if !keep.contains(&bi) {
      keep.push(bi);
    }
  }
  keep.into_iter().map(|i| pts[i]).collect()
}
