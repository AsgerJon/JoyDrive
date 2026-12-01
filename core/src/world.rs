//! The world: bodies, joints, contacts and the soft step solver
use std::any::Any;
use std::collections::{HashMap, HashSet};

use crate::body::*;
use crate::collide::*;
use crate::joint::*;
use crate::math::*;
use crate::row::*;

#[derive(Clone, Debug)]
pub struct Contact {
  pub a: usize,
  pub b: usize,
  pub n: V3,
  pub la: V3,
  pub lb: V3,
  pub mu: f64,
  pub e: f64,
  /// Impulse per second for normal, tangent one, tangent two
  pub acc: [f64; 3],
  pub vn_pre: f64,
  /// Index into the world's impulse store, NONE for plain contacts
  pub slot: usize,
  pub key: u64,
}

impl Contact {
  /// Build a contact from world points (on a, on b) and a normal a to b
  pub fn from_points(
    bs: &[Body],
    a: usize,
    b: usize,
    n: V3,
    pa: V3,
    pb: V3,
    mu: f64,
  ) -> Contact {
    Contact {
      a,
      b,
      n,
      la: bs[a].local_point(pa),
      lb: bs[b].local_point(pb),
      mu,
      e: 0.0,
      acc: [0.0; 3],
      vn_pre: 0.0,
      slot: NONE,
      key: 0,
    }
  }
}

/// Anything that adds forces or analytic contacts each substep
pub trait Element {
  /// For an element that works joints: called first in each substep, with
  /// what the joints carried in the last one still in them
  fn govern(
    &mut self,
    _bodies: &mut [Body],
    _joints: &mut [Joint],
    _h: f64,
  ) {
  }
  fn pre_substep(&mut self, _bodies: &mut [Body], _h: f64) {}
  fn contacts(&mut self, _bodies: &[Body], _out: &mut Vec<Contact>) {}
  fn as_any(&mut self) -> &mut dyn Any;
}

pub struct World {
  pub bodies: Vec<Body>,
  pub joints: Vec<Joint>,
  pub elements: Vec<Box<dyn Element>>,
  pub gravity: V3,
  pub time: f64,
  pub substeps: usize,
  /// Gauss Seidel sweeps per substep
  pub iters: usize,
  pub contact_hertz: f64,
  pub contact_zeta: f64,
  pub joint_hertz: f64,
  pub joint_zeta: f64,
  pub push_out: f64,
  pub margin: f64,
  pub ignore: HashSet<(usize, usize)>,
  pub contacts: Vec<Contact>,
  prev: Vec<Contact>,
  analytic: Vec<Contact>,
  store: Vec<[f64; 3]>,
  rows: Vec<Row>,
  /// The rows of this substep that are solved all at once
  exact: Vec<usize>,
}

impl Default for World {
  fn default() -> World {
    World::new()
  }
}

impl World {
  pub fn new() -> World {
    World {
      bodies: Vec::new(),
      joints: Vec::new(),
      elements: Vec::new(),
      gravity: v3(0.0, 0.0, -9.81),
      time: 0.0,
      substeps: 8,
      iters: 1,
      contact_hertz: 30.0,
      contact_zeta: 10.0,
      joint_hertz: 60.0,
      joint_zeta: 2.0,
      push_out: 3.0,
      margin: 0.02,
      ignore: HashSet::new(),
      contacts: Vec::new(),
      prev: Vec::new(),
      analytic: Vec::new(),
      store: Vec::new(),
      rows: Vec::new(),
      exact: Vec::new(),
    }
  }

  pub fn add_body(&mut self, b: Body) -> usize {
    self.bodies.push(b);
    self.bodies.len() - 1
  }

  pub fn add_joint(&mut self, j: Joint) -> usize {
    self.joints.push(j);
    self.joints.len() - 1
  }

  pub fn add_element(&mut self, e: Box<dyn Element>) -> usize {
    self.elements.push(e);
    self.elements.len() - 1
  }

  pub fn alloc_slots(&mut self, n: usize) -> usize {
    let base = self.store.len();
    self.store.resize(base + n, [0.0; 3]);
    base
  }

  pub fn ignore_pair(&mut self, a: usize, b: usize) {
    self.ignore.insert((a.min(b), a.max(b)));
  }

  pub fn element<T: 'static>(&mut self, i: usize) -> &mut T {
    self.elements[i]
      .as_any()
      .downcast_mut::<T>()
      .expect("element type")
  }

  fn aabb(b: &Body) -> Vec<(V3, V3)> {
    let big = 1e18;
    b.shapes
      .iter()
      .map(|s| {
        let p = shape_pose(b, s);
        match s.geo {
          Geo::Plane => (v3(-big, -big, -big), v3(big, big, big)),
          Geo::Sphere(r) => (p.p - v3(r, r, r), p.p + v3(r, r, r)),
          Geo::Box(h) => {
            let m = p.q.to_m3();
            let e = v3(
              m.r[0][0].abs() * h.x
                + m.r[0][1].abs() * h.y
                + m.r[0][2].abs() * h.z,
              m.r[1][0].abs() * h.x
                + m.r[1][1].abs() * h.y
                + m.r[1][2].abs() * h.z,
              m.r[2][0].abs() * h.x
                + m.r[2][1].abs() * h.y
                + m.r[2][2].abs() * h.z,
            );
            (p.p - e, p.p + e)
          }
        }
      })
      .collect()
  }

  fn collide(&mut self) {
    std::mem::swap(&mut self.prev, &mut self.contacts);
    self.contacts.clear();
    let mut old: HashMap<u64, Vec<usize>> = HashMap::new();
    for (i, c) in self.prev.iter().enumerate() {
      old.entry(c.key).or_default().push(i);
    }
    let n = self.bodies.len();
    let boxes: Vec<Vec<(V3, V3)>> = self
      .bodies
      .iter()
      .map(|b| if b.active { World::aabb(b) } else { Vec::new() })
      .collect();
    let m = self.margin;
    for i in 0..n {
      if boxes[i].is_empty() {
        continue;
      }
      for j in (i + 1)..n {
        if boxes[j].is_empty() {
          continue;
        }
        let (ba, bb) = (&self.bodies[i], &self.bodies[j]);
        if (ba.inv_m == 0.0 && bb.inv_m == 0.0)
          || (ba.group & bb.mask) == 0
          || (bb.group & ba.mask) == 0
          || self.ignore.contains(&(i, j))
        {
          continue;
        }
        for (si, sa) in ba.shapes.iter().enumerate() {
          let (amin, amax) = boxes[i][si];
          for (sj, sb) in bb.shapes.iter().enumerate() {
            let (bmin, bmax) = boxes[j][sj];
            if amin.x > bmax.x + m
              || bmin.x > amax.x + m
              || amin.y > bmax.y + m
              || bmin.y > amax.y + m
              || amin.z > bmax.z + m
              || bmin.z > amax.z + m
            {
              continue;
            }
            let pa = shape_pose(ba, sa);
            let pb = shape_pose(bb, sb);
            if let Some(mf) = collide(&sa.geo, pa, &sb.geo, pb, m) {
              let key = ((i as u64) << 40)
                | ((j as u64) << 16)
                | ((si as u64) << 8)
                | sj as u64;
              let mu = (sa.mu * sb.mu).sqrt();
              let e = sa.e.max(sb.e);
              for (p_a, p_b) in mf.pts {
                let mut c = Contact::from_points(
                  &self.bodies,
                  i,
                  j,
                  mf.n,
                  p_a,
                  p_b,
                  mu,
                );
                c.e = e;
                c.key = key;
                if let Some(ids) = old.get(&key) {
                  for &k in ids {
                    let o = &self.prev[k];
                    if (o.la - c.la).len2() < 4e-4 {
                      c.acc = o.acc;
                      break;
                    }
                  }
                }
                self.contacts.push(c);
              }
            }
          }
        }
      }
    }
  }

  fn integrate_velocities(&mut self, h: f64) {
    let g = self.gravity;
    for b in self.bodies.iter_mut() {
      if !b.active || b.inv_m == 0.0 {
        b.sforce = V3::ZERO;
        b.storque = V3::ZERO;
        continue;
      }
      let f = b.force + b.sforce;
      b.vel += (g * b.gravity_scale + f * b.inv_m) * h;
      if b.lin_damp > 0.0 {
        b.vel *= 1.0 / (1.0 + h * b.lin_damp);
      }
      b.ang += b.inv_iw.mul_v(b.torque + b.storque) * h;
      // implicit gyroscopic term in the body frame
      let mut wl = b.rot.inv_rot(b.ang);
      let iw = b.spin_momentum(wl);
      let f = wl.cross(iw) * h;
      if f.len2() > 1e-24 {
        let i = if b.skew == V3::ZERO {
          M3::diag(b.inertia)
        } else {
          b.tensor()
        };
        let j = i
          .add(&M3::skew(wl).mul_m(&i).scale(h))
          .sub(&M3::skew(iw).scale(h));
        wl -= j.inverse().mul_v(f);
        b.ang = b.rot.rot(wl);
      }
      if b.ang_damp > 0.0 {
        b.ang *= 1.0 / (1.0 + h * b.ang_damp);
      }
      b.sforce = V3::ZERO;
      b.storque = V3::ZERO;
    }
  }

  fn integrate_positions(&mut self, h: f64) {
    for b in self.bodies.iter_mut() {
      if !b.active || (b.inv_m == 0.0 && !b.kinematic) {
        continue;
      }
      b.pos += b.vel * h;
      b.rot = b.rot.integrate(b.ang, h);
      if b.inv_m > 0.0 {
        b.update_inv_iw();
      }
    }
  }

  fn push_contact(
    c: &Contact,
    owner: fn(u32) -> Owner,
    ci: usize,
    bs: &[Body],
    h: f64,
    out: &mut Vec<Row>,
  ) {
    let (a, b) = (c.a, c.b);
    let ra = bs[a].rot.rot(c.la);
    let rb = bs[b].rot.rot(c.lb);
    let sep = c.n.dot((bs[b].pos + rb) - (bs[a].pos + ra));
    let t1 = c.n.perp();
    let t2 = c.n.cross(t1);
    let nrow = out.len() + 2;
    for (k, t) in [(1usize, t1), (2usize, t2)] {
      let mut r = Row::new(Soft::Hard);
      r.set(0, a, -t, -ra.cross(t));
      r.set(1, b, t, rb.cross(t));
      r.acc = c.acc[k] * h;
      r.fric = nrow;
      r.mu = c.mu;
      r.owner = owner((ci * 3 + k) as u32);
      r.finish(bs);
      out.push(r);
    }
    let mut r = Row::new(Soft::Contact);
    r.set(0, a, -c.n, -ra.cross(c.n));
    r.set(1, b, c.n, rb.cross(c.n));
    r.c = sep;
    r.lo = 0.0;
    r.acc = c.acc[0] * h;
    r.owner = owner((ci * 3) as u32);
    r.finish(bs);
    out.push(r);
  }

  fn build_rows(&mut self, h: f64) {
    self.rows.clear();
    for (ji, j) in self.joints.iter_mut().enumerate() {
      j.build(ji as u32, &self.bodies, h, &mut self.rows);
    }
    for (ci, c) in self.contacts.iter().enumerate() {
      World::push_contact(
        c,
        Owner::Contact,
        ci,
        &self.bodies,
        h,
        &mut self.rows,
      );
    }
    for (ci, c) in self.analytic.iter().enumerate() {
      World::push_contact(
        c,
        Owner::Analytic,
        ci,
        &self.bodies,
        h,
        &mut self.rows,
      );
    }
    self.exact.clear();
    for (i, r) in self.rows.iter().enumerate() {
      if r.exact && r.inv_k != 0.0 {
        self.exact.push(i);
      }
    }
  }

  /// Solve the exact rows all at once. A train of gears has light wheels
  /// between heavy ones, and rows taken one at a time pass a torque along
  /// it only a little each visit: the train would wind up like a soft
  /// shaft. Taken together they are rigid, as teeth in mesh are
  fn solve_exact(&mut self) {
    let n = self.exact.len();
    if n == 0 {
      return;
    }
    let mut m = vec![0.0f64; n * (n + 1)];
    for (p, &ip) in self.exact.iter().enumerate() {
      let rp = &self.rows[ip];
      for (q, &iq) in self.exact.iter().enumerate() {
        let rq = &self.rows[iq];
        let mut k = 0.0;
        for i in 0..3 {
          for j in 0..3 {
            if rp.b[i] == NONE || rp.b[i] != rq.b[j] {
              continue;
            }
            let bd = &self.bodies[rp.b[i]];
            k += bd.inv_m * rp.jl[i].dot(rq.jl[j])
              + rp.ja[i].dot(bd.inv_iw.mul_v(rq.ja[j]));
          }
        }
        m[p * (n + 1) + q] = k;
      }
      m[p * (n + 1) + n] = -rp.cdot(&self.bodies);
    }
    // elimination with partial pivoting
    let w = n + 1;
    for c in 0..n {
      let mut best = c;
      for r in c + 1..n {
        if m[r * w + c].abs() > m[best * w + c].abs() {
          best = r;
        }
      }
      assert!(
        m[best * w + c].abs() > 1.0e-12,
        "the exact rows tie the same bodies twice"
      );
      if best != c {
        for k in 0..w {
          m.swap(c * w + k, best * w + k);
        }
      }
      for r in c + 1..n {
        let f = m[r * w + c] / m[c * w + c];
        if f != 0.0 {
          for k in c..w {
            m[r * w + k] -= f * m[c * w + k];
          }
        }
      }
    }
    let mut x = vec![0.0f64; n];
    for r in (0..n).rev() {
      let mut s = m[r * w + n];
      for k in r + 1..n {
        s -= m[r * w + k] * x[k];
      }
      x[r] = s / m[r * w + r];
    }
    for (p, &ip) in self.exact.iter().enumerate() {
      self.rows[ip].acc += x[p];
      let row = self.rows[ip];
      row.apply(&mut self.bodies, x[p]);
    }
  }

  fn write_back(&mut self, h: f64) {
    let ih = 1.0 / h;
    for r in self.rows.iter() {
      let v = r.acc * ih;
      match r.owner {
        Owner::Joint(j, k) => self.joints[j as usize].imp[k as usize] = v,
        Owner::Contact(x) => {
          self.contacts[(x / 3) as usize].acc[(x % 3) as usize] = v
        }
        Owner::Analytic(x) => {
          self.analytic[(x / 3) as usize].acc[(x % 3) as usize] = v
        }
        Owner::None => {}
      }
    }
    for s in self.store.iter_mut() {
      *s = [0.0; 3];
    }
    for c in self.analytic.iter() {
      if c.slot != NONE {
        self.store[c.slot] = c.acc;
      }
    }
  }

  fn restitution(&mut self, h: f64) {
    for c in self.contacts.iter_mut() {
      if c.e <= 0.0 || c.vn_pre > -1.0 || c.acc[0] <= 0.0 {
        continue;
      }
      let (a, b) = (c.a, c.b);
      let ra = self.bodies[a].rot.rot(c.la);
      let rb = self.bodies[b].rot.rot(c.lb);
      let mut r = Row::new(Soft::Hard);
      r.set(0, a, -c.n, -ra.cross(c.n));
      r.set(1, b, c.n, rb.cross(c.n));
      if !r.finish(&self.bodies) {
        continue;
      }
      let vn = r.cdot(&self.bodies);
      let imp = -r.inv_k * (vn + c.e * c.vn_pre);
      let old = c.acc[0] * h;
      let new = (old + imp).max(0.0);
      let applied = new - old;
      r.apply(&mut self.bodies, applied);
      c.acc[0] = new / h;
    }
  }

  pub fn step(&mut self, dt: f64) {
    let n = self.substeps.max(1);
    let h = dt / n as f64;
    self.collide();
    for c in self.contacts.iter_mut() {
      let (ba, bb) = (&self.bodies[c.a], &self.bodies[c.b]);
      let ra = ba.rot.rot(c.la);
      let rb = bb.rot.rot(c.lb);
      c.vn_pre = c.n.dot(bb.point_vel(rb) - ba.point_vel(ra));
    }
    let rate = 1.0 / h;
    let jh = self.joint_hertz.min(0.25 * rate);
    let ch = self.contact_hertz.min(0.25 * rate);
    let sp = SolveParams {
      h,
      joint: make_soft(jh, self.joint_zeta, h),
      contact: make_soft(ch, self.contact_zeta, h),
      push_out: self.push_out,
    };
    let mut elements = std::mem::take(&mut self.elements);
    for _ in 0..n {
      for e in elements.iter_mut() {
        e.govern(&mut self.bodies, &mut self.joints, h);
      }
      for e in elements.iter_mut() {
        e.pre_substep(&mut self.bodies, h);
      }
      self.integrate_velocities(h);
      self.analytic.clear();
      for e in elements.iter_mut() {
        e.contacts(&self.bodies, &mut self.analytic);
      }
      for c in self.analytic.iter_mut() {
        if c.slot != NONE {
          c.acc = self.store[c.slot];
        }
      }
      self.build_rows(h);
      for r in self.rows.iter() {
        if r.acc != 0.0 {
          r.apply(&mut self.bodies, r.acc);
        }
      }
      for _ in 0..self.iters {
        for i in 0..self.rows.len() {
          if !self.rows[i].exact {
            solve_row(&mut self.rows, i, &mut self.bodies, true, &sp);
          }
        }
        self.solve_exact();
      }
      self.integrate_positions(h);
      for _ in 0..self.iters {
        for i in 0..self.rows.len() {
          if !self.rows[i].exact {
            solve_row(&mut self.rows, i, &mut self.bodies, false, &sp);
          }
        }
        self.solve_exact();
      }
      self.write_back(h);
    }
    self.elements = elements;
    self.restitution(h);
    for b in self.bodies.iter_mut() {
      b.force = V3::ZERO;
      b.torque = V3::ZERO;
    }
    self.time += dt;
  }

  pub fn total_energy(&self) -> f64 {
    let g = -self.gravity.z;
    self
      .bodies
      .iter()
      .filter(|b| b.active && b.inv_m > 0.0)
      .map(|b| b.kinetic_energy() + b.mass * g * b.pos.z)
      .sum()
  }
}
