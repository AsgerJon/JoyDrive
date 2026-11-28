//! Joints, springs, dampers, gears, clutches and rack and pinion
use crate::body::*;
use crate::math::*;
use crate::row::*;

#[derive(Clone, Debug)]
pub struct Servo {
  pub target: f64,
  pub k: f64,
  pub c: f64,
  pub max_torque: f64,
}

#[derive(Clone, Debug)]
pub struct Hinge {
  pub la: V3,
  pub lb: V3,
  pub axa: V3,
  pub axb: V3,
  pub pa: V3,
  pub pb: V3,
  /// (target speed, max torque)
  pub motor: Option<(f64, f64)>,
  pub servo: Option<Servo>,
  /// Constant friction torque opposing rotation
  pub drag: f64,
  pub limit: Option<(f64, f64)>,
  /// Unwrapped relative angle of b about the axis, measured from a
  pub angle: f64,
}

#[derive(Clone, Debug)]
pub struct Slider {
  pub la: V3,
  pub lb: V3,
  pub axa: V3,
  pub qrel: Q,
}

#[derive(Clone, Debug)]
pub enum JKind {
  Ball {
    la: V3,
    lb: V3,
  },
  Hinge(Hinge),
  Slider(Slider),
  /// Rigid rod when spring is None, else spring and or damper
  Rod {
    la: V3,
    lb: V3,
    len: f64,
    spring: Option<(f64, f64)>,
  },
  /// ra (wa - wc).axa + rb (wb - wc).axb = 0
  Gear {
    c: usize,
    axa: V3,
    axb: V3,
    ra: f64,
    rb: f64,
  },
  /// Torque limited lock of the spin of a and b about their axes
  Lock {
    c: usize,
    axa: V3,
    axb: V3,
    max_torque: f64,
  },
  /// Rack a along axa, pinion b about axb, reference c
  RackPinion {
    c: usize,
    axa: V3,
    axb: V3,
    ratio: f64,
  },
}

#[derive(Clone, Debug)]
pub struct Joint {
  pub a: usize,
  pub b: usize,
  pub imp: [f64; 8],
  pub kind: JKind,
  pub enabled: bool,
}

fn basis(u: V3) -> (V3, V3) {
  let p = u.perp();
  (p, u.cross(p))
}

impl Joint {
  fn new(a: usize, b: usize, kind: JKind) -> Joint {
    Joint {
      a,
      b,
      imp: [0.0; 8],
      kind,
      enabled: true,
    }
  }

  pub fn ball(bs: &[Body], a: usize, b: usize, p: V3) -> Joint {
    let (la, lb) = (bs[a].local_point(p), bs[b].local_point(p));
    Joint::new(a, b, JKind::Ball { la, lb })
  }

  /// Hinge about a world axis through a world point
  pub fn hinge(bs: &[Body], a: usize, b: usize, p: V3, axis: V3) -> Joint {
    let u = axis.norm();
    let pw = u.perp();
    let h = Hinge {
      la: bs[a].local_point(p),
      lb: bs[b].local_point(p),
      axa: bs[a].rot.inv_rot(u),
      axb: bs[b].rot.inv_rot(u),
      pa: bs[a].rot.inv_rot(pw),
      pb: bs[b].rot.inv_rot(pw),
      motor: None,
      servo: None,
      drag: 0.0,
      limit: None,
      angle: 0.0,
    };
    Joint::new(a, b, JKind::Hinge(h))
  }

  pub fn slider(bs: &[Body], a: usize, b: usize, p: V3, axis: V3) -> Joint {
    let s = Slider {
      la: bs[a].local_point(p),
      lb: bs[b].local_point(p),
      axa: bs[a].rot.inv_rot(axis.norm()),
      qrel: bs[a].rot.conj().mul(bs[b].rot),
    };
    Joint::new(a, b, JKind::Slider(s))
  }

  /// Rigid rod between two world points
  pub fn rod(bs: &[Body], a: usize, b: usize, pa: V3, pb: V3) -> Joint {
    Joint::new(
      a,
      b,
      JKind::Rod {
        la: bs[a].local_point(pa),
        lb: bs[b].local_point(pb),
        len: (pb - pa).len(),
        spring: None,
      },
    )
  }

  /// Spring with damper (k or c may be zero)
  pub fn spring_damper(
    bs: &[Body],
    a: usize,
    b: usize,
    pa: V3,
    pb: V3,
    rest: f64,
    k: f64,
    c: f64,
  ) -> Joint {
    Joint::new(
      a,
      b,
      JKind::Rod {
        la: bs[a].local_point(pa),
        lb: bs[b].local_point(pb),
        len: rest,
        spring: Some((k, c)),
      },
    )
  }

  pub fn spring(
    bs: &[Body],
    a: usize,
    b: usize,
    pa: V3,
    pb: V3,
    rest: f64,
    k: f64,
  ) -> Joint {
    Joint::spring_damper(bs, a, b, pa, pb, rest, k, 0.0)
  }

  pub fn damper(
    bs: &[Body],
    a: usize,
    b: usize,
    pa: V3,
    pb: V3,
    c: f64,
  ) -> Joint {
    Joint::spring_damper(bs, a, b, pa, pb, 0.0, 0.0, c)
  }

  /// Gear mesh: world axes, tooth counts, optional carrier c
  pub fn gear(
    bs: &[Body],
    a: usize,
    b: usize,
    c: usize,
    axis_a: V3,
    axis_b: V3,
    ra: f64,
    rb: f64,
  ) -> Joint {
    Joint::new(
      a,
      b,
      JKind::Gear {
        c,
        axa: bs[a].rot.inv_rot(axis_a.norm()),
        axb: bs[b].rot.inv_rot(axis_b.norm()),
        ra,
        rb,
      },
    )
  }

  /// Friction lock between spin of a and spin of b about world axes
  pub fn lock(
    bs: &[Body],
    a: usize,
    b: usize,
    c: usize,
    axis_a: V3,
    axis_b: V3,
    max_torque: f64,
  ) -> Joint {
    Joint::new(
      a,
      b,
      JKind::Lock {
        c,
        axa: bs[a].rot.inv_rot(axis_a.norm()),
        axb: bs[b].rot.inv_rot(axis_b.norm()),
        max_torque,
      },
    )
  }

  pub fn rack_pinion(
    bs: &[Body],
    rack: usize,
    pinion: usize,
    c: usize,
    rack_axis: V3,
    pinion_axis: V3,
    ratio: f64,
  ) -> Joint {
    Joint::new(
      rack,
      pinion,
      JKind::RackPinion {
        c,
        axa: bs[rack].rot.inv_rot(rack_axis.norm()),
        axb: bs[pinion].rot.inv_rot(pinion_axis.norm()),
        ratio,
      },
    )
  }

  pub fn hinge_mut(&mut self) -> &mut Hinge {
    match &mut self.kind {
      JKind::Hinge(h) => h,
      _ => panic!("not a hinge"),
    }
  }

  pub fn set_lock_torque(&mut self, t: f64) {
    if let JKind::Lock { max_torque, .. } = &mut self.kind {
      *max_torque = t;
    }
  }

  /// Append the rows of this joint
  pub fn build(&mut self, ji: u32, bs: &[Body], h: f64, out: &mut Vec<Row>) {
    if !self.enabled {
      return;
    }
    let (a, b) = (self.a, self.b);
    let imp = self.imp;
    let mk = |k: usize, kind: Soft| -> Row {
      let mut r = Row::new(kind);
      r.acc = imp[k] * h;
      r.owner = Owner::Joint(ji, k as u8);
      r
    };
    let push = |r: Row, out: &mut Vec<Row>| {
      let mut r = r;
      if r.finish(bs) {
        out.push(r);
      }
    };
    match &mut self.kind {
      JKind::Ball { la, lb } => {
        let (ra, rb) = (bs[a].rot.rot(*la), bs[b].rot.rot(*lb));
        let d = (bs[b].pos + rb) - (bs[a].pos + ra);
        for (k, e) in [V3::X, V3::Y, V3::Z].iter().enumerate() {
          let mut r = mk(k, Soft::Joint);
          r.set(0, a, -*e, -ra.cross(*e));
          r.set(1, b, *e, rb.cross(*e));
          r.c = e.dot(d);
          push(r, out);
        }
      }
      JKind::Hinge(hg) => {
        let (qa, qb) = (bs[a].rot, bs[b].rot);
        let (ra, rb) = (qa.rot(hg.la), qb.rot(hg.lb));
        let d = (bs[b].pos + rb) - (bs[a].pos + ra);
        for (k, e) in [V3::X, V3::Y, V3::Z].iter().enumerate() {
          let mut r = mk(k, Soft::Joint);
          r.set(0, a, -*e, -ra.cross(*e));
          r.set(1, b, *e, rb.cross(*e));
          r.c = e.dot(d);
          push(r, out);
        }
        let (ua, ub) = (qa.rot(hg.axa), qb.rot(hg.axb));
        let (p1, p2) = basis(ua);
        for (k, p) in [p1, p2].iter().enumerate() {
          let w = ub.cross(*p);
          let mut r = mk(3 + k, Soft::Joint);
          r.set(0, a, V3::ZERO, -w);
          r.set(1, b, V3::ZERO, w);
          r.c = ub.dot(*p);
          push(r, out);
        }
        // relative angle of b about the axis, unwrapped
        let (pa, pb) = (qa.rot(hg.pa), qb.rot(hg.pb));
        let raw = ua.dot(pa.cross(pb)).atan2(pa.dot(pb));
        hg.angle += wrap_pi(raw - hg.angle);
        let spin = |r: &mut Row| {
          r.set(0, a, V3::ZERO, -ua);
          r.set(1, b, V3::ZERO, ua);
        };
        if let Some(sv) = &hg.servo {
          let mut r = mk(5, Soft::Spring(sv.k, sv.c));
          spin(&mut r);
          r.c = hg.angle - sv.target;
          r.lo = -sv.max_torque * h;
          r.hi = sv.max_torque * h;
          push(r, out);
        } else if let Some((spd, mt)) = hg.motor {
          let mut r = mk(5, Soft::Hard);
          spin(&mut r);
          r.tgt = spd;
          r.lo = -mt * h;
          r.hi = mt * h;
          push(r, out);
        }
        if hg.drag > 0.0 {
          let mut r = mk(6, Soft::Hard);
          spin(&mut r);
          r.lo = -hg.drag * h;
          r.hi = hg.drag * h;
          push(r, out);
        }
        if let Some((lo, hi)) = hg.limit {
          let lower = hg.angle - lo;
          let upper = hi - hg.angle;
          if lower < 0.1 {
            let mut r = mk(7, Soft::Contact);
            spin(&mut r);
            r.c = lower;
            r.lo = 0.0;
            push(r, out);
          } else if upper < 0.1 {
            let mut r = mk(7, Soft::Contact);
            r.set(0, a, V3::ZERO, ua);
            r.set(1, b, V3::ZERO, -ua);
            r.c = upper;
            r.lo = 0.0;
            push(r, out);
          }
        }
      }
      JKind::Slider(s) => {
        let (qa, qb) = (bs[a].rot, bs[b].rot);
        let (ra, rb) = (qa.rot(s.la), qb.rot(s.lb));
        let d = (bs[b].pos + rb) - (bs[a].pos + ra);
        let u = qa.rot(s.axa);
        let (p1, p2) = basis(u);
        for (k, p) in [p1, p2].iter().enumerate() {
          let mut r = mk(k, Soft::Joint);
          r.set(0, a, -*p, -((ra + d).cross(*p)));
          r.set(1, b, *p, rb.cross(*p));
          r.c = p.dot(d);
          push(r, out);
        }
        let mut dq = qb.mul(qa.mul(s.qrel).conj());
        if dq.w < 0.0 {
          dq = Q {
            w: -dq.w,
            x: -dq.x,
            y: -dq.y,
            z: -dq.z,
          };
        }
        let err = v3(dq.x, dq.y, dq.z) * 2.0;
        for (k, e) in [V3::X, V3::Y, V3::Z].iter().enumerate() {
          let mut r = mk(2 + k, Soft::Joint);
          r.set(0, a, V3::ZERO, -*e);
          r.set(1, b, V3::ZERO, *e);
          r.c = err.get(k);
          push(r, out);
        }
      }
      JKind::Rod {
        la,
        lb,
        len,
        spring,
      } => {
        let (ra, rb) = (bs[a].rot.rot(*la), bs[b].rot.rot(*lb));
        let d = (bs[b].pos + rb) - (bs[a].pos + ra);
        let dist = d.len();
        let n = if dist > 1e-9 { d / dist } else { V3::Z };
        let kind = match spring {
          Some((k, c)) => Soft::Spring(*k, *c),
          None => Soft::Joint,
        };
        let mut r = mk(0, kind);
        r.set(0, a, -n, -ra.cross(n));
        r.set(1, b, n, rb.cross(n));
        r.c = dist - *len;
        push(r, out);
      }
      JKind::Gear {
        c,
        axa,
        axb,
        ra,
        rb,
      } => {
        let ua = bs[a].rot.rot(*axa) * *ra;
        let ub = bs[b].rot.rot(*axb) * *rb;
        let mut r = mk(0, Soft::Hard);
        r.set(0, a, V3::ZERO, ua);
        r.set(1, b, V3::ZERO, ub);
        if *c != NONE {
          r.set(2, *c, V3::ZERO, -(ua + ub));
        }
        push(r, out);
      }
      JKind::Lock {
        c,
        axa,
        axb,
        max_torque,
      } => {
        let ua = bs[a].rot.rot(*axa);
        let ub = bs[b].rot.rot(*axb);
        let mut r = mk(0, Soft::Hard);
        r.set(0, a, V3::ZERO, ua);
        r.set(1, b, V3::ZERO, -ub);
        if *c != NONE {
          r.set(2, *c, V3::ZERO, -(ua - ub));
        }
        r.lo = -*max_torque * h;
        r.hi = *max_torque * h;
        push(r, out);
      }
      JKind::RackPinion { c, axa, axb, ratio } => {
        let u = bs[a].rot.rot(*axa);
        let ub = bs[b].rot.rot(*axb);
        let mut r = mk(0, Soft::Hard);
        r.set(0, a, u, V3::ZERO);
        r.set(1, b, V3::ZERO, -ub * *ratio);
        if *c != NONE {
          let rr = bs[a].pos - bs[*c].pos;
          r.set(2, *c, -u, -rr.cross(u) + ub * *ratio);
        }
        push(r, out);
      }
    }
  }
}
