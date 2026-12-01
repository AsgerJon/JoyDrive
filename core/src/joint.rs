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
  /// Torque limited lock of the spin of a and b about their axes. With a
  /// kinetic limit it is a dry friction face: it holds up to max_torque,
  /// and once it has let go it drags with the kinetic limit until the two
  /// turn together again
  Lock {
    c: usize,
    axa: V3,
    axb: V3,
    max_torque: f64,
    kinetic: Option<f64>,
    slipping: bool,
    /// The limit the last substep was solved with
    bound: f64,
  },
  /// Open differential: a is the carrier, b and c the side gears, and
  /// 2 wa.axa = wb.axb + wc.axc. The sides share its torque equally
  Differential {
    c: usize,
    axa: V3,
    axb: V3,
    axc: V3,
  },
  /// Stops to the turn of b against a about one axis: b may turn `travel`
  /// either way from where the two were joined, and there a stop meets it.
  /// A stop pushes and does not pull, and what arrives at it moving loses
  /// that speed
  Stops {
    axa: V3,
    axb: V3,
    travel: f64,
    rest: Q,
  },
  /// Rack a along axa, pinion b about axb, reference c
  RackPinion {
    c: usize,
    axa: V3,
    axb: V3,
    ratio: f64,
  },
}

/// What makes a spring and damper joint a real coil over unit: its coil can
/// push but not pull, as it leaves its seat past its free length, and a
/// rubber stops the unit at each end of its travel. The joint's own damping
/// is that of the unit shortening
#[derive(Clone, Copy, Debug)]
pub struct Coil {
  /// Damping as the unit lengthens
  pub rebound: f64,
  /// Shortest and longest the unit gets before a stop meets it
  pub shortest: f64,
  pub longest: f64,
  /// Stiffness and damping of either stop
  pub stop_k: f64,
  pub stop_c: f64,
}

#[derive(Clone, Debug)]
pub struct Joint {
  pub a: usize,
  pub b: usize,
  pub imp: [f64; 8],
  pub kind: JKind,
  pub enabled: bool,
  /// Only for a Rod with a spring
  pub coil: Option<Coil>,
  /// Its rows are solved all at once with the world's other exact rows:
  /// for gears in mesh, and for a Lock only while its limit is RIGID
  pub exact: bool,
}

/// The torque limit of a Lock that is to hold whatever comes, as dogs in
/// mesh do
pub const RIGID: f64 = 1.0e7;

/// How far b has turned against a about b's own axis `axb`, rad, from
/// where their turns differed by `rest`
pub fn twist(bs: &[Body], a: usize, b: usize, rest: Q, axb: V3) -> f64 {
  let on = rest.conj().mul(bs[a].rot.conj().mul(bs[b].rot));
  let along = v3(on.x, on.y, on.z).dot(axb);
  // the short way round
  if on.w < 0.0 {
    2.0 * (-along).atan2(-on.w)
  } else {
    2.0 * along.atan2(on.w)
  }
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
      coil: None,
      exact: false,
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
        kinetic: None,
        slipping: false,
        bound: max_torque,
      },
    )
  }

  /// An open differential: the carrier a turns as the mean of the side
  /// gears b and c, all about one world axis
  pub fn differential(
    bs: &[Body],
    carrier: usize,
    left: usize,
    right: usize,
    axis: V3,
  ) -> Joint {
    let u = axis.norm();
    Joint::new(
      carrier,
      left,
      JKind::Differential {
        c: right,
        axa: bs[carrier].rot.inv_rot(u),
        axb: bs[left].rot.inv_rot(u),
        axc: bs[right].rot.inv_rot(u),
      },
    )
  }

  /// Stops to the turn of b against a about a world axis, `travel` rad
  /// either way from where they stand now
  pub fn stops(
    bs: &[Body],
    a: usize,
    b: usize,
    axis: V3,
    travel: f64,
  ) -> Joint {
    let u = axis.norm();
    Joint::new(
      a,
      b,
      JKind::Stops {
        axa: bs[a].rot.inv_rot(u),
        axb: bs[b].rot.inv_rot(u),
        travel,
        rest: bs[a].rot.conj().mul(bs[b].rot),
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

  /// Make a Lock a dry friction face: what it holds, and what it drags
  /// with while it slips
  pub fn set_friction(&mut self, hold: f64, drag: f64) {
    match &mut self.kind {
      JKind::Lock {
        max_torque,
        kinetic,
        ..
      } => {
        *max_torque = hold;
        *kinetic = Some(drag);
      }
      _ => panic!("not a lock"),
    }
  }

  /// Whether a Lock held in the last substep: it carried less than its
  /// limit, so the two turned together
  pub fn lock_holds(&self) -> bool {
    match &self.kind {
      JKind::Lock { bound, .. } => {
        *bound > 0.0 && self.imp[0].abs() < *bound * (1.0 - 1.0e-9)
      }
      _ => panic!("not a lock"),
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
    let all = self.exact;
    let push = |r: Row, out: &mut Vec<Row>| {
      let mut r = r;
      // a row with limits is never one of the exact ones
      r.exact = all && r.lo == f64::NEG_INFINITY && r.hi == f64::INFINITY;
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
          Some((k, c)) => match self.coil {
            Some(coil) => {
              // a coil off its seat pushes no more; the damper still works
              let k = if dist > *len { 0.0 } else { *k };
              let apart = (bs[b].point_vel(rb) - bs[a].point_vel(ra)).dot(n);
              Soft::Spring(k, if apart > 0.0 { coil.rebound } else { *c })
            }
            None => Soft::Spring(*k, *c),
          },
          None => Soft::Joint,
        };
        let mut r = mk(0, kind);
        r.set(0, a, -n, -ra.cross(n));
        r.set(1, b, n, rb.cross(n));
        r.c = dist - *len;
        push(r, out);
        if let Some(coil) = self.coil {
          // each stop pushes one way only: out when the unit is too short,
          // in when it is too long
          let ends = [
            (1, 1.0, dist - coil.shortest),
            (2, -1.0, coil.longest - dist),
          ];
          for (k, way, room) in ends {
            if room < 0.0 {
              let mut r = mk(k, Soft::Spring(coil.stop_k, coil.stop_c));
              let m = n * way;
              r.set(0, a, -m, -ra.cross(m));
              r.set(1, b, m, rb.cross(m));
              r.c = room;
              r.lo = 0.0;
              push(r, out);
            }
          }
        }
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
        kinetic,
        slipping,
        bound,
      } => {
        // a friction face lets go when it has had to carry all it can
        // hold, and holds again once it carries less than it drags with
        let carried = imp[0].abs();
        if let Some(drag) = *kinetic {
          if *slipping {
            if carried < *bound * (1.0 - 1.0e-9) {
              *slipping = false;
            }
          } else if *bound > 0.0 && carried >= *bound * (1.0 - 1.0e-12) {
            *slipping = true;
          }
          *bound = if *slipping { drag } else { *max_torque };
        } else {
          *bound = *max_torque;
        }
        let ua = bs[a].rot.rot(*axa);
        let ub = bs[b].rot.rot(*axb);
        let mut r = mk(0, Soft::Hard);
        r.set(0, a, V3::ZERO, ua);
        r.set(1, b, V3::ZERO, -ub);
        if *c != NONE {
          r.set(2, *c, V3::ZERO, -(ua - ub));
        }
        if *bound < RIGID {
          r.lo = -*bound * h;
          r.hi = *bound * h;
        }
        push(r, out);
      }
      JKind::Differential { c, axa, axb, axc } => {
        let ua = bs[a].rot.rot(*axa);
        let ub = bs[b].rot.rot(*axb);
        let uc = bs[*c].rot.rot(*axc);
        let mut r = mk(0, Soft::Hard);
        r.set(0, a, V3::ZERO, ua * 2.0);
        r.set(1, b, V3::ZERO, -ub);
        r.set(2, *c, V3::ZERO, -uc);
        push(r, out);
      }
      JKind::Stops {
        axa,
        axb,
        travel,
        rest,
      } => {
        let ua = bs[a].rot.rot(*axa);
        let ub = bs[b].rot.rot(*axb);
        let turned = twist(bs, a, b, *rest, *axb);
        for (k, way) in [(0usize, 1.0), (1, -1.0)] {
          // how far b is from this stop. It may close that much in the
          // substep and no more; past the stop, by rounding, it is
          // brought back a fifth of the way each substep
          let gap = *travel - way * turned;
          let mut r = mk(k, Soft::Hard);
          r.set(0, a, V3::ZERO, ua * way);
          r.set(1, b, V3::ZERO, -ub * way);
          r.tgt = if gap > 0.0 { -gap / h } else { -0.2 * gap / h };
          if imp[k] < 0.0 {
            // it pulled in the last substep, which a stop cannot: let go
            r.acc = 0.0;
            r.lo = 0.0;
          } else if gap <= 0.0 {
            // on the stop it is one of the rows solved all at once, so
            // that a light part between heavy ones is held as rigidly
            // as teeth in mesh. Should that solve make it pull, the next
            // substep lets it go
            r.exact = true;
          } else {
            r.lo = 0.0;
          }
          if r.finish(bs) {
            out.push(r);
          }
        }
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
