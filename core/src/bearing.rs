//! Deep groove ball bearing built from individual steel balls
//!
//! Every ball is a rigid sphere. Races are bodies whose local Z axis is
//! the bearing axis. The raceway groove is a toroidal tube section, so a
//! ball touches a race when its centre is further than (groove radius
//! minus ball radius) from the groove centre circle.
use std::any::Any;

use crate::body::*;
use crate::math::*;
use crate::world::*;

#[derive(Clone, Copy, Debug)]
pub struct BearingSpec {
  pub bore: f64,
  pub od: f64,
  pub width: f64,
  pub ball_d: f64,
  pub n_balls: usize,
  /// Groove radius over ball diameter, 0.52 is the industry norm
  pub conformity: f64,
  /// Diametral internal clearance
  pub clearance: f64,
  pub mu: f64,
}

impl BearingSpec {
  /// 6208: 40 x 80 x 18 mm, nine 1/2 inch balls, a hub bearing size
  pub fn b6208() -> BearingSpec {
    BearingSpec {
      bore: 0.040,
      od: 0.080,
      width: 0.018,
      ball_d: 0.0127,
      n_balls: 9,
      conformity: 0.52,
      clearance: 0.000030,
      mu: 0.06,
    }
  }
  /// SKF 6204: 20 x 47 x 14 mm, seven 5/16 inch balls
  pub fn b6204() -> BearingSpec {
    BearingSpec {
      bore: 0.020,
      od: 0.047,
      width: 0.014,
      ball_d: 0.0079375,
      n_balls: 7,
      conformity: 0.52,
      clearance: 0.000020,
      mu: 0.06,
    }
  }
  pub fn pitch_r(&self) -> f64 {
    0.25 * (self.bore + self.od)
  }
  pub fn ball_r(&self) -> f64 {
    0.5 * self.ball_d
  }
  pub fn groove_r(&self) -> f64 {
    self.conformity * self.ball_d
  }
  /// Radius of the raceway bottom of the inner race
  pub fn inner_bottom(&self) -> f64 {
    self.pitch_r() - self.ball_r() - 0.25 * self.clearance
  }
  pub fn outer_bottom(&self) -> f64 {
    self.pitch_r() + self.ball_r() + 0.25 * self.clearance
  }
  pub fn ball_mass(&self) -> f64 {
    7850.0 * std::f64::consts::PI / 6.0 * self.ball_d.powi(3)
  }
}

pub struct Bearing {
  pub spec: BearingSpec,
  /// Race bodies, bearing axis is local Z
  pub inner: usize,
  pub outer: usize,
  pub cage: usize,
  /// Axial offset of the groove in each race frame
  pub z_inner: f64,
  pub z_outer: f64,
  pub balls: Vec<usize>,
  pub slot: usize,
  pub enabled: bool,
}

impl Bearing {
  /// Create balls and cage with the given races and add the element.
  /// The bearing centre in world space is c, axis along the race Z.
  pub fn build(
    w: &mut World,
    spec: BearingSpec,
    inner: usize,
    outer: usize,
    z_inner: f64,
    z_outer: f64,
    centre: V3,
    name: &str,
  ) -> usize {
    let rot = w.bodies[inner].rot;
    let axis = rot.rot(V3::Z);
    let pr = spec.pitch_r();
    let mut cage = Body::cylinder_z(
      &format!("{name}.cage"),
      centre,
      pr + 0.003,
      spec.width * 0.6,
      0.012,
    )
    .with_rot(rot);
    cage.group = 0;
    cage.mask = 0;
    let cage = w.add_body(cage);
    let mut balls = Vec::new();
    for i in 0..spec.n_balls {
      let th = std::f64::consts::TAU * i as f64 / spec.n_balls as f64;
      let local = v3(pr * th.cos(), pr * th.sin(), 0.0);
      let mut b =
        Body::new(&format!("{name}.ball{i}"), centre + rot.rot(local))
          .with_rot(rot);
      let m = spec.ball_mass();
      let ii = 0.4 * m * spec.ball_r() * spec.ball_r();
      b.set_mass(m, v3(ii, ii, ii));
      b.group = 0;
      b.mask = 0;
      balls.push(w.add_body(b));
    }
    let _ = axis;
    let slot = w.alloc_slots(spec.n_balls * 4);
    w.add_element(Box::new(Bearing {
      spec,
      inner,
      outer,
      cage,
      z_inner,
      z_outer,
      balls,
      slot,
      enabled: true,
    }))
  }

  /// Contact of ball with a groove of the given race
  fn groove_contact(
    &self,
    bs: &[Body],
    race: usize,
    ball: usize,
    rc: f64,
    z0: f64,
    slot: usize,
    out: &mut Vec<Contact>,
  ) {
    let rb = self.spec.ball_r();
    let rg = self.spec.groove_r();
    let r = &bs[race];
    let c = r.rot.inv_rot(bs[ball].pos - r.pos);
    let rad = (c.x * c.x + c.y * c.y).sqrt();
    if rad < 1e-9 {
      return;
    }
    let pc = v3(c.x / rad * rc, c.y / rad * rc, z0);
    let dv = c - pc;
    let d = dv.len();
    if d < 1e-12 || rg - d - rb > 0.0002 {
      return;
    }
    let dir = r.rot.rot(dv / d);
    let n = -dir;
    let pa = r.pos + r.rot.rot(pc) + dir * rg;
    let pb = bs[ball].pos - n * rb;
    let mut ct =
      Contact::from_points(bs, race, ball, n, pa, pb, self.spec.mu);
    ct.slot = slot;
    out.push(ct);
  }
}

impl Element for Bearing {
  fn contacts(&mut self, bs: &[Body], out: &mut Vec<Contact>) {
    if !self.enabled {
      return;
    }
    let sp = self.spec;
    let rc_in = sp.inner_bottom() + sp.groove_r();
    let rc_out = sp.outer_bottom() - sp.groove_r();
    let rb = sp.ball_r();
    let pocket_half = rb + 0.0004;
    let cage = &bs[self.cage];
    for (i, &ball) in self.balls.iter().enumerate() {
      let s0 = self.slot + i * 4;
      self.groove_contact(
        bs,
        self.inner,
        ball,
        rc_in,
        self.z_inner,
        s0,
        out,
      );
      self.groove_contact(
        bs,
        self.outer,
        ball,
        rc_out,
        self.z_outer,
        s0 + 1,
        out,
      );
      // cage pocket walls
      let th = std::f64::consts::TAU * i as f64 / sp.n_balls as f64;
      let t = cage.rot.rot(v3(-th.sin(), th.cos(), 0.0));
      let cl = bs[ball].pos - cage.pos;
      let s = cl.dot(t);
      let ctr = bs[ball].pos;
      // wall at +s side pushes the ball towards -t
      let gap_p = pocket_half - s - rb;
      if gap_p < 0.0002 {
        let pa = ctr + t * (pocket_half - s);
        let pb = ctr + t * rb;
        let mut c =
          Contact::from_points(bs, self.cage, ball, -t, pa, pb, 0.05);
        c.slot = s0 + 2;
        out.push(c);
      }
      let gap_m = pocket_half + s - rb;
      if gap_m < 0.0002 {
        let pa = ctr - t * (pocket_half + s);
        let pb = ctr - t * rb;
        let mut c =
          Contact::from_points(bs, self.cage, ball, t, pa, pb, 0.05);
        c.slot = s0 + 3;
        out.push(c);
      }
    }
  }

  fn as_any(&mut self) -> &mut dyn Any {
    self
  }
}
