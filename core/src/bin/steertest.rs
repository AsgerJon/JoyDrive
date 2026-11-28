//! Steering wheel angle against road wheel angle at standstill
use simcore::car::*;
use simcore::scenes::*;
use simcore::tire::*;
use simcore::*;
use std::sync::Arc;

fn main() {
  let mut w = World::new();
  ground(&mut w, 0.6);
  let surf: Surface = Arc::new(|_x, _y| 1.0);
  let mut car =
    Car::build(&mut w, v3(0.0, 0.0, 0.0), 0.0, surf, CarSpec::default());
  car.set_lod(&mut w, Lod::Hinge);
  w.substeps = 32;
  w.contact_hertz = 60.0;
  w.joint_hertz = 1000.0;
  w.joint_zeta = 2.0;
  let dt = 1.0 / 120.0;
  let mut ctl = Controls::default();
  ctl.brake = 1.0;
  ctl.clutch = 1.0;
  for s in 0..(8.0 / dt) as usize {
    let t = s as f64 * dt;
    ctl.steer = if t < 1.0 { 0.0 } else if t < 4.0 { 0.5 } else { -1.0 };
    car.apply(&mut w, ctl, dt);
    w.step(dt);
    if s % 60 == 59 {
      let ch = &w.bodies[car.chassis];
      let sb = &w.bodies[car.steer_body];
      let r = ch.rot.inv_rot(sb.rot.rot(V3::X));
      println!(
        "t={:.1} cmd {:+.2} pinion angle {:+.3} rad  road wheel {:+.3} rad",
        w.time,
        ctl.steer,
        r.y.atan2(r.x),
        car.steer_angle(&w)
      );
    }
  }
}
