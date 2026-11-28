//! Reverse gear: the car must back up with the clutch released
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
  ctl.clutch = 1.0;
  ctl.brake = 1.0;
  for _ in 0..120 {
    car.apply(&mut w, ctl, dt);
    w.step(dt);
  }
  ctl.brake = 0.0;
  ctl.gear = -1;
  for s in 0..(8.0 / dt) as usize {
    let t = s as f64 * dt;
    ctl.throttle = if t < 0.3 { 0.0 } else { 0.6 };
    ctl.clutch = if t < 0.5 { 1.0 } else { (1.0 - (t - 0.5) / 1.5).max(0.0) };
    car.apply(&mut w, ctl, dt);
    w.step(dt);
    if s % 120 == 119 {
      let rpm = car.rpm(&mut w);
      println!(
        "t={:.1} gear {} rpm {:.0} v {:+.2} m/s",
        w.time,
        car.engaged,
        rpm,
        car.speed(&w)
      );
    }
  }
}
