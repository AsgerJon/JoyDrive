//! Standing start: clutch, gearbox, differential, tires
use simcore::car::*;
use simcore::scenes::*;
use simcore::tire::*;
use simcore::*;
use std::sync::Arc;

fn main() {
  let mut w = World::new();
  ground(&mut w, 0.6);
  let surf: Surface = Arc::new(|_x, _y| 1.0);
  let spec = CarSpec::default();
  let mut car =
    Car::build(&mut w, v3(0.0, 0.0, 0.0), 0.0, surf, spec.clone());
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
  ctl.gear = 1;
  let mut gear = 1;
  for s in 0..(14.0 / dt) as usize {
    let t = s as f64 * dt;
    ctl.throttle = if t < 0.3 { 0.0 } else { 1.0 };
    ctl.clutch = if t < 0.5 {
      1.0
    } else {
      (1.0 - (t - 0.5) / 1.2).max(0.0)
    };
    let rpm = car.rpm(&mut w);
    if rpm > 7600.0 && gear < 5 && t > 2.0 {
      gear += 1;
    }
    ctl.gear = gear;
    car.apply(&mut w, ctl, dt);
    w.step(dt);
    if s % 60 == 59 {
      let wl = w.bodies[car.wheel[RL]].ang.y;
      let wr = w.bodies[car.wheel[RR]].ang.y;
      let wf = w.bodies[car.wheel[FL]].ang.y;
      let sx = w.element::<Tire>(car.tire_el[RL]).slip_x;
      let ch = &w.bodies[car.chassis];
      if std::env::var("DBGW").is_ok() {
        let u = &w.bodies[car.upright[RL]];
        let c = &w.bodies[car.chassis];
        let wc = &w.bodies[car.wheel[RL]];
        let lp = c.local_point(wc.pos);
        let ax = c.rot.inv_rot(u.rot.rot(V3::Y));
        eprintln!("  RL wheel in chassis ({:.3},{:.3},{:.3}) uprightY ({:.3},{:.3},{:.3})", lp.x, lp.y, lp.z, ax.x, ax.y, ax.z);
      }
      println!(
        "t={:.1} g{} rpm {:.0} v {:.1} m/s ({:.0} km/h) wRL {:.1} wRR {:.1} wFL {:.1} slipRL {:.3} z {:.3} pitch? {:.3}",
        w.time, car.engaged, rpm, ch.vel.x, ch.vel.x * 3.6, wl, wr, wf, sx, ch.pos.z, ch.rot.rot(V3::X).z
      );
    }
  }
}
