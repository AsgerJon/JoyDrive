//! Bring up the car: settle, launch and watch the numbers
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
  let mode = std::env::args().nth(1).unwrap_or("hinge".into());
  if mode == "hinge" {
    car.set_lod(&mut w, Lod::Hinge);
    w.substeps = 32;
    w.contact_hertz = 60.0;
  } else {
    w.substeps = 333;
    w.contact_hertz = 1.0e5;
    w.contact_zeta = 30.0;
  }
  w.joint_hertz = 1000.0;
  w.joint_zeta = 2.0;
  let dt = 1.0 / 120.0;
  let t0 = std::time::Instant::now();
  let mut ctl = Controls::default();
  ctl.clutch = 1.0;
  ctl.brake = 1.0;
  for s in 0..(2.0 / dt) as usize {
    car.apply(&mut w, ctl, dt);
    w.step(dt);
    if s % 30 == 29 {
      let fz: Vec<f64> = (0..4)
        .map(|k| w.element::<Tire>(car.tire_el[k]).fz)
        .collect();
      let ch = &w.bodies[car.chassis];
      println!(
        "t={:.2} chassis z {:.3} v {:.3} fz {:?}",
        w.time,
        ch.pos.z,
        ch.vel.len(),
        fz.iter().map(|x| x.round()).collect::<Vec<_>>()
      );
    }
  }
  println!("wall {:?}", t0.elapsed());
}
