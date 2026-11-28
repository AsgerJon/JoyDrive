//! Spring and damper check against the analytic oscillator
use simcore::*;

fn run(k: f64, c: f64) -> (f64, f64) {
  let mut w = World::new();
  w.gravity = V3::ZERO;
  w.substeps = 8;
  let wall = w.add_body(Body::new("wall", V3::ZERO));
  let m =
    w.add_body(Body::solid_sphere("mass", v3(1.2, 0.0, 0.0), 0.05, 1.0));
  // keep the mass on the x axis with a slider
  let sl = Joint::slider(&w.bodies, wall, m, V3::ZERO, V3::X);
  w.add_joint(sl);
  let sp = Joint::spring_damper(
    &w.bodies,
    wall,
    m,
    V3::ZERO,
    v3(1.2, 0.0, 0.0),
    1.0,
    k,
    c,
  );
  w.add_joint(sp);
  let dt = 1.0 / 240.0;
  let mut last = w.bodies[m].pos.x - 1.0;
  let mut crossings: Vec<f64> = Vec::new();
  let mut peak = 0.0f64;
  for _ in 0..(6.0 / dt) as usize {
    w.step(dt);
    let x = w.bodies[m].pos.x - 1.0;
    if last > 0.0 && x <= 0.0 {
      crossings.push(w.time);
    }
    if crossings.len() == 2 {
      peak = peak.max(x.abs());
    }
    last = x;
  }
  let period = if crossings.len() >= 2 {
    crossings[1] - crossings[0]
  } else {
    f64::NAN
  };
  (period, w.bodies[m].pos.x - 1.0)
}

fn main() {
  let (p, x) = run(100.0, 0.0);
  println!("k=100 c=0  period {:.4} s (ideal 0.6283) x_end {:.4}", p, x);
  let (p, x) = run(100.0, 2.0);
  let wd = (100.0f64 - 1.0).sqrt();
  println!(
    "k=100 c=2  period {:.4} s (ideal {:.4}) x_end {:.5}",
    p,
    std::f64::consts::TAU / wd,
    x
  );
  let (_, x) = run(100.0, 40.0);
  println!("k=100 c=40 (overdamped) x_end {:.5}", x);
}
