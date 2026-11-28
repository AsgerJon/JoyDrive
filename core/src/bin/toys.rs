//! Headless check of the toy scenes
use simcore::scenes::*;
use simcore::*;

fn jenga_test() {
  let mut w = World::new();
  w.margin = 0.004;
  w.substeps = 16;
  w.contact_hertz = 200.0;
  let mut rng = Rng(42);
  ground(&mut w, 0.6);
  let ids = jenga(&mut w, 18, &mut rng);
  let top0 = w.bodies[*ids.last().unwrap()].pos;
  let dt = 1.0 / 120.0;
  let t0 = std::time::Instant::now();
  for _ in 0..(5.0 / dt) as usize {
    w.step(dt);
  }
  let top = w.bodies[*ids.last().unwrap()].pos;
  println!(
    "jenga rest 5s: top drift {:.5} m, wall {:?}",
    (top - top0).len(),
    t0.elapsed()
  );
  // wrecking ball
  let mut ball = Body::solid_sphere("wreck", v3(-0.6, 0.0, 0.2), 0.04, 0.6);
  ball.vel = v3(3.0, 0.0, 1.0);
  w.add_body(ball);
  for _ in 0..(4.0 / dt) as usize {
    w.step(dt);
  }
  let mut fallen = 0;
  for &i in &ids {
    if w.bodies[i].pos.z < 0.05 {
      fallen += 1;
    }
  }
  println!(
    "jenga after hit: {} of {} blocks below 5 cm",
    fallen,
    ids.len()
  );
}

fn balls_test() {
  let mut w = World::new();
  w.margin = 0.03;
  w.substeps = 16;
  w.contact_hertz = 120.0;
  let mut rng = Rng(7);
  ground(&mut w, 0.6);
  let ids = balls(&mut w, 30, &mut rng);
  let dt = 1.0 / 120.0;
  let mut maxpen = 0.0f64;
  for s in 0..(10.0 / dt) as usize {
    w.step(dt);
    if s % 120 == 0 {
      let e = w.total_energy();
      println!("t={:.1} energy {:.2} J", w.time, e);
    }
    for &i in &ids {
      maxpen = maxpen.max(-w.bodies[i].pos.z);
    }
  }
  let low = ids.iter().filter(|&&i| w.bodies[i].pos.z < 0.2).count();
  println!("balls settled low: {low}/30, max below floor {maxpen:.4}");
}

fn dice_test(seed: u64) {
  let mut w = World::new();
  w.margin = 0.004;
  w.substeps = 12;
  w.contact_hertz = 200.0;
  let mut rng = Rng(seed);
  ground(&mut w, 0.6);
  let base = v3(0.0, 0.0, 0.25);
  let cup_id = cup(&mut w, base);
  let ids = dice(&mut w, base, 5, &mut rng);
  let dt = 1.0 / 240.0;
  let steps = (5.0 / dt) as usize;
  for _ in 0..steps {
    let (p, q) = cup_pose(w.time, base);
    kinematic_to(&mut w.bodies[cup_id], p, q, dt);
    w.step(dt);
  }
  let mut out = Vec::new();
  for &i in &ids {
    let b = &w.bodies[i];
    // which face is up: the local axis most aligned with world Z
    let axes = [b.rot.rot(V3::X), b.rot.rot(V3::Y), b.rot.rot(V3::Z)];
    let mut best = (0.0f64, 0);
    for (k, a) in axes.iter().enumerate() {
      for (sg, face) in [(1.0, 1), (-1.0, 6)] {
        let _ = face;
        let v = sg * a.z;
        if v > best.0 {
          best = (v, k * 2 + if sg > 0.0 { 1 } else { 2 });
        }
      }
    }
    out.push((best.1, b.pos.z < 0.02, b.pos.x));
  }
  println!("seed {seed}: faces {:?}", out);
}

fn main() {
  let which = std::env::args().nth(1).unwrap_or("all".into());
  if which == "jenga" || which == "all" {
    jenga_test();
  }
  if which == "balls" || which == "all" {
    balls_test();
  }
  if which == "dice" || which == "all" {
    for s in [1u64, 2, 3] {
      dice_test(s);
    }
  }
}

#[allow(dead_code)]
fn unused() {}
