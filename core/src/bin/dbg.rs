use simcore::scenes::*;
use simcore::*;
fn main() {
  let args: Vec<String> = std::env::args().collect();
  let levels: usize = args[1].parse().unwrap();
  let sub: usize = args[2].parse().unwrap();
  let hz: f64 = args[3].parse().unwrap();
  let mut w = World::new();
  w.margin = 0.004;
  w.substeps = sub;
  w.contact_hertz = hz;
  let mut rng = Rng(42);
  ground(&mut w, 0.6);
  let ids = jenga(&mut w, levels, &mut rng);
  let top0 = w.bodies[*ids.last().unwrap()].pos;
  let dt = 1.0 / 120.0;
  for s in 0..(3.0 / dt) as usize {
    w.step(dt);
    if s % 60 == 0 {
      let t = w.bodies[*ids.last().unwrap()].pos;
      println!(
        "t={:.2} top dz {:.5} dxy {:.5}",
        w.time,
        t.z - top0.z,
        ((t.x - top0.x).powi(2) + (t.y - top0.y).powi(2)).sqrt()
      );
    }
  }
}
