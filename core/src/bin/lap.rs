//! Let the race driver loose and print what happens
use simcore::sim::*;
use simcore::*;

fn main() {
  let secs: f64 = std::env::args()
    .nth(1)
    .map(|s| s.parse().unwrap())
    .unwrap_or(60.0);
  let use_balls = std::env::args()
    .nth(2)
    .map(|s| s == "balls")
    .unwrap_or(false);
  let seed: u64 = std::env::args()
    .nth(3)
    .map(|s| s.parse().unwrap())
    .unwrap_or(5);
  let mut sim = Sim::new(seed, use_balls);
  println!(
    "track length {:.0} m, samples {}",
    sim.track.length,
    sim.track.n()
  );
  let t0 = std::time::Instant::now();
  let steps = (secs / sim.dt) as usize;
  let mut emax: f64 = 0.0;
  for s in 0..steps {
    sim.step(simcore::car::Controls::default());
    emax = emax.max(sim.driver.cross_track.abs());
    if s % 120 == 0 {
      let st = sim.state;
      println!(
        "t={:5.1} lap {} idx {:4} v {:5.1} tgt {:5.1} rpm {:5.0} g{} ph {:?} e {:5.2} steer {:5.2} xy ({:.0},{:.0}) lod {:?}",
        sim.w.time, sim.driver.lap, sim.driver.idx, st.speed, sim.driver.target_speed,
        st.rpm, st.gear, sim.driver.shifter.phase, sim.driver.cross_track,
        sim.driver.shifter_steer(), st.x, st.y, sim.car.lod
      );
    }
  }
  println!(
    "wall {:?}; max |e| {:.2} m; best lap {:.1}",
    t0.elapsed(),
    emax,
    sim.driver.best_lap
  );
}
