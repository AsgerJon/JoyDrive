//! Print steering and lateral error at 10 Hz to look for oscillation
use simcore::sim::*;

fn main() {
  let secs: f64 = std::env::args()
    .nth(1)
    .map(|s| s.parse().unwrap())
    .unwrap_or(30.0);
  let mut sim = Sim::new(5, false);
  let steps = (secs / sim.dt) as usize;
  let mut last = 0.0;
  for s in 0..steps {
    sim.step(simcore::car::Controls::default());
    if s % 12 == 0 && sim.w.time > 12.0 {
      let st = sim.state;
      println!(
        "{:5.1} v {:5.1} e {:+5.2} cmd {:+5.3} dcmd {:+5.3} yawrate {:+6.3} roll {:+5.3}",
        sim.w.time, st.speed, sim.driver.cross_track,
        sim.driver.shifter_steer(), sim.driver.shifter_steer() - last,
        st.yaw_rate, sim.w.bodies[sim.car.chassis].rot.rot(simcore::math::V3::Y).z
      );
      last = sim.driver.shifter_steer();
    }
  }
}
