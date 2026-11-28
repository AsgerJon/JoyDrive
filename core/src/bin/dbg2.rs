use simcore::sim::*;
use simcore::*;
fn main() {
  let mut sim = Sim::new(5, false);
  for s in 0..(13.0 / sim.dt) as usize {
    sim.step(simcore::car::Controls::default());
    let t = sim.w.time;
    if t > 8.0 && s % 6 == 0 {
      let st = sim.state;
      let he = wrap_pi(sim.track.line_head[sim.driver.idx] - st.yaw);
      println!("t={:.2} v {:.1} vy {:.2} yawrate {:.2} he {:.3} e {:.2} cmd {:.2} roadsteer {:.3} rpm {:.0} g{} ph {:?} wr {:.1} slip {:.2}",
        t, st.speed, st.vy, st.yaw_rate, he, sim.driver.cross_track, sim.driver.shifter_steer(), st.road_steer, st.rpm, st.gear, sim.driver.shifter.phase, st.w_rear*0.4, (st.w_rear*0.4 - st.speed)/st.speed.max(3.0));
    }
  }
}
