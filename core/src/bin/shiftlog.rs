//! A timeline of the new car's standing start and gear changes: what the
//! driver asks, what the clutch and the gearbox do
use std::sync::Arc;

use simcore::car::*;
use simcore::gearbox::Gearbox;
use simcore::naked;
use simcore::scenes::ground;
use simcore::terrain::Terrain;
use simcore::tire::*;
use simcore::*;

const DT: f64 = 1.0 / 120.0;

fn main() {
  let mut w = World::new();
  ground(&mut w, 0.8);
  w.bodies[0].shapes.clear();
  let surf: Surface = Arc::new(|_, _| 1.0);
  let mut car = naked::build(
    &mut w,
    V3::ZERO,
    0.0,
    surf,
    Arc::new(Terrain::flat()),
    naked::spec(),
  );
  w.substeps = 32;
  w.contact_hertz = 60.0;
  w.contact_zeta = 10.0;
  w.joint_hertz = 1000.0;
  w.joint_zeta = 2.0;
  let hold = Controls {
    clutch: 1.0,
    brake: 1.0,
    ..Controls::default()
  };
  for _ in 0..240 {
    car.apply(&mut w, hold, DT);
    w.step(DT);
  }
  let mut driver = simcore::driver::Driver::new(7, car.spec.clone());
  let seconds: f64 = std::env::args()
    .nth(1)
    .map_or(14.0, |s| s.parse().expect("seconds"));
  let mut t = 0.0;
  let mut seen = 0;
  let mut last = (0, 0.0f64, -1);
  let mut step = 0;
  while t < seconds {
    let st = car.state(&mut w);
    let go = Controls {
      throttle: 1.0,
      ..Controls::default()
    };
    let c = driver.assist(&st, go, DT);
    car.apply(&mut w, c, DT);
    w.step(DT);
    t += DT;
    step += 1;
    let el = car.gearbox.expect("the new car");
    let g = w.element::<Gearbox>(el);
    let events: Vec<String> = g.events[seen..]
      .iter()
      .map(|(at, e)| format!("{:.4} {e:?}", at - 2.0))
      .collect();
    seen = g.events.len();
    let hand = format!("{:?}", g.hand);
    let now = (c.gear, (c.clutch * 10.0).round(), st.gear);
    if now != last || !events.is_empty() || step % 60 == 0 {
      let clutch = car.clutch.as_ref().unwrap();
      println!(
        "{t:6.3} s {:5.0} rpm {:6.1} km/h want {} in {} clutch {:.2} \
         (clamp {:4.0} N) thr {:.2} slip {:6.1} {hand} {}",
        st.rpm,
        st.speed * 3.6,
        c.gear,
        st.gear,
        c.clutch,
        clutch.clamp,
        c.throttle,
        st.clutch_slip,
        events.join(", ")
      );
    }
    last = now;
  }
}
