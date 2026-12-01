//! Checks of the new car's drive line (core/src/naked.rs, clutch.rs,
//! gearbox.rs): that the turning parts weigh what the designer's sums say,
//! that a friction face holds and drags as it should, that the clutch's
//! parts free and clamp the disc, that the synchromesh brings a gear to
//! speed in the time its cone's torque gives, that reverse clashes unless
//! the shafts stand still, and that the open differential shares its
//! torque
use std::sync::Arc;

use simcore::car::*;
use simcore::clutch::TorsionDamper;
use simcore::gearbox::{Event, Gearbox};
use simcore::naked::{self, Files};
use simcore::scenes::ground;
use simcore::terrain::Terrain;
use simcore::tire::*;
use simcore::*;

/// Counts the checks that fail
struct Report {
  failed: usize,
}

impl Report {
  fn check(&mut self, name: &str, ok: bool, what: String) {
    let mark = if ok { "ok  " } else { "FAIL" };
    println!("{mark} {name}: {what}");
    if !ok {
      self.failed += 1;
    }
  }
}

fn flat() -> (World, Car) {
  let mut w = World::new();
  ground(&mut w, 0.8);
  w.bodies[0].shapes.clear();
  let surf: Surface = Arc::new(|_, _| 1.0);
  let car = naked::build(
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
  (w, car)
}

const DT: f64 = 1.0 / 120.0;

fn run(w: &mut World, car: &mut Car, ctl: Controls, seconds: f64) {
  for _ in 0..(seconds / DT).round() as usize {
    car.apply(w, ctl, DT);
    w.step(DT);
  }
}

fn gearbox<'a>(w: &'a mut World, car: &Car) -> &'a mut Gearbox {
  w.element::<Gearbox>(car.gearbox.expect("the new car's gearbox"))
}

/// A body's spin about its own axis
fn spin(w: &World, b: usize) -> f64 {
  w.bodies[b].ang.dot(w.bodies[b].rot.rot(V3::Z))
}

/// The gearbox's ratio of a gear, 0 for first: input turns for one of the
/// output
fn ratio(car: &Car, g: usize) -> f64 {
  car.spec.tooth.free[g] / car.spec.tooth.lay[g]
}

/// The turning parts against the designer's own sums
fn inertia_check(r: &mut Report) {
  let files = Files::read();
  let s = naked::shafts(&files);
  let near = |a: f64, b: f64| (a - b).abs() < 0.005 * b.abs();
  let engine = naked::engine_inertia(&files);
  let said = files
    .design(&["engine", "rotating_inertia_at_crank_kg_m2"])
    .num();
  r.check(
    "engine's turning parts",
    near(engine, said),
    format!("{engine:.5} kg m2 at the crank, the designer's sum {said:.5}"),
  );
  let said = files
    .design(&["drivetrain", "propshaft_spin_inertia_kg_m2"])
    .num();
  r.check(
    "propeller shaft",
    near(s.prop.spin, said),
    format!(
      "{:.6} kg m2 about its axis, designer {said:.6}",
      s.prop.spin
    ),
  );
  let shift = naked::shift_mass(&files);
  let said = files.design(&["drivetrain", "shift_mass_kg"]).num();
  r.check(
    "what the hand moves with a sleeve",
    (shift - said).abs() < 0.01 * said,
    format!("rods and lever {shift:.3} kg at the rail, designer {said:.3}"),
  );
  println!(
    "     about their axes, kg m2: crank side {:.4}, clutch disc {:.5}, \
     input shaft {:.5}, output shaft {:.5}, carrier {:.5}, a side gear with \
     its half shaft {:.5}; gears first to fifth {}",
    s.fly.spin,
    s.disc.spin,
    s.input.spin,
    s.output.spin,
    s.carrier.spin,
    s.side[0].spin,
    s.free
      .iter()
      .map(|g| format!("{:.5}", g.spin))
      .collect::<Vec<_>>()
      .join(" ")
  );
}

/// A dry friction face on its own: a wheel on a fixed hub, held by a lock
/// that holds 10 N m and drags with 7
fn friction_check(r: &mut Report) {
  let mut w = World::new();
  w.gravity = V3::ZERO;
  let hub = w.add_body(Body::new("hub", V3::ZERO));
  let wheel = w.add_body(
    Body::new("wheel", V3::ZERO).with_mass(1.0, v3(0.1, 0.1, 0.1)),
  );
  let j = Joint::hinge(&w.bodies, hub, wheel, V3::ZERO, V3::Z);
  w.add_joint(j);
  let mut j = Joint::lock(&w.bodies, hub, wheel, NONE, V3::Z, V3::Z, 0.0);
  j.set_friction(10.0, 7.0);
  w.add_joint(j);
  w.substeps = 32;
  let mut go = |w: &mut World, torque: &dyn Fn(f64) -> f64, seconds: f64| {
    let mut t = 0.0f64;
    while t < seconds {
      w.bodies[wheel].torque = V3::Z * torque(t);
      w.step(DT);
      t += DT;
    }
    w.bodies[wheel].ang.z
  };
  // a torque rising to 9.5 N m: it holds
  let still = go(&mut w, &|t| 9.5 * t, 1.0);
  // on to 12: it lets go at 10, and then only 7 hold it back
  let before = go(&mut w, &|t| 9.5 + 2.5 * t, 1.0);
  let after = go(&mut w, &|_| 12.0, 0.5);
  let rate = (after - before) / 0.5;
  // 6 N m, under the 7 it drags with: it slows by the 1 N m between, and
  // stops; then 9, which a face that has stopped holds, where one that
  // only dragged would not
  let slowed = go(&mut w, &|_| 6.0, 1.0);
  let slowing = (slowed - after) / 1.0;
  let stopped = go(&mut w, &|_| 6.0, 8.0);
  let held = go(&mut w, &|_| 9.0, 1.0);
  r.check(
    "a friction face holds, lets go, drags and holds again",
    still.abs() < 1.0e-9
      && before > 0.5
      && (rate - 50.0).abs() < 1.0
      && (slowing + 10.0).abs() < 0.5
      && stopped.abs() < 1.0e-9
      && held.abs() < 1.0e-9,
    format!(
      "under 9.5 N m it turns {still:.1e} rad/s; let go, 12 N m speeds it \
       {rate:.1} rad/s2 (5 N m on 0.1 kg m2: 50); 6 N m slows it \
       {slowing:.1} rad/s2 to a stop ({stopped:.1e}), and then it holds 9 \
       ({held:.1e})"
    ),
  );
}

/// The disc's torsion damper on its own: two wheels on one axle with the
/// disc's and its hub's side's inertias, joined by the springs, the
/// washers and the stops as the clutch's spec has them
fn damper_check(r: &mut Report) {
  let files = Files::read();
  let td = files.clutch.get("torsion_damper");
  let rate = td.get("rate_N_m_per_rad").num();
  let travel = td.get("travel_rad").num();
  let rub = td.get("hysteresis_N_m").num();
  let s = naked::shafts(&files);
  let (jd, ji) = (s.disc.spin, s.hub.spin + s.prop.spin + s.input.spin);
  let toy = |rub: f64| {
    let mut w = World::new();
    w.gravity = V3::ZERO;
    let ground = w.add_body(Body::new("ground", V3::ZERO));
    let mut on = [0usize; 2];
    for (k, j) in [jd, ji].into_iter().enumerate() {
      on[k] =
        w.add_body(Body::new("wheel", V3::ZERO).with_mass(1.0, v3(j, j, j)));
      let hinge = Joint::hinge(&w.bodies, ground, on[k], V3::ZERO, V3::Z);
      w.add_joint(hinge);
    }
    let [disc, hub] = on;
    let j = Joint::lock(&w.bodies, disc, hub, NONE, V3::Z, V3::Z, rub);
    w.add_joint(j);
    let j = Joint::stops(&w.bodies, disc, hub, V3::Z, travel);
    let stops = w.add_joint(j);
    let springs = TorsionDamper::new(&w.bodies, disc, hub, stops, rate);
    let el = w.add_element(Box::new(springs));
    (w, disc, hub, stops, el)
  };

  // wound up slowly by a torque on the disc against the hub
  let (mut w, disc, hub, stops, el) = toy(rub);
  w.substeps = 32;
  let mut wind = |w: &mut World, from: f64, to: f64| {
    let mut t = 0.0f64;
    while t < 1.5 {
      let torque = from + (to - from) * t.min(1.0);
      w.bodies[disc].torque = V3::Z * torque;
      w.bodies[hub].torque = V3::Z * -torque;
      w.step(DT);
      t += DT;
    }
    w.element::<TorsionDamper>(el).twist
  };
  let at_60 = wind(&mut w, 0.0, 60.0);
  let want_60 = -(60.0 - rub) / rate;
  let at_219 = wind(&mut w, 60.0, 219.0);
  let carried = w.joints[stops].imp[0].max(w.joints[stops].imp[1]);
  let left = 219.0 - rate * travel;
  r.check(
    "the damper's springs and stops",
    (at_60 - want_60).abs() < 0.02 * want_60.abs()
      && (at_219.abs() - travel).abs() < 2.0e-4
      && (carried - left).abs() < rub + 0.5,
    format!(
      "60 N m winds the hub {:.2} deg against the disc (springs less \
       washers give {:.2}); 219 N m brings it to the stop at {:.2} deg, \
       which carries {carried:.1} N m (the springs hold {:.1}, so \
       {left:.1} is left, give or take the washers' {rub:.1})",
      at_60.abs().to_degrees(),
      want_60.abs().to_degrees(),
      at_219.abs().to_degrees(),
      rate * travel
    ),
  );

  // let go from a twist, without and with the washers. Each world step
  // here is one substep of the car's, so every swing is seen
  let h = DT / 32.0;
  let ring = |rub: f64| {
    let (mut w, disc, hub, _, el) = toy(rub);
    w.substeps = 1;
    let inertia = jd * ji / (jd + ji);
    let omega = (rate / inertia).sqrt();
    let swing = 5.0f64.to_radians() * omega;
    w.bodies[disc].ang = V3::Z * (-swing * ji / (jd + ji));
    w.bodies[hub].ang = V3::Z * (swing * jd / (jd + ji));
    let (mut peaks, mut crossings) = (Vec::new(), 0usize);
    let (mut last_twist, mut last_speed) = (0.0f64, swing);
    for _ in 0..(1.0 / h) as usize {
      w.step(h);
      let twist = w.element::<TorsionDamper>(el).twist;
      let speed = (w.bodies[hub].ang - w.bodies[disc].ang).z;
      if speed * last_speed <= 0.0 && last_speed != 0.0 {
        peaks.push(twist.abs());
      }
      if twist * last_twist < 0.0 {
        crossings += 1;
      }
      last_twist = twist;
      last_speed = speed;
    }
    let speed = (w.bodies[hub].ang - w.bodies[disc].ang).z;
    (peaks, crossings, omega, last_twist, speed)
  };
  let (peaks, crossings, omega, _, _) = ring(0.0);
  let (first, last) = (peaks[0], peaks[peaks.len() - 1]);
  let hertz = 0.5 * crossings as f64;
  let want_hz = omega / std::f64::consts::TAU;
  r.check(
    "the damper's springs keep their energy",
    peaks.len() > 100
      && (last / first - 1.0).abs() < 0.005
      && (hertz - want_hz).abs() < 0.01 * want_hz,
    format!(
      "let go without the washers, the hub swings {:.3} deg at first and \
       {:.3} deg after {} swings; {hertz:.1} swings a second, the springs \
       and inertias give {want_hz:.1}",
      first.to_degrees(),
      last.to_degrees(),
      peaks.len()
    ),
  );
  let (peaks, _, _, rest, speed) = ring(rub);
  let step = 2.0 * rub / rate;
  let even = peaks.len() >= 4
    && (0..3).all(|k| (peaks[k] - peaks[k + 1] - step).abs() < 0.1 * step);
  r.check(
    "the damper's washers",
    even && rest.abs() <= rub / rate * 1.02 && speed.abs() < 1.0e-9,
    format!(
      "with the washers each swing is smaller by {:.3} {:.3} {:.3} deg \
       (twice their {rub:.2} N m over the springs' rate: {:.3}); it comes \
       to rest after {} swings, {:.3} deg off the middle",
      (peaks[0] - peaks[1]).to_degrees(),
      (peaks[1] - peaks[2]).to_degrees(),
      (peaks[2] - peaks[3]).to_degrees(),
      step.to_degrees(),
      peaks.len(),
      rest.abs().to_degrees()
    ),
  );
}

/// The clutch's parts at work with the car standing in neutral
fn clutch_check(r: &mut Report) {
  let (mut w, mut car) = flat();
  let rest = Controls::default();
  run(&mut w, &mut car, rest, 1.0);
  {
    let c = car.clutch.as_ref().expect("the new car's clutch");
    let (hold, drag) = c.law.capacity(c.clamp);
    r.check(
      "clutch with the pedal up",
      c.pedal_angle == 0.0 && (c.clamp - c.law.clamp_home).abs() < 1.0e-9,
      format!(
        "the springs clamp the disc with {:.0} N: it holds {hold:.0} N m \
         and drags with {drag:.0}",
        c.clamp
      ),
    );
  }
  for u in [0.25, 0.5, 1.0] {
    run(&mut w, &mut car, Controls { clutch: u, ..rest }, 1.0);
    let c = car.clutch.as_ref().unwrap();
    let s = c.pedal.piston(c.pedal_angle);
    let out = c.line.master_area * s;
    let kept = c.law.slave_travel(c.slave) * c.law.slave_area
      + c.line.compliance * c.pressure;
    println!(
      "     pedal control {u:.2}: foot {:.0} N, pad travel {:.1} mm ({:.1} \
       deg), line {:.2} MPa, slave {:.0} N and {:.1} mm, clamp {:.0} N, \
       plate lifted {:.2} mm; the disc holds {:.0} N m",
      u * c.foot_most,
      1000.0 * c.pedal.travel(c.pedal_angle),
      c.pedal_angle.to_degrees(),
      c.pressure / 1.0e6,
      c.slave,
      1000.0 * c.slave_travel(),
      c.clamp,
      1000.0 * c.lift(),
      c.law.capacity(c.clamp).0
    );
    r.check(
      &format!("clutch fluid kept, control {u:.2}"),
      c.pressure > 0.0 && (out - kept).abs() < 0.005 * kept,
      format!(
        "the master cylinder gave {:.3} cm3, slave and line hold {:.3}",
        1.0e6 * out,
        1.0e6 * kept
      ),
    );
  }
  {
    let c = car.clutch.as_ref().unwrap();
    let stop =
      c.law.fork * (c.law.free_play + c.law.lever * c.law.lift_most);
    r.check(
      "clutch free with the pedal down",
      c.clamp == 0.0
        && (c.slave_travel() - stop).abs() < 1.0e-6
        && c.pedal_angle < c.pedal_end(),
      format!(
        "the slave is on its stop at {:.1} mm, the pedal at {:.1} deg of \
         the {:.1} it could go; the foot must push {:.0} N to free the \
         disc, {:.2} of its {:.0} N",
        1000.0 * c.slave_travel(),
        c.pedal_angle.to_degrees(),
        c.pedal_end().to_degrees(),
        c.foot_to_free(),
        c.foot_to_free() / c.foot_most,
        c.foot_most
      ),
    );
  }
  // the foot's work, pressing slowly: into the master cylinder's spring,
  // the line's give and the clutch's springs, or taken by the damping
  run(&mut w, &mut car, rest, 1.0);
  let read = |car: &Car| {
    let c = car.clutch.as_ref().unwrap();
    let s = c.pedal.piston(c.pedal_angle);
    let back = c.pressure * c.line.master_area
      + c.line.spring_force
      + c.line.spring_rate * s;
    (
      c.pedal.travel(c.pedal_angle),
      s,
      back,
      c.foot_most,
      c.damped,
    )
  };
  let first = read(&car);
  let mut was = first;
  let (mut by_foot, mut into) = (0.0, 0.0);
  for step in 0..360 {
    let u = (step + 1) as f64 / 360.0;
    car.apply(&mut w, Controls { clutch: u, ..rest }, DT);
    w.step(DT);
    let now = read(&car);
    by_foot += u * now.3 * (now.0 - was.0);
    into += 0.5 * (now.2 + was.2) * (now.1 - was.1);
    was = now;
  }
  let damped = was.4 - first.4;
  let c = car.clutch.as_ref().unwrap();
  let lift = c.lift();
  let springs =
    c.law.clamp_home * lift + 0.5 * c.law.spring_rate * lift * lift;
  let give = 0.5 * c.line.compliance * c.pressure * c.pressure;
  let s = c.pedal.piston(c.pedal_angle);
  let spring = c.line.spring_force * s + 0.5 * c.line.spring_rate * s * s;
  r.check(
    "the clutch foot's work is all accounted for",
    (by_foot - into - damped).abs() < 0.03 * by_foot
      && (into - springs - give - spring).abs() < 0.03 * into,
    format!(
      "foot {by_foot:.2} J; into the master cylinder {into:.2} J, taken by \
       the damping {damped:.2}; the clutch's springs hold {springs:.2}, the \
       line's give {give:.2}, the cylinder's spring {spring:.2}"
    ),
  );
  run(&mut w, &mut car, rest, 1.0);
  let c = car.clutch.as_ref().unwrap();
  r.check(
    "clutch lets in again",
    c.pedal_angle < 0.003 && (c.clamp - c.law.clamp_home).abs() < 1.0e-9,
    format!(
      "pedal {:.2} deg, clamp {:.0} N",
      c.pedal_angle.to_degrees(),
      c.clamp
    ),
  );
}

/// The events of the gearbox that came since seen
fn news(w: &mut World, car: &Car, seen: &mut usize) -> Vec<(f64, Event)> {
  let g = gearbox(w, car);
  let out = g.events[*seen..].to_vec();
  *seen = g.events.len();
  out
}

/// Through the gears from a standing start: each change by the hand on
/// the lever, each gear brought to speed by its cone
fn gear_check(r: &mut Report) {
  let files = Files::read();
  let shafts = naked::shafts(&files);
  let (mut w, mut car) = flat();
  let hold = Controls {
    clutch: 1.0,
    brake: 1.0,
    ..Controls::default()
  };
  run(&mut w, &mut car, hold, 2.0);
  // the input shaft's train as the cone feels it at the input: the disc,
  // the shafts, and every free gear through its teeth
  let mut train = shafts.disc.spin
    + shafts.hub.spin
    + shafts.prop.spin
    + shafts.input.spin;
  for g in 0..5 {
    train += shafts.free[g].spin / ratio(&car, g).powi(2);
  }
  let (cone, pitch, free, bearing, own) = {
    let g = gearbox(&mut w, &car);
    (
      g.hand_force * g.syn.cone_k,
      g.syn.pitch,
      g.syn.phi_free,
      g.bearing_drag,
      g.free_drag,
    )
  };
  println!(
    "     the hand's {:.0} N at the knob is {:.0} N at the rail; the cone \
     then passes {cone:.1} N m; the input's train is {train:.5} kg m2",
    naked::assumed::DRIVER_SHIFT,
    gearbox(&mut w, &car).hand_force
  );
  let mut driver = simcore::driver::Driver::new(7, car.spec.clone());
  let mut seen = gearbox(&mut w, &car).events.len();
  let (mut t, mut at_ring) = (0.0, None);
  let mut down_at = None;
  let mut slip_before = [0.0; 5];
  let mut changes = Vec::new();
  let mut in_gear_ok = true;
  let (damper, _) = car.damper.expect("the new car has a damper");
  let (mut most_twist, mut on_stop, mut was_on) = (0.0f64, 0, false);
  while t < 22.0 {
    let st = car.state(&mut w);
    let go = Controls {
      throttle: 1.0,
      ..Controls::default()
    };
    let c = driver.assist(&st, go, DT);
    if c.clutch > 0.99 && down_at.is_none() && st.gear != 0 && t > 3.0 {
      down_at = Some(t);
    }
    for g in 0..5 {
      slip_before[g] = spin(&w, car.free[g]) - spin(&w, car.main);
    }
    car.apply(&mut w, c, DT);
    w.step(DT);
    t += DT;
    let (twist, stops_j) = {
      let d = w.element::<TorsionDamper>(damper);
      (d.twist, d.stops_j)
    };
    most_twist = most_twist.max(twist.abs());
    let on = w.joints[stops_j].imp[0].max(w.joints[stops_j].imp[1]) > 0.0;
    if on && !was_on {
      on_stop += 1;
    }
    was_on = on;
    for (at, e) in news(&mut w, &car, &mut seen) {
      match e {
        Event::Ring(g) => at_ring = Some((at, slip_before[g])),
        Event::Synced(g) => {
          if let Some((from, slip)) = at_ring.take() {
            // the cone slows the train; the input's bearings and the
            // gear's own drag on the shaft help
            let k = ratio(&car, g);
            let torque = cone + own + bearing * k;
            let reckoned = train * k * k * slip.abs() / torque;
            changes.push((g, at - from, reckoned, slip));
          }
        }
        Event::Engaged(g) => {
          let phi = gearbox(&mut w, &car).phi[g];
          in_gear_ok &= phi.abs() <= free + 0.02 * pitch;
        }
        _ => {}
      }
    }
    if st.gear != 0 && c.clutch < 0.01 {
      if let Some(from) = down_at.take() {
        println!(
          "     into gear {} at {:.0} km/h: {:.2} s from the clutch down to \
           the clutch up again",
          st.gear,
          st.speed * 3.6,
          t - from
        );
      }
    }
  }
  let st = car.state(&mut w);
  let mut all = true;
  for (g, took, reckoned, slip) in &changes {
    // sampled once a control step, so a short one is known only roughly
    let ok = (took - reckoned).abs() < 0.08 * reckoned + 1.5 * DT;
    all &= ok;
    println!(
      "     gear {}'s cone took {:.3} s to end a slip of {:.0} rad/s; its \
       torque on the train gives {:.3} s",
      g + 1,
      took,
      slip.abs(),
      reckoned
    );
  }
  r.check(
    "synchromesh",
    all && changes.len() >= 3,
    format!(
      "{} gears brought to speed by their cones in the time the cone's \
       torque gives",
      changes.len()
    ),
  );
  r.check(
    "dogs go in facing gaps",
    in_gear_ok,
    format!(
      "each gear's dogs were within {:.1} deg of a gap's middle when its \
       sleeve went home",
      free.to_degrees()
    ),
  );
  r.check(
    "through the gears",
    st.gear >= 4 && st.speed * 3.6 > 125.0,
    format!("{:.0} km/h in gear {} after 22 s", st.speed * 3.6, st.gear),
  );
  let travel = files.clutch.get("torsion_damper").get("travel_rad").num();
  r.check(
    "the disc's damper through the gears",
    most_twist < travel + 0.1f64.to_radians() && most_twist > 0.5 * travel,
    format!(
      "the hub turned {:.2} deg against the disc at most, of the {:.1} \
       its stops allow; it came onto a stop {on_stop} times",
      most_twist.to_degrees(),
      travel.to_degrees()
    ),
  );
  // the open differential shares its torque: the two half shafts carry
  // the same
  let half: Vec<f64> = (0..2)
    .map(|k| {
      let j = w
        .joints
        .iter()
        .find(|j| j.a == car.side[k] && j.b == car.wheel[2 + k])
        .expect("a half shaft");
      j.imp[0]
    })
    .collect();
  r.check(
    "open differential",
    half[0].abs() > 20.0 && (half[0] - half[1]).abs() < 0.01 * half[0].abs(),
    format!(
      "pulling in gear {}, the half shafts carry {:.1} and {:.1} N m",
      st.gear, half[0], half[1]
    ),
  );
}

/// Reverse: with no synchromesh it clashes while a shaft turns, and goes
/// in with the car and the input shaft at rest
fn reverse_check(r: &mut Report) {
  let (mut w, mut car) = flat();
  let idle = Controls {
    clutch: 1.0,
    brake: 1.0,
    ..Controls::default()
  };
  run(&mut w, &mut car, idle, 2.0);
  let mut seen = gearbox(&mut w, &car).events.len();
  let turning = spin(&w, car.lay);
  // from rest, the input shaft still turning after the clutch went down
  run(&mut w, &mut car, Controls { gear: -1, ..idle }, 2.0);
  let events = news(&mut w, &car, &mut seen);
  let clashes = events
    .iter()
    .filter(|(_, e)| *e == Event::ReverseClash)
    .count();
  let tapped = events.iter().any(|(_, e)| *e == Event::Ring(0));
  let st = car.state(&mut w);
  r.check(
    "reverse from rest",
    st.gear == -1 && clashes == 0 && tapped,
    format!(
      "the input shaft was turning {turning:.0} rad/s; the hand slowed it \
       on first's cone ({tapped}), then the idler went in ({} clashes)",
      clashes
    ),
  );
  // back away: the clutch let up slowly with a little throttle
  let mut t = 0.0f64;
  while t < 4.0 {
    let ctl = Controls {
      gear: -1,
      clutch: (0.62 - 0.12 * t).max(0.0f64),
      throttle: 0.15,
      ..Controls::default()
    };
    car.apply(&mut w, ctl, DT);
    w.step(DT);
    t += DT;
  }
  let st = car.state(&mut w);
  let overall = car.spec.overall(5);
  let reckoned =
    -(st.rpm * std::f64::consts::TAU / 60.0) / overall * car.spec.r_rear;
  r.check(
    "backing away",
    st.speed < -1.0 && (st.speed - reckoned).abs() < 0.05 * reckoned.abs(),
    format!(
      "{:.1} km/h at {:.0} rpm; the reverse train and final drive give \
       {:.1}",
      st.speed * 3.6,
      st.rpm,
      reckoned * 3.6
    ),
  );
  // rolling forward in neutral, go for reverse: the teeth must clash
  let (mut w, mut car) = flat();
  run(&mut w, &mut car, idle, 2.0);
  let mut driver = simcore::driver::Driver::new(7, car.spec.clone());
  let mut t = 0.0f64;
  while t < 5.0 {
    let st = car.state(&mut w);
    let go = Controls {
      throttle: 1.0,
      ..Controls::default()
    };
    let c = driver.assist(&st, go, DT);
    car.apply(&mut w, c, DT);
    w.step(DT);
    t += DT;
  }
  let rolling = Controls {
    clutch: 1.0,
    ..Controls::default()
  };
  run(&mut w, &mut car, rolling, 1.0);
  let mut seen = gearbox(&mut w, &car).events.len();
  let speed = car.state(&mut w).speed;
  run(
    &mut w,
    &mut car,
    Controls {
      gear: -1,
      ..rolling
    },
    1.5,
  );
  let clashes = news(&mut w, &car, &mut seen)
    .iter()
    .filter(|(_, e)| *e == Event::ReverseClash)
    .count();
  let st = car.state(&mut w);
  r.check(
    "reverse while rolling",
    st.gear == 0 && clashes > 100,
    format!(
      "at {:.0} km/h the idler's teeth clash and it stays out (gear {})",
      speed * 3.6,
      st.gear
    ),
  );
}

/// The engine's torque is felt by the frame: revved in neutral, the car
/// rocks against the crank, its left side rising as the crank speeds up
/// clockwise seen from the front
fn reaction_check(r: &mut Report) {
  let (mut w, mut car) = flat();
  let rest = Controls::default();
  run(&mut w, &mut car, rest, 3.0);
  let chassis = car.chassis;
  let lean = |w: &World| w.bodies[chassis].rot.rot(V3::Y).z;
  let before = lean(&w);
  let (mut most, mut torque, mut n) = (0.0f64, 0.0, 0.0);
  let mut t = 0.0f64;
  while t < 0.4 {
    car.apply(
      &mut w,
      Controls {
        throttle: 1.0,
        ..rest
      },
      DT,
    );
    w.step(DT);
    t += DT;
    most = most.max(lean(&w) - before);
    torque += w.element::<Engine>(car.engine_el).torque;
    n += 1.0;
  }
  let torque = torque / n;
  // what the springs, bar and tyres give for that torque, from the roll
  // check's stiffness on springs and bar alone
  let files = Files::read();
  let at = |keys: &[&str]| files.design(keys).num();
  let stiff = at(&["roll", "springs_front_N_m_per_rad"])
    + at(&["roll", "springs_rear_N_m_per_rad"])
    + at(&["roll", "front_anti_roll_bar", "roll_stiffness_N_m_per_rad"]);
  let reckoned = torque / stiff;
  r.check(
    "the frame feels the engine's torque",
    most > 0.5 * reckoned && most < 3.0 * reckoned,
    format!(
      "revved in neutral with {torque:.0} N m, the left side rises {:.2} \
       deg at most; the roll stiffness alone gives {:.2}",
      most.to_degrees(),
      reckoned.to_degrees()
    ),
  );
}

fn main() {
  let mut r = Report { failed: 0 };
  inertia_check(&mut r);
  friction_check(&mut r);
  damper_check(&mut r);
  clutch_check(&mut r);
  gear_check(&mut r);
  reverse_check(&mut r);
  reaction_check(&mut r);
  println!("{} checks failed", r.failed);
  std::process::exit(if r.failed == 0 { 0 } else { 1 });
}
