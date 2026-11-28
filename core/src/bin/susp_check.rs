//! Sanity checks on suspension connectivity: anchor gaps, spring ends,
//! tie rods, floating bodies. Run: susp_check [seconds to drive first]
use simcore::joint::JKind;
use simcore::math::*;
use simcore::sim::*;

fn seg_dist(p: V3, a: V3, b: V3) -> f64 {
  let ab = b - a;
  let t = ((p - a).dot(ab) / ab.dot(ab).max(1e-12)).clamp(0.0, 1.0);
  (p - (a + ab * t)).len()
}

fn main() {
  let secs: f64 = std::env::args()
    .nth(1)
    .map(|s| s.parse().unwrap())
    .unwrap_or(0.0);
  let mut sim = Sim::new(5, false);
  for _ in 0..(secs / sim.dt) as usize {
    sim.step(simcore::car::Controls::default());
  }
  let w = &sim.w;
  let name = |i: usize| w.bodies[i].name.clone();
  let polys = &sim.car.arm_pts;
  // distance from a world point on body i to that body's drawn outline
  let outline = |i: usize, p: V3| -> Option<f64> {
    // the chassis outline holds shock towers only, not the whole shell
    if w.bodies[i].name == "chassis" {
      return None;
    }
    let l = w.bodies[i].local_point(p);
    polys
      .iter()
      .filter(|(b, _, _)| *b == i)
      .map(|(_, _, pts)| {
        pts
          .windows(2)
          .map(|s| seg_dist(l, s[0], s[1]))
          .fold(f64::MAX, f64::min)
      })
      .fold(None, |acc: Option<f64>, d| {
        Some(acc.map_or(d, |a| a.min(d)))
      })
  };
  let mut touched = vec![0usize; w.bodies.len()];
  let mut bad = 0;
  println!("t = {:.1} s", w.time);
  for (k, j) in w.joints.iter().enumerate() {
    touched[j.a] += 1;
    touched[j.b] += 1;
    let (a, b) = (&w.bodies[j.a], &w.bodies[j.b]);
    match &j.kind {
      JKind::Ball { la, lb } => {
        let (pa, pb) = (a.world_point(*la), b.world_point(*lb));
        let gap = (pa - pb).len() * 1000.0;
        let oa = outline(j.a, pa).map(|d| d * 1000.0);
        let ob = outline(j.b, pb).map(|d| d * 1000.0);
        let flag = gap > 3.0
          || oa.map_or(false, |d| d > 12.0)
          || ob.map_or(false, |d| d > 12.0);
        if flag {
          bad += 1;
        }
        println!(
          "{} ball  {:>12} - {:<12} gap {:5.2} mm  off outline {:?} {:?}",
          if flag { "BAD" } else { "ok " },
          a.name,
          b.name,
          gap,
          oa.map(|d| d.round()),
          ob.map(|d| d.round())
        );
      }
      JKind::Hinge(h) => {
        let gap = (a.world_point(h.la) - b.world_point(h.lb)).len() * 1000.0;
        let flag = gap > 3.0;
        if flag {
          bad += 1;
        }
        println!(
          "{} hinge {:>12} - {:<12} gap {:5.2} mm",
          if flag { "BAD" } else { "ok " },
          a.name,
          b.name,
          gap
        );
      }
      JKind::Rod {
        la,
        lb,
        len,
        spring,
      } => {
        let (pa, pb) = (a.world_point(*la), b.world_point(*lb));
        let d = (pa - pb).len();
        let ty = match spring {
          Some((k, _)) if *k > 0.0 => "spring",
          Some(_) => "damper",
          None => "rod",
        };
        let oa = outline(j.a, pa).map(|d| d * 1000.0);
        let ob = outline(j.b, pb).map(|d| d * 1000.0);
        let err = (d - len) * 1000.0;
        let flag = (ty == "rod" && err.abs() > 3.0)
          || (ty != "rod" && (d - len).abs() > 0.08)
          || oa.map_or(false, |d| d > 12.0)
          || ob.map_or(false, |d| d > 12.0);
        if flag {
          bad += 1;
        }
        println!(
          "{} {:6} {:>12} - {:<12} len {:.3} rest {:.3} ({:+.0} mm)  off outline {:?} {:?}",
          if flag { "BAD" } else { "ok " }, ty, a.name, b.name, d, len,
          err, oa.map(|d| d.round()), ob.map(|d| d.round())
        );
      }
      _ => {}
    }
    let _ = k;
  }
  println!("--- bodies with no joint at all:");
  for (i, t) in touched.iter().enumerate() {
    if *t == 0 && i != 0 && w.bodies[i].active {
      println!("  {} ({})", i, name(i));
    }
  }
  println!("--- problems: {bad}");
}
