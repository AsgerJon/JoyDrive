//! One 6204 bearing: speed ratio, deflection and stability
use simcore::bearing::*;
use simcore::*;

fn main() {
  let sub: usize = std::env::args()
    .nth(1)
    .map(|s| s.parse().unwrap())
    .unwrap_or(100);
  let load: f64 = std::env::args()
    .nth(2)
    .map(|s| s.parse().unwrap())
    .unwrap_or(1000.0);
  let mut w = World::new();
  let rot = Q::from_axis_angle(V3::Y, std::f64::consts::FRAC_PI_2);
  let c = v3(0.0, 0.0, 0.5);
  let spec = BearingSpec::b6204();
  let inner = w.add_body(
    Body::cylinder_z("inner", c, 0.014, 0.014, 0.08).with_rot(rot),
  );
  w.bodies[inner].set_mass(10.0, v3(0.05, 0.05, 1.0));
  let outer = w.add_body(Body::new("outer", c).with_rot(rot));
  Bearing::build(&mut w, spec, inner, outer, 0.0, 0.0, c, "b");
  w.contact_hertz = 1.0e5;
  w.contact_zeta = std::env::args()
    .nth(3)
    .map(|s| s.parse().unwrap())
    .unwrap_or(10.0);
  w.substeps = sub;
  w.bodies[inner].ang = v3(100.0, 0.0, 0.0);
  let dt = 0.002;
  let t0 = std::time::Instant::now();
  let mut worst = 0.0f64;
  for s in 0..500 {
    w.bodies[inner].force = v3(0.0, 0.0, -load);
    w.step(dt);
    worst = worst.max(w.bodies[inner].pos.z - 0.5);
    if s % 50 == 49 {
      let wi = w.bodies[inner].ang.x;
      let wc = w.bodies[inner + 2].ang.x;
      let a = w.bodies[inner].ang;
      println!(
        "   inner ang ({:.1},{:.1},{:.1}) ball0 spin {:.0}",
        a.x,
        a.y,
        a.z,
        w.bodies[inner + 3].ang.len()
      );
      let off = w.bodies[inner].pos - c;
      println!(
        "t={:.2} inner {:.2} rad/s cage {:.2} ratio {:.4} off z {:.1} um y {:.1} um",
        w.time, wi, wc, wc / wi, off.z * 1e6, off.y * 1e6
      );
    }
  }
  println!(
    "wall {:?} (sim 0.5 s), max up-excursion {:.1} um",
    t0.elapsed(),
    worst * 1e6
  );
  let (ri, ro) = (spec.inner_bottom(), spec.outer_bottom());
  println!("ideal cage ratio {:.4}", ri / (ri + ro));
}
