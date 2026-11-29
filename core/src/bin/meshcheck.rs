//! The chassis ground contact passes over parts of the mesh that cannot
//! matter. This compares it with looking at every sample, at many random
//! poses on flat ground, on the track and on its steepest ground near the
//! road, and times the search. It also measures how far the samples fall
//! short of the drawn surface. It holds the contact of the drawn links
//! against a dense search of their surfaces, asks the car's own contact of
//! springs, wishbones, uprights and spinners what it reports as each part
//! dips into the ground, holds the rim contact against what is drawn and
//! strikes a lone wheel to see that the contact adds no energy. Exits non
//! zero on any failure. With the argument "car" only the last four are
//! run.
use simcore::car::*;
use simcore::glb::*;
use simcore::joint::JKind;
use simcore::link_contact::*;
use simcore::mesh_contact::MeshContact;
use simcore::rim_contact::*;
use simcore::scenes::*;
use simcore::terrain::Terrain;
use simcore::tire::*;
use simcore::track::Track;
use simcore::*;
use std::collections::HashMap;
use std::sync::Arc;
use std::time::Instant;

const POSES: usize = 3000;
/// Steepest ground within 30 m of the road, about 70 degrees
const STEEP: (f64, f64) = (1849.3, 1023.8);
/// Largest accepted distance from the drawn surface to the nearest sample
const HOLE_LIMIT: f64 = 0.035;
/// Largest accepted error on flat ground, in any attitude
const FLAT_LIMIT: f64 = 0.0002;
/// Crest radius for the measure of what slips between the samples
const CREST_R: f64 = 5.0;
const CREST_LIMIT: f64 = 0.002;
const LINKS: usize = 1500;
/// Most a link surface may go deeper than its contact sees
const LINK_LIMIT: f64 = 0.002;
/// A surface this close to the ground must be seen at all
const LINK_NEAR: f64 = 0.02;
/// Radius of a drawn coil spring, listed apart from car.rs on purpose
const SPRING_R: f64 = 0.030;
/// Attitudes in which each wishbone and spring is dipped into the ground
const DIPS: usize = 60;
/// How deep it is dipped, and how far above the ground it is then held
const DIP: f64 = 0.005;
const CLEAR: f64 = 0.025;
/// Most the rim circles may stand outside the flat of a drawn side
const RIM_OUTSIDE: f64 = 0.0002;

/// Distance from p to the nearest point in a grid of cells of size c
fn nearest(
  grid: &HashMap<(i64, i64, i64), Vec<V3>>,
  c: f64,
  p: V3,
) -> f64 {
  let key = |v: f64| (v / c).floor() as i64;
  let (i, j, k) = (key(p.x), key(p.y), key(p.z));
  let mut best = f64::MAX;
  for ring in 1..40i64 {
    for a in -ring..=ring {
      for b in -ring..=ring {
        for d in -ring..=ring {
          if let Some(cell) = grid.get(&(i + a, j + b, k + d)) {
            for q in cell {
              best = best.min((*q - p).len());
            }
          }
        }
      }
    }
    // nothing outside these rings can be nearer than ring cells away
    if best <= ring as f64 * c {
      break;
    }
  }
  best
}

/// How far the samples fall short of the drawn triangles: the largest hole
/// between them, the error on flat ground in any attitude, and the most a
/// crest can slip in before it meets a sample
fn shortfall(samples: &[V3], tris: &[[V3; 3]]) -> (f64, f64, f64) {
  let mut rng = Rng(0x5A11);
  let areas: Vec<f64> = tris
    .iter()
    .map(|[a, b, c]| 0.5 * (*b - *a).cross(*c - *a).len())
    .collect();
  let total: f64 = areas.iter().sum();
  // points spread evenly over the drawn surface
  let mut dense = Vec::new();
  for (t, area) in tris.iter().zip(&areas) {
    let want = area / total * 300_000.0;
    let n = want as usize + (rng.uni() < want.fract()) as usize;
    for _ in 0..n {
      let (mut u, mut v) = (rng.uni(), rng.uni());
      if u + v > 1.0 {
        u = 1.0 - u;
        v = 1.0 - v;
      }
      dense.push(t[0] + (t[1] - t[0]) * u + (t[2] - t[0]) * v);
    }
  }
  let c = 0.03;
  let mut grid: HashMap<(i64, i64, i64), Vec<V3>> = HashMap::new();
  for p in samples {
    let key = |v: f64| (v / c).floor() as i64;
    grid
      .entry((key(p.x), key(p.y), key(p.z)))
      .or_default()
      .push(*p);
  }
  let hole = dense
    .iter()
    .map(|p| nearest(&grid, c, *p))
    .fold(0.0, f64::max);
  // flat ground meets the corner that reaches furthest down
  let mut flat = 0.0f64;
  for k in 0..600 {
    let d = if k == 0 {
      -V3::Z
    } else {
      v3(rng.normal(), rng.normal(), rng.normal()).norm()
    };
    let reach = |set: &mut dyn Iterator<Item = V3>| {
      set.map(|p| p.dot(d)).fold(f64::MIN, f64::max)
    };
    let drawn = reach(&mut tris.iter().flatten().copied());
    let met = reach(&mut samples.iter().copied());
    flat = flat.max(drawn - met);
  }
  // crests under the upright car, apex anywhere below it
  let low = |set: &[V3]| -> Vec<V3> {
    set.iter().copied().filter(|p| p.z < 0.02).collect()
  };
  let (low_samples, low_dense) = (low(samples), low(&dense));
  let mut crest = 0.0f64;
  for _ in 0..1500 {
    let (x, y) = (rng.range(-2.0, 2.0), rng.range(-0.4, 0.4));
    let lift = |set: &[V3]| {
      set
        .iter()
        .map(|p| {
          p.z + ((p.x - x).powi(2) + (p.y - y).powi(2)) / (2.0 * CREST_R)
        })
        .fold(f64::MAX, f64::min)
    };
    crest = crest.max(lift(&low_samples) - lift(&low_dense));
  }
  (hole, flat, crest)
}

/// Random links as thick as a coil spring, near the road and on the
/// steepest ground by it. For each half the contact's lowest point is held
/// against the surface looked at every 2 mm along and every 2 degrees
/// around. Returns how many fell short
fn links(track: &Track) -> usize {
  let mut bad = 0;
  for (label, steep) in [("track", false), ("steep ground", true)] {
    let mut w = World::new();
    ground(&mut w, 0.6);
    let a = w.add_body(Body::new("end_a", V3::ZERO));
    let b = w.add_body(Body::new("end_b", V3::ZERO));
    let r = drawn_link(Some((1.0e5, 0.0))).1;
    let element =
      LinkContact::new(&mut w, 0, track.terrain.clone(), vec![], 0.4);
    let g = &track.terrain;
    let mut rng = Rng(0x11E + steep as u64);
    let (mut near, mut missed, mut astray) = (0, 0, 0);
    let (mut short, mut deepest) = (0.0f64, 0.0f64);
    for _ in 0..LINKS {
      let (x, y) = if steep {
        (STEEP.0 + rng.range(-4.0, 4.0), STEEP.1 + rng.range(-4.0, 4.0))
      } else {
        let i = (rng.uni() * track.n() as f64) as usize % track.n();
        let off = rng.range(-30.0, 30.0) * rng.uni();
        (
          track.c[i][0] + track.nrm[i][0] * off,
          track.c[i][1] + track.nrm[i][1] * off,
        )
      };
      let mid = v3(x, y, g.height(x, y) + rng.range(0.0, 0.12));
      let along = v3(rng.normal(), rng.normal(), rng.normal()).norm()
        * rng.range(0.075, 0.30);
      w.bodies[a].pos = mid - along;
      w.bodies[b].pos = mid + along;
      let link = Link {
        a,
        la: V3::ZERO,
        b,
        lb: V3::ZERO,
        r,
      };
      let seen = element.lowest(&w.bodies, &link);
      let axis = along.norm();
      let u = axis.perp();
      let v = axis.cross(u);
      let around: Vec<V3> = (0..180)
        .map(|k| {
          let (s, c) = f64::from(2 * k).to_radians().sin_cos();
          (u * c + v * s) * r
        })
        .collect();
      // a reported point must lie on the drawn surface, in its own half,
      // and its height must be its own
      if let Some(halves) = seen {
        for (half, (gap, p)) in halves.into_iter().enumerate() {
          let from = p - (mid - along);
          let s = from.dot(axis) / (2.0 * along.len());
          let radial = (from - axis * from.dot(axis)).len();
          let lo = 0.5 * half as f64;
          let ok = (radial - r).abs() < 1.0e-9
            && s > lo - 1.0e-9
            && s < lo + 0.5 + 1.0e-9
            && (gap - (p.z - g.height(p.x, p.y))).abs() < 1.0e-9;
          astray += (!ok) as usize;
        }
      }
      let steps = (2.0 * along.len() / 0.002).ceil() as usize;
      for half in 0..2 {
        let mut true_gap = f64::MAX;
        for k in 0..=steps {
          let s = 0.5 * (half as f64 + k as f64 / steps as f64);
          let q = mid - along + along * (2.0 * s);
          for off in &around {
            let p = q + *off;
            true_gap = true_gap.min(p.z - g.height(p.x, p.y));
          }
        }
        if true_gap >= LINK_NEAR {
          continue;
        }
        near += 1;
        deepest = deepest.max(-true_gap);
        match seen {
          Some(halves) => short = short.max(halves[half].0 - true_gap),
          None => missed += 1,
        }
      }
    }
    let ok = near > LINKS / 4
      && missed == 0
      && astray == 0
      && short < LINK_LIMIT;
    println!(
      "{} links, {label:12} {LINKS} links, {near} halves near the ground \
       (down to {:.0} mm below it), not looked at: {missed}, points off \
       the surface: {astray}; the surface goes at most {:.2} mm deeper than \
       the contact sees",
      if ok { "ok " } else { "BAD" },
      1000.0 * deepest,
      1000.0 * short
    );
    bad += (!ok) as usize;
  }
  bad
}

/// Distance from p to the triangle abc
fn to_triangle(p: V3, [a, b, c]: [V3; 3]) -> f64 {
  let n = (b - a).cross(c - a);
  if n.len() > 1.0e-12 {
    let n = n.norm();
    let q = p - n * (p - a).dot(n);
    let inside = [(a, b), (b, c), (c, a)]
      .iter()
      .all(|&(u, v)| (v - u).cross(q - u).dot(n) >= -1.0e-12);
    if inside {
      return (p - q).len();
    }
  }
  [(a, b), (b, c), (c, a)]
    .iter()
    .map(|&(u, v)| {
      let t = (p - u).dot(v - u) / (v - u).dot(v - u).max(1.0e-18);
      (p - (u + (v - u) * t.clamp(0.0, 1.0))).len()
    })
    .fold(f64::MAX, f64::min)
}

/// Lowest height of a spring's drawn surface over flat ground
fn rim_low(bs: &[Body], s: &Link) -> f64 {
  let a = bs[s.a].world_point(s.la);
  let b = bs[s.b].world_point(s.lb);
  let axis = (b - a).norm();
  a.z.min(b.z) - s.r * (1.0 - axis.z * axis.z).max(0.0).sqrt()
}

/// Is a contact one that this spring may report: on its surface, and given
/// to the body at the nearer end
fn on_spring(bs: &[Body], s: &Link, c: &Contact) -> bool {
  let a = bs[s.a].world_point(s.la);
  let b = bs[s.b].world_point(s.lb);
  let p = bs[c.b].world_point(c.lb);
  let axis = (b - a).norm();
  let t = (p - a).dot(axis) / (b - a).len();
  let radial = (p - a - axis * (p - a).dot(axis)).len();
  (radial - s.r).abs() < 1.0e-6
    && (-1.0e-9..=1.0 + 1.0e-9).contains(&t)
    && ((t < 0.5 + 1.0e-9 && c.b == s.a)
      || (t > 0.5 - 1.0e-9 && c.b == s.b))
}

/// The car as built: does it hold contact for the meshes of the front
/// wishbones, the uprights and the spinners on their own bodies and for
/// the four coil springs, and what does that contact report when, in many
/// attitudes, one part dips into flat ground? Every contact must push up
/// out of the ground on a point of the drawn surface and on the right
/// body, the deepest as deep as the surface is; a part held clear must
/// report nothing. Returns the faults
fn car_contacts() -> usize {
  let mut w = World::new();
  ground(&mut w, 0.6);
  let surf: Surface = Arc::new(|_x, _y| 1.0);
  let car =
    Car::build(&mut w, v3(0.0, 0.0, 0.0), 0.0, surf, CarSpec::default());
  let model = Glb::read(CAR_GLB);
  let mut wiring = 0;
  let springs: Vec<Link> = w
    .joints
    .iter()
    .filter_map(|j| match j.kind {
      // coil springs are soft; a rubber bushed rod is far stiffer
      JKind::Rod { la, lb, spring, .. } => {
        matches!(spring, Some((k, _)) if k > 0.0 && k < 2.0e5).then_some(
          Link {
            a: j.a,
            la,
            b: j.b,
            lb,
            r: SPRING_R,
          },
        )
      }
      _ => None,
    })
    .collect();
  let held = w.element::<LinkContact>(car.spring_el).links.clone();
  wiring += (springs.len() != 4 || held.len() != 4) as usize;
  for s in &springs {
    wiring += !held.iter().any(|l| {
      (l.a, l.b, l.r) == (s.a, s.b, s.r) && l.la == s.la && l.lb == s.lb
    }) as usize;
  }
  // body, drawn triangles and the element that should hold them
  let mut arms = Vec::new();
  let mut listed = car.wishbone_els.clone();
  listed.extend(car.upright_els);
  listed.extend(car.spinner_els);
  for (body, name) in [
    (car.arm_lo[FL], "arm_lo_FL"),
    (car.arm_lo[FR], "arm_lo_FR"),
    (car.arm_hi[FL], "arm_hi_FL"),
    (car.arm_hi[FR], "arm_hi_FR"),
    (car.upright[FL], "upright_FL"),
    (car.upright[FR], "upright_FR"),
    (car.upright[RL], "upright_RL"),
    (car.upright[RR], "upright_RR"),
    (car.wheel[FL], "spinner_L"),
    (car.wheel[FR], "spinner_R"),
    (car.wheel[RL], "spinner_L"),
    (car.wheel[RR], "spinner_R"),
  ] {
    let tris = model.mesh_triangles(name);
    let found = listed.clone().into_iter().find(|&e| {
      let el = w.element::<MeshContact>(e);
      el.body == body && el.triangles() == tris.as_slice()
    });
    match found {
      Some(e) => arms.push((body, tris, e)),
      None => wiring += 1,
    }
  }
  wiring += (car.wishbone_els.len() != 4) as usize;
  let mut every = listed.clone();
  every.push(car.spring_el);
  every.push(car.skin_el);
  let home = w.bodies.clone();
  let pivot = home[car.chassis].pos;
  let mut rng = Rng(0xD1B5);
  let (mut poses, mut found, mut wrong, mut shared) = (0, 0, 0, 0);
  for _ in 0..DIPS {
    let turn = rng.quat();
    let mut turned = home.clone();
    for b in turned.iter_mut().skip(1) {
      b.pos = pivot + turn.rot(b.pos - pivot);
      b.rot = turn.mul(b.rot);
    }
    for part in 0..arms.len() + springs.len() {
      for height in [-DIP, CLEAR] {
        let low = if part < arms.len() {
          let (body, tris, _) = &arms[part];
          tris
            .iter()
            .flatten()
            .map(|p| turned[*body].world_point(*p).z)
            .fold(f64::MAX, f64::min)
        } else {
          rim_low(&turned, &springs[part - arms.len()])
        };
        let mut bs = turned.clone();
        for b in bs.iter_mut().skip(1) {
          b.pos.z += height - low;
        }
        // no two contacts of one pose may share a warm starting slot
        let mut slots = std::collections::HashSet::new();
        for &e in &every {
          let mut out = Vec::new();
          w.elements[e].contacts(&bs, &mut out);
          shared += out.iter().filter(|c| !slots.insert(c.slot)).count();
        }
        let el = if part < arms.len() {
          arms[part].2
        } else {
          car.spring_el
        };
        let mut out = Vec::new();
        w.elements[el].contacts(&bs, &mut out);
        let mut deepest = f64::MAX;
        for c in &out {
          let pa = bs[c.a].world_point(c.la);
          let pb = bs[c.b].world_point(c.lb);
          let sep = (pb - pa).dot(c.n);
          let sound = c.a == 0
            && (c.n - V3::Z).len() < 1.0e-9
            && pa.z.abs() < 1.0e-9
            && (pb - pa - c.n * sep).len() < 1.0e-9;
          let (drawn, mine) = if part < arms.len() {
            let (body, tris, _) = &arms[part];
            let on = tris
              .iter()
              .any(|t| to_triangle(c.lb, *t) < 1.0e-4);
            (c.b == *body && on, true)
          } else {
            let s = &springs[part - arms.len()];
            (
              springs.iter().any(|s| on_spring(&bs, s, c)),
              on_spring(&bs, s, c),
            )
          };
          wrong += !(sound && drawn) as usize;
          if mine {
            deepest = deepest.min(sep);
          }
        }
        if height < 0.0 {
          wrong += ((deepest + DIP).abs() > 1.0e-4) as usize;
        } else {
          wrong += (deepest < f64::MAX) as usize;
        }
        poses += 1;
        found += out.len();
      }
    }
  }
  let bad = wiring + wrong + shared;
  println!(
    "{} car contacts   4 springs, 4 wishbones, 4 uprights, 4 spinners, \
     wiring faults {wiring}; {poses} poses, {found} contacts, wrong \
     {wrong}, shared slots {shared}",
    if bad == 0 { "ok " } else { "BAD" }
  );
  bad
}

/// The rim contact of each wheel against what is drawn of its rim and
/// brake disc, read here on their own. In every direction the circles must
/// reach at least as far as the drawn points and hardly further; as the
/// drawn steel dips into flat ground, upright, tipped or lying flat, the
/// force must be that of the stiff spring and push straight up; held clear
/// there must be none; sliding must be opposed, and with one point
/// touching and a fast slide by the full friction of steel. Returns the
/// faults
fn rims() -> usize {
  let mut w = World::new();
  ground(&mut w, 0.6);
  let surf: Surface = Arc::new(|_x, _y| 1.0);
  let car =
    Car::build(&mut w, v3(0.0, 0.0, 0.0), 0.0, surf, CarSpec::default());
  let model = Glb::read(CAR_GLB);
  let home = w.bodies.clone();
  let mut rng = Rng(0x71A5);
  let (mut wiring, mut wrong, mut poses) = (0, 0, 0);
  let (mut inside, mut outside) = (0.0f64, 0.0f64);
  let mut alone = 0;
  for (k, axle, rotor) in [
    (FL, "wheel_front", "rotor_L"),
    (FR, "wheel_front", "rotor_R"),
    (RL, "wheel_rear", "rotor_L"),
    (RR, "wheel_rear", "rotor_R"),
  ] {
    let mut drawn: Vec<V3> = model
      .material_triangles(axle, "rim")
      .into_iter()
      .chain(model.mesh_triangles(rotor))
      .flatten()
      .collect();
    drawn.sort_by(|a, b| a.z.total_cmp(&b.z));
    let el = car.rim_els[k];
    let (on, circles) = {
      let c = w.element::<RimContact>(el);
      (c.body, c.circles.clone())
    };
    wiring += (on != car.wheel[k] || circles.is_empty()) as usize;
    for n in 0..4000 {
      let d = match n {
        0 => V3::Z,
        1 => -V3::Z,
        _ => v3(rng.normal(), rng.normal(), rng.normal()).norm(),
      };
      let seen = drawn.iter().map(|p| p.dot(d)).fold(f64::MIN, f64::max);
      let side = (d.x * d.x + d.y * d.y).sqrt();
      let met = circles
        .iter()
        .map(|(z, r)| z * d.z + r * side)
        .fold(f64::MIN, f64::max);
      inside = inside.max(seen - met);
      outside = outside.max(met - seen);
    }
    for n in 0..DIPS {
      // lying flat on either face first, then any attitude
      let turn = match n {
        0 => Q::from_axis_angle(V3::X, 0.5 * std::f64::consts::PI),
        1 => Q::from_axis_angle(V3::X, -0.5 * std::f64::consts::PI),
        2 => Q::IDENT,
        _ => rng.quat(),
      };
      let mut turned = home.clone();
      let pivot = home[car.chassis].pos;
      for b in turned.iter_mut().skip(1) {
        b.pos = pivot + turn.rot(b.pos - pivot);
        b.rot = turn.mul(b.rot);
      }
      for height in [-DIP, CLEAR] {
        let wheel = &turned[car.wheel[k]];
        let low = drawn
          .iter()
          .map(|p| wheel.world_point(*p).z)
          .fold(f64::MAX, f64::min);
        let mut bs = turned.clone();
        for b in bs.iter_mut().skip(1) {
          b.pos.z += height - low;
          b.vel = V3::ZERO;
          b.ang = V3::ZERO;
          b.sforce = V3::ZERO;
          b.storque = V3::ZERO;
        }
        let me = car.wheel[k];
        w.elements[el].pre_substep(&mut bs, 1.0 / 3840.0);
        let (f, t) = (bs[me].sforce, bs[me].storque);
        let others = bs
          .iter()
          .enumerate()
          .any(|(i, b)| i != me && b.sforce.len() > 0.0);
        wrong += others as usize;
        if height > 0.0 {
          wrong += (f.len() > 0.0 || t.len() > 0.0) as usize;
        } else {
          // one point at the full depth at least, nine at most
          let ok = f.z > RIM_K * (DIP - RIM_OUTSIDE)
            && f.z < RIM_K * (DIP + RIM_OUTSIDE) * 9.0
            && f.x.abs().max(f.y.abs()) < 1.0e-6;
          wrong += !ok as usize;
          // lying flat, the points hold the wheel without turning it over
          if n < 2 {
            wrong += (t.len() > 1.0e-6 * f.len()) as usize;
          }
          // sliding is opposed, by friction no larger than steel's
          let down = {
            let c = w.element::<RimContact>(el);
            c.points(&bs[me]).iter().filter(|t| t.pen > 0.0).count()
          };
          let slide = v3(rng.normal(), rng.normal(), 0.0).norm() * 20.0;
          for b in bs.iter_mut().skip(1) {
            b.vel = slide;
            b.sforce = V3::ZERO;
            b.storque = V3::ZERO;
          }
          w.elements[el].pre_substep(&mut bs, 1.0 / 3840.0);
          let g = bs[me].sforce;
          let along = g.x * slide.x + g.y * slide.y;
          let flat = (g.x * g.x + g.y * g.y).sqrt();
          wrong += !(along < 0.0 && flat <= RIM_MU * g.z + 1.0e-6) as usize;
          if down == 1 {
            alone += 1;
            wrong += (flat < 0.999 * RIM_MU * g.z) as usize;
          }
        }
        poses += 1;
      }
    }
  }
  let covered = inside < 1.0e-6 && outside < RIM_OUTSIDE;
  // two places a few micrometres apart count as one, the widest of them
  let near = hull_circles(&[
    v3(0.10, 0.0, 0.0),
    v3(0.20, 0.0, 0.070_000),
    v3(0.22, 0.0, 0.070_005),
  ]);
  let widest = near.iter().any(|c| c.1 == 0.22);
  let few = alone < DIPS;
  let bad = wiring + wrong + (!covered || !widest || few) as usize;
  println!(
    "{} rim contact    4 wheels, wiring faults {wiring}; drawn rim and disc \
     reach at most {:.3} mm past the circles, the circles {:.3} mm past \
     them; {poses} poses, {alone} with one point down, wrong {wrong}",
    if bad == 0 { "ok " } else { "BAD" },
    1000.0 * inside,
    1000.0 * outside
  );
  bad
}

/// A lone front wheel struck against flat ground with no gravity, at the
/// substep the game uses far from rest. It must never leave with more
/// energy of motion than it came with: a one sided spring that is unstable
/// stays finite, it only throws the wheel off, so this is what shows it.
/// Speeds from 2 to 30 m/s, each met at many instants within a substep
fn rim_energy() -> usize {
  let mut w = World::new();
  ground(&mut w, 0.6);
  let surf: Surface = Arc::new(|_x, _y| 1.0);
  let car =
    Car::build(&mut w, v3(0.0, 0.0, 0.0), 0.0, surf, CarSpec::default());
  let (wheel, circles) = {
    let b = w.bodies[car.wheel[FL]].clone();
    (b, w.element::<RimContact>(car.rim_els[FL]).circles.clone())
  };
  let reach = circles.iter().map(|c| c.0.abs()).fold(0.0, f64::max);
  let dt = 1.0 / 120.0;
  let (mut most, mut strikes, mut buried) = (0.0f64, 0, 0);
  let round = circles.iter().map(|c| c.1).fold(0.0, f64::max);
  let quarter = 0.5 * std::f64::consts::PI;
  // tipped from where it stands as built onto either face, its axle then
  // upright, and last standing as built, its axle level
  for (turn, low) in [
    (Q::from_axis_angle(V3::X, quarter).mul(wheel.rot), reach),
    (Q::from_axis_angle(V3::X, -quarter).mul(wheel.rot), reach),
    (wheel.rot, round),
  ] {
    for speed in [2.0, 5.0, 10.0, 20.0, 30.0] {
      for phase in 0..80 {
        let mut alone = World::new();
        alone.gravity = V3::ZERO;
        alone.substeps = 32;
        let mut b = wheel.clone();
        b.rot = turn;
        let early = speed * dt / 32.0 * f64::from(phase) / 80.0;
        b.pos = v3(0.0, 0.0, low + 0.002 + early);
        b.vel = v3(0.0, 0.0, -speed);
        b.ang = V3::ZERO;
        b.update_inv_iw();
        let started_clear = {
          let mut probe =
            RimContact::new(0, Arc::new(Terrain::flat()), &[V3::ZERO]);
          probe.circles = circles.clone();
          probe.points(&b).iter().all(|t| t.pen < 0.0)
        };
        buried += (!started_clear) as usize;
        let me = alone.add_body(b);
        let mut el =
          RimContact::new(me, Arc::new(Terrain::flat()), &[V3::ZERO]);
        el.circles = circles.clone();
        alone.add_element(Box::new(el));
        let energy = |b: &Body| {
          let spin = b.rot.inv_rot(b.ang);
          0.5 * b.mass * b.vel.len2()
            + 0.5 * spin.mul_el(b.inertia).dot(spin)
        };
        let before = energy(&alone.bodies[me]);
        let mut struck = false;
        for _ in 0..60 {
          alone.step(dt);
          let loaded = alone.element::<RimContact>(0).load > 0.0;
          struck |= loaded || alone.bodies[me].vel.z > -0.99 * speed;
          if struck && !loaded && alone.bodies[me].vel.z >= 0.0 {
            break;
          }
        }
        strikes += struck as usize;
        most = most.max(energy(&alone.bodies[me]) / before);
      }
    }
  }
  let ok = strikes == 3 * 5 * 80 && buried == 0 && most <= 1.0;
  println!(
    "{} rim energy     {strikes} strikes of a lone wheel at 32 substeps, \
     {buried} starting in the ground: it leaves with at most {most:.2} of \
     the energy of motion it had",
    if ok { "ok " } else { "BAD" }
  );
  (!ok) as usize
}

fn main() {
  let mut track = Track::nordschleife();
  track.set_environment(5);
  let mut bad = 0;
  let only_new = std::env::args().nth(1).as_deref() == Some("car");
  for (label, on_track, steep) in [
    ("flat ground", false, false),
    ("track", true, false),
    ("steep ground", true, true),
  ] {
    if only_new {
      break;
    }
    let mut w = World::new();
    ground(&mut w, 0.6);
    let surf: Surface = Arc::new(|_x, _y| 1.0);
    let spec = CarSpec::default();
    let car = if on_track {
      Car::build_on(
        &mut w,
        v3(0.0, 0.0, 0.0),
        0.0,
        surf,
        track.terrain.clone(),
        spec,
      )
    } else {
      Car::build(&mut w, v3(0.0, 0.0, 0.0), 0.0, surf, spec)
    };
    let mut body = w.bodies[car.chassis].clone();
    let skin = w.element::<MeshContact>(car.skin_el);
    let mut rng = Rng(0x51D3_u64 + on_track as u64 + 7 * steep as u64);
    let (mut touching, mut found, mut wrong) = (0, 0, 0);
    let (mut spent, mut slowest) = (0.0f64, 0.0f64);
    for k in 0..POSES {
      // by turns near upright, and in any attitude at all
      body.rot = if k % 2 == 0 {
        Q::from_axis_angle(V3::Z, rng.range(-3.2, 3.2))
          .mul(Q::from_axis_angle(V3::Y, rng.range(-0.3, 0.3)))
          .mul(Q::from_axis_angle(V3::X, rng.range(-0.3, 0.3)))
      } else {
        rng.quat()
      };
      // somewhere over the road, or up to 60 m off it
      let (x, y) = if steep {
        (STEEP.0 + rng.range(-4.0, 4.0), STEEP.1 + rng.range(-4.0, 4.0))
      } else if on_track {
        let i = (rng.uni() * track.n() as f64) as usize % track.n();
        let off = rng.range(-60.0, 60.0) * rng.uni() * rng.uni();
        (
          track.c[i][0] + track.nrm[i][0] * off,
          track.c[i][1] + track.nrm[i][1] * off,
        )
      } else {
        (rng.range(-50.0, 50.0), rng.range(-50.0, 50.0))
      };
      // set the lowest sample a little above or below the ground
      let low = skin
        .points()
        .iter()
        .map(|p| {
          let q = body.rot.rot(*p);
          q.z - skin.terrain.height(x + q.x, y + q.y)
        })
        .fold(f64::MAX, f64::min);
      body.pos = v3(x, y, -low + rng.range(-0.15, 0.05));
      let start = Instant::now();
      let fast = skin.touches(&body);
      let took = start.elapsed().as_secs_f64();
      spent += took;
      slowest = slowest.max(took);
      let full = skin.touches_by_force(&body);
      touching += !full.is_empty() as usize;
      found += full.len();
      wrong += (fast != full) as usize;
    }
    println!(
      "{} {label:12} {POSES} poses, {touching} touching, {found} contacts \
       by force, poses that differ: {wrong}; search mean {:.3} ms, slowest \
       {:.3} ms",
      if wrong == 0 { "ok " } else { "BAD" },
      1000.0 * spent / POSES as f64,
      1000.0 * slowest
    );
    bad += wrong;
    if !on_track {
      let (hole, flat, crest) = shortfall(skin.points(), skin.triangles());
      let ok = hole <= HOLE_LIMIT
        && flat <= FLAT_LIMIT
        && crest <= CREST_LIMIT;
      println!(
        "{} {} samples; largest hole {:.1} mm, flat ground error {:.3} mm, \
         most a {CREST_R} m crest slips in {:.2} mm",
        if ok { "ok " } else { "BAD" },
        skin.points().len(),
        1000.0 * hole,
        1000.0 * flat,
        1000.0 * crest
      );
      bad += (!ok) as usize;
    }
  }
  bad += links(&track);
  bad += car_contacts();
  bad += rims();
  bad += rim_energy();
  println!("--- problems: {bad}");
  if bad > 0 {
    std::process::exit(1);
  }
}
