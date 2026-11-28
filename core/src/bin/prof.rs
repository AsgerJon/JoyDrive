use simcore::track::Track;

fn main() {
  let t = Track::nordschleife();
  let a: usize = std::env::args().nth(1).unwrap().parse().unwrap();
  let b: usize = std::env::args().nth(2).unwrap().parse().unwrap();
  let st: usize = std::env::args()
    .nth(3)
    .map(|s| s.parse().unwrap())
    .unwrap_or(10);
  for i in (a..b).step_by(st) {
    let (x, y) = (t.c[i][0], t.c[i][1]);
    let th = t.terrain.height(x, y);
    let thl = t
      .terrain
      .height(x + t.nrm[i][0] * 4.0, y + t.nrm[i][1] * 4.0);
    let n = t.terrain.normal(x, y);
    println!(
      "{i:5} z {:8.2} terr {:8.2} left4 {:8.2} nz {:.3} v {:5.1} k {:+.4}",
      t.z[i], th, thl, n.z, t.vprof[i], t.line_kappa[i]
    );
  }
}
