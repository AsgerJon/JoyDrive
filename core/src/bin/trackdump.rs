//! The Nordschleife's centre line exactly as the physics lays it out, for
//! data/tarmac.py: on each line the distance along the lap, then x and y,
//! the unit normal to the left, and the road's height. First line: lap
//! length and road width.
use simcore::track::Track;

fn main() {
  let t = Track::nordschleife();
  println!("{},{}", t.length, t.width);
  for (i, c) in t.c.iter().enumerate() {
    let n = t.nrm[i];
    println!(
      "{:.3},{:.4},{:.4},{:.6},{:.6},{:.3}",
      i as f64 * t.ds,
      c[0],
      c[1],
      n[0],
      n[1],
      t.z[i]
    );
  }
}
