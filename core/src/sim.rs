//! A whole game world: track, car, driver and the bearing LOD manager
use crate::car::*;
use crate::driver::*;
use crate::math::*;
use crate::naked;
use crate::scenes::ground;
use crate::track::Track;
use crate::world::World;

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Mode {
  /// The race driver drives the lap
  Auto,
  /// Player steers and uses the pedals, the driver works clutch and gears
  Assist,
  /// Everything by hand
  Manual,
}

/// Which car the world is built round
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Model {
  /// The painted early grand prix car of godot/car.glb
  Old,
  /// The finished bare car of godot/naked/
  Naked,
}

pub struct Sim {
  pub w: World,
  pub car: Car,
  pub track: Track,
  pub driver: Driver,
  pub mode: Mode,
  pub dt: f64,
  pub ball_substeps: usize,
  pub hinge_substeps: usize,
  /// Use real balls from a standstill up to a walking pace
  pub use_balls: bool,
  pub state: CarState,
  fast_t: f64,
  still_t: f64,
}

impl Sim {
  pub fn new(seed: u64, use_balls: bool) -> Sim {
    Sim::with(Model::Old, seed, use_balls)
  }

  /// The new car has plain hinges for hubs, so it has no balls to use
  pub fn naked(seed: u64) -> Sim {
    Sim::with(Model::Naked, seed, false)
  }

  fn with(model: Model, seed: u64, use_balls: bool) -> Sim {
    let mut track = Track::nordschleife();
    track.set_environment(seed);
    let mut w = World::new();
    ground(&mut w, 0.8);
    // the terrain element supplies the ground contacts
    w.bodies[0].shapes.clear();
    let spec = match model {
      Model::Old => CarSpec::default(),
      Model::Naked => naked::spec(),
    };
    let i0 = 0;
    let (px, py) = (track.line[i0][0], track.line[i0][1]);
    let yaw = track.line_head[i0];
    let z0 = track.terrain.height(px, py);
    let build = match model {
      Model::Old => Car::build_on,
      Model::Naked => naked::build,
    };
    let mut car = build(
      &mut w,
      v3(px, py, z0),
      yaw,
      track.surface(),
      track.terrain.clone(),
      spec.clone(),
    );
    car.wind = crate::env::Wind::new(seed);
    // each tire has its own rubber batch: grip varies by a few percent
    let mut r = crate::scenes::Rng(seed ^ 0x7777_1111 | 1);
    for k in 0..4 {
      let el = car.tire_el[k];
      let t = w.element::<crate::tire::Tire>(el);
      t.spec.mu *= 1.0 + 0.03 * r.range(-1.0, 1.0);
    }
    w.joint_hertz = 1000.0;
    w.joint_zeta = 2.0;
    let driver = Driver::new(seed, spec);
    let mut sim = Sim {
      w,
      car: Car::build_placeholder(),
      track,
      driver,
      mode: Mode::Auto,
      dt: 1.0 / 120.0,
      ball_substeps: 333,
      hinge_substeps: 32,
      use_balls,
      state: CarState::default(),
      fast_t: 0.0,
      still_t: 0.0,
    };
    car.set_lod(&mut sim.w, Lod::Hinge);
    sim.car = car;
    sim.apply_lod_params(Lod::Hinge);
    // settle on the springs with the brakes on
    let hold = Controls {
      clutch: 1.0,
      brake: 1.0,
      ..Controls::default()
    };
    for _ in 0..180 {
      sim.car.apply(&mut sim.w, hold, sim.dt);
      sim.w.step(sim.dt);
    }
    if use_balls {
      sim.car.set_lod(&mut sim.w, Lod::Balls);
      sim.apply_lod_params(Lod::Balls);
      for _ in 0..30 {
        sim.car.apply(&mut sim.w, hold, sim.dt);
        sim.w.step(sim.dt);
      }
    }
    sim.state = sim.car.state(&mut sim.w);
    sim
  }

  fn apply_lod_params(&mut self, lod: Lod) {
    match lod {
      Lod::Balls => {
        self.w.substeps = self.ball_substeps;
        self.w.contact_hertz = 1.0e5;
        self.w.contact_zeta = 30.0;
      }
      Lod::Hinge => {
        self.w.substeps = self.hinge_substeps;
        self.w.contact_hertz = 60.0;
        self.w.contact_zeta = 10.0;
      }
    }
  }

  pub fn step(&mut self, player: Controls) {
    let st = self.car.state(&mut self.w);
    self.state = st;
    let ctl = match self.mode {
      Mode::Auto => {
        self.driver.go = true;
        self.driver.drive(&st, &self.track, self.dt)
      }
      Mode::Assist => self.driver.assist(&st, player, self.dt),
      Mode::Manual => player,
    };
    self.car.apply(&mut self.w, ctl, self.dt);
    self.w.step(self.dt);
    // level of detail for the hub bearings
    let moving = st.speed.abs() > 0.6 || ctl.throttle > 0.05;
    let stopped = st.speed.abs() < 0.15 && st.w_rear.abs() < 1.0;
    self.fast_t = if moving { self.fast_t + self.dt } else { 0.0 };
    self.still_t = if stopped { self.still_t + self.dt } else { 0.0 };
    if self.car.lod == Lod::Balls && self.fast_t > 0.02 {
      self.car.set_lod(&mut self.w, Lod::Hinge);
      self.apply_lod_params(Lod::Hinge);
    } else if self.car.lod == Lod::Hinge
      && self.use_balls
      && self.still_t > 1.5
    {
      self.car.set_lod(&mut self.w, Lod::Balls);
      self.apply_lod_params(Lod::Balls);
    }
  }
}
