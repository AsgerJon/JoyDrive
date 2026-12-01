//! The race driver: gearbox and clutch hands, and a line following brain
//!
//! The driver never touches the car except through pedals, wheel and
//! shifter. It knows the circuit (racing line and planned speeds) and
//! acts on what it can feel in `CarState`, with human-like randomness.
use crate::car::*;
use crate::math::*;
use crate::scenes::Rng;
use crate::track::Track;

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Phase {
  Standing,
  Launch,
  Drive,
  Shift,
}

/// Feet and left hand: clutch, throttle blips and the gear lever
pub struct Shifter {
  pub phase: Phase,
  pub gear: i32,
  pub clutch: f64,
  to: i32,
  stage: u8,
  timer: f64,
  pub up_rpm: f64,
  spec: CarSpec,
}

fn rear_slip(st: &CarState, r_rear: f64) -> f64 {
  (st.w_rear * r_rear - st.speed) / st.speed.abs().max(3.0)
}

impl Shifter {
  pub fn new(spec: CarSpec) -> Shifter {
    Shifter {
      phase: Phase::Standing,
      gear: 1,
      clutch: 1.0,
      to: 1,
      stage: 0,
      timer: 0.0,
      up_rpm: spec.shifts.first_up,
      spec,
    }
  }

  /// Engine speed the given gear would give at the present road speed
  fn rpm_in(&self, st: &CarState, g: i32) -> f64 {
    let ov = self.spec.overall((g - 1) as usize);
    (st.speed.abs() / self.spec.r_rear) * ov * 60.0 / std::f64::consts::TAU
  }

  fn start_shift(&mut self, to: i32) {
    self.phase = Phase::Shift;
    self.to = to;
    self.stage = 0;
    self.timer = 0.0;
  }

  /// Turn throttle and brake wishes into the full set of controls
  pub fn process(
    &mut self,
    st: &CarState,
    thr: f64,
    brk: f64,
    dt: f64,
    _rng: &mut Rng,
  ) -> Controls {
    let mut c = Controls {
      throttle: thr,
      brake: brk,
      ..Controls::default()
    };
    let v = st.speed;
    match self.phase {
      Phase::Standing => {
        self.gear = 1;
        self.clutch = 1.0;
        c.throttle = if thr > 0.2 {
          clamp(0.3 + (5000.0 - st.rpm) * 0.0012, 0.0, 1.0)
        } else {
          0.0
        };
        if thr > 0.2 && st.gear == 1 && st.synced && st.rpm > 4300.0 {
          self.phase = Phase::Launch;
          self.timer = 0.0;
          c.brake = 0.0;
        }
      }
      Phase::Launch => {
        self.timer += dt;
        let slip = rear_slip(st, self.spec.r_rear);
        if let Some((revs, pull)) = self.spec.launch {
          // slip the clutch to hold the engine where it pulls: more
          // through the disc when the engine runs away, less when it
          // bogs or the wheels spin
          let mut want = pull + 0.2 * (st.rpm - revs);
          if slip > 0.16 {
            want *= 0.6;
          }
          let share = clamp(want / self.spec.clutch_full, 0.0, 1.0);
          let to = self.spec.clutch_bite * (1.0 - share);
          let step = 4.0 * dt;
          self.clutch += clamp(to - self.clutch, -step, step);
          c.throttle = thr;
          let biting = self.clutch < self.spec.clutch_bite;
          if biting && st.clutch_slip.abs() < 3.0 && self.timer > 0.3 {
            self.phase = Phase::Drive;
          }
        } else {
          let rate = if slip > 0.16 { -0.6 } else { 0.9 };
          self.clutch = clamp(self.clutch - rate * dt, 0.0, 1.0);
          c.throttle = if self.clutch > 0.3 {
            clamp(0.35 + (5200.0 - st.rpm) * 0.0012, 0.0, 1.0)
          } else {
            thr * (1.0 - clamp((slip - 0.06) * 10.0, 0.0, 0.9))
          };
          if self.clutch <= 0.0 {
            self.phase = Phase::Drive;
          }
        }
      }
      Phase::Drive => {
        self.clutch = 0.0;
        let g = self.gear;
        let slip = rear_slip(st, self.spec.r_rear);
        let tc = if g <= 2 { 14.0 } else { 9.0 };
        c.throttle = thr * (1.0 - clamp((slip - 0.05) * tc, 0.0, 0.95));
        if g < 5 && st.rpm > self.up_rpm && thr > 0.25 && brk < 0.05 {
          self.start_shift(g + 1);
          self.up_rpm = self.spec.shifts.up;
        } else if g > 1 {
          let r_down = self.rpm_in(st, g - 1);
          let s = self.spec.shifts;
          let want = st.rpm < s.down
            || (brk > 0.1 && r_down < s.braking.0 && st.rpm < s.braking.1);
          if want && r_down < s.most {
            self.start_shift(g - 1);
          }
        } else if v < 6.0 && thr < 0.15 {
          // crawling in first: slip the clutch rather than creep
          self.clutch =
            self.spec.clutch_bite * clamp(1.0 - v / 6.0, 0.0, 1.0);
          if v < 0.4 && brk > 0.1 {
            self.phase = Phase::Standing;
          }
        }
      }
      Phase::Shift => {
        self.timer += dt;
        let down = self.to < self.gear.max(1)
          && self.stage < 2
          && self.to != self.gear
          || (self.stage >= 2 && false);
        let tgt_rpm = self.rpm_in(st, self.to);
        let blip = |rpm: f64| -> f64 {
          if tgt_rpm > rpm + 150.0 {
            clamp((tgt_rpm - rpm) * 0.002 + 0.15, 0.0, 1.0)
          } else {
            0.0
          }
        };
        match self.stage {
          0 => {
            self.clutch = (self.clutch + dt / 0.06).min(1.0);
            c.throttle = if self.to < self.gear {
              blip(st.rpm)
            } else {
              0.0
            };
            if self.clutch >= 0.98 {
              self.stage = 1;
              self.timer = 0.0;
            }
          }
          1 => {
            let old = self.gear;
            self.gear = self.to;
            c.throttle = if self.to < old { blip(st.rpm) } else { 0.0 };
            let waited = self.timer > self.spec.shift_wait;
            if (st.gear == self.to && st.synced) || waited {
              self.stage = 2;
              self.timer = 0.0;
            }
          }
          _ => {
            let dr = (tgt_rpm - st.rpm).abs();
            let dur = 0.10 + clamp(dr / 12000.0, 0.0, 0.25);
            // straight to where the disc begins to carry, then up
            let bite = self.spec.clutch_bite;
            self.clutch = (self.clutch.min(bite) - bite * dt / dur).max(0.0);
            c.throttle = thr * (1.0 - self.clutch / bite);
            if self.clutch <= 0.0 {
              self.phase = Phase::Drive;
            }
          }
        }
        let _ = down;
      }
    }
    c.clutch = self.clutch;
    c.gear = self.gear;
    c
  }
}

pub struct Driver {
  pub rng: Rng,
  pub shifter: Shifter,
  pub idx: usize,
  pub go: bool,
  pub skill: f64,
  /// Road wheel angle at full steering lock
  pub steer_max: f64,
  wheelbase: f64,
  r_front: f64,
  /// Rolling radius of the rear wheels, if their locking is to be watched
  rear_watch: Option<f64>,
  noise: f64,
  corner_f: f64,
  last_seg: usize,
  steer_cmd: f64,
  pub lap: usize,
  pub lap_time: f64,
  pub last_lap: f64,
  pub best_lap: f64,
  pub cross_track: f64,
  pub target_speed: f64,
  started: bool,
}

impl Driver {
  pub fn new(seed: u64, spec: CarSpec) -> Driver {
    let (lock, r_front) = (spec.road_lock, spec.r_front);
    let pace = spec.auto_pace;
    let wheelbase = spec.wheelbase_front + spec.wheelbase_rear;
    let rear_watch = spec.watch_rear_lock.then_some(spec.r_rear);
    Driver {
      rng: Rng(seed),
      shifter: Shifter::new(spec),
      idx: 0,
      go: false,
      skill: pace,
      steer_max: lock,
      wheelbase,
      r_front,
      rear_watch,
      noise: 0.0,
      corner_f: 0.98,
      last_seg: usize::MAX,
      steer_cmd: 0.0,
      lap: 0,
      lap_time: 0.0,
      last_lap: 0.0,
      best_lap: f64::MAX,
      cross_track: 0.0,
      target_speed: 0.0,
      started: false,
    }
  }

  pub fn shifter_steer(&self) -> f64 {
    self.steer_cmd
  }

  /// Gear and clutch only: the player keeps throttle, brake and wheel
  pub fn assist(
    &mut self,
    st: &CarState,
    player: Controls,
    dt: f64,
  ) -> Controls {
    let c = self.shifter.process(
      st,
      player.throttle,
      player.brake,
      dt,
      &mut self.rng,
    );
    Controls {
      steer: player.steer,
      handbrake: player.handbrake,
      ..c
    }
  }

  /// Full driving: follow the racing line with a human sized error
  pub fn drive(&mut self, st: &CarState, tr: &Track, dt: f64) -> Controls {
    let n = tr.n();
    if !self.started {
      self.idx = tr.locate_global(st.x, st.y);
      self.started = true;
    }
    let prev = self.idx;
    self.idx = tr.locate(st.x, st.y, self.idx, 60);
    if self.go && prev > n - 20 && self.idx < 20 {
      self.last_lap = self.lap_time;
      if self.lap > 0 && self.last_lap < self.best_lap {
        self.best_lap = self.last_lap;
      }
      self.lap += 1;
      self.lap_time = 0.0;
    }
    if self.go {
      self.lap_time += dt;
    }
    let i = self.idx;
    let v = st.speed.max(0.0);
    // the driver is deterministic: all randomness comes from the physics
    let tau = 2.5;
    let _ = tau;
    let seg = i / 100;
    if seg != self.last_seg {
      self.last_seg = seg;
      self.corner_f = self.skill;
    }
    let (lx, ly) = (tr.line[i][0], tr.line[i][1]);
    let (nx, ny) = (tr.nrm[i][0], tr.nrm[i][1]);
    let e = (st.x - lx) * nx + (st.y - ly) * ny;
    self.cross_track = e;
    let he = wrap_pi(tr.line_head[i] - st.yaw);
    let la = ((0.20 * v / tr.ds) as usize + 2) % n;
    let kff = tr.line_kappa[(i + la) % n];
    let d_ff = (self.wheelbase * kff).atan();
    // gains scheduled with speed: the loop gain of a steering law grows
    // with v, so heading and offset gains fall off as 1/v and 1/v^2 to
    // keep the closed loop at about 2 rad/s, well inside the steering lag
    let vs = v.max(8.0);
    let g_head = (10.0 / vs).min(1.0);
    let k_off = 10.0 / (vs * vs);
    let d_st = g_head * he - (k_off * e).atan();
    let d_damp = -0.05 * (st.yaw_rate - v * kff);
    let delta = d_ff + d_st + d_damp;
    let want = clamp(delta / self.steer_max, -1.0, 1.0);
    let rate = 5.0 * dt;
    self.steer_cmd += clamp(want - self.steer_cmd, -rate, rate);

    // speed: the planned profile with a little preview
    let ahead = ((0.30 * v) / tr.ds) as usize;
    let vt = tr.vprof[(i + ahead) % n] * self.corner_f;
    self.target_speed = vt;
    let ev = vt - v;
    let mut thr = clamp((ev + 0.4) / 2.0, 0.0, 1.0);
    let mut brk = clamp((-ev - 0.6) / 5.0, 0.0, 1.0) * 0.6;
    if !self.go {
      thr = 0.0;
      brk = 1.0;
    }
    // front wheels must not lock
    let fr = (st.w_front * self.r_front) / v.max(3.0);
    if v > 5.0 && fr < 0.85 {
      brk *= clamp(1.0 - (0.85 - fr) * 6.0, 0.0, 1.0);
    }
    if let Some(r_rear) = self.rear_watch {
      let rr = (st.w_rear * r_rear) / v.max(3.0);
      if v > 5.0 && rr < 0.90 {
        brk *= clamp(1.0 - (0.90 - rr) * 6.0, 0.0, 1.0);
      }
    }
    let c = self.shifter.process(st, thr, brk, dt, &mut self.rng);
    Controls {
      steer: self.steer_cmd,
      ..c
    }
  }
}
