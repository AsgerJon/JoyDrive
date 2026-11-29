## Every pose the driver's arms can take, judged as a human arm, with the
## very functions the game poses them with. Run:
##   godot --headless --path godot --script res://test_arms.gd
## Exits non zero on any failure. With DUMP=<file> in the environment it
## also writes every pose there, for assets/check_car.py to hold against
## the car's surfaces
extends SceneTree

const Arm := preload("res://driver_arm.gd")

## Elbow flexion a human has, degrees
const FLEX_LEAST := 0.0
const FLEX_MOST := 150.0
## The elbow must be at least this far below, and outward of, the line from
## shoulder to wrist
const BELOW := 0.005
const OUTWARD := 0.005
## No elbow further than this from the car's centre line: the cockpit is
## narrow and the driver drives with the elbows in
const ELBOW_WIDEST := 0.24
## Most a wrist bends, degrees. The glove is a closed fist with no palm
## side, so all its bend is sideways; the figures printed say how far each
## way, against about 45 degrees ulnar and 25 radial for a human wrist
const WRIST_MOST := 70.0
## Most a fist may move from one frame to the next at 60 frames a second
const MOVE_MOST := 0.06
## With the arm nearly straight an elbow moves far faster than the fist, so
## its speed says nothing about a break in the pose. Where it moves more
## than ELBOW_LOOK in a frame, the same movement of the fist is gone through
## in ELBOW_PARTS steps, and no step may move the elbow more than ELBOW_PART
const ELBOW_LOOK := 0.03
const ELBOW_PARTS := 20
const ELBOW_PART := 0.015
const FRAME := 1.0 / 60.0

var failures := {}
var worst := {"flex_least": 999.0, "flex_most": 0.0, "below": 999.0,
              "outward": 999.0, "forward": 0.0, "wrist": 0.0,
              "ulnar": 0.0, "radial": 0.0,
              "upper_off": 0.0, "fore_off": 0.0, "move": 0.0,
              "wide": 0.0, "elbow_move": 0.0, "elbow_part": 0.0}
var poses: Array = []
var count := 0
var count_held := 0


func _init() -> void:
  var doc := GLTFDocument.new()
  var state := GLTFState.new()
  var path := ProjectSettings.globalize_path("res://car.glb")
  if doc.append_from_file(path, state) != OK:
    push_error("cannot read the car model " + path)
    quit(1)
    return
  var model := doc.generate_scene(state)
  Arm.use_model(model)
  _every_pose()
  _every_motion()
  model.free()
  var bad := 0
  for what in failures:
    bad += failures[what][0]
    print("BAD %-34s %5d poses, first %s" % [what, failures[what][0],
                                             failures[what][1]])
  print("%s %d arm poses: elbow flexion %.0f to %.0f deg; elbow at least "
        % ["ok " if bad == 0 else "BAD", count, worst["flex_least"],
           worst["flex_most"]]
        + "%.0f mm below and %.0f mm outward of the shoulder to wrist line; "
        % [1000.0 * worst["below"], 1000.0 * worst["outward"]]
        + "upper arm and forearm off their lengths by at most %.2f and "
        % [1000.0 * worst["upper_off"]]
        + "%.2f mm; shoulder forward at most %.0f mm; wrist bent at most "
        % [1000.0 * worst["fore_off"], 1000.0 * worst["forward"]]
        + "%.0f deg" % worst["wrist"])
  print("    wrists, thumbs up: sideways bend up to %.0f deg toward the "
        % worst["ulnar"]
        + "little finger (ulnar) and %.0f toward the thumb (radial); a "
        % worst["radial"] + "person manages about 45 and 25")
  print("    moving: from one frame to the next fists go at most %.0f mm "
        % (1000.0 * worst["move"])
        + "and elbows %.0f mm, in steps of at most %.1f mm taken in %d; "
        % [1000.0 * worst["elbow_move"], 1000.0 * worst["elbow_part"],
           ELBOW_PARTS]
        + "elbows at most %.0f mm from the centre line"
        % (1000.0 * worst["wide"]))
  var dump := OS.get_environment("DUMP")
  if dump != "":
    var f := FileAccess.open(dump, FileAccess.WRITE)
    f.store_string(JSON.stringify(poses))
    f.close()
  print("--- problems: %d" % bad)
  quit(1 if bad > 0 else 0)


## The elbow of an upright torso for a fist at grip
static func _elbow(grip: Array, sy: float) -> Vector3:
  var rest := Arm.shoulder_on(Arm.torso(0.0, 0.0), sy)
  return Arm.solve(rest, grip[0], grip[1], sy)["elbow"]


## The most the elbow moves in one of ELBOW_PARTS steps between two grips
static func _biggest_step(from: Array, to: Array, sy: float) -> float:
  var last := _elbow(from, sy)
  var biggest := 0.0
  for k in range(1, ELBOW_PARTS + 1):
    var w := float(k) / ELBOW_PARTS
    var at := _elbow([(from[0] as Vector3).lerp(to[0], w),
                      (from[1] as Vector3).lerp(to[1], w).normalized()], sy)
    biggest = maxf(biggest, at.distance_to(last))
    last = at
  return biggest


func _fail(what: String, label: String) -> void:
  if not failures.has(what):
    failures[what] = [0, label]
  failures[what][0] += 1


static func _list(v: Vector3) -> Array:
  return [v.x, v.y, v.z]


func _judge(label: String, sy: float, roll: float, pitch: float,
            grip: Array) -> void:
  var hand: Vector3 = grip[0]
  var axis: Vector3 = grip[1]
  var rest := Arm.shoulder_on(Arm.torso(roll, pitch), sy)
  var a := Arm.solve(rest, hand, axis, sy)
  var sh: Vector3 = a["shoulder"]
  var el: Vector3 = a["elbow"]
  var wr: Vector3 = a["wrist"]
  var name := "%s %s roll %+.2f pitch %+.2f" % [
      "left" if sy > 0.0 else "right", label, roll, pitch]
  count += 1
  if not a["reached"]:
    _fail("out of reach", name)
  var upper_off := absf(sh.distance_to(el) - Arm.UPPER)
  var fore_off := absf(el.distance_to(wr) - Arm.FORE)
  if upper_off > 0.001:
    _fail("upper arm changes length", name)
  if fore_off > 0.002:
    _fail("forearm changes length", name)
  var flex := rad_to_deg((el - sh).angle_to(wr - el))
  if flex < FLEX_LEAST or flex > FLEX_MOST:
    _fail("elbow flexion out of human range", name)
  var line := (wr - sh).normalized()
  var off := (el - sh) - line * (el - sh).dot(line)
  if -off.z < BELOW:
    _fail("elbow not below the line", name)
  if off.y * sy < OUTWARD:
    _fail("elbow not outward of the line", name)
  if el.y * sy > ELBOW_WIDEST:
    _fail("elbow stuck out too wide", name)
  worst["wide"] = maxf(worst["wide"], el.y * sy)
  if a["forward"] > Arm.MOST_FORWARD + 1.0e-5:
    _fail("shoulder too far forward", name)
  var bend := rad_to_deg((wr - el).angle_to(hand - wr))
  # the thumb is on the side of the grip axis -sy; a forearm leaning toward
  # it bends the hand toward the little finger
  var lean_to := rad_to_deg(asin(clampf(
      (wr - el).normalized().dot(axis * -sy), -1.0, 1.0)))
  worst["ulnar"] = maxf(worst["ulnar"], lean_to)
  worst["radial"] = maxf(worst["radial"], -lean_to)
  if bend > WRIST_MOST:
    _fail("wrist bent too far", name)
  worst["flex_least"] = minf(worst["flex_least"], flex)
  worst["flex_most"] = maxf(worst["flex_most"], flex)
  worst["below"] = minf(worst["below"], -off.z)
  worst["outward"] = minf(worst["outward"], off.y * sy)
  worst["upper_off"] = maxf(worst["upper_off"], upper_off)
  worst["fore_off"] = maxf(worst["fore_off"], fore_off)
  worst["forward"] = maxf(worst["forward"], a["forward"])
  worst["wrist"] = maxf(worst["wrist"], bend)
  poses.append({"label": label, "side": sy, "roll": roll, "pitch": pitch,
                "rest": _list(rest), "shoulder": _list(sh),
                "elbow": _list(el), "wrist": _list(wr),
                "hand": _list(hand), "grip": _list(axis),
                "cuff": _list(a["cuff"])})


## The fists through time, as the game moves them: the wheel swung from
## lock to lock and held anywhere, and gear changes on top of each other.
## No fist may jump, and a held wheel must leave the right hand on the rim
## or on the lever, never between
func _every_motion() -> void:
  var knob := Arm.lever_hand(0.0, 0.0)
  var rng := RandomNumberGenerator.new()
  rng.seed = 71
  var hands: Array = []
  for _h in range(2):
    hands.append({"shift": 0.0, "disp": 0.0, "resting": true, "blend": 1.0})
  var was: Array = [Vector3.INF, Vector3.INF]
  var grip_was: Array = [[], []]
  var wheel := 0.0
  var goal := 0.0
  var shifting_for := 0.0
  var held_for := 0.0
  # two thirds random driving, then every held angle in turn
  var frames := 40000
  var angles: Array = []
  for i in range(-120, 121):
    angles.append(i * 0.05)
  for n in range(frames + angles.size() * 90):
    if n < frames:
      if rng.randf() < 0.02:
        goal = rng.randf_range(-6.0, 6.0) if rng.randf() < 0.7 else \
            rng.randf_range(-0.8, 0.8)
      if rng.randf() < 0.015:
        shifting_for = 0.8
      wheel = move_toward(wheel, goal, rng.randf_range(1.0, 12.0) * FRAME)
    else:
      var at: int = (n - frames) / 90
      wheel = move_toward(wheel, angles[at], 12.0 * FRAME)
      shifting_for = 0.0
    shifting_for = maxf(shifting_for - FRAME, 0.0)
    for h in range(2):
      var sy := 1.0 if h == 0 else -1.0
      var grip := Arm.rim_hand(sy, Arm.step_grip(hands[h], wheel, FRAME))
      var weight := 0.0
      if h == 1:
        weight = Arm.step_lever_hand(hands[h], wheel, shifting_for > 0.0,
                                     FRAME)
        if weight > 0.0:
          grip = Arm.reach(grip, knob, weight)
      var at_hand: Vector3 = grip[0]
      if was[h] != Vector3.INF:
        var moved: float = at_hand.distance_to(was[h])
        worst["move"] = maxf(worst["move"], moved)
        if moved > MOVE_MOST:
          _fail("a fist jumps between frames", "frame %d side %d" % [n, h])
      was[h] = at_hand
      if not (grip_was[h] as Array).is_empty():
        var swung := _elbow(grip, sy).distance_to(_elbow(grip_was[h], sy))
        worst["elbow_move"] = maxf(worst["elbow_move"], swung)
        if swung > ELBOW_LOOK:
          var part := _biggest_step(grip_was[h], grip, sy)
          worst["elbow_part"] = maxf(worst["elbow_part"], part)
          if part > ELBOW_PART:
            _fail("an elbow's pose has a break in it",
                  "frame %d side %d" % [n, h])
      grip_was[h] = grip
    # the last frame of each held angle: the right hand holds something
    if n >= frames and (n - frames) % 90 == 89:
      held_for += 1.0
      var b: float = hands[1]["blend"]
      if b > 0.0 and b < 1.0:
        _fail("the right hand is left between rim and lever",
              "wheel %.2f" % wheel)
  count_held = int(held_for)


## Every hand place on the rim, every gear, the reaches between, and the
## lever on its way through the gate, at every lean of the torso
func _every_pose() -> void:
  var places := 18
  for roll in [-Arm.ROLL_MOST, 0.0, Arm.ROLL_MOST]:
    for pitch in [-Arm.PITCH_MOST, 0.0, Arm.PITCH_MOST]:
      for sy in [1.0, -1.0]:
        for i in range(-places, places + 1):
          var disp := Arm.HAND_LIMIT * i / places
          _judge("rim %+.2f" % disp, sy, roll, pitch,
                 Arm.rim_hand(sy, disp))
      for g in range(Arm.GATE.size()):
        var gate: Vector2 = Arm.GATE[g]
        var held := Arm.lever_hand(gate.x, gate.y)
        _judge("gear %d" % (g - 1), -1.0, roll, pitch, held)
        for k in [-1.0, -0.5, 0.0, 0.5, 1.0]:
          var rim := Arm.rim_hand(-1.0, k * Arm.HAND_LIMIT)
          for j in range(1, 20):
            _judge("reach %d %+.1f %.2f" % [g - 1, k, j / 20.0], -1.0,
                   roll, pitch, Arm.reach(rim, held, j / 20.0))
      for column in [-0.09, 0.0, 0.09]:
        for j in range(-6, 7):
          _judge("shifting %d %.0f" % [j, 100.0 * column], -1.0, roll,
                 pitch, Arm.lever_hand(0.27 * j / 6.0, column))
      for j in range(11):
        _judge("across %d" % j, -1.0, roll, pitch,
               Arm.lever_hand(0.0, -0.09 + 0.018 * j))
