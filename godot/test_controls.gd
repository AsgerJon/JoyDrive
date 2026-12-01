## The new car's controls as the game moves them, checked without a window:
##
##   core/target/release/serve 7981 0 &
##   JOYDRIVE_PORT=7981 godot --headless --path godot res://test_controls.tscn
##
## With every control let go each part must be where it is drawn; with the
## controls worked, rods keep their length, bones do not stretch, ends stay
## with what carries them and pedals, gauges and gears go the right way
extends "res://main.gd"

var failed := 0
var running := false


func _connect() -> void:
  var port := OS.get_environment("JOYDRIVE_PORT")
  if port == "":
    _fail("set JOYDRIVE_PORT to the port of a server started for this")
    return
  tcp = StreamPeerTCP.new()
  tcp.connect_to_host(HOST, int(port))
  buf = PackedByteArray()
  connected = false


# nothing is sent: the server's own car is not what is tested
func _physics_process(_dt: float) -> void:
  pass


func _process(dt: float) -> void:
  if running:
    return
  super(dt)
  if scene_kind == "car" and controlled.size() > 0 and snaps.size() > 2:
    running = true
    _test()


func _check(name_: String, ok: bool, what: String) -> void:
  print("%s %s: %s" % ["ok  " if ok else "FAIL", name_, what])
  if not ok:
    failed += 1


# set the controls and let every part come to rest there
func _work(set_to: Dictionary, hand := "wheel") -> Dictionary:
  hand_forced = hand
  var at := {"speed": 0.0, "rpm": 0.0, "gear": 0.0, "throttle": 0.0,
    "brake": 0.0, "steer_in": 0.0, "clutch": 0.0, "steer": 0.0,
    "handbrake": 0.0}
  at.merge(set_to, true)
  var slot := {"speed": 0, "rpm": 1, "gear": 2, "throttle": 3,
    "brake": 4, "steer_in": 5, "clutch": 6, "steer": 16, "handbrake": 18}
  for k in slot:
    tel[slot[k]] = at[k]
  # the core's pedals and lever, put where these controls would take them
  for pair in [["brake", "pedal_brake", 19],
      ["handbrake", "handbrake_lever", 20],
      ["clutch", "pedal_clutch", WORKS + W_CLUTCH_PEDAL]]:
    tel[pair[2]] = float(at[pair[0]]) * float(
      naked_rig["nodes"][pair[1]]["motion"]["rad_per_unit"])
  # the gear lever, home in that gear's place in the gate
  var g := int(at["gear"])
  var key := "N" if g == 0 else ("R" if g < 0 else str(g))
  var gate: Dictionary = naked_rig["controls"]["gear"]
  tel[WORKS + W_ACROSS] = float(gate["gate"][key]["plane"])
  tel[WORKS + W_ALONG] = float(gate["gate"][key]["along"]) \
    * deg_to_rad(float(gate["deg_along"]))
  for i in range(240):
    _update_controls(1.0 / 60.0)
  var moves := {}
  for n in controlled:
    var part: Dictionary = controlled[n]
    moves[n] = (part["into"] as Transform3D).affine_inverse() \
      * (part["mi"] as MeshInstance3D).transform \
      * (part["in_car"] as Transform3D).affine_inverse()
  return moves


# the furthest any of a few far apart points is moved from where it was
func _moved(t: Transform3D) -> float:
  var most := 0.0
  for p in [Vector3.ZERO, Vector3(1, 0, 0), Vector3(0, 1, 0),
      Vector3(0, 0, 1)]:
    most = maxf(most, (t * p).distance_to(p))
  return most


func _at(a: Array) -> Vector3:
  return _v3(a)


# every part of the drive line that turns must turn about its own axis as
# drawn: the point the rig gives on that axis stays where it is on the car,
# however far the engine, which is running, has turned its body
func _spinners() -> void:
  var chassis: Node3D = nodes[int(car_info["chassis"])]
  var on_car := chassis.transform * chassis_into
  var worst := 0.0
  var which := ""
  var counted := 0
  var turned := 0
  # the bodies' places come as single floats, which this far from the
  # world's middle are whole steps apart: a place may be off by a few
  var step := chassis.transform.origin.length() * 1.2e-7
  var allowed := 0.0001 + 3.0 * step
  for node_name in drawn_parts:
    var entry: Dictionary = drawn_parts[node_name]
    if int(entry["a"]) == int(car_info["chassis"]):
      continue
    var what: Dictionary = naked_rig["nodes"][node_name]
    if not (what.has("component") or what.has("speed_per_crank")
        or what.has("speed_per_input")):
      continue
    var body: Node3D = nodes[int(entry["a"])]
    var now := body.transform * (entry["into"] as Transform3D)
    var pivot := _at(what["pivot"])
    var off := (now * pivot).distance_to(on_car * pivot)
    counted += 1
    if (now.basis.get_rotation_quaternion().angle_to(
        on_car.basis.get_rotation_quaternion())) > 0.2:
      turned += 1
    if off > worst:
      worst = off
      which = node_name
  _check("the drive line's parts turn on their own axes",
    counted >= 25 and turned >= 8 and worst < allowed,
    "%d parts on turning bodies, %d of them turned by now; the furthest \
a point of an axis is from its place on the car is %.3f mm (%s), where the \
places sent are %.3f mm steps apart" % [
      counted, turned, 1000.0 * worst, which, 1000.0 * step])


# in every gear the shift shaft and the rod must have slid and turned as the
# car's designer has them for that gear: the lever's foot takes them there
func _shifted() -> void:
  var worst := 0.0
  var which := ""
  for key in ["N", "R", "1", "2", "3", "4", "5"]:
    var g := 0 if key == "N" else (-1 if key == "R" else int(key))
    var moves := _work({"gear": float(g)})
    for node_name in ["shift_shaft", "shift_rod"]:
      var motion: Dictionary = naked_rig["nodes"][node_name]["motion"]
      var want: Dictionary = motion["per_gear"][key]
      var there := Transform3D(Basis.IDENTITY,
        _v3(motion["slide_axis"]) * float(want["slide_x"])) \
        * _turned(_v3(motion["pivot"]), _v3(motion["axis"]),
          float(want["turn_rad"]))
      var off := _moved(there.affine_inverse()
        * (moves[node_name] as Transform3D))
      if off > worst:
        worst = off
        which = "%s in %s" % [node_name, key]
  _check("the shift shaft and rod follow the lever's foot", worst < 0.0003,
    "in every gear they are where the designer has them for it, to \
%.3f mm at a metre from their axes (%s)" % [1000.0 * worst, which])


func _test() -> void:
  _spinners()
  _shifted()
  var rest := _work({})
  var worst := 0.0
  var which := ""
  for n in rest:
    # needles at their zero, and every linkage as drawn
    var off := _moved(rest[n])
    var motion: Dictionary = controlled[n]["motion"]
    if str(motion["type"]) == "link":
      # a link by its own two ends: one of a few centimetres, seen a metre
      # off, would turn a hair at an end into millimetres
      off = 0.0
      for end in ["end_a", "end_b"]:
        var at := _at(motion[end]["at"])
        off = maxf(off, ((rest[n] as Transform3D) * at).distance_to(at))
    if off > worst:
      worst = off
      which = n
  _check("let go, all is as drawn", worst < 0.002,
    "%d parts, furthest off %.2f mm (%s)" % [rest.size(), 1000.0 * worst,
      which])
  var cases := {
    "full lock left, all pedals": {"steer": 4.712, "throttle": 1.0,
      "brake": 1.0, "clutch": 1.0, "handbrake": 1.0, "gear": 1.0},
    "full lock right, reverse": {"steer": -4.712, "clutch": 1.0,
      "gear": -1.0},
    "driving flat out in fifth": {"steer": 0.4, "throttle": 1.0,
      "gear": 5.0, "rpm": 6800.0, "speed": 50.0},
    "braking in second": {"brake": 0.6, "gear": 2.0, "steer": -1.0},
  }
  for name_ in cases:
    _hold(name_, _work(cases[name_]))
  _hands()
  # which way things go
  var pressed := _work({"clutch": 1.0, "brake": 1.0, "throttle": 1.0})
  for pedal in ["pedal_clutch", "pedal_brake", "pedal_throttle"]:
    var top: Vector3 = _at(naked_rig["nodes"][pedal]["motion"]["pivot"]) \
      + Vector3(-0.1, 0.0, 0.1)
    var by := (pressed[pedal] as Transform3D) * top - top
    _check(pedal + " goes forward", by.x > 0.02,
      "its pad moves %+.0f mm forward" % (1000.0 * by.x))
  var shown := _work({"rpm": 4500.0, "speed": 130.0 / 3.6})
  for needle in [["gauge_needle_tacho", 135.0],
      ["gauge_needle_speedo", 135.0]]:
    var b: Basis = (shown[needle[0]] as Transform3D).basis
    var up := b * Vector3(0, 0, 1)
    var turned := rad_to_deg(atan2(-up.y, up.z))
    _check(needle[0], absf(turned - needle[1]) < 1.0,
      "half its scale turns it %.1f deg, clockwise to the driver" % turned)
  print("%d checks failed" % failed)
  get_tree().quit(1 if failed > 0 else 0)


# the right hand on the knob in every gear and on the handbrake through its
# pull, at both locks: it must get there, and the arm with it
func _hands() -> void:
  var made: Dictionary = controlled["driver_hand_right"]["motion"]["geometry"]
  var tip := _at(made["tip0"])
  var furthest := 0.0
  var tries := 0
  var before := short_reaches
  var worst_short := ""
  for lock in [-4.712, 4.712]:
    var asks: Array = []
    for g in [-1, 0, 1, 2, 3, 4, 5]:
      asks.append(["gear", {"gear": float(g), "steer": lock}])
    for pull in [0.0, 0.5, 1.0]:
      asks.append(["handbrake", {"handbrake": pull, "steer": lock}])
    for ask in asks:
      var had := short_reaches
      var moves := _work(ask[1], ask[0])
      if short_reaches > had:
        worst_short = "%s %s" % [ask[0], ask[1]]
      var goal: Vector3
      if ask[0] == "gear":
        goal = (moves["gear_lever"] as Transform3D) * _at(made["knob0"])
      else:
        goal = (moves["handbrake_lever"] as Transform3D) \
          * _at(made["hbgrip0"])
      furthest = maxf(furthest, ((moves["driver_hand_right"] as Transform3D)
        * tip).distance_to(goal))
      _joined("driver_upper_arm_right", "driver_forearm_right",
        "driver_hand_right", moves)
      tries += 1
  _check("right hand on knob and handbrake", furthest < 0.002,
    "%d places, the hand at most %.2f mm from what it holds"
    % [tries, 1000.0 * furthest])
  _check("the arm reaches there", short_reaches == before and open_most < 0.002,
    "%d frames short %s; joints open by at most %.2f mm"
    % [short_reaches - before, worst_short, 1000.0 * open_most])


var open_most := 0.0


func _joined(upper: String, lower: String, end: String,
    moves: Dictionary) -> void:
  var root := _at(controlled[upper]["motion"]["root"])
  var middle := _at(controlled[lower]["pivot"])
  var tip := _at(controlled[end]["pivot"])
  var m1: Vector3 = (moves[upper] as Transform3D) * middle
  var m2: Vector3 = (moves[lower] as Transform3D) * middle
  var e1: Vector3 = (moves[lower] as Transform3D) * tip
  var e2: Vector3 = (moves[end] as Transform3D) * tip
  open_most = maxf(open_most, maxf(m1.distance_to(m2), e1.distance_to(e2)))
  open_most = maxf(open_most,
    absf(m1.distance_to(root) - middle.distance_to(root)))
  open_most = maxf(open_most,
    absf(e1.distance_to(m2) - tip.distance_to(middle)))


# with the controls anywhere: what rides on what stays there
func _hold(name_: String, moves: Dictionary) -> void:
  var stretched := 0.0
  var apart := 0.0
  for n in moves:
    var motion: Dictionary = controlled[n]["motion"]
    if str(motion["type"]) != "link":
      continue
    var a: Dictionary = motion["end_a"]
    var b: Dictionary = motion["end_b"]
    var a_at: Vector3 = moves.get(str(a["rides"]), Transform3D.IDENTITY) \
      * _at(a["at"])
    apart = maxf(apart, ((moves[n] as Transform3D) * _at(a["at"]))
      .distance_to(a_at))
    var b_now: Vector3 = (moves[n] as Transform3D) * _at(b["at"])
    if b.has("slides_along"):
      var off := b_now - _at(b["at"])
      var axis := _at(b["slides_along"]).normalized()
      apart = maxf(apart, (off - axis * off.dot(axis)).length())
    elif bool(motion["stretch"]):
      apart = maxf(apart, b_now.distance_to(
        moves.get(str(b["rides"]), Transform3D.IDENTITY) * _at(b["at"])))
    if not bool(motion["stretch"]):
      stretched = maxf(stretched, absf(
        b_now.distance_to(a_at) - _at(a["at"]).distance_to(_at(b["at"]))))
  _check(name_ + ", links", apart < 0.001 and stretched < 0.001,
    "ends %.2f mm from their riders, rods change length by %.2f mm"
    % [1000.0 * apart, 1000.0 * stretched])
  # the limbs: joints stay joined and bones keep their lengths
  var open := 0.0
  var off_pad := {}
  var lifted := {}
  for limb: String in ["arm_left", "arm_right", "leg_left", "leg_right"]:
    var side: String = limb.get_slice("_", 1)
    var names := ["driver_upper_arm_", "driver_forearm_", "driver_hand_"] \
      if limb.begins_with("arm") \
      else ["driver_thigh_", "driver_shank_", "driver_foot_"]
    var upper: String = names[0] + side
    var lower: String = names[1] + side
    var end: String = names[2] + side
    var root := _at(controlled[upper]["motion"]["root"])
    var middle := _at(controlled[lower]["pivot"])
    var tip := _at(controlled[end]["pivot"])
    var m1: Vector3 = (moves[upper] as Transform3D) * middle
    var m2: Vector3 = (moves[lower] as Transform3D) * middle
    var e1: Vector3 = (moves[lower] as Transform3D) * tip
    var e2: Vector3 = (moves[end] as Transform3D) * tip
    open = maxf(open, maxf(m1.distance_to(m2), e1.distance_to(e2)))
    open = maxf(open, ((moves[upper] as Transform3D) * root)
      .distance_to(root))
    open = maxf(open, absf(m1.distance_to(root) - middle.distance_to(root)))
    open = maxf(open, absf(e1.distance_to(m2) - tip.distance_to(middle)))
    if limb.begins_with("leg"):
      # the ball of the foot must be on the pad it works, and how high the
      # heel has come off the floor
      var made: Dictionary = controlled[end]["motion"]["geometry"]
      var own := "clutch" if side == "left" else "throttle"
      var used := "brake" if side == "right" and on_brake > 0.5 else own
      var drawn_foot := _foot_on(_at(made["pads"][own]), root, 2.0, made)
      off_pad[side] = ((moves[end] as Transform3D)
        * (drawn_foot["ball"] as Vector3)).distance_to(
        (moves["pedal_" + used] as Transform3D) * _at(made["pads"][used]))
      lifted[side] = ((moves[end] as Transform3D)
        * (drawn_foot["heel"] as Vector3)).z - float(made["floor_z"])
  _check(name_ + ", limbs", open < 0.002,
    "joints open or bones stretch by at most %.2f mm" % (1000.0 * open))
  _check(name_ + ", feet",
    off_pad["left"] < 0.002 and off_pad["right"] < 0.002
    and lifted["left"] > -0.002 and lifted["right"] > -0.002,
    "balls %.1f and %.1f mm off their pads; heels %.0f and %.0f mm off the "
    % [1000.0 * off_pad["left"], 1000.0 * off_pad["right"],
      1000.0 * lifted["left"], 1000.0 * lifted["right"]] + "floor")
