## Where the driver's hands go and how the arms get there. The game poses
## the arms with these functions and test_arms.gd tests these same ones
extends RefCounted

## Where the model puts the driver's hip and head pivots, the gear lever's
## pivot and the steering wheel, read from car.glb by use_model: the model
## script is the one place these are set
static var hip := Vector3.INF
static var head_pivot := Vector3.INF
static var lever_base := Vector3.INF
static var steer_pos := Vector3.INF
static var steer_tilt := Basis()

## Shoulder joint at rest from the hip, the left one; the right one is
## mirrored in y
const SHOULDER_FROM_HIP := Vector3(0.03, 0.205, 0.19)
## Fixed lengths: shoulder to elbow, and elbow to wrist. Nothing stretches
const UPPER := 0.27
const FORE := 0.315
## The wrist sits this far from the fist, along the glove cuff
const WRIST := 0.075
## The elbow's turn about the line from shoulder to wrist: 0 degrees is
## straight down, 90 straight out to its own side. The cockpit is narrow
## and the driver keeps the elbows in: each turns out only as far as brings
## it ELBOW_OUT from the car's centre line, just clear of the ribs, and
## always between SWIVEL_LEAST and SWIVEL_MOST degrees
const ELBOW_OUT := 0.225
const SWIVEL_LEAST := 4.0
const SWIVEL_MOST := 70.0
## The arm reaches straight to this much short of its full length
const SLACK := 0.005
## Most a shoulder joint comes forward to let the hand reach, as a real
## shoulder girdle does
const MOST_FORWARD := 0.08

const STEER_R := 0.185
## A hand turns this far with the rim before it lets go and takes a new
## hold: no further than the arms reach across the top of the wheel
const HAND_LIMIT := 0.9
## The middle of the lever knob above the lever's pivot, as modelled
const LEVER_LEN := 0.10
## The way from the rim to the knob: the hand comes REACH_PULL toward the
## driver off the wheel, REACH_SIDE out to the right and REACH_DROP down,
## and meets the knob from REACH_BACK behind it and REACH_LIFT above
const REACH_PULL := 0.24
const REACH_SIDE := 0.032
const REACH_DROP := 0.14
const REACH_BACK := 0.215
const REACH_LIFT := -0.03
## The right hand rests on the lever while the wheel is near straight and
## goes back to the rim in a corner: onto the lever when the wheel is turned
## less than REST_ON radians, back past REST_OFF, and where it was between.
## It is never left on the way: a reach, once begun, takes REACH_TIME
const REST_ON := 0.4
const REST_OFF := 0.6
const REACH_TIME := 0.4
## A hand that lets go of the rim comes to its new hold this fast, rad/s
const REGRIP_SPEED := 12.0
## The torso leans this far at most, rolling and pitching
const ROLL_MOST := 0.09
const PITCH_MOST := 0.06
## Dog-leg gate, seen from the driver: R-2-4 on the forward row and 1-3-5 on
## the back row, neutral in the middle column. Vector2 is (pitch about Y,
## roll about X); the forward row has positive pitch and the left column
## negative roll. Index is gear + 1, so reverse comes first
const GATE: Array[Vector2] = [
  Vector2(0.27, -0.09), Vector2(0.0, 0.0), Vector2(-0.27, -0.09),
  Vector2(0.27, 0.0), Vector2(-0.27, 0.0), Vector2(0.27, 0.09),
  Vector2(-0.27, 0.09)]


## Take the pivots from the car model's own nodes. A missing node is a
## broken model
static func use_model(root: Node) -> void:
  var at := {}
  for name in ["driver_torso", "driver_head", "gear_lever", "steer_rim"]:
    var n := root.find_child(name, true, false) as Node3D
    assert(n != null, "the car model has no node " + name)
    at[name] = n.transform
  hip = (at["driver_torso"] as Transform3D).origin
  head_pivot = (at["driver_head"] as Transform3D).origin
  lever_base = (at["gear_lever"] as Transform3D).origin
  steer_pos = (at["steer_rim"] as Transform3D).origin
  steer_tilt = (at["steer_rim"] as Transform3D).basis.orthonormalized()


## One time step of a fist on the rim: how far round its own hold it is,
## letting go and taking a new one past HAND_LIMIT. state holds "shift" and
## "disp"; wheel is the angle of the steering wheel
static func step_grip(state: Dictionary, wheel: float, dt: float) -> float:
  var gg: float = wheel - state["shift"]
  # a wheel that has gone far in one step takes more than one new hold
  while gg > HAND_LIMIT:
    state["shift"] += 2.0 * HAND_LIMIT
    gg = wheel - state["shift"]
  while gg < -HAND_LIMIT:
    state["shift"] -= 2.0 * HAND_LIMIT
    gg = wheel - state["shift"]
  state["disp"] = move_toward(state["disp"], gg, REGRIP_SPEED * dt)
  return state["disp"]


## One time step of the right hand between rim and lever: the weight to
## give reach(). A gear change keeps the hand on the lever while "shifting"
## is true. state holds "resting" and "blend"
static func step_lever_hand(state: Dictionary, wheel: float,
                            shifting: bool, dt: float) -> float:
  if absf(wheel) < REST_ON:
    state["resting"] = true
  elif absf(wheel) > REST_OFF:
    state["resting"] = false
  var to := 1.0 if shifting or state["resting"] else 0.0
  state["blend"] = move_toward(state["blend"], to, dt / REACH_TIME)
  return smoothstep(0.0, 1.0, state["blend"])


static func torso(roll: float, pitch: float) -> Transform3D:
  assert(hip != Vector3.INF, "use_model has not been called")
  return Transform3D(
      Basis(Vector3.UP, pitch) * Basis(Vector3.RIGHT, roll), hip)


## The shoulder joint carried by a torso posed by torso(), before it comes
## forward; sy is +1 for the left arm and -1 for the right
static func shoulder_on(body: Transform3D, sy: float) -> Vector3:
  return body * Vector3(SHOULDER_FROM_HIP.x, sy * SHOULDER_FROM_HIP.y,
                        SHOULDER_FROM_HIP.z)


## The fist on the rim, turned disp radians from its place at 9 or 3
## o'clock: [position, axis of the fist along the rim]
static func rim_hand(sy: float, disp: float) -> Array:
  var ang := sy * PI * 0.5 + disp
  var at := steer_pos + steer_tilt * (
      STEER_R * Vector3(cos(ang), sin(ang), 0.0))
  return [at,
          (steer_tilt * Vector3(-sin(ang), cos(ang), 0.0)).normalized()]


static func lever_basis(pitch: float, roll: float) -> Basis:
  return Basis(Vector3.UP, pitch) * Basis(Vector3.RIGHT, roll)


## The fist on the lever knob: [position, axis of the fist along the lever]
static func lever_hand(pitch: float, roll: float) -> Array:
  var lb := lever_basis(pitch, roll)
  return [lever_base + lb * Vector3(0, 0, LEVER_LEN),
          (lb * Vector3(0, 0, 1)).normalized()]


## A fist part of the way, w from 0 to 1, from the rim to the lever knob:
## off the wheel toward the driver, down, and under the wheel to the knob
## from behind, never out over the deck or through the spokes
static func reach(rim: Array, knob: Array, w: float) -> Array:
  var from: Vector3 = rim[0]
  var to: Vector3 = knob[0]
  var toward: Vector3 = steer_tilt * Vector3(0, 0, 1)
  var first := from + toward * REACH_PULL \
      + Vector3(0.0, -REACH_SIDE, -REACH_DROP)
  var second := to + Vector3(-REACH_BACK, -REACH_SIDE * 0.5, REACH_LIFT)
  var v := 1.0 - w
  var at := from * (v * v * v) + first * (3.0 * v * v * w) \
      + second * (3.0 * v * w * w) + to * (w * w * w)
  return [at, (rim[1] as Vector3).lerp(knob[1], w).normalized()]


## The turn out from straight down, radians, for an elbow that goes round a
## circle of radius off about centre, from down toward out
static func swivel_for(centre: Vector3, down: Vector3, out: Vector3,
                       off: float, sy: float) -> float:
  # how far to its own side the elbow is at the turn s:
  # side + reach_down cos s + reach_out sin s, widest at s = widest
  var side := centre.y * sy
  var reach_down := off * down.y * sy
  var reach_out := off * out.y * sy
  var span := sqrt(reach_down * reach_down + reach_out * reach_out)
  var widest := atan2(reach_out, reach_down)
  var turn := widest
  if span > 1.0e-6:
    turn = widest - acos(clampf((ELBOW_OUT - side) / span, -1.0, 1.0))
  return clampf(turn, deg_to_rad(SWIVEL_LEAST), deg_to_rad(SWIVEL_MOST))


## The elbow for a shoulder and a wrist no further apart than the arm is
## long, turned out from straight down as swivel_for says
static func elbow_at(shoulder: Vector3, wrist: Vector3,
                     sy: float) -> Vector3:
  var d := wrist - shoulder
  var u := d.normalized()
  var dl := d.length()
  var along := (UPPER * UPPER - FORE * FORE + dl * dl) / (2.0 * dl)
  var off := sqrt(maxf(UPPER * UPPER - along * along, 0.0))
  var down := Vector3(0, 0, -1) - u * -u.z
  assert(down.length() > 0.05, "an arm pointing straight up or down")
  down = down.normalized()
  var out := u.cross(down).normalized()
  if out.y * sy < 0.0:
    out = -out
  var centre := shoulder + u * along
  var swivel := swivel_for(centre, down, out, off, sy)
  return centre + (down * cos(swivel) + out * sin(swivel)) * off


## One arm for a fist at hand with its axis along grip, from the shoulder
## joint at rest on the torso. The wrist lies WRIST from the fist, square
## to the grip, toward the elbow, so sleeve and gauntlet meet cleanly. The
## shoulder comes forward as far as the reach needs. "reached" is false
## when even then the arm cannot get there with its own lengths: the arm
## returned then stops short of the hand, its lengths kept, the game
## reports an error and test_arms.gd fails
static func solve(rest: Vector3, hand: Vector3, grip: Vector3,
                  sy: float) -> Dictionary:
  var cuff := rest - hand
  cuff = (cuff - grip * cuff.dot(grip)).normalized()
  var longest := UPPER + FORE - SLACK
  var shoulder := rest
  var elbow := rest
  var forward := 0.0
  var needs := 0.0
  # the cuff points at the elbow, which depends on where the cuff points:
  # a few rounds settle it
  for _i in range(16):
    var wrist := hand + cuff * WRIST
    needs = maxf((wrist - rest).length() - longest, 0.0)
    forward = minf(needs, MOST_FORWARD)
    shoulder = rest + (wrist - rest).normalized() * forward
    elbow = elbow_at(shoulder, wrist, sy)
    var next := elbow - hand
    cuff = (next - grip * next.dot(grip)).normalized()
  var end := hand + cuff * WRIST
  var gap := absf((end - elbow).length() - FORE)
  if gap >= 0.002:
    # never stretch: stop the arm short of the hand instead
    end = shoulder + (end - shoulder).limit_length(longest)
    elbow = elbow_at(shoulder, end, sy)
  return {"shoulder": shoulder, "elbow": elbow, "wrist": end, "cuff": cuff,
          "forward": forward, "needs": needs,
          "reached": needs <= MOST_FORWARD and gap < 0.002}
