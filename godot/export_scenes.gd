## The running game, put into set poses, with everything it draws of the car
## exported as one .glb per pose, for review. Run against a server:
##
##   core/target/release/serve 7981 0 &
##   JOYDRIVE_PORT=7981 EXPORT_DIR=<folder> godot --path godot \
##     res://export_scenes.tscn
##
## With STILLS=<folder> it also saves pictures of every pose. Everything is
## in the chassis' own frame, the frame and axes of car.glb; the ground is
## left out. The suspension poses use the server's test bench, which holds
## the car in the air and pushes its wheels
extends "res://main.gd"

const BENCH := 3
## name, steering from -1 right to 1 left, gear, bench push in newtons
const POSES := [
  ["rest", 0.0, 0, 0.0],
  ["full_lock_left", 1.0, 1, 0.0],
  ["full_lock_right", -1.0, 1, 0.0],
  ["gear_R", 0.0, -1, 0.0],
  ["gear_N", 0.0, 0, 0.0],
  ["gear_1", 0.0, 1, 0.0],
  ["gear_2", 0.0, 2, 0.0],
  ["gear_3", 0.0, 3, 0.0],
  ["gear_4", 0.0, 4, 0.0],
  ["gear_5", 0.0, 5, 0.0],
  # the hardest push and pull bin/hullcheck uses; there are no travel stops
  ["full_bump", 0.0, 0, 15000.0],
  ["full_droop", 0.0, 0, -4000.0],
]
## name, camera and target in the chassis frame, vertical field of view
const VIEWS := [
  ["side_right", Vector3(0.0, -3.4, 0.55), Vector3(0.0, 0.0, 0.2), 32.0],
  ["above", Vector3(-0.06, -0.02, 2.3), Vector3(0.0, 0.0, 0.2), 36.0],
  ["above_right", Vector3(0.45, -1.35, 1.45), Vector3(-0.05, -0.08, 0.25),
   34.0],
  ["front", Vector3(1.9, 0.0, 1.15), Vector3(-0.15, 0.0, 0.33), 34.0],
]
# for the new car: the poses that move its parts, the stops now holding the
# travel, and views to suit its size. Its chassis frame has its origin at
# the sprung centre of mass, axes as the car's
const NAKED_POSES := [
  ["rest", 0.0, 0, 0.0],
  ["full_lock_left", 1.0, 1, 0.0],
  ["full_lock_right", -1.0, 1, 0.0],
  ["full_bump", 0.0, 0, 6000.0],
  ["full_droop", 0.0, 0, -2000.0],
  # parked with brake and clutch down: the gate's far corner
  ["reverse_right_lock", -1.0, -1, 0.0],
]
const NAKED_VIEWS := [
  ["side_right", Vector3(-0.1, -5.6, 0.4), Vector3(-0.1, 0.0, 0.1), 32.0],
  ["above", Vector3(-0.1, -0.02, 6.4), Vector3(-0.08, 0.0, 0.1), 36.0],
  ["front_left", Vector3(3.9, 2.6, 1.2), Vector3(0.0, 0.0, 0.0), 32.0],
  ["rear_left", Vector3(-4.2, 2.6, 1.3), Vector3(-0.2, 0.0, 0.0), 32.0],
  ["cockpit", Vector3(0.45, 1.5, 1.45), Vector3(0.3, 0.1, 0.2), 40.0],
  ["legs", Vector3(0.65, 2.1, 0.25), Vector3(0.55, 0.25, 0.05), 28.0],
]
const SETTLE_SECONDS := 4.0

var want_cmd := 0
var want_steer := 0.0
var want_gear := 0
var want_push := 0.0
var view: Array = []


func _ready() -> void:
  super()
  _export_all()


func _connect() -> void:
  var port := OS.get_environment("JOYDRIVE_PORT")
  if port == "":
    _fail("set JOYDRIVE_PORT to the port of a server started for this")
    return
  tcp = StreamPeerTCP.new()
  tcp.connect_to_host(HOST, int(port))
  buf = PackedByteArray()
  connected = false


## The pose's controls instead of the keyboard: parked in manual, the
## clutch down and the brakes on
func _physics_process(_dt: float) -> void:
  if tcp.get_status() != StreamPeerTCP.STATUS_CONNECTED:
    return
  var pkt := PackedByteArray()
  pkt.resize(24)
  pkt.encode_u8(0, want_cmd)
  pkt.encode_u8(1, 2)
  pkt.encode_s8(2, want_gear)
  pkt.encode_u8(3, 0)
  pkt.encode_float(4, 0.0)
  pkt.encode_float(8, 1.0)
  pkt.encode_float(12, want_steer)
  pkt.encode_float(16, 1.0)
  pkt.encode_float(20, want_push)
  tcp.put_data(pkt)


func _update_camera(dt: float) -> void:
  if view.is_empty():
    super(dt)
    return
  var at: Transform3D = rig_chassis.global_transform
  cam.near = 0.05
  cam.fov = view[3]
  var eye: Vector3 = at * (view[1] as Vector3)
  var up := Vector3.UP
  if view[0] == "above":
    up = (at.basis * Vector3(1, 0, 0)).normalized()
  var aim: Vector3 = view[2]
  # the new car's views are set for a frame 3.7 m long: stand further off a
  # longer one
  if _naked():
    var longer := maxf(1.0, body_size.x / 1.86)
    eye = at * (aim + ((view[1] as Vector3) - aim) * longer)
  cam.global_position = eye
  cam.look_at(at * aim, up)


func _wait(seconds: float) -> void:
  await get_tree().create_timer(seconds).timeout


func _export_all() -> void:
  var folder := OS.get_environment("EXPORT_DIR")
  var stills := OS.get_environment("STILLS")
  if folder == "":
    _fail("set EXPORT_DIR to the folder for the exports")
    return
  var guard := 0
  while scene_kind != "car" or rig_chassis == null or snaps.size() < 4:
    guard += 1
    if guard > 20000:
      _fail("the car scene never arrived")
      return
    await get_tree().process_frame
  await _wait(3.0)
  hud.visible = false
  for pose in (NAKED_POSES if _naked() else POSES):
    want_steer = pose[1]
    want_gear = pose[2]
    want_push = pose[3]
    want_cmd = BENCH if absf(want_push) > 0.0 else 0
    await _wait(SETTLE_SECONDS)
    _export(folder.path_join(pose[0] + ".glb"), pose)
    if stills != "":
      for v in (NAKED_VIEWS if _naked() else VIEWS):
        view = v
        for _i in range(20):
          await get_tree().process_frame
        await RenderingServer.frame_post_draw
        var err := get_viewport().get_texture().get_image().save_png(
            stills.path_join("%s__%s.png" % [pose[0], v[0]]))
        assert(err == OK)
      view = []
  print("EXPORT done")
  get_tree().quit(0)


## What is hidden is not drawn, so it has no place in the export. Left in, a
## hidden node also makes the file need a glTF extension that not every
## program reads
static func _drop_hidden(node: Node) -> void:
  for child in node.get_children():
    if child is Node3D and not (child as Node3D).visible:
      node.remove_child(child)
      child.free()
    else:
      _drop_hidden(child)


## Everything drawn of the car: every body's node with all under it, which
## takes the driver, steering wheel and lever along, and every link
func _export(path: String, pose: Array) -> void:
  var root := Node3D.new()
  root.name = "joydrive_car"
  var back: Transform3D = rig_chassis.transform.affine_inverse()
  var drawn: Array = []
  drawn.append_array(nodes)
  drawn.append_array(link_nodes)
  for part in aimed:
    drawn.append(part["mi"])
  var kept := 0
  for n in drawn:
    if not n.visible:
      continue
    var copy: Node3D = n.duplicate()
    _drop_hidden(copy)
    copy.transform = back * n.transform
    root.add_child(copy)
    kept += 1
  var doc := GLTFDocument.new()
  var state := GLTFState.new()
  assert(doc.append_from_scene(root, state) == OK)
  assert(doc.write_to_filesystem(state, path) == OK)
  root.free()
  var written := FileAccess.get_file_as_bytes(path)
  var head := written.slice(20, 20 + written.decode_u32(12))
  var needs: Array = JSON.parse_string(
      head.get_string_from_utf8()).get("extensionsRequired", [])
  if not needs.is_empty():
    _fail("%s is not readable everywhere: it requires %s"
          % [path, str(needs)])
    return
  var travel := []
  for k in car_info["wheels"]:
    travel.append(snappedf(
        1000.0 * (back * nodes[int(k)].transform).origin.z, 1.0))
  # the new car has no driver, whose hands count the wheel's turns
  var wheel_turn: float = tel[16] if _naked() else steer_unwrapped
  print("EXPORT %s: %d parts, gear %d, steering wheel %.2f rad, wheel "
        % [pose[0], kept, int(tel[2]), wheel_turn]
        + "centres at %s mm (chassis frame)" % str(travel))
