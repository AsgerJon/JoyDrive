extends Node3D
## Physics Garage client: renders the stream from the Rust core.
##
## Keys: 1 Auto, 2 Assist, 3 Manual, F1..F4 scenes (car, jenga, balls,
## dice), R reset, Space action (wrecking ball / shake cup), L racing
## line, W/S throttle and brake, A/D steer, C clutch (Manual), E/Q gear.

const HOST := "127.0.0.1"
const PORT := 7878
const BODY_BYTES := 29
const TEL_COUNT := 24

var tcp := StreamPeerTCP.new()
var buf := PackedByteArray()
var connected := false

var sim_root := Node3D.new()
var nodes: Array[Node3D] = []
var links: Array = []
var link_nodes: Array[MeshInstance3D] = []
var car_info: Dictionary = {}
var scene_kind := ""
var line_node: MeshInstance3D = null

# driver rig under the chassis node: a wheel that turns with the steering
# pinion, a head that looks into the corner and arms posed by two bone IK
const STEER_POS := Vector3(0.30, 0.0, 0.41)
const STEER_TILT := -65.0
const STEER_R := 0.185
const HEAD_PIVOT := Vector3(-0.265, 0.0, 0.465)
const SHOULDER := Vector3(-0.30, 0.205, 0.38)
const ARM_UP := 0.27
const ARM_FORE := 0.39
const HAND_LIMIT := 1.1
const HIP := Vector3(-0.33, 0.0, 0.19)
const LEVER_BASE := Vector3(0.25, -0.20, 0.11)
const WRIST_LEN := 0.075
const REST_ELBOW := -0.175
const LEVER_LEN := 0.12
const SHIFT_TIME := 1.1
var rig_chassis: Node3D = null
var rig_steer: Node3D = null
var rig_head: Node3D = null
var rig_arm: Array = []
var steer_unwrapped := 0.0
var steer_prev := 0.0
var hand_disp: Array[float] = [0.0, 0.0]
var hand_shift: Array[float] = [0.0, 0.0]
var head_yaw := 0.0
var head_pitch := 0.0
var head_roll := 0.0
var prev_pos := Vector3.ZERO
var prev_vel := Vector3.ZERO
var acc_f := Vector3.ZERO
var rig_started := false
var rig_torso: Node3D = null
var rig_chest: MeshInstance3D = null
var rig_lever: Node3D = null
var lever_pitch := 0.0
var lever_roll := 0.0
var last_gear := 1
var shift_t := -1.0
var rig_time := 0.0

var cam := Camera3D.new()
var cam_pos := Vector3.ZERO
var cam_yaw := 0.0
var cam_z := 0.0
# mouse look for the chase camera: orbit angle, elevation, distance
var look_yaw := 0.0
var look_pitch := 0.33
var look_dist := 6.9
var orbit := 0.6
var orbit_dist := 2.0
var hud := Label.new()
var glb_scene: PackedScene = null
var glb_root: Node = null

var tel := PackedFloat32Array()
var scene_id := 0
var mode := 1
var gear := 1
var steer := 0.0
var throttle := 0.0
var brake := 0.0
var clutch := 0.0
var pending_cmd := 0
var latest_frame := PackedByteArray()
# snapshot buffer for smooth playback: each entry has t, pos, rot, act
var snaps: Array = []
var render_t := 0.0
var rate := 1.0
var last_arr_t := 0.0
var last_arr_wall := 0.0
var diag_n := 0
var diag_max := 0.0
var diag_starve := 0
var diag_t := 0.0

# procedural engine sound
const MIX_RATE := 22050.0
var audio := AudioStreamPlayer.new()
var synth: AudioStreamGeneratorPlayback = null
var phase := 0.0
var noise_lp := 0.0
var lp := 0.0
var lp2 := 0.0
var rpm_s := 1000.0
var load_s := 0.35


# true only when the import file exists and the imported scene it names
# is really on disk (a stale .import file would make load() fail)
func _model_imported() -> bool:
  if not FileAccess.file_exists("res://car.glb.import"):
    return false
  var txt := FileAccess.get_file_as_string("res://car.glb.import")
  for line in txt.split("\n"):
    if line.begins_with("path="):
      var path := line.substr(5).strip_edges().trim_prefix("\"").trim_suffix("\"")
      return FileAccess.file_exists(path)
  return false


func _ready() -> void:
  tel.resize(TEL_COUNT)
  # the .import file only exists once Godot has imported the model
  if _model_imported():
    glb_scene = load("res://car.glb") as PackedScene
  if OS.get_environment("SCENE") != "":
    scene_id = int(OS.get_environment("SCENE"))
  # simulator frame (X forward, Y left, Z up) into the Godot frame
  sim_root.transform = Transform3D(
    Basis(Vector3(0, 0, -1), Vector3(-1, 0, 0), Vector3(0, 1, 0)),
    Vector3.ZERO)
  add_child(sim_root)
  add_child(cam)
  cam.far = 3000.0
  cam.fov = 62.0
  cam.current = true
  var sun := DirectionalLight3D.new()
  sun.rotation_degrees = Vector3(-55, 35, 0)
  sun.shadow_enabled = true
  sun.directional_shadow_max_distance = 120.0
  add_child(sun)
  var env := WorldEnvironment.new()
  var e := Environment.new()
  var sky := Sky.new()
  sky.sky_material = ProceduralSkyMaterial.new()
  e.sky = sky
  e.background_mode = Environment.BG_SKY
  e.ambient_light_source = Environment.AMBIENT_SOURCE_SKY
  e.tonemap_mode = Environment.TONE_MAPPER_FILMIC
  e.fog_enabled = true
  e.fog_light_color = Color(0.72, 0.78, 0.86)
  e.fog_density = 0.0002 if OS.get_environment("OVERVIEW") == "" else 0.0
  env.environment = e
  add_child(env)
  var layer := CanvasLayer.new()
  hud.position = Vector2(16, 12)
  hud.add_theme_font_size_override("font_size", 18)
  hud.add_theme_color_override("font_outline_color", Color.BLACK)
  hud.add_theme_constant_override("outline_size", 6)
  layer.add_child(hud)
  add_child(layer)
  var gen := AudioStreamGenerator.new()
  gen.mix_rate = MIX_RATE
  gen.buffer_length = 0.3
  audio.stream = gen
  add_child(audio)
  audio.play()
  synth = audio.get_stream_playback() as AudioStreamGeneratorPlayback
  _load_glb()
  _connect()


func _load_glb() -> void:
  if glb_scene != null:
    glb_root = glb_scene.instantiate()
    return
  # not imported yet: read the file at run time instead
  var doc := GLTFDocument.new()
  var state := GLTFState.new()
  var path := ProjectSettings.globalize_path("res://car.glb")
  if doc.append_from_file(path, state) == OK:
    glb_root = doc.generate_scene(state)


func _connect() -> void:
  tcp = StreamPeerTCP.new()
  tcp.connect_to_host(HOST, PORT)
  buf = PackedByteArray()
  connected = false


# ------------------------------------------------------------ network


func _process(dt: float) -> void:
  if OS.get_environment("DIAG") != "":
    diag_n += 1
    diag_max = maxf(diag_max, dt)
    diag_t += dt
    if diag_t >= 2.0:
      print("DIAG fps %.0f  worst frame %.1f ms  starved %d  rate %.2f  buf %d" % [
        diag_n / diag_t, diag_max * 1000.0, diag_starve, rate, snaps.size()])
      diag_n = 0
      diag_max = 0.0
      diag_starve = 0
      diag_t = 0.0
  tcp.poll()
  var st := tcp.get_status()
  if st == StreamPeerTCP.STATUS_CONNECTED:
    connected = true
    if scene_kind == "":
      hud.text = "Connected. The server is building the track, about 10 s..."
    var n := tcp.get_available_bytes()
    if n > 0:
      var r := tcp.get_data(n)
      if r[0] == OK:
        buf.append_array(r[1])
    _drain()
    if not latest_frame.is_empty():
      _push_snapshot(latest_frame)
      latest_frame = PackedByteArray()
    _play_snapshots(dt)
  elif st == StreamPeerTCP.STATUS_ERROR or st == StreamPeerTCP.STATUS_NONE:
    connected = false
    hud.text = "Waiting for server on %s:%d ..." % [HOST, PORT]
    await get_tree().create_timer(1.0).timeout
    _connect()
    return
  _update_camera(dt)
  _update_links()
  _update_driver(dt)
  _shot_hook()
  _engine_sound()
  if connected and scene_kind == "car":
    _update_hud()


func _drain() -> void:
  while buf.size() >= 4:
    var ln := buf.decode_u32(0)
    if buf.size() < 4 + ln:
      return
    var payload := buf.slice(4, 4 + ln)
    buf = buf.slice(4 + ln)
    if payload[0] == 0:
      _build_scene(payload.slice(1).get_string_from_utf8())
    else:
      latest_frame = payload


func _physics_process(_dt: float) -> void:
  if tcp.get_status() != StreamPeerTCP.STATUS_CONNECTED:
    return
  var left := Input.is_key_pressed(KEY_A) or Input.is_key_pressed(KEY_LEFT)
  var right := Input.is_key_pressed(KEY_D) or Input.is_key_pressed(KEY_RIGHT)
  var target := (1.0 if left else 0.0) - (1.0 if right else 0.0)
  var spd: float = absf(tel[0])
  var lim := 1.0 / (1.0 + spd / 25.0)
  steer = move_toward(steer, target * lim, 0.05 if target != 0.0 else 0.08)
  var up := Input.is_key_pressed(KEY_W) or Input.is_key_pressed(KEY_UP)
  var dn := Input.is_key_pressed(KEY_S) or Input.is_key_pressed(KEY_DOWN)
  throttle = move_toward(throttle, 1.0 if up else 0.0, 0.08)
  brake = move_toward(brake, 1.0 if dn else 0.0, 0.12)
  clutch = 1.0 if Input.is_key_pressed(KEY_C) else 0.0
  var pkt := PackedByteArray()
  pkt.resize(24)
  pkt.encode_u8(0, pending_cmd)
  pkt.encode_u8(1, mode - 1)
  pkt.encode_s8(2, gear)
  pkt.encode_u8(3, scene_id)
  pkt.encode_float(4, throttle)
  pkt.encode_float(8, brake)
  pkt.encode_float(12, steer)
  pkt.encode_float(16, clutch)
  pkt.encode_float(20, 0.0)
  pending_cmd = 0
  tcp.put_data(pkt)


func _unhandled_key_input(ev: InputEvent) -> void:
  var k := ev as InputEventKey
  if k == null or not k.pressed or k.echo:
    return
  match k.keycode:
    KEY_1: mode = 1
    KEY_2: mode = 2
    KEY_3: mode = 3
    KEY_F1: scene_id = 0
    KEY_F2: scene_id = 1
    KEY_F3: scene_id = 2
    KEY_F4: scene_id = 3
    KEY_R: pending_cmd = 1
    KEY_SPACE: pending_cmd = 2
    KEY_E: gear = mini(gear + 1, 5)
    KEY_Q: gear = maxi(gear - 1, -1)
    KEY_L:
      if line_node != null:
        line_node.visible = not line_node.visible


# ------------------------------------------------------------ scene


func _mat(c: Color, metal := 0.0, rough := 0.6) -> StandardMaterial3D:
  var m := StandardMaterial3D.new()
  m.albedo_color = c
  m.metallic = metal
  m.roughness = rough
  return m


func _v3(a: Array) -> Vector3:
  return Vector3(a[0], a[1], a[2])


func _q(a: Array) -> Basis:
  return Basis(Quaternion(a[1], a[2], a[3], a[0]))


func _align(dir: Vector3) -> Basis:
  var d := dir.normalized()
  if d.dot(Vector3.UP) < -0.9999:
    return Basis(Vector3.RIGHT, PI)
  return Basis(Quaternion(Vector3.UP, d))


func _segment(parent: Node3D, a: Vector3, b: Vector3, r: float,
    m: Material) -> void:
  var mi := MeshInstance3D.new()
  var c := CylinderMesh.new()
  c.top_radius = r
  c.bottom_radius = r
  c.height = a.distance_to(b)
  c.radial_segments = 8
  c.rings = 1
  mi.mesh = c
  mi.material_override = m
  mi.transform = Transform3D(_align(b - a), (a + b) * 0.5)
  parent.add_child(mi)


func _clear_scene() -> void:
  for n in sim_root.get_children():
    n.queue_free()
  nodes.clear()
  links.clear()
  link_nodes.clear()
  line_node = null
  rig_chassis = null
  rig_steer = null
  rig_head = null
  rig_torso = null
  rig_chest = null
  rig_lever = null
  rig_arm.clear()


func _glb_mesh(mesh_name: String) -> Mesh:
  if glb_root == null:
    return null
  var n := glb_root.find_child(mesh_name, true, false)
  if n is MeshInstance3D:
    return (n as MeshInstance3D).mesh
  return null


func _visual(parent: Node3D, v: Dictionary, col: Color) -> void:
  var t: String = v["t"]
  var mi := MeshInstance3D.new()
  var xf := Transform3D.IDENTITY
  match t:
    "box":
      var b := BoxMesh.new()
      b.size = _v3(v["s"])
      mi.mesh = b
      mi.material_override = _mat(col)
      if v.has("p"):
        xf = Transform3D(_q(v["q"]), _v3(v["p"]))
    "sph":
      var s := SphereMesh.new()
      s.radius = v["r"]
      s.height = 2.0 * v["r"]
      s.radial_segments = 16
      s.rings = 8
      mi.mesh = s
      mi.material_override = _mat(col, 0.3, 0.4)
      xf.origin = _v3(v["p"])
    "cyl":
      var c := CylinderMesh.new()
      c.top_radius = v["r"]
      c.bottom_radius = v["r"]
      c.height = v["l"]
      c.radial_segments = 24
      mi.mesh = c
      mi.material_override = _mat(col, 0.5, 0.4)
      # simulator shafts spin about local Z, Godot cylinders about Y
      xf.basis = Basis(Vector3.RIGHT, PI / 2.0)
    "mesh":
      var m := _glb_mesh(v["name"])
      if m == null:
        return
      mi.mesh = m
    "poly":
      var pts: Array = v["pts"]
      var mat := _mat(col, 0.8, 0.3)
      for i in range(pts.size() - 1):
        _segment(parent, _v3(pts[i]), _v3(pts[i + 1]), v["r"], mat)
      mi.queue_free()
      return
    "plane":
      mi.queue_free()
      return
  mi.transform = xf
  parent.add_child(mi)


func _build_scene(js: String) -> void:
  var d: Dictionary = JSON.parse_string(js)
  _clear_scene()
  scene_kind = d["kind"]
  if scene_kind == "toy":
    var ground := MeshInstance3D.new()
    var gb := BoxMesh.new()
    gb.size = Vector3(30, 30, 0.2)
    ground.mesh = gb
    ground.material_override = _mat(Color(0.35, 0.37, 0.4), 0.0, 0.9)
    ground.position = Vector3(0, 0, -0.1)
    sim_root.add_child(ground)
  for b in d["bodies"]:
    var n := Node3D.new()
    var col := Color(b["col"][0], b["col"][1], b["col"][2])
    for v in b["vis"]:
      _visual(n, v, col)
    sim_root.add_child(n)
    nodes.append(n)
  if d.has("links"):
    links = d["links"]
    for l in links:
      var mi := MeshInstance3D.new()
      var c := CylinderMesh.new()
      c.height = 1.0
      c.radial_segments = 8
      c.top_radius = 1.0
      c.bottom_radius = 1.0
      mi.mesh = c
      var colr := Color(0.55, 0.55, 0.6)
      if l["t"] == "spring":
        colr = Color(0.95, 0.55, 0.1)
      elif l["t"] == "damper":
        colr = Color(0.2, 0.5, 0.9)
      elif l["t"] == "shaft":
        colr = Color(0.72, 0.73, 0.76)
      elif l["t"] == "pot":
        colr = Color(0.16, 0.16, 0.18)
      mi.material_override = _mat(colr, 0.6, 0.3)
      sim_root.add_child(mi)
      link_nodes.append(mi)
  if scene_kind == "car":
    car_info = d["car"]
    _build_driver()
    _build_terrain(d["terrain"])
    _build_track(d["track"])
    # hide the tiny bearing parts unless close up
  _frame_toy()


func _frame_toy() -> void:
  match scene_id:
    1: orbit_dist = 0.9
    2: orbit_dist = 6.0
    3: orbit_dist = 0.9


func _strip(pts: Array, half: float, y: float, c: Color) -> MeshInstance3D:
  var st := SurfaceTool.new()
  st.begin(Mesh.PRIMITIVE_TRIANGLES)
  var n := pts.size()
  for i in range(n):
    var a: Array = pts[i]
    var b: Array = pts[(i + 1) % n]
    var p0 := Vector2(a[0], a[1])
    var p1 := Vector2(b[0], b[1])
    var prev: Array = pts[(i + n - 1) % n]
    var nxt: Array = pts[(i + 2) % n]
    var t0 := (p1 - Vector2(prev[0], prev[1])).normalized()
    var t1 := (Vector2(nxt[0], nxt[1]) - p0).normalized()
    var n0 := Vector2(-t0.y, t0.x) * half
    var n1 := Vector2(-t1.y, t1.x) * half
    var v := [p0 + n0, p0 - n0, p1 + n1, p1 - n1]
    var zz := [float(a[2]), float(a[2]), float(b[2]), float(b[2])]
    var q := [0, 2, 1, 1, 2, 3]
    for k in q:
      st.set_normal(Vector3.BACK)
      st.add_vertex(Vector3(v[k].x, v[k].y, zz[k] + y))
  var mi := MeshInstance3D.new()
  mi.mesh = st.commit()
  var m := _mat(c, 0.0, 0.9)
  m.cull_mode = BaseMaterial3D.CULL_DISABLED
  mi.material_override = m
  return mi


func _build_terrain(t: Dictionary) -> void:
  var nx: int = t["nx"]
  var ny: int = t["ny"]
  var x0: float = t["x0"]
  var y0: float = t["y0"]
  var step: float = t["step"]
  var hs: Array = t["h"]
  var drop := 0.25
  var n := nx * ny
  var verts := PackedVector3Array()
  var norms := PackedVector3Array()
  var cols := PackedColorArray()
  verts.resize(n)
  norms.resize(n)
  cols.resize(n)
  var low := Color(0.26, 0.42, 0.22)
  var high := Color(0.42, 0.36, 0.22)
  for j in range(ny):
    for i in range(nx):
      var h: float = hs[j * nx + i] * 0.1 - drop
      verts[j * nx + i] = Vector3(x0 + i * step, y0 + j * step, h)
      cols[j * nx + i] = low.lerp(
        high, clampf((h + 219.0) / 300.0, 0.0, 1.0) * 0.6)
  for j in range(ny):
    for i in range(nx):
      var il := maxi(i - 1, 0)
      var ir := mini(i + 1, nx - 1)
      var jd := maxi(j - 1, 0)
      var ju := mini(j + 1, ny - 1)
      var dzx: float = (verts[j * nx + ir].z - verts[j * nx + il].z) \
        / ((ir - il) * step)
      var dzy: float = (verts[ju * nx + i].z - verts[jd * nx + i].z) \
        / ((ju - jd) * step)
      norms[j * nx + i] = Vector3(-dzx, -dzy, 1.0).normalized()
  var idx := PackedInt32Array()
  idx.resize((nx - 1) * (ny - 1) * 6)
  var k := 0
  for j in range(ny - 1):
    for i in range(nx - 1):
      var p00 := j * nx + i
      var p10 := p00 + 1
      var p01 := p00 + nx
      var p11 := p01 + 1
      # clockwise seen from above, the front face in Godot
      idx[k] = p01
      idx[k + 1] = p11
      idx[k + 2] = p00
      idx[k + 3] = p00
      idx[k + 4] = p11
      idx[k + 5] = p10
      k += 6
  var arrays := []
  arrays.resize(Mesh.ARRAY_MAX)
  arrays[Mesh.ARRAY_VERTEX] = verts
  arrays[Mesh.ARRAY_NORMAL] = norms
  arrays[Mesh.ARRAY_COLOR] = cols
  arrays[Mesh.ARRAY_INDEX] = idx
  var mesh := ArrayMesh.new()
  mesh.add_surface_from_arrays(Mesh.PRIMITIVE_TRIANGLES, arrays)
  var mi := MeshInstance3D.new()
  mi.mesh = mesh
  var m := StandardMaterial3D.new()
  m.vertex_color_use_as_albedo = true
  m.roughness = 1.0
  mi.material_override = m
  sim_root.add_child(mi)


func _build_track(t: Dictionary) -> void:
  var centre: Array = t["centre"]
  var w: float = t["width"]
  sim_root.add_child(_strip(centre, w * 0.5 + 1.0, 0.004,
    Color(0.5, 0.5, 0.5)))
  sim_root.add_child(_strip(centre, w * 0.5, 0.01, Color(0.17, 0.17, 0.19)))
  sim_root.add_child(_strip(centre, 0.12, 0.02, Color(0.85, 0.85, 0.85)))
  line_node = _strip(t["line"], 0.1, 0.03, Color(1.0, 0.85, 0.1))
  line_node.visible = false
  sim_root.add_child(line_node)


# ------------------------------------------------------------ frames


func _push_snapshot(f: PackedByteArray) -> void:
  var count := f.decode_u32(9)
  var o := 13
  var sn := {"t": f.decode_double(1), "pos": [], "rot": [], "act": []}
  for i in range(mini(count, nodes.size())):
    sn["act"].append(f.decode_u8(o))
    sn["pos"].append(Vector3(f.decode_float(o + 1), f.decode_float(o + 5),
      f.decode_float(o + 9)))
    # quaternion is stored w, x, y, z after the position
    sn["rot"].append(Quaternion(f.decode_float(o + 17),
      f.decode_float(o + 21), f.decode_float(o + 25),
      f.decode_float(o + 13)).normalized())
    o += BODY_BYTES
  for i in range(TEL_COUNT):
    tel[i] = f.decode_float(o + 4 * i)
  # a reset or scene change sends time backwards: start over
  if not snaps.is_empty() and sn["t"] < snaps[-1]["t"]:
    snaps.clear()
  var wall := Time.get_ticks_msec() / 1000.0
  if not snaps.is_empty() and last_arr_wall > 0.0:
    var dw := wall - last_arr_wall
    var ds: float = sn["t"] - last_arr_t
    if dw > 1e-4 and ds > 0.0:
      # how fast sim time runs against the wall clock, smoothed
      rate = lerpf(rate, clampf(ds / dw, 0.05, 2.0), 0.02)
  last_arr_t = sn["t"]
  last_arr_wall = wall
  snaps.append(sn)
  while snaps.size() > 8:
    snaps.pop_front()


# Frames arrive in uneven bursts. Draw the world slightly in the past and
# blend between the two snapshots around that time so motion stays smooth.
func _play_snapshots(dt: float) -> void:
  if snaps.is_empty():
    return
  var want: float = snaps[-1]["t"] - 0.05
  if snaps.size() == 1 or absf(want - render_t) > 0.5:
    render_t = want
  else:
    # advance at the sim's own pace, nudged to hold a small buffer
    render_t += dt * (rate + 2.0 * (want - render_t))
  if render_t >= snaps[-1]["t"]:
    diag_starve += 1
  render_t = minf(render_t, snaps[-1]["t"])
  var i := snaps.size() - 1
  while i > 0 and snaps[i - 1]["t"] > render_t:
    i -= 1
  var a: Dictionary = snaps[maxi(i - 1, 0)]
  var b: Dictionary = snaps[i]
  var span: float = b["t"] - a["t"]
  var k := 1.0
  if span > 1e-6:
    k = clampf((render_t - a["t"]) / span, 0.0, 1.0)
  for n in range(a["pos"].size()):
    var p: Vector3 = a["pos"][n].lerp(b["pos"][n], k)
    var q: Quaternion = a["rot"][n].slerp(b["rot"][n], k)
    nodes[n].transform = Transform3D(Basis(q), p)
    nodes[n].visible = b["act"][n] != 0 or n == 0


func _build_driver() -> void:
  rig_chassis = nodes[int(car_info["chassis"])]
  var white := _mat(Color(0.9, 0.9, 0.88), 0.0, 0.7)
  steer_unwrapped = 0.0
  steer_prev = 0.0
  hand_disp = [0.0, 0.0]
  hand_shift = [0.0, 0.0]
  head_yaw = 0.0
  head_pitch = 0.0
  head_roll = 0.0
  acc_f = Vector3.ZERO
  rig_started = false
  lever_pitch = 0.0
  lever_roll = 0.0
  last_gear = 1
  shift_t = -1.0
  rig_time = 0.0
  rig_steer = _pivot_with("steer_rim")
  rig_head = _pivot_with("driver_head")
  rig_lever = _pivot_with("gear_lever")
  rig_torso = Node3D.new()
  rig_chest = _mesh_node("driver_torso")
  rig_torso.add_child(rig_chest)
  rig_chassis.add_child(rig_torso)
  for side in range(2):
    var parts: Array = []
    for k in range(4):
      var mi := MeshInstance3D.new()
      if k < 2:
        # tapered sleeve: thick at the start, thinner towards the far end
        var c := CylinderMesh.new()
        c.height = 1.0
        c.top_radius = 0.80 if k == 0 else 0.78
        c.bottom_radius = 1.0
        c.radial_segments = 14
        mi.mesh = c
        mi.material_override = white
      elif k == 2:
        var sp := SphereMesh.new()
        sp.radius = 1.0
        sp.height = 2.0
        sp.radial_segments = 16
        sp.rings = 8
        mi.mesh = sp
        mi.material_override = white
      else:
        mi.mesh = _glb_mesh("driver_glove_L" if side == 0 else "driver_glove_R")
      rig_chassis.add_child(mi)
      parts.append(mi)
    rig_arm.append(parts)


## A MeshInstance3D showing one glb mesh (empty if the mesh is missing)
func _mesh_node(mesh_name: String) -> MeshInstance3D:
  var mi := MeshInstance3D.new()
  mi.mesh = _glb_mesh(mesh_name)
  return mi


## A pivot node under the chassis carrying one glb mesh
func _pivot_with(mesh_name: String) -> Node3D:
  var n := Node3D.new()
  n.add_child(_mesh_node(mesh_name))
  rig_chassis.add_child(n)
  return n


func _place_seg(mi: MeshInstance3D, a: Vector3, b: Vector3, r: float) -> void:
  var bs := _align(b - a) * Basis.from_scale(Vector3(r, a.distance_to(b), r))
  mi.transform = Transform3D(bs, (a + b) * 0.5)


## Two bone inverse kinematics: elbow for a shoulder and a hand target
func _elbow(sh: Vector3, hand: Vector3, sy: float,
           fore: float = ARM_FORE, rest: float = 0.0) -> Vector3:
  var d := hand - sh
  var dl := clampf(d.length(), absf(ARM_UP - fore) + 0.01,
                   ARM_UP + fore - 0.005)
  var dir := d.normalized()
  var a := (ARM_UP * ARM_UP - fore * fore + dl * dl) / (2.0 * dl)
  var hgt := sqrt(maxf(ARM_UP * ARM_UP - a * a, 0.0))
  var pole := Vector3(-0.2, sy * 0.7, -0.5)
  # a resting arm on the lever puts the elbow nearly straight up, which
  # keeps the forearm clear of the cockpit wall, the leg and the wheel
  var up := (Vector3(0, 0, 1) - dir * dir.z).normalized()
  var rest_pole := up * cos(REST_ELBOW) + dir.cross(up) * sin(REST_ELBOW)
  pole -= dir * pole.dot(dir)
  pole = pole.normalized().lerp(rest_pole, rest)
  return sh + dir * a + pole.normalized() * hgt


func _update_driver(dt: float) -> void:
  if rig_chassis == null or not is_instance_valid(rig_chassis) \
      or scene_kind != "car":
    return
  rig_time += dt
  # steering wheel angle: the pinion angle about the chassis up axis,
  # unwrapped because the wheel turns almost two full turns lock to lock
  var sb: Node3D = nodes[int(car_info["steer_body"])]
  var rel := rig_chassis.transform.basis.inverse() * sb.transform.basis
  var raw := atan2(rel.x.y, rel.x.x)
  steer_unwrapped += wrapf(raw - steer_prev, -PI, PI)
  steer_prev = raw
  var th := steer_unwrapped
  var tilt := Basis(Vector3.UP, deg_to_rad(STEER_TILT))
  rig_steer.transform = Transform3D(tilt * Basis(Vector3.BACK, th),
                                    STEER_POS)
  # inertia of the body: lateral and longitudinal acceleration
  var k6 := minf(1.0, 6.0 * dt)
  var pos := rig_chassis.transform.origin
  var vel := rig_chassis.transform.basis.inverse() * (pos - prev_pos)
  if dt > 0.0001:
    vel /= dt
    if rig_started:
      acc_f = acc_f.lerp((vel - prev_vel) / dt, minf(1.0, 5.0 * dt))
  prev_pos = pos
  prev_vel = vel
  rig_started = true
  var a_lat := clampf(acc_f.y, -20.0, 20.0)
  var a_lon := clampf(acc_f.x, -20.0, 20.0)
  # torso: leans out of corners, rocks under braking, breathes
  var t_roll := a_lat * 0.0045
  var t_pitch := -a_lon * 0.0030
  var tb := Basis(Vector3.UP, t_pitch) * Basis(Vector3.RIGHT, t_roll)
  rig_torso.transform = Transform3D(tb, HIP)
  var breath := 1.0 + 0.006 * sin(rig_time * 1.7)
  rig_chest.transform = Transform3D(
      Basis.from_scale(Vector3(1.0, 1.0, breath)), Vector3.ZERO)
  # the head looks into the corner and rides the torso, plus its own lag
  var target := clampf(th * 0.07, -0.45, 0.45)
  head_yaw += (target - head_yaw) * k6
  head_roll += (a_lat * 0.011 - head_roll) * k6
  head_pitch += (-a_lon * 0.009 - head_pitch) * k6
  var hb := Basis(Vector3.BACK, head_yaw) * Basis(Vector3.UP, head_pitch) \
      * Basis(Vector3.RIGHT, head_roll)
  rig_head.transform = rig_torso.transform * Transform3D(
      hb, HEAD_PIVOT - HIP)
  # gear lever follows the gear; a gear change sends the right hand to it
  var g := int(tel[2]) if tel.size() > 2 else 1
  if g != last_gear:
    last_gear = g
    shift_t = 0.0
  # dog-leg gate, seen from the driver: R-2-4 on the forward row and
  # 1-3-5 on the back row, neutral in the middle column. Vector2 is
  # (pitch about Y, roll about X); forward row has positive pitch and the
  # left column negative roll. Index is gear + 1, so reverse comes first
  var gate := [Vector2(0.27, -0.09), Vector2(0.0, 0.0),
               Vector2(-0.27, -0.09), Vector2(0.27, 0.0),
               Vector2(-0.27, 0.0), Vector2(0.27, 0.09),
               Vector2(-0.27, 0.09)]
  var gi := clampi(g + 1, 0, 6)
  var want: Vector2 = gate[gi]
  # the lever only moves once the hand is on it
  var w := 0.0
  if shift_t >= 0.0:
    shift_t += dt
    var u := shift_t / SHIFT_TIME
    if u >= 1.0:
      shift_t = -1.0
    else:
      w = smoothstep(0.0, 0.25, u) * (1.0 - smoothstep(0.70, 1.0, u))
      if u < 0.40:
        want = Vector2(lever_pitch, lever_roll)
  if OS.get_environment("SHIFTDEMO") != "":
    w = 1.0
  # the lever travels out of its row to the neutral line, across to the
  # column of the new gear, then into the row
  var across := absf(lever_roll - want.y) > 0.01
  if across:
    lever_pitch = move_toward(lever_pitch, 0.0, 3.0 * dt)
    if absf(lever_pitch) < 0.04:
      lever_roll = move_toward(lever_roll, want.y, 2.0 * dt)
  else:
    lever_pitch = move_toward(lever_pitch, want.x, 3.0 * dt)
  var lb := Basis(Vector3.UP, lever_pitch) * Basis(Vector3.RIGHT, lever_roll)
  rig_lever.transform = Transform3D(lb, LEVER_BASE)
  var knob := rig_lever.transform * Vector3(0, 0, LEVER_LEN)
  var lever_dir := (lb * Vector3(0, 0, 1)).normalized()
  # hands stay on the rim; past a limit a hand lets go and regrips
  for h in range(2):
    var sy := 1.0 if h == 0 else -1.0
    var gg := th - hand_shift[h]
    if gg > HAND_LIMIT:
      hand_shift[h] += 2.0 * HAND_LIMIT
      gg = th - hand_shift[h]
    elif gg < -HAND_LIMIT:
      hand_shift[h] -= 2.0 * HAND_LIMIT
      gg = th - hand_shift[h]
    hand_disp[h] = move_toward(hand_disp[h], gg, 14.0 * dt)
    var ang := sy * PI * 0.5 + hand_disp[h]
    var hand := STEER_POS + tilt * (
        STEER_R * Vector3(cos(ang), sin(ang), 0.0))
    var tan_ := (tilt * Vector3(-sin(ang), cos(ang), 0.0)).normalized()
    # like Senna in 1990, the right hand rests on the lever beside the
    # knee while the wheel is near straight, and goes back to the rim
    # in the corners; a gear change takes it there at any angle
    var wl := 0.0
    if h == 1:
      wl = maxf(w, 1.0 - smoothstep(0.3, 0.8, absf(th)))
    if wl > 0.0:
      hand = hand.lerp(knob, wl)
      tan_ = tan_.lerp(lever_dir, wl).normalized()
    var sh: Vector3 = rig_torso.transform * (
        Vector3(SHOULDER.x, sy * SHOULDER.y, SHOULDER.z) - HIP)
    # the forearm aims at the wrist, which sits inside the glove cuff on
    # the cuff axis, so sleeve and gauntlet meet without a kink
    var zc0 := sh - hand
    zc0 = (zc0 - tan_ * zc0.dot(tan_)).normalized()
    var elbow := _elbow(sh, hand + zc0 * WRIST_LEN, sy,
                        ARM_FORE - WRIST_LEN, 1.0 if h == 1 else 0.0)
    var parts: Array = rig_arm[h]
    var wr := elbow - hand
    wr -= tan_ * wr.dot(tan_)
    var zc := wr.normalized()
    var yc := zc.cross(tan_)
    var wrist := hand + zc * WRIST_LEN
    _place_seg(parts[0], sh, elbow, 0.040)
    _place_seg(parts[1], elbow, wrist, 0.033)
    parts[2].transform = Transform3D(Basis.from_scale(Vector3.ONE * 0.041),
                                     elbow)
    parts[3].transform = Transform3D(Basis(tan_, yc, zc), hand)


func _update_links() -> void:
  for i in range(links.size()):
    var l: Dictionary = links[i]
    var a: Node3D = nodes[int(l["a"])]
    var b: Node3D = nodes[int(l["b"])]
    var pa := a.transform * _v3(l["la"])
    var pb := b.transform * _v3(l["lb"])
    var len := pa.distance_to(pb)
    var r := 0.012
    if l["t"] == "spring":
      r = 0.03
    elif l["t"] == "damper":
      r = 0.02
    elif l["t"] == "shaft":
      r = 0.018
    elif l["t"] == "pot":
      r = 0.034
    # a link may cover only the first fraction f of the way from a to b
    var f := float(l.get("f", 1.0))
    if l["t"] == "pot":
      pb = pa + (pb - pa) * f
      len *= f
    var bs := _align(pb - pa) * Basis.from_scale(Vector3(r, len, r))
    link_nodes[i].transform = Transform3D(bs, (pa + pb) * 0.5)


func _unhandled_input(ev: InputEvent) -> void:
  if ev is InputEventMouseMotion:
    var m := ev as InputEventMouseMotion
    if m.button_mask & (MOUSE_BUTTON_MASK_LEFT | MOUSE_BUTTON_MASK_RIGHT):
      look_yaw -= m.relative.x * 0.005
      look_pitch = clampf(look_pitch + m.relative.y * 0.005, 0.03, 1.45)
  elif ev is InputEventMouseButton and ev.pressed:
    var b := ev as InputEventMouseButton
    if b.button_index == MOUSE_BUTTON_WHEEL_UP:
      look_dist = maxf(2.5, look_dist * 0.92)
    elif b.button_index == MOUSE_BUTTON_WHEEL_DOWN:
      look_dist = minf(30.0, look_dist * 1.08)
    elif b.button_index == MOUSE_BUTTON_MIDDLE:
      look_yaw = 0.0
      look_pitch = 0.33
      look_dist = 6.9
  elif ev is InputEventKey and ev.pressed and ev.keycode == KEY_V:
    look_yaw = 0.0
    look_pitch = 0.33
    look_dist = 6.9


func _update_camera(dt: float) -> void:
  if OS.get_environment("CLOSE") != "" and scene_kind == "car" \
      and nodes.size() > 0:
    var c: Node3D = nodes[int(car_info["chassis"])]
    var b := c.transform.basis
    var o := c.transform.origin
    var off := Vector3(1.95, 1.35, 0.45)
    if OS.get_environment("CLOSE") == "2":
      off = Vector3(2.2, -0.05, 0.35)
    cam.global_position = sim_root.transform * (o + b * off)
    cam.look_at(sim_root.transform * (o + b * Vector3(1.2, 0.55, 0.32)), Vector3.UP)
    return
  if OS.get_environment("VIEW") != "" and scene_kind == "car" \
      and nodes.size() > 0:
    # test hook: VIEW="ox,oy,oz,tx,ty,tz" in chassis coordinates
    var v := OS.get_environment("VIEW").split(",")
    var c2: Node3D = nodes[int(car_info["chassis"])]
    var q := c2.transform
    var po := Vector3(float(v[0]), float(v[1]), float(v[2]))
    var pt := Vector3(float(v[3]), float(v[4]), float(v[5]))
    cam.global_position = sim_root.transform * (q * po)
    cam.look_at(sim_root.transform * (q * pt), Vector3.UP)
    cam.near = 0.05
    return
  if OS.get_environment("OVERVIEW") != "" and scene_kind == "car":
    cam.far = 20000.0
    cam.global_position = sim_root.transform * Vector3(0, -7500, 3200)
    cam.look_at(sim_root.transform * Vector3(0, -300, -100), Vector3.UP)
    return
  if scene_kind == "car" and car_info.has("chassis") and nodes.size() > 0:
    var ch: Node3D = nodes[int(car_info["chassis"])]
    var fwd := ch.transform.basis * Vector3.RIGHT
    var yaw := atan2(fwd.y, fwd.x)
    cam_yaw = lerp_angle(cam_yaw, yaw, 1.0 - exp(-3.0 * dt))
    var back := Vector3(cos(cam_yaw), sin(cam_yaw), 0.0)
    var target := ch.transform.origin + Vector3(0, 0, 0.5)
    # the camera is rigidly tied to the car in x and y so the car never
    # drifts off centre at speed; only heading and height are smoothed
    cam_z = lerpf(cam_z, target.z, 1.0 - exp(-4.0 * dt))
    var oy := cam_yaw + look_yaw
    var ob := Vector3(cos(oy), sin(oy), 0.0)
    var want := target - ob * (look_dist * cos(look_pitch))
    want.z = cam_z + 0.5 + look_dist * sin(look_pitch)
    cam_pos = want
    var gp := sim_root.transform * cam_pos
    var gt := sim_root.transform * Vector3(target.x, target.y, cam_z + 0.5)
    cam.global_position = gp
    cam.look_at(gt, Vector3.UP)
  else:
    if Input.is_key_pressed(KEY_LEFT):
      orbit -= dt
    if Input.is_key_pressed(KEY_RIGHT):
      orbit += dt
    if Input.is_key_pressed(KEY_UP):
      orbit_dist = maxf(0.4, orbit_dist - dt)
    if Input.is_key_pressed(KEY_DOWN):
      orbit_dist += dt
    var tgt := Vector3(0, 0, 0.25 if scene_id != 2 else 0.5)
    var pos := tgt + Vector3(cos(orbit), sin(orbit), 0.6) * orbit_dist
    cam.global_position = sim_root.transform * pos
    cam.look_at(sim_root.transform * tgt, Vector3.UP)


func _update_hud() -> void:
  var names := ["Auto", "Assist", "Manual"]
  var phases := ["standing", "launch", "drive", "shift"]
  var g := int(tel[2])
  var gs := "N" if g == 0 else ("R" if g < 0 else str(g))
  hud.text = (
    "%3.0f km/h   %5.0f rpm   gear %s\n" % [tel[0] * 3.6, tel[1], gs]
    + "mode %s   hubs: %s   driver: %s\n" % [
      names[clampi(int(tel[7]), 0, 2)],
      "steel balls" if tel[8] < 0.5 else "hinge (LOD)",
      phases[clampi(int(tel[17]), 0, 3)]]
    + "lap %d   %.1f s   last %.1f   best %.1f\n" % [
      int(tel[9]), tel[10], tel[11], tel[12]]
    + "throttle %.0f%%  brake %.0f%%  clutch %.0f%%   sim x%.2f\n" % [
      tel[3] * 100, tel[4] * 100, tel[6] * 100, tel[14]]
    + "1 Auto  2 Assist  3 Manual  F1-F4 scenes  R reset  Space action"
  )


# test hook: SHOT=/path.png captures the screen after SHOT_FRAMES frames
var shot_frames := 0


func _shot_hook() -> void:
  var path := OS.get_environment("SHOT")
  if path == "":
    return
  if scene_kind == "":
    return
  shot_frames += 1
  var want := int(OS.get_environment("SHOT_FRAMES"))
  if shot_frames == want:
    get_viewport().get_texture().get_image().save_png(path)
    get_tree().quit()


func _engine_sound() -> void:
  if synth == null or scene_kind != "car":
    return
  var n := synth.get_frames_available()
  var rpm_t := maxf(tel[1], 600.0)
  var load_t := 0.35 + 0.65 * tel[3]
  for i in range(n):
    # smooth the slow inputs per sample so nothing steps
    rpm_s = lerpf(rpm_s, rpm_t, 0.0006)
    load_s = lerpf(load_s, load_t, 0.0008)
    # one engine cycle (two crank turns) is phase 0..1; every component
    # below is a whole multiple of it, so the wave is continuous at the wrap
    phase = fmod(phase + rpm_s / 120.0 / MIX_RATE, 1.0)
    var s := 0.5 * sin(TAU * phase) + 0.8 * sin(TAU * phase * 2.0 + 0.4)
    s += 0.5 * sin(TAU * phase * 4.0 + 1.1)
    for k in range(1, 5):
      s += sin(TAU * phase * 8.0 * k + 0.7 * k) / pow(float(k), 1.6)
    noise_lp = lerpf(noise_lp, randf() * 2.0 - 1.0, 0.1)
    s += noise_lp * 0.3 * load_s
    s = tanh(s * 0.8)
    var cutoff := clampf(0.04 + rpm_s / 60000.0, 0.04, 0.2)
    lp = lerpf(lp, s, cutoff)
    lp2 = lerpf(lp2, lp, cutoff)
    var v := clampf(lp2 * (0.14 + 0.26 * load_s) * 2.6, -0.9, 0.9)
    synth.push_frame(Vector2(v, v))
