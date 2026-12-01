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
var fine_material: ShaderMaterial = null
# every material the ground is drawn with
var ground_materials: Array[ShaderMaterial] = []
# the ground of the scene about to arrive
var next_ground := PackedByteArray()
var show_line := false

# driver rig under the chassis node: a wheel that turns with the steering
# pinion, a head that looks into the corner and arms posed by two bone IK
const Arm := preload("res://driver_arm.gd")
# the torso's own shoulder, the ball that moves with the shoulder joint:
# where it sits from the joint, and its size
const SHOULDER_BALL := Vector3(0.0, -0.020, 0.010)
const SHOULDER_BALL_R := 0.070
const SHIFT_TIME := 1.1
var rig_chassis: Node3D = null
var rig_steer: Node3D = null
var rig_head: Node3D = null
var rig_arm: Array = []
var steer_unwrapped := 0.0
var steer_prev := 0.0
# each hand's hold on the rim and, the right one, its way to the lever
var hand_state: Array[Dictionary] = [{}, {}]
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
# a light from below, on only while the camera is under the horizon: the sun
# alone leaves the car's underside too dark to look over
var belly_light := DirectionalLight3D.new()
var cam_pos := Vector3.ZERO
var cam_yaw := 0.0
var cam_z := 0.0
# mouse look for the chase camera: orbit angle, elevation, distance
var look_yaw := 0.0
var look_pitch := 0.33
# the camera goes from nearly straight above to nearly straight below
const LOOK_LOWEST := -1.4
const LOOK_HIGHEST := 1.45
# below this elevation the camera comes to swing round the car itself, not
# a point above it, over the next LOOK_SINK radians
const LOOK_LEVEL := 0.03
const LOOK_SINK := 0.35
# what the ground makes way for: half sizes of an ellipsoid round the body,
# its middle in the car's frame, and of one round each wheel
const BODY_AT := Vector3(0.0, 0.0, 0.10)
const BODY_SIZE := Vector3(2.30, 0.55, 0.36)
const WHEEL_SIZE := Vector3(0.42, 0.24, 0.32)
const BELLY_LIGHT := 0.8
var look_dist := 6.9
var orbit := 0.6
var orbit_dist := 2.0
var hud := Label.new()
# the aerial photos' licence asks for this wherever they are shown: it is on
# screen whenever the photo tarmac is, so screenshots carry it too
var tarmac_credit := Label.new()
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


func _ready() -> void:
  # straight up, with no shadows of its own
  belly_light.rotation_degrees = Vector3(90.0, 0.0, 0.0)
  belly_light.visible = false
  add_child(belly_light)
  tel.resize(TEL_COUNT)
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
  tarmac_credit.visible = false
  tarmac_credit.add_theme_font_size_override("font_size", 12)
  tarmac_credit.add_theme_color_override("font_outline_color", Color.BLACK)
  tarmac_credit.add_theme_constant_override("outline_size", 4)
  tarmac_credit.horizontal_alignment = HORIZONTAL_ALIGNMENT_RIGHT
  # held to the bottom right corner, growing up and to the left
  tarmac_credit.set_anchors_preset(Control.PRESET_BOTTOM_RIGHT)
  tarmac_credit.grow_horizontal = Control.GROW_DIRECTION_BEGIN
  tarmac_credit.grow_vertical = Control.GROW_DIRECTION_BEGIN
  tarmac_credit.offset_left = -10.0
  tarmac_credit.offset_right = -10.0
  tarmac_credit.offset_top = -8.0
  tarmac_credit.offset_bottom = -8.0
  layer.add_child(tarmac_credit)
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


# one-box: the file read here is the file the physics core reads. Godot's
# imported copy is never used, it can be stale or carry its own simpler
# levels of detail
func _load_glb() -> void:
  var doc := GLTFDocument.new()
  var state := GLTFState.new()
  var path := ProjectSettings.globalize_path("res://car.glb")
  if doc.append_from_file(path, state) != OK:
    _fail("cannot read the car model " + path)
    return
  glb_root = doc.generate_scene(state)
  Arm.use_model(glb_root)


# a car that is only partly drawn must not drive
func _fail(why: String) -> void:
  push_error(why)
  printerr(why)
  get_tree().quit(1)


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
      hud.text = "Connected. The server is building the track, about 15 s..."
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
  _update_ground_view()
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
    elif payload[0] == 2:
      next_ground = payload.slice(1)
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
      show_line = not show_line
      if fine_material != null:
        fine_material.set_shader_parameter("show_line", show_line)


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
  # shown again only with the photo tarmac
  tarmac_credit.visible = false
  for n in sim_root.get_children():
    n.queue_free()
  nodes.clear()
  links.clear()
  link_nodes.clear()
  fine_material = null
  ground_materials.clear()
  # poses and frames of the old scene must not move the new one
  snaps.clear()
  latest_frame = PackedByteArray()
  rig_chassis = null
  rig_steer = null
  rig_head = null
  rig_torso = null
  rig_chest = null
  rig_lever = null
  rig_arm.clear()


func _glb_mesh(mesh_name: String) -> Mesh:
  if glb_root != null:
    var n := glb_root.find_child(mesh_name, true, false)
    if n is MeshInstance3D:
      return (n as MeshInstance3D).mesh
  _fail("the car model has no mesh " + mesh_name)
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
      # round enough that the drawn side stays within 0.3 mm of the circle
      # the ground meets
      c.radial_segments = 24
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
    if next_ground.is_empty():
      _fail("a car scene arrived without its ground")
      return
    _build_ground(next_ground)
    next_ground = PackedByteArray()
    # hide the tiny bearing parts unless close up
  _frame_toy()


func _frame_toy() -> void:
  match scene_id:
    1: orbit_dist = 0.9
    2: orbit_dist = 6.0
    3: orbit_dist = 0.9


# one-box: the ground drawn is the ground simulated. The core sends its own
# nodes (core/src/ground_wire.rs). Chunks far from the road hold only 4 m
# cells and are drawn by moving one shared grid to the node heights; the
# others come as finished meshes with the paint on their nodes, which also
# sets the grip. Nothing is hidden or laid over anything else
const GROUND_COMMON := """
uniform vec3 shoulder : source_color = vec3(0.50, 0.49, 0.46);
uniform vec3 verge : source_color = vec3(0.26, 0.42, 0.22);
uniform vec3 wild_low : source_color = vec3(0.31, 0.39, 0.19);
uniform vec3 wild_high : source_color = vec3(0.42, 0.36, 0.22);

vec3 wild(float z) {
  return mix(wild_low, wild_high,
    clamp((z + 219.0) / 300.0, 0.0, 1.0) * 0.6);
}

// Ground that lies between the camera and the car is let through, so that
// the car can be seen from below the ground and through a rise in it. The
// rest is drawn as ever, from either side. This is only how it is drawn:
// the ground the car stands on is the core's. The car is stood for here by
// an ellipsoid round the body and one round each wheel, in its own frame
uniform bool see_through = false;
uniform mat4 into_car;
uniform vec3 eye;
uniform vec3 shape_at[5];
uniform vec3 shape_size[5];
varying vec3 spot;

// 0 where nothing of the car is behind the point p, 1 where p hides it
float hides_car(vec3 p) {
  vec3 ray = p - eye;
  float most = 0.0;
  for (int i = 0; i < 5; i++) {
    vec3 e = (eye - shape_at[i]) / shape_size[i];
    vec3 d = ray / shape_size[i];
    // where along the ray, 1 at p, it passes nearest the shape's middle
    float t = -dot(e, d) / dot(d, d);
    float behind = (t - 1.0) * length(ray);
    float off = length(e + d * t);
    most = max(most, smoothstep(0.0, 0.1, behind)
      * (1.0 - smoothstep(1.0, 1.12, off)));
  }
  return most;
}

// whole pixels are left out in a fixed pattern, so that the ground stays an
// ordinary solid surface where nothing is let through
const int PATTERN[16] = { 0, 8, 2, 10, 12, 4, 14, 6, 3, 11, 1, 9, 15, 7,
  13, 5 };

bool left_out(float much, vec2 pixel) {
  ivec2 at = ivec2(mod(pixel, 4.0));
  return much > (float(PATTERN[at.y * 4 + at.x]) + 0.5) / 16.0;
}
"""

const COARSE_SHADER := """
shader_type spatial;
render_mode cull_disabled;
uniform sampler2D heights : filter_nearest, repeat_disable;
uniform vec2 corner;
uniform float cell;
uniform vec2 nodes;
instance uniform vec2 chunk;
varying float height;
%s
float node(ivec2 at) {
  return texelFetch(heights, clamp(at, ivec2(0), ivec2(nodes) - 1), 0).r;
}

void vertex() {
  ivec2 n = clamp(ivec2(VERTEX.xy + chunk + 0.5), ivec2(0),
    ivec2(nodes) - 1);
  float z = node(n);
  VERTEX = vec3(corner + vec2(n) * cell, z);
  NORMAL = normalize(vec3(
    node(n - ivec2(1, 0)) - node(n + ivec2(1, 0)),
    node(n - ivec2(0, 1)) - node(n + ivec2(0, 1)),
    2.0 * cell));
  height = z;
  spot = (MODEL_MATRIX * vec4(VERTEX, 1.0)).xyz;
}

void fragment() {
  if (see_through && !IN_SHADOW_PASS && left_out(
      hides_car((into_car * vec4(spot, 1.0)).xyz), FRAGCOORD.xy)) {
    discard;
  }
  ALBEDO = wild(height);
  ROUGHNESS = 0.95;
}
"""

const FINE_SHADER := """
shader_type spatial;
render_mode cull_disabled;
uniform float road_half;
uniform float shoulder_width;
uniform float verge_width;
uniform bool show_line = false;
uniform vec3 paint : source_color = vec3(0.80, 0.80, 0.77);
uniform vec3 guide : source_color = vec3(1.0, 0.85, 0.1);
// the tarmac's picture: aerial photos of the real road, unrolled along the
// lap (data/tarmac.py), in layers laid end to end. Only how it looks: the
// grip is the core's
uniform sampler2DArray tarmac_photo : source_color,
  filter_linear_mipmap_anisotropic, repeat_disable;
// layers, columns of the lap each holds, spare columns at each end, and
// the columns across a whole layer
uniform vec4 tarmac_cut;
// the white edge lines: their middle in from the road's edge, their width
uniform vec2 edge_line;
varying float height;
varying vec2 lap_turn;
%s
void vertex() {
  height = VERTEX.z;
  lap_turn = CUSTOM0.xy;
  spot = (MODEL_MATRIX * vec4(VERTEX, 1.0)).xyz;
}

// 1 where v is below edge, blended over one pixel. The blend is never wider
// than half a metre, so that a far pixel cannot pull in a zone from afar
float below(float v, float edge) {
  float w = clamp(fwidth(v), 0.0001, 0.5);
  return 1.0 - smoothstep(edge - 0.5 * w, edge + 0.5 * w, v);
}

// a steady made up number, 0 to 1, for each whole cell; no sines, which
// lose their sense at large numbers
float speck(vec2 at) {
  vec3 p = fract(vec3(at.xyx) * 0.1031);
  p += dot(p, p.yzx + 33.33);
  return fract((p.x + p.y) * p.z);
}

// smooth noise, -0.5 to 0.5, in cells of one unit
float rough_noise(vec2 at) {
  vec2 i = floor(at);
  vec2 f = fract(at);
  f = f * f * (3.0 - 2.0 * f);
  return mix(mix(speck(i), speck(i + vec2(1.0, 0.0)), f.x),
    mix(speck(i + vec2(0.0, 1.0)), speck(i + vec2(1.0, 1.0)), f.x),
    f.y) - 0.5;
}

// the stones in the surface, which photos 20 cm a point cannot hold: made
// up, in two sizes, each fading out before it is finer than the screen's
// picture points
float grain(vec2 where) {
  float fine = max(length(dFdx(where)), length(dFdy(where)));
  vec2 at = mod(where, 60.0);
  float out_of = 0.0;
  out_of += rough_noise(at / 0.012) * (1.0 - smoothstep(0.004, 0.010, fine));
  out_of += rough_noise(at / 0.047) * (1.0 - smoothstep(0.016, 0.040, fine));
  return out_of;
}

// the photo at this place of the lap, side metres left of the middle
vec3 photo(float side) {
  float turn = atan(lap_turn.x, lap_turn.y) / TAU;
  vec2 unit = lap_turn / max(length(lap_turn), 0.0001);
  // how the share of the lap changes across the screen, taken from its
  // sine and cosine, which do not jump where the lap closes
  float dx = (unit.y * dFdx(unit.x) - unit.x * dFdx(unit.y)) / TAU;
  float dy = (unit.y * dFdy(unit.x) - unit.x * dFdy(unit.y)) / TAU;
  float columns = tarmac_cut.x * tarmac_cut.y;
  float u = fract(turn) * columns;
  float layer = min(floor(u / tarmac_cut.y), tarmac_cut.x - 1.0);
  float across_to = road_half - edge_line.x - 0.5 * edge_line.y;
  float v = clamp(0.5 - side / (2.0 * across_to), 0.5 / 64.0,
    1.0 - 0.5 / 64.0);
  float column = u - layer * tarmac_cut.y + tarmac_cut.z;
  vec2 at = vec2(column / tarmac_cut.w, v);
  float per = columns / tarmac_cut.w;
  vec2 gx = vec2(dx * per, -dFdx(side) / (2.0 * across_to));
  vec2 gy = vec2(dy * per, -dFdy(side) / (2.0 * across_to));
  return textureGrad(tarmac_photo, vec3(at, layer), gx, gy).rgb;
}

void fragment() {
  if (see_through && !IN_SHADOW_PASS && left_out(
      hides_car((into_car * vec4(spot, 1.0)).xyz), FRAGCOORD.xy)) {
    discard;
  }
  float away = UV.x;
  float out_by = away - road_half;
  vec3 col = wild(height);
  col = mix(col, verge, below(out_by, verge_width));
  col = mix(col, shoulder, below(out_by, shoulder_width));
  // the photo is read for every point, so that its blend is steady at the
  // road's edge; it is shown only on the road
  // (the grain is laid over every 60 m of ground alike, to keep its
  // numbers small; its slopes are taken before the wrap)
  vec3 road = photo(UV.y) * (1.0 + 0.22 * grain(spot.xz));
  // the white line along each edge, as the photos show it
  road = mix(road, paint, below(
    abs(away - (road_half - edge_line.x)), 0.5 * edge_line.y));
  col = mix(col, road, below(out_by, 0.0));
  // damp and dusty patches hold less and look darker or paler
  col *= clamp(1.0 + 2.5 * (UV2.y - 1.0), 0.55, 1.2);
  if (show_line && away < road_half) {
    col = mix(col, guide, below(abs(UV2.x), 0.10));
  }
  ALBEDO = col;
  ROUGHNESS = 0.95;
}
"""


func _shader_material(code: String) -> ShaderMaterial:
  var shader := Shader.new()
  shader.code = code % GROUND_COMMON
  var m := ShaderMaterial.new()
  m.shader = shader
  return m


const TARMAC_DIR := "res://tarmac/"
var tarmac_layers: Texture2DArray = null
var tarmac_facts: Dictionary = {}


# the tarmac's picture and its figures, made by data/tarmac.py
func _load_tarmac() -> bool:
  if tarmac_layers != null:
    return true
  var facts = JSON.parse_string(
    FileAccess.get_file_as_string(TARMAC_DIR + "tarmac.json"))
  var whole := Image.load_from_file(
    ProjectSettings.globalize_path(TARMAC_DIR + "tarmac.png"))
  if facts == null or whole == null or whole.is_empty():
    _fail("the tarmac picture in godot/tarmac/ cannot be read")
    return false
  # no picture without what its licence asks to be shown with it
  for need in ["credit", "licence_url", "dataset_url"]:
    if str(facts.get(need, "")) == "":
      _fail("the tarmac picture has no %s: it may not be shown" % need)
      return false
  var rows := int(facts["rows"])
  var wide := int(facts["layer_columns"])
  var count := int(facts["layers"])
  if whole.get_width() != wide or whole.get_height() != rows * count:
    _fail("the tarmac picture does not fit its figures")
    return false
  whole.convert(Image.FORMAT_RGB8)
  var held: Array[Image] = []
  for k in range(count):
    var one := whole.get_region(Rect2i(0, k * rows, wide, rows))
    one.generate_mipmaps()
    held.append(one)
  tarmac_layers = Texture2DArray.new()
  if tarmac_layers.create_from_images(held) != OK:
    tarmac_layers = null
    _fail("the tarmac picture's layers cannot be made")
    return false
  tarmac_facts = facts
  return true


# one grid of n by n cells at integer places, split like the physics ground
func _grid_mesh(n: int) -> ArrayMesh:
  var verts := PackedVector3Array()
  verts.resize((n + 1) * (n + 1))
  for j in range(n + 1):
    for i in range(n + 1):
      verts[j * (n + 1) + i] = Vector3(i, j, 0)
  var idx := PackedInt32Array()
  idx.resize(n * n * 6)
  var k := 0
  for j in range(n):
    for i in range(n):
      var p00 := j * (n + 1) + i
      var p10 := p00 + 1
      var p01 := p00 + n + 1
      var p11 := p01 + 1
      # clockwise seen from above, the front face in Godot
      for p in [p01, p11, p00, p00, p11, p10]:
        idx[k] = p
        k += 1
  var arrays := []
  arrays.resize(Mesh.ARRAY_MAX)
  arrays[Mesh.ARRAY_VERTEX] = verts
  arrays[Mesh.ARRAY_INDEX] = idx
  var mesh := ArrayMesh.new()
  mesh.add_surface_from_arrays(Mesh.PRIMITIVE_TRIANGLES, arrays)
  return mesh


func _build_ground(data: PackedByteArray) -> void:
  var nx := data.decode_u32(0)
  var ny := data.decode_u32(4)
  var x0 := data.decode_float(8)
  var y0 := data.decode_float(12)
  var cell := data.decode_float(16)
  var road := data.decode_float(20)
  var shoulder_w := data.decode_float(24)
  var verge_w := data.decode_float(28)
  var chunk := data.decode_u32(32)
  var at := 36
  var h_bytes := data.slice(at, at + 4 * nx * ny)
  at += 4 * nx * ny
  var heights := ImageTexture.create_from_image(Image.create_from_data(
    nx, ny, false, Image.FORMAT_RF, h_bytes))
  var kx := (nx - 1 + chunk - 1) / chunk
  var ky := (ny - 1 + chunk - 1) / chunk
  # for each chunk: lowest node, highest node, 1 if it comes as a mesh
  var spans := data.slice(at, at + 12 * kx * ky).to_float32_array()
  at += 12 * kx * ky

  var coarse := _shader_material(COARSE_SHADER)
  ground_materials.append(coarse)
  coarse.set_shader_parameter("heights", heights)
  coarse.set_shader_parameter("corner", Vector2(x0, y0))
  coarse.set_shader_parameter("cell", cell)
  coarse.set_shader_parameter("nodes", Vector2(nx, ny))
  var grid := _grid_mesh(chunk)
  for q in range(ky):
    for p in range(kx):
      var k := q * kx + p
      if spans[3 * k + 2] > 0.5:
        continue
      var mi := MeshInstance3D.new()
      mi.mesh = grid
      mi.material_override = coarse
      mi.set_instance_shader_parameter("chunk",
        Vector2(p * chunk, q * chunk))
      # the shader moves the grid, so say where it ends up
      var lo: float = spans[3 * k]
      var hi: float = spans[3 * k + 1]
      mi.custom_aabb = AABB(
        Vector3(x0 + p * chunk * cell, y0 + q * chunk * cell, lo),
        Vector3(chunk * cell, chunk * cell, hi - lo + 0.1))
      sim_root.add_child(mi)

  fine_material = _shader_material(FINE_SHADER)
  ground_materials.append(fine_material)
  fine_material.set_shader_parameter("road_half", 0.5 * road)
  fine_material.set_shader_parameter("shoulder_width", shoulder_w)
  fine_material.set_shader_parameter("verge_width", verge_w)
  fine_material.set_shader_parameter("show_line", show_line)
  if not _load_tarmac():
    return
  var pad := float(tarmac_facts["pad"])
  var wide := float(tarmac_facts["layer_columns"])
  fine_material.set_shader_parameter("tarmac_photo", tarmac_layers)
  fine_material.set_shader_parameter("tarmac_cut", Vector4(
    float(tarmac_facts["layers"]), wide - 2.0 * pad, pad, wide))
  fine_material.set_shader_parameter("edge_line", Vector2(
    float(tarmac_facts["line_in"]), float(tarmac_facts["line_wide"])))
  tarmac_credit.text = "Track surface: %s\nLicence: %s\nDataset: %s" % [
    tarmac_facts["credit"], tarmac_facts["licence_url"],
    tarmac_facts["dataset_url"]]
  tarmac_credit.visible = true
  var parts := data.decode_u32(at)
  at += 4
  for _part in range(parts):
    var nv := data.decode_u32(at)
    var ni := data.decode_u32(at + 4)
    at += 8
    var arrays := []
    arrays.resize(Mesh.ARRAY_MAX)
    arrays[Mesh.ARRAY_VERTEX] = data.slice(
      at, at + 12 * nv).to_vector3_array()
    at += 12 * nv
    arrays[Mesh.ARRAY_NORMAL] = data.slice(
      at, at + 12 * nv).to_vector3_array()
    at += 12 * nv
    arrays[Mesh.ARRAY_TEX_UV] = data.slice(
      at, at + 8 * nv).to_vector2_array()
    at += 8 * nv
    arrays[Mesh.ARRAY_TEX_UV2] = data.slice(
      at, at + 8 * nv).to_vector2_array()
    at += 8 * nv
    arrays[Mesh.ARRAY_CUSTOM0] = data.slice(
      at, at + 8 * nv).to_float32_array()
    at += 8 * nv
    arrays[Mesh.ARRAY_INDEX] = data.slice(at, at + 4 * ni).to_int32_array()
    at += 4 * ni
    var mesh := ArrayMesh.new()
    mesh.add_surface_from_arrays(Mesh.PRIMITIVE_TRIANGLES, arrays, [], {},
      Mesh.ARRAY_CUSTOM_RG_FLOAT << Mesh.ARRAY_FORMAT_CUSTOM0_SHIFT)
    var mi := MeshInstance3D.new()
    mi.mesh = mesh
    mi.material_override = fine_material
    sim_root.add_child(mi)
  if at != data.size():
    _fail("the ground message does not add up: %d of %d bytes" % [
      at, data.size()])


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
  for h in range(2):
    hand_state[h] = {"shift": 0.0, "disp": 0.0, "resting": true,
                     "blend": 1.0}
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
  # the legs do not lean with the torso
  var legs := _pivot_with("driver_legs")
  for side in range(2):
    var parts: Array = []
    for k in range(6):
      var mi := MeshInstance3D.new()
      if k == 4:
        var ball := SphereMesh.new()
        ball.radius = 1.0
        ball.height = 2.0
        ball.radial_segments = 24
        ball.rings = 12
        mi.mesh = ball
        mi.material_override = white
      elif k == 5:
        var tube := CylinderMesh.new()
        tube.height = 1.0
        tube.top_radius = 1.0
        tube.bottom_radius = 1.0
        tube.radial_segments = 24
        mi.mesh = tube
        mi.material_override = white
      elif k < 2:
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
  rig_steer.transform = Transform3D(
      Arm.steer_tilt * Basis(Vector3.BACK, th), Arm.steer_pos)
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
  rig_torso.transform = Arm.torso(t_roll, t_pitch)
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
      hb, Arm.head_pivot - Arm.hip)
  # gear lever follows the gear; a gear change sends the right hand to it
  var g := int(tel[2]) if tel.size() > 2 else 1
  if g != last_gear:
    last_gear = g
    shift_t = 0.0
  var gi := clampi(g + 1, 0, 6)
  var want: Vector2 = Arm.GATE[gi]
  # the lever only moves once the hand has had time to reach it
  var shifting := false
  if shift_t >= 0.0:
    shift_t += dt
    var u := shift_t / SHIFT_TIME
    if u >= 1.0:
      shift_t = -1.0
    else:
      shifting = u < 0.75
      if u < 0.40:
        want = Vector2(lever_pitch, lever_roll)
  if OS.get_environment("SHIFTDEMO") != "":
    shifting = true
  # the lever travels out of its row to the neutral line, across to the
  # column of the new gear, then into the row
  var across := absf(lever_roll - want.y) > 0.01
  if across:
    lever_pitch = move_toward(lever_pitch, 0.0, 3.0 * dt)
    if absf(lever_pitch) < 0.04:
      lever_roll = move_toward(lever_roll, want.y, 2.0 * dt)
  else:
    lever_pitch = move_toward(lever_pitch, want.x, 3.0 * dt)
  rig_lever.transform = Transform3D(
      Arm.lever_basis(lever_pitch, lever_roll), Arm.lever_base)
  var held := Arm.lever_hand(lever_pitch, lever_roll)
  # hands stay on the rim; past a limit a hand lets go and regrips
  for h in range(2):
    var sy := 1.0 if h == 0 else -1.0
    var grip := Arm.rim_hand(sy, Arm.step_grip(hand_state[h], th, dt))
    # like Senna in 1990, the right hand rests on the lever beside the
    # knee while the wheel is near straight, and goes back to the rim
    # in the corners; a gear change takes it there at any angle
    if h == 1:
      var wl := Arm.step_lever_hand(hand_state[h], th, shifting, dt)
      if wl > 0.0:
        grip = Arm.reach(grip, held, wl)
    var hand: Vector3 = grip[0]
    var tan_: Vector3 = grip[1]
    var rest := Arm.shoulder_on(rig_torso.transform, sy)
    var arm := Arm.solve(rest, hand, tan_, sy)
    if not arm["reached"]:
      push_error("the driver cannot reach with arm %d" % h)
    var sh: Vector3 = arm["shoulder"]
    var elbow: Vector3 = arm["elbow"]
    var zc: Vector3 = arm["cuff"]
    var yc := zc.cross(tan_)
    var parts: Array = rig_arm[h]
    _place_seg(parts[0], sh, elbow, 0.040)
    _place_seg(parts[1], elbow, arm["wrist"], 0.033)
    parts[2].transform = Transform3D(Basis.from_scale(Vector3.ONE * 0.041),
                                     elbow)
    parts[3].transform = Transform3D(Basis(tan_, yc, zc), hand)
    # the torso's shoulder goes with the joint: a ball where it is now, and
    # a tube from where the torso mesh has its own, so no gap can open
    var ball := rig_torso.transform.basis * Vector3(
        SHOULDER_BALL.x, sy * SHOULDER_BALL.y, SHOULDER_BALL.z)
    var from := rest + ball
    var to: Vector3 = sh + ball
    parts[4].transform = Transform3D(
        Basis.from_scale(Vector3.ONE * SHOULDER_BALL_R), to)
    parts[5].visible = from.distance_to(to) > 1.0e-4
    if parts[5].visible:
      _place_seg(parts[5], from, to, SHOULDER_BALL_R)


func _update_links() -> void:
  for i in range(links.size()):
    var l: Dictionary = links[i]
    var a: Node3D = nodes[int(l["a"])]
    var b: Node3D = nodes[int(l["b"])]
    var pa := a.transform * _v3(l["la"])
    var pb := b.transform * _v3(l["lb"])
    var len := pa.distance_to(pb)
    # the core says how thick: ground contact uses the same number
    var r := float(l["r"])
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
      look_pitch = clampf(look_pitch + m.relative.y * 0.005, LOOK_LOWEST,
                          LOOK_HIGHEST)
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
    var sink := smoothstep(0.0, 1.0, clampf(
        (LOOK_LEVEL - look_pitch) / LOOK_SINK, 0.0, 1.0))
    var middle := cam_z + 0.5 - 0.9 * sink
    belly_light.visible = sink > 0.0
    belly_light.light_energy = BELLY_LIGHT * sink
    want.z = middle + look_dist * sin(look_pitch)
    cam_pos = want
    var gp := sim_root.transform * cam_pos
    var gt := sim_root.transform * Vector3(target.x, target.y, middle)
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


## Tell the ground where the camera and the car are, so that it can make
## way between them
func _update_ground_view() -> void:
  if scene_kind != "car" or rig_chassis == null:
    return
  var at := PackedVector3Array([BODY_AT])
  var size := PackedVector3Array([BODY_SIZE])
  var into_chassis := rig_chassis.transform.affine_inverse()
  for k in car_info["wheels"]:
    at.append(into_chassis * nodes[int(k)].transform.origin)
    size.append(WHEEL_SIZE)
  var into_car := rig_chassis.global_transform.affine_inverse()
  for m in ground_materials:
    m.set_shader_parameter("see_through", true)
    m.set_shader_parameter("into_car", into_car)
    m.set_shader_parameter("eye", into_car * cam.global_position)
    m.set_shader_parameter("shape_at", at)
    m.set_shader_parameter("shape_size", size)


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
