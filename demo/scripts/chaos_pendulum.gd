extends Node3D

# Visual chaotic pendulum that grows. It starts as a double pendulum and gains
# one link every `grow_interval` seconds, up to `max_links`, then starts over.
# MuJoCo integrates the passive dynamics; each time a link is added the model
# is rebuilt from MJCF (see pendulum_chain.gd) and the running state is carried
# over. MjVisual draws the model, and this script only adds the tip trail.

@export_range(2, 8) var start_links := 2
@export_range(2, 8) var max_links := 6
## Seconds of simulated time between added links.
@export var grow_interval := 3.0
## Seconds the full chain keeps swinging before the demo starts over.
@export var hold_time := 5.0
@export var trail_points := 160

var links := 0
var _next_change := 0.0
var _trail: Array[Vector3] = []
var _trail_mesh := ImmediateMesh.new()
var _camera_target := Vector3.ZERO

@onready var world: MjWorld = $MjWorld
@onready var visual: MjVisual = $MjWorld/MjVisual
@onready var camera: Camera3D = $Camera3D
@onready var status_label: Label = $UI/Status

func _ready() -> void:
	var trail_node := MeshInstance3D.new()
	var mat := StandardMaterial3D.new()
	mat.shading_mode = BaseMaterial3D.SHADING_MODE_UNSHADED
	mat.vertex_color_use_as_albedo = true
	mat.transparency = BaseMaterial3D.TRANSPARENCY_ALPHA
	mat.cull_mode = BaseMaterial3D.CULL_DISABLED
	trail_node.mesh = _trail_mesh
	trail_node.material_override = mat
	trail_node.cast_shadow = GeometryInstance3D.SHADOW_CASTING_SETTING_OFF
	add_child(trail_node)
	_restart()
	camera.position = _camera_target

func _restart() -> void:
	links = 0
	_trail.clear()
	_set_links(start_links, false)
	# Start with the upper link near-inverted — a chaotic regime.
	var q := world.get_qpos()
	q[0] = 3.1
	q[1] = 0.2
	world.set_qpos(q)
	world.forward()

func _set_links(count: int, keep_state: bool) -> void:
	if not PendulumChain.load_chain(world, count, keep_state):
		push_error("Failed to load MuJoCo model: " + world.get_last_error())
		return
	links = count
	_next_change = grow_interval if links < max_links else hold_time
	# Frame the whole reach of the chain, plus a margin.
	var reach := links * PendulumChain.LINK_LENGTH
	_camera_target = Vector3(0.0, PendulumChain.PIVOT_HEIGHT - 0.1 * reach, 0.9 + 1.8 * reach)
	status_label.text = "MuJoCo %s — chaotic pendulum, %d links" % [world.get_mujoco_version(), links]

func _physics_process(delta: float) -> void:
	if not world.is_ready():
		return
	_next_change -= delta
	if _next_change <= 0.0:
		if links < max_links:
			_set_links(links + 1, true)
		else:
			_restart()
	# 8 * 0.002 s per 1/60 s tick, close to real time. The tip is sampled twice
	# per tick so its trail stays smooth when the chain whips around.
	var tip_geom := world.geom_id("tip")
	for half in range(2):
		world.step(4)
		visual.sync()
		var tip := visual.get_geom_node(tip_geom)
		if tip:
			_trail.append(tip.global_position)
	while _trail.size() > trail_points:
		_trail.pop_front()

func _process(delta: float) -> void:
	camera.position = camera.position.lerp(_camera_target, 1.0 - exp(-2.5 * delta))
	_draw_trail()

# A ribbon behind the tip that narrows and fades towards its tail. The chain
# swings in the XY plane, so the ribbon lies in that plane too.
func _draw_trail() -> void:
	_trail_mesh.clear_surfaces()
	var n := _trail.size()
	if n < 3:
		return
	_trail_mesh.surface_begin(Mesh.PRIMITIVE_TRIANGLE_STRIP)
	for i in range(n):
		var a := _trail[maxi(i - 1, 0)]
		var b := _trail[mini(i + 1, n - 1)]
		var along := b - a
		var side := Vector3(-along.y, along.x, 0.0)
		side = side.normalized() if side.length() > 1e-6 else Vector3.UP
		var f := float(i) / float(n - 1) # 0 at the tail, 1 at the tip
		var col := Color(1.0, 0.62 - 0.3 * f, 0.2, 0.9 * f * f)
		var half := 0.04 * f
		_trail_mesh.surface_set_color(col)
		_trail_mesh.surface_add_vertex(_trail[i] + side * half)
		_trail_mesh.surface_set_color(col)
		_trail_mesh.surface_add_vertex(_trail[i] - side * half)
	_trail_mesh.surface_end()
