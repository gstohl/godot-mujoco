extends Node3D

# Visual demo of external forces (xfrc_applied): a per-body Cartesian
# force/torque in the MuJoCo world frame, applied on every step until changed.
# Keyboard input is converted into a world-frame force each physics tick —
# the same pattern you'd use to couple a Godot-side simulation into MuJoCo.
#
# Controls: arrow keys push the ball along the ground plane, SPACE lifts it,
# ESC quits.

const BODY := 1 # the single ball body (body 0 is the world)
const BALL_RADIUS := 0.15
const PUSH_FORCE := 40.0
const LIFT_FORCE := 120.0 # > ~55.5 N of weight

var world: MjWorld
var ball: MeshInstance3D
var applied := Vector3.ZERO

@onready var status_label: Label = $UI/Status

func _ready() -> void:
	world = MjWorld.new()
	add_child(world)
	if not world.load_model("res://models/force_push.xml"):
		push_error("Failed to load model: " + world.get_last_error())
		if status_label:
			status_label.text = "MuJoCo load FAILED"
		return

	var mi := MeshInstance3D.new()
	var sm := SphereMesh.new()
	sm.radius = BALL_RADIUS
	sm.height = BALL_RADIUS * 2.0
	mi.mesh = sm
	var mat := StandardMaterial3D.new()
	mat.albedo_color = Color.from_hsv(0.1, 0.55, 0.9)
	mi.material_override = mat
	add_child(mi)
	ball = mi

	if status_label:
		status_label.text = "MuJoCo %s — arrow keys push, SPACE lifts, ESC quits" % world.get_mujoco_version()

func _physics_process(_delta: float) -> void:
	if world == null or not world.is_ready():
		return

	applied = Vector3.ZERO
	if Input.is_key_pressed(KEY_RIGHT):
		applied.x += PUSH_FORCE
	if Input.is_key_pressed(KEY_LEFT):
		applied.x -= PUSH_FORCE
	if Input.is_key_pressed(KEY_UP):
		applied.y += PUSH_FORCE
	if Input.is_key_pressed(KEY_DOWN):
		applied.y -= PUSH_FORCE
	if Input.is_key_pressed(KEY_SPACE):
		applied.z += LIFT_FORCE
	if Input.is_key_pressed(KEY_ESCAPE):
		get_tree().quit()
		return

	# The force persists across steps, so rewrite it every tick; zero it when
	# no keys are held so the ball keeps no stale thrust.
	if not world.set_xfrc_applied(BODY, applied):
		push_error("set_xfrc_applied failed: " + world.get_last_error())
	world.step(2)

	ball.position = _m2g(world.body_world_position(BODY))
	if status_label:
		status_label.text = "applied force: %s" % str(applied)

func _m2g(v: Vector3) -> Vector3:
	return Vector3(v.x, v.z, -v.y)
