extends Node3D

# Visual-debug showcase: balls fall and collide on a floor while an MjDebugDraw
# overlay renders MuJoCo's contact points, contact-force arrows, body frames and
# center of mass. The MjVisual child of the MjWorld draws the balls and floor.
# The drop repeats every `drop_interval` seconds so there is always something
# colliding.

@export var drop_interval := 5.0

@onready var world: MjWorld = $MjWorld
@onready var debug_draw: MjDebugDraw = $MjDebugDraw
@onready var status_label: Label = $UI/Status

func _ready() -> void:
	if not world.is_ready():
		push_error("Failed to load model: " + world.get_last_error())
		return
	debug_draw.world = world
	_drop()
	status_label.text = "MuJoCo %s — visual debug (contacts, forces, frames, COM)" % world.get_mujoco_version()

# Back to the start pose, with the outer balls thrown towards the middle so the
# balls hit each other as well as the floor.
func _drop() -> void:
	world.reset()
	var v := world.get_qvel() # 6 per free body: linear xyz, angular xyz
	var balls := world.get_nbody() - 1
	for i in range(balls):
		var side := float(i) - 0.5 * float(balls - 1)
		v[6 * i] = -1.1 * side
		v[6 * i + 4] = 6.0 * signf(side)
	world.set_qvel(v)
	world.forward()

func _physics_process(_delta: float) -> void:
	if not world.is_ready():
		return
	world.step(2)
	if world.get_time() >= drop_interval:
		_drop()
