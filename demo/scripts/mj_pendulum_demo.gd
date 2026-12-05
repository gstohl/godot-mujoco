extends Node3D

# Visual demo: a MuJoCo-simulated hinge pendulum, driven by a motor every
# physics tick. MuJoCo runs entirely inside the engine via the GDExtension; the
# MjVisual child of the MjWorld draws the model, so this script only steps the
# simulation and sets the control.

var motor_id: int = -1

@onready var world: MjWorld = $MjWorld
@onready var status_label: Label = $UI/Status

func _ready() -> void:
	if not world.is_ready():
		push_error("Failed to load MuJoCo model: " + world.get_last_error())
		status_label.text = "MuJoCo load FAILED"
		return
	motor_id = world.actuator_id("hinge_motor")
	print("MuJoCo ", world.get_mujoco_version(), " ready — nq=", world.get_nq(),
		" nu=", world.get_nu())
	status_label.text = "MuJoCo %s running in Godot (no bridge)" % world.get_mujoco_version()

func _physics_process(_delta: float) -> void:
	if not world.is_ready():
		return
	# Gentle oscillating torque so the pendulum keeps swinging on screen.
	world.set_ctrl(motor_id, 0.25 * sin(world.get_time() * 2.0))
	world.step(2)
