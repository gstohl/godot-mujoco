extends SceneTree

# Micro-benchmark for the hot paths of the extension. Run it headless:
#
#   godot --headless --path demo --script res://scripts/benchmark.gd
#
# It drops a grid of free boxes on a plane (plenty of contacts), lets them
# settle, and times stepping, the per-frame MjVisual sync and the bulk getters.
# Numbers are microseconds per call; compare them between builds on one machine.

const BOXES := 100

func _model() -> String:
	var xml := "<mujoco><option timestep='0.002'/><worldbody>"
	xml += "<geom name='floor' type='plane' size='0 0 1'/>"
	for i in BOXES:
		var x := (i % 10) * 0.25
		var y := (i / 10) * 0.25
		xml += "<body pos='%f %f 0.2'><freejoint/><geom type='box' size='0.1 0.1 0.1'/></body>" % [x, y]
	xml += "</worldbody></mujoco>"
	return xml

func _time(label: String, iterations: int, fn: Callable) -> void:
	var best := INF
	for round in 5: # best of five, to shrug off scheduler noise
		var start := Time.get_ticks_usec()
		for i in iterations:
			fn.call()
		best = minf(best, float(Time.get_ticks_usec() - start) / iterations)
	print("%-34s %10.2f us/call" % [label, best])

func _initialize() -> void:
	var world := MjWorld.new()
	root.add_child(world)
	if not world.load_model_from_string(_model()):
		push_error("benchmark model failed to load: " + world.get_last_error())
		quit(1)
		return
	var visual := MjVisual.new()
	world.add_child(visual)
	world.step(500) # settle onto the floor
	print("bodies=%d contacts=%d mujoco=%s" % [world.get_nbody(), world.get_ncon(), world.get_mujoco_version()])

	_time("step(1)", 500, func(): world.step(1))
	_time("step(10)", 50, func(): world.step(10))
	_time("MjVisual.sync() resting", 2000, func(): visual.sync())
	_time("step(1) + MjVisual.sync()", 500, func(): world.step(1); visual.sync())
	_time("get_body_world_transforms()", 2000, func(): world.get_body_world_transforms())
	_time("get_geom_world_transforms()", 2000, func(): world.get_geom_world_transforms())
	_time("get_contacts()", 500, func(): world.get_contacts())
	_time("get_contact_positions + forces", 500, func(): world.get_contact_positions(); world.get_contact_forces())
	_time("get_qpos()", 5000, func(): world.get_qpos())
	_time("get_state()", 5000, func(): world.get_state())
	_time("body_world_transform(i) x nbody", 500, func():
		for b in world.get_nbody():
			world.body_world_transform(b))
	_time("raycast()", 5000, func(): world.raycast(Vector3(1, 1, 5), Vector3(0, 0, -1)))

	# Load-time cost of drawing a large height field (MjVisual rebuild).
	var n := 257
	var elevation := PackedStringArray()
	for i in n * n:
		elevation.append("%.3f" % (0.5 + 0.5 * sin(i * 0.01)))
	var terrain := MjWorld.new()
	root.add_child(terrain)
	if not terrain.load_model_from_string(
		"<mujoco><asset><hfield name='h' nrow='%d' ncol='%d' size='5 5 1 0.1' elevation='%s'/></asset>" % [n, n, " ".join(elevation)]
		+ "<worldbody><geom type='hfield' hfield='h'/></worldbody></mujoco>"):
		push_error("height-field model failed to load: " + terrain.get_last_error())
		quit(1)
		return
	var terrain_visual := MjVisual.new()
	terrain.add_child(terrain_visual)
	var start := Time.get_ticks_usec()
	terrain_visual.rebuild()
	if terrain_visual.get_geom_node(0) == null:
		push_error("height-field visual was not built")
	print("%-34s %10.2f ms" % ["MjVisual build, %dx%d hfield" % [n, n], (Time.get_ticks_usec() - start) / 1000.0])
	quit(0)
