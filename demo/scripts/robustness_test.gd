extends Node

# Headless validation of the robustness paths:
#   - MuJoCo fatal errors are reported (return value, last_error, signal)
#     instead of terminating the process, and the world stays usable.
#   - set_timestep rejects bad values like the other setters.
#   - advance(delta) / real_time auto-stepping follow wall-clock time.
#   - The MJCF asset scan is a real XML parse: comments are ignored, spaces
#     around "=" and parent-directory ("..") paths work.
# Run with:
#   godot --headless --path demo res://RobustnessTest.tscn
#
# The error paths below print engine errors on purpose.

const TICKS := 30

var _sim_errors: Array[String] = []
var _ok := true

func _on_simulation_error(error: String) -> void:
	_sim_errors.append(error)

func _check(label: String, passed: bool, detail: String = "") -> void:
	print("%s: %s%s" % [label, "ok" if passed else "FAIL", ("  (" + detail + ")") if not detail.is_empty() else ""])
	if not passed:
		_ok = false

func _ready() -> void:
	_test_fatal_error()
	_test_set_timestep()
	_test_advance()
	_test_asset_scan()
	await _test_auto_step()

	if _ok:
		print("ROBUSTNESS TEST: PASS")
		get_tree().quit(0)
	else:
		print("ROBUSTNESS TEST: FAIL")
		get_tree().quit(1)

func _test_fatal_error() -> void:
	var w := MjWorld.new()
	add_child(w)
	w.simulation_error.connect(_on_simulation_error)
	_check("fatal: model loads", w.load_model("res://models/pendulum.xml"), w.get_last_error())
	_check("fatal: steps before the error", w.step(10) and w.get_time() > 0.0)

	# Which engine conditions are fatal depends on the model and the MuJoCo
	# version, so raise one on demand: debug_fail_next_step() calls MuJoCo's
	# own mju_error inside the next step.
	w.debug_fail_next_step()
	var stepped := w.step(10)
	_check("fatal: step returns false", not stepped)
	_check("fatal: last_error names the cause", w.get_last_error().contains("debug_fail_next_step"), w.get_last_error())
	_check("fatal: simulation_error emitted once", _sim_errors.size() == 1 and _sim_errors[0] == w.get_last_error())
	# The interrupted step leaves the state undefined, so it is reset.
	_check("fatal: world still ready, state reset", w.is_ready() and w.get_time() == 0.0, "t=%f" % w.get_time())
	_check("fatal: stepping works again", w.step(10) and w.get_time() > 0.0)

	w.queue_free()

func _test_set_timestep() -> void:
	var w := MjWorld.new()
	add_child(w)
	_check("timestep: rejected when not ready", not w.set_timestep(0.01))
	w.load_model("res://models/pendulum.xml")
	var before := w.get_timestep()
	_check("timestep: zero rejected", not w.set_timestep(0.0) and w.get_timestep() == before)
	_check("timestep: negative rejected", not w.set_timestep(-0.01) and w.get_timestep() == before)
	_check("timestep: NaN rejected", not w.set_timestep(NAN) and w.get_timestep() == before)
	_check("timestep: infinity rejected", not w.set_timestep(INF) and w.get_timestep() == before)
	_check("timestep: error message set", w.get_last_error().contains("timestep"), w.get_last_error())
	_check("timestep: valid value accepted", w.set_timestep(0.004) and is_equal_approx(w.get_timestep(), 0.004))
	w.queue_free()

func _test_advance() -> void:
	var w := MjWorld.new()
	add_child(w)
	_check("advance: -1 when not ready", w.advance(0.1) == -1)
	w.load_model("res://models/pendulum.xml")
	w.set_timestep(0.002)

	_check("advance: 0.01 s is 5 steps", w.advance(0.01) == 5 and is_equal_approx(w.get_time(), 0.01))
	# Remainders smaller than a timestep carry over to the next call.
	_check("advance: remainder carried", w.advance(0.001) == 0 and w.advance(0.001) == 1)
	_check("advance: negative delta rejected", w.advance(-1.0) == -1)

	w.time_scale = 2.0
	_check("advance: time_scale doubles the steps", w.advance(0.01) == 10)
	w.time_scale = 0.0
	_check("advance: zero time_scale pauses", w.advance(1.0) == 0)
	w.time_scale = 1.0

	# A long frame runs the cap and drops the backlog instead of catching up.
	w.max_steps_per_tick = 4
	_check("advance: capped at max_steps_per_tick", w.advance(1.0) == 4)
	_check("advance: backlog dropped", w.advance(0.0) == 0)
	w.queue_free()

func _test_asset_scan() -> void:
	var w := MjWorld.new()
	add_child(w)
	var loaded := w.load_model("res://models/robust/scene/main.xml")
	_check("scan: model with '..' paths and spaced attributes loads", loaded, w.get_last_error())
	_check("scan: include resolved", w.body_id("part") >= 0 and w.get_nbody() == 2)
	# main.xml + part.xml + tetra.obj (under its meshdir path and its bare
	# name). The commented-out unused.xml must not be read.
	_check("scan: only referenced files read", w.get_last_vfs_files() == 4, "vfs_files=%d" % w.get_last_vfs_files())
	w.queue_free()

func _test_auto_step() -> void:
	# Fixed mode: exactly steps_per_tick steps on every physics tick.
	var fixed := MjWorld.new()
	add_child(fixed)
	fixed.load_model("res://models/pendulum.xml")
	fixed.set_timestep(0.002)
	fixed.steps_per_tick = 3
	fixed.auto_step = true

	# Real-time mode: simulated time follows the physics clock.
	var rt := MjWorld.new()
	add_child(rt)
	rt.load_model("res://models/pendulum.xml")
	rt.set_timestep(0.002)
	rt.real_time = true
	rt.auto_step = true

	var half := MjWorld.new()
	add_child(half)
	half.load_model("res://models/pendulum.xml")
	half.set_timestep(0.002)
	half.real_time = true
	half.time_scale = 0.5
	half.auto_step = true

	# A world that hits a fatal error turns auto_step off rather than failing
	# again on every tick.
	var doomed := MjWorld.new()
	add_child(doomed)
	doomed.load_model("res://models/pendulum.xml")
	doomed.simulation_error.connect(_on_simulation_error)
	doomed.auto_step = true
	doomed.debug_fail_next_step()
	_sim_errors.clear()

	var tick := 1.0 / Engine.physics_ticks_per_second
	for i in range(TICKS):
		await get_tree().physics_frame
	var fixed_t := fixed.get_time()
	var rt_t := rt.get_time()
	var half_t := half.get_time()
	fixed.auto_step = false
	rt.auto_step = false
	half.auto_step = false

	# Allow two ticks of slack for where in the frame the awaits land.
	var ticks_fixed := fixed_t / (3 * 0.002)
	_check("auto_step fixed: steps_per_tick per tick", absf(ticks_fixed - TICKS) <= 2.0, "ticks=%.2f" % ticks_fixed)
	var elapsed := ticks_fixed * tick
	_check("auto_step real_time: follows the clock", absf(rt_t - elapsed) <= 2.0 * tick, "sim=%.4f clock=%.4f" % [rt_t, elapsed])
	_check("auto_step real_time: time_scale 0.5", absf(half_t - 0.5 * elapsed) <= tick, "sim=%.4f" % half_t)
	_check("auto_step: turned off after a fatal error", not doomed.auto_step and _sim_errors.size() == 1,
		"auto_step=%s errors=%d" % [str(doomed.auto_step), _sim_errors.size()])
