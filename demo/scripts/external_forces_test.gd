extends Node

# Headless validation of external forces (xfrc_applied): a per-body Cartesian
# force/torque in the MuJoCo world frame, applied on every step until changed
# or cleared. Checks that an upward force stronger than gravity lifts a ball,
# that a lateral force moves it sideways, that clearing the force lets it fall
# again, plus the batch roundtrip and the setter error paths.

const BODY := 1 # ball0 (body 0 is the world)
const STEPS := 100 # 0.5 s of sim time at dt = 0.005

func _ready() -> void:
	var w := MjWorld.new()
	add_child(w)
	if not w.load_model("res://models/contacts.xml"):
		push_error("load_model failed: " + w.get_last_error())
		get_tree().quit(1)
		return

	print("MuJoCo %s external forces model: nbody=%d" % [w.get_mujoco_version(), w.get_nbody()])
	var ok := true

	# --- Lift: an upward force must overcome gravity and raise the ball. The
	# force is kept modest (70 N vs ~55.5 N of weight) so the residual upward
	# momentum is small and the clear test below can assert a real fall.
	w.reset()
	var start: float = w.body_world_position(BODY).z
	if not w.set_xfrc_applied(BODY, Vector3(0.0, 0.0, 70.0)):
		ok = false
		print("lift test: FAIL (set_xfrc_applied returned false)")
	w.step(STEPS)
	var lifted: float = w.body_world_position(BODY).z
	print("lift test: dz = %.3f m" % (lifted - start))
	ok = ok and lifted - start > 0.2

	# --- Clear: removing the force must let the ball fall again.
	w.zero_xfrc_applied()
	w.step(STEPS)
	var fell: float = w.body_world_position(BODY).z
	print("clear test: dz = %.3f m" % (fell - lifted))
	ok = ok and fell - lifted < -0.3

	# --- Direction: a lateral force must move the ball along +x.
	w.reset()
	start = w.body_world_position(BODY).x
	if not w.set_xfrc_applied(BODY, Vector3(80.0, 0.0, 0.0)):
		ok = false
		print("lateral test: FAIL (set_xfrc_applied returned false)")
	w.step(STEPS)
	var pushed: float = w.body_world_position(BODY).x
	print("lateral test: dx = %.3f m" % (pushed - start))
	ok = ok and pushed - start > 0.2

	# --- Batch: roundtrip through the full 6*nbody array.
	w.zero_xfrc_applied()
	var arr := w.get_xfrc_applied_array()
	var expected := 6 * w.get_nbody()
	if arr.size() != expected:
		ok = false
		print("batch test: FAIL (size %d, expected %d)" % [arr.size(), expected])
	else:
		arr[0] = 5.0
		if w.set_xfrc_applied_array(arr):
			var back := w.get_xfrc_applied_array()
			if is_equal_approx(back[0], 5.0):
				print("batch test: roundtrip ok (size=%d)" % arr.size())
			else:
				ok = false
				print("batch test: FAIL (roundtrip mismatch: %f)" % back[0])
		else:
			ok = false
			print("batch test: FAIL (set_xfrc_applied_array returned false)")
	w.zero_xfrc_applied()

	# --- Error paths: bad index / wrong size must fail loudly, not silently.
	var err_ok := not w.set_xfrc_applied(9999, Vector3.ONE) and not w.get_last_error().is_empty()
	var too_long := PackedFloat64Array()
	too_long.resize(expected + 1)
	err_ok = err_ok and not w.set_xfrc_applied_array(too_long) and not w.get_last_error().is_empty()
	var empty_get := w.get_xfrc_applied(9999) # {} when not ready / out of range
	print("error paths: err_ok=%s empty_get=%s" % [str(err_ok), str(empty_get.is_empty())])
	ok = ok and err_ok and empty_get.is_empty()

	if ok:
		print("EXTERNAL FORCES TEST: PASS")
		get_tree().quit(0)
	else:
		print("EXTERNAL FORCES TEST: FAIL")
		get_tree().quit(1)
