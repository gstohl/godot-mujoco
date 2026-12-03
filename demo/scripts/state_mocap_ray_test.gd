extends Node

# Headless validation of state save/restore (mj_getState / mj_setState),
# keyframes (mj_resetDataKeyframe / mj_setKeyframe), mocap bodies and ray
# casting (mj_ray), plus the geom/body ids reported by get_contacts().

var ok := true

func check(label: String, cond: bool, detail: String = "") -> void:
	if cond:
		print("%s: ok %s" % [label, detail])
	else:
		ok = false
		print("%s: FAIL %s" % [label, detail])

func _ready() -> void:
	var w := MjWorld.new()
	add_child(w)
	if not w.load_model("res://models/state_mocap_ray.xml"):
		push_error("load_model failed: " + w.get_last_error())
		get_tree().quit(1)
		return

	var ball := w.body_id("ball")
	var target := w.body_id("target")
	var puck := w.body_id("puck")
	print("MuJoCo %s state/mocap/ray model: nq=%d nkey=%d nmocap=%d" %
			[w.get_mujoco_version(), w.get_nq(), w.get_nkey(), w.get_nmocap()])

	_test_state(w, ball)
	_test_keyframes(w, ball, target)
	_test_mocap(w, ball, target, puck)
	_test_raycast(w, ball, target)
	_test_contact_ids(w, ball)
	_test_errors(w, ball)
	_test_y_up(w, target)

	if ok:
		print("STATE MOCAP RAY TEST: PASS")
		get_tree().quit(0)
	else:
		print("STATE MOCAP RAY TEST: FAIL")
		get_tree().quit(1)

func _test_state(w: MjWorld, ball: int) -> void:
	w.reset()
	# Sizes: PHYSICS is qpos + qvel here (no activations / history / plugins).
	check("state size (physics)", w.get_state_size(MjWorld.STATE_PHYSICS) == w.get_nq() + w.get_nv())
	check("state size (qpos|time)",
			w.get_state_size(MjWorld.STATE_QPOS | MjWorld.STATE_TIME) == w.get_nq() + 1)
	var full_size := w.get_state_size()
	check("state size (integration)", full_size > w.get_nq() + w.get_nv(), "size=%d" % full_size)

	# Snapshot mid-fall (the ball lands and bounces afterwards, so the replay
	# goes through contact), run on, restore, and replay: the second run must
	# reproduce the first exactly.
	# forward() after stepping so body poses match the post-step state (step()
	# leaves them one step behind qpos).
	w.step(40)
	w.forward()
	var snap := w.get_state()
	var snap_time := w.get_time()
	var snap_z := w.body_world_position(ball).z
	check("snapshot size", snap.size() == full_size)
	w.step(200)
	var first := w.get_qpos()
	check("sim moved on", w.body_world_position(ball).z < snap_z - 0.05)

	check("set_state", w.set_state(snap))
	check("restored time", w.get_time() == snap_time, "t=%.3f" % w.get_time())
	# set_state() runs forward(), so poses are valid without stepping.
	check("restored pose", is_equal_approx(w.body_world_position(ball).z, snap_z))
	w.step(200)
	check("replay is deterministic", w.get_qpos() == first)

	# Partial signature: restore only positions, leaving time untouched.
	var t := w.get_time()
	var qpos_only := w.get_state(MjWorld.STATE_QPOS)
	w.step(10)
	check("set_state (qpos)", w.set_state(qpos_only, MjWorld.STATE_QPOS))
	check("partial restore", w.get_qpos() == qpos_only and w.get_time() > t)

func _test_keyframes(w: MjWorld, ball: int, target: int) -> void:
	check("nkey", w.get_nkey() == 1)
	check("keyframe lookup", w.keyframe_id("high") == 0 and w.keyframe_name(0) == "high"
			and w.keyframe_id("missing") == -1 and w.keyframe_name(7) == "")

	w.step(50)
	check("reset_to_keyframe", w.reset_to_keyframe(0))
	check("keyframe time", w.get_time() == 0.0)
	check("keyframe qpos", is_equal_approx(w.body_world_position(ball).z, 2.0))
	check("keyframe mocap", w.get_mocap_position(target).is_equal_approx(Vector3(1, 0, 1)))

	# Overwrite the slot with a later state and come back to it.
	w.step(30)
	w.forward()
	var saved_z := w.body_world_position(ball).z
	var saved_t := w.get_time()
	check("save_keyframe", w.save_keyframe(0))
	w.reset()
	check("reset leaves keyframe", is_equal_approx(w.body_world_position(ball).z, 0.5))
	check("reset_to_keyframe (saved)", w.reset_to_keyframe(0))
	check("saved keyframe restored", is_equal_approx(w.body_world_position(ball).z, saved_z)
			and is_equal_approx(w.get_time(), saved_t), "z=%.3f" % saved_z)

func _test_mocap(w: MjWorld, ball: int, target: int, puck: int) -> void:
	w.reset()
	check("nmocap", w.get_nmocap() == 1)
	check("is_mocap_body", w.is_mocap_body(target) and not w.is_mocap_body(ball)
			and not w.is_mocap_body(0) and not w.is_mocap_body(9999))
	check("initial mocap pose", w.get_mocap_position(target).is_equal_approx(Vector3(1, 0, 0.5))
			and w.get_mocap_quaternion(target).is_equal_approx(Quaternion.IDENTITY))

	# Move the target: the body pose follows on forward(), and the welded puck
	# is dragged there by the solver.
	var goal := Vector3(1.5, 0.5, 0.8)
	check("set_mocap_position", w.set_mocap_position(target, goal))
	check("get_mocap_position", w.get_mocap_position(target).is_equal_approx(goal))
	w.forward()
	check("body follows mocap", w.body_world_position(target).is_equal_approx(goal))
	w.step(400)
	var gap := w.body_world_position(puck).distance_to(goal)
	check("weld drags puck", gap < 0.02, "gap=%.4f m" % gap)

	# Orientation: a non-unit quaternion is normalized on the way in.
	var rot := Quaternion(Vector3(0, 0, 1), PI / 2.0)
	check("set_mocap_quaternion", w.set_mocap_quaternion(target, rot * 3.0))
	check("get_mocap_quaternion", w.get_mocap_quaternion(target).is_equal_approx(rot))
	w.forward()
	check("body follows rotation", w.body_world_quaternion(target).is_equal_approx(rot))

	var xf := Transform3D(Basis(Vector3(1, 0, 0), PI / 3.0), Vector3(-1, 0.25, 0.6))
	check("set_mocap_transform", w.set_mocap_transform(target, xf))
	check("get_mocap_transform", w.get_mocap_transform(target).is_equal_approx(xf))

	# reset() returns mocap bodies to their model pose.
	w.reset()
	check("reset restores mocap", w.get_mocap_position(target).is_equal_approx(Vector3(1, 0, 0.5)))

func _test_raycast(w: MjWorld, ball: int, target: int) -> void:
	w.reset()
	var down := Vector3(0, 0, -1)

	# Straight down onto the ball (center z = 0.5, radius 0.1).
	var hit := w.raycast(Vector3(0, 0, 3), down)
	check("ray hits ball", not hit.is_empty() and hit["geom_name"] == "ball_geom"
			and hit["body_id"] == ball and is_equal_approx(hit["distance"], 2.4), str(hit))
	if not hit.is_empty():
		check("ray hit point / normal", hit["position"].is_equal_approx(Vector3(0, 0, 0.6))
				and hit["normal"].is_equal_approx(Vector3(0, 0, 1)))

	# The direction is normalized, so distance stays in meters.
	var scaled := w.raycast(Vector3(0, 0, 3), down * 10.0)
	check("direction is normalized", not scaled.is_empty() and is_equal_approx(scaled["distance"], 2.4))

	# Excluding the ball's body lets the ray through to the floor.
	var floor_hit := w.raycast(Vector3(0, 0, 3), down, 0.0, true, ball)
	check("exclude_body", not floor_hit.is_empty() and floor_hit["geom_name"] == "floor"
			and floor_hit["body_id"] == 0 and is_equal_approx(floor_hit["distance"], 3.0), str(floor_hit))

	# Misses: pointing away, out of range, zero direction.
	check("ray miss", w.raycast(Vector3(0, 0, 3), Vector3(0, 0, 1)).is_empty())
	check("max_distance", w.raycast(Vector3(0, 0, 3), down, 1.0).is_empty()
			and not w.raycast(Vector3(0, 0, 3), down, 2.5).is_empty())
	check("zero direction", w.raycast(Vector3(0, 0, 3), Vector3.ZERO).is_empty())

	# Static filter: the floor belongs to the world body.
	check("include_static", w.raycast(Vector3(2, 2, 3), down, 0.0, false).is_empty()
			and not w.raycast(Vector3(2, 2, 3), down).is_empty())

	# Group filter: the ball is group 1, the target box group 2, the rest 0.
	var only_target := w.raycast(Vector3(1, 0, 3), down, 0.0, true, -1, PackedInt32Array([2]))
	check("geom_groups hit", not only_target.is_empty() and only_target["geom_name"] == "target_geom"
			and only_target["body_id"] == target and is_equal_approx(only_target["distance"], 2.4),
			str(only_target))
	check("geom_groups miss", w.raycast(Vector3(0, 0, 3), down, 0.0, true, -1, PackedInt32Array([2])).is_empty())

func _test_contact_ids(w: MjWorld, ball: int) -> void:
	w.reset()
	w.step(400) # let the ball settle on the floor
	var floor_geom: int = w.raycast(Vector3(2, 2, 3), Vector3(0, 0, -1))["geom_id"]
	var ball_geom: int = w.raycast(Vector3(0, 0, 3), Vector3(0, 0, -1))["geom_id"]
	var contacts := w.get_contacts()
	var found := false
	for c in contacts:
		if [c["geom1"], c["geom2"]] == [floor_geom, ball_geom] and [c["body1"], c["body2"]] == [0, ball]:
			found = true
	check("contact geom / body ids", found, "ncon=%d" % contacts.size())

func _test_errors(w: MjWorld, ball: int) -> void:
	# Bad input must fail loudly (false + last_error), never crash MuJoCo.
	var err_ok := true
	var short := PackedFloat64Array([1.0, 2.0])
	err_ok = err_ok and not w.set_state(short) and not w.get_last_error().is_empty()
	err_ok = err_ok and not w.set_state(short, 0)
	err_ok = err_ok and not w.set_state(short, 1 << 20)
	err_ok = err_ok and w.get_state_size(0) == -1 and w.get_state_size(1 << 20) == -1
	err_ok = err_ok and w.get_state(-1).is_empty()
	err_ok = err_ok and not w.reset_to_keyframe(5) and not w.reset_to_keyframe(-1)
	err_ok = err_ok and not w.save_keyframe(5)
	err_ok = err_ok and not w.set_mocap_position(ball, Vector3.ONE)
	err_ok = err_ok and w.get_last_error().contains("not a mocap body")
	err_ok = err_ok and not w.set_mocap_position(9999, Vector3.ONE)
	err_ok = err_ok and not w.set_mocap_quaternion(w.body_id("target"), Quaternion(0, 0, 0, 0))
	err_ok = err_ok and w.get_mocap_position(ball) == Vector3.ZERO

	# Not ready: getters are quiet, setters fail.
	var empty := MjWorld.new()
	err_ok = err_ok and empty.get_state_size() == -1 and empty.get_state().is_empty()
	err_ok = err_ok and empty.get_nkey() == -1 and empty.get_nmocap() == -1
	err_ok = err_ok and empty.raycast(Vector3.ZERO, Vector3.DOWN).is_empty()
	err_ok = err_ok and not empty.set_state(short) and not empty.reset_to_keyframe(0)
	empty.free()
	check("error paths", err_ok)

# With MjWorld.y_up on, mocap poses and rays use Godot's Y-up frame:
# (x, y, z) -> (x, z, -y), with orientations conjugated the same way.
func _m2g(v: Vector3) -> Vector3:
	return Vector3(v.x, v.z, -v.y)

func _test_y_up(w: MjWorld, target: int) -> void:
	w.y_up = false
	w.reset()
	w.set_mocap_transform(target, Transform3D(Basis(Vector3(1, 0, 0), 0.7), Vector3(0.4, 0.2, 0.8)))
	w.forward()
	var raw_t := w.get_mocap_transform(target)
	var raw_hit := w.raycast(Vector3(0.05, 0.02, 3), Vector3(0, 0, -1))

	w.y_up = true
	var t := w.get_mocap_transform(target)
	check("y_up mocap getters", t.origin.is_equal_approx(_m2g(raw_t.origin)) \
		and t.basis.y.is_equal_approx(_m2g(raw_t.basis.z)) \
		and t.is_equal_approx(w.body_world_transform(target)) \
		and Basis(w.get_mocap_quaternion(target)).is_equal_approx(t.basis))

	var hit := w.raycast(Vector3(0.05, 3, -0.02), Vector3(0, -1, 0))
	check("y_up raycast", not raw_hit.is_empty() and not hit.is_empty() \
		and hit["geom_id"] == raw_hit["geom_id"] \
		and is_equal_approx(hit["distance"], raw_hit["distance"]) \
		and (hit["position"] as Vector3).is_equal_approx(_m2g(raw_hit["position"])) \
		and (hit["normal"] as Vector3).is_equal_approx(_m2g(raw_hit["normal"])), str(hit))

	var want := Transform3D(Basis(Vector3(0, 1, 0), 0.5), Vector3(0.3, 0.9, -0.1))
	check("y_up set_mocap_transform", w.set_mocap_transform(target, want))
	w.forward()
	check("y_up mocap round-trip", w.get_mocap_transform(target).is_equal_approx(want) \
		and w.body_world_transform(target).is_equal_approx(want))
	w.y_up = false
	check("y_up mocap stored Z-up", w.get_mocap_position(target).is_equal_approx(Vector3(0.3, 0.1, 0.9)) \
		and w.get_mocap_transform(target).basis.is_equal_approx(Basis(Vector3(0, 0, 1), 0.5)))
