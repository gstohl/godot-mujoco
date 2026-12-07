extends Node

# Headless validation of model introspection, the built-in Z-up -> Y-up frame
# option, the bulk pose queries and the MjVisual node (which generates Godot
# meshes from the model's geoms and moves them with the simulation).
# Run with:
#   godot --headless --path demo res://VisualTest.tscn

var _ok := true

func _check(cond: bool, what: String) -> void:
	if not cond:
		_ok = false
		print("  FAILED: ", what)

func _m2g(v: Vector3) -> Vector3:
	return Vector3(v.x, v.z, -v.y)

func _ready() -> void:
	var w := MjWorld.new()
	add_child(w)
	if not w.load_model("res://models/shapes.xml"):
		push_error("load_model failed: " + w.get_last_error())
		get_tree().quit(1)
		return
	print("shapes model: nbody=%d ngeom=%d nsite=%d nmesh=%d" % [
		w.get_nbody(), w.get_ngeom(), w.get_nsite(), w.get_nmesh()])

	# --- introspection ---------------------------------------------------
	_check(w.get_ngeom() == 9 and w.get_nsite() == 1 and w.get_nmesh() == 1, "counts")
	var floor_id := w.geom_id("floor")
	var can := w.geom_id("can_geom")
	var crate := w.geom_id("crate_geom")
	var gem := w.geom_id("gem_geom")
	_check(w.geom_name(crate) == "crate_geom", "geom name round-trip")
	_check(w.geom_type(floor_id) == MjWorld.GEOM_PLANE, "plane type")
	_check(w.geom_type(w.geom_id("hill")) == MjWorld.GEOM_HFIELD, "hfield type")
	_check(w.geom_type(w.geom_id("ball_geom")) == MjWorld.GEOM_SPHERE, "sphere type")
	_check(w.geom_type(w.geom_id("pill_geom")) == MjWorld.GEOM_CAPSULE, "capsule type")
	_check(w.geom_type(w.geom_id("egg_geom")) == MjWorld.GEOM_ELLIPSOID, "ellipsoid type")
	_check(w.geom_type(can) == MjWorld.GEOM_CYLINDER, "cylinder type")
	_check(w.geom_type(crate) == MjWorld.GEOM_BOX, "box type")
	_check(w.geom_type(gem) == MjWorld.GEOM_MESH, "mesh type")
	_check(w.geom_body(crate) == w.body_id("crate"), "geom body")
	_check(w.geom_size(crate).is_equal_approx(Vector3(0.2, 0.15, 0.1)), "box size is raw")
	_check(w.geom_rgba(crate).is_equal_approx(Color(0.95, 0.6, 0.25, 1)), "geom rgba")
	_check(w.geom_rgba(can).is_equal_approx(Color(0.95, 0.72, 0.2, 1)), "material rgba")
	_check(w.geom_group(w.geom_id("crate_collision")) == 3, "geom group")
	_check(w.geom_mesh(gem) == 0 and w.geom_mesh(crate) == -1, "geom mesh id")
	_check(w.mesh_name(0) == "tetra", "mesh name")
	var info := w.get_geom_info(crate)
	_check(info["name"] == "crate_geom" and info["type"] == MjWorld.GEOM_BOX, "geom info")
	_check(w.geom_type(999) == -1 and w.get_geom_info(-1).is_empty(), "bad geom index")
	var site := w.site_id("ball_top")
	_check(site == 0 and w.site_name(site) == "ball_top", "site lookup")
	_check(w.site_body(site) == w.body_id("ball"), "site body")
	_check(w.site_rgba(site).is_equal_approx(Color(1, 1, 0, 1)), "site rgba")
	_check(w.site_local_transform(site).origin.is_equal_approx(Vector3(0, 0, 0.2)), "site local (raw)")

	var arrays := w.get_mesh_arrays(0)
	var verts: PackedVector3Array = arrays[Mesh.ARRAY_VERTEX]
	var normals: PackedVector3Array = arrays[Mesh.ARRAY_NORMAL]
	_check(arrays.size() == Mesh.ARRAY_MAX and verts.size() == 12 and normals.size() == 12, "mesh arrays (4 faces)")
	_check(w.get_mesh_arrays(5).is_empty(), "bad mesh id")
	# Godot front faces are clockwise: the geometric normal of a clockwise
	# triangle, (c - a) x (b - a), must agree with the stored outward normal.
	var winding_ok := verts.size() == 12 and normals.size() == 12
	for f in range(verts.size() / 3):
		if not winding_ok:
			break
		var a := verts[3 * f]
		var b := verts[3 * f + 1]
		var c := verts[3 * f + 2]
		winding_ok = (c - a).cross(b - a).dot(normals[3 * f] + normals[3 * f + 1] + normals[3 * f + 2]) > 0.0
	_check(winding_ok, "mesh winding")

	# --- bulk poses + Y-up frame -----------------------------------------
	w.step(40)
	w.forward()
	var raw_bodies := w.get_body_world_transforms()
	var raw_geoms := w.get_geom_world_transforms()
	var raw_sites := w.get_site_world_transforms()
	_check(raw_bodies.size() == w.get_nbody() and raw_geoms.size() == w.get_ngeom() \
		and raw_sites.size() == w.get_nsite(), "bulk sizes")
	var bulk_ok := true
	for i in range(w.get_nbody()):
		bulk_ok = bulk_ok and raw_bodies[i].is_equal_approx(w.body_world_transform(i))
	for i in range(w.get_ngeom()):
		bulk_ok = bulk_ok and raw_geoms[i].is_equal_approx(w.geom_world_transform(i))
		# world = body * local, in whichever frame is active.
		var composed := w.body_world_transform(w.geom_body(i)) * w.geom_local_transform(i)
		bulk_ok = bulk_ok and composed.is_equal_approx(raw_geoms[i])
	_check(bulk_ok, "bulk transforms match the per-item getters")

	var pill := w.body_id("pill")
	var raw_pill := w.body_world_transform(pill)
	var raw_com := w.get_center_of_mass()
	var raw_contacts := w.get_contacts()
	_check(not w.y_up, "y_up defaults to off")
	w.y_up = true
	var yup_pill := w.body_world_transform(pill)
	_check(yup_pill.origin.is_equal_approx(_m2g(raw_pill.origin)), "y_up position")
	# A full change of coordinates: local +Z (MuJoCo up) becomes local +Y.
	_check(yup_pill.basis.y.is_equal_approx(_m2g(raw_pill.basis.z)), "y_up local up axis")
	_check(yup_pill.basis.x.is_equal_approx(_m2g(raw_pill.basis.x)), "y_up local x axis")
	_check(Basis(w.body_world_quaternion(pill)).is_equal_approx(yup_pill.basis), "y_up quaternion")
	_check(w.get_center_of_mass().is_equal_approx(_m2g(raw_com)), "y_up center of mass")
	_check(w.body_world_transform(0).is_equal_approx(Transform3D.IDENTITY), "y_up keeps identity")
	var yup_ok := true
	for i in range(w.get_ngeom()):
		var t := w.geom_world_transform(i)
		yup_ok = yup_ok and t.origin.is_equal_approx(_m2g(raw_geoms[i].origin))
		yup_ok = yup_ok and t.basis.y.is_equal_approx(_m2g(raw_geoms[i].basis.z))
		yup_ok = yup_ok and (w.body_world_transform(w.geom_body(i)) * w.geom_local_transform(i)).is_equal_approx(t)
	_check(yup_ok, "y_up geom transforms")
	var yup_contacts := w.get_contacts()
	_check(yup_contacts.size() == raw_contacts.size(), "contact count unchanged by y_up")
	# Forces follow the frame too: an upward push is +Y and reads back raw as +Z.
	_check(w.set_xfrc_applied(pill, Vector3(0, 5, 0), Vector3(1, 2, 3)), "set_xfrc_applied (y_up)")
	_check((w.get_xfrc_applied(pill)["force"] as Vector3).is_equal_approx(Vector3(0, 5, 0)), "xfrc round-trip")
	var xfrc := w.get_xfrc_applied_array()
	_check(is_equal_approx(xfrc[6 * pill + 2], 5.0) and is_equal_approx(xfrc[6 * pill + 1], 0.0) \
		and is_equal_approx(xfrc[6 * pill + 4], -3.0) and is_equal_approx(xfrc[6 * pill + 5], 2.0), "xfrc raw array stays Z-up")
	w.zero_xfrc_applied()
	w.y_up = false

	# --- MjVisual ----------------------------------------------------------
	var vis := MjVisual.new()
	w.add_child(vis) # a child of the world needs no `world` assignment
	var crate_node := vis.get_geom_node(crate)
	_check(vis.get_body_node(0) != null and vis.get_body_node(w.get_nbody() - 1) != null, "body nodes")
	_check(vis.get_body_node(pill).name == "pill", "body node name")
	_check(crate_node != null and crate_node.mesh is BoxMesh, "box visual")
	if crate_node != null and crate_node.mesh is BoxMesh:
		# Half-sizes (0.2, 0.15, 0.1) Z-up become a (0.4, 0.2, 0.3) Y-up box.
		_check((crate_node.mesh as BoxMesh).size.is_equal_approx(Vector3(0.4, 0.2, 0.3)), "box visual size")
		_check(crate_node.get_parent() == vis.get_body_node(w.body_id("crate")), "geom parented to its body")
		var mat := crate_node.material_override as StandardMaterial3D
		_check(mat != null and mat.albedo_color.is_equal_approx(Color(0.95, 0.6, 0.25, 1)), "visual colour")
	_check(vis.get_geom_node(w.geom_id("ball_geom")).mesh is SphereMesh, "sphere visual")
	_check(vis.get_geom_node(w.geom_id("pill_geom")).mesh is CapsuleMesh, "capsule visual")
	_check(vis.get_geom_node(w.geom_id("egg_geom")).mesh is SphereMesh, "ellipsoid visual")
	_check(vis.get_geom_node(w.geom_id("egg_geom")).scale.is_equal_approx(Vector3(0.14, 0.28, 0.2)), "ellipsoid scale")
	_check(vis.get_geom_node(can).mesh is CylinderMesh, "cylinder visual")
	_check(vis.get_geom_node(gem).mesh is ArrayMesh, "mesh visual")
	_check(vis.get_geom_node(w.geom_id("hill")).mesh is ArrayMesh, "hfield visual")
	var hill_arrays := (vis.get_geom_node(w.geom_id("hill")).mesh as ArrayMesh).surface_get_arrays(0)
	var hill_normals: PackedVector3Array = hill_arrays[Mesh.ARRAY_NORMAL]
	var hill_up := hill_normals.size() == (hill_arrays[Mesh.ARRAY_VERTEX] as PackedVector3Array).size()
	for normal in hill_normals:
		hill_up = hill_up and normal.y > 0.0 and normal.is_normalized()
	_check(hill_up and (hill_arrays[Mesh.ARRAY_INDEX] as PackedInt32Array).size() > 0, "hfield normals face up")
	var floor_node := vis.get_geom_node(floor_id)
	_check(floor_node.mesh is PlaneMesh and (floor_node.mesh as PlaneMesh).size.is_equal_approx(Vector2(8, 8)), "plane visual")
	var floor_mat := floor_node.material_override as StandardMaterial3D
	_check(floor_mat != null and floor_mat.albedo_texture != null \
		and floor_mat.albedo_texture.get_width() == 256, "floor texture")
	_check(vis.get_geom_node(w.geom_id("crate_collision")) == null, "group 3 hidden by default")
	_check(vis.get_site_node(site) == null, "sites hidden by default")

	# The visuals follow the simulation, in Y-up, whatever MjWorld.y_up is.
	w.step(100)
	vis.sync()
	var follow_ok := true
	for i in range(1, w.get_nbody()):
		var expected := _m2g(w.body_world_position(i))
		follow_ok = follow_ok and vis.get_body_node(i).position.is_equal_approx(expected)
	_check(follow_ok, "body nodes follow the simulation")
	w.y_up = true
	var geom_ok := true
	for i in range(w.get_ngeom()):
		var node := vis.get_geom_node(i)
		if node != null:
			# Compare in the MjVisual's space; ignore the ellipsoid's scale.
			var t := (vis.get_body_node(w.geom_body(i)).transform * node.transform).orthonormalized()
			geom_ok = geom_ok and t.is_equal_approx(w.geom_world_transform(i))
	_check(geom_ok, "geom visuals match y_up geom transforms")
	w.y_up = false

	vis.visible_groups = 0b001111
	vis.show_sites = true
	_check(vis.get_geom_node(w.geom_id("crate_collision")) != null, "group 3 shown on request")
	var collision_mat := vis.get_geom_node(w.geom_id("crate_collision")).material_override as StandardMaterial3D
	_check(collision_mat.transparency == BaseMaterial3D.TRANSPARENCY_ALPHA, "translucent rgba")
	_check(vis.get_site_node(site) != null and vis.get_site_node(site).mesh is SphereMesh, "site visual")

	# Reloading the world rebuilds the visuals; freeing the model clears them.
	w.load_model("res://models/contacts.xml")
	_check(vis.get_body_node(w.get_nbody() - 1) != null and vis.get_body_node(w.get_nbody()) == null \
		and vis.get_geom_node(1).mesh is SphereMesh, "rebuild on model_loaded")
	w.free_model()
	vis.sync()
	_check(vis.get_body_node(0) == null, "cleared when the model is freed")

	# An explicit `world` works for a visual that lives elsewhere in the tree.
	var w2 := MjWorld.new()
	add_child(w2)
	w2.load_model("res://models/multifile/scene.xml")
	var vis2 := MjVisual.new()
	vis2.world = w2
	add_child(vis2)
	_check(vis2.get_geom_node(1) != null and vis2.get_geom_node(1).mesh is ArrayMesh, "explicit world + file mesh")

	if _ok:
		print("VISUAL TEST: PASS")
		get_tree().quit(0)
	else:
		print("VISUAL TEST: FAIL")
		get_tree().quit(1)
