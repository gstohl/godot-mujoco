#ifndef GODOT_MUJOCO_MJ_WORLD_H
#define GODOT_MUJOCO_MJ_WORLD_H

#include <godot_cpp/classes/node3d.hpp>
#include <godot_cpp/variant/array.hpp>
#include <godot_cpp/variant/color.hpp>
#include <godot_cpp/variant/dictionary.hpp>
#include <godot_cpp/variant/packed_byte_array.hpp>
#include <godot_cpp/variant/packed_float64_array.hpp>
#include <godot_cpp/variant/quaternion.hpp>
#include <godot_cpp/variant/string.hpp>
#include <godot_cpp/variant/transform3d.hpp>
#include <godot_cpp/variant/typed_array.hpp>
#include <godot_cpp/variant/vector3.hpp>

// Forward declarations keep MuJoCo headers out of this file; the real types are
// pulled in only by mj_world.cpp.
struct mjModel_;
struct mjData_;
struct mjVFS_;

namespace godot {

// MjWorld owns a full MuJoCo simulation (model + data) directly inside the
// engine. No external bridge library and no manual MuJoCo install are needed:
// a prebuilt MuJoCo runtime is fetched at build time and bundled alongside this
// GDExtension.
//
// Threading: an MjWorld holds a single mjModel/mjData pair, which MuJoCo does
// not guard for concurrent access. Use one MjWorld from one thread at a time
// (the same thread that drives its stepping); separate MjWorld instances on
// separate threads are fine.
//
// Signals: `model_loaded` after a successful load; `load_failed(error)` after
// any failed load (the previous model, if any, is left intact).
//
// Getters never push_error. Use `is_ready()` as the authoritative check:
// dimension getters return -1 when not ready; value getters return 0 / empty
// when not ready or out of range. Setters return false, set `last_error`, and
// push_error on failure.
//
// Coordinate frame: MuJoCo is Z-up, Godot is Y-up. With `y_up` off (default)
// every spatial value is the raw MuJoCo world frame. With `y_up` on, every
// Vector3 / Quaternion / Transform3D that crosses the API is expressed in
// Godot's Y-up frame instead: (x, y, z) -> (x, z, -y), a pure change of
// coordinates, so MuJoCo's local +Z becomes Godot's local +Y. Raw arrays
// (qpos, qvel, sensordata, xfrc_applied arrays) are never converted.
//
// MjWorld is a Node3D so a simulation can be placed in a scene: children (for
// example an MjVisual) inherit its transform. Spatial getters are relative to
// the MjWorld node, not the scene root.
class MjWorld : public Node3D {
	GDCLASS(MjWorld, Node3D)

	mjModel_ *model = nullptr;
	mjData_ *data = nullptr;
	String last_error;
	int last_vfs_files = 0;

	String model_path;
	int steps_per_tick = 1;
	bool auto_step = false;
	bool y_up = false;

	// Builds a model+data from an in-memory MJCF buffer via MuJoCo's VFS and,
	// on success, swaps it in (leaving any existing model intact on failure).
	bool load_model_from_buffer(const PackedByteArray &bytes, const String &vfs_name);

	// Compiles the model named `main_name` from a populated VFS, runs forward,
	// and swaps it in on success. Takes ownership of `vfs` (always deleted).
	bool commit_vfs_model(mjVFS_ *vfs, const String &main_name);

	bool fail_load(const String &msg);

	void sync_physics_process();

	// Bindings for the introspection / frame API in mj_world_model.cpp.
	static void _bind_model_methods();

protected:
	static void _bind_methods();

public:
	MjWorld();
	~MjWorld();

	// Lifecycle.
	bool load_model(const String &xml_path);
	bool load_model_from_string(const String &xml_text, const String &virtual_name = String());
	void free_model();
	bool is_ready() const;
	void reset();
	bool step(int n);
	void forward();

	// Model dimensions. -1 when not ready.
	int get_nq() const;
	int get_nv() const;
	int get_nu() const;
	int get_nbody() const;
	int get_njnt() const;
	int get_nsensor() const;

	// Simulation clock. 0 when not ready.
	double get_time() const;
	double get_timestep() const;
	void set_timestep(double dt);

	// Name / id lookup.
	int body_id(const String &name) const;
	int joint_id(const String &name) const;
	int actuator_id(const String &name) const;
	int sensor_id(const String &name) const;
	String body_name(int id) const;
	String joint_name(int id) const;
	String actuator_name(int id) const;
	String sensor_name(int id) const;

	// Scalar control access. Setters return false (and push an error) on a bad
	// index rather than silently ignoring the write.
	bool set_ctrl(int index, double value);
	double get_ctrl(int index) const;

	// Batch state access. Setters require an array whose size exactly matches
	// the corresponding dimension (nq/nv/nu); a mismatch returns false and
	// pushes an error instead of silently truncating.
	PackedFloat64Array get_qpos() const;
	bool set_qpos(const PackedFloat64Array &values);
	PackedFloat64Array get_qvel() const;
	bool set_qvel(const PackedFloat64Array &values);
	PackedFloat64Array get_ctrl_array() const;
	bool set_ctrl_array(const PackedFloat64Array &values);

	// External forces: per-body Cartesian force/torque in the MuJoCo world
	// frame (data->xfrc_applied, applied at the body's center of mass). The
	// Vector3 forms follow `y_up`; the *_array forms are always raw. MuJoCo
	// consumes it on every step until changed or reset(); zero_xfrc_applied()
	// clears it. Setters return false (and push an error) on a bad index or a
	// size mismatch.
	bool set_xfrc_applied(int body_index, const Vector3 &force, const Vector3 &torque = Vector3());
	Dictionary get_xfrc_applied(int body_index) const; // { "force": Vector3, "torque": Vector3 }
	PackedFloat64Array get_xfrc_applied_array() const; // 6 per body: force xyz, torque xyz
	bool set_xfrc_applied_array(const PackedFloat64Array &values);
	void zero_xfrc_applied();

	// Sensor readout.
	PackedFloat64Array get_sensordata() const;
	PackedFloat64Array get_sensor(int sensor_index) const;

	// Kinematics queries (MuJoCo world frame, or Godot's when `y_up` is on).
	Vector3 body_world_position(int body_index) const;
	Quaternion body_world_quaternion(int body_index) const;
	Transform3D body_world_transform(int body_index) const;

	// Diagnostics.
	String get_mujoco_version() const;
	String get_last_error() const;
	int get_last_vfs_files() const;

	// Debugging: live solver / physics introspection.
	int get_ncon() const; // number of active contacts; -1 when not ready
	double get_kinetic_energy() const;
	double get_potential_energy() const;
	Dictionary get_warnings() const; // { warning_name: count } for non-zero warnings
	bool has_warnings() const;
	Dictionary get_debug_info() const; // aggregate snapshot for logging/inspection

	// Visual-debug geometry (same frame rule; feeds the MjDebugDraw overlay).
	Array get_contacts() const;         // [{ pos, normal, force, distance }]
	Vector3 get_center_of_mass() const; // whole-model COM
	Vector3 get_joint_anchor(int joint_index) const;
	Vector3 get_joint_axis(int joint_index) const;

	// --- Model introspection and frames (mj_world_model.cpp) ----------------

	// Geom types, matching mjtGeom.
	enum GeomType {
		GEOM_PLANE = 0,
		GEOM_HFIELD = 1,
		GEOM_SPHERE = 2,
		GEOM_CAPSULE = 3,
		GEOM_ELLIPSOID = 4,
		GEOM_CYLINDER = 5,
		GEOM_BOX = 6,
		GEOM_MESH = 7,
		GEOM_SDF = 8,
	};

	// Express spatial values in Godot's Y-up frame (see the class comment).
	void set_y_up(bool p_enabled);
	bool is_y_up() const;

	int get_ngeom() const;
	int get_nsite() const;
	int get_nmesh() const;
	int geom_id(const String &name) const;
	int site_id(const String &name) const;
	String geom_name(int id) const;
	String site_name(int id) const;
	String mesh_name(int id) const;

	// Geoms. `geom_size` is MuJoCo's raw per-type size triple (never axis
	// converted); `geom_rgba` is the colour MuJoCo would render, i.e. the
	// material's unless the geom sets its own. `geom_mesh` is the mesh id for
	// mesh / SDF geoms and -1 otherwise.
	int geom_body(int geom_index) const;
	int geom_type(int geom_index) const;
	int geom_group(int geom_index) const;
	int geom_mesh(int geom_index) const;
	Vector3 geom_size(int geom_index) const;
	Color geom_rgba(int geom_index) const;
	Transform3D geom_local_transform(int geom_index) const; // relative to its body
	Transform3D geom_world_transform(int geom_index) const;
	Dictionary get_geom_info(int geom_index) const;

	// Sites.
	int site_body(int site_index) const;
	int site_type(int site_index) const;
	int site_group(int site_index) const;
	Vector3 site_size(int site_index) const;
	Color site_rgba(int site_index) const;
	Transform3D site_local_transform(int site_index) const;
	Transform3D site_world_transform(int site_index) const;
	Dictionary get_site_info(int site_index) const;

	// Triangle data of a compiled mesh asset as Godot surface arrays (vertex,
	// normal and, when present, UV), ready for
	// ArrayMesh.add_surface_from_arrays(Mesh.PRIMITIVE_TRIANGLES, arrays).
	// Wound for Godot (clockwise front faces). Empty on a bad id.
	Array get_mesh_arrays(int mesh_id) const;

	// Bulk poses: one Transform3D per body / geom / site, in id order.
	TypedArray<Transform3D> get_body_world_transforms() const;
	TypedArray<Transform3D> get_geom_world_transforms() const;
	TypedArray<Transform3D> get_site_world_transforms() const;

	// C++-only access for sibling classes (MjVisual). Null when not ready.
	const mjModel_ *get_model_ptr() const { return model; }
	const mjData_ *get_data_ptr() const { return data; }
	Array build_mesh_arrays(int mesh_id, bool p_y_up) const;

	// Inspector-exposed properties. Setting `model_path` while the node is
	// in-tree (and not in the editor) reloads the model immediately.
	void set_model_path(const String &p_path);
	String get_model_path() const;
	void set_steps_per_tick(int p_steps);
	int get_steps_per_tick() const;
	void set_auto_step(bool p_enabled);
	bool get_auto_step() const;

	void _ready() override;
	void _physics_process(double delta) override;
};

} // namespace godot

VARIANT_ENUM_CAST(godot::MjWorld::GeomType);

#endif // GODOT_MUJOCO_MJ_WORLD_H
