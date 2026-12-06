#ifndef GODOT_MUJOCO_MJ_WORLD_H
#define GODOT_MUJOCO_MJ_WORLD_H

#include <godot_cpp/classes/node3d.hpp>
#include <godot_cpp/core/binder_common.hpp>
#include <godot_cpp/variant/array.hpp>
#include <godot_cpp/variant/color.hpp>
#include <godot_cpp/variant/dictionary.hpp>
#include <godot_cpp/variant/packed_byte_array.hpp>
#include <godot_cpp/variant/packed_float64_array.hpp>
#include <godot_cpp/variant/packed_int32_array.hpp>
#include <godot_cpp/variant/packed_vector3_array.hpp>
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
// any failed load (the previous model, if any, is left intact);
// `simulation_error(error)` when MuJoCo raises a fatal error while stepping.
//
// Fatal errors: MuJoCo's unrecoverable errors (for example running out of its
// memory arena) would normally terminate the process. They are caught instead:
// the failing call returns false, `last_error` holds the message, and because
// the interrupted call leaves the state half-updated, the simulation is reset
// to the model's initial state (or freed, if the reset fails too).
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
	bool real_time = false;
	double time_scale = 1.0;
	int max_steps_per_tick = 256;
	double time_accumulator = 0.0; // real time owed to the simulation, in seconds
	bool debug_fail_pending = false;

	// Builds a model+data from an in-memory MJCF buffer via MuJoCo's VFS and,
	// on success, swaps it in (leaving any existing model intact on failure).
	bool load_model_from_buffer(const PackedByteArray &bytes, const String &vfs_name);

	// Compiles the model named `main_name` from a populated VFS, runs forward,
	// and swaps it in on success. Takes ownership of `vfs` (always deleted).
	bool commit_vfs_model(mjVFS_ *vfs, const String &main_name);

	bool fail_load(const String &msg);

	// Reports a MuJoCo fatal error caught during `where`, resets the simulation
	// state it left behind, and emits `simulation_error`. Always returns false.
	bool handle_fatal_error(const String &where);

	// Records `msg` as last_error, pushes "MjWorld.<method>: <msg>" and returns
	// false. Shared by the setters added for state / keyframes / mocap.
	bool fail_call(const char *method, const String &msg);

	// Resolves a body index to its mocap slot, or -1 (with last_error set and
	// an error pushed when `method` is given) if the world is not ready, the
	// index is out of range or the body is not a mocap body.
	int mocap_slot(int body_index, const char *method);
	int mocap_slot_quiet(int body_index) const;

	void sync_physics_process();

	// Bindings for the introspection / frame API in mj_world_model.cpp.
	static void _bind_model_methods();

protected:
	static void _bind_methods();

public:
	MjWorld();
	~MjWorld();

	// State components for get_state()/set_state(), mirroring mjtState. OR
	// them together or use one of the presets (STATE_PHYSICS, ...).
	enum StateComponent {
		STATE_TIME = 1 << 0,
		STATE_QPOS = 1 << 1,
		STATE_QVEL = 1 << 2,
		STATE_ACT = 1 << 3,
		STATE_HISTORY = 1 << 4,
		STATE_WARMSTART = 1 << 5,
		STATE_CTRL = 1 << 6,
		STATE_QFRC_APPLIED = 1 << 7,
		STATE_XFRC_APPLIED = 1 << 8,
		STATE_EQ_ACTIVE = 1 << 9,
		STATE_MOCAP_POS = 1 << 10,
		STATE_MOCAP_QUAT = 1 << 11,
		STATE_USERDATA = 1 << 12,
		STATE_PLUGIN = 1 << 13,
		STATE_PLASTIC = 1 << 14,
		STATE_PHYSICS = STATE_QPOS | STATE_QVEL | STATE_ACT | STATE_HISTORY | STATE_PLASTIC,
		STATE_FULLPHYSICS = STATE_TIME | STATE_PHYSICS | STATE_PLUGIN,
		STATE_USER = STATE_CTRL | STATE_QFRC_APPLIED | STATE_XFRC_APPLIED | STATE_EQ_ACTIVE | STATE_MOCAP_POS |
		             STATE_MOCAP_QUAT | STATE_USERDATA,
		STATE_INTEGRATION = STATE_FULLPHYSICS | STATE_USER | STATE_WARMSTART,
	};

	// Lifecycle.
	bool load_model(const String &xml_path);
	bool load_model_from_string(const String &xml_text, const String &virtual_name = String());
	void free_model();
	bool is_ready() const;
	void reset();
	bool step(int n);
	// Advances the simulation by `delta` seconds of real time (scaled by
	// `time_scale`), carrying any remainder smaller than one timestep over to
	// the next call. Runs at most `max_steps_per_tick` steps and drops the
	// backlog beyond that. Returns the number of steps taken, or -1 on error.
	int advance(double delta);
	// Makes the next step() / advance() / auto-step that runs at least one
	// step raise a MuJoCo fatal error, to exercise `simulation_error` handling
	// on demand. Real fatal errors depend on the model and MuJoCo version.
	void debug_fail_next_step();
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
	bool set_timestep(double dt); // false (and push_error) when not ready or dt is not > 0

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

	// State save / restore (mj_getState / mj_setState). `sig` is a bitmask of
	// StateComponent values; the default STATE_INTEGRATION is everything the
	// integrator needs, so restoring it and stepping again reproduces the same
	// trajectory. get_state_size() returns -1 and get_state() an empty array
	// when not ready or `sig` is invalid. set_state() requires an array of
	// exactly get_state_size(sig) values and runs forward() afterwards so
	// poses / sensors / contacts match the restored state.
	int get_state_size(int sig = STATE_INTEGRATION) const;
	PackedFloat64Array get_state(int sig = STATE_INTEGRATION) const;
	bool set_state(const PackedFloat64Array &state, int sig = STATE_INTEGRATION);

	// Keyframes (<keyframe><key .../></keyframe> in MJCF).
	// reset_to_keyframe() resets the data, loads the keyframe
	// (mj_resetDataKeyframe) and runs forward(). save_keyframe() overwrites a
	// keyframe slot with the current state (mj_setKeyframe); slots cannot be
	// added at runtime.
	int get_nkey() const; // -1 when not ready
	int keyframe_id(const String &name) const;
	String keyframe_name(int id) const;
	bool reset_to_keyframe(int key_index);
	bool save_keyframe(int key_index);

	// Mocap bodies (<body mocap="true">): kinematic targets whose pose is set
	// from outside the solver, typically welded to a dynamic body to drag it.
	// All calls take the *body* index (as returned by body_id()) and use the
	// MuJoCo world frame, or Godot's when `y_up` is on. A new pose takes effect on the next step() or
	// forward(). Setters fail on a body that is not a mocap body; getters
	// return a zero vector / identity for one.
	int get_nmocap() const; // -1 when not ready
	bool is_mocap_body(int body_index) const;
	bool set_mocap_position(int body_index, const Vector3 &position);
	Vector3 get_mocap_position(int body_index) const;
	bool set_mocap_quaternion(int body_index, const Quaternion &quaternion);
	Quaternion get_mocap_quaternion(int body_index) const;
	bool set_mocap_transform(int body_index, const Transform3D &transform);
	Transform3D get_mocap_transform(int body_index) const;

	// Ray casting (mj_ray) against the model's geoms, in the MuJoCo world
	// frame (Godot's when `y_up` is on: origin, direction, hit position and
	// normal) and against the poses of the last step()/forward(). `direction`
	// need not be normalized. Returns {} on a miss, otherwise
	// { distance, position, normal, geom_id, geom_name, body_id }.
	//   max_distance   <= 0 means unlimited.
	//   include_static false skips geoms on bodies fixed to the world.
	//   exclude_body   body index whose geoms are ignored (-1: none).
	//   geom_groups    geom groups (0..5) to test; empty tests every group.
	Dictionary raycast(const Vector3 &origin, const Vector3 &direction, double max_distance = 0.0,
	                   bool include_static = true, int exclude_body = -1,
	                   const PackedInt32Array &geom_groups = PackedInt32Array()) const;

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
	Array get_contacts() const; // [{ pos, normal, force, distance, geom1, geom2, body1, body2 }]
	// The same positions / forces as get_contacts(), in the same order, as
	// flat arrays: far cheaper when only those are needed every frame.
	PackedVector3Array get_contact_positions() const;
	PackedVector3Array get_contact_forces() const;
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
	// Auto-step modes. With `real_time` off, every physics tick runs exactly
	// `steps_per_tick` steps, so simulation speed depends on the timestep and
	// the physics tick rate. With it on, every tick runs advance(delta), so
	// simulated time follows wall-clock time (times `time_scale`).
	void set_real_time(bool p_enabled);
	bool get_real_time() const;
	void set_time_scale(double p_scale);
	double get_time_scale() const;
	void set_max_steps_per_tick(int p_steps);
	int get_max_steps_per_tick() const;

	void _ready() override;
	void _physics_process(double delta) override;
};

} // namespace godot

VARIANT_ENUM_CAST(godot::MjWorld::GeomType);
VARIANT_ENUM_CAST(godot::MjWorld::StateComponent);

#endif // GODOT_MUJOCO_MJ_WORLD_H
