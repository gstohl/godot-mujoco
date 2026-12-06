#include "mj_world.h"

#include "mj_error.h"
#include "mj_frame.h"

#include <godot_cpp/classes/dir_access.hpp>
#include <godot_cpp/classes/engine.hpp>
#include <godot_cpp/classes/file_access.hpp>
#include <godot_cpp/classes/xml_parser.hpp>
#include <godot_cpp/core/class_db.hpp>
#include <godot_cpp/core/math.hpp>
#include <godot_cpp/templates/local_vector.hpp>
#include <godot_cpp/variant/basis.hpp>
#include <godot_cpp/variant/utility_functions.hpp>

#include <mujoco/mujoco.h>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <type_traits>
#include <vector>

using namespace godot;

// Keep the warning-name table aligned with mjtWarning. A new MuJoCo release
// that adds/removes a warning makes this a compile error instead of silently
// mislabeling get_warnings() keys.
static_assert(mjNWARNING == 7, "Update kWarningNames to match mjtWarning in this MuJoCo version");

static PackedFloat64Array copy_mjt_array(const mjtNum *src, int n) {
	PackedFloat64Array out;
	if (src == nullptr || n <= 0) {
		return out;
	}
	out.resize(n);
	double *dst = out.ptrw();
	if constexpr (std::is_same_v<mjtNum, double>) {
		memcpy(dst, src, sizeof(double) * static_cast<size_t>(n));
	} else {
		for (int i = 0; i < n; ++i) {
			dst[i] = static_cast<double>(src[i]);
		}
	}
	return out;
}

static void write_mjt_array(mjtNum *dst, const PackedFloat64Array &values, int n) {
	const double *src = values.ptr();
	if constexpr (std::is_same_v<mjtNum, double>) {
		memcpy(dst, src, sizeof(double) * static_cast<size_t>(n));
	} else {
		for (int i = 0; i < n; ++i) {
			dst[i] = static_cast<mjtNum>(src[i]);
		}
	}
}

static String gmj_norm_rel(const String &p) {
	return p.replace("\\", "/").strip_edges();
}

static bool gmj_should_skip_dir(const String &fn) {
	return fn.begins_with(".") || fn == "addons";
}

static bool gmj_should_skip_file(const String &fn) {
	return fn.ends_with(".import") || fn.ends_with(".uid") || fn.ends_with(".so") || fn.ends_with(".dll") ||
	       fn.ends_with(".dylib") || fn.ends_with(".a") || fn.ends_with(".exe") || fn.ends_with(".lib");
}

static bool gmj_vfs_add(mjVFS *vfs, const String &key, const PackedByteArray &bytes, int &added) {
	if (key.is_empty() || bytes.is_empty()) {
		return false;
	}
	const CharString key_cs = key.utf8();
	if (mj_addBufferVFS(vfs, key_cs.get_data(), bytes.ptr(), (int)bytes.size()) == 0) {
		++added;
		return true;
	}
	return false;
}

// Recursively add every *asset-like* file under `dir`, keyed by its path
// relative to the model's base directory. Skips editor/VCS/addon dirs and
// binaries MuJoCo cannot consume.
static void gmj_add_dir_to_vfs(mjVFS *vfs, const String &dir, const String &rel_prefix, int &added) {
	// Static queries avoid wrapping a platform-specific DirAccess instance.
	const PackedStringArray directories = DirAccess::get_directories_at(dir);
	for (int64_t i = 0; i < directories.size(); ++i) {
		const String name = directories[i];
		if (!gmj_should_skip_dir(name)) {
			gmj_add_dir_to_vfs(vfs, dir.path_join(name), rel_prefix + name + String("/"), added);
		}
	}
	const PackedStringArray files = DirAccess::get_files_at(dir);
	for (int64_t i = 0; i < files.size(); ++i) {
		const String name = files[i];
		if (!gmj_should_skip_file(name)) {
			const PackedByteArray b = FileAccess::get_file_as_bytes(dir.path_join(name));
			gmj_vfs_add(vfs, rel_prefix + name, b, added);
		}
	}
}

// Where a path written in the MJCF lives in Godot's filesystem. Relative paths
// are taken from `base_dir` and may climb out of it with "..": simplify_path()
// folds those segments, so "res://models/../assets/a.obj" reads
// "res://assets/a.obj". Absolute paths (res://, user://, OS paths) are used as is.
static String gmj_disk_path(const String &base_dir, const String &rel) {
	if (rel.is_absolute_path()) {
		return rel.simplify_path();
	}
	return base_dir.path_join(rel).simplify_path();
}

// One file reference found in an MJCF document.
struct GmjFileRef {
	String file;    // attribute value, slashes normalized
	String xml_dir; // directory of the referencing MJCF, relative to the model's base dir
	bool is_model;  // <model file="..."> child model, scanned for its own assets
};

// Everything the asset scan needs from one MJCF document and its includes.
struct GmjMjcfScan {
	String meshdir;
	String texturedir;
	String assetdir;
	std::vector<GmjFileRef> refs;
};

// Attributes that name a file on any MJCF element. `file` covers mesh,
// texture, hfield, skin, flexcomp and model; the rest are the separate faces
// of a cube texture.
static const char *const kGmjFileAttrs[] = {"file",     "fileright", "fileleft", "fileup",
                                            "filedown", "filefront", "fileback"};

// Reads `file` (tried under each of `prefixes`, in order) into the VFS. The VFS
// key is the path as MuJoCo composes it (prefix + file), plus the bare
// attribute value, so the lookup succeeds whichever directory rule applies.
static bool gmj_add_ref_to_vfs(mjVFS *vfs, const String &base_dir, const String &file,
                               const PackedStringArray &prefixes, int &added, String &out_key,
                               PackedByteArray &out_bytes) {
	if (file.is_empty()) {
		return false;
	}
	PackedStringArray candidates;
	if (file.is_absolute_path()) {
		candidates.push_back(file);
	} else {
		for (int64_t i = 0; i < prefixes.size(); ++i) {
			const String candidate = prefixes[i].is_empty() ? file : prefixes[i].path_join(file);
			if (!candidates.has(candidate)) {
				candidates.push_back(candidate);
			}
		}
	}
	for (int64_t i = 0; i < candidates.size(); ++i) {
		const String disk = gmj_disk_path(base_dir, candidates[i]);
		if (!FileAccess::file_exists(disk)) {
			continue;
		}
		out_bytes = FileAccess::get_file_as_bytes(disk);
		if (out_bytes.is_empty()) {
			continue;
		}
		out_key = candidates[i];
		gmj_vfs_add(vfs, out_key, out_bytes, added);
		if (out_key != file) {
			gmj_vfs_add(vfs, file, out_bytes, added);
		}
		return true;
	}
	return false;
}

// Parses one MJCF document with a real XML parser (so comments, CDATA and
// attribute spacing are handled correctly) and records its compiler resource
// directories and file references. <include> files are added to the VFS and
// scanned in place, since MuJoCo merges them into the including document.
static void gmj_scan_mjcf(mjVFS *vfs, const String &base_dir, const String &rel_xml, const PackedByteArray &bytes,
                          GmjMjcfScan &scan, int &added, PackedStringArray &visited) {
	if (rel_xml.is_empty() || bytes.is_empty() || visited.has(rel_xml)) {
		return;
	}
	visited.push_back(rel_xml);

	Ref<XMLParser> parser;
	parser.instantiate();
	if (parser.is_null() || parser->open_buffer(bytes) != OK) {
		return; // MuJoCo reports the actual parse error when it loads the file.
	}

	const String xml_dir = rel_xml.get_base_dir();
	while (parser->read() == OK) {
		if (parser->get_node_type() != XMLParser::NODE_ELEMENT) {
			continue;
		}
		const String element = parser->get_node_name();

		if (element == "compiler") {
			if (parser->has_attribute("meshdir")) {
				scan.meshdir = gmj_norm_rel(parser->get_named_attribute_value("meshdir"));
			}
			if (parser->has_attribute("texturedir")) {
				scan.texturedir = gmj_norm_rel(parser->get_named_attribute_value("texturedir"));
			}
			if (parser->has_attribute("assetdir")) {
				scan.assetdir = gmj_norm_rel(parser->get_named_attribute_value("assetdir"));
			}
			continue;
		}

		if (element == "include") {
			if (!parser->has_attribute("file")) {
				continue;
			}
			const String file = gmj_norm_rel(parser->get_named_attribute_value("file"));
			PackedStringArray prefixes;
			prefixes.push_back(xml_dir);
			prefixes.push_back(String());
			String key;
			PackedByteArray include_bytes;
			if (gmj_add_ref_to_vfs(vfs, base_dir, file, prefixes, added, key, include_bytes)) {
				gmj_scan_mjcf(vfs, base_dir, key, include_bytes, scan, added, visited);
			}
			continue;
		}

		for (const char *attr : kGmjFileAttrs) {
			if (!parser->has_attribute(attr)) {
				continue;
			}
			GmjFileRef ref;
			ref.file = gmj_norm_rel(parser->get_named_attribute_value(attr));
			ref.xml_dir = xml_dir;
			ref.is_model = element == "model";
			if (!ref.file.is_empty()) {
				scan.refs.push_back(ref);
			}
		}
	}
}

// Walk an MJCF document for <include file>, compiler meshdir / texturedir /
// assetdir, and file attributes of asset elements. Only those referenced paths
// (plus the contents of compiler resource dirs) are copied into the VFS, never
// the whole project tree, so a model sitting next to addons/ or .godot/ stays
// cheap.
static void gmj_populate_vfs_from_mjcf(mjVFS *vfs, const String &base_dir, const String &rel_xml,
                                       const PackedByteArray &bytes, int &added, PackedStringArray &visited) {
	// Scan the whole include tree first: a <compiler> may come after the assets
	// that depend on it, or live in an included file.
	GmjMjcfScan scan;
	gmj_scan_mjcf(vfs, base_dir, rel_xml, bytes, scan, added, visited);

	PackedStringArray resource_dirs;
	const String dirs[3] = {scan.meshdir, scan.texturedir, scan.assetdir};
	for (const String &dir : dirs) {
		if (!dir.is_empty() && !resource_dirs.has(dir)) {
			resource_dirs.push_back(dir);
		}
	}
	for (int64_t i = 0; i < resource_dirs.size(); ++i) {
		const String dir = resource_dirs[i];
		gmj_add_dir_to_vfs(vfs, gmj_disk_path(base_dir, dir), dir.ends_with("/") ? dir : dir + String("/"),
		                   added);
	}

	for (const GmjFileRef &ref : scan.refs) {
		PackedStringArray prefixes;
		prefixes.push_back(ref.xml_dir);
		prefixes.push_back(String());
		prefixes.append_array(resource_dirs);
		String key;
		PackedByteArray ref_bytes;
		if (!gmj_add_ref_to_vfs(vfs, base_dir, ref.file, prefixes, added, key, ref_bytes)) {
			continue; // MuJoCo names the missing file in its load error.
		}
		if (ref.is_model) {
			// A child model is a complete MJCF document with its own compiler
			// settings and assets.
			gmj_populate_vfs_from_mjcf(vfs, base_dir, key, ref_bytes, added, visited);
		}
	}
}

MjWorld::MjWorld() {}

MjWorld::~MjWorld() {
	free_model();
}

void MjWorld::free_model() {
	if (data != nullptr) {
		mj_deleteData(data);
		data = nullptr;
	}
	if (model != nullptr) {
		mj_deleteModel(model);
		model = nullptr;
	}
	last_error = "";
	last_vfs_files = 0;
	time_accumulator = 0.0;
	debug_fail_pending = false;
}

bool MjWorld::fail_load(const String &msg) {
	last_error = msg;
	UtilityFunctions::push_error("MjWorld: " + last_error);
	emit_signal("load_failed", last_error);
	return false;
}

bool MjWorld::commit_vfs_model(mjVFS_ *vfs, const String &main_name) {
	const CharString main_cs = main_name.utf8();
	const char *main_ptr = main_cs.get_data();
	char error[1024] = {0};
	mjModel *new_model = nullptr;
	// Every call below runs guarded: a MuJoCo fatal error fails this load
	// instead of terminating the process.
	const bool parsed = gmj_guarded([&]() { new_model = mj_loadXML(main_ptr, vfs, error, sizeof(error)); });
	mj_deleteVFS(vfs);
	if (!parsed) {
		return fail_load("MuJoCo fatal error while compiling the model: " + gmj_last_fatal_error());
	}
	if (new_model == nullptr) {
		// Keep any currently loaded model intact (load-then-swap).
		return fail_load(String::utf8(error));
	}

	mjData *new_data = nullptr;
	// Enable energy computation and run forward once so kinematics, sensors,
	// COM and energy are valid on the first frame (before any step()).
	new_model->opt.enableflags |= mjENBL_ENERGY;
	const bool initialized = gmj_guarded([&]() {
		new_data = mj_makeData(new_model);
		if (new_data != nullptr) {
			mj_forward(new_model, new_data);
		}
	});
	if (!initialized || new_data == nullptr) {
		if (new_data != nullptr) {
			mj_deleteData(new_data);
		}
		mj_deleteModel(new_model);
		return fail_load(initialized ? String("failed to allocate mjData")
		                             : "MuJoCo fatal error while initializing the model: " +
		                                       gmj_last_fatal_error());
	}

	// Success: swap in the new model/data and release the old. Preserve the
	// VFS file count from this load — free_model() would otherwise zero it.
	const int vfs_keep = last_vfs_files;
	free_model();
	model = new_model;
	data = new_data;
	last_error = "";
	last_vfs_files = vfs_keep;
	emit_signal("model_loaded");
	return true;
}

bool MjWorld::load_model(const String &xml_path) {
	if (xml_path.is_empty()) {
		last_vfs_files = 0;
		return fail_load("model path is empty");
	}

	// Read through Godot's filesystem rather than a raw OS path so res:// works
	// in an exported game (packed into the PCK), not only in the editor.
	const PackedByteArray bytes = FileAccess::get_file_as_bytes(xml_path);
	if (bytes.is_empty()) {
		last_vfs_files = 0;
		return fail_load("could not read model file: " + xml_path);
	}

	String main_name = xml_path.get_file();
	if (main_name.is_empty()) {
		main_name = "model.xml";
	}

	mjVFS vfs;
	mj_defaultVFS(&vfs);
	int added = 0;
	gmj_vfs_add(&vfs, main_name, bytes, added);

	const String base_dir = xml_path.get_base_dir();
	if (!base_dir.is_empty()) {
		PackedStringArray visited;
		gmj_populate_vfs_from_mjcf(&vfs, base_dir, main_name, bytes, added, visited);
	}

	last_vfs_files = added;
	return commit_vfs_model(&vfs, main_name);
}

bool MjWorld::load_model_from_string(const String &xml_text, const String &virtual_name) {
	if (xml_text.is_empty()) {
		last_vfs_files = 0;
		return fail_load("model string is empty");
	}
	const String name = virtual_name.is_empty() ? String("model.xml") : virtual_name;
	return load_model_from_buffer(xml_text.to_utf8_buffer(), name);
}

bool MjWorld::load_model_from_buffer(const PackedByteArray &bytes, const String &vfs_name) {
	// Single-buffer load (no sibling assets), used for in-memory strings.
	mjVFS vfs;
	mj_defaultVFS(&vfs);
	int added = 0;
	if (!gmj_vfs_add(&vfs, vfs_name, bytes, added)) {
		mj_deleteVFS(&vfs);
		last_vfs_files = 0;
		return fail_load("mj_addBufferVFS failed");
	}
	last_vfs_files = added;
	return commit_vfs_model(&vfs, vfs_name);
}

bool MjWorld::is_ready() const {
	return model != nullptr && data != nullptr;
}

bool MjWorld::handle_fatal_error(const String &where) {
	const String message = "MuJoCo fatal error in " + where + ": " + gmj_last_fatal_error();
	UtilityFunctions::push_error("MjWorld: " + message);

	// The interrupted call left mjData half-updated. Put it back into the
	// model's initial state; if even that fails, the model itself is unusable.
	mjModel *m = model;
	mjData *d = data;
	const bool recovered = gmj_guarded([&]() {
		mj_resetData(m, d);
		mj_forward(m, d);
	});
	time_accumulator = 0.0;
	if (!recovered) {
		free_model();
		UtilityFunctions::push_error("MjWorld: the model could not be reset after the error and was freed");
	}
	last_error = message;
	emit_signal("simulation_error", last_error);
	return false;
}

void MjWorld::reset() {
	if (!is_ready()) {
		return;
	}
	time_accumulator = 0.0;
	mjModel *m = model;
	mjData *d = data;
	// Recompute derived quantities so queries are valid immediately after reset.
	if (!gmj_guarded([&]() {
		    mj_resetData(m, d);
		    mj_forward(m, d);
	    })) {
		handle_fatal_error("reset");
	}
}

bool MjWorld::step(int n) {
	if (!is_ready()) {
		last_error = "world is not ready";
		return false;
	}
	if (n <= 0) {
		return true; // no-op for zero/negative counts
	}
	mjModel *m = model;
	mjData *d = data;
	const bool inject_fault = debug_fail_pending;
	debug_fail_pending = false;
	if (!gmj_guarded([&]() {
		    if (inject_fault) {
			    // Raised through MuJoCo's own error function, so it takes
			    // exactly the path a real engine error takes.
			    mju_error("fatal error injected by debug_fail_next_step()");
		    }
		    for (int i = 0; i < n; ++i) {
			    mj_step(m, d);
		    }
	    })) {
		return handle_fatal_error("step");
	}
	return true;
}

int MjWorld::advance(double delta) {
	if (!is_ready()) {
		last_error = "world is not ready";
		return -1;
	}
	if (!std::isfinite(delta) || delta < 0.0) {
		last_error = "advance expects a finite, non-negative delta, got " + String::num(delta);
		UtilityFunctions::push_error("MjWorld.advance: " + last_error);
		return -1;
	}
	const double dt = (double)model->opt.timestep;
	if (!(dt > 0.0)) {
		last_error = "model timestep must be positive";
		UtilityFunctions::push_error("MjWorld.advance: " + last_error);
		return -1;
	}

	time_accumulator += delta * time_scale;
	// The epsilon keeps a delta that is an exact multiple of the timestep from
	// losing a step to floating-point rounding.
	double due = std::floor(time_accumulator / dt + 1e-9);
	if (due < 0.0) {
		due = 0.0;
	}
	int steps;
	if (due > (double)max_steps_per_tick) {
		// Simulation cannot keep up (or the frame hitched): run the cap and
		// drop the backlog rather than fall further behind every tick.
		steps = max_steps_per_tick;
		time_accumulator = 0.0;
	} else {
		steps = (int)due;
		time_accumulator -= (double)steps * dt;
		if (time_accumulator < 0.0) {
			time_accumulator = 0.0;
		}
	}
	if (!step(steps)) {
		return -1;
	}
	return steps;
}

void MjWorld::debug_fail_next_step() {
	debug_fail_pending = true;
}

void MjWorld::forward() {
	if (!is_ready()) {
		return;
	}
	mjModel *m = model;
	mjData *d = data;
	if (!gmj_guarded([&]() { mj_forward(m, d); })) {
		handle_fatal_error("forward");
	}
}

int MjWorld::get_nq() const {
	return is_ready() ? model->nq : -1;
}

int MjWorld::get_nv() const {
	return is_ready() ? model->nv : -1;
}

int MjWorld::get_nu() const {
	return is_ready() ? model->nu : -1;
}

int MjWorld::get_nbody() const {
	return is_ready() ? model->nbody : -1;
}

int MjWorld::get_njnt() const {
	return is_ready() ? model->njnt : -1;
}

int MjWorld::get_nsensor() const {
	return is_ready() ? model->nsensor : -1;
}

double MjWorld::get_time() const {
	return is_ready() ? (double)data->time : 0.0;
}

double MjWorld::get_timestep() const {
	return is_ready() ? (double)model->opt.timestep : 0.0;
}

bool MjWorld::set_timestep(double dt) {
	if (!is_ready()) {
		last_error = "world is not ready";
		UtilityFunctions::push_error("MjWorld.set_timestep: " + last_error);
		return false;
	}
	if (!std::isfinite(dt) || dt <= 0.0) {
		last_error = "timestep must be a finite value greater than zero, got " + String::num(dt);
		UtilityFunctions::push_error("MjWorld.set_timestep: " + last_error);
		return false;
	}
	model->opt.timestep = (mjtNum)dt;
	return true;
}

int MjWorld::body_id(const String &name) const {
	if (!is_ready()) {
		return -1;
	}
	return mj_name2id(model, mjOBJ_BODY, name.utf8().get_data());
}

int MjWorld::joint_id(const String &name) const {
	if (!is_ready()) {
		return -1;
	}
	return mj_name2id(model, mjOBJ_JOINT, name.utf8().get_data());
}

int MjWorld::actuator_id(const String &name) const {
	if (!is_ready()) {
		return -1;
	}
	return mj_name2id(model, mjOBJ_ACTUATOR, name.utf8().get_data());
}

int MjWorld::sensor_id(const String &name) const {
	if (!is_ready()) {
		return -1;
	}
	return mj_name2id(model, mjOBJ_SENSOR, name.utf8().get_data());
}

String MjWorld::body_name(int id) const {
	if (!is_ready() || id < 0 || id >= model->nbody) {
		return String();
	}
	const char *name = mj_id2name(model, mjOBJ_BODY, id);
	return name != nullptr ? String::utf8(name) : String();
}

String MjWorld::joint_name(int id) const {
	if (!is_ready() || id < 0 || id >= model->njnt) {
		return String();
	}
	const char *name = mj_id2name(model, mjOBJ_JOINT, id);
	return name != nullptr ? String::utf8(name) : String();
}

String MjWorld::actuator_name(int id) const {
	if (!is_ready() || id < 0 || id >= model->nu) {
		return String();
	}
	const char *name = mj_id2name(model, mjOBJ_ACTUATOR, id);
	return name != nullptr ? String::utf8(name) : String();
}

String MjWorld::sensor_name(int id) const {
	if (!is_ready() || id < 0 || id >= model->nsensor) {
		return String();
	}
	const char *name = mj_id2name(model, mjOBJ_SENSOR, id);
	return name != nullptr ? String::utf8(name) : String();
}

bool MjWorld::set_ctrl(int index, double value) {
	if (!is_ready()) {
		last_error = "world is not ready";
		UtilityFunctions::push_error("MjWorld.set_ctrl: " + last_error);
		return false;
	}
	if (index < 0 || index >= model->nu) {
		last_error = "actuator index out of range: " + String::num_int64(index);
		UtilityFunctions::push_error("MjWorld.set_ctrl: " + last_error);
		return false;
	}
	data->ctrl[index] = (mjtNum)value;
	return true;
}

double MjWorld::get_ctrl(int index) const {
	if (!is_ready() || index < 0 || index >= model->nu) {
		return 0.0;
	}
	return (double)data->ctrl[index];
}

PackedFloat64Array MjWorld::get_qpos() const {
	if (!is_ready()) {
		return PackedFloat64Array();
	}
	return copy_mjt_array(data->qpos, model->nq);
}

bool MjWorld::set_qpos(const PackedFloat64Array &values) {
	if (!is_ready()) {
		last_error = "world is not ready";
		UtilityFunctions::push_error("MjWorld.set_qpos: " + last_error);
		return false;
	}
	if ((int)values.size() != model->nq) {
		last_error = "set_qpos expects " + String::num_int64(model->nq) + " values, got " +
		             String::num_int64(values.size());
		UtilityFunctions::push_error("MjWorld.set_qpos: " + last_error);
		return false;
	}
	write_mjt_array(data->qpos, values, model->nq);
	return true;
}

PackedFloat64Array MjWorld::get_qvel() const {
	if (!is_ready()) {
		return PackedFloat64Array();
	}
	return copy_mjt_array(data->qvel, model->nv);
}

bool MjWorld::set_qvel(const PackedFloat64Array &values) {
	if (!is_ready()) {
		last_error = "world is not ready";
		UtilityFunctions::push_error("MjWorld.set_qvel: " + last_error);
		return false;
	}
	if ((int)values.size() != model->nv) {
		last_error = "set_qvel expects " + String::num_int64(model->nv) + " values, got " +
		             String::num_int64(values.size());
		UtilityFunctions::push_error("MjWorld.set_qvel: " + last_error);
		return false;
	}
	write_mjt_array(data->qvel, values, model->nv);
	return true;
}

PackedFloat64Array MjWorld::get_ctrl_array() const {
	if (!is_ready()) {
		return PackedFloat64Array();
	}
	return copy_mjt_array(data->ctrl, model->nu);
}

bool MjWorld::set_ctrl_array(const PackedFloat64Array &values) {
	if (!is_ready()) {
		last_error = "world is not ready";
		UtilityFunctions::push_error("MjWorld.set_ctrl_array: " + last_error);
		return false;
	}
	if ((int)values.size() != model->nu) {
		last_error = "set_ctrl_array expects " + String::num_int64(model->nu) + " values, got " +
		             String::num_int64(values.size());
		UtilityFunctions::push_error("MjWorld.set_ctrl_array: " + last_error);
		return false;
	}
	write_mjt_array(data->ctrl, values, model->nu);
	return true;
}

bool MjWorld::set_xfrc_applied(int body_index, const Vector3 &force, const Vector3 &torque) {
	if (!is_ready()) {
		last_error = "world is not ready";
		UtilityFunctions::push_error("MjWorld.set_xfrc_applied: " + last_error);
		return false;
	}
	if (body_index < 0 || body_index >= model->nbody) {
		last_error = "body index out of range: " + String::num_int64(body_index);
		UtilityFunctions::push_error("MjWorld.set_xfrc_applied: " + last_error);
		return false;
	}
	mjtNum *xfrc = data->xfrc_applied + (6 * body_index);
	const Vector3 f = gmj::to_mujoco(force, y_up);
	const Vector3 t = gmj::to_mujoco(torque, y_up);
	xfrc[0] = (mjtNum)f.x;
	xfrc[1] = (mjtNum)f.y;
	xfrc[2] = (mjtNum)f.z;
	xfrc[3] = (mjtNum)t.x;
	xfrc[4] = (mjtNum)t.y;
	xfrc[5] = (mjtNum)t.z;
	return true;
}

Dictionary MjWorld::get_xfrc_applied(int body_index) const {
	Dictionary out;
	if (!is_ready() || body_index < 0 || body_index >= model->nbody) {
		return out;
	}
	const mjtNum *xfrc = data->xfrc_applied + (6 * body_index);
	out["force"] = gmj::vec(xfrc, y_up);
	out["torque"] = gmj::vec(xfrc + 3, y_up);
	return out;
}

PackedFloat64Array MjWorld::get_xfrc_applied_array() const {
	if (!is_ready()) {
		return PackedFloat64Array();
	}
	return copy_mjt_array(data->xfrc_applied, 6 * model->nbody);
}

bool MjWorld::set_xfrc_applied_array(const PackedFloat64Array &values) {
	if (!is_ready()) {
		last_error = "world is not ready";
		UtilityFunctions::push_error("MjWorld.set_xfrc_applied_array: " + last_error);
		return false;
	}
	const int expected = 6 * model->nbody;
	if ((int)values.size() != expected) {
		last_error = "set_xfrc_applied_array expects " + String::num_int64(expected) +
		             " values (6 per body: force xyz, torque xyz), got " + String::num_int64(values.size());
		UtilityFunctions::push_error("MjWorld.set_xfrc_applied_array: " + last_error);
		return false;
	}
	write_mjt_array(data->xfrc_applied, values, expected);
	return true;
}

void MjWorld::zero_xfrc_applied() {
	if (!is_ready()) {
		return;
	}
	memset(data->xfrc_applied, 0, sizeof(mjtNum) * 6 * (size_t)model->nbody);
}

bool MjWorld::fail_call(const char *method, const String &msg) {
	last_error = msg;
	UtilityFunctions::push_error(String("MjWorld.") + method + String(": ") + last_error);
	return false;
}

// The mirrored enum is bound to GDScript; keep it in lockstep with mjtState.
static_assert(mjNSTATE == 15, "Update MjWorld::StateComponent to match mjtState in this MuJoCo version");
static_assert((int)MjWorld::STATE_PHYSICS == (int)mjSTATE_PHYSICS, "STATE_PHYSICS out of sync with mjtState");
static_assert((int)MjWorld::STATE_FULLPHYSICS == (int)mjSTATE_FULLPHYSICS,
              "STATE_FULLPHYSICS out of sync with mjtState");
static_assert((int)MjWorld::STATE_USER == (int)mjSTATE_USER, "STATE_USER out of sync with mjtState");
static_assert((int)MjWorld::STATE_INTEGRATION == (int)mjSTATE_INTEGRATION,
              "STATE_INTEGRATION out of sync with mjtState");

// mj_stateSize() treats an out-of-range signature as a fatal error, so it must
// be rejected before it reaches MuJoCo.
static bool gmj_valid_state_sig(int sig) {
	return sig > 0 && sig < (1 << mjNSTATE);
}

int MjWorld::get_state_size(int sig) const {
	if (!is_ready() || !gmj_valid_state_sig(sig)) {
		return -1;
	}
	return mj_stateSize(model, sig);
}

PackedFloat64Array MjWorld::get_state(int sig) const {
	PackedFloat64Array out;
	if (!is_ready() || !gmj_valid_state_sig(sig)) {
		return out;
	}
	const int n = mj_stateSize(model, sig);
	if (n <= 0) {
		return out;
	}
	out.resize(n);
	if constexpr (std::is_same_v<mjtNum, double>) {
		mj_getState(model, data, out.ptrw(), sig);
	} else {
		LocalVector<mjtNum> tmp;
		tmp.resize(n);
		mj_getState(model, data, tmp.ptr(), sig);
		double *dst = out.ptrw();
		for (int i = 0; i < n; ++i) {
			dst[i] = static_cast<double>(tmp[i]);
		}
	}
	return out;
}

bool MjWorld::set_state(const PackedFloat64Array &state, int sig) {
	if (!is_ready()) {
		return fail_call("set_state", "world is not ready");
	}
	if (!gmj_valid_state_sig(sig)) {
		return fail_call("set_state", "invalid state signature: " + String::num_int64(sig));
	}
	const int n = mj_stateSize(model, sig);
	if ((int)state.size() != n) {
		return fail_call("set_state", "set_state expects " + String::num_int64(n) + " values for signature " +
		                                      String::num_int64(sig) + ", got " +
		                                      String::num_int64(state.size()));
	}
	if (n > 0) {
		if constexpr (std::is_same_v<mjtNum, double>) {
			mj_setState(model, data, state.ptr(), sig);
		} else {
			LocalVector<mjtNum> tmp;
			tmp.resize(n);
			write_mjt_array(tmp.ptr(), state, n);
			mj_setState(model, data, tmp.ptr(), sig);
		}
	}
	// Recompute derived quantities so queries match the restored state. This
	// does not touch the integration state itself, so stepping on from here
	// reproduces the original trajectory.
	mjModel *m = model;
	mjData *d = data;
	if (!gmj_guarded([&]() { mj_forward(m, d); })) {
		return handle_fatal_error("set_state");
	}
	return true;
}

int MjWorld::get_nkey() const {
	return is_ready() ? model->nkey : -1;
}

int MjWorld::keyframe_id(const String &name) const {
	if (!is_ready()) {
		return -1;
	}
	return mj_name2id(model, mjOBJ_KEY, name.utf8().get_data());
}

String MjWorld::keyframe_name(int id) const {
	if (!is_ready() || id < 0 || id >= model->nkey) {
		return String();
	}
	const char *name = mj_id2name(model, mjOBJ_KEY, id);
	return name != nullptr ? String::utf8(name) : String();
}

bool MjWorld::reset_to_keyframe(int key_index) {
	if (!is_ready()) {
		return fail_call("reset_to_keyframe", "world is not ready");
	}
	if (key_index < 0 || key_index >= model->nkey) {
		return fail_call("reset_to_keyframe", "keyframe index out of range: " + String::num_int64(key_index));
	}
	mjModel *m = model;
	mjData *d = data;
	if (!gmj_guarded([&]() {
		    mj_resetDataKeyframe(m, d, key_index);
		    mj_forward(m, d);
	    })) {
		return handle_fatal_error("reset_to_keyframe");
	}
	time_accumulator = 0.0;
	return true;
}

bool MjWorld::save_keyframe(int key_index) {
	if (!is_ready()) {
		return fail_call("save_keyframe", "world is not ready");
	}
	if (key_index < 0 || key_index >= model->nkey) {
		return fail_call("save_keyframe", "keyframe index out of range: " + String::num_int64(key_index));
	}
	mj_setKeyframe(model, data, key_index);
	return true;
}

int MjWorld::get_nmocap() const {
	return is_ready() ? model->nmocap : -1;
}

int MjWorld::mocap_slot_quiet(int body_index) const {
	if (!is_ready() || body_index < 0 || body_index >= model->nbody) {
		return -1;
	}
	return model->body_mocapid[body_index];
}

int MjWorld::mocap_slot(int body_index, const char *method) {
	if (!is_ready()) {
		fail_call(method, "world is not ready");
		return -1;
	}
	if (body_index < 0 || body_index >= model->nbody) {
		fail_call(method, "body index out of range: " + String::num_int64(body_index));
		return -1;
	}
	const int slot = model->body_mocapid[body_index];
	if (slot < 0) {
		fail_call(method, "body " + String::num_int64(body_index) + " is not a mocap body");
	}
	return slot;
}

bool MjWorld::is_mocap_body(int body_index) const {
	return mocap_slot_quiet(body_index) >= 0;
}

bool MjWorld::set_mocap_position(int body_index, const Vector3 &position) {
	const int slot = mocap_slot(body_index, "set_mocap_position");
	if (slot < 0) {
		return false;
	}
	const Vector3 mj = gmj::to_mujoco(position, y_up);
	mjtNum *p = data->mocap_pos + (3 * slot);
	p[0] = (mjtNum)mj.x;
	p[1] = (mjtNum)mj.y;
	p[2] = (mjtNum)mj.z;
	return true;
}

Vector3 MjWorld::get_mocap_position(int body_index) const {
	const int slot = mocap_slot_quiet(body_index);
	if (slot < 0) {
		return Vector3();
	}
	return gmj::vec(data->mocap_pos + (3 * slot), y_up);
}

bool MjWorld::set_mocap_quaternion(int body_index, const Quaternion &quaternion) {
	const int slot = mocap_slot(body_index, "set_mocap_quaternion");
	if (slot < 0) {
		return false;
	}
	// MuJoCo expects a unit quaternion; normalize in double precision and
	// refuse a degenerate one rather than writing NaNs into the solver.
	// With y_up the rotation axis comes in Godot's frame: (x, y, z) -> (x, -z, y).
	const double x = quaternion.x, w = quaternion.w;
	const double y = y_up ? -(double)quaternion.z : (double)quaternion.y;
	const double z = y_up ? (double)quaternion.y : (double)quaternion.z;
	const double len = Math::sqrt(x * x + y * y + z * z + w * w);
	if (!Math::is_finite(len) || len < 1e-9) {
		return fail_call("set_mocap_quaternion", "quaternion has zero or non-finite length");
	}
	// Godot's Quaternion is (x, y, z, w); MuJoCo stores (w, x, y, z).
	mjtNum *q = data->mocap_quat + (4 * slot);
	q[0] = (mjtNum)(w / len);
	q[1] = (mjtNum)(x / len);
	q[2] = (mjtNum)(y / len);
	q[3] = (mjtNum)(z / len);
	return true;
}

Quaternion MjWorld::get_mocap_quaternion(int body_index) const {
	const int slot = mocap_slot_quiet(body_index);
	if (slot < 0) {
		return Quaternion();
	}
	return gmj::quat(data->mocap_quat + (4 * slot), y_up);
}

bool MjWorld::set_mocap_transform(int body_index, const Transform3D &transform) {
	if (mocap_slot(body_index, "set_mocap_transform") < 0) {
		return false;
	}
	// Validate the rotation first so a bad basis leaves the pose untouched.
	if (!set_mocap_quaternion(body_index, transform.basis.orthonormalized().get_rotation_quaternion())) {
		return false;
	}
	return set_mocap_position(body_index, transform.origin);
}

Transform3D MjWorld::get_mocap_transform(int body_index) const {
	if (mocap_slot_quiet(body_index) < 0) {
		return Transform3D();
	}
	return Transform3D(Basis(get_mocap_quaternion(body_index)), get_mocap_position(body_index));
}

Dictionary MjWorld::raycast(const Vector3 &origin, const Vector3 &direction, double max_distance, bool include_static,
                            int exclude_body, const PackedInt32Array &geom_groups) const {
	Dictionary out;
	if (!is_ready()) {
		return out;
	}
	// mj_ray works in MuJoCo's frame; convert on the way in and out.
	const Vector3 mj_origin = gmj::to_mujoco(origin, y_up);
	const Vector3 mj_direction = gmj::to_mujoco(direction, y_up);
	const double dx = mj_direction.x, dy = mj_direction.y, dz = mj_direction.z;
	const double len = Math::sqrt(dx * dx + dy * dy + dz * dz);
	if (!Math::is_finite(len) || len < 1e-12 || !origin.is_finite()) {
		return out;
	}
	// A unit direction makes mj_ray's return value a distance in meters.
	const mjtNum pnt[3] = {(mjtNum)mj_origin.x, (mjtNum)mj_origin.y, (mjtNum)mj_origin.z};
	const mjtNum vec[3] = {(mjtNum)(dx / len), (mjtNum)(dy / len), (mjtNum)(dz / len)};

	mjtByte groups[mjNGROUP] = {0};
	const mjtByte *group_filter = nullptr;
	if (!geom_groups.is_empty()) {
		for (int64_t i = 0; i < geom_groups.size(); ++i) {
			const int g = geom_groups[i];
			if (g >= 0 && g < mjNGROUP) {
				groups[g] = 1;
			}
		}
		group_filter = groups;
	}
	// mj_ray skips the exclusion for any id that is not a real body.
	const int bodyexclude = (exclude_body >= 0 && exclude_body < model->nbody) ? exclude_body : -1;

	int geomid = -1;
	mjtNum normal[3] = {0, 0, 0};
	const mjtNum dist =
	        mj_ray(model, data, pnt, vec, group_filter, include_static ? 1 : 0, bodyexclude, &geomid, normal);
	if (dist < 0 || geomid < 0 || geomid >= model->ngeom) {
		return out;
	}
	if (max_distance > 0.0 && (double)dist > max_distance) {
		return out;
	}
	const char *name = mj_id2name(model, mjOBJ_GEOM, geomid);
	out["distance"] = (double)dist;
	const mjtNum hit[3] = {pnt[0] + dist * vec[0], pnt[1] + dist * vec[1], pnt[2] + dist * vec[2]};
	out["position"] = gmj::vec(hit, y_up);
	out["normal"] = gmj::vec(normal, y_up);
	out["geom_id"] = geomid;
	out["geom_name"] = name != nullptr ? String::utf8(name) : String();
	out["body_id"] = model->geom_bodyid[geomid];
	return out;
}

PackedFloat64Array MjWorld::get_sensordata() const {
	if (!is_ready()) {
		return PackedFloat64Array();
	}
	return copy_mjt_array(data->sensordata, model->nsensordata);
}

PackedFloat64Array MjWorld::get_sensor(int sensor_index) const {
	if (!is_ready() || sensor_index < 0 || sensor_index >= model->nsensor) {
		return PackedFloat64Array();
	}
	return copy_mjt_array(data->sensordata + model->sensor_adr[sensor_index], model->sensor_dim[sensor_index]);
}

Vector3 MjWorld::body_world_position(int body_index) const {
	if (!is_ready() || body_index < 0 || body_index >= model->nbody) {
		return Vector3();
	}
	return gmj::vec(data->xpos + (3 * body_index), y_up);
}

Quaternion MjWorld::body_world_quaternion(int body_index) const {
	if (!is_ready() || body_index < 0 || body_index >= model->nbody) {
		return Quaternion();
	}
	// MuJoCo stores quaternions as (w, x, y, z); Godot's Quaternion is (x, y, z, w).
	return gmj::quat(data->xquat + (4 * body_index), y_up);
}

Transform3D MjWorld::body_world_transform(int body_index) const {
	if (!is_ready() || body_index < 0 || body_index >= model->nbody) {
		return Transform3D();
	}
	return Transform3D(Basis(body_world_quaternion(body_index)), body_world_position(body_index));
}

String MjWorld::get_mujoco_version() const {
	// mj_versionString() returns the full semantic version (e.g. "4.1.0").
	return String::utf8(mj_versionString());
}

String MjWorld::get_last_error() const {
	return last_error;
}

int MjWorld::get_last_vfs_files() const {
	return last_vfs_files;
}

int MjWorld::get_ncon() const {
	return is_ready() ? data->ncon : -1;
}

double MjWorld::get_potential_energy() const {
	return is_ready() ? (double)data->energy[0] : 0.0;
}

double MjWorld::get_kinetic_energy() const {
	return is_ready() ? (double)data->energy[1] : 0.0;
}

Dictionary MjWorld::get_warnings() const {
	static const char *kWarningNames[mjNWARNING] = {"INERTIA", "CONTACTFULL", "CNSTRFULL", "BADQPOS",
	                                                "BADQVEL", "BADQACC",     "BADCTRL"};
	Dictionary out;
	if (!is_ready()) {
		return out;
	}
	for (int i = 0; i < mjNWARNING; ++i) {
		const int count = data->warning[i].number;
		if (count > 0) {
			out[String(kWarningNames[i])] = count;
		}
	}
	return out;
}

bool MjWorld::has_warnings() const {
	if (!is_ready()) {
		return false;
	}
	for (int i = 0; i < mjNWARNING; ++i) {
		if (data->warning[i].number > 0) {
			return true;
		}
	}
	return false;
}

Dictionary MjWorld::get_debug_info() const {
	Dictionary info;
	info["mujoco_version"] = get_mujoco_version();
	info["ready"] = is_ready();
	info["last_error"] = last_error;
	info["vfs_files"] = last_vfs_files;
	if (!is_ready()) {
		return info;
	}

	info["time"] = get_time();
	info["timestep"] = get_timestep();
	info["nq"] = model->nq;
	info["nv"] = model->nv;
	info["nu"] = model->nu;
	info["nbody"] = model->nbody;
	info["njnt"] = model->njnt;
	info["nsensor"] = model->nsensor;
	info["ncon"] = data->ncon;

	Dictionary energy;
	const double potential = (double)data->energy[0];
	const double kinetic = (double)data->energy[1];
	energy["potential"] = potential;
	energy["kinetic"] = kinetic;
	energy["total"] = potential + kinetic;
	info["energy"] = energy;

	info["warnings"] = get_warnings();
	return info;
}

// World-frame (MuJoCo) force of every active contact, 3 values per contact.
// All wrenches are computed inside one guard: a guarded callback may only make
// plain MuJoCo calls, and this keeps the guard out of the per-contact loop.
static std::vector<float> gmj_contact_forces(const mjModel *m, const mjData *d) {
	const int ncon = d->ncon;
	std::vector<mjtNum> wrenches(6 * (size_t)ncon, 0);
	mjtNum *wrench_ptr = wrenches.data();
	if (!gmj_guarded([&]() {
		    for (int i = 0; i < ncon; ++i) {
			    mj_contactForce(m, d, i, wrench_ptr + (6 * i));
		    }
	    })) {
		std::fill(wrenches.begin(), wrenches.end(), (mjtNum)0); // report the contacts with zero force
	}
	std::vector<float> forces(3 * (size_t)ncon);
	for (int i = 0; i < ncon; ++i) {
		// c.frame is a 3x3 matrix whose rows are the contact axes in world
		// coordinates (row 0 = normal). The contact force is expressed in that
		// frame, so rotate it back into world space.
		const mjtNum *frame = d->contact[i].frame;
		const mjtNum *wrench = wrench_ptr + (6 * i);
		for (int k = 0; k < 3; ++k) {
			forces[(3 * (size_t)i) + k] = (float)frame[k] * (float)wrench[0] +
			                              (float)frame[3 + k] * (float)wrench[1] +
			                              (float)frame[6 + k] * (float)wrench[2];
		}
	}
	return forces;
}

Array MjWorld::get_contacts() const {
	Array out;
	if (!is_ready() || data->ncon <= 0) {
		return out;
	}
	const int ncon = data->ncon;
	const std::vector<float> forces = gmj_contact_forces(model, data);

	// Build the keys once per call instead of once per contact.
	const Variant k_pos = String("pos");
	const Variant k_normal = String("normal");
	const Variant k_force = String("force");
	const Variant k_distance = String("distance");
	const Variant k_geom1 = String("geom1");
	const Variant k_geom2 = String("geom2");
	const Variant k_body1 = String("body1");
	const Variant k_body2 = String("body2");

	out.resize(ncon);
	for (int i = 0; i < ncon; ++i) {
		const mjContact &c = data->contact[i];
		Dictionary d;
		d[k_pos] = gmj::vec(c.pos, y_up);
		d[k_normal] = gmj::vec(c.frame, y_up); // row 0 of the contact frame
		d[k_force] = gmj::vec(forces.data() + (3 * (size_t)i), y_up);
		d[k_distance] = (double)c.dist;
		// Geom ids are -1 for flex contacts; body ids follow from the geoms.
		const int g1 = c.geom[0];
		const int g2 = c.geom[1];
		d[k_geom1] = g1;
		d[k_geom2] = g2;
		d[k_body1] = (g1 >= 0 && g1 < model->ngeom) ? model->geom_bodyid[g1] : -1;
		d[k_body2] = (g2 >= 0 && g2 < model->ngeom) ? model->geom_bodyid[g2] : -1;
		out[i] = d;
	}
	return out;
}

PackedVector3Array MjWorld::get_contact_positions() const {
	PackedVector3Array out;
	if (!is_ready() || data->ncon <= 0) {
		return out;
	}
	out.resize(data->ncon);
	Vector3 *w = out.ptrw();
	for (int i = 0; i < data->ncon; ++i) {
		w[i] = gmj::vec(data->contact[i].pos, y_up);
	}
	return out;
}

PackedVector3Array MjWorld::get_contact_forces() const {
	PackedVector3Array out;
	if (!is_ready() || data->ncon <= 0) {
		return out;
	}
	const int ncon = data->ncon;
	const std::vector<float> forces = gmj_contact_forces(model, data);
	out.resize(ncon);
	Vector3 *w = out.ptrw();
	for (int i = 0; i < ncon; ++i) {
		w[i] = gmj::vec(forces.data() + (3 * (size_t)i), y_up);
	}
	return out;
}

Vector3 MjWorld::get_center_of_mass() const {
	if (!is_ready()) {
		return Vector3();
	}
	// subtree_com of the world body (index 0) is the whole-model center of mass.
	return gmj::vec(data->subtree_com, y_up);
}

Vector3 MjWorld::get_joint_anchor(int joint_index) const {
	if (!is_ready() || joint_index < 0 || joint_index >= model->njnt) {
		return Vector3();
	}
	return gmj::vec(data->xanchor + (3 * joint_index), y_up);
}

Vector3 MjWorld::get_joint_axis(int joint_index) const {
	if (!is_ready() || joint_index < 0 || joint_index >= model->njnt) {
		return Vector3();
	}
	return gmj::vec(data->xaxis + (3 * joint_index), y_up);
}

void MjWorld::sync_physics_process() {
	const bool enable = auto_step && is_inside_tree() && !Engine::get_singleton()->is_editor_hint();
	set_physics_process(enable);
}

void MjWorld::set_model_path(const String &p_path) {
	const bool changed = model_path != p_path;
	model_path = p_path;
	if (!changed) {
		return;
	}
	if (is_inside_tree() && !Engine::get_singleton()->is_editor_hint() && !model_path.is_empty()) {
		load_model(model_path);
	}
}

String MjWorld::get_model_path() const {
	return model_path;
}

void MjWorld::set_steps_per_tick(int p_steps) {
	steps_per_tick = p_steps < 1 ? 1 : p_steps;
}

int MjWorld::get_steps_per_tick() const {
	return steps_per_tick;
}

void MjWorld::set_auto_step(bool p_enabled) {
	auto_step = p_enabled;
	time_accumulator = 0.0;
	sync_physics_process();
}

void MjWorld::set_real_time(bool p_enabled) {
	real_time = p_enabled;
	time_accumulator = 0.0;
}

bool MjWorld::get_real_time() const {
	return real_time;
}

void MjWorld::set_time_scale(double p_scale) {
	time_scale = (std::isfinite(p_scale) && p_scale > 0.0) ? p_scale : 0.0;
}

double MjWorld::get_time_scale() const {
	return time_scale;
}

void MjWorld::set_max_steps_per_tick(int p_steps) {
	max_steps_per_tick = p_steps < 1 ? 1 : p_steps;
}

int MjWorld::get_max_steps_per_tick() const {
	return max_steps_per_tick;
}

bool MjWorld::get_auto_step() const {
	return auto_step;
}

void MjWorld::_ready() {
	// Do not touch the simulation while running inside the editor.
	if (Engine::get_singleton()->is_editor_hint()) {
		set_physics_process(false);
		return;
	}
	sync_physics_process();
	if (!model_path.is_empty() && !is_ready()) {
		load_model(model_path);
	}
}

void MjWorld::_physics_process(double delta) {
	if (Engine::get_singleton()->is_editor_hint()) {
		return;
	}
	if (!auto_step || !is_ready()) {
		return;
	}
	const bool ok = real_time ? advance(delta) >= 0 : step(steps_per_tick);
	if (!ok) {
		// Stop instead of repeating the same failure on every physics tick.
		UtilityFunctions::push_warning("MjWorld: auto_step was turned off after a simulation error");
		set_auto_step(false);
	}
}

void MjWorld::_bind_methods() {
	ClassDB::bind_method(D_METHOD("load_model", "xml_path"), &MjWorld::load_model);
	ClassDB::bind_method(D_METHOD("load_model_from_string", "xml_text", "virtual_name"),
	                     &MjWorld::load_model_from_string, DEFVAL(String()));
	ClassDB::bind_method(D_METHOD("free_model"), &MjWorld::free_model);
	ClassDB::bind_method(D_METHOD("is_ready"), &MjWorld::is_ready);
	ClassDB::bind_method(D_METHOD("reset"), &MjWorld::reset);
	ClassDB::bind_method(D_METHOD("step", "n"), &MjWorld::step, DEFVAL(1));
	ClassDB::bind_method(D_METHOD("advance", "delta"), &MjWorld::advance);
	ClassDB::bind_method(D_METHOD("debug_fail_next_step"), &MjWorld::debug_fail_next_step);
	ClassDB::bind_method(D_METHOD("forward"), &MjWorld::forward);

	ClassDB::bind_method(D_METHOD("get_nq"), &MjWorld::get_nq);
	ClassDB::bind_method(D_METHOD("get_nv"), &MjWorld::get_nv);
	ClassDB::bind_method(D_METHOD("get_nu"), &MjWorld::get_nu);
	ClassDB::bind_method(D_METHOD("get_nbody"), &MjWorld::get_nbody);
	ClassDB::bind_method(D_METHOD("get_njnt"), &MjWorld::get_njnt);
	ClassDB::bind_method(D_METHOD("get_nsensor"), &MjWorld::get_nsensor);

	ClassDB::bind_method(D_METHOD("get_time"), &MjWorld::get_time);
	ClassDB::bind_method(D_METHOD("get_timestep"), &MjWorld::get_timestep);
	ClassDB::bind_method(D_METHOD("set_timestep", "dt"), &MjWorld::set_timestep);

	ClassDB::bind_method(D_METHOD("body_id", "name"), &MjWorld::body_id);
	ClassDB::bind_method(D_METHOD("joint_id", "name"), &MjWorld::joint_id);
	ClassDB::bind_method(D_METHOD("actuator_id", "name"), &MjWorld::actuator_id);
	ClassDB::bind_method(D_METHOD("sensor_id", "name"), &MjWorld::sensor_id);
	ClassDB::bind_method(D_METHOD("body_name", "id"), &MjWorld::body_name);
	ClassDB::bind_method(D_METHOD("joint_name", "id"), &MjWorld::joint_name);
	ClassDB::bind_method(D_METHOD("actuator_name", "id"), &MjWorld::actuator_name);
	ClassDB::bind_method(D_METHOD("sensor_name", "id"), &MjWorld::sensor_name);

	ClassDB::bind_method(D_METHOD("set_ctrl", "index", "value"), &MjWorld::set_ctrl);
	ClassDB::bind_method(D_METHOD("get_ctrl", "index"), &MjWorld::get_ctrl);
	ClassDB::bind_method(D_METHOD("get_qpos"), &MjWorld::get_qpos);
	ClassDB::bind_method(D_METHOD("set_qpos", "values"), &MjWorld::set_qpos);
	ClassDB::bind_method(D_METHOD("get_qvel"), &MjWorld::get_qvel);
	ClassDB::bind_method(D_METHOD("set_qvel", "values"), &MjWorld::set_qvel);
	ClassDB::bind_method(D_METHOD("get_ctrl_array"), &MjWorld::get_ctrl_array);
	ClassDB::bind_method(D_METHOD("set_ctrl_array", "values"), &MjWorld::set_ctrl_array);

	ClassDB::bind_method(D_METHOD("set_xfrc_applied", "body_index", "force", "torque"), &MjWorld::set_xfrc_applied,
	                     DEFVAL(Vector3()));
	ClassDB::bind_method(D_METHOD("get_xfrc_applied", "body_index"), &MjWorld::get_xfrc_applied);
	ClassDB::bind_method(D_METHOD("get_xfrc_applied_array"), &MjWorld::get_xfrc_applied_array);
	ClassDB::bind_method(D_METHOD("set_xfrc_applied_array", "values"), &MjWorld::set_xfrc_applied_array);
	ClassDB::bind_method(D_METHOD("zero_xfrc_applied"), &MjWorld::zero_xfrc_applied);

	ClassDB::bind_method(D_METHOD("get_state_size", "sig"), &MjWorld::get_state_size,
	                     DEFVAL((int)STATE_INTEGRATION));
	ClassDB::bind_method(D_METHOD("get_state", "sig"), &MjWorld::get_state, DEFVAL((int)STATE_INTEGRATION));
	ClassDB::bind_method(D_METHOD("set_state", "state", "sig"), &MjWorld::set_state,
	                     DEFVAL((int)STATE_INTEGRATION));

	ClassDB::bind_method(D_METHOD("get_nkey"), &MjWorld::get_nkey);
	ClassDB::bind_method(D_METHOD("keyframe_id", "name"), &MjWorld::keyframe_id);
	ClassDB::bind_method(D_METHOD("keyframe_name", "id"), &MjWorld::keyframe_name);
	ClassDB::bind_method(D_METHOD("reset_to_keyframe", "key_index"), &MjWorld::reset_to_keyframe);
	ClassDB::bind_method(D_METHOD("save_keyframe", "key_index"), &MjWorld::save_keyframe);

	ClassDB::bind_method(D_METHOD("get_nmocap"), &MjWorld::get_nmocap);
	ClassDB::bind_method(D_METHOD("is_mocap_body", "body_index"), &MjWorld::is_mocap_body);
	ClassDB::bind_method(D_METHOD("set_mocap_position", "body_index", "position"), &MjWorld::set_mocap_position);
	ClassDB::bind_method(D_METHOD("get_mocap_position", "body_index"), &MjWorld::get_mocap_position);
	ClassDB::bind_method(D_METHOD("set_mocap_quaternion", "body_index", "quaternion"),
	                     &MjWorld::set_mocap_quaternion);
	ClassDB::bind_method(D_METHOD("get_mocap_quaternion", "body_index"), &MjWorld::get_mocap_quaternion);
	ClassDB::bind_method(D_METHOD("set_mocap_transform", "body_index", "transform"), &MjWorld::set_mocap_transform);
	ClassDB::bind_method(D_METHOD("get_mocap_transform", "body_index"), &MjWorld::get_mocap_transform);

	ClassDB::bind_method(D_METHOD("raycast", "origin", "direction", "max_distance", "include_static",
	                              "exclude_body", "geom_groups"),
	                     &MjWorld::raycast, DEFVAL(0.0), DEFVAL(true), DEFVAL(-1), DEFVAL(PackedInt32Array()));

	ClassDB::bind_method(D_METHOD("get_sensordata"), &MjWorld::get_sensordata);
	ClassDB::bind_method(D_METHOD("get_sensor", "sensor_index"), &MjWorld::get_sensor);

	ClassDB::bind_method(D_METHOD("body_world_position", "body_index"), &MjWorld::body_world_position);
	ClassDB::bind_method(D_METHOD("body_world_quaternion", "body_index"), &MjWorld::body_world_quaternion);
	ClassDB::bind_method(D_METHOD("body_world_transform", "body_index"), &MjWorld::body_world_transform);

	ClassDB::bind_method(D_METHOD("get_mujoco_version"), &MjWorld::get_mujoco_version);
	ClassDB::bind_method(D_METHOD("get_last_error"), &MjWorld::get_last_error);
	ClassDB::bind_method(D_METHOD("get_last_vfs_files"), &MjWorld::get_last_vfs_files);

	ClassDB::bind_method(D_METHOD("get_ncon"), &MjWorld::get_ncon);
	ClassDB::bind_method(D_METHOD("get_kinetic_energy"), &MjWorld::get_kinetic_energy);
	ClassDB::bind_method(D_METHOD("get_potential_energy"), &MjWorld::get_potential_energy);
	ClassDB::bind_method(D_METHOD("get_warnings"), &MjWorld::get_warnings);
	ClassDB::bind_method(D_METHOD("has_warnings"), &MjWorld::has_warnings);
	ClassDB::bind_method(D_METHOD("get_debug_info"), &MjWorld::get_debug_info);

	ClassDB::bind_method(D_METHOD("get_contacts"), &MjWorld::get_contacts);
	ClassDB::bind_method(D_METHOD("get_contact_positions"), &MjWorld::get_contact_positions);
	ClassDB::bind_method(D_METHOD("get_contact_forces"), &MjWorld::get_contact_forces);
	ClassDB::bind_method(D_METHOD("get_center_of_mass"), &MjWorld::get_center_of_mass);
	ClassDB::bind_method(D_METHOD("get_joint_anchor", "joint_index"), &MjWorld::get_joint_anchor);
	ClassDB::bind_method(D_METHOD("get_joint_axis", "joint_index"), &MjWorld::get_joint_axis);

	ClassDB::bind_method(D_METHOD("set_model_path", "path"), &MjWorld::set_model_path);
	ClassDB::bind_method(D_METHOD("get_model_path"), &MjWorld::get_model_path);
	ClassDB::bind_method(D_METHOD("set_steps_per_tick", "steps"), &MjWorld::set_steps_per_tick);
	ClassDB::bind_method(D_METHOD("get_steps_per_tick"), &MjWorld::get_steps_per_tick);
	ClassDB::bind_method(D_METHOD("set_auto_step", "enabled"), &MjWorld::set_auto_step);
	ClassDB::bind_method(D_METHOD("get_auto_step"), &MjWorld::get_auto_step);
	ClassDB::bind_method(D_METHOD("set_real_time", "enabled"), &MjWorld::set_real_time);
	ClassDB::bind_method(D_METHOD("get_real_time"), &MjWorld::get_real_time);
	ClassDB::bind_method(D_METHOD("set_time_scale", "scale"), &MjWorld::set_time_scale);
	ClassDB::bind_method(D_METHOD("get_time_scale"), &MjWorld::get_time_scale);
	ClassDB::bind_method(D_METHOD("set_max_steps_per_tick", "steps"), &MjWorld::set_max_steps_per_tick);
	ClassDB::bind_method(D_METHOD("get_max_steps_per_tick"), &MjWorld::get_max_steps_per_tick);

	ADD_PROPERTY(PropertyInfo(Variant::STRING, "model_path", PROPERTY_HINT_FILE, "*.xml,*.mjcf"), "set_model_path",
	             "get_model_path");
	ADD_PROPERTY(PropertyInfo(Variant::INT, "steps_per_tick"), "set_steps_per_tick", "get_steps_per_tick");
	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "auto_step"), "set_auto_step", "get_auto_step");
	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "real_time"), "set_real_time", "get_real_time");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "time_scale", PROPERTY_HINT_RANGE, "0,10,0.01,or_greater"),
	             "set_time_scale", "get_time_scale");
	ADD_PROPERTY(PropertyInfo(Variant::INT, "max_steps_per_tick", PROPERTY_HINT_RANGE, "1,1000,1,or_greater"),
	             "set_max_steps_per_tick", "get_max_steps_per_tick");

	_bind_model_methods();

	ADD_SIGNAL(MethodInfo("model_loaded"));
	ADD_SIGNAL(MethodInfo("load_failed", PropertyInfo(Variant::STRING, "error")));
	ADD_SIGNAL(MethodInfo("simulation_error", PropertyInfo(Variant::STRING, "error")));

	BIND_ENUM_CONSTANT(STATE_TIME);
	BIND_ENUM_CONSTANT(STATE_QPOS);
	BIND_ENUM_CONSTANT(STATE_QVEL);
	BIND_ENUM_CONSTANT(STATE_ACT);
	BIND_ENUM_CONSTANT(STATE_HISTORY);
	BIND_ENUM_CONSTANT(STATE_WARMSTART);
	BIND_ENUM_CONSTANT(STATE_CTRL);
	BIND_ENUM_CONSTANT(STATE_QFRC_APPLIED);
	BIND_ENUM_CONSTANT(STATE_XFRC_APPLIED);
	BIND_ENUM_CONSTANT(STATE_EQ_ACTIVE);
	BIND_ENUM_CONSTANT(STATE_MOCAP_POS);
	BIND_ENUM_CONSTANT(STATE_MOCAP_QUAT);
	BIND_ENUM_CONSTANT(STATE_USERDATA);
	BIND_ENUM_CONSTANT(STATE_PLUGIN);
	BIND_ENUM_CONSTANT(STATE_PLASTIC);
	BIND_ENUM_CONSTANT(STATE_PHYSICS);
	BIND_ENUM_CONSTANT(STATE_FULLPHYSICS);
	BIND_ENUM_CONSTANT(STATE_USER);
	BIND_ENUM_CONSTANT(STATE_INTEGRATION);
}
