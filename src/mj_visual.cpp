#include "mj_visual.h"

#include "mj_frame.h"
#include "mj_world.h"

#include <godot_cpp/classes/box_mesh.hpp>
#include <godot_cpp/classes/capsule_mesh.hpp>
#include <godot_cpp/classes/cylinder_mesh.hpp>
#include <godot_cpp/classes/engine.hpp>
#include <godot_cpp/classes/image.hpp>
#include <godot_cpp/classes/plane_mesh.hpp>
#include <godot_cpp/classes/sphere_mesh.hpp>
#include <godot_cpp/core/class_db.hpp>
#include <godot_cpp/core/object.hpp>
#include <godot_cpp/variant/callable.hpp>
#include <godot_cpp/variant/packed_byte_array.hpp>
#include <godot_cpp/variant/packed_int32_array.hpp>
#include <godot_cpp/variant/packed_vector2_array.hpp>
#include <godot_cpp/variant/packed_vector3_array.hpp>

#include <mujoco/mujoco.h>

#include <algorithm>
#include <cstring>
#include <limits>

using namespace godot;

// Everything here is built directly in Godot's Y-up frame (see mj_frame.h), so
// MuJoCo's local +Z is Godot's local +Y: Godot's Y-aligned capsule / cylinder
// and its default upward-facing plane need no corrective rotation, and box /
// ellipsoid half-sizes are simply reordered (x, y, z) -> (x, z, y).
static const bool kYUp = true;

static String gmj_node_name(const mjModel *m, int type, int id, const char *fallback) {
	const char *name = mj_id2name(m, type, id);
	String out = (name != nullptr && name[0] != '\0') ? String::utf8(name)
	                                                  : String(fallback) + String("_") + String::num_int64(id);
	return out.validate_node_name();
}

template <typename T>
static T *gmj_instance(uint64_t id) {
	return id != 0 ? Object::cast_to<T>(ObjectDB::get_instance(id)) : nullptr;
}

// --- world binding --------------------------------------------------------

MjWorld *MjVisual::resolve_world() const {
	if (world_id != 0) {
		return gmj_instance<MjWorld>(world_id);
	}
	return Object::cast_to<MjWorld>(get_parent());
}

void MjVisual::detach_world() {
	MjWorld *old = gmj_instance<MjWorld>(connected_id);
	const Callable cb(this, "_on_world_model_loaded");
	if (old != nullptr && old->is_connected("model_loaded", cb)) {
		old->disconnect("model_loaded", cb);
	}
	connected_id = 0;
}

void MjVisual::attach_world() {
	if (Engine::get_singleton()->is_editor_hint()) {
		return;
	}
	MjWorld *world = resolve_world();
	const uint64_t id = world != nullptr ? world->get_instance_id() : 0;
	if (id != connected_id) {
		detach_world();
		if (world != nullptr) {
			world->connect("model_loaded", Callable(this, "_on_world_model_loaded"));
			connected_id = id;
		}
	}
	if (world != nullptr && world->is_ready()) {
		rebuild();
	} else {
		clear();
	}
}

void MjVisual::on_world_model_loaded() {
	if (is_inside_tree()) {
		rebuild();
	}
}

void MjVisual::set_world(MjWorld *p_world) {
	world_id = p_world != nullptr ? p_world->get_instance_id() : 0;
	if (is_inside_tree()) {
		attach_world();
	}
}

MjWorld *MjVisual::get_world() const {
	return gmj_instance<MjWorld>(world_id);
}

void MjVisual::set_visible_groups(int p_mask) {
	if (visible_groups == p_mask) {
		return;
	}
	visible_groups = p_mask;
	if (built_model != nullptr) {
		rebuild();
	}
}

int MjVisual::get_visible_groups() const {
	return visible_groups;
}

void MjVisual::set_show_sites(bool p_enabled) {
	if (show_sites == p_enabled) {
		return;
	}
	show_sites = p_enabled;
	if (built_model != nullptr) {
		rebuild();
	}
}

bool MjVisual::get_show_sites() const {
	return show_sites;
}

void MjVisual::set_infinite_plane_size(double p_size) {
	const double size = p_size > 0.0 ? p_size : 50.0;
	if (infinite_plane_size == size) {
		return;
	}
	infinite_plane_size = size;
	if (built_model != nullptr) {
		rebuild();
	}
}

double MjVisual::get_infinite_plane_size() const {
	return infinite_plane_size;
}

// --- resources ------------------------------------------------------------

Ref<ArrayMesh> MjVisual::make_mesh(MjWorld *world, int mesh_id) {
	const auto found = mesh_cache.find(mesh_id);
	if (found != mesh_cache.end()) {
		return found->second;
	}
	Ref<ArrayMesh> mesh;
	const Array arrays = world->build_mesh_arrays(mesh_id, kYUp);
	if (arrays.size() == Mesh::ARRAY_MAX && PackedVector3Array(arrays[Mesh::ARRAY_VERTEX]).size() > 0) {
		mesh.instantiate();
		mesh->add_surface_from_arrays(Mesh::PRIMITIVE_TRIANGLES, arrays);
	}
	mesh_cache[mesh_id] = mesh;
	return mesh;
}

Ref<ArrayMesh> MjVisual::make_hfield(const mjModel_ *m, int hfield_id) {
	const auto found = hfield_cache.find(hfield_id);
	if (found != hfield_cache.end()) {
		return found->second;
	}
	Ref<ArrayMesh> mesh;
	if (hfield_id >= 0 && hfield_id < m->nhfield) {
		const int nrow = m->hfield_nrow[hfield_id];
		const int ncol = m->hfield_ncol[hfield_id];
		const mjtNum *size = m->hfield_size + (4 * hfield_id); // (x, y, z_top, z_bottom)
		const float *elev = m->hfield_data + m->hfield_adr[hfield_id];
		if (nrow >= 2 && ncol >= 2) {
			// Grid point (r, c) in MuJoCo's hfield frame, converted to Y-up.
			const auto point = [&](int r, int c) {
				const float p[3] = {(float)(size[0] * ((2.0 * c) / (ncol - 1) - 1.0)),
				                    (float)(size[1] * ((2.0 * r) / (nrow - 1) - 1.0)),
				                    (float)(size[2] * elev[(r * ncol) + c])};
				return gmj::vec(p, kYUp);
			};
			const auto uv = [&](int r, int c) {
				return Vector2((float)c / (float)(ncol - 1), (float)r / (float)(nrow - 1));
			};
			// One vertex per grid point, shared by the surrounding triangles
			// (an indexed mesh), with smooth normals from the height
			// differences of the neighbouring points.
			const int64_t nvert = (int64_t)nrow * ncol;
			PackedVector3Array verts;
			PackedVector3Array normals;
			PackedVector2Array uvs;
			PackedInt32Array indices;
			verts.resize(nvert);
			normals.resize(nvert);
			uvs.resize(nvert);
			indices.resize(6 * (int64_t)(nrow - 1) * (ncol - 1));
			Vector3 *vw = verts.ptrw();
			Vector3 *nw = normals.ptrw();
			Vector2 *uw = uvs.ptrw();
			int32_t *iw = indices.ptrw();
			for (int r = 0; r < nrow; ++r) {
				const int r0 = r > 0 ? r - 1 : r;
				const int r1 = r + 1 < nrow ? r + 1 : r;
				for (int c = 0; c < ncol; ++c) {
					const int c0 = c > 0 ? c - 1 : c;
					const int c1 = c + 1 < ncol ? c + 1 : c;
					const int64_t i = ((int64_t)r * ncol) + c;
					vw[i] = point(r, c);
					uw[i] = uv(r, c);
					// Along +column the surface runs towards +X, along +row
					// towards MuJoCo +Y = Godot -Z; their cross product points up.
					const Vector3 n =
					        (point(r, c1) - point(r, c0)).cross(point(r1, c) - point(r0, c));
					nw[i] = n.length_squared() > 0.0f ? n.normalized() : Vector3(0, 1, 0);
				}
			}
			for (int r = 0; r + 1 < nrow; ++r) {
				for (int c = 0; c + 1 < ncol; ++c) {
					const int32_t i00 = (int32_t)((r * ncol) + c);
					const int32_t i01 = i00 + 1;
					const int32_t i10 = i00 + (int32_t)ncol;
					const int32_t i11 = i10 + 1;
					// Clockwise seen from above (Godot's front face).
					*iw++ = i00;
					*iw++ = i11;
					*iw++ = i01;
					*iw++ = i00;
					*iw++ = i10;
					*iw++ = i11;
				}
			}
			Array arrays;
			arrays.resize(Mesh::ARRAY_MAX);
			arrays[Mesh::ARRAY_VERTEX] = verts;
			arrays[Mesh::ARRAY_NORMAL] = normals;
			arrays[Mesh::ARRAY_TEX_UV] = uvs;
			arrays[Mesh::ARRAY_INDEX] = indices;
			mesh.instantiate();
			mesh->add_surface_from_arrays(Mesh::PRIMITIVE_TRIANGLES, arrays);
		}
	}
	hfield_cache[hfield_id] = mesh;
	return mesh;
}

Ref<ImageTexture> MjVisual::make_texture(const mjModel_ *m, int tex_id) {
	const auto found = texture_cache.find(tex_id);
	if (found != texture_cache.end()) {
		return found->second;
	}
	Ref<ImageTexture> tex;
	if (tex_id >= 0 && tex_id < m->ntex && m->tex_type[tex_id] == mjTEXTURE_2D) {
		const int w = m->tex_width[tex_id];
		const int h = m->tex_height[tex_id];
		const int nc = m->tex_nchannel[tex_id];
		Image::Format format = Image::FORMAT_MAX;
		if (nc == 1) {
			format = Image::FORMAT_L8;
		} else if (nc == 3) {
			format = Image::FORMAT_RGB8;
		} else if (nc == 4) {
			format = Image::FORMAT_RGBA8;
		}
		if (w > 0 && h > 0 && format != Image::FORMAT_MAX) {
			PackedByteArray bytes;
			bytes.resize((int64_t)w * h * nc);
			memcpy(bytes.ptrw(), m->tex_data + m->tex_adr[tex_id], (size_t)w * h * nc);
			Ref<Image> image = Image::create_from_data(w, h, false, format, bytes);
			if (image.is_valid()) {
				image->generate_mipmaps();
				tex = ImageTexture::create_from_image(image);
			}
		}
	}
	texture_cache[tex_id] = tex;
	return tex;
}

Ref<StandardMaterial3D> MjVisual::make_material(const mjModel_ *m, int matid, const float *rgba, bool textured,
                                                const Vector2 &uv_extent) {
	if (matid < 0 || matid >= m->nmat) {
		matid = -1;
	}
	// Same rule as MuJoCo's renderer: the material's colour, unless the
	// element sets an rgba different from the (0.5, 0.5, 0.5, 1) default.
	const bool own = rgba[0] != 0.5f || rgba[1] != 0.5f || rgba[2] != 0.5f || rgba[3] != 1.0f;
	const float *c = (matid >= 0 && !own) ? m->mat_rgba + (4 * matid) : rgba;

	Ref<ImageTexture> tex;
	if (matid >= 0 && textured) {
		int tex_id = m->mat_texid[(matid * mjNTEXROLE) + mjTEXROLE_RGB];
		if (tex_id < 0) {
			tex_id = m->mat_texid[(matid * mjNTEXROLE) + mjTEXROLE_RGBA];
		}
		tex = make_texture(m, tex_id);
	}

	// Textured materials carry a per-geom UV scale, so only untextured ones
	// are shared.
	const std::array<float, 5> key = {(float)matid, c[0], c[1], c[2], c[3]};
	if (tex.is_null()) {
		const auto found = material_cache.find(key);
		if (found != material_cache.end()) {
			return found->second;
		}
	}

	Ref<StandardMaterial3D> mat;
	mat.instantiate();
	mat->set_albedo(Color(c[0], c[1], c[2], c[3]));
	if (c[3] < 1.0f) {
		mat->set_transparency(BaseMaterial3D::TRANSPARENCY_ALPHA);
	}
	// MuJoCo's defaults (specular 0.5, shininess 0.5) as a PBR approximation.
	float specular = 0.5f;
	float shininess = 0.5f;
	if (matid >= 0) {
		specular = m->mat_specular[matid];
		shininess = m->mat_shininess[matid];
	}
	mat->set_specular(std::clamp(specular, 0.0f, 1.0f));
	mat->set_roughness(std::clamp(1.0f - (0.5f * shininess), 0.05f, 1.0f));
	if (matid >= 0) {
		// Explicit PBR values win when the model sets them (-1 = unset).
		if (m->mat_roughness[matid] >= 0.0f && m->mat_roughness[matid] <= 1.0f &&
		    m->mat_metallic[matid] >= 0.0f) {
			mat->set_roughness(std::max(m->mat_roughness[matid], 0.05f));
		}
		if (m->mat_metallic[matid] >= 0.0f) {
			mat->set_metallic(std::min(m->mat_metallic[matid], 1.0f));
		}
		if (m->mat_emission[matid] > 0.0f) {
			mat->set_feature(BaseMaterial3D::FEATURE_EMISSION, true);
			mat->set_emission(Color(c[0], c[1], c[2]));
			mat->set_emission_energy_multiplier(m->mat_emission[matid]);
		}
	}
	if (tex.is_valid()) {
		mat->set_texture(BaseMaterial3D::TEXTURE_ALBEDO, tex);
		// texrepeat counts repeats across the surface, or per unit of length
		// when texuniform is set.
		float sx = m->mat_texrepeat[2 * matid];
		float sy = m->mat_texrepeat[(2 * matid) + 1];
		if (m->mat_texuniform[matid]) {
			sx *= uv_extent.x;
			sy *= uv_extent.y;
		}
		mat->set_uv1_scale(Vector3(sx, sy, 1.0f));
	} else {
		material_cache[key] = mat;
	}
	return mat;
}

Ref<Mesh> MjVisual::make_shape(MjWorld *world, int type, const Vector3 &size, int dataid, Vector3 &r_scale) {
	const mjModel *m = world->get_model_ptr();
	r_scale = Vector3(1, 1, 1);
	switch (type) {
		case mjGEOM_PLANE: {
			// A zero half-size means "infinite" in MuJoCo.
			const float hx = size.x > 0.0f ? size.x : (float)infinite_plane_size;
			const float hy = size.y > 0.0f ? size.y : (float)infinite_plane_size;
			Ref<PlaneMesh> mesh;
			mesh.instantiate();
			mesh->set_size(Vector2(2.0f * hx, 2.0f * hy));
			return mesh;
		}
		case mjGEOM_SPHERE: {
			Ref<SphereMesh> mesh;
			mesh.instantiate();
			mesh->set_radius(size.x);
			mesh->set_height(2.0f * size.x);
			return mesh;
		}
		case mjGEOM_ELLIPSOID: {
			Ref<SphereMesh> mesh;
			mesh.instantiate();
			mesh->set_radius(1.0f);
			mesh->set_height(2.0f);
			r_scale = Vector3(size.x, size.z, size.y);
			return mesh;
		}
		case mjGEOM_CAPSULE: {
			// size = (radius, half-length of the cylindrical part).
			Ref<CapsuleMesh> mesh;
			mesh.instantiate();
			mesh->set_radius(size.x);
			mesh->set_height(2.0f * (size.x + size.y));
			return mesh;
		}
		case mjGEOM_CYLINDER: {
			Ref<CylinderMesh> mesh;
			mesh.instantiate();
			mesh->set_top_radius(size.x);
			mesh->set_bottom_radius(size.x);
			mesh->set_height(2.0f * size.y);
			return mesh;
		}
		case mjGEOM_BOX: {
			Ref<BoxMesh> mesh;
			mesh.instantiate();
			mesh->set_size(Vector3(2.0f * size.x, 2.0f * size.z, 2.0f * size.y));
			return mesh;
		}
		case mjGEOM_MESH:
		case mjGEOM_SDF:
			return make_mesh(world, dataid);
		case mjGEOM_HFIELD:
			return make_hfield(m, dataid);
		default:
			return Ref<Mesh>();
	}
}

MeshInstance3D *MjVisual::make_instance(MjWorld *world, const String &name, int type, const Vector3 &size, int dataid,
                                        int matid, const float *rgba, const Transform3D &local) {
	Vector3 scale;
	const Ref<Mesh> mesh = make_shape(world, type, size, dataid, scale);
	if (mesh.is_null()) {
		return nullptr;
	}
	const mjModel *m = world->get_model_ptr();
	// 2D textures map onto planes and height fields (whole surface) and onto
	// meshes that carry texture coordinates.
	bool textured = type == mjGEOM_PLANE || type == mjGEOM_HFIELD;
	if (type == mjGEOM_MESH && dataid >= 0 && dataid < m->nmesh) {
		textured = m->mesh_texcoordadr[dataid] >= 0;
	}
	Vector2 uv_extent(1, 1);
	if (type == mjGEOM_PLANE) {
		uv_extent = Object::cast_to<PlaneMesh>(mesh.ptr())->get_size();
	} else if (type == mjGEOM_HFIELD && dataid >= 0 && dataid < m->nhfield) {
		uv_extent = Vector2(2.0f * (float)m->hfield_size[4 * dataid],
		                    2.0f * (float)m->hfield_size[(4 * dataid) + 1]);
	}

	MeshInstance3D *mi = memnew(MeshInstance3D);
	mi->set_name(name);
	mi->set_mesh(mesh);
	mi->set_material_override(make_material(m, matid, rgba, textured, uv_extent));
	Transform3D t = local;
	t.basis = t.basis * Basis::from_scale(scale);
	mi->set_transform(t);
	return mi;
}

// --- build / sync ---------------------------------------------------------

void MjVisual::clear() {
	for (const uint64_t id : body_nodes) {
		Node *n = gmj_instance<Node>(id);
		if (n != nullptr) {
			if (n->get_parent() != nullptr) {
				n->get_parent()->remove_child(n);
			}
			n->queue_free(); // geom / site instances are its children
		}
	}
	body_nodes.clear();
	geom_nodes.clear();
	site_nodes.clear();
	synced_pose.clear();
	mesh_cache.clear();
	hfield_cache.clear();
	texture_cache.clear();
	material_cache.clear();
	built_model = nullptr;
}

void MjVisual::rebuild() {
	clear();
	if (Engine::get_singleton()->is_editor_hint()) {
		return;
	}
	MjWorld *world = resolve_world();
	if (world == nullptr || !world->is_ready()) {
		return;
	}
	const mjModel *m = world->get_model_ptr();

	std::vector<Node3D *> bodies((size_t)m->nbody, nullptr);
	body_nodes.assign((size_t)m->nbody, 0);
	for (int b = 0; b < m->nbody; ++b) {
		Node3D *n = memnew(Node3D);
		n->set_name(b == 0 ? String("world") : gmj_node_name(m, mjOBJ_BODY, b, "body"));
		add_child(n, true);
		bodies[(size_t)b] = n;
		body_nodes[(size_t)b] = n->get_instance_id();
	}

	const auto group_visible = [this](int group) {
		return group >= 0 && group < 31 && ((visible_groups >> group) & 1) != 0;
	};

	geom_nodes.assign((size_t)m->ngeom, 0);
	for (int g = 0; g < m->ngeom; ++g) {
		if (!group_visible(m->geom_group[g])) {
			continue;
		}
		MeshInstance3D *mi = make_instance(world, gmj_node_name(m, mjOBJ_GEOM, g, "geom"), m->geom_type[g],
		                                   gmj::vec(m->geom_size + (3 * g), false), m->geom_dataid[g],
		                                   m->geom_matid[g], m->geom_rgba + (4 * g),
		                                   gmj::xform(m->geom_pos + (3 * g), m->geom_quat + (4 * g), kYUp));
		if (mi == nullptr) {
			continue;
		}
		bodies[(size_t)m->geom_bodyid[g]]->add_child(mi, true);
		geom_nodes[(size_t)g] = mi->get_instance_id();
	}

	site_nodes.assign((size_t)m->nsite, 0);
	if (show_sites) {
		for (int s = 0; s < m->nsite; ++s) {
			if (!group_visible(m->site_group[s])) {
				continue;
			}
			MeshInstance3D *mi = make_instance(
			        world, gmj_node_name(m, mjOBJ_SITE, s, "site"), m->site_type[s],
			        gmj::vec(m->site_size + (3 * s), false), -1, m->site_matid[s], m->site_rgba + (4 * s),
			        gmj::xform(m->site_pos + (3 * s), m->site_quat + (4 * s), kYUp));
			if (mi == nullptr) {
				continue;
			}
			bodies[(size_t)m->site_bodyid[s]]->add_child(mi, true);
			site_nodes[(size_t)s] = mi->get_instance_id();
		}
	}

	synced_pose.assign(7 * (size_t)m->nbody, std::numeric_limits<float>::quiet_NaN());
	built_model = m;
	sync();
	emit_signal("rebuilt");
}

void MjVisual::sync() {
	MjWorld *world = resolve_world();
	if (world == nullptr || !world->is_ready()) {
		if (built_model != nullptr) {
			clear(); // the model was freed
		}
		return;
	}
	const mjModel *m = world->get_model_ptr();
	if (m != built_model || (int)body_nodes.size() != m->nbody) {
		// A model appeared without us seeing `model_loaded` (for example the
		// world was assigned after it loaded). rebuild() ends with a sync().
		rebuild();
		return;
	}
	const mjData *d = world->get_data_ptr();
	// Body 0 is the fixed world body; it stays at the identity.
	if (synced_pose.size() != 7 * (size_t)m->nbody) {
		synced_pose.assign(7 * (size_t)m->nbody, std::numeric_limits<float>::quiet_NaN());
	}
	for (int b = 1; b < m->nbody; ++b) {
		// Skip bodies that have not moved since the last sync. Writing a
		// transform is an engine call that also notifies every child node, so
		// this is what keeps large scenes of fixed or resting bodies cheap.
		// Compared at float precision: solver jitter far below what Godot can
		// represent must not count as motion.
		const mjtNum *pos = d->xpos + (3 * b);
		const mjtNum *quat = d->xquat + (4 * b);
		const float pose[7] = {(float)pos[0],  (float)pos[1],  (float)pos[2], (float)quat[0],
		                       (float)quat[1], (float)quat[2], (float)quat[3]};
		float *last = synced_pose.data() + (7 * (size_t)b);
		bool moved = false;
		for (int k = 0; k < 7; ++k) {
			// `!=` is also true for the NaN "never written" marker.
			if (last[k] != pose[k]) {
				moved = true;
				break;
			}
		}
		if (!moved) {
			continue;
		}
		// Instance ids are never reused, so an id that still resolves is the
		// Node3D created in rebuild(): no checked cast needed on this hot path.
		Node3D *n = static_cast<Node3D *>(ObjectDB::get_instance(body_nodes[(size_t)b]));
		if (n != nullptr) {
			n->set_transform(gmj::xform(pos, quat, kYUp));
			memcpy(last, pose, sizeof(pose));
		}
	}
}

Node3D *MjVisual::get_body_node(int body_index) const {
	if (body_index < 0 || body_index >= (int)body_nodes.size()) {
		return nullptr;
	}
	return gmj_instance<Node3D>(body_nodes[(size_t)body_index]);
}

MeshInstance3D *MjVisual::get_geom_node(int geom_index) const {
	if (geom_index < 0 || geom_index >= (int)geom_nodes.size()) {
		return nullptr;
	}
	return gmj_instance<MeshInstance3D>(geom_nodes[(size_t)geom_index]);
}

MeshInstance3D *MjVisual::get_site_node(int site_index) const {
	if (site_index < 0 || site_index >= (int)site_nodes.size()) {
		return nullptr;
	}
	return gmj_instance<MeshInstance3D>(site_nodes[(size_t)site_index]);
}

void MjVisual::_enter_tree() {
	attach_world();
}

void MjVisual::_exit_tree() {
	detach_world();
}

void MjVisual::_process(double delta) {
	(void)delta;
	if (Engine::get_singleton()->is_editor_hint()) {
		return;
	}
	sync();
}

void MjVisual::_bind_methods() {
	ClassDB::bind_method(D_METHOD("set_world", "world"), &MjVisual::set_world);
	ClassDB::bind_method(D_METHOD("get_world"), &MjVisual::get_world);
	ClassDB::bind_method(D_METHOD("set_visible_groups", "mask"), &MjVisual::set_visible_groups);
	ClassDB::bind_method(D_METHOD("get_visible_groups"), &MjVisual::get_visible_groups);
	ClassDB::bind_method(D_METHOD("set_show_sites", "enabled"), &MjVisual::set_show_sites);
	ClassDB::bind_method(D_METHOD("get_show_sites"), &MjVisual::get_show_sites);
	ClassDB::bind_method(D_METHOD("set_infinite_plane_size", "size"), &MjVisual::set_infinite_plane_size);
	ClassDB::bind_method(D_METHOD("get_infinite_plane_size"), &MjVisual::get_infinite_plane_size);

	ClassDB::bind_method(D_METHOD("rebuild"), &MjVisual::rebuild);
	ClassDB::bind_method(D_METHOD("clear"), &MjVisual::clear);
	ClassDB::bind_method(D_METHOD("sync"), &MjVisual::sync);
	ClassDB::bind_method(D_METHOD("get_body_node", "body_index"), &MjVisual::get_body_node);
	ClassDB::bind_method(D_METHOD("get_geom_node", "geom_index"), &MjVisual::get_geom_node);
	ClassDB::bind_method(D_METHOD("get_site_node", "site_index"), &MjVisual::get_site_node);
	ClassDB::bind_method(D_METHOD("_on_world_model_loaded"), &MjVisual::on_world_model_loaded);

	ADD_PROPERTY(PropertyInfo(Variant::OBJECT, "world", PROPERTY_HINT_NODE_TYPE, "MjWorld"), "set_world",
	             "get_world");
	ADD_PROPERTY(PropertyInfo(Variant::INT, "visible_groups", PROPERTY_HINT_FLAGS,
	                          "Group 0,Group 1,Group 2,Group 3,Group 4,Group 5"),
	             "set_visible_groups", "get_visible_groups");
	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "show_sites"), "set_show_sites", "get_show_sites");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "infinite_plane_size", PROPERTY_HINT_RANGE, "1,1000,0.1,or_greater"),
	             "set_infinite_plane_size", "get_infinite_plane_size");

	ADD_SIGNAL(MethodInfo("rebuilt"));
}
