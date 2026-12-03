// Model introspection (geoms, sites, meshes), bulk pose queries and the Y-up
// frame option of MjWorld. Kept apart from mj_world.cpp so the core lifecycle /
// state code stays small.

#include "mj_world.h"

#include "mj_frame.h"

#include <godot_cpp/classes/mesh.hpp>
#include <godot_cpp/core/class_db.hpp>
#include <godot_cpp/variant/packed_vector2_array.hpp>
#include <godot_cpp/variant/packed_vector3_array.hpp>

#include <mujoco/mujoco.h>

using namespace godot;

// MjWorld::GeomType mirrors mjtGeom; fail the build if a MuJoCo release moves it.
static_assert((int)MjWorld::GEOM_PLANE == (int)mjGEOM_PLANE && (int)MjWorld::GEOM_HFIELD == (int)mjGEOM_HFIELD &&
                      (int)MjWorld::GEOM_SPHERE == (int)mjGEOM_SPHERE &&
                      (int)MjWorld::GEOM_CAPSULE == (int)mjGEOM_CAPSULE &&
                      (int)MjWorld::GEOM_ELLIPSOID == (int)mjGEOM_ELLIPSOID &&
                      (int)MjWorld::GEOM_CYLINDER == (int)mjGEOM_CYLINDER &&
                      (int)MjWorld::GEOM_BOX == (int)mjGEOM_BOX && (int)MjWorld::GEOM_MESH == (int)mjGEOM_MESH &&
                      (int)MjWorld::GEOM_SDF == (int)mjGEOM_SDF,
              "Update MjWorld::GeomType to match mjtGeom in this MuJoCo version");

static String gmj_object_name(const mjModel *m, int type, int id) {
	const char *name = mj_id2name(m, type, id);
	return name != nullptr ? String::utf8(name) : String();
}

// The colour MuJoCo's own renderer would use: the material's rgba, unless the
// element sets an rgba different from the (0.5, 0.5, 0.5, 1) default.
static Color gmj_effective_rgba(const mjModel *m, int matid, const float *rgba) {
	const bool own = rgba[0] != 0.5f || rgba[1] != 0.5f || rgba[2] != 0.5f || rgba[3] != 1.0f;
	if (matid >= 0 && matid < m->nmat && !own) {
		const float *c = m->mat_rgba + (4 * matid);
		return Color(c[0], c[1], c[2], c[3]);
	}
	return Color(rgba[0], rgba[1], rgba[2], rgba[3]);
}

void MjWorld::set_y_up(bool p_enabled) {
	y_up = p_enabled;
}

bool MjWorld::is_y_up() const {
	return y_up;
}

int MjWorld::get_ngeom() const {
	return is_ready() ? model->ngeom : -1;
}

int MjWorld::get_nsite() const {
	return is_ready() ? model->nsite : -1;
}

int MjWorld::get_nmesh() const {
	return is_ready() ? model->nmesh : -1;
}

int MjWorld::geom_id(const String &name) const {
	return is_ready() ? mj_name2id(model, mjOBJ_GEOM, name.utf8().get_data()) : -1;
}

int MjWorld::site_id(const String &name) const {
	return is_ready() ? mj_name2id(model, mjOBJ_SITE, name.utf8().get_data()) : -1;
}

String MjWorld::geom_name(int id) const {
	if (!is_ready() || id < 0 || id >= model->ngeom) {
		return String();
	}
	return gmj_object_name(model, mjOBJ_GEOM, id);
}

String MjWorld::site_name(int id) const {
	if (!is_ready() || id < 0 || id >= model->nsite) {
		return String();
	}
	return gmj_object_name(model, mjOBJ_SITE, id);
}

String MjWorld::mesh_name(int id) const {
	if (!is_ready() || id < 0 || id >= model->nmesh) {
		return String();
	}
	return gmj_object_name(model, mjOBJ_MESH, id);
}

#define GMJ_GEOM_GUARD(ret)                                                                                            \
	if (!is_ready() || geom_index < 0 || geom_index >= model->ngeom) {                                             \
		return ret;                                                                                            \
	}
#define GMJ_SITE_GUARD(ret)                                                                                            \
	if (!is_ready() || site_index < 0 || site_index >= model->nsite) {                                             \
		return ret;                                                                                            \
	}

int MjWorld::geom_body(int geom_index) const {
	GMJ_GEOM_GUARD(-1)
	return model->geom_bodyid[geom_index];
}

int MjWorld::geom_type(int geom_index) const {
	GMJ_GEOM_GUARD(-1)
	return model->geom_type[geom_index];
}

int MjWorld::geom_group(int geom_index) const {
	GMJ_GEOM_GUARD(-1)
	return model->geom_group[geom_index];
}

int MjWorld::geom_mesh(int geom_index) const {
	GMJ_GEOM_GUARD(-1)
	const int type = model->geom_type[geom_index];
	return (type == mjGEOM_MESH || type == mjGEOM_SDF) ? model->geom_dataid[geom_index] : -1;
}

Vector3 MjWorld::geom_size(int geom_index) const {
	GMJ_GEOM_GUARD(Vector3())
	return gmj::vec(model->geom_size + (3 * geom_index), false);
}

Color MjWorld::geom_rgba(int geom_index) const {
	GMJ_GEOM_GUARD(Color())
	return gmj_effective_rgba(model, model->geom_matid[geom_index], model->geom_rgba + (4 * geom_index));
}

Transform3D MjWorld::geom_local_transform(int geom_index) const {
	GMJ_GEOM_GUARD(Transform3D())
	return gmj::xform(model->geom_pos + (3 * geom_index), model->geom_quat + (4 * geom_index), y_up);
}

Transform3D MjWorld::geom_world_transform(int geom_index) const {
	GMJ_GEOM_GUARD(Transform3D())
	return gmj::xform_mat(data->geom_xpos + (3 * geom_index), data->geom_xmat + (9 * geom_index), y_up);
}

Dictionary MjWorld::get_geom_info(int geom_index) const {
	GMJ_GEOM_GUARD(Dictionary())
	Dictionary d;
	d["name"] = geom_name(geom_index);
	d["body"] = geom_body(geom_index);
	d["type"] = geom_type(geom_index);
	d["group"] = geom_group(geom_index);
	d["mesh"] = geom_mesh(geom_index);
	d["size"] = geom_size(geom_index);
	d["rgba"] = geom_rgba(geom_index);
	d["local_transform"] = geom_local_transform(geom_index);
	return d;
}

int MjWorld::site_body(int site_index) const {
	GMJ_SITE_GUARD(-1)
	return model->site_bodyid[site_index];
}

int MjWorld::site_type(int site_index) const {
	GMJ_SITE_GUARD(-1)
	return model->site_type[site_index];
}

int MjWorld::site_group(int site_index) const {
	GMJ_SITE_GUARD(-1)
	return model->site_group[site_index];
}

Vector3 MjWorld::site_size(int site_index) const {
	GMJ_SITE_GUARD(Vector3())
	return gmj::vec(model->site_size + (3 * site_index), false);
}

Color MjWorld::site_rgba(int site_index) const {
	GMJ_SITE_GUARD(Color())
	return gmj_effective_rgba(model, model->site_matid[site_index], model->site_rgba + (4 * site_index));
}

Transform3D MjWorld::site_local_transform(int site_index) const {
	GMJ_SITE_GUARD(Transform3D())
	return gmj::xform(model->site_pos + (3 * site_index), model->site_quat + (4 * site_index), y_up);
}

Transform3D MjWorld::site_world_transform(int site_index) const {
	GMJ_SITE_GUARD(Transform3D())
	return gmj::xform_mat(data->site_xpos + (3 * site_index), data->site_xmat + (9 * site_index), y_up);
}

Dictionary MjWorld::get_site_info(int site_index) const {
	GMJ_SITE_GUARD(Dictionary())
	Dictionary d;
	d["name"] = site_name(site_index);
	d["body"] = site_body(site_index);
	d["type"] = site_type(site_index);
	d["group"] = site_group(site_index);
	d["size"] = site_size(site_index);
	d["rgba"] = site_rgba(site_index);
	d["local_transform"] = site_local_transform(site_index);
	return d;
}

#undef GMJ_GEOM_GUARD
#undef GMJ_SITE_GUARD

Array MjWorld::build_mesh_arrays(int mesh_id, bool p_y_up) const {
	Array arrays;
	if (!is_ready() || mesh_id < 0 || mesh_id >= model->nmesh) {
		return arrays;
	}
	const int nface = model->mesh_facenum[mesh_id];
	const float *verts = model->mesh_vert + (3 * (size_t)model->mesh_vertadr[mesh_id]);
	const int *faces = model->mesh_face + (3 * (size_t)model->mesh_faceadr[mesh_id]);

	const bool has_normals = model->mesh_normalnum[mesh_id] > 0;
	const float *normals =
	        has_normals ? model->mesh_normal + (3 * (size_t)model->mesh_normaladr[mesh_id]) : nullptr;
	const int *face_normals = model->mesh_facenormal + (3 * (size_t)model->mesh_faceadr[mesh_id]);

	const bool has_uv = model->mesh_texcoordadr[mesh_id] >= 0 && model->mesh_texcoordnum[mesh_id] > 0;
	const float *uvs = has_uv ? model->mesh_texcoord + (2 * (size_t)model->mesh_texcoordadr[mesh_id]) : nullptr;
	const int *face_uvs = model->mesh_facetexcoord + (3 * (size_t)model->mesh_faceadr[mesh_id]);

	// MuJoCo indexes positions, normals and texcoords separately per face
	// corner, so expand to an unindexed triangle list. MuJoCo faces are
	// counter-clockwise; Godot's front faces are clockwise, hence the swapped
	// corner order.
	static const int kCorner[3] = {0, 2, 1};
	PackedVector3Array out_verts;
	PackedVector3Array out_normals;
	PackedVector2Array out_uvs;
	out_verts.resize(3 * (int64_t)nface);
	if (has_normals) {
		out_normals.resize(3 * (int64_t)nface);
	}
	if (has_uv) {
		out_uvs.resize(3 * (int64_t)nface);
	}
	Vector3 *vw = out_verts.ptrw();
	Vector3 *nw = has_normals ? out_normals.ptrw() : nullptr;
	Vector2 *uw = has_uv ? out_uvs.ptrw() : nullptr;
	for (int f = 0; f < nface; ++f) {
		// Geometric (flat) normal of the counter-clockwise MuJoCo face.
		const Vector3 p0 = gmj::vec(verts + (3 * (size_t)faces[3 * f]), p_y_up);
		const Vector3 p1 = gmj::vec(verts + (3 * (size_t)faces[(3 * f) + 1]), p_y_up);
		const Vector3 p2 = gmj::vec(verts + (3 * (size_t)faces[(3 * f) + 2]), p_y_up);
		const Vector3 flat = (p1 - p0).cross(p2 - p0).normalized();
		for (int k = 0; k < 3; ++k) {
			const int src = (3 * f) + kCorner[k];
			const int dst = (3 * f) + k;
			vw[dst] = gmj::vec(verts + (3 * (size_t)faces[src]), p_y_up);
			if (nw != nullptr) {
				// MuJoCo keeps one normal per vertex unless the asset supplies
				// its own, so across a sharp edge the stored normal belongs to
				// a neighbouring face. Keep it where it is plausible for this
				// face (smooth shading) and fall back to the flat normal.
				const Vector3 n = gmj::vec(normals + (3 * (size_t)face_normals[src]), p_y_up);
				nw[dst] = (flat == Vector3() || n.dot(flat) > 0.5f) ? n : flat;
			}
			if (uw != nullptr) {
				const float *uv = uvs + (2 * (size_t)face_uvs[src]);
				uw[dst] = Vector2(uv[0], uv[1]);
			}
		}
	}

	arrays.resize(Mesh::ARRAY_MAX);
	arrays[Mesh::ARRAY_VERTEX] = out_verts;
	if (has_normals) {
		arrays[Mesh::ARRAY_NORMAL] = out_normals;
	}
	if (has_uv) {
		arrays[Mesh::ARRAY_TEX_UV] = out_uvs;
	}
	return arrays;
}

Array MjWorld::get_mesh_arrays(int mesh_id) const {
	return build_mesh_arrays(mesh_id, y_up);
}

TypedArray<Transform3D> MjWorld::get_body_world_transforms() const {
	TypedArray<Transform3D> out;
	if (!is_ready()) {
		return out;
	}
	out.resize(model->nbody);
	for (int i = 0; i < model->nbody; ++i) {
		out[i] = gmj::xform(data->xpos + (3 * i), data->xquat + (4 * i), y_up);
	}
	return out;
}

TypedArray<Transform3D> MjWorld::get_geom_world_transforms() const {
	TypedArray<Transform3D> out;
	if (!is_ready()) {
		return out;
	}
	out.resize(model->ngeom);
	for (int i = 0; i < model->ngeom; ++i) {
		out[i] = gmj::xform_mat(data->geom_xpos + (3 * i), data->geom_xmat + (9 * i), y_up);
	}
	return out;
}

TypedArray<Transform3D> MjWorld::get_site_world_transforms() const {
	TypedArray<Transform3D> out;
	if (!is_ready()) {
		return out;
	}
	out.resize(model->nsite);
	for (int i = 0; i < model->nsite; ++i) {
		out[i] = gmj::xform_mat(data->site_xpos + (3 * i), data->site_xmat + (9 * i), y_up);
	}
	return out;
}

void MjWorld::_bind_model_methods() {
	ClassDB::bind_method(D_METHOD("set_y_up", "enabled"), &MjWorld::set_y_up);
	ClassDB::bind_method(D_METHOD("is_y_up"), &MjWorld::is_y_up);
	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "y_up"), "set_y_up", "is_y_up");

	ClassDB::bind_method(D_METHOD("get_ngeom"), &MjWorld::get_ngeom);
	ClassDB::bind_method(D_METHOD("get_nsite"), &MjWorld::get_nsite);
	ClassDB::bind_method(D_METHOD("get_nmesh"), &MjWorld::get_nmesh);
	ClassDB::bind_method(D_METHOD("geom_id", "name"), &MjWorld::geom_id);
	ClassDB::bind_method(D_METHOD("site_id", "name"), &MjWorld::site_id);
	ClassDB::bind_method(D_METHOD("geom_name", "id"), &MjWorld::geom_name);
	ClassDB::bind_method(D_METHOD("site_name", "id"), &MjWorld::site_name);
	ClassDB::bind_method(D_METHOD("mesh_name", "id"), &MjWorld::mesh_name);

	ClassDB::bind_method(D_METHOD("geom_body", "geom_index"), &MjWorld::geom_body);
	ClassDB::bind_method(D_METHOD("geom_type", "geom_index"), &MjWorld::geom_type);
	ClassDB::bind_method(D_METHOD("geom_group", "geom_index"), &MjWorld::geom_group);
	ClassDB::bind_method(D_METHOD("geom_mesh", "geom_index"), &MjWorld::geom_mesh);
	ClassDB::bind_method(D_METHOD("geom_size", "geom_index"), &MjWorld::geom_size);
	ClassDB::bind_method(D_METHOD("geom_rgba", "geom_index"), &MjWorld::geom_rgba);
	ClassDB::bind_method(D_METHOD("geom_local_transform", "geom_index"), &MjWorld::geom_local_transform);
	ClassDB::bind_method(D_METHOD("geom_world_transform", "geom_index"), &MjWorld::geom_world_transform);
	ClassDB::bind_method(D_METHOD("get_geom_info", "geom_index"), &MjWorld::get_geom_info);

	ClassDB::bind_method(D_METHOD("site_body", "site_index"), &MjWorld::site_body);
	ClassDB::bind_method(D_METHOD("site_type", "site_index"), &MjWorld::site_type);
	ClassDB::bind_method(D_METHOD("site_group", "site_index"), &MjWorld::site_group);
	ClassDB::bind_method(D_METHOD("site_size", "site_index"), &MjWorld::site_size);
	ClassDB::bind_method(D_METHOD("site_rgba", "site_index"), &MjWorld::site_rgba);
	ClassDB::bind_method(D_METHOD("site_local_transform", "site_index"), &MjWorld::site_local_transform);
	ClassDB::bind_method(D_METHOD("site_world_transform", "site_index"), &MjWorld::site_world_transform);
	ClassDB::bind_method(D_METHOD("get_site_info", "site_index"), &MjWorld::get_site_info);

	ClassDB::bind_method(D_METHOD("get_mesh_arrays", "mesh_id"), &MjWorld::get_mesh_arrays);

	ClassDB::bind_method(D_METHOD("get_body_world_transforms"), &MjWorld::get_body_world_transforms);
	ClassDB::bind_method(D_METHOD("get_geom_world_transforms"), &MjWorld::get_geom_world_transforms);
	ClassDB::bind_method(D_METHOD("get_site_world_transforms"), &MjWorld::get_site_world_transforms);

	BIND_ENUM_CONSTANT(GEOM_PLANE);
	BIND_ENUM_CONSTANT(GEOM_HFIELD);
	BIND_ENUM_CONSTANT(GEOM_SPHERE);
	BIND_ENUM_CONSTANT(GEOM_CAPSULE);
	BIND_ENUM_CONSTANT(GEOM_ELLIPSOID);
	BIND_ENUM_CONSTANT(GEOM_CYLINDER);
	BIND_ENUM_CONSTANT(GEOM_BOX);
	BIND_ENUM_CONSTANT(GEOM_MESH);
	BIND_ENUM_CONSTANT(GEOM_SDF);
}
