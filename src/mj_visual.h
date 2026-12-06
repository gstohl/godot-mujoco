#ifndef GODOT_MUJOCO_MJ_VISUAL_H
#define GODOT_MUJOCO_MJ_VISUAL_H

#include <godot_cpp/classes/array_mesh.hpp>
#include <godot_cpp/classes/image_texture.hpp>
#include <godot_cpp/classes/mesh.hpp>
#include <godot_cpp/classes/mesh_instance3d.hpp>
#include <godot_cpp/classes/node3d.hpp>
#include <godot_cpp/classes/standard_material3d.hpp>

#include <array>
#include <cstdint>
#include <map>
#include <vector>

struct mjModel_;

namespace godot {

class MjWorld;

// MjVisual draws an MjWorld's model with no per-model code: it generates one
// Node3D per body and one MeshInstance3D per visible geom (primitives, meshes,
// height fields, with the model's colours, materials and 2D textures), then
// moves the body nodes to follow the simulation every frame.
//
// It always draws in Godot's Y-up frame, whatever MjWorld.y_up is, and in its
// own local space, so moving or rotating the MjVisual (or an MjWorld parent)
// moves the whole drawn model.
//
// Point `world` at an MjWorld, or simply make the MjVisual a child of one. The
// visuals are rebuilt whenever the world emits `model_loaded`.
//
// Not drawn: flex / skin deformables, cube and skybox textures, lights and
// cameras.
class MjVisual : public Node3D {
	GDCLASS(MjVisual, Node3D)

	uint64_t world_id = 0;     // explicit `world` property; 0 = use the parent
	uint64_t connected_id = 0; // world whose `model_loaded` we are connected to
	int visible_groups = 0b000111;
	bool show_sites = false;
	double infinite_plane_size = 50.0;

	// What the current visuals were built from; null when nothing is built.
	const mjModel_ *built_model = nullptr;
	std::vector<uint64_t> body_nodes; // instance ids, 0 = none
	std::vector<uint64_t> geom_nodes;
	std::vector<uint64_t> site_nodes;
	// Pose last written to each body node (position xyz + quaternion wxyz, at
	// the float precision Godot uses), so sync() only touches bodies that
	// actually moved. NaN = never written.
	std::vector<float> synced_pose;

	// Per-rebuild caches so shared assets become shared resources.
	std::map<int, Ref<ArrayMesh>> mesh_cache;
	std::map<int, Ref<ArrayMesh>> hfield_cache;
	std::map<int, Ref<ImageTexture>> texture_cache;
	std::map<std::array<float, 5>, Ref<StandardMaterial3D>> material_cache;

	MjWorld *resolve_world() const;
	void attach_world();
	void detach_world();

	Ref<Mesh> make_shape(MjWorld *world, int type, const Vector3 &size, int dataid, Vector3 &r_scale);
	Ref<ArrayMesh> make_mesh(MjWorld *world, int mesh_id);
	Ref<ArrayMesh> make_hfield(const mjModel_ *m, int hfield_id);
	Ref<ImageTexture> make_texture(const mjModel_ *m, int tex_id);
	Ref<StandardMaterial3D> make_material(const mjModel_ *m, int matid, const float *rgba, bool textured,
	                                      const Vector2 &uv_extent);
	MeshInstance3D *make_instance(MjWorld *world, const String &name, int type, const Vector3 &size, int dataid,
	                              int matid, const float *rgba, const Transform3D &local);
	void on_world_model_loaded();

protected:
	static void _bind_methods();

public:
	void set_world(MjWorld *p_world);
	MjWorld *get_world() const;
	void set_visible_groups(int p_mask);
	int get_visible_groups() const;
	void set_show_sites(bool p_enabled);
	bool get_show_sites() const;
	void set_infinite_plane_size(double p_size);
	double get_infinite_plane_size() const;

	// Discard and regenerate every visual from the world's current model.
	void rebuild();
	// Remove every generated node.
	void clear();
	// Move the body nodes to the simulation's current pose. Runs every frame
	// from _process; call it yourself to update at another moment. Only bodies
	// whose pose changed since the last sync are written, so fixed and resting
	// bodies cost next to nothing. A body node you moved yourself therefore
	// stays where you put it until the simulation moves that body.
	void sync();

	// Generated nodes, for attaching your own children (a camera on a body, a
	// label on a site) or restyling a geom. Null when out of range, hidden by
	// the group filter, or nothing is built.
	Node3D *get_body_node(int body_index) const;
	MeshInstance3D *get_geom_node(int geom_index) const;
	MeshInstance3D *get_site_node(int site_index) const;

	void _enter_tree() override;
	void _exit_tree() override;
	void _process(double delta) override;
};

} // namespace godot

#endif // GODOT_MUJOCO_MJ_VISUAL_H
