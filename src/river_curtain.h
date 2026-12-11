#pragma once

#include <vector>

#include <godot_cpp/classes/array_mesh.hpp>
#include <godot_cpp/classes/material.hpp>
#include <godot_cpp/variant/array.hpp>

#include "core/river_curtain.h"

using namespace godot;

namespace godot {
class Node3D;
}

// The waterfalls at a river's Waterfall points (core/river_curtain.h): built from the Fall points' settings and the simulated
// water mesh whenever either changes; nothing is saved.
//   - the waterfall mesh: a render-server instance in world space, like the water mesh, drawn with the addon's
//     river_fall material (or TerrainPath.water_fall_material);
//   (the river's own water mesh stays whole under it: not all the water overshoots; some runs down the face)
class RiverCurtain {
public:
	~RiverCurtain();
	void update(Node3D *p_owner, const Ref<ArrayMesh> &p_water, const std::vector<sc::FallSpec> &p_specs, const Ref<Material> &p_material, bool p_shown);
	const std::vector<sc::Curtain> &get_curtains() const { return curtains; }
	std::vector<sc::SprayEmitter> spray(float p_spacing) const;
	int get_triangle_count() const { return triangles; }
	RID get_instance() const { return instance; }
	Ref<Material> get_material() const { return mesh.is_valid() && mesh->get_surface_count() > 0 ? mesh->surface_get_material(0) : Ref<Material>(); }

private:
	RID instance;
	Ref<ArrayMesh> mesh;
	std::vector<sc::Curtain> curtains;
	uint64_t built_key = 0;
	bool built = false;
	int triangles = 0;
	Ref<Material> default_mat; // per river, not static: a static reference outlives the engine and crashed Godot at exit
	Ref<Material> material(const Ref<Material> &p_override);
	void clear();
};
