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

// The waterfalls at a river's Waterfall points (core/river_curtain.h): built from the points' settings, the terrain and
// (when there is one) the simulated water mesh whenever any of them changes; nothing is saved.
//   - the waterfall mesh: a render-server instance in world space, like the water mesh, drawn with the addon's
//     river_fall material (or TerrainPath.water_fall_material), and the foam where it lands, its own surface drawn with
//     river_fall_foam (or TerrainPath.water_fall_foam_material);
//   (the river's own water mesh stays whole under it: not all the water overshoots; some runs down the face)
class RiverCurtain {
public:
	~RiverCurtain();
	// p_water: the river's water mesh (null: none); p_ground: the terrain's height (p_ground_key changes when it does);
	// p_material / p_foam_material: the sheets' and the foam's (null: the addon's river_fall / river_fall_foam)
	void update(Node3D *p_owner, const Ref<ArrayMesh> &p_water, const sc::GroundFn &p_ground, uint64_t p_ground_key,
			const std::vector<sc::FallSpec> &p_specs, const Ref<Material> &p_material, const Ref<Material> &p_foam_material, bool p_shown);
	const std::vector<sc::Curtain> &get_curtains() const { return curtains; }
	std::vector<sc::SprayEmitter> spray(float p_spacing) const;
	int get_triangle_count() const { return triangles; }
	RID get_instance() const { return instance; }
	Ref<Material> get_material() const { return mesh.is_valid() && sheet_surface >= 0 ? mesh->surface_get_material(sheet_surface) : Ref<Material>(); }
	Ref<Material> get_foam_material() const { return mesh.is_valid() && foam_surface >= 0 ? mesh->surface_get_material(foam_surface) : Ref<Material>(); }

private:
	RID instance;
	Ref<ArrayMesh> mesh;
	std::vector<sc::Curtain> curtains;
	uint64_t built_key = 0;
	bool built = false;
	int triangles = 0;
	int sheet_surface = -1, foam_surface = -1; // the mesh's surfaces (-1: none)
	Ref<Material> default_mat; // per river, not static: a static reference outlives the engine and crashed Godot at exit
	Ref<Material> default_foam_mat;
	Ref<Material> material(const Ref<Material> &p_override);
	Ref<Material> foam_material(const Ref<Material> &p_override);
	void clear();
};
