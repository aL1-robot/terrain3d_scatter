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
//   - rocks (TerrainPath.water_fall_rocks): copies of the rock scenes, internal children of the path in world space.
class RiverCurtain {
public:
	~RiverCurtain();
	void update(Node3D *p_owner, const Ref<ArrayMesh> &p_water, const std::vector<sc::FallSpec> &p_specs, const Array &p_rocks, float p_rock_size,
			const Ref<Material> &p_material, bool p_shown);
	const std::vector<sc::Curtain> &get_curtains() const { return curtains; }
	std::vector<sc::SprayEmitter> spray(float p_spacing) const;
	int get_triangle_count() const { return triangles; }
	int get_rock_count() const { return (int)rock_nodes.size(); }

private:
	RID instance;
	Ref<ArrayMesh> mesh;
	std::vector<sc::Curtain> curtains;
	std::vector<uint64_t> rock_nodes;
	uint64_t built_key = 0, rocks_key = 0;
	bool built = false;
	int triangles = 0;
	Ref<Material> default_mat; // per river, not static: a static reference outlives the engine and crashed Godot at exit
	Ref<Material> material(const Ref<Material> &p_override);
	void clear_rocks();
	void clear();
};
