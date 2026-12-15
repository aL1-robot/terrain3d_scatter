#pragma once

#include <vector>

#include <godot_cpp/classes/array_mesh.hpp>
#include <godot_cpp/classes/packed_scene.hpp>

#include "core/river_curtain.h"
#include "core/river_spray.h"

using namespace godot;

namespace godot {
class Node;
}

// The user's spray effect (TerrainPath.water_spray_scene) over one river: a copy of the scene at each place where the
// water sprays (found on the water mesh, core/river_spray.h). The plugin draws no spray of its own: no scene, nothing.
// The copies are internal children of the path (never saved, not listed in the scene tree), placed in world space, turned
// so their -Z points downstream; particle nodes in them emit less where the water sprays less (amount_ratio), and each
// copy's root carries the place's numbers as metadata (spray_strength, spray_speed, spray_radius).
class RiverSpray {
public:
	~RiverSpray();
	// p_parent: the path (the copies' parent); p_mesh: the water mesh shown (null: none); p_shown: the mesh is drawn.
	// Finds the places again only when the mesh or the spacing changed, makes the copies again only when they or the scene did.
	// p_curtains: the waterfall curtains (RiverCurtain): their spray lands where the water lands, and the places found on
	// their faces give way to it.
	// p_fall_scene: the copies where waterfalls land (null: p_scene, as everywhere else)
	void update(Node *p_parent, const Ref<ArrayMesh> &p_mesh, const Ref<PackedScene> &p_scene, float p_spacing, bool p_shown,
			const std::vector<sc::Curtain> &p_curtains, const Ref<PackedScene> &p_fall_scene = Ref<PackedScene>());
	int get_instance_count() const { return (int)nodes.size(); }
	const std::vector<sc::SprayEmitter> &get_emitters() const { return emitters; }

private:
	std::vector<uint64_t> nodes; // instance ids of the copies
	std::vector<sc::SprayEmitter> emitters; // where it sprays: found, merged with the waterfalls'
	std::vector<sc::SprayEmitter> found; // found on the water mesh alone (kept while only a waterfall changes)
	uint64_t mesh_id = 0; // the mesh the places were found on
	float found_spacing = -1.f;
	uint64_t found_curtains = 0; // a checksum of the curtains the places were found with
	Ref<PackedScene> built_scene; // the scene the copies were made from
	Ref<PackedScene> built_fall_scene; // and the one where waterfalls land
	bool built = false, warned = false;

	void clear();
};
