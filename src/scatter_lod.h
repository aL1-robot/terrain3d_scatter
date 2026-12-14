#pragma once

#include <godot_cpp/classes/button.hpp>
#include <godot_cpp/classes/h_box_container.hpp>
#include <godot_cpp/classes/label.hpp>
#include <godot_cpp/classes/node3d.hpp>
#include <godot_cpp/variant/dictionary.hpp>

using namespace godot;

class ScatterLayer;

// L1 auto LOD. For every mesh of a layer: simplified LOD levels (Godot's mesh simplifier), optionally a voxel shell
// (L2, lod_voxel: a closed surface carved from the impostor's views and painted with them) and an octahedral impostor
// as the last level, saved next to the mesh's scene as <scene folder>/<scene name>_lods/<asset name>.scn (+ the
// impostor's textures), with LOD switch distances worked out from screen error. The Terrain3D mesh asset is pointed at
// that scene; its own scene, LOD distances, last LODs and fade margin are kept in its metadata, so
// scatter_remove_lods() puts everything back. Generating again starts from the original scene, not from the LODs.
// Editor only (the impostor is rendered with the GPU).

// { error, done (PackedStringArray: one line per mesh), skipped (PackedStringArray) }
Dictionary scatter_generate_lods(ScatterLayer *p_layer, Object *p_assets);
// { error, restored (int) }
Dictionary scatter_remove_lods(ScatterLayer *p_layer, Object *p_assets);
// How many of the layer's meshes have generated LODs, and how many meshes it has.
void scatter_lod_status(ScatterLayer *p_layer, Object *p_assets, int &r_generated, int &r_total);

// The collision shapes of a scene (relative to its drawn mesh) under one StaticBody3D of p_dst_root (also W1 wind).
void scatter_copy_collision(Node *p_src_root, Node3D *p_dst_root);

// Inspector row "Generate LODs" / "Remove" + a one-line status, at the top of ScatterLayer's LOD group.
class ScatterLodTools : public HBoxContainer {
	GDCLASS(ScatterLodTools, HBoxContainer);

private:
	uint64_t layer_id = 0;
	Button *generate = nullptr;
	Button *remove = nullptr;
	Label *info = nullptr;
	float timer = 0.f;
	void refresh();
	void on_generate();
	void on_remove();

protected:
	static void _bind_methods() {}
	void _notification(int p_what);

public:
	void setup(ScatterLayer *p_layer);
	ScatterLodTools();
};
