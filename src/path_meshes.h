#pragma once

#include <cstdint>
#include <memory>
#include <vector>

#include <godot_cpp/classes/material.hpp>
#include <godot_cpp/classes/resource.hpp>
#include <godot_cpp/variant/array.hpp>

#include "scatter_resources.h"

using namespace godot;

struct PathMeshSource; // the mesh's triangles in the piece's axes (path_meshes.cpp)

// One mesh repeated along a TerrainPath and bent to follow it (TerrainPath.path_meshes): a wall, a kerb, a rail.
class ScatterPathMesh : public Resource {
	GDCLASS(ScatterPathMesh, Resource);

public:
	enum GroundMode {
		GROUND_FOLLOW = 0, // up and down with the ground under it
		GROUND_LEVEL = 1, // every piece level, at the lowest ground under it (a stepped wall)
		GROUND_PATH = 2, // at the path's own height (a pipe or handrail in the air)
	};
	SC_PROP(bool, enabled, true)
	Ref<Resource> mesh; // a Mesh, or a scene whose MeshInstance3Ds are used
	void set_mesh(const Ref<Resource> &v);
	Ref<Resource> get_mesh() const { return mesh; }
	SC_PROP(Ref<Material>, material, Ref<Material>()) // empty = the mesh's own
	SC_PROP(int, sides, 0) // 0 Both sides, 1 Left, 2 Right, 3 Centre line (as ScatterLayer.path_sides)
	SC_PROP(float, offset, 0.5f) // m from the edge of the path's flat part
	SC_PROP(float, height_offset, 0.f) // m
	SC_PROP(bool, flip, false)
	SC_PROP(int, length_axis, 0) // 0 the longer of X and Z, 1 X, 2 Z
	SC_PROP(float, mesh_scale, 1.f)
	SC_PROP(float, piece_length, 0.f) // m; 0 = the mesh's own
	SC_PROP(bool, stretch_to_fit, true)
	int ground_mode = GROUND_FOLLOW;
	void set_ground_mode(int v) { ground_mode = v; emit_changed(); notify_property_list_changed(); }
	int get_ground_mode() const { return ground_mode; }
	SC_PROP(float, smoothing, 1.f) // m along the path the ground height is averaged over
	SC_PROP(bool, cast_shadows, true)
	SC_PROP(float, view_distance, 0.f) // m; 0 = always drawn
	bool collision = true;
	void set_collision(bool v) { collision = v; emit_changed(); notify_property_list_changed(); }
	bool get_collision() const { return collision; }
	SC_PROP(int, collision_layer, 1)

	ScatterPathMesh();
	void update_label();
	// The mesh's triangles, read once (reading them back from the graphics card is slow); null when it has none.
	std::shared_ptr<const PathMeshSource> get_source();
	// The material of each of the source's surfaces.
	std::vector<Ref<Material>> surface_materials() const;
	int mesh_edits = 0; // how often the mesh itself changed since it was loaded (a BoxMesh's size)

protected:
	std::shared_ptr<const PathMeshSource> source;
	String auto_label;
	bool reading = false; // in get_source
	void on_mesh_changed();
	static void _bind_methods();
	void _validate_property(PropertyInfo &p_property) const;
};

// What a TerrainPath built from its path_meshes, saved with the scene (or in its data file), so a game builds nothing.
class ScatterPathMeshData : public Resource {
	GDCLASS(ScatterPathMeshData, Resource);

public:
	// One Dictionary per drawn part, about 32 m of one rule's mesh on one side: "mesh" (ArrayMesh, around "origin",
	// without materials), "origin" (Vector3, world), "rule" (index in path_meshes), "surfaces" (PackedInt32Array: the
	// source surface of each of the mesh's).
	Array chunks;
	void set_chunks(const Array &v) { chunks = v; }
	Array get_chunks() const { return chunks; }
	// What it was built from: path, ground and settings. The same again = nothing to build.
	int64_t signature = 0;
	void set_signature(int64_t v) { signature = v; }
	int64_t get_signature() const { return signature; }

protected:
	static void _bind_methods();
};
