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

// A mesh slot of a rule or piece: the mesh, and its triangles, read once (reading them back from the graphics card is slow).
struct PathMeshSlot {
	Ref<Resource> mesh; // a Mesh, or a scene whose MeshInstance3Ds are used
	void set(const Ref<Resource> &v, const Callable &p_on_changed);
	bool changed(); // the mesh says it changed: false when only reading it made it say so
	std::shared_ptr<const PathMeshSource> get_source(); // null when it has no triangles
	std::shared_ptr<const PathMeshSource> get_quick_source(); // ... with fewer triangles, for a row that is being dragged
	std::vector<Ref<Material>> materials() const; // of each of the source's surfaces
	String label() const;

private:
	std::shared_ptr<const PathMeshSource> source, quick;
	bool reading = false;
};

// A mesh with its own place in the row (ScatterPathMesh.pieces): a post, a gate, a wall's end, a corner tower.
class ScatterPathPiece : public Resource {
	GDCLASS(ScatterPathPiece, Resource);

public:
	enum Role {
		ROLE_MIDDLE = 0, // fills the row; several take turns
		ROLE_BETWEEN = 1, // between every two middles, and at ends and corners without a piece of their own
		ROLE_START = 2, // at the path's first point
		ROLE_END = 3, // at its last
		ROLE_CORNER = 4, // where the path turns sharply
		ROLE_GATE = 5, // in the openings where a road or river crosses (ScatterPathMesh.crossings)
	};
	enum Fit {
		FIT_AUTO = 0, // Between and Corner keep their shape, a Gate is made as long as its opening, the others bend
		FIT_BEND = 1,
		FIT_KEEP = 2, // neither bent nor stretched
	};
	int role = ROLE_MIDDLE;
	void set_role(int v) { role = v; emit_changed(); notify_property_list_changed(); }
	int get_role() const { return role; }
	PathMeshSlot slot;
	void set_mesh(const Ref<Resource> &v) { slot.set(v, callable_mp(this, &ScatterPathPiece::on_mesh_changed)); emit_changed(); }
	Ref<Resource> get_mesh() const { return slot.mesh; }
	SC_PROP(int, repeat, 1) // Middle: how many in a row before the next one's turn
	SC_PROP(float, length, 0.f) // m along the path; 0 = the mesh's own
	SC_PROP(float, overlap, 0.f) // m of its end the next piece in the row lies over
	SC_PROP(int, length_axis, 0) // 0 the longer of X and Z, 1 X, 2 Z
	SC_PROP(int, fit, FIT_AUTO)
	bool keeps_shape() const { return fit == FIT_KEEP || (fit == FIT_AUTO && (role == ROLE_BETWEEN || role == ROLE_CORNER || role == ROLE_GATE)); }

	ScatterPathPiece();
	void update_label();

protected:
	String auto_label;
	void on_mesh_changed() { if (slot.changed()) emit_changed(); }
	static void _bind_methods();
	void _validate_property(PropertyInfo &p_property) const;
};

// Where along the path a mesh is wanted (ScatterPathMesh.stretches): a guard rail at a drop, on the outside of the bends.
class ScatterPathStretch : public Resource {
	GDCLASS(ScatterPathStretch, Resource);

public:
	enum Where {
		WHERE_POINTS = 0, // from one of the path's points to another
		WHERE_DROP = 1, // where the ground beside the path falls away
		WHERE_BEND = 2, // on the outside of its bends
	};
	int where = WHERE_POINTS;
	void set_where(int v) { where = v; emit_changed(); notify_property_list_changed(); }
	int get_where() const { return where; }
	SC_PROP(int, side, 0) // 0 Both sides, 1 Left, 2 Right (not for a mesh on the centre line)
	SC_PROP(int, from_point, 1) // the path's points, counted from 1
	SC_PROP(int, to_point, 2)
	SC_PROP(float, start_shift, 0.f) // m further along the path
	SC_PROP(float, end_shift, 0.f)
	SC_PROP(float, drop_height, 2.f) // m
	SC_PROP(float, drop_distance, 8.f) // m from the path's edge
	SC_PROP(float, bend_radius, 60.f) // m
	SC_PROP(float, extend, 4.f) // m before and after

	ScatterPathStretch();
	void update_label();

protected:
	String auto_label;
	static void _bind_methods();
	void _validate_property(PropertyInfo &p_property) const;
};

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
	PathMeshSlot slot;
	void set_mesh(const Ref<Resource> &v) { slot.set(v, callable_mp(this, &ScatterPathMesh::on_mesh_changed)); emit_changed(); }
	Ref<Resource> get_mesh() const { return slot.mesh; }
	Array pieces; // ScatterPathPiece
	void set_pieces(const Array &v);
	Array get_pieces() const { return pieces; }
	SC_PROP(float, corner_angle, 40.f) // degrees the path turns at one spot to count as a corner
	SC_PROP(Ref<Material>, material, Ref<Material>()) // empty = the mesh's own
	int sides = 3; // 0 Both sides, 1 Left, 2 Right, 3 Centre line (as ScatterLayer.path_sides)
	void set_sides(int v) { sides = v; emit_changed(); notify_property_list_changed(); }
	int get_sides() const { return sides; }
	SC_PROP(int, offset_from, 0) // 0 the edge of the path's flat part, 1 its centre line
	SC_PROP(float, offset, 0.5f) // m from there
	Array stretches; // ScatterPathStretch; empty = all along the path
	void set_stretches(const Array &v);
	Array get_stretches() const { return stretches; }
	bool has_stretches() const;
	int crossings = 1; // where a road or river crosses: 0 Run on, 1 Leave an opening
	void set_crossings(int v) { crossings = v; emit_changed(); notify_property_list_changed(); }
	int get_crossings() const { return crossings; }
	SC_PROP(float, crossing_margin, 0.5f) // m left free beside the road
	SC_PROP(float, height_offset, 0.f) // m
	SC_PROP(bool, flip, false)
	SC_PROP(int, length_axis, 0) // 0 the longer of X and Z, 1 X, 2 Z
	SC_PROP(float, mesh_scale, 1.f)
	SC_PROP(float, piece_length, 0.f) // m; 0 = the mesh's own
	SC_PROP(float, overlap, 0.f) // m of its end the next one lies over (the pieces have their own)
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
	bool has_piece(int p_role) const;
	bool has_corners() const { return has_piece(ScatterPathPiece::ROLE_CORNER) || has_piece(ScatterPathPiece::ROLE_BETWEEN); }
	// The materials of source 0 (mesh) or 1.. (pieces): see ScatterPathMeshData.chunks, "surfaces".
	std::vector<Ref<Material>> source_materials(int p_source) const;
	static constexpr int SOURCE_STEP = 1024; // a surface is stored as source x this + its index

protected:
	String auto_label;
	int shown_state = 0; // which settings the pieces hide
	void on_mesh_changed() { if (slot.changed()) emit_changed(); }
	void on_piece_changed();
	void on_stretch_changed() { emit_changed(); }
	void update_shown();
	static void _bind_methods();
	void _validate_property(PropertyInfo &p_property) const;
};

// What a TerrainPath built from its path_meshes, saved with the scene (or in its data file), so a game builds nothing.
class ScatterPathMeshData : public Resource {
	GDCLASS(ScatterPathMeshData, Resource);

public:
	// One Dictionary per drawn part, about 32 m of one rule's mesh on one side: "mesh" (ArrayMesh, around "origin",
	// without materials), "origin" (Vector3, world), "rule" (index in path_meshes), "surfaces" (PackedInt32Array: the
	// source surface of each of the mesh's: ScatterPathMesh::SOURCE_STEP x source + surface).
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
