#pragma once

#include <cstdint>
#include <memory>
#include <vector>

#include <godot_cpp/classes/material.hpp>
#include <godot_cpp/classes/node3d.hpp>
#include <godot_cpp/classes/resource.hpp>
#include <godot_cpp/core/gdvirtual.gen.inc>
#include <godot_cpp/variant/array.hpp>
#include <godot_cpp/variant/packed_float32_array.hpp>

#include "scatter_resources.h"

using namespace godot;

struct PathMeshSource; // the mesh's triangles in the module's axes (path_meshes.cpp)

// A mesh slot of a rule or module: the mesh, and its triangles, read once (reading them back from the graphics card is slow).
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

// A mesh with its own place in the row (ScatterPathMesh.modules): a post, a gate, a wall's end, a corner tower.
class ScatterPathModule : public Resource {
	GDCLASS(ScatterPathModule, Resource);

public:
	enum Type {
		TYPE_SEGMENT = 0, // fills the row; several take turns
		TYPE_JOINT = 1, // between every two segments, and at ends and corners without a module of their own
		TYPE_START = 2, // at the path's first point
		TYPE_END = 3, // at its last
		TYPE_CORNER = 4, // where the path turns sharply
		TYPE_GATE = 5, // in the openings where a road or river crosses (ScatterPathMesh.at_crossings)
		TYPE_INSTANCE = 6, // on its own, once per part of the path (placement); takes no room in the row
	};
	enum Deformation {
		DEFORM_AUTO = 0, // Joint and Corner keep their shape, a Gate is made as long as its opening, the others bend
		DEFORM_BEND = 1,
		DEFORM_RIGID = 2, // neither bent nor stretched
	};
	int type = TYPE_SEGMENT;
	void set_type(int v) { type = v; emit_changed(); notify_property_list_changed(); }
	int get_type() const { return type; }
	PathMeshSlot slot;
	void set_mesh(const Ref<Resource> &v) { slot.set(v, callable_mp(this, &ScatterPathModule::on_mesh_changed)); emit_changed(); }
	Ref<Resource> get_mesh() const { return slot.mesh; }
	SC_PROP(int, repeat, 1) // Segment: how many in a row before the next one's turn
	SC_PROP(float, length, 0.f) // m along the path; 0 = the mesh's own
	SC_PROP(float, overlap, 0.f) // m of its end the next module in the row lies over
	SC_PROP(int, forward_axis, 0) // 0 the longer of X and Z, 1 X, 2 Z
	SC_PROP(int, deformation, DEFORM_AUTO)
	bool keeps_shape() const { return deformation == DEFORM_RIGID || (deformation == DEFORM_AUTO && (type == TYPE_JOINT || type == TYPE_CORNER || type == TYPE_GATE || type == TYPE_INSTANCE)); }
	// Segment and Instance: only where these hold, as ScatterPathMesh.zone and filters
	SC_PROP(String, zone, String())
	Array filters; // ScatterPathFilter
	void set_filters(const Array &v);
	Array get_filters() const { return filters; }
	bool takes_filters() const { return type == TYPE_SEGMENT || type == TYPE_INSTANCE; }
	bool has_filters() const; // ... and has some
	// Instance
	int placement = 0; // sc::bent::SpotPlace
	void set_placement(int v) { placement = v; emit_changed(); notify_property_list_changed(); }
	int get_placement() const { return placement; }
	SC_PROP(float, spacing, 20.f) // m, Interval
	SC_PROP(float, yaw_offset, 0.f) // degrees round the upright axis
	int64_t owner_path_id = 0; // weak link to the path holding it: zone becomes a dropdown
	void set_owner(int64_t p_path);

	ScatterPathModule();
	void update_label();

protected:
	String auto_label;
	bool shown_filters = false; // has_filters() as the inspector shows it
	void on_mesh_changed() { if (slot.changed()) emit_changed(); }
	void on_filter_changed();
	static void _bind_methods();
	void _validate_property(PropertyInfo &p_property) const;
};

// Where along the path a mesh is wanted (ScatterPathMesh.filters): a guard rail at a drop, on the outside of the bends.
class ScatterPathFilter : public Resource {
	GDCLASS(ScatterPathFilter, Resource);

public:
	enum FilterType {
		TYPE_POINT_RANGE = 0, // from one of the path's points to another
		TYPE_DROP_OFF = 1, // where the ground beside the path falls away
		TYPE_OUTER_CURVE = 2, // on the outside of its bends
		TYPE_PATH_CROSSING = 3, // where another road or river crosses or joins it
		TYPE_SIGHT_DISTANCE = 4, // where one can't see far ahead (hilltops, bends)
		TYPE_STRAIGHT = 5,
		TYPE_SLOPE = 6,
		TYPE_CUT_SLOPE = 7, // where the ground beside the path rises
		TYPE_WATER = 8, // beside a river or lake
		TYPE_RANDOM = 9,
		TYPE_ZONE = 10, // where another of the path's zones is
		TYPE_ENTIRE_PATH = 11,
		TYPE_TURN_ANGLE = 12, // where it turns by an angle between two limits, seen from above
	};
	enum Operation { OP_UNION = 0, OP_INTERSECTION = 1, OP_DIFFERENCE = 2 }; // as sc::zone::Combine
	SC_PROP(int, operation, OP_UNION)
	int filter_type = TYPE_POINT_RANGE;
	void set_filter_type(int v) { filter_type = v; emit_changed(); notify_property_list_changed(); }
	int get_filter_type() const { return filter_type; }
	SC_PROP(int, side, 0) // 0 Both, 1 Left, 2 Right (not for a mesh on the centre line)
	SC_PROP(int, from_point, 1) // the path's points, counted from 1
	SC_PROP(int, to_point, 2)
	SC_PROP(float, start_shift, 0.f) // m further along the path
	SC_PROP(float, end_shift, 0.f)
	SC_PROP(float, drop_height, 2.f) // m
	SC_PROP(float, drop_distance, 8.f) // m from the path's edge
	SC_PROP(float, bend_radius, 60.f) // m
	SC_PROP(float, padding, 4.f) // m before and after
	SC_PROP(int, crossing_kind, 0) // 0 roads and rivers, 1 roads, 2 rivers
	SC_PROP(String, crossing_name, String()) // only paths with this name (* = anything) or in this node group; empty = all
	SC_PROP(float, crossing_distance, 10.f) // m before and after
	SC_PROP(float, sight_distance, 100.f) // m one has to see ahead
	SC_PROP(float, sight_beside, 10.f) // m beyond the edge one can look across; 0 = only the ground is in the way
	SC_PROP(float, slope_min, 8.f) // %
	SC_PROP(float, slope_max, 100.f) // %; 100 = any
	SC_PROP(int, slope_direction, 0) // 0 either, 1 uphill, 2 downhill
	SC_PROP(float, turn_min, 15.f) // degrees within turn_sample_length
	SC_PROP(float, turn_max, 180.f) // 180 = any
	SC_PROP(float, turn_sample_length, 20.f) // m
	SC_PROP(int, turn_direction, 0) // 0 either, 1 left, 2 right
	SC_PROP(float, rise_height, 2.f) // m
	SC_PROP(float, rise_distance, 6.f) // m from the edge
	SC_PROP(float, water_distance, 15.f) // m from the edge
	SC_PROP(float, random_ratio, 50.f) // %
	SC_PROP(float, random_length, 20.f) // m
	SC_PROP(int, random_seed, 1)
	SC_PROP(String, zone, String())
	// A script on the filter: Array of from, to, from, to ... in metres along the centre line, instead of `filter_type`
	GDVIRTUAL2R(PackedFloat32Array, _get_spans, Node3D *, int)
	bool scripted() const { return GDVIRTUAL_IS_OVERRIDDEN(_get_spans); }
	bool by_script(Node3D *p_path, int p_side, PackedFloat32Array &r_spans) { return GDVIRTUAL_CALL(_get_spans, p_path, p_side, r_spans); }
	bool needs_others() const { return filter_type == TYPE_PATH_CROSSING || filter_type == TYPE_WATER; } // other paths and lakes change it

	int64_t owner_path_id = 0; // weak link to the path it belongs to: zone becomes a dropdown

	ScatterPathFilter();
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
		GROUND_LEVEL = 1, // every module level, at the lowest ground under it (a stepped wall)
		GROUND_PATH = 2, // at the path's own height (a pipe or handrail in the air)
	};
	SC_PROP(bool, enabled, true)
	PathMeshSlot slot;
	void set_mesh(const Ref<Resource> &v) { slot.set(v, callable_mp(this, &ScatterPathMesh::on_mesh_changed)); emit_changed(); }
	Ref<Resource> get_mesh() const { return slot.mesh; }
	Array modules; // ScatterPathModule
	void set_modules(const Array &v);
	Array get_modules() const { return modules; }
	SC_PROP(float, corner_angle, 40.f) // degrees the path turns at one spot to count as a corner
	SC_PROP(Ref<Material>, material, Ref<Material>()) // empty = the mesh's own
	int sides = 3; // 0 Both, 1 Left, 2 Right, 3 Centre line (as ScatterLayer.path_sides)
	void set_sides(int v) { sides = v; emit_changed(); notify_property_list_changed(); }
	int get_sides() const { return sides; }
	SC_PROP(int, offset_from, 0) // 0 the edge of the path's flat part, 1 its centre line
	SC_PROP(float, offset, 0.5f) // m from there
	Array filters; // ScatterPathFilter; empty = all along the path
	void set_filters(const Array &v);
	Array get_filters() const { return filters; }
	bool has_filters() const;
	SC_PROP(String, zone, String()) // one of the path's zones; empty = the whole path
	int64_t owner_path_id = 0; // weak link to the path holding it
	void set_owner(int64_t p_path);
	int at_crossings = 1; // where a road or river crosses: 0 Continue, 1 Break
	void set_at_crossings(int v) { at_crossings = v; emit_changed(); notify_property_list_changed(); }
	int get_at_crossings() const { return at_crossings; }
	SC_PROP(float, crossing_margin, 0.5f) // m left free beside the road
	SC_PROP(float, height_offset, 0.f) // m
	SC_PROP(bool, flip, false)
	SC_PROP(int, forward_axis, 0) // 0 the longer of X and Z, 1 X, 2 Z
	SC_PROP(float, mesh_scale, 1.f)
	SC_PROP(float, module_length, 0.f) // m; 0 = the mesh's own
	SC_PROP(float, overlap, 0.f) // m of its end the next one lies over (the modules have their own)
	SC_PROP(bool, scalable, true)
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
	bool has_module(int p_role) const;
	bool has_filler() const; // a Segment without filters: it takes the place of `mesh`
	bool has_corners() const { return has_module(ScatterPathModule::TYPE_CORNER) || has_module(ScatterPathModule::TYPE_JOINT); }
	// The materials of source 0 (mesh) or 1.. (modules): see ScatterPathMeshData.chunks, "surfaces".
	std::vector<Ref<Material>> source_materials(int p_source) const;
	static constexpr int SOURCE_STEP = 1024; // a surface is stored as source x this + its index

protected:
	String auto_label;
	int shown_state = 0; // which settings the modules hide
	void on_mesh_changed() { if (slot.changed()) emit_changed(); }
	void on_module_changed();
	void on_filter_changed() { emit_changed(); }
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
