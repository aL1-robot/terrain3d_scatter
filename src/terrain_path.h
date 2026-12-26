#pragma once

#include <godot_cpp/classes/array_mesh.hpp>
#include <godot_cpp/classes/audio_stream.hpp>
#include <godot_cpp/classes/curve.hpp>
#include <godot_cpp/classes/material.hpp>
#include <godot_cpp/classes/mesh_instance3d.hpp>
#include <godot_cpp/classes/packed_scene.hpp>
#include <godot_cpp/variant/rid.hpp>
#include <godot_cpp/variant/dictionary.hpp>
#include <godot_cpp/variant/typed_array.hpp>
#include <godot_cpp/variant/packed_float32_array.hpp>
#include <godot_cpp/variant/packed_int32_array.hpp>
#include <vector>
#include <godot_cpp/variant/packed_vector3_array.hpp>
#include <functional>
#include <memory>
#include <set>
#include <godot_cpp/classes/resource.hpp>
#include <godot_cpp/classes/surface_tool.hpp>

#include "core/river_curtain.h"
#include "core/path_zone.h"
#include "path_meshes.h"
#include "path_zones.h"
#include "terrain_area.h"

using namespace godot;

namespace sc {
struct PathBanks;
struct RiverSim;
struct StepMark;
}
class GroundDisplacement;
struct PathMeshJob;
class RiverSound;
class RiverSpray;
class RiverCurtain;
class RiverSoundMarker;

// D3: a road or river. An open centre line, edited in the viewport like a TerrainArea (same editor, same draping);
// child of a TerrainScatter, which carves and paints it through its terrain changes (F1): moving or deleting the path
// heals the old trench. Paths are applied in scene-tree order; where two overlap, the later one wins (road over river
// = a ford). Layers react to paths with ScatterLayer.path_rule.
// What a path does to one scatter layer around it (TerrainPath.layer_rules), like a layer's avoid rules: add one per
// layer that should behave differently near this path. Distances are from the path's edge (a river's channel edge).
class ScatterPathRule : public Resource {
	GDCLASS(ScatterPathRule, Resource);

public:
	String layer_name;
	int rule = 0; // 0 Keep away, 1 Grow near, 2 Only on path, 3 Ignore
	float range = 2.f; // m from the edge
	float falloff = 3.f; // m beyond range
	int64_t owner_path_id = 0; // weak link to the path holding it: layer_name becomes a dropdown of the layers it reaches

	void set_layer_name(const String &v) { layer_name = v; emit_changed(); }
	String get_layer_name() const { return layer_name; }
	void set_rule(int v) { rule = v; emit_changed(); notify_property_list_changed(); }
	int get_rule() const { return rule; }
	void set_range(float v) { range = v; emit_changed(); }
	float get_range() const { return range; }
	void set_falloff(float v) { falloff = v; emit_changed(); }
	float get_falloff() const { return falloff; }

	ScatterPathRule();
	void update_label();

protected:
	String auto_label;
	static void _bind_methods();
	void _validate_property(PropertyInfo &p_property) const;
};

class TerrainPath : public TerrainArea {
	GDCLASS(TerrainPath, TerrainArea);
	friend class RiverSound;

private:
	int path_mode = 0; // 0 Road, 1 River, 2 Custom
	bool closed_loop = false;
	float width = 4.f; // flat part
	float shoulder_width = 3.f; // blends back into the terrain
	float depth = 0.f; // below the centre height, at the middle
	Ref<Curve> bank_curve; // across the path: depth fraction from the centre (left) to the edge (right)
	Ref<Curve> width_curve; // along the path: width multiplier from start (left) to end (right)
	int height_mode = 0; // 0 follow terrain smoothed, 1 follow curve (the points' own height)
	float smoothing_length = 20.f;
	int bed_shape = 1; // 0 Bowl (deepest in the middle), 1 Flat (a natural river bed; water spreads across it); bank_curve overrides
	bool keep_cliffs = true; // rivers, Follow terrain: the smoothing stops at cliffs, so they stay cliffs
	bool seat_low = true; // rivers, Follow terrain: on a side slope the bed sits as low as the ground at its downhill edge
	float bend_asymmetry = 1.f; // rivers: in bends the outer bank scours deep and steep, the inner one rises into a point bar
	float max_cut = 3.f; // P5: the smoothed centre stays within this of the ground below it (Follow terrain)
	float bank_angle = 40.f; // P5: degrees; the ground beside the path is never steeper (0 = off)
	float steep_narrowing = 0.f; // P5: narrower on steep stretches (rivers: rapids)
	bool downhill = false; // rivers: the centre never rises along the path
	// Stepped bed (rivers): reaches almost flat, the drop gathered into falls with plunge pools (pool and drop)
	bool bed_steps = false;
	float step_reach_slope = 1.f; // %: the steepest a reach runs between falls
	float step_max_height = 1.5f; // m: the tallest automatic fall
	float step_min_height = 0.3f; // m: smaller drops stay in the reach (a riffle)
	float step_spacing = 0.f; // m between falls at the least; 0 = 3 x the width
	float step_pool_depth = 0.5f; // plunge pool below a fall: this x the fall's height deeper
	float step_width = -1.f; // m beyond the channel's edge the steps reach (then the shoulder follows the slope); < 0 = all
	// the carve's last stepped bed (main thread, from build_path_def): pools per 1 m sample, and the falls for the viewport
	mutable std::vector<float> step_pools;
	mutable PackedVector3Array step_fall_marks; // world position of each fall's lip
	mutable PackedFloat32Array step_fall_heights;
	bool carve = true;
	PackedInt32Array center_textures, shoulder_textures;
	PackedInt32Array side_textures; // Phase 4: the sloped sides between the bed and the shoulder
	float side_strength = 1.f;
	float side_slope = 30.f; // degrees
	float side_width = 1.f; // m beyond the channel's edge (0: inside the channel only)
	float side_noise = 0.5f;
	float side_noise_scale = 2.f; // m
	float side_height = 0.f; // m above the bed's bottom (0: no limit)
	float paint_strength = 1.f;
	float shoulder_strength = 0.7f;
	float center_falloff = 1.5f;
	float edge_noise = 0.3f;
	float edge_noise_scale = 4.f;
	float blend_noise = 0.25f;
	float mix_scale = 2.5f;
	// rivers (and water meshes): the terrain under the water and a band above it gets wet (darker, glossier) through the
	// colour map. The band: how high above the water the banks stay wet (m); 0 = automatic (soil, rapids, falls' spray)
	float bank_wetness = 1.f; // 0..1, 0 = off
	float wet_band_height = 0.f;
	float clearance = 1.f;
	float edge_density = 0.f;
	float edge_scale = 0.5f;
	// ScatterPathRule per layer that behaves differently near this path; the others follow their own path_rule
	Array layer_rules;
	int rules_change = 0; // (in the tree) 1 changed, 2 which layers grow only near / on paths changed, 4 names other nodes' layers
	std::set<String> rules_restricting; // the layers the rules make grow only near / on paths, as last seen
	bool rules_other_nodes = false;
	void rules_updated();
	void on_rule_changed() { rules_updated(); }
	// width per point (adds to width x width_curve, in metres)
	PackedFloat32Array point_width_offsets; // one per curve point; missing = 0
	PackedInt32Array point_handle_modes; // P2: one per curve point (HandleMode); missing = from the point's tangents
	PackedFloat32Array point_banks[4]; // PointBank: one per curve point; < 0 or missing = the path's own bank_angle / shoulder_width
	PackedFloat32Array point_depth_offsets; // P8: one per curve point, m deeper (+) or shallower (-); missing = 0
	PackedInt32Array point_steps; // one per curve point (StepMode); missing = Auto
	// a Fall point's own fall: height, plunge pool depth and length (m), one per curve point; < 0 or missing = automatic
	PackedFloat32Array point_fall_heights, point_pool_depths, point_pool_lengths;
	// a Fall point's waterfall (river_curtain.h): throw, width (m), break-up, mist, rocks (x), one per curve point; < 0 or
	// missing = automatic
	PackedFloat32Array point_fall_throws, point_fall_widths, point_fall_breakups, point_fall_mists, point_fall_rocks, point_fall_thicknesses;
	PackedFloat32Array point_fall_core_sheets, point_fall_shell_sheets, point_fall_strand_sheets;
	PackedFloat32Array point_flow_speeds; // one per curve point: the current's speed there (1 = normal); < 0 or missing = 1
	// Curling: two octaves of world-space curl noise distort the whole shape. Each bank
	// is pushed sideways by the flow where it lies, so the channel meanders and its banks swirl. amount: m (0 = off).
	float curl_1_amount = 0.f;
	float curl_1_tiling = 60.f; // m: size of the swirls
	float curl_2_amount = 0.f;
	float curl_2_tiling = 15.f;
	// E1: road / water surface mesh, built from the final (carved) terrain after every scatter run
	int mesh_type = 0; // 0 None, 1 Road surface, 2 Water surface
	Ref<Material> mesh_material; // empty = a plain default (grey road, see-through blue water)
	float mesh_offset = 0.04f; // road: above the ground, against z-fighting
	float water_level = 1.f; // water: above the river bed (the carved centre)
	float mesh_extra_width = 0.3f; // road: beyond the flat width; water: under the banks
	float mesh_spacing = 1.f; // metres along the path between rows
	int mesh_cross_segments = 6;
	float uv_scale = 4.f; // metres along the path per texture repeat
	bool mesh_cast_shadows = true;
	// P3: this river's look, passed to the water shader as instance uniforms (multipliers: 1 = the material's value)
	int water_preset = 0; // 0 Material, 1 Clear stream, 2 Turquoise, 3 Green river, 4 Dark forest creek, 5 Muddy, 6 Custom
	Vector3 water_absorption = Vector3(0.42f, 0.11f, 0.075f);
	Color water_scatter_color = Color(0.035f, 0.11f, 0.095f);
	float water_turbidity = 0.8f;
	int water_flow_direction = 0; // 0 Downstream (drawing direction), 1 Upstream
	float water_flow_speed = 1.f;
	float water_flow_turn = 0.f;
	float water_wave_strength = 1.f;
	float water_wave_size = 1.f;
	float water_foam = 1.f;
	float water_rapids = 1.f;
	float water_fall_speed = 1.f; // F7: multiplier on how fast water is drawn where it drops (steps, chutes, falls)
	float water_foam_lifetime = 5.f; // s: how long foam the current carries lasts after the water broke (F1)
	Ref<PackedScene> water_spray_scene; // the user's own spray effect, placed where the water sprays (none: the addon's mist); river_spray.h
	bool water_spray = true; // spray at all (with no scene of your own: the addon's waterfall mist)
	Ref<Material> water_fall_material; // the Fall points' waterfalls (none: the addon's river_fall material)
	Ref<Material> water_fall_foam_material; // the foam where they land (none: the addon's river_fall_foam material)
	Ref<PackedScene> water_fall_mist_scene; // the spray where they land (none: water_spray_scene, or the addon's mist)
	float water_spray_spacing = 4.f; // m between the copies
	float water_refraction = 1.333f; // index of refraction (was a multiplier before W1)
	float water_reflectivity = 1.f;
	float water_caustics = 1.f;
	float water_shore_softness = 1.f;
	int water_debug_view = 0; // 0 Off, 1 Flow direction, 2 Speed, 3 Depth, 4 Foam, 5 Steepness (editor only, not saved)
	// live interaction (a running game): what is in this node group pushes the water around (river_live.h)
	StringName live_group = "river_interact";
	float live_strength = 1.f; // 0 = off
	float live_obstacle_strength = 0.25f; // the rocks of sim_obstacle_group: how hard they stir the live water (0 = not)
	float live_fall_strength = 1.f; // the waterfalls (Waterfall points): how hard their water hitting the pool stirs it (0 = not)
	bool live_in_editor = true; // also in the editor's 3D view
	float live_radius = 25.f; // m around the camera, whichever way it looks
	float live_distance = 60.f; // m ahead of the camera
	float water_displacement = 1.f; // how much of Terrain3D's displacement the water counts as ground (0 = none, 1 = as drawn)
	// sound (water meshes, river_sound.h): empty slots play nothing
	Ref<AudioStream> sound_calm, sound_rapids, sound_fall, sound_splash, sound_wade, sound_exit;
	float sound_volume_db = 0.f; // all of them
	StringName sound_bus = "Master";
	bool sound_in_editor = false; // also in the editor's 3D view
	// per kind: volume (dB, on top of sound_volume_db), range (m, silent beyond) and size (m, full loudness within);
	// range and size 0 = automatic (river_sound_reach)
	float sound_calm_volume_db = 0.f, sound_calm_range = 0.f, sound_calm_size = 0.f;
	float sound_rapids_volume_db = 0.f, sound_rapids_range = 0.f, sound_rapids_size = 0.f;
	float sound_fall_volume_db = 0.f, sound_fall_range = 0.f, sound_fall_size = 0.f;
	float sound_splash_volume_db = 0.f, sound_wade_volume_db = 0.f, sound_exit_volume_db = 0.f;
	float sound_interact_range = 0.f, sound_interact_size = 0.f; // splash, wading, climbing out; 0 = from the body's size
	// where the automatic sounds sit: above the water (m), toward the left bank (+, m; drawing direction) and how fast
	// calm and rapids slide along with the listener (1/s, 0 = at once)
	float sound_height = 0.f, sound_bank_offset = 0.f, sound_follow_speed = 3.f;
	PackedFloat32Array point_sound_modes; // one per curve point (sc::RiverSoundMode); < 0 or missing = Auto
	uint32_t sound_version = 0; // counts changes of the point sound modes
	std::unique_ptr<RiverSound> sound;
	std::unique_ptr<RiverSpray> spray;
	std::unique_ptr<RiverCurtain> curtain;
	// the terrain's displacement as the waterfalls read it (reading it decodes the terrain's textures: kept, and made again
	// only when its signature changes)
	std::shared_ptr<GroundDisplacement> fall_disp;
	String fall_disp_sig;
	std::vector<sc::FallSpec> fall_specs() const; // the Fall points' waterfalls, as set
	void update_waterfalls(); // the waterfalls at the Fall points (before the water mesh is shown: it is cut at them)
	void update_spray(); // the spray, where the water sprays and where the waterfalls land
	Ref<PackedScene> spray_scene_used() const; // yours, or the addon's mist; null: no spray
	mutable Ref<PackedScene> default_spray; // the addon's mist, once loaded (a member: a static one outlives the engine)
	mutable bool default_spray_tried = false;
	RiverSound *ensure_sound();
	void sound_changed();
	std::unique_ptr<GroundDisplacement> make_displacement() const;
	void push_water_params();
	void push_fall_params(); // the waterfall's water: the river's colour and index of refraction
	Ref<Material> surface_material();
	// P4: river simulation. The simulated mesh replaces the fixed-level one until cleared; it is kept (and flagged out of
	// date) when the path or terrain changes, instead of flashing back.
	float sim_discharge = 0.f; // m3/s; 0 = from the channel (width x water_level x 0.8 m/s)
	int sim_quality = 1; // 0 Draft, 1 Normal, 2 High: cells across the river
	float sim_resolution = 0.f; // m per cell; 0 = from sim_quality
	float sim_corridor = 6.f; // m simulated beyond the banks
	float sim_max_time = 900.f;
	float sim_roughness = 0.f; // Manning's n; 0 = from the slope // simulated seconds at most
	bool sim_resimulate_on_change = false;
	// 
	int sim_solver = 0; // 0 GPU (CPU when there is none), 1 CPU
	int sim_smoothing_width = 2;
	float sim_smoothing_cutoff = 0.f; // 0 = smooth everything (water is smooth; a fall's steps showed as stairs)
	float sim_match_path_height = 0.f;
	float sim_remove_outside = 0.f;
	float sim_source_width = 1.f;
	bool sim_limit_climb = true; // nothing is drawn above the river's own level beside it
	StringName sim_obstacle_group; // meshes in this node group stand in the water
	float sim_obstacle_dilation = 0.f; // m: they count as this much wider
	// the live view while it runs
	bool sim_live_preview = true;
	float sim_live_speed = 30.f; // simulated seconds per second while previewing; 0 = as fast as it can
	bool sim_start_dry = true;
	Ref<ArrayMesh> live_mesh;
	uint64_t live_next_usec = 0;
	void update_live_mesh();
	void add_obstacles(sc::RiverSim &r_sim, const std::vector<uint8_t> &p_need) const;
	bool sim_active = false; // the mesh comes from a simulation
	String sim_signature; // what it was simulated for (path, settings, terrain along the line)
	float sim_spill = 0.f; // share of the inflow that overflowed the corridor
	PackedVector3Array sim_overflow_points;
	bool sim_stale = false;
	bool sim_in_master = false; // a branch whose simulated water is part of its main river's mesh
	String sim_message;
	PackedFloat32Array sim_levels; // the simulated water level along the centre line (1 m samples, when it ran)
	// P6: bank check, along the centre line every metre: is the water below both banks?
	struct BankSample {
		float x = 0.f, z = 0.f, nx = 0.f, nz = 0.f; // position and unit normal to the left
		float hw = 1.f; // half width
		float bed = 0.f, level = 0.f; // carved centre, water surface
		float crest[2] = { 0.f, 0.f }; // highest ground on the left / right within reach
		float edge[2] = { 0.f, 0.f }; // metres out from the centre where that crest is
	};
	std::vector<BankSample> bank;
	float bank_len = 0.f;
	uint32_t bank_version = 0; // counts every new report (river_sound.cpp follows it)
	struct SimJob;
	std::shared_ptr<SimJob> sim_job;
	int64_t sim_task = -1;
	void sim_task_run();
	static bool run_gpu(SimJob &J); // false: not possible (or it failed), J.note says why
	static void run_cpu(SimJob &J);
	void finish_simulation();
	// only the part of a shared simulation that member p_me's mesh shows (SimJob::mesh_owner)
	void build_sim_mesh(const SimJob &p_job, int p_me);
	struct SimGrid;
	struct SimField;
	void sim_field(const SimGrid &A, const std::vector<int> &p_samples, std::vector<std::vector<float>> &r_level, SimField &F) const;
	std::shared_ptr<SimJob> last_job; // the last result, while it is in memory: settings of the mesh alone need no new run
	int last_index = 0;
	void apply_sim_result(const SimJob &p_job, int p_index);
	std::vector<TerrainPath *> river_group();
	// a new branch with this path's settings, not in the tree yet: its points are in p_points (world)
	TerrainPath *make_branch(const PackedVector3Array &p_points) const;
	void add_branch_node(TerrainPath *p_branch, bool p_select); // one undo step
	// the main river's centre line, half widths (fixed-level water of a branch stops at its edge)
	void parent_channel(PackedVector3Array &r_cl, std::vector<float> &r_hw) const;
	String compute_sim_signature() const;
	Ref<ArrayMesh> surface_mesh; // saved with the scene, so a game needs no rebuild
	// 0.9.0: with a data folder the surface mesh is saved as <data folder>/scatter_mesh_<area_uid>.res, and the scene
	// refers to it as an external resource (a simulated river's grid is about 0.5 MB of scene text). Godot loads it with
	// the scene, in the editor and in a game, and an export takes it along as a dependency. The file has no material: the
	// path's own is set on the mesh when it is loaded (a material kept in the scene must not be copied into the file).
	Ref<ArrayMesh> mesh_written; // the mesh last written to its file (unchanged since: nothing to write)
	void write_mesh_file();
	void ensure_area_uid(); // the id this path's files are named after
	// Meshes bent along the path (path_meshes.cpp): what is built is drawn through the RenderingServer, like the surface mesh
	Array path_meshes; // ScatterPathMesh
	Ref<ScatterPathMeshData> path_mesh_data, path_mesh_written; // built; as last written to its file
	struct PathMeshShown {
		RID instance, body, shape;
		std::vector<Ref<Material>> materials;
	};
	std::vector<PathMeshShown> path_meshes_shown;
	bool path_meshes_queued = false;
	Dictionary path_mesh_stats;
	struct PathMeshJob *path_mesh_job = nullptr; // while it is built
	void run_path_mesh_part(int p_index); // (worker threads)
	void queue_path_meshes();
	// Zones (path_zones.cpp)
	Array zones; // ScatterPathZone
	PackedStringArray zone_names_shown; // what the dropdowns list
	static uint32_t zones_epoch; // counts what can change any path's zones: a path, a lake or a zone's filter changed
	mutable std::map<std::pair<String, int>, sc::zone::Spans> zone_cache;
	mutable uint32_t zone_cache_epoch = 0;
	mutable std::vector<double> zone_arc; // m along the centre line at each of its points
	uint64_t layer_zones_used = 0; // layer_zones_key when its layers were last placed (0 = not yet)
	const sc::zone::Spans &zone_spans(const String &p_zone, int p_side) const;
	double share_along(const Vector3 &p_position, float &r_beside) const;
	uint64_t layer_zones_key(PathZones &r_zones) const;
	void on_zone_changed();
	uint64_t zone_marks_key = ~0ull, zone_marks_usec = 0, zone_marks_cost = 0;
	bool zone_marks_due = false;
	bool quick_path_meshes = false; // rebuild_path_meshes makes the quick version (preview_path_meshes)
	int64_t path_mesh_quick = 0; // what the shown quick version was built from (0 = the finished ones are shown)
	uint64_t path_mesh_built_usec = 0;
	double path_mesh_ms = 0.0, path_mesh_full_ms = -1.0; // what the last build took, and the last finished one (-1 = none yet)
	void tick_path_meshes();
	void free_path_meshes();
	void show_path_meshes();
	void update_path_mesh_visibility();
	void write_path_mesh_file();
	void restore_mesh_material();
	void fill_default_materials(); // a river's empty material slots get their own copies of the addon's materials
	// drawn straight through the RenderingServer, not by a child MeshInstance3D: a child would make the editor draw its
	// orange selection box around the whole mesh whenever the path is selected
	RID mesh_instance;
	Ref<ArrayMesh> lake_shown; // surface_mesh where it meets lakes: brought to their level and faded out over them (not saved)
	uint64_t lake_shown_key = 0;
	Ref<ArrayMesh> mesh_over_lakes(const Ref<ArrayMesh> &p_mesh);
	std::vector<TerrainArea *> lakes_near() const;
	// Branches that aren't simulated with their main river (core/river_join.h): their water comes to the main water's
	// surface and fades out over it.
	struct WaterGeometry { // a drawn water mesh's arrays
		std::vector<float> pos;
		std::vector<int> index;
		PackedVector3Array normal;
		PackedFloat32Array tangent, custom0, custom1;
		PackedColorArray color;
	};
	Ref<ArrayMesh> water_drawn; // what is drawn of this river's water (null: nothing)
	uint64_t water_drawn_told = 0; // ... as its branches know it
	std::shared_ptr<const WaterGeometry> water_geometry; // of water_drawn, read when a branch needs it
	Ref<ArrayMesh> join_shown; // this branch's mesh over its main river (not saved)
	uint64_t join_over = 0, join_of = 0; // the two meshes it was made from
	uint64_t built_beside = 0; // the main river's mesh surface_mesh was built to meet
	float join_gap = 0.f; // m its own surface lies under the main one where they meet
	float built_gap = 0.f; // ... when surface_mesh was built
	uint64_t mesh_built_from = 0; // mesh_inputs of the last rebuild_surface_mesh (0 = none, or a preview)
	bool mesh_built = false; // ... and whether it made a mesh
	uint64_t mesh_inputs() const;
	void build_surface_mesh();
	int join_wait = 0; // changes of the main water not yet followed
	std::shared_ptr<const WaterGeometry> get_water_geometry();
	Ref<ArrayMesh> mesh_over_main(const Ref<ArrayMesh> &p_mesh);
	void main_water_changed();
	void follow_main_water();
	Ref<Material> default_material[3];
	void ensure_mesh_node();
	bool preview_build = false; // P6: a quick mesh while dragging (no carve yet): water from the uncarved ground
	Dictionary sim_snapshot() const; // P6: the stored simulation result, for undo
	void commit_sim_change(const String &p_action, const Dictionary &p_before);
	void free_mesh_instance();
	void show_mesh();
	void on_mesh_setting_changed();

	void set_curve_slot(Ref<Curve> &r_slot, const Ref<Curve> &p_value);
	void on_sub_changed() { notify_changed(); }

protected:
	static void _bind_methods();
	void _validate_property(PropertyInfo &p_property) const;
	void _notification(int p_what);

public:
	// P2: how a point's two handles behave
	enum HandleMode {
		HANDLE_AUTO = 0, // follow the neighbours (a third of the way to each), updated when they move
		HANDLE_ALIGNED = 1, // dragged by hand; both sides stay in line, each keeps its own length
		HANDLE_FREE = 2, // each side on its own (a bend with a corner)
		HANDLE_SHARP = 3, // no handles
	};
	TerrainPath();

	float get_bounds_margin() const override;
	bool auto_drape() const override { return height_mode == 0; }

#define SP_PROP(T, N) \
	void set_##N(T v) { N = v; notify_changed(); update_gizmos(); } \
	T get_##N() const { return N; }
	void set_path_mode(int v);
	int get_path_mode() const { return path_mode; }
	// A path that ends where it starts (a wall round a yard, a ring road). Not for rivers and water: they run downhill.
	void set_closed_loop(bool v);
	bool get_closed_loop() const { return closed_loop; }
	bool can_loop() const { return path_mode != 1 && mesh_type != 2; }
	bool is_loop() const { return path_node && !is_open_line(); }
	SP_PROP(float, width)
	SP_PROP(float, shoulder_width)
	SP_PROP(float, depth)
	void set_keep_cliffs(bool v) { keep_cliffs = v; notify_changed(); }
	bool get_keep_cliffs() const { return keep_cliffs; }
	void set_seat_low(bool v) { seat_low = v; notify_changed(); }
	bool get_seat_low() const { return seat_low; }
	void set_height_mode(int v);
	int get_height_mode() const { return height_mode; }
	void set_smoothing_length(float v) { smoothing_length = v; notify_changed(); update_gizmos(); }
	float get_smoothing_length() const { return smoothing_length; }
	float use_smoothing_length() const { return smoothing_length; }
	void set_bed_shape(int v) { bed_shape = v; notify_changed(); update_gizmos(); }
	int get_bed_shape() const { return bed_shape; }
	int use_bed_shape() const { return bed_shape; }
	void set_bend_asymmetry(float v) { bend_asymmetry = v; notify_changed(); update_gizmos(); }
	float get_bend_asymmetry() const { return bend_asymmetry; }
	void set_max_cut(float v) { max_cut = v; notify_changed(); update_gizmos(); }
	float get_max_cut() const { return max_cut; }
	float use_max_cut() const { return max_cut; }
	void set_bank_angle(float v) { bank_angle = v; notify_changed(); update_gizmos(); }
	float get_bank_angle() const { return bank_angle; }
	float use_bank_angle() const { return bank_angle; }
	void set_steep_narrowing(float v) { steep_narrowing = v; notify_changed(); update_gizmos(); }
	float get_steep_narrowing() const { return steep_narrowing; }
	float use_steep_narrowing() const { return steep_narrowing; }
	// P5: metres beyond the shoulder that the laid-back bank (bank_angle) may reach; 0 when bank_angle is off
	float path_slope_reach() const;
	float get_slope_reach() const; // the furthest, points with their own bank angle included
	// The ground beside the path at a point, per side: its bank angle (degrees, 0 = no limit) and shoulder width (m)
	enum PointBank { BANK_ANGLE_LEFT = 0, BANK_ANGLE_RIGHT = 1, BANK_SHOULDER_LEFT = 2, BANK_SHOULDER_RIGHT = 3, BANK_COUNT = 4 };
	static constexpr float POINT_BANK_REACH = 40.f; // m: a point's own bank angle may spread its side this far beyond the shoulder
	float get_point_bank(int p_index, int p_which) const; // -1 = the path's own
	float get_point_bank_used(int p_index, int p_which) const;
	void set_point_bank(int p_index, int p_which, float p_value);
	bool has_point_banks(int p_from = 0) const; // any point with its own (from this PointBank on)
	float widest_shoulder() const;
	bool banks_along(int p_count, std::vector<sc::PathBanks> &r_out) const; // false: no point has its own
	float get_point_bank_angle(int p_index, int p_side) const { return get_point_bank_used(p_index, p_side == 2 ? BANK_ANGLE_RIGHT : BANK_ANGLE_LEFT); }
	void set_point_bank_angle(int p_index, int p_side, float p_degrees) { set_point_bank(p_index, p_side == 2 ? BANK_ANGLE_RIGHT : BANK_ANGLE_LEFT, p_degrees); }
	float get_point_shoulder_width(int p_index, int p_side) const { return get_point_bank_used(p_index, p_side == 2 ? BANK_SHOULDER_RIGHT : BANK_SHOULDER_LEFT); }
	void set_point_shoulder_width(int p_index, int p_side, float p_width) { set_point_bank(p_index, p_side == 2 ? BANK_SHOULDER_RIGHT : BANK_SHOULDER_LEFT, p_width); }
	void set_point_banks_array(int p_which, const PackedFloat32Array &v);
#define SP_POINT_BANKS(NAME, WHICH) \
	void set_##NAME(const PackedFloat32Array &v) { set_point_banks_array(WHICH, v); } \
	PackedFloat32Array get_##NAME() const { return point_banks[WHICH]; }
	SP_POINT_BANKS(point_bank_angles_left, BANK_ANGLE_LEFT)
	SP_POINT_BANKS(point_bank_angles_right, BANK_ANGLE_RIGHT)
	SP_POINT_BANKS(point_shoulder_widths_left, BANK_SHOULDER_LEFT)
	SP_POINT_BANKS(point_shoulder_widths_right, BANK_SHOULDER_RIGHT)
	void set_downhill(bool v) { downhill = v; notify_changed(); update_gizmos(); }
	bool get_downhill() const { return downhill; }
	bool use_downhill() const { return downhill; }
	void set_bed_steps(bool v) { bed_steps = v; notify_property_list_changed(); notify_changed(); update_gizmos(); }
	bool get_bed_steps() const { return bed_steps; }
	SP_PROP(float, step_reach_slope)
	SP_PROP(float, step_max_height)
	SP_PROP(float, step_min_height)
	SP_PROP(float, step_spacing)
	SP_PROP(float, step_pool_depth)
	SP_PROP(float, step_width)
	SP_PROP(bool, carve)
	SP_PROP(PackedInt32Array, center_textures)
	SP_PROP(PackedInt32Array, shoulder_textures)
	SP_PROP(PackedInt32Array, side_textures)
	SP_PROP(float, side_strength)
	SP_PROP(float, side_slope)
	SP_PROP(float, side_width)
	SP_PROP(float, side_noise)
	SP_PROP(float, side_noise_scale)
	SP_PROP(float, side_height)
	SP_PROP(float, paint_strength)
	SP_PROP(float, bank_wetness)
	SP_PROP(float, wet_band_height)
	bool uses_wetness() const { return bank_wetness > 0.f && (path_mode == 1 || mesh_type == 2); }
	SP_PROP(float, shoulder_strength)
	SP_PROP(float, center_falloff)
	SP_PROP(float, edge_noise)
	SP_PROP(float, edge_noise_scale)
	SP_PROP(float, blend_noise)
	SP_PROP(float, mix_scale)
	SP_PROP(float, clearance)
	SP_PROP(float, edge_density)
	SP_PROP(float, edge_scale)
	void set_layer_rules(const Array &v);
	Array get_layer_rules() const { return layer_rules; }
	// Whether it changes the terrain (height, textures or wet banks). One that doesn't only carries meshes and keeps
	// plants clear of it.
	bool changes_ground() const { return get_enabled() && (carve || !center_textures.is_empty() || !shoulder_textures.is_empty() || !side_textures.is_empty() || uses_wetness()); }
	int take_rules_change() {
		const int f = rules_change;
		rules_change = 0;
		return f;
	}
	float rules_reach() const; // m beyond the edge the layer rules reach
	PackedStringArray get_path_layer_choices() const; // the layers layer_rules can name: this node's, and later nodes' as "<node>/<layer>"
#undef SP_PROP
	void set_curl_1_amount(float v);
	float get_curl_1_amount() const { return curl_1_amount; }
	void set_curl_1_tiling(float v);
	float get_curl_1_tiling() const { return curl_1_tiling; }
	void set_curl_2_amount(float v);
	float get_curl_2_amount() const { return curl_2_amount; }
	void set_curl_2_tiling(float v);
	float get_curl_2_tiling() const { return curl_2_tiling; }
	// Metres along the line of every curve point, never going backwards; on a loop one more, the first point again.
	std::vector<float> point_distances() const;
	bool has_curl() const { return curl_1_amount > 0.f || curl_2_amount > 0.f; }
	void set_point_width_offsets(const PackedFloat32Array &v);
	PackedFloat32Array get_point_width_offsets() const { return point_width_offsets; }
	// Width offset of curve point p_index in metres (+ wider, - narrower).
	float get_point_width_offset(int p_index) const;
	void set_point_width_offset(int p_index, float p_offset);
	// Full width of the flat part at n evenly spaced samples along the line, the same samples as get_centerline with
	// n points: width x width_curve + the points' offsets (blended between points), changed by the curling; at least 0.1.
	std::vector<float> widths_along(int p_count) const;
private:
	// the curve itself, n samples (world space), and its widths before the curling
	PackedVector3Array raw_centerline(int p_count) const;
	std::vector<float> base_widths_along(int p_count) const;
	// Curling: moves the samples sideways and changes their widths in place (r_shift: each sample's sideways move, m,
	// along the left normal). Faded out near both ends, so the ends stay where they were placed (joins, lakes).
	void apply_curl(PackedVector3Array &r_cl, std::vector<float> &r_w, std::vector<float> *r_shift = nullptr) const;
	float curl_reach() const; // the farthest a bank can move, m
public:
	// Full width at curve point p_index, and where it sits: world position, unit normal in XZ (to the right edge side).
	bool point_frame(int p_index, Vector3 &r_world, Vector2 &r_normal, float &r_width) const;

	// E1 surface mesh
	void set_mesh_type(int v);
	int get_mesh_type() const { return mesh_type; }
	void set_mesh_material(const Ref<Material> &v);
	Ref<Material> get_mesh_material() const { return mesh_material; }
#define SP_MESH_PROP(T, N) \
	void set_##N(T v) { N = v; on_mesh_setting_changed(); } \
	T get_##N() const { return N; }
	SP_MESH_PROP(float, mesh_offset)
	void set_water_level(float v); // also moves the wet bank line (bank_wetness)
	float get_water_level() const { return water_level; }
	void set_mesh_extra_width(float v);
	float get_mesh_extra_width() const { return mesh_extra_width; }
	// Road mesh: how far beyond the path's width its ground is kept flat, so the shoulder never cuts through the mesh.
	float road_flat_reach() const;
	SP_MESH_PROP(float, mesh_spacing)
	SP_MESH_PROP(int, mesh_cross_segments)
	SP_MESH_PROP(float, uv_scale)
	SP_MESH_PROP(bool, mesh_cast_shadows)
	SP_MESH_PROP(float, water_displacement)
#undef SP_MESH_PROP
	// P3 water look
	void set_water_preset(int v);
	int get_water_preset() const { return water_preset; }
	void set_water_flow_direction(int v);
	int get_water_flow_direction() const { return water_flow_direction; }
#define SP_WATER_PROP(T, N) \
	void set_##N(T v) { N = v; push_water_params(); } \
	T get_##N() const { return N; }
	SP_WATER_PROP(Vector3, water_absorption) // before 0.9: one Vector3 (x red, y green, z blue); hidden, still loaded
	// the same absorption as three sliders, one per colour (per metre of water)
	void set_water_absorption_red(float v) { water_absorption.x = v; push_water_params(); }
	float get_water_absorption_red() const { return water_absorption.x; }
	void set_water_absorption_green(float v) { water_absorption.y = v; push_water_params(); }
	float get_water_absorption_green() const { return water_absorption.y; }
	void set_water_absorption_blue(float v) { water_absorption.z = v; push_water_params(); }
	float get_water_absorption_blue() const { return water_absorption.z; }
	SP_WATER_PROP(Color, water_scatter_color)
	SP_WATER_PROP(float, water_turbidity)
	SP_WATER_PROP(float, water_flow_speed)
	SP_WATER_PROP(float, water_flow_turn)
	SP_WATER_PROP(float, water_wave_strength)
	SP_WATER_PROP(float, water_wave_size)
	SP_WATER_PROP(float, water_foam)
	SP_WATER_PROP(float, water_rapids)
	SP_WATER_PROP(float, water_foam_lifetime)
	SP_WATER_PROP(float, water_fall_speed)
	void set_water_spray_scene(const Ref<PackedScene> &v);
	Ref<PackedScene> get_water_spray_scene() const { return water_spray_scene; }
	void set_water_spray_spacing(float v);
	float get_water_spray_spacing() const { return water_spray_spacing; }
	Dictionary get_spray_stats() const; // instances, points, strengths (empty without a spray scene)
	void set_water_spray(bool v);
	bool get_water_spray() const { return water_spray; }
	void set_water_fall_material(const Ref<Material> &v);
	Ref<Material> get_water_fall_material() const { return water_fall_material; }
	void set_water_fall_foam_material(const Ref<Material> &v);
	Ref<Material> get_water_fall_foam_material() const { return water_fall_foam_material; }
	void set_water_fall_mist_scene(const Ref<PackedScene> &v);
	Ref<PackedScene> get_water_fall_mist_scene() const { return water_fall_mist_scene; }
	void set_water_fall_rocks(const Array &v);
	Array get_water_fall_rocks() const { return Array(); }
	void set_water_fall_rock_size(float v);
	float get_water_fall_rock_size() const { return 1.5f; }
	Dictionary get_waterfall_stats() const; // points, lips, drops, widths, throws, triangles, rocks
	SP_WATER_PROP(float, water_refraction)
	SP_WATER_PROP(float, water_reflectivity)
	SP_WATER_PROP(float, water_caustics)
	SP_WATER_PROP(float, water_shore_softness)
	SP_WATER_PROP(int, water_debug_view)
#undef SP_WATER_PROP
	void set_live_group(const StringName &v) { live_group = v; }
	StringName get_sim_obstacle_group_name() const { return sim_obstacle_group; }
	StringName get_live_group() const { return live_group; }
	void set_live_strength(float v);
	float get_live_strength() const { return live_strength; }
	void set_live_obstacle_strength(float v) { live_obstacle_strength = std::max(0.f, v); }
	float get_live_obstacle_strength() const { return live_obstacle_strength; }
	void set_live_fall_strength(float v) { live_fall_strength = std::max(0.f, v); }
	float get_live_fall_strength() const { return live_fall_strength; }
	void set_live_in_editor(bool v);
	bool get_live_in_editor() const { return live_in_editor; }
	void set_live_radius(float v) { live_radius = std::max(0.f, v); }
	float get_live_radius() const { return live_radius; }
	void set_live_distance(float v) { live_distance = std::max(0.f, v); }
	float get_live_distance() const { return live_distance; }
#define SP_SOUND_PROP(T, N) \
	void set_##N(const T &v) { N = v; sound_changed(); } \
	T get_##N() const { return N; }
	SP_SOUND_PROP(Ref<AudioStream>, sound_calm)
	SP_SOUND_PROP(Ref<AudioStream>, sound_rapids)
	SP_SOUND_PROP(Ref<AudioStream>, sound_fall)
	SP_SOUND_PROP(Ref<AudioStream>, sound_splash)
	SP_SOUND_PROP(Ref<AudioStream>, sound_wade)
	SP_SOUND_PROP(Ref<AudioStream>, sound_exit)
	SP_SOUND_PROP(StringName, sound_bus)
#undef SP_SOUND_PROP
	void set_sound_volume_db(float v) { sound_volume_db = v; }
	float get_sound_volume_db() const { return sound_volume_db; }
#define SP_SOUND_NUM(N) \
	void set_##N(float v) { N = v; update_sound_gizmos(); } \
	float get_##N() const { return N; }
	SP_SOUND_NUM(sound_calm_volume_db)
	SP_SOUND_NUM(sound_calm_range)
	SP_SOUND_NUM(sound_calm_size)
	SP_SOUND_NUM(sound_rapids_volume_db)
	SP_SOUND_NUM(sound_rapids_range)
	SP_SOUND_NUM(sound_rapids_size)
	SP_SOUND_NUM(sound_fall_volume_db)
	SP_SOUND_NUM(sound_fall_range)
	SP_SOUND_NUM(sound_fall_size)
	SP_SOUND_NUM(sound_splash_volume_db)
	SP_SOUND_NUM(sound_wade_volume_db)
	SP_SOUND_NUM(sound_exit_volume_db)
	SP_SOUND_NUM(sound_interact_range)
	SP_SOUND_NUM(sound_interact_size)
	SP_SOUND_NUM(sound_height)
	SP_SOUND_NUM(sound_bank_offset)
	SP_SOUND_NUM(sound_follow_speed)
#undef SP_SOUND_NUM
	// A kind's (sc::RiverSoundKind) size and range: the set ones, else automatic (p_scale: the river's half width, or a
	// fall's height). Its volume in dB.
	void sound_reach(int p_kind, float p_scale, float &r_size, float &r_range) const;
	float sound_kind_volume_db(int p_kind) const;
	void update_sound_gizmos(); // the sound markers' circles follow
	// per curve point: sc::RiverSoundMode (Auto, Calm, Rapids, Fall, Silent)
	int get_point_sound_mode(int p_index) const;
	void set_point_sound_mode(int p_index, int p_mode);
	void set_point_sound_modes(const PackedFloat32Array &v) { point_sound_modes = v; sound_version++; }
	PackedFloat32Array get_point_sound_modes() const { return point_sound_modes; }
	void sound_modes_along(int p_count, std::vector<int> &r_modes, std::vector<float> &r_fall_heights) const;
	// A RiverSoundMarker on the water near p_world, of the kind the water makes there; selected, one undo step.
	RiverSoundMarker *add_sound_marker(const Vector3 &p_world);
	void set_sound_in_editor(bool v) { sound_in_editor = v; }
	bool get_sound_in_editor() const { return sound_in_editor; }
	// The water of this river at a world position: in_water, level, depth (m), current (m/s, Vector3). Water meshes only.
	Dictionary get_water_at(const Vector3 &p_position);
	// Lakes (TerrainArea mode Lake)
	std::vector<sc::LakeMouth> mouths_in(const sc::LakeShape &p_shape) const; // where it runs in or out, with its speed
	void lakes_changed(); // a lake it meets came, went or changed
	Ref<Material> get_water_material() { return surface_material(); }
	static void preset_look(int p_preset, Vector3 &r_absorption, Vector3 &r_scatter, float &r_turbidity); // as the shader takes them
	void water_look(Vector3 &r_absorption, Vector3 &r_scatter, float &r_turbidity) const;
	void set_surface_mesh(const Ref<ArrayMesh> &v);
	Ref<ArrayMesh> get_surface_mesh() const { return surface_mesh; }
	const RiverCurtain *get_curtain() const { return curtain.get(); } // its waterfalls (null: none shown)
	String get_mesh_file_path() const; // "" without a data folder or id
	// Builds the surface mesh from the terrain as it is now (call after the carve is written). Clears it for mesh_type
	// None or a disabled path. TerrainScatter calls it at the end of every run and after undo / redo.
	void rebuild_surface_mesh();
	// The same when something it is built from has changed since the last time: the path, the ground along it, the lakes
	// and the main river it meets, the terrain's displacement.
	void update_surface_mesh();

	// P4 river simulation: runs on a worker thread; the mesh is replaced when it finishes. False (with a warning) when
	// it can't start. Sets mesh_type to Water surface if it isn't.
	bool start_simulation();
	// P6: a quick surface mesh while the path is being dragged (the carve follows later); not for simulated water.
	void preview_surface_mesh();
	// Meshes bent along the path, built from the terrain as it is now; nothing is done when nothing changed. TerrainScatter
	// calls it where it calls rebuild_surface_mesh.
	void set_path_meshes(const Array &v);
	Array get_path_meshes() const { return path_meshes; }
	void set_path_mesh_data(const Ref<ScatterPathMeshData> &v);
	Ref<ScatterPathMeshData> get_path_mesh_data() const { return path_mesh_data; }
	void rebuild_path_meshes();
	void update_moving_path_meshes();
	void queue_moving_path_meshes() { queue_path_meshes(); } // the path changed and no run follows
	void preview_path_meshes(); // quick, without LODs, while the path is being dragged
	bool shows_edges() const; // the editor draws the lines of the path's width
	// Crossings (ScatterPathMesh.at_crossings): a road or river makes openings in the meshes of the paths it crosses
	bool makes_openings() const { return get_enabled() && (changes_ground() || mesh_type != 0 || path_mode == 1); }
	// ScatterPathMesh.filters between two points: the points they name, start and end in turn. Part of the curve data, so
	// they stay on their points when one is added or deleted, and undo puts them back.
	PackedInt32Array get_stretch_points() const;
	void set_stretch_points(const PackedInt32Array &v);
	static PackedInt32Array moved_stretch_points(PackedInt32Array p_points, int p_index, bool p_added);
	bool opens_at_crossings() const;
	bool has_path_meshes() const { return !path_meshes.is_empty() || path_mesh_data.is_valid(); }
	void set_zones(const Array &v);
	Array get_zones() const { return zones; }
	PackedStringArray get_zone_names() const;
	PackedStringArray missing_zones() const;
	bool uses_rules() const; // something an older plugin doesn't know (plugin_version.h, 6)
	void rename_zone(const String &p_old, const String &p_new, const ScatterPathZone *p_zone); // what refers to it follows
	std::vector<Ref<ScatterPathFilter>> all_filters() const; // of its meshes and their modules, then of its zones
	float others_reach() const;
	// For scripts: metres along the centre line, from and to in turn; whether a place on the path is in a zone
	PackedFloat32Array get_zone_spans(const String &p_zone, int p_side = 3) const;
	bool is_in_zone(const String &p_zone, const Vector3 &p_position) const;
	PackedStringArray get_zones_at(const Vector3 &p_position) const;
	void refresh_zones();
	static void note_change() { zones_epoch++; }
	// Layers along the path with a path_zone
	bool has_layer_zones() const;
	std::vector<float> layer_zone_parts(PathZones &r_zones, const String &p_zone, int p_side) const;
	void note_layer_zones(PathZones &r_zones) { layer_zones_used = layer_zones_key(r_zones); }
	bool layer_zones_moved();
	struct ZoneMark { // one part of a zone, drawn beside the path in the viewport
		int zone, side;
		String name;
		std::vector<Vector3> line;
	};
	const std::vector<ZoneMark> &get_zone_marks();
	bool are_zone_marks_due() const { return zone_marks_due; }

private:
	std::vector<ZoneMark> zone_marks;

public:
	Dictionary get_path_mesh_stats() const { return path_mesh_stats; }
	void _on_sim_result_changed(); // undo / redo of a simulation
	void cancel_simulation();
	// Back to the fixed-level water.
	void clear_simulation();
	bool is_simulating() const { return sim_job != nullptr; }
	// Whether this river shows its water live while it simulates (or is shown by the one that runs it).
	bool is_live_previewing() const;
	Ref<ArrayMesh> get_live_mesh() const { return live_mesh; } // the water shown now while it simulates (null otherwise)
	float get_sim_progress() const;
	// A few words for the viewport's progress ring ("simulating 45 %", "round 2/3 · 45 %", "carving"); empty when idle.
	String get_work_label() const;
	// 0..1 while simulating, -1 while waiting (spins).
	float get_work_progress() const;
	// The path that runs a simulation (rivers simulated together share one run): the one whose progress is shown.
	bool runs_simulation() const { return sim_job != nullptr && sim_task >= 0; }
	// One line for the progress panel and the toolbar: what is simulated, how far, how long; empty when idle.
	String get_sim_progress_text() const;
	// One line: progress while running, the last result after.
	String get_sim_status() const;
	bool has_simulation() const { return sim_active; }
	bool is_simulation_stale() const { return sim_active && sim_stale; }
#define SP_SIM_PROP(T, N) \
	void set_##N(T v) { N = v; } \
	T get_##N() const { return N; }
	SP_SIM_PROP(float, sim_discharge)
	SP_SIM_PROP(int, sim_quality)
	SP_SIM_PROP(float, sim_resolution)
	SP_SIM_PROP(float, sim_corridor)
	SP_SIM_PROP(float, sim_max_time)
	SP_SIM_PROP(float, sim_roughness)
	SP_SIM_PROP(int, sim_solver)
	SP_SIM_PROP(float, sim_source_width)
	SP_SIM_PROP(bool, sim_resimulate_on_change)
	SP_SIM_PROP(StringName, sim_obstacle_group)
	SP_SIM_PROP(float, sim_obstacle_dilation)
	SP_SIM_PROP(bool, sim_live_preview)
	SP_SIM_PROP(float, sim_live_speed)
	SP_SIM_PROP(bool, sim_start_dry)
	SP_SIM_PROP(bool, sim_active)
	SP_SIM_PROP(String, sim_signature)
	SP_SIM_PROP(float, sim_spill)
	SP_SIM_PROP(PackedVector3Array, sim_overflow_points)
	SP_SIM_PROP(PackedFloat32Array, sim_levels)
	SP_SIM_PROP(bool, sim_in_master)
#undef SP_SIM_PROP
	// settings of the shown water only (simulated: rebuilt from the last result while it is in memory)
	void on_sim_look_changed();
#define SP_LOOK_PROP(T, N) \
	void set_##N(T v) { N = v; on_sim_look_changed(); } \
	T get_##N() const { return N; }
	SP_LOOK_PROP(int, sim_smoothing_width)
	SP_LOOK_PROP(float, sim_smoothing_cutoff)
	SP_LOOK_PROP(float, sim_match_path_height)
	SP_LOOK_PROP(float, sim_remove_outside)
	SP_LOOK_PROP(bool, sim_limit_climb)
#undef SP_LOOK_PROP
	// inspector buttons (tool-button properties, see TerrainArea)
	Callable get_btn_simulate() const { return Callable(const_cast<TerrainPath *>(this), "start_simulation"); }
	Callable get_btn_cancel_sim() const { return Callable(const_cast<TerrainPath *>(this), "cancel_simulation"); }
	Callable get_btn_clear_sim() const { return Callable(const_cast<TerrainPath *>(this), "clear_simulation"); }
	PackedStringArray _get_configuration_warnings() const override;
	~TerrainPath();

	// P6: flips the path (spring <-> mouth) with its widths, depths, handle types and step settings; one undo step.
	void reverse_path();

	// every mesh in sim_obstacle_group, with where it is (one call per instance)
	void for_each_obstacle(const std::function<void(const Ref<Mesh> &, const Transform3D &)> &p_do) const;
	// River networks: a TerrainPath under another river (in the Scene dock) is a branch of it. A network is simulated as
	// one and, simulated, shown as one water mesh by its main river (the root).
	TerrainPath *get_parent_river() const;
	TerrainPath *get_network_root();
	bool is_branch() const { return get_parent_river() != nullptr; }
	bool has_branches() const;
	void collect_network(std::vector<TerrainPath *> &r_out); // this one and all its branches, recursively
	// Creates a branch (a child river) ending on this river near p_world (one undo step). Returns it, or null.
	TerrainPath *add_branch(const Vector3 &p_world);
	// Pulls a branch out of this path: a new child path between p_from (a point of this one) and p_to, selected (one undo
	// step). A river's branch is a tributary, so its mouth is at p_from; any other path's starts there, with this path's
	// look. r_pulled: the branch's point at p_to. Null if it can't.
	TerrainPath *extrude_branch(const Vector3 &p_from, const Vector3 &p_to, int &r_pulled);
	float branch_width() const; // the width a new branch gets
	// For a branch: the nearest point on the main river's centre line to p_world (world), and that river's half width
	// there. False when this isn't a branch.
	bool nearest_on_parent(const Vector3 &p_world, Vector3 &r_point, float &r_half_width) const;

	// P6 bank check (rivers with a water mesh). Recomputed when the water is rebuilt or simulated.
	void compute_bank_report();
	uint32_t get_bank_version() const { return bank_version; }
	bool has_bank_report() const { return !bank.empty(); }
	// Freeboard: how far the water stays below the lower bank (negative = it spills), the smallest near curve point
	// p_index (half way to its neighbours). r_side: 0 left, 1 right. False without a report.
	bool get_point_freeboard(int p_index, float &r_freeboard, int &r_side) const;
	// World positions on the banks where the water spills (r_red) or comes within 15 cm (r_yellow), about every 2 m.
	void get_bank_marks(PackedVector3Array &r_red, PackedVector3Array &r_yellow) const;
	// Metres to add to point p_index's width offset so its water sits 15 cm below the banks (simulated water only: a
	// wider channel carries the same water lower). 0 when it already fits or there is no simulation.
	float suggest_widen(int p_index) const;
	// Fixed-level water: the highest water_level that stays 10 cm below the banks everywhere (NaN when no report).
	float suggest_water_level() const;
	bool uses_simulated_levels() const { return sim_active && !sim_stale && sim_levels.size() > 0; }
	Callable get_btn_rebuild_mesh() const { return Callable(const_cast<TerrainPath *>(this), "rebuild_surface_mesh"); }

	Array get_curve_data() const override;
	static constexpr int CURVE_DATA_STRETCHES = 21; // get_stretch_points (0-20: one value per point)
	static constexpr int CURVE_DATA_BANKS = 22; // 22-25: PointBank, one value per point each
	// Also recomputes the tangents of Auto points from their neighbours (5th entry: handle modes).
	void set_curve_data(const Array &p_data) override;
	void on_shape_reset() override;
	bool wants_closed() const override;

	// P2 handle modes. A point without a stored mode is Sharp when it has no tangents, else Aligned (older paths).
	int get_point_handle_mode(int p_index) const;
	void set_point_handle_modes(const PackedInt32Array &v);
	PackedInt32Array get_point_handle_modes() const { return point_handle_modes; }
	// Auto tangents of point p_index (local space): along the line through its neighbours, a third of the distance to
	// each. p_flat: horizontal only (the points are draped, height_mode Follow terrain).
	static void auto_tangent(const PackedVector3Array &p_pos, int p_index, bool p_flat, bool p_loop, Vector3 &r_in, Vector3 &r_out);
	bool flat_tangents() const { return height_mode == 0; }

	// Curve data (get_curve_data): 0-2 positions and handles, 3 width offsets, 4 handle modes, 5 depth offsets, 6 step
	// modes, 7 fall heights, 8 pool depths, 9 pool lengths (one per point each).
	// P8 per-point depth offset
	float get_point_depth_offset(int p_index) const;
	void set_point_depth_offset(int p_index, float p_offset);
	void set_point_depth_offsets(const PackedFloat32Array &v);
	PackedFloat32Array get_point_depth_offsets() const { return point_depth_offsets; }
	// The points' depth offsets blended along the line (same samples as get_centerline with p_count points).
	std::vector<float> depth_offsets_along(int p_count) const;
	// What the water adds back over the carved bed: the depth offsets plus the stepped bed's plunge pools (a pool is
	// deeper water, not lower water). Same samples as get_centerline with p_count points.
	std::vector<float> bed_offsets_along(int p_count) const;
	// Stepped bed: what happens at a point.
	enum StepMode {
		STEP_MODE_AUTO = 0, // falls where the drop needs them
		STEP_MODE_FALL = 1, // a fall at this point, of its own height (point_fall_heights), with its own plunge pool
		STEP_MODE_NONE = 2, // no fall near this point (half way to its neighbours): a rapid that follows the slope
		STEP_MODE_WATERFALL = 3, // the bed as Auto (nothing carved); the water flies off the lip here (core/river_curtain.h)
	};
	int get_point_step(int p_index) const;
	void set_point_step(int p_index, int p_mode);
	void set_point_steps(const PackedInt32Array &v);
	PackedInt32Array get_point_steps() const { return point_steps; }
	// A Fall point's own settings (STEP_VALUE_*): the stored value (< 0 = automatic), or what is used (automatic resolved).
	enum StepValue {
		STEP_VALUE_HEIGHT = 0, // m: the fall's height (automatic: step_max_height)
		STEP_VALUE_POOL_DEPTH = 1, // m: its plunge pool's extra depth (automatic: step_pool_depth x the height)
		STEP_VALUE_POOL_LENGTH = 2, // m: how far the pool reaches downstream (automatic: 0.75 x the width there, at least 2)
		// its waterfall's look (no new carve or simulation; river_curtain.h)
		STEP_VALUE_THROW = 3, // m out from the lip where the water lands (automatic: from the water's speed over the lip)
		STEP_VALUE_WIDTH = 4, // m across (automatic: the water's own width over the lip)
		STEP_VALUE_BREAK_UP = 5, // x how soon it tears into strands (automatic: 1)
		STEP_VALUE_MIST = 6, // x the spray where it lands (automatic: 1)
		STEP_VALUE_ROCKS = 7, // removed (rocks around it); the slot is kept so the values after it keep their numbers
		STEP_VALUE_THICKNESS = 8, // x how thick the falling water is: its underside from the bed, back toward the rock (automatic: 1)
		STEP_VALUE_VOLUME = 8, // (its old name: kept for scripts)
		// how many sheets of each kind it is made of (automatic: 1 each; 0 leaves that kind out)
		STEP_VALUE_CORE_SHEETS = 9, // the jet's body, spread through its Thickness (between its underside and top)
		STEP_VALUE_SHELL_SHEETS = 10, // the streaky shell around it, each further out
		STEP_VALUE_STRAND_SHEETS = 11, // loose strands and drops, each further out
		STEP_VALUE_COUNT = 12,
	};
	PackedFloat32Array &step_values(int p_which);
	std::vector<int> point_samples(int p_count) const;
	float get_point_step_value(int p_index, int p_which) const;
	void set_point_step_value(int p_index, int p_which, float p_value);
	float get_point_step_value_used(int p_index, int p_which) const;
	void set_point_fall_heights(const PackedFloat32Array &v);
	PackedFloat32Array get_point_fall_heights() const { return point_fall_heights; }
	void set_point_pool_depths(const PackedFloat32Array &v);
	PackedFloat32Array get_point_pool_depths() const { return point_pool_depths; }
	void set_point_pool_lengths(const PackedFloat32Array &v);
	PackedFloat32Array get_point_pool_lengths() const { return point_pool_lengths; }
#define SP_FALL_LOOK(N) \
	void set_##N(const PackedFloat32Array &v) { N = v; show_mesh(); } \
	PackedFloat32Array get_##N() const { return N; }
	SP_FALL_LOOK(point_fall_throws)
	SP_FALL_LOOK(point_fall_widths)
	SP_FALL_LOOK(point_fall_breakups)
	SP_FALL_LOOK(point_fall_mists)
	void set_point_fall_rocks(const PackedFloat32Array &v) { point_fall_rocks = v; } // removed: kept so saved scenes load
	PackedFloat32Array get_point_fall_rocks() const { return PackedFloat32Array(); }
	SP_FALL_LOOK(point_fall_thicknesses)
	// renamed point_fall_thicknesses: kept so saved scenes load; their values move over (unless the new one is there)
	void set_point_fall_volumes(const PackedFloat32Array &v) {
		if (point_fall_thicknesses.is_empty()) set_point_fall_thicknesses(v);
	}
	PackedFloat32Array get_point_fall_volumes() const { return PackedFloat32Array(); }
	SP_FALL_LOOK(point_fall_core_sheets)
	SP_FALL_LOOK(point_fall_shell_sheets)
	SP_FALL_LOOK(point_fall_strand_sheets)
#undef SP_FALL_LOOK
	// Per centre-line sample (p_count, as get_centerline): sc::StepFlag from the points' step modes (No fall).
	std::vector<uint8_t> step_flags_along(int p_count) const;
	// The Fall points as the core's marked falls (sample index, height, pool), on the same samples.
	std::vector<sc::StepMark> step_marks_along(int p_count) const;
	// The stepped bed's settings in the core's terms (p_mean_width: the mean channel width, for the spacing).
	// (also with bed_steps off, when a point is set to Fall: only those falls then, the rest of the bed as it is)
	bool uses_bed_steps() const { return path_mode == 1 && (bed_steps || has_fall_point()); }
	bool has_fall_point() const;
	// The current's speed at a point (1 = normal), and along the line (same samples as get_centerline with p_count points).
	float get_point_flow_speed(int p_index) const;
	void set_point_flow_speed(int p_index, float p_speed);
	void set_point_flow_speeds(const PackedFloat32Array &v);
	PackedFloat32Array get_point_flow_speeds() const { return point_flow_speeds; }
	std::vector<float> flow_speeds_along(int p_count) const;
	void step_params(float p_mean_width, float &r_slope, float &r_max, float &r_min, float &r_spacing, float &r_pool, float &r_pool_len) const;
	// Called by the carve (build_path_def, main thread) with what it made: pools per centre-line sample, the falls.
	void store_step_result(const std::vector<float> &p_pools, const PackedVector3Array &p_marks, const PackedFloat32Array &p_heights) const;
	PackedVector3Array get_step_fall_marks() const { return step_fall_marks; }
	PackedFloat32Array get_step_fall_heights() const { return step_fall_heights; }
	// A per-point value at p_count evenly spaced samples, eased between the points (as the width offsets are).
	std::vector<float> blend_point_values(const PackedFloat32Array &p_values, int p_count) const;
	void set_bank_curve(const Ref<Curve> &v) { set_curve_slot(bank_curve, v); }
	Ref<Curve> get_bank_curve() const { return bank_curve; }
	void set_width_curve(const Ref<Curve> &v) { set_curve_slot(width_curve, v); }
	Ref<Curve> get_width_curve() const { return width_curve; }

	// Width multiplier at t = 0..1 along the path (width_curve, clamped to 0..10; empty = 1).
	float width_at(float p_t) const;
	// Centre line in world space about every p_spacing metres: x, y (the curve's own height), z.
	PackedVector3Array get_centerline(float p_spacing = 1.f) const;
	// Length of the centre line in metres (world XZ).
	float get_length() const;
	// For road / water mesh tools: position (on the terrain under the centre line), tangent, half width and shoulder at
	// p_offset metres along the path. Heights are the terrain's, which already contains the carve.
	Dictionary get_cross_section_at(float p_offset) const;
	// D3 gizmo / editor: the two edges of the flat part (left, right) about every p_spacing metres: draped, or with
	// height_mode Follow curve at the centre line's height.
	void get_draped_edges(float p_spacing, PackedVector3Array &r_left, PackedVector3Array &r_right) const;
};
