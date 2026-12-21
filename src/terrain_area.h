#pragma once

#include <godot_cpp/classes/array_mesh.hpp>
#include <godot_cpp/classes/curve3d.hpp>
#include <godot_cpp/classes/material.hpp>
#include <godot_cpp/classes/node3d.hpp>
#include <godot_cpp/variant/aabb.hpp>
#include <godot_cpp/variant/node_path.hpp>
#include <godot_cpp/variant/packed_string_array.hpp>
#include <godot_cpp/variant/packed_vector2_array.hpp>
#include <godot_cpp/variant/packed_vector3_array.hpp>
#include <godot_cpp/variant/string.hpp>

#include <algorithm>
#include <map>
#include <string>
#include <memory>
#include <vector>

#include <godot_cpp/variant/dictionary.hpp>
#include <godot_cpp/variant/packed_byte_array.hpp>

#include "core/lake.h"
#include "core/terrain_sculpt.h"
#include "scatter_resources.h"

using namespace godot;

class TerrainScatter;
class TerrainPath;

// A paint area's layer (TerrainArea.paint_layers): a group of strokes. Strokes go into the area's active layer; layers
// apply in list order. Turn one off, delete it (its strokes go with it), repeat its stamps or scale its strength.
class ScatterPaintLayer : public Resource {
	GDCLASS(ScatterPaintLayer, Resource);

public:
	String layer_name = "Layer";
	bool enabled = true;
	int stamps = 1;
	float strength = 1.f;
	int layer_id = -1; // which strokes are its (sc::SculptStroke::layer); given by the area, unique within it

	void set_layer_name(const String &v) { layer_name = v; emit_changed(); }
	String get_layer_name() const { return layer_name; }
	void set_enabled(bool v) { enabled = v; emit_changed(); }
	bool get_enabled() const { return enabled; }
	void set_stamps(int v) { stamps = std::max(1, std::min(v, sc::SCULPT_MAX_STAMPS)); emit_changed(); }
	int get_stamps() const { return stamps; }
	void set_strength(float v) { strength = std::max(0.f, v); emit_changed(); }
	float get_strength() const { return strength; }
	void set_layer_id(int v) { layer_id = v; }
	int get_layer_id() const { return layer_id; }

	ScatterPaintLayer();
	void update_label();

protected:
	String auto_label;
	static void _bind_methods();
	void _validate_property(PropertyInfo &p_property) const { scatter_label_validate(this, auto_label, p_property); }
};

// What a Hole, Patch or Protect terrain area does to one layer (TerrainArea.layer_overrides), like a path's layer rules:
// add one per layer that should get its own edge, or none of the area. Layers without one follow the area's settings.
// A new rule starts from the area's current settings (TerrainArea::set_layer_overrides).
class ScatterAreaRule : public Resource {
	GDCLASS(ScatterAreaRule, Resource);

public:
	String layer_name;
	int rule = 0; // 0 Affect (with this rule's band), 1 Exempt (the area leaves the layer alone)
	float falloff = 0.f; // m: the band (hole: perimeter_falloff, protect: feather, patch: edge_falloff)
	int position = 0; // the band lies 0 inside the outline, 1 centred on it, 2 outside it
	float curve = 1.f;
	float inside_density = 0.f; // hole / patch: what stays of the layer inside
	float scale = 1.f; // hole / patch: size of what still grows inside
	float strength = 1.f; // protect: how much of the layer's terrain changes it blocks
	float noise = 0.f, noise_scale = 8.f; // m
	int64_t owner_area_id = 0; // weak link to the area holding it: layer_name becomes a dropdown, fields follow its mode

	void set_layer_name(const String &v) { layer_name = v; emit_changed(); }
	String get_layer_name() const { return layer_name; }
	void set_rule(int v) { rule = v == 1 ? 1 : 0; emit_changed(); notify_property_list_changed(); }
	int get_rule() const { return rule; }
#define SAR_PROP(type, name, lo, hi) \
	void set_##name(type v) { name = v < lo ? lo : (v > hi ? hi : v); emit_changed(); } \
	type get_##name() const { return name; }
	SAR_PROP(float, falloff, 0.f, 1e5f)
	SAR_PROP(int, position, 0, 2)
	SAR_PROP(float, curve, -1e3f, 1e3f)
	SAR_PROP(float, inside_density, 0.f, 1.f)
	SAR_PROP(float, scale, 0.f, 1.f)
	SAR_PROP(float, strength, 0.f, 1.f)
	SAR_PROP(float, noise, 0.f, 1e4f)
	SAR_PROP(float, noise_scale, 0.1f, 1e5f)
#undef SAR_PROP
	// metres the band reaches past the outline
	float reach() const { return rule != 0 ? 0.f : (position == 2 ? falloff : position == 1 ? 0.5f * falloff : 0.f) + noise; }

	ScatterAreaRule();
	void update_label();

protected:
	String auto_label;
	static void _bind_methods();
	void _validate_property(PropertyInfo &p_property) const;
};

// Scene-tree groups used so a volume works anywhere in the scene, not only as a child of the TerrainScatter node.
namespace sc_groups {
inline constexpr const char *volumes = "terrain3d_scatter_volumes";
inline constexpr const char *nodes = "terrain3d_scatter_nodes";
} // namespace sc_groups

// E1: what an area's strokes make of the ground under it, kept so a re-scatter does not replay them.
struct SculptCache {
	sc::SculptField field;
	std::vector<float> weight; // per vertex: 1 inside the outline, fading over `feather`, 0 outside
	std::vector<uint32_t> under; // after paths: the control words without the paths' paint (empty = no path paints here)
	std::vector<uint64_t> hashes; // strokes already applied to the field
	uint64_t key = 0, plain_key = 0, weight_key = 0; // plain_key: without the autoshader, which only texture strokes look at
	bool valid = false;
	bool live = false; // a stroke is being painted into it right now
};

// A closed spline on the terrain: where things are scattered, a hole, a protected area, or a sculpt area (E1).
// (Called ScatterVolume before E1; that class is kept, see legacy_nodes.h, so old scenes load.)
//
// A closed spline that limits where scattering happens, edited with the plugin's viewport editor (B2).
// Child of a TerrainScatter node. Positive volumes scatter inside the shape; negative volumes cut holes.
// D1: a plain Node3D with its own `curve` (it used to be a Path3D). Godot's Path3D editor drew a second, thin line that did
// not follow the node and fought the plugin's editor; scenes saved before keep working because `curve` is unchanged.
class TerrainArea : public Node3D {
	GDCLASS(TerrainArea, Node3D);

private:
	Ref<Curve3D> curve;
	float surface_offset = 0.5f; // D1: points and outline sit this far above the terrain
	bool tilt_warned = false;
	bool enabled = true;
	int mode = 0; // D5: 0 Scatter, 1 Hole, 2 Protect terrain, 3 Sculpt (E1), 4 Patch (a hole for the picked layers + its profile), 5 Lake
	float feather = 4.f; // D5: protect fades out over this many metres inside the edge
	bool also_block_scatter = false; // D5: a protect area that is also a hole
	// P1: the perimeter of a hole (and of a protect area's fade). Defaults = a hard hole, protect as before.
	float perimeter_falloff = 0.f; // m: scatter thins out across this band (hole)
	int perimeter_position = 0; // the band (and protect's feather) lies 0 inside the outline, 1 centred on it, 2 outside it
	float perimeter_curve = 1.f; // ease() over the band
	float perimeter_inside_density = 0.f; // 0..1: what stays inside the hole
	float perimeter_scale = 1.f; // 0..1: size of what still grows at the inner side of the band and inside
	float perimeter_noise = 0.f; // m: the band wobbles in and out
	float perimeter_noise_scale = 8.f; // m
	float protect_strength = 1.f; // 0..1: how much of the terrain changes a protect area blocks
	// hole and protect: for every layer, or only for the ones in affected_layers (names, "<node>/<layer>" for other nodes)
	bool affect_all_layers = true;
	PackedStringArray affected_layers;
	Array layer_overrides; // ScatterAreaRule per layer that gets its own edge (or is left alone); the rest follow the area
	void on_override_changed() { notify_changed(); }
	float edge_falloff = 3.f;
	Ref<ScatterProfile> profile; // Scatter: what it scatters (Phase 4 A1: null = nothing). Patch: what replaces (null = nothing)
	NodePath scatter_node; // D7: the TerrainScatter this volume belongs to (empty = nearest TerrainScatter ancestor)
	AABB baked_bounds; // last scattered footprint, so moving/shrinking the volume clears what it left behind
	float shape_radius = 10.f; // used by reset_to_circle / the reset button
	// W1 wind (Scatter and Patch areas): written into the wind table (scatter_wind.h) that the wind shader reads, so a
	// change shows at once, without re-scattering. The area's instances carry only its slot in that table.
	bool wind_follow_sky3d = false; // take wind_direction from the scene's Sky3D
	float wind_direction = 0.f; // degrees the wind comes from: 0 north (-Z), 90 east (+X), as Sky3D
	float wind_strength = 1.f;
	float wind_speed = 3.f; // m/s the gusts travel
	float wind_gust_strength = 0.5f; // 0..1
	float wind_gust_size = 20.f; // m
	int wind_slot = -1; // saved: the area's row of the wind table, written into its instances (-1 = none yet)
	uint64_t sky3d_id = 0; // the Sky3D found last (0 = look again)
	float sky3d_seen = 1e30f; // its direction when last checked
	float sky3d_poll = 0.f;
	Object *find_sky3d();
	void push_wind(); // this area's settings into the wind table
	void update_wind_polling();
	String last_warning_key; // so the editor warning icon is only refreshed when the warnings actually change
	bool suppress_notify = false; // set while we move curve points ourselves (draping) so nothing re-scatters

	// E1 sculpt mode
	float amount = 1.f; // final = base + amount x (sculpted - base)
	int apply_order = 0; // 0 before paths, 1 after paths
	bool clip_to_outline = true;
	bool respect_protect = false;
	bool add_regions = false;
	int fill_tool = 0; // 0 none, 1 raise, 2 height, 3 smooth, 4 slope
	float fill_height = 2.f, fill_strength = 1.f;
	String fill_brush;
	Vector3 fill_slope_from, fill_slope_to; // X/Z local, Y world height; equal X/Z = fitted to the ground
	Vector2 stroke_offset; // local: moving the outline with its centre handle moves the strokes too
	Array strokes; // one PackedByteArray per stroke (sc::SculptStroke::serialize); values, so a duplicated node is independent
	std::vector<std::shared_ptr<const sc::SculptStroke>> parsed; // the same, decoded
	std::vector<uint64_t> parsed_hash;
	// P2: the strokes can be saved in <data folder>/scatter_strokes_<area_uid>.dat instead of in the scene (a collapsed
	// layer is a grid of heights: hundreds of MB as scene text). Written when the scene is saved, read when it loads.
	String area_uid;
	bool strokes_in_file = false; // the saved scene's strokes are in the file
	bool strokes_pending = false; // ... and haven't been read yet
	bool strokes_dirty = false; // changed since read or written
	bool saving_external = false; // during a scene save: `strokes` is left out of the scene
	void write_strokes_file();
	void check_uid_clash();
	int64_t stamp_count = 0;
	void append_parsed(const PackedByteArray &p_bytes);
	// Paint layers. `effective` is what the area applies: the strokes in layer order, as their layers change them
	// (parsed stays one per entry of `strokes`, for undo and Collapse).
	Array paint_layers;
	int active_paint_layer = 0;
	String paint_layer_names; // as the inspector last listed them
	// Set once the area's strokes are known and every one has a layer (adopt_unlayered_strokes): from then on no layers
	// means nothing applies (all were deleted), not "all strokes as painted" (an area from before layers).
	bool paint_layers_checked = false;
	bool paint_gizmo_hidden = false; // we put the editor's lock mark on while painting (set_paint_gizmo_hidden)
	void adopt_unlayered_strokes();
	std::vector<std::shared_ptr<const sc::SculptStroke>> effective;
	std::vector<uint64_t> effective_hash;
	int64_t effective_stamps = 0;
	void rebuild_effective();
	void on_paint_layer_changed();
	void prune_deleted_layer_strokes();

	// Lake (terrain_lake.cpp)
	int lake_level_mode = 0; // 0 Automatic (the lowest shore, the rivers), 1 Fixed height
	float lake_level_offset = 0.f; // m, Automatic
	float lake_height = 0.f; // world Y, Fixed height
	float lake_depth = 3.f, lake_shore_width = 10.f, lake_bank_width = 6.f; // m
	int lake_bed_texture = -1;
	float lake_texture_blend = 8.f; // m
	float lake_shore_wetness = 1.f; // 0..1
	int lake_water = 0; // 0 its material, 1..5 TerrainPath's presets, 6 as its river
	float lake_natural_shape = 1.f; // 0 a plain bowl .. 1 shaped like a lake's
	int lake_bed_version = 0; // 1: dug with the natural shape (a lake saved before is dug again once when it opens)
	float lake_wave_strength = 0.6f, lake_wave_speed = 0.3f, lake_wind_direction = 0.f;
	Ref<Material> lake_material; // empty: the river's, or the addon's
	float lake_water_y = 0.f; // the level it has now; saved, so a game need not look for it
	bool lake_has_level = false;
	std::shared_ptr<const sc::LakeShape> lake_shape;
	uint64_t lake_shape_key = 0;
	RID lake_instance;
	Ref<ArrayMesh> lake_mesh;
	void free_lake_mesh();
	void lake_notification(int p_what);
	void refresh_lake_rivers();
	void on_lake_look_changed();
	Ref<Material> lake_surface_material(TerrainPath *p_river) const;
	void fill_lake_material();

	void on_curve_changed();
	void place_at_camera();
	void give_empty_profile(); // Phase 4 A1

protected:
	void notify_changed();
	bool path_node = false; // D3: set by TerrainPath (an open centre line, not an area)
	int min_points() const { return path_node ? 2 : 3; }
	virtual bool wants_closed() const { return true; } // the curve runs from its last point back to its first (a path: only when asked to)
	static void _bind_methods();
	void _notification(int p_what);
	void _validate_property(PropertyInfo &p_property) const;

public:
	void set_enabled(bool v) { enabled = v; update_gizmos(); notify_changed(); }
	bool get_enabled() const { return enabled; }
	// D5: what the shape does. Scatter (inside), Hole (no scattering inside), Protect terrain (no terrain changes inside).
	void set_mode(int v);
	int get_mode() const { return mode; }
	// Before D5 a hole was `negative = true`. Kept so old scenes load (as Hole); no longer saved.
	void set_negative(bool v) { set_mode(v ? 1 : (mode == 1 ? 0 : mode)); }
	bool get_negative() const { return mode == 1; }
	bool is_sculpt() const { return mode == 3 && !path_node; }
	// Has its own brush strokes: a Paint area, and a lake (its bed). A lake's are always applied after the paths (on top of
	// its basin), may reach past its outline (the shore) and have no fill.
	bool paints() const { return (mode == 3 || mode == 5) && !path_node; }
	int sculpt_order() const { return mode == 5 ? 1 : apply_order; }
	bool sculpt_clip() const { return mode != 5 && clip_to_outline; }
	int sculpt_fill() const { return mode == 5 ? 0 : fill_tool; }
	bool is_scatter() const { return mode == 0 && !path_node; }
	bool is_hole() const { return !path_node && (mode == 1 || mode == 5 || (mode == 2 && also_block_scatter)); }
	bool is_protect() const { return mode == 2 && !path_node; }
	// Patch: cuts the picked layers (or all of this node's layers) like a hole and scatters its own `profile` inside
	// instead. The two cross-fade over edge_falloff. A later patch (tree order) replaces an earlier one where they overlap.
	bool is_patch() const { return mode == 4 && !path_node; }
	// Lake: a hole for the plants, a basin dug into the terrain and a water surface that rivers run into and out of
	bool is_lake() const { return mode == 5 && !path_node; }
	static const std::vector<TerrainArea *> &lakes(); // every lake in the tree
	bool shows_lake() const;
	bool has_lake_level() const { return lake_has_level; }
	float get_lake_water_level() const { return lake_water_y; }
	bool put_lake_level(float p_y); // true: it moved
	std::shared_ptr<const sc::LakeShape> get_lake_shape();
	bool make_lake_def(sc::LakeDef &r_def);
	std::vector<TerrainPath *> lake_rivers() const; // rivers near it
	void rebuild_lake_mesh();
	void refresh_lake(); // its surface and the rivers' over it
	Ref<ArrayMesh> get_lake_mesh() const { return lake_mesh; }
	Dictionary get_lake_water_at(const Vector3 &p_position);
	void set_lake_level_mode(int v);
	int get_lake_level_mode() const { return lake_level_mode; }
#define TA_LAKE(type, name, lo, hi, then) \
	void set_##name(type v) { \
		v = v < lo ? lo : (v > hi ? hi : v); \
		if (v == name) return; \
		name = v; \
		then(); \
	} \
	type get_##name() const { return name; }
	TA_LAKE(float, lake_level_offset, -1e4f, 1e4f, notify_changed)
	TA_LAKE(float, lake_height, -1e5f, 1e5f, notify_changed)
	TA_LAKE(float, lake_depth, 0.f, 1e3f, notify_changed)
	TA_LAKE(float, lake_shore_width, 0.5f, 1e4f, notify_changed)
	TA_LAKE(float, lake_bank_width, 0.f, 200.f, notify_changed)
	TA_LAKE(int, lake_bed_texture, -1, 31, notify_changed)
	TA_LAKE(float, lake_texture_blend, 0.f, 200.f, notify_changed)
	TA_LAKE(float, lake_shore_wetness, 0.f, 1.f, notify_changed)
	TA_LAKE(int, lake_water, 0, 6, on_lake_look_changed)
	TA_LAKE(float, lake_natural_shape, 0.f, 1.f, notify_changed)
	TA_LAKE(float, lake_wave_strength, 0.f, 10.f, on_lake_look_changed)
	TA_LAKE(float, lake_wave_speed, 0.f, 10.f, on_lake_look_changed)
	TA_LAKE(float, lake_wind_direction, -1e4f, 1e4f, on_lake_look_changed)
#undef TA_LAKE
	void set_lake_material(const Ref<Material> &v) { lake_material = v; on_lake_look_changed(); }
	Ref<Material> get_lake_material() const { return lake_material; }
	void set_lake_water_y(float v) { lake_water_y = v; } // (storage)
	float get_lake_water_y() const { return lake_water_y; }
	void set_lake_bed_version(int v) { lake_bed_version = v; } // (storage)
	int get_lake_bed_version() const { return lake_bed_version; }
	void set_lake_has_level(bool v) { lake_has_level = v; }
	bool get_lake_has_level() const { return lake_has_level; }
	~TerrainArea();
	// D3: a TerrainPath (open centre line) rather than an area
	bool is_path() const { return path_node; }
	bool is_open_line() const { return path_node && !(get_curve().is_valid() && get_curve()->is_closed()); } // a path with two ends
	// D3: extra metres around the curve that its footprint covers (a path's width and shoulders)
	// P1: how far a hole's or protect area's perimeter reaches past the outline (Outside / Centered band, noise)
	float perimeter_reach() const {
		float r = 0.f;
		if (is_lake()) r = std::max(lake_bank_width, lake_bed_texture >= 0 ? lake_texture_blend : 0.f) + 2.f;
		if (mode == 1 || mode == 2 || mode == 5) {
			const float w = std::max(is_hole() ? perimeter_falloff : 0.f, mode == 2 ? feather : 0.f);
			r = std::max(r, (perimeter_position == 2 ? w : perimeter_position == 1 ? 0.5f * w : 0.f) + perimeter_noise);
		}
		if (uses_layer_overrides())
			for (int i = 0; i < layer_overrides.size(); i++) {
				Ref<ScatterAreaRule> o = layer_overrides[i];
				if (o.is_valid()) r = std::max(r, o->reach());
			}
		return r;
	}
	virtual float get_bounds_margin() const { return perimeter_reach(); }
	// D3: whether the points follow the terrain (a path with "follow curve" heights keeps its own Y)
	virtual bool auto_drape() const { return true; }
	// P2: called by reset_to_circle after the new points are in, before draping (a path makes them smooth)
	virtual void on_shape_reset() {}
	void set_feather(float v) { feather = v < 0.f ? 0.f : v; notify_changed(); }
	float get_feather() const { return feather; }
	void set_also_block_scatter(bool v) { also_block_scatter = v; update_gizmos(); notify_property_list_changed(); notify_changed(); }
	bool get_also_block_scatter() const { return also_block_scatter; }
#define TA_PERIM(name, lo, hi) \
	void set_##name(float v) { name = v < lo ? lo : (v > hi ? hi : v); notify_changed(); } \
	float get_##name() const { return name; }
	TA_PERIM(perimeter_falloff, 0.f, 1e5f)
	TA_PERIM(perimeter_curve, -1e3f, 1e3f)
	TA_PERIM(perimeter_inside_density, 0.f, 1.f)
	TA_PERIM(perimeter_scale, 0.f, 1.f)
	TA_PERIM(perimeter_noise, 0.f, 1e4f)
	TA_PERIM(perimeter_noise_scale, 0.1f, 1e5f)
	TA_PERIM(protect_strength, 0.f, 1.f)
#undef TA_PERIM
	void set_perimeter_position(int v) { perimeter_position = v < 0 ? 0 : (v > 2 ? 2 : v); notify_changed(); }
	int get_perimeter_position() const { return perimeter_position; }
	void set_affect_all_layers(bool v);
	bool get_affect_all_layers() const { return affect_all_layers; }
	void set_affected_layers(const PackedStringArray &v) { affected_layers = v; notify_changed(); refresh_warnings(); }
	PackedStringArray get_affected_layers() const { return affected_layers; }
	bool picks_layers() const { return (mode == 1 || mode == 2 || mode == 4 || mode == 5) && !path_node && !affect_all_layers; }
	PackedStringArray get_layer_choices() const; // what affected_layers can hold
	bool uses_layer_overrides() const { return (mode == 1 || mode == 2 || mode == 4 || mode == 5) && !path_node; }
	void set_layer_overrides(const Array &v);
	Array get_layer_overrides() const { return layer_overrides; }
	// The valid rules naming a layer that starts with p_prefix, by name without it (a later rule for a name wins).
	// Empty unless uses_layer_overrides().
	std::map<std::string, Ref<ScatterAreaRule>> overrides_for(const String &p_prefix) const;
	// E1
	std::shared_ptr<SculptCache> sculpt_cache;
	sc::SculptRect sculpt_reserve; // vertices the field must also cover (a stroke being painted)
	bool sculpt_reserve_control = false, sculpt_reserve_color = false;
	// typed values may go past the slider (a stroke scaled up into a mountain); the bound only stops a typo going to infinity
	void set_amount(float v) { amount = v < -1000.f ? -1000.f : (v > 1000.f ? 1000.f : v); notify_changed(); }
	float get_amount() const { return amount; }
	void set_apply_order(int v) { apply_order = v == 1 ? 1 : 0; notify_changed(); }
	int get_apply_order() const { return apply_order; }
	void set_clip_to_outline(bool v) { clip_to_outline = v; notify_changed(); }
	bool get_clip_to_outline() const { return clip_to_outline; }
	void set_respect_protect(bool v) { respect_protect = v; notify_changed(); }
	bool get_respect_protect() const { return respect_protect; }
	void set_add_regions(bool v) { add_regions = v; notify_changed(); }
	bool get_add_regions() const { return add_regions; }
	void set_fill_tool(int v) { fill_tool = v < 0 ? 0 : (v > 4 ? 4 : v); notify_property_list_changed(); notify_changed(); }
	int get_fill_tool() const { return fill_tool; }
	void set_fill_height(float v) { fill_height = v; notify_changed(); }
	float get_fill_height() const { return fill_height; }
	void set_fill_strength(float v) { fill_strength = v < 0.f ? 0.f : (v > 1.f ? 1.f : v); notify_changed(); }
	float get_fill_strength() const { return fill_strength; }
	void set_fill_brush(const String &v) { fill_brush = v; notify_changed(); }
	String get_fill_brush() const { return fill_brush; }
	void set_fill_slope_from(const Vector3 &v) { fill_slope_from = v; notify_changed(); }
	Vector3 get_fill_slope_from() const { return fill_slope_from; }
	void set_fill_slope_to(const Vector3 &v) { fill_slope_to = v; notify_changed(); }
	Vector3 get_fill_slope_to() const { return fill_slope_to; }
	void set_stroke_offset(const Vector2 &v) { stroke_offset = v; notify_changed(); }
	Vector2 get_stroke_offset() const { return stroke_offset; }
	void set_strokes(const Array &p_strokes);
	void set_area_uid(const String &v) { area_uid = v; }
	String get_area_uid() const { return area_uid; }
	void set_strokes_in_file(bool v) { strokes_in_file = v; strokes_pending = v && strokes.is_empty(); }
	bool get_strokes_in_file() const { return strokes_in_file; }
	bool are_strokes_pending() const { return strokes_pending; } // in the file and not read yet
	String get_strokes_file_path() const;
	// Reads the strokes file if the scene left them there. false: they should be in a file that can't be read (yet).
	bool load_strokes_file();
	Array get_strokes() const { return strokes; }
	void push_stroke(const PackedByteArray &p_bytes); // undo/redo of one stroke
	void pop_stroke();
	int64_t get_stroke_count() const { return strokes.size(); }
	int64_t get_stamp_count() const { return stamp_count; }
	const std::vector<std::shared_ptr<const sc::SculptStroke>> &get_parsed_strokes() const { return parsed; }
	const std::vector<uint64_t> &get_stroke_hashes() const { return parsed_hash; }
	bool has_sculpt() const { return fill_tool > 0 || !parsed.empty(); }
	// What the area applies (layer order, layers' stamps and strength), and each one's cache key.
	const std::vector<std::shared_ptr<const sc::SculptStroke>> &get_effective_strokes() const { return effective; }
	const std::vector<uint64_t> &get_effective_hashes() const { return effective_hash; }
	void set_paint_layers(const Array &v);
	Array get_paint_layers() const { return paint_layers; }
	void set_active_paint_layer(int v);
	int get_active_paint_layer() const { return active_paint_layer; }
	// The layer new strokes go into (without layers: the one the first stroke will make), and how a layer changes its strokes. false: it is off or gone.
	int get_active_layer_id() const;
	bool get_layer_effect(int p_layer_id, int &r_stamps, float &r_strength) const;
	// The cache key of a stroke with raw hash p_hash once its layer has changed it.
	uint64_t effective_stroke_hash(uint64_t p_hash, int p_layer_id) const;
	int next_paint_layer_id() const;
	// false: the stroke's layer was removed (the stroke stays until the scene is saved, for undo; it isn't applied)
	bool is_stroke_layer_kept(int p_layer_id) const;
	// While painting: Godot's move gizmo hidden by its lock mark ("_edit_lock_"), never saved. A lock of the user's is
	// left as it is.
	void set_paint_gizmo_hidden(bool p_hidden);
	void set_paint_layers_checked(bool v);
	bool get_paint_layers_checked() const { return paint_layers_checked; }
	sc::SculptXform get_sculpt_xform() const;
	// Script access: paints a stroke along world positions. Keys of p_settings: size, strength, gamma, brush, height,
	// subtract, texture, color, wetness, rotation, slope_from, slope_to (Vector3). Not undoable by itself.
	void add_stroke(int p_tool, const PackedVector3Array &p_points, const Dictionary &p_settings);
	void clear_strokes() { set_strokes(Array()); }
	// The outline around what the strokes cover, as curve data (empty without strokes).
	Array outline_from_strokes() const;
	void set_wind_follow_sky3d(bool v) {
		wind_follow_sky3d = v;
		sky3d_id = 0;
		update_wind_polling();
		notify_property_list_changed();
		push_wind();
	}
	bool get_wind_follow_sky3d() const { return wind_follow_sky3d; }
	void set_wind_direction(float v) {
		wind_direction = v;
		push_wind();
	}
	float get_wind_direction() const { return wind_direction; }
	void set_wind_strength(float v) {
		wind_strength = v < 0.f ? 0.f : v;
		push_wind();
	}
	float get_wind_strength() const { return wind_strength; }
	void set_wind_speed(float v) {
		wind_speed = v < 0.f ? 0.f : v;
		push_wind();
	}
	float get_wind_speed() const { return wind_speed; }
	void set_wind_gust_strength(float v) {
		wind_gust_strength = v < 0.f ? 0.f : (v > 1.f ? 1.f : v);
		push_wind();
	}
	float get_wind_gust_strength() const { return wind_gust_strength; }
	void set_wind_gust_size(float v) {
		wind_gust_size = v < 1.f ? 1.f : v;
		push_wind();
	}
	float get_wind_gust_size() const { return wind_gust_size; }
	void set_wind_slot(int v) { wind_slot = v; }
	int get_wind_slot() const { return wind_slot; }
	// W1: the area's wind table slot for a scatter that is about to write wind instances (claims one when needed;
	// -1 when the table is full)
	int wind_slot_for_scatter();
	// the direction the wind comes from now (degrees): Sky3D's when following it and one is found, else wind_direction
	float get_wind_direction_now();
	void set_edge_falloff(float v) { edge_falloff = v < 0.f ? 0.f : v; notify_changed(); }
	float get_edge_falloff() const { return edge_falloff; }
	void set_profile(const Ref<ScatterProfile> &p) { profile = p; notify_changed(); refresh_warnings(); }
	void set_scatter_node(const NodePath &p) { scatter_node = p; notify_changed(); update_configuration_warnings(); }
	NodePath get_scatter_node() const { return scatter_node; }
	Ref<ScatterProfile> get_profile() const { return profile; }
	void set_curve(const Ref<Curve3D> &p_curve);
	Ref<Curve3D> get_curve() const { return curve; }
	void set_surface_offset(float v);
	float get_surface_offset() const { return surface_offset; }
	// D1: world height of the draped outline at (x, z): terrain height + surface_offset, or p_fallback when unknown.
	float draped_height(float p_x, float p_z, float p_fallback) const;
	// D1: the outline in world space, sampled about every p_spacing metres and draped on the terrain (closed, no repeat).
	PackedVector3Array get_draped_outline(float p_spacing = 1.f, int p_max_points = 1500) const;
	void set_shape_radius(float v) { shape_radius = v < 0.5f ? 0.5f : v; }
	float get_shape_radius() const { return shape_radius; }
	// Inspector buttons: tool-button properties (a Callable the inspector calls). Not bool "tick to run" properties: those
	// run inside the inspector's own "Set property" undo action, so an action that makes its own undo step nests in it
	// (UndoRedo errors), and redo runs the action again.
	void reset_shape_to_radius() { reset_to_circle(shape_radius); }
	Callable get_btn_reset_shape() const { return Callable(const_cast<TerrainArea *>(this), "reset_shape_to_radius"); }
	Callable get_btn_drape() const { return Callable(const_cast<TerrainArea *>(this), "drape_on_terrain"); }
	void reset_to_circle(float p_radius, int p_points = 8);
	// A5: moves every curve point onto the terrain surface (plus a small lift). Returns false if any point could not be placed.
	bool drape_on_terrain();
	// B2: the curve's points as [positions, in handles, out handles] (local space). The outline editor stores these
	// before and after every edit for undo/redo. set_curve_data re-scatters once, not once per point.
	// D3: virtual so a TerrainPath adds its per-point widths (a 4th entry), kept in step with the points for undo.
	virtual Array get_curve_data() const;
	virtual void set_curve_data(const Array &p_data);
	// B2: rough number of instances this volume will hold (area times the summed density of the enabled layers of its
	// profile, or of the TerrainScatter's profile). Ignores filters and overlap rules. 0 for negative or disabled volumes.
	double estimate_instance_count() const;
	void set_baked_bounds(const AABB &b) { baked_bounds = b; }
	AABB get_baked_bounds() const { return baked_bounds; }

	// Outline in world XZ (curve tessellated, transformed by this node's global transform).
	PackedVector2Array get_polygon_xz() const;
	AABB get_bounds() const;

	// The TerrainScatter that uses this volume: the nearest ancestor, otherwise the first TerrainScatter in the scene. Null if none.
	TerrainScatter *get_scatter() const;
	void refresh_warnings();
	PackedStringArray _get_configuration_warnings() const override;

	void _ready() override;
};
