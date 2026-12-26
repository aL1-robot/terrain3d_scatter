#pragma once

#include <vector>

#include <godot_cpp/classes/curve.hpp>
#include <godot_cpp/classes/packed_scene.hpp>
#include <godot_cpp/classes/resource.hpp>
#include <godot_cpp/variant/array.hpp>
#include <godot_cpp/variant/dictionary.hpp>
#include <godot_cpp/variant/packed_float32_array.hpp>
#include <godot_cpp/variant/packed_int32_array.hpp>
#include <godot_cpp/variant/packed_string_array.hpp>
#include <godot_cpp/variant/string.hpp>
#include <godot_cpp/variant/vector3.hpp>

using namespace godot;

// Editor: Godot shows an array item (texture override, avoid rule, path rule...) as a button with the resource's name, or
// its class name when it has none ("ScatterTextureOverride" five times). These keep resource_name set to a short summary
// of the item (its texture, mesh or layer name: "Rock") while the name is empty or still that summary, so a name typed in the inspector
// wins. The summary is not saved (scenes stay as they are) and is set with signals blocked: a rename is not an edit
// and must not re-scatter. Nothing of this runs in a game.
void scatter_label_watch(Resource *p_res, const Callable &p_update);
void scatter_label_set(Resource *p_res, String &r_auto, const String &p_label);
void scatter_label_validate(const Resource *p_res, const String &p_auto, PropertyInfo &p_property);
// scatter_inspector.cpp: a Terrain3D asset's name from the edited scene's terrain ("Texture 3" when unknown).
String scatter_asset_label(bool p_mesh, int p_id);
// scatter_inspector.cpp: texture p_id's name in the given Terrain3DAssets ("Texture 3" when it has none). Any thread.
String scatter_texture_name(Object *p_assets, int p_id);
// scatter_inspector.cpp: a summary changed: the inspector's resource buttons are redrawn once, next frame (they don't
// hear the blocked rename).
void scatter_label_renamed();
// scatter_inspector.cpp: redo the summaries of the items in p_owner's arrays (asset names may have changed).
void scatter_refresh_item_labels(Object *p_owner);

#define SC_PROP(T, N, D) \
	T N = D; \
	void set_##N(T v) { N = v; emit_changed(); } \
	T get_##N() const { return N; }
// A setting only an editor tool reads (Generate LODs): saved and undoable like the others, but it doesn't emit
// `changed`, so editing it doesn't re-scatter.
#define SC_TOOL_PROP(T, N, D) \
	T N = D; \
	void set_##N(T v) { N = v; } \
	T get_##N() const { return N; }

// D2 / D9: what avoid and attract rules have in common: the target layer and the dropdown of valid targets.
// Not created directly.
class ScatterRule : public Resource {
	GDCLASS(ScatterRule, Resource);

public:
	SC_PROP(String, layer_name, String())
	// D2 / D9: only these Terrain3D mesh ids of the target layer count (empty = all its meshes), e.g. shrink near
	// boulders but not near pebbles of the same layer.
	SC_PROP(PackedInt32Array, only_mesh_ids, PackedInt32Array())

	// B5a: weak link (instance id) to the layer that holds this rule, set by ScatterLayer. Lets the inspector offer the
	// names of the layers this rule may point at as a dropdown. 0 = unknown (then the field is a plain text box).
	int64_t owner_layer_id = 0;

	void on_curve_changed() { emit_changed(); }
	// Stores a Curve and forwards its `changed` (editing points re-scatters).
	void set_curve_slot(Ref<Curve> &r_slot, const Ref<Curve> &p_value);

	ScatterRule();
	String make_label() const;
	void update_label() { scatter_label_set(this, auto_label, make_label()); }

protected:
	String auto_label;
	static void _bind_methods();
	void _validate_property(PropertyInfo &p_property) const { scatter_label_validate(this, auto_label, p_property); }
	// layer_name as a dropdown of the valid targets; call from the subclasses' _validate_property.
	void validate_layer_name(PropertyInfo &p_property) const;
};

// "Keep `distance` metres between this layer's footprint and `layer_name`'s footprints."
// distance is an overlap offset: > 0 = extra gap, 0 = just don't overlap, < 0 = allow that much overlap (B5a).
// D2: in Soft mode the layer shrinks and thins out near the target instead (distance is then unused).
class ScatterAvoidRule : public ScatterRule {
	GDCLASS(ScatterAvoidRule, ScatterRule);

public:
	SC_PROP(float, distance, 0.f)
	// D2: 0 Hard (no overlap), 1 Soft (falloff)
	int mode = 0;
	void set_mode(int v) { mode = v; emit_changed(); notify_property_list_changed(); }
	int get_mode() const { return mode; }
	SC_PROP(float, hard_core, 0.f)
	SC_PROP(float, falloff_distance, 2.f)
	SC_PROP(float, scale_at_edge, 0.3f)
	SC_PROP(float, density_at_edge, 0.2f)
	Ref<Curve> falloff_curve;
	void set_falloff_curve(const Ref<Curve> &v) { set_curve_slot(falloff_curve, v); }
	Ref<Curve> get_falloff_curve() const { return falloff_curve; }

	ScatterAvoidRule() { update_label(); }

protected:
	static void _bind_methods();
	void _validate_property(PropertyInfo &p_property) const;
};

// D9: the opposite of avoid: this layer stays near `layer_name`'s instances (branches under trees).
class ScatterAttractRule : public ScatterRule {
	GDCLASS(ScatterAttractRule, ScatterRule);

public:
	SC_PROP(float, max_distance, 4.f)
	SC_PROP(float, min_distance, 0.f)
	SC_PROP(bool, scale_with_target, false)
	SC_PROP(bool, only_near, true)
	SC_PROP(float, strength, 1.f)
	SC_PROP(float, softness, 1.f)
	Ref<Curve> falloff_curve;
	void set_falloff_curve(const Ref<Curve> &v) { set_curve_slot(falloff_curve, v); }
	Ref<Curve> get_falloff_curve() const { return falloff_curve; }
	SC_PROP(int, orient, 0) // 0 None, 1 Away from target, 2 Toward target
	SC_PROP(float, inherit_scale, 0.f)

	ScatterAttractRule() { update_label(); }

protected:
	static void _bind_methods();
	void _validate_property(PropertyInfo &p_property) const;
};

// C1: the collision shape for the instances of a mesh. Sizes are for an unscaled instance; each instance's own scale is applied
// automatically (instances with nearly the same scale share one physics shape). Sphere, capsule and cylinder use the instance's
// X scale for the radius and the Y scale for the height. Shapes stand along the instance's own up axis.
class ScatterCollisionShape : public Resource {
	GDCLASS(ScatterCollisionShape, Resource);

public:
	// 0 Box, 1 Sphere, 2 Capsule, 3 Cylinder, 4 Convex from mesh (same numbers as sc::ShapeKind), 5 From scene
	int shape_type = 4;
	void set_shape_type(int v) { shape_type = v; emit_changed(); notify_property_list_changed(); }
	int get_shape_type() const { return shape_type; }
	SC_PROP(Vector3, size, Vector3(1.f, 1.f, 1.f)) // box: full size
	SC_PROP(float, radius, 0.5f) // sphere, capsule, cylinder
	SC_PROP(float, height, 2.f) // capsule (total height), cylinder
	SC_PROP(Vector3, offset, Vector3()) // shape centre relative to the instance origin, in the instance's own (scaled) space
	SC_PROP(bool, simplify_convex, true) // convex from mesh: reduce the hull's point count
	// From scene: the scene whose CollisionShape3D nodes are used. Empty = the scene_file of the Terrain3D mesh asset.
	Ref<PackedScene> scene;
	void set_scene(const Ref<PackedScene> &v) { scene = v; emit_changed(); }
	Ref<PackedScene> get_scene() const { return scene; }

protected:
	static void _bind_methods();
	void _validate_property(PropertyInfo &p_property) const;
};

// C1: a ScatterCollisionShape for specific Terrain3D mesh IDs. Used in TerrainCollider.shapes, e.g. for foliage you painted by
// hand (scatter layers get their shape from ScatterLayer.collision instead).
class ScatterCollisionEntry : public ScatterCollisionShape {
	GDCLASS(ScatterCollisionEntry, ScatterCollisionShape);

public:
	SC_PROP(PackedInt32Array, mesh_ids, PackedInt32Array())

	ScatterCollisionEntry();
	void update_label();
	void refresh_label() { meshes_label_ids = PackedInt32Array(); meshes_label = String(); update_label(); }

protected:
	String auto_label;
	PackedInt32Array meshes_label_ids; // the mesh names are looked up only when the ids change (or on refresh_label)
	String meshes_label;
	static void _bind_methods();
	void _validate_property(PropertyInfo &p_property) const;
};

// F1 / D6 (first part): how a layer's instances change the terrain: a mound (raise) or dip (lower) around each one.
// Sizes are for an unscaled instance and grow with each instance's scale. The change is stored separately from your
// terrain (see TerrainScatter, terrain changes), so removing the layer or switching this off restores your terrain.
class ScatterTerrainInfluence : public Resource {
	GDCLASS(ScatterTerrainInfluence, Resource);

public:
	SC_PROP(bool, enabled, true)
	int type = 0; // 0 Mound, 1 Dip, 2 Flatten, 3 Sink
	void set_type(int v) { type = v; emit_changed(); notify_property_list_changed(); }
	int get_type() const { return type; }
	int shape = 1; // 0 Circle (the layer's footprint), 1 Object outline (from the mesh)
	void set_shape(int v) { shape = v; emit_changed(); notify_property_list_changed(); }
	int get_shape() const { return shape; }
	SC_PROP(float, outline_height, 0.3f) // object outline: the part of the mesh this close to its base counts
	SC_PROP(float, height, 0.3f)
	SC_PROP(float, offset, 0.15f) // m beyond the shape at full height
	SC_PROP(float, falloff, 1.f)
	// randomness, so no two mounds look the same
	SC_PROP(float, height_random, 0.3f)
	SC_PROP(float, size_random, 0.25f)
	SC_PROP(float, noise_amount, 0.25f)
	SC_PROP(float, noise_scale, 1.5f)
	SC_PROP(float, bumpiness, 0.3f)
	// D6: strength from the inner edge (left) to the outer edge (right) of the slope; empty = smooth
	Ref<Curve> profile_curve;
	void set_profile_curve(const Ref<Curve> &v);
	Ref<Curve> get_profile_curve() const { return profile_curve; }
	void on_sub_changed() { emit_changed(); }
	SC_PROP(int, instance_position, 0) // D6: 0 Bedded in (on the ground without its own mound), 1 On top of its mound

protected:
	static void _bind_methods();
	void _validate_property(PropertyInfo &p_property) const;
};

// D2: ground textures around each instance of a layer (leaf litter under trees, dirt around rocks), mixed by noise. Written
// as Terrain3D's overlay texture through the node's terrain changes: your base texture stays, and the paint goes away
// with the layer.
class ScatterGroundPaint : public Resource {
	GDCLASS(ScatterGroundPaint, Resource);

public:
	SC_PROP(bool, enabled, true)
	SC_PROP(PackedInt32Array, textures, PackedInt32Array()) // Terrain3D texture ids, up to 4
	SC_PROP(PackedFloat32Array, texture_weights, PackedFloat32Array()) // one per texture, empty = equal
	SC_PROP(int, shape, 1) // 0 Circle, 1 Object outline, 2 Crown (Phase 4 A3: the whole mesh seen from above)
	SC_PROP(int, overlap, 0) // Phase 4 A3: 0 Strongest (the strongest instance wins), 1 Add up (overlapping ones add, capped)
	SC_PROP(float, offset, 0.5f)
	SC_PROP(float, falloff, 1.5f)
	SC_PROP(float, strength, 1.f)
	SC_PROP(float, noise_amount, 0.4f)
	SC_PROP(float, noise_scale, 2.f)
	SC_PROP(float, mix_scale, 3.f)
	SC_PROP(float, blend_noise, 0.25f) // strength varies by up to this much, so the ground shows through in places
	SC_PROP(bool, clear_other_paint, false) // D6 clear_ground_layers

protected:
	static void _bind_methods();
};

// Texture overrides (TerrainScatter.texture_overrides): one rule of the stack that replaces Terrain3D's two-texture autoshader.
// Where its conditions hold (height, slope, facing, hollows / ridges, near paths, noise) its texture covers the rules
// before it. Written into the terrain's control map at scatter time, only where the terrain is autoshaded.
class ScatterTextureOverride : public Resource {
	GDCLASS(ScatterTextureOverride, Resource);

public:
	SC_PROP(bool, enabled, true)
	SC_PROP(int, texture, -1) // Terrain3D texture id (-1 = none picked yet: the rule does nothing)
	SC_PROP(float, strength, 1.f)
	SC_PROP(float, height_min, -10000.f)
	SC_PROP(float, height_max, 10000.f)
	SC_PROP(float, height_falloff, 5.f)
	SC_PROP(float, slope_min, 0.f)
	SC_PROP(float, slope_max, 90.f)
	SC_PROP(float, slope_falloff, 5.f)
	SC_PROP(float, facing_amount, 0.f)
	SC_PROP(float, facing_direction, 0.f)
	int ground_shape = 0; // 0 Any, 1 Hollows, 2 Ridges
	void set_ground_shape(int v) { ground_shape = v; emit_changed(); notify_property_list_changed(); }
	int get_ground_shape() const { return ground_shape; }
	SC_PROP(float, shape_depth, 0.5f)
	SC_PROP(float, shape_radius, 8.f)
	int near_paths = 0; // 0 Anywhere, 1 Near paths, 2 Away from paths
	void set_near_paths(int v) { near_paths = v; emit_changed(); notify_property_list_changed(); }
	int get_near_paths() const { return near_paths; }
	SC_PROP(int, path_kind, 0) // 0 Roads and rivers, 1 Roads, 2 Rivers
	SC_PROP(float, path_distance, 3.f)
	SC_PROP(float, path_falloff, 2.f)
	SC_PROP(float, noise_amount, 0.f)
	SC_PROP(float, noise_scale, 20.f)
	SC_PROP(int, seed, 0)

	ScatterTextureOverride();
	void update_label();
	void refresh_label() { texture_label_id = -2; update_label(); }
	// The name layers' texture override masks use: the Name you typed (resource_name), else the texture's name in p_assets.
	// Rules with the same name form one mask. The same in the editor and in a game (the summary label isn't saved).
	String mask_name(Object *p_assets) const;

protected:
	String auto_label;
	int texture_label_id = -2; // the texture's name is looked up only when the id changes (or on refresh_label)
	String texture_label;
	static void _bind_methods();
	void _validate_property(PropertyInfo &p_property) const;
};

// A layer's mask from the TerrainScatter's texture overrides: the layer is placed only where the named rule's texture shows
// (or never there). "Shows" is after the rules below it in the list cover it. Density follows how much it shows; below
// min_weight it counts as nothing. Several masks: the layer goes where any "Only" mask shows, minus every "Never" mask.
class ScatterTextureOverrideMask : public Resource {
	GDCLASS(ScatterTextureOverrideMask, Resource);

public:
	SC_PROP(String, override_name, String())
	int mode = 0; // 0 Only here, 1 Never here
	void set_mode(int v) { mode = v; emit_changed(); }
	int get_mode() const { return mode; }
	SC_PROP(float, min_weight, 0.f)

	// weak link (instance id) to the layer that holds this mask, set by ScatterLayer (for the override_name dropdown)
	int64_t owner_layer_id = 0;

	ScatterTextureOverrideMask();
	void update_label();

protected:
	String auto_label;
	static void _bind_methods();
	void _validate_property(PropertyInfo &p_property) const;
};

// The old names of the two classes above (they were "texture rules" before 0.10.0 was released). Only here so scenes saved
// with them load (a scene's class must exist, and be exposed, for the loader to create it): they only keep the values the
// scene sets. The arrays that hold them swap them for the new classes as they are set (scatter_upgrade_overrides), so the
// next save writes the new names. Not subclasses of the new ones, so the inspector's "New" menus don't offer them.
#define SCATTER_LEGACY_RESOURCE(OLD)                                                                              \
	class OLD : public Resource {                                                                                 \
		GDCLASS(OLD, Resource);                                                                                   \
                                                                                                                  \
	public:                                                                                                       \
		Dictionary values; /* every setting the scene set, by name */                                             \
		Ref<Resource> now; /* what it became (scatter_upgrade_path_items) */                                      \
                                                                                                                  \
	protected:                                                                                                    \
		static void _bind_methods() {}                                                                            \
		static bool own(const StringName &p_name) {                                                               \
			const String n = p_name;                                                                              \
			return !n.begins_with("resource_") && n != "script" && n != "metadata/_custom_type_script";          \
		}                                                                                                         \
		bool _set(const StringName &p_name, const Variant &p_value) {                                             \
			if (!own(p_name)) return false;                                                                       \
			values[p_name] = p_value;                                                                             \
			return true;                                                                                          \
		}                                                                                                         \
		bool _get(const StringName &p_name, Variant &r_ret) const {                                               \
			if (!own(p_name) || !values.has(p_name)) return false;                                                \
			r_ret = values[p_name];                                                                               \
			return true;                                                                                          \
		}                                                                                                         \
		void _get_property_list(List<PropertyInfo> *p_list) const { /* kept if saved or duplicated as it is */    \
			const Array keys = values.keys();                                                                     \
			for (int i = 0; i < keys.size(); i++)                                                                 \
				p_list->push_back(PropertyInfo(values[keys[i]].get_type(), keys[i], PROPERTY_HINT_NONE, "", PROPERTY_USAGE_STORAGE)); \
		}                                                                                                         \
	};
SCATTER_LEGACY_RESOURCE(ScatterTextureRule)
SCATTER_LEGACY_RESOURCE(ScatterTextureRuleMask)
SCATTER_LEGACY_RESOURCE(ScatterPathStretch) // ScatterPathFilter (path_meshes.h)
SCATTER_LEGACY_RESOURCE(ScatterPathPiece) // ScatterPathModule
#undef SCATTER_LEGACY_RESOURCE
// p_items with every ScatterTextureRule / ScatterTextureRuleMask replaced by a ScatterTextureOverride / ...Mask with the same
// settings and name. Returns p_items itself when there is none (the usual case).
Array scatter_upgrade_overrides(const Array &p_items);
// The same for ScatterPathStretch and ScatterPathPiece (path_meshes.cpp); some of their settings were renamed too.
Array scatter_upgrade_path_items(const Array &p_items);

class ScatterProfile;

class ScatterLayer : public Resource {
	GDCLASS(ScatterLayer, Resource);

public:
	// B5a: weak link (instance id) to the profile that lists this layer. 0 = unknown.
	int64_t owner_profile_id = 0;
	void _rename_in_areas(const String &p_old, const String &p_new); // TerrainArea.affected_layers follow a rename
	// Tells every avoid rule of the owning profile to rebuild its dropdown (a layer was renamed or re-prioritised).
	void refresh_sibling_rules();
	// Points every rule in `avoid` and `attract` back at this layer (called by set_avoid / set_attract and by ScatterProfile::relink).
	void relink_rules();
	// D9: avoid and attract rules together (valid ones only).
	std::vector<Ref<ScatterRule>> get_rules() const;

	SC_PROP(bool, enabled, true)
	// B5b: editor-only "show just this layer" (Isolate in the layer list). While any layer of a profile is isolated, the
	// editor scatters only the isolated layers (the others are treated as disabled, so their instances are cleared until
	// Isolate is off again). Not shown in the layer's own inspector, never saved
	// with the resource and ignored in a running game.
	SC_PROP(bool, isolate, false)
	String layer_name = String("layer");
	void set_layer_name(String v) { layer_name = v; emit_changed(); refresh_sibling_rules(); }
	String get_layer_name() const { return layer_name; }
	int priority = 0; // higher is placed first; others may avoid it
	void set_priority(int v) { priority = v; emit_changed(); refresh_sibling_rules(); }
	int get_priority() const { return priority; }
	// Terrain3D mesh asset IDs this layer owns. Several IDs = random variants.
	// A mesh ID used by a scatter layer is owned by the scatter: its cells are rewritten on every scatter.
	SC_PROP(PackedInt32Array, mesh_ids, PackedInt32Array())
	// D8: a scene whose root's direct children are the variants (rocks laid out side by side). "Import variants" in the
	// inspector turns each child into its own Terrain3D mesh asset and puts their ids into mesh_ids.
	Ref<PackedScene> variant_source;
	void set_variant_source(const Ref<PackedScene> &v) { variant_source = v; } // only the import button acts on it
	Ref<PackedScene> get_variant_source() const { return variant_source; }
	// D8: how often each mesh_ids entry is picked, one number per entry (same order). Empty = all equal, missing = 1.
	SC_PROP(PackedFloat32Array, variant_weights, PackedFloat32Array())
	SC_PROP(int, seed, 0)
	// The name's part of the seed: the hash of the name the layer was first scattered with, kept when it is renamed (a
	// new name doesn't move its instances). -1: not taken yet (a new layer, or one from before), at the next scatter.
	// Set while scattering: no changed signal.
	int64_t name_seed = -1;
	void set_name_seed(int64_t v) { name_seed = v; }
	int64_t get_name_seed() const { return name_seed; }

	// Placement
	SC_PROP(float, density, 0.05f) // instances per m^2
	SC_PROP(float, min_spacing, 0.f) // blue-noise spacing between instances of this layer
	SC_PROP(float, footprint_radius, 0.5f) // used for overlap rules, scaled with the instance
	// B5a: take the footprint from the mesh instead of footprint_radius: half the widest horizontal extent of the
	// biggest mesh among mesh_ids (from the mesh's bounding box). footprint_radius is then ignored.
	SC_PROP(bool, footprint_from_mesh, false)
	SC_PROP(bool, use_exclusion_raster, false) // enable for dense layers (grass): O(1) overlap lookups
	SC_PROP(float, raster_resolution, 0.5f)
	// N2: 0..1, small instances may stand closer than min_spacing (the larger of two decides). 0 = off.
	SC_PROP(float, spacing_by_size, 0.f)
	// S1: generate this layer only in the 32 m cells around the camera (out to its mesh's last LOD range) and draw it
	// directly, instead of storing it in Terrain3D. For dense layers like grass: memory stays the same at any area size.
	// Placement is the same (same rules, same positions). Not stored = no collision, no terrain changes, no ground paint.
	SC_PROP(bool, stream_near_camera, false)

	// Transform
	SC_PROP(float, scale_min, 0.8f)
	SC_PROP(float, scale_max, 1.2f)
	SC_PROP(float, y_scale_variation, 0.f)
	SC_PROP(float, yaw_random, 1.f)
	SC_PROP(float, tilt_max_degrees, 0.f)
	SC_PROP(float, align_to_normal, 0.f)
	SC_PROP(float, sink_depth, 0.f)
	SC_PROP(float, sink_on_slopes, 0.f) // m: radius of the base, sunk until its downhill edge reaches the ground
	SC_PROP(float, color_variation, 0.f)
	// N2: 0..1, 0 = sizes evenly between scale_min and scale_max; more = many small, few large
	SC_PROP(float, scale_skew, 0.f)
	// N6: 0 Random, 1 Downhill (local +Z down the slope), 2 Across slope. yaw_random spreads around it.
	SC_PROP(int, slope_orientation, 0)

	// N1 Clumps: clump_amount 0 = off (evenly spread, as before)
	SC_PROP(float, clump_amount, 0.f)
	SC_PROP(float, clump_radius, 3.f)
	SC_PROP(float, clump_spacing, 15.f)
	SC_PROP(float, clump_size_random, 0.5f)
	SC_PROP(float, clump_falloff, 0.5f)
	SC_PROP(float, clump_center_scale, 0.f)
	SC_PROP(float, clump_shape_noise, 0.f)
	SC_PROP(float, clump_count_random, 0.f)

	// N3 Light. canopy_radius > 0: this layer shades later layers. light / slope_facing 0 = Any (off).
	SC_PROP(float, canopy_radius, 0.f)
	SC_PROP(int, light, 0)
	SC_PROP(float, light_strength, 1.f)
	SC_PROP(int, slope_facing, 0)
	SC_PROP(float, slope_facing_strength, 1.f)
	SC_PROP(float, sun_azimuth_degrees, 180.f)

	// N4 Moisture: 0 Any (off), 1 Wet, 2 Dry
	SC_PROP(int, moisture, 0)
	SC_PROP(float, moisture_strength, 1.f)
	SC_PROP(float, moisture_range, 15.f)

	// N5 Edges of the area: 0 Anywhere (off), 1 Near the edge, 2 Away from the edge
	SC_PROP(int, edge_preference, 0)
	SC_PROP(float, edge_band, 10.f)
	SC_PROP(float, edge_strength, 1.f)
	SC_PROP(float, edge_lean_degrees, 0.f)

	// Filters
	SC_PROP(float, slope_min_degrees, 0.f)
	SC_PROP(float, slope_max_degrees, 90.f)
	SC_PROP(float, height_min, -100000.f)
	SC_PROP(float, height_max, 100000.f)
	SC_PROP(PackedInt32Array, allowed_textures, PackedInt32Array()) // empty = any
	SC_PROP(PackedInt32Array, forbidden_textures, PackedInt32Array())
	SC_PROP(float, texture_min_weight, 0.5f)
	SC_PROP(bool, noise_enabled, false)
	SC_PROP(float, noise_frequency, 0.02f)
	SC_PROP(float, noise_threshold, 0.5f)
	SC_PROP(float, noise_softness, 0.1f)
	SC_PROP(int, noise_octaves, 3)

	// D4: soft fades. Each curve gives a multiplier (0..1, clamped) across its own X range: slope curves map 0..90 degrees,
	// height curves map height_curve_from..height_curve_to metres onto the curve's X range. Empty = no effect.
	// Density curves thin the layer out; scale curves make it smaller. Editing a curve's points re-scatters.
	Ref<Curve> slope_density_curve, slope_scale_curve, height_density_curve, height_scale_curve;
	void set_slope_density_curve(const Ref<Curve> &v) { set_curve_ref(slope_density_curve, v); }
	Ref<Curve> get_slope_density_curve() const { return slope_density_curve; }
	void set_slope_scale_curve(const Ref<Curve> &v) { set_curve_ref(slope_scale_curve, v); }
	Ref<Curve> get_slope_scale_curve() const { return slope_scale_curve; }
	void set_height_density_curve(const Ref<Curve> &v) { set_curve_ref(height_density_curve, v); }
	Ref<Curve> get_height_density_curve() const { return height_density_curve; }
	void set_height_scale_curve(const Ref<Curve> &v) { set_curve_ref(height_scale_curve, v); }
	Ref<Curve> get_height_scale_curve() const { return height_scale_curve; }
	SC_PROP(float, height_curve_from, 0.f)
	SC_PROP(float, height_curve_to, 100.f)
	void on_curve_changed() { emit_changed(); }
	void set_curve_ref(Ref<Curve> &r_slot, const Ref<Curve> &p_value);

	// F1: terrain change around each instance (null = none)
	Ref<ScatterTerrainInfluence> terrain_influence;
	void set_terrain_influence(const Ref<ScatterTerrainInfluence> &v);
	Ref<ScatterTerrainInfluence> get_terrain_influence() const { return terrain_influence; }
	// D2: ground textures around each instance (null = none)
	Ref<ScatterGroundPaint> ground_paint;
	void set_ground_paint(const Ref<ScatterGroundPaint> &v);
	Ref<ScatterGroundPaint> get_ground_paint() const { return ground_paint; }
	// D2: this layer's texture filters (allowed / forbidden textures) see the ground paint of layers placed before it
	SC_PROP(bool, see_ground_paint, false)
	// D3: what this layer does near TerrainPaths: 0 Avoid (thins and shrinks toward them), 1 Ignore, 2 Only on paths,
	// 3 Near paths (within path_distance of the edge, like reeds along a river)
	int path_rule = 0;
	void set_path_rule(int v) { path_rule = v; emit_changed(); notify_property_list_changed(); }
	int get_path_rule() const { return path_rule; }
	SC_PROP(float, path_distance, 3.f)
	// 1.1 Along path (only for a layer in a TerrainPath's profile): spacing along the centre line, distance beyond the edge (+ random), jitter along the path (share
	// of the spacing), start (metres to the first one), alternate (Both: the right side half a spacing further), sides (0 Both, 1 Left, 2 Right, 3 Centre line), facing (0 Random, 1 Along, 2 Toward, 3 Away)
	// distribution: 0 Rows (the settings above), 1 Fill: density and clumps over the path's area. fill_area: 0 Path, 1 Verges
	// (verge_width beyond its edges), 2 Path and verges
	int path_distribution = 0;
	void set_path_distribution(int v) { path_distribution = v; emit_changed(); notify_property_list_changed(); }
	int get_path_distribution() const { return path_distribution; }
	int path_fill_area = 0;
	void set_path_fill_area(int v) { path_fill_area = v; emit_changed(); notify_property_list_changed(); }
	int get_path_fill_area() const { return path_fill_area; }
	SC_PROP(float, path_verge_width, 2.f)
	bool fills_path() const { return path_distribution == 1; }
	SC_PROP(float, path_spacing, 4.f)
	SC_PROP(float, path_start, 0.f)
	SC_PROP(float, path_offset, 0.5f)
	SC_PROP(float, path_offset_random, 0.f)
	SC_PROP(float, path_jitter, 0.f)
	SC_PROP(int, path_sides, 0)
	SC_PROP(bool, path_alternate, false)
	SC_PROP(int, path_facing, 1)
	SC_PROP(float, path_yaw_offset_degrees, 0.f)
	SC_PROP(String, path_zone, String()) // only in this zone of the path (TerrainPath.zones); empty = all along it

	// C1: collision for this layer's instances (empty = none, e.g. grass). Read by a TerrainCollider. Changing it does NOT
	// re-scatter anything; it only tells the collider (signal collision_changed).
	Ref<ScatterCollisionShape> collision;
	void set_collision(const Ref<ScatterCollisionShape> &v) { collision = v; emit_signal("collision_changed"); }
	Ref<ScatterCollisionShape> get_collision() const { return collision; }

	// Overlap rules (Array of ScatterAvoidRule). Targets must have a higher priority.
	Array avoid = Array();
	void set_avoid(Array v) { avoid = v; relink_rules(); emit_changed(); }
	Array get_avoid() const { return avoid; }
	// D9: Array of ScatterAttractRule. Targets must have a higher priority, like avoid.
	Array attract = Array();
	void set_attract(Array v) { attract = v; relink_rules(); emit_changed(); }
	Array get_attract() const { return attract; }
	// D2: soft avoid rules of this layer act like hard ones (full size, full density, no overlap).
	SC_PROP(bool, ignore_soft_rules, false)
	// Array of ScatterTextureOverrideMask: where the TerrainScatter's texture overrides show, this layer is placed (or not).
	Array texture_override_masks = Array();
	void set_texture_override_masks(Array v) { texture_override_masks = scatter_upgrade_overrides(v); relink_rules(); emit_changed(); }
	Array get_texture_override_masks() const { return texture_override_masks; }
	std::vector<Ref<ScatterTextureOverrideMask>> get_rule_masks() const; // valid ones only

	// L1 LOD: settings of "Generate LODs" (nothing happens until it is pressed). SC_TOOL_PROP: no `changed`, which
	// would re-scatter the layer although placement doesn't use them.
	SC_TOOL_PROP(int, lod_mesh_levels, 3)
	SC_TOOL_PROP(bool, lod_shadow_proxy, true) // L5: foliage casts shadows with its cheapest mesh level
	SC_TOOL_PROP(bool, lod_model_levels, true) // L4: the model's own LOD1, LOD2 ... as mesh levels when they are cheaper
	SC_TOOL_PROP(bool, lod_leaf_reduction, true) // L3: leaf cards: fewer, larger cards instead of the simplifier
	SC_TOOL_PROP(float, lod_leaf_pixel_error, 8.f)
	SC_TOOL_PROP(float, lod_leaf_distance, 0.f) // where the first fewer-leaves level starts; 0 = from lod_leaf_pixel_error
	SC_TOOL_PROP(float, lod_pixel_error, 1.f)
	SC_TOOL_PROP(float, lod_view_distance, 0.f) // how far the generated levels are drawn; 0 = Auto
	SC_TOOL_PROP(bool, lod_impostor, true)
	SC_TOOL_PROP(float, lod_impostor_distance, 0.f)
	SC_TOOL_PROP(int, lod_impostor_views, 12)
	SC_TOOL_PROP(int, lod_impostor_resolution, 128)
	SC_TOOL_PROP(bool, lod_impostor_hemisphere, true)
	SC_TOOL_PROP(float, lod_impostor_inner_shade, 0.35f)
	// L2 voxel shell: a closed 3D surface textured by the impostor's views, the level before the impostor (off: as before)
	SC_TOOL_PROP(bool, lod_voxel, false)
	SC_TOOL_PROP(int, lod_voxel_resolution, 32)
	SC_TOOL_PROP(float, lod_voxel_distance, 0.f)
	SC_TOOL_PROP(bool, lod_compress_textures, true)
	Dictionary generate_lods(Object *p_assets);
	Dictionary remove_generated_lods(Object *p_assets);

	// W1 wind: this layer's instances carry their area's and this layer's rows of the wind table (scatter_wind.h); a
	// wind material (Make wind materials, or your own shader with scatter_wind.gdshaderinc) moves them by what the
	// table holds. Off = the instance colour is exactly as before. wind_amount and wind_flutter only change the table:
	// no re-scatter (so they do not emit changed).
	SC_PROP(bool, wind_enabled, false)
	float wind_amount = 1.f;
	float wind_flutter = 1.f;
	int wind_slot = -1; // saved: this layer's row of the wind table (-1 = none yet)
	// Make wind materials only (like the lod_ settings): how many bands low-poly cards are cut into so they can bend.
	// 1 = not cut. Not read while scattering, so changing it re-scatters nothing.
	int wind_bend_bands = 4;
	void set_wind_bend_bands(int v) { wind_bend_bands = v < 1 ? 1 : (v > 8 ? 8 : v); }
	int get_wind_bend_bands() const { return wind_bend_bands; }
	void push_wind();
	void set_wind_amount(float v) {
		wind_amount = v < 0.f ? 0.f : v;
		push_wind();
	}
	float get_wind_amount() const { return wind_amount; }
	void set_wind_flutter(float v) {
		wind_flutter = v < 0.f ? 0.f : v;
		push_wind();
	}
	float get_wind_flutter() const { return wind_flutter; }
	void set_wind_slot(int v) {
		wind_slot = v;
		push_wind();
	}
	int get_wind_slot() const { return wind_slot; }
	// the layer's wind table slot for a scatter about to write its instances (claims one when needed; -1 = table full)
	int wind_slot_for_scatter();
	void make_wind_materials(Object *p_assets);
	Dictionary remove_wind_materials(Object *p_assets);

protected:
	static void _bind_methods();
	void _validate_property(PropertyInfo &p_property) const; // path_zone: a dropdown of the zones of the paths it is along
};

class ScatterProfile : public Resource {
	GDCLASS(ScatterProfile, Resource);

public:
	SC_PROP(int, global_seed, 1337)
	// D7: weak link (instance id) to the TerrainScatter that uses this profile, set by that node. Lets the avoid
	// dropdown offer layers of earlier TerrainScatter nodes ("<node>/<layer>"). 0 = unknown.
	int64_t owner_scatter_id = 0;
	Array layers = Array(); // Array of ScatterLayer
	void set_layers(Array v) { layers = v; relink(); emit_changed(); }
	Array get_layers() const { return layers; }

	// B5a: makes every layer and rule point back at its owner (needed for the avoid dropdown). Safe to call any time,
	// e.g. after a script appended to `layers` in place.
	void relink();
	// Names of the layers `p_layer` may avoid: all other layers that are placed before it (higher priority; same
	// priority = earlier in the list), in placement order. Uses the same ordering as the scatter itself.
	PackedStringArray get_avoidable_names(const ScatterLayer *p_layer) const;
	void notify_rules_changed();
	// B5b: true when an enabled layer is isolated. Isolate only applies inside the editor (see ScatterLayer::isolate).
	bool has_isolated() const;
	// B5b: whether p_layer is scattered right now, taking enabled and (in the editor) Isolate into account.
	bool layer_is_active(const ScatterLayer *p_layer) const;

	// B5c presets (scatter_presets.cpp): Meadow, Forest, Rocky Slope, Desert, Beach. B1 adds "Starter" (Trees, Rocks,
	// Grass), which is not listed by get_preset_names; unmatched Starter layers take the next unused mesh.
	static PackedStringArray get_preset_names();
	// New layers for a preset, in placement order with priorities set. p_assets (a Terrain3DAssets, may be null) is used
	// to guess mesh ids from mesh names; layers without a matching mesh get none. Empty array for an unknown name.
	static Array make_preset_layers(const String &p_name, Object *p_assets);
	// Replaces this profile's layers with a preset.
	void apply_preset(const String &p_name, Object *p_assets);

protected:
	static void _bind_methods();
};
