#include "scatter_resources.h"

#include <algorithm>
#include <cmath>
#include <vector>

#include <godot_cpp/classes/engine.hpp>
#include <godot_cpp/classes/scene_tree.hpp>
#include <godot_cpp/core/class_db.hpp>
#include <godot_cpp/variant/callable_method_pointer.hpp>
#include <godot_cpp/variant/utility_functions.hpp>

#include "scatter_inspector.h"
#include "scatter_lod.h"
#include "scatter_wind.h"
#include "terrain_area.h"
#include "terrain_scatter.h"

using namespace godot;

#define SC_BIND(CLS, NAME, VT) \
	ClassDB::bind_method(D_METHOD("set_" #NAME, "value"), &CLS::set_##NAME); \
	ClassDB::bind_method(D_METHOD("get_" #NAME), &CLS::get_##NAME); \
	ADD_PROPERTY(PropertyInfo(VT, #NAME), "set_" #NAME, "get_" #NAME);

#define SC_BIND_ENUM(CLS, NAME, HINT) \
	ClassDB::bind_method(D_METHOD("set_" #NAME, "value"), &CLS::set_##NAME); \
	ClassDB::bind_method(D_METHOD("get_" #NAME), &CLS::get_##NAME); \
	ADD_PROPERTY(PropertyInfo(Variant::INT, #NAME, PROPERTY_HINT_ENUM, HINT), "set_" #NAME, "get_" #NAME);

#define SC_BIND_RANGE(CLS, NAME, VT, HINT) \
	ClassDB::bind_method(D_METHOD("set_" #NAME, "value"), &CLS::set_##NAME); \
	ClassDB::bind_method(D_METHOD("get_" #NAME), &CLS::get_##NAME); \
	ADD_PROPERTY(PropertyInfo(VT, #NAME, PROPERTY_HINT_RANGE, HINT), "set_" #NAME, "get_" #NAME);

static String typed_array_hint(const String &p_class) {
	return String::num_int64(Variant::OBJECT) + "/" + String::num_int64(PROPERTY_HINT_RESOURCE_TYPE) + ":" + p_class;
}

// ------------------------------------------------------------------ item labels (see scatter_resources.h)
void scatter_label_watch(Resource *p_res, const Callable &p_update) {
	if (Engine::get_singleton()->is_editor_hint()) p_res->connect("changed", p_update);
}

void scatter_label_set(Resource *p_res, String &r_auto, const String &p_label) {
	if (!Engine::get_singleton()->is_editor_hint()) return;
	const String cur = p_res->get_name();
	if (!cur.is_empty() && cur != r_auto) return; // a name you gave it
	r_auto = p_label;
	if (cur == p_label) return;
	const bool blocked = p_res->is_blocking_signals();
	p_res->set_block_signals(true); // set_name emits `changed`: that would redo the scatter
	p_res->set_name(p_label);
	p_res->set_block_signals(blocked);
	scatter_label_renamed();
}

void scatter_label_validate(const Resource *p_res, const String &p_auto, PropertyInfo &p_property) {
	if (p_property.name != StringName("resource_name") || p_auto.is_empty() || p_res->get_name() != p_auto) return;
	p_property.usage &= ~PROPERTY_USAGE_STORAGE; // the generated summary is not saved
}

ScatterRule::ScatterRule() { scatter_label_watch(this, callable_mp(this, &ScatterRule::update_label)); }

// Just the target layer's name: the list it is in says what the rule does.
String ScatterRule::make_label() const { return layer_name.is_empty() ? String("(no layer)") : layer_name; }

ScatterCollisionEntry::ScatterCollisionEntry() {
	scatter_label_watch(this, callable_mp(this, &ScatterCollisionEntry::update_label));
	update_label();
}

void ScatterCollisionEntry::update_label() {
	if (!Engine::get_singleton()->is_editor_hint()) return;
	if (meshes_label.is_empty() || meshes_label_ids != mesh_ids) {
		meshes_label_ids = mesh_ids;
		meshes_label = mesh_ids.is_empty() ? String("no meshes") : String();
		for (int i = 0; i < mesh_ids.size() && i < 3; i++) meshes_label += (i ? ", " : "") + scatter_asset_label(true, mesh_ids[i]);
		if (mesh_ids.size() > 3) meshes_label += " +" + String::num_int64(mesh_ids.size() - 3);
	}
	scatter_label_set(this, auto_label, meshes_label);
}

void ScatterCollisionEntry::_validate_property(PropertyInfo &p_property) const { scatter_label_validate(this, auto_label, p_property); }

ScatterTextureOverride::ScatterTextureOverride() {
	scatter_label_watch(this, callable_mp(this, &ScatterTextureOverride::update_label));
	update_label();
}

// The texture's name ("Rock").
void ScatterTextureOverride::update_label() {
	if (!Engine::get_singleton()->is_editor_hint()) return;
	if (texture_label_id != texture) {
		texture_label_id = texture;
		texture_label = texture >= 0 ? scatter_asset_label(false, texture) : String("No texture");
	}
	scatter_label_set(this, auto_label, texture_label);
}

String ScatterTextureOverride::mask_name(Object *p_assets) const {
	const String cur = get_name();
	if (!cur.is_empty() && cur != auto_label) return cur;
	return scatter_texture_name(p_assets, texture);
}

// p_old (an old-named stand-in) as p_new's class: the settings it was loaded with, and its name.
template <typename L>
static Variant scatter_copy_as(const L *p_old, const Ref<Resource> &n) {
	if (!p_old->get_name().is_empty()) n->set_name(p_old->get_name()); // empty: the label (the texture's name) is made as usual
	n->set_local_to_scene(p_old->is_local_to_scene());
	const Array keys = p_old->values.keys();
	for (int i = 0; i < keys.size(); i++) n->set(keys[i], p_old->values[keys[i]]); // rule_name: still bound on the mask
	return n;
}

Array scatter_upgrade_overrides(const Array &p_items) {
	bool any = false;
	for (int i = 0; i < p_items.size() && !any; i++) {
		const Object *o = p_items[i];
		any = Object::cast_to<ScatterTextureRule>(o) || Object::cast_to<ScatterTextureRuleMask>(o);
	}
	if (!any) return p_items;
	Array out = p_items.duplicate(); // keeps the array's element type
	for (int i = 0; i < out.size(); i++) {
		const Object *o = out[i];
		if (const ScatterTextureRule *r = Object::cast_to<ScatterTextureRule>(o)) out[i] = scatter_copy_as(r, memnew(ScatterTextureOverride));
		else if (const ScatterTextureRuleMask *m = Object::cast_to<ScatterTextureRuleMask>(o)) out[i] = scatter_copy_as(m, memnew(ScatterTextureOverrideMask));
	}
	return out;
}

ScatterTextureOverrideMask::ScatterTextureOverrideMask() {
	scatter_label_watch(this, callable_mp(this, &ScatterTextureOverrideMask::update_label));
	update_label();
}

// "Only: Rock" / "Never: Rock"
void ScatterTextureOverrideMask::update_label() {
	if (!Engine::get_singleton()->is_editor_hint()) return;
	scatter_label_set(this, auto_label, String(mode == 1 ? "Never: " : "Only: ") + (override_name.is_empty() ? String("(none)") : override_name));
}

void ScatterTextureOverrideMask::_bind_methods() {
	SC_BIND(ScatterTextureOverrideMask, override_name, Variant::STRING)
	// renamed from rule_name: old scenes still set it
	ClassDB::bind_method(D_METHOD("set_rule_name", "value"), &ScatterTextureOverrideMask::set_override_name);
	ClassDB::bind_method(D_METHOD("get_rule_name"), &ScatterTextureOverrideMask::get_override_name);
	ADD_PROPERTY(PropertyInfo(Variant::STRING, "rule_name", PROPERTY_HINT_NONE, "", PROPERTY_USAGE_NONE), "set_rule_name", "get_rule_name");
	ClassDB::bind_method(D_METHOD("set_mode", "value"), &ScatterTextureOverrideMask::set_mode);
	ClassDB::bind_method(D_METHOD("get_mode"), &ScatterTextureOverrideMask::get_mode);
	ADD_PROPERTY(PropertyInfo(Variant::INT, "mode", PROPERTY_HINT_ENUM, "Only here,Never here"), "set_mode", "get_mode");
	SC_BIND_RANGE(ScatterTextureOverrideMask, min_weight, Variant::FLOAT, "0,1,0.01")
}

// override_name: a dropdown of the texture override names of the TerrainScatter that scatters this layer (of every TerrainScatter
// in the scene when that isn't known yet). Typing another name is still possible.
void ScatterTextureOverrideMask::_validate_property(PropertyInfo &p_property) const {
	scatter_label_validate(this, auto_label, p_property);
	if (p_property.name != StringName("override_name") || !Engine::get_singleton()->is_editor_hint()) return;
	PackedStringArray names;
	auto add = [&](TerrainScatter *ts) {
		if (!ts) return;
		const PackedStringArray n = ts->get_texture_override_names();
		for (int i = 0; i < n.size(); i++)
			if (!names.has(n[i])) names.push_back(n[i]);
	};
	const ScatterLayer *layer = owner_layer_id ? Object::cast_to<ScatterLayer>(UtilityFunctions::instance_from_id(owner_layer_id)) : nullptr;
	const ScatterProfile *prof = layer && layer->owner_profile_id ? Object::cast_to<ScatterProfile>(UtilityFunctions::instance_from_id(layer->owner_profile_id)) : nullptr;
	if (prof && prof->owner_scatter_id) add(Object::cast_to<TerrainScatter>(UtilityFunctions::instance_from_id(prof->owner_scatter_id)));
	if (names.is_empty()) {
		SceneTree *tree = Object::cast_to<SceneTree>(Engine::get_singleton()->get_main_loop());
		if (tree) {
			const TypedArray<Node> nodes = tree->get_nodes_in_group(sc_groups::nodes);
			for (int i = 0; i < nodes.size(); i++) add(Object::cast_to<TerrainScatter>((Object *)nodes[i]));
		}
	}
	if (names.is_empty()) return;
	p_property.hint = PROPERTY_HINT_ENUM_SUGGESTION;
	p_property.hint_string = String(",").join(names);
}

void ScatterRule::_bind_methods() {
	SC_BIND(ScatterRule, layer_name, Variant::STRING)
	SC_BIND(ScatterRule, only_mesh_ids, Variant::PACKED_INT32_ARRAY)
}

void ScatterRule::set_curve_slot(Ref<Curve> &r_slot, const Ref<Curve> &p_value) {
	const Callable cb = callable_mp(this, &ScatterRule::on_curve_changed);
	if (r_slot.is_valid() && r_slot->is_connected("changed", cb)) r_slot->disconnect("changed", cb);
	r_slot = p_value;
	if (r_slot.is_valid() && !r_slot->is_connected("changed", cb)) r_slot->connect("changed", cb);
	emit_changed();
}

// B5a: layer_name becomes a dropdown of the layers this rule may point at (typing another name is still possible, so a
// name from an older scene or a layer that is temporarily disabled is never lost). Needs the owner links set by
// ScatterLayer / ScatterProfile; without them the field stays a plain text box.
void ScatterRule::validate_layer_name(PropertyInfo &p_property) const {
	if (p_property.name != StringName("layer_name") || owner_layer_id == 0) return;
	const ScatterLayer *layer = Object::cast_to<ScatterLayer>(UtilityFunctions::instance_from_id(owner_layer_id));
	if (!layer || layer->owner_profile_id == 0) return;
	const ScatterProfile *prof = Object::cast_to<ScatterProfile>(UtilityFunctions::instance_from_id(layer->owner_profile_id));
	if (!prof) return;
	p_property.hint = PROPERTY_HINT_ENUM_SUGGESTION;
	p_property.hint_string = String(",").join(prof->get_avoidable_names(layer));
}

void ScatterAvoidRule::_bind_methods() {
	ClassDB::bind_method(D_METHOD("set_mode", "value"), &ScatterAvoidRule::set_mode);
	ClassDB::bind_method(D_METHOD("get_mode"), &ScatterAvoidRule::get_mode);
	ADD_PROPERTY(PropertyInfo(Variant::INT, "mode", PROPERTY_HINT_ENUM, "Hard,Soft"), "set_mode", "get_mode");
	SC_BIND_RANGE(ScatterAvoidRule, distance, Variant::FLOAT, "-50,50,0.01,or_less,or_greater,suffix:m")
	SC_BIND_RANGE(ScatterAvoidRule, hard_core, Variant::FLOAT, "-10,50,0.01,or_less,or_greater,suffix:m")
	SC_BIND_RANGE(ScatterAvoidRule, falloff_distance, Variant::FLOAT, "0,100,0.01,or_greater,suffix:m")
	SC_BIND_RANGE(ScatterAvoidRule, scale_at_edge, Variant::FLOAT, "0,1,0.01")
	SC_BIND_RANGE(ScatterAvoidRule, density_at_edge, Variant::FLOAT, "0,1,0.01")
	ClassDB::bind_method(D_METHOD("set_falloff_curve", "curve"), &ScatterAvoidRule::set_falloff_curve);
	ClassDB::bind_method(D_METHOD("get_falloff_curve"), &ScatterAvoidRule::get_falloff_curve);
	ADD_PROPERTY(PropertyInfo(Variant::OBJECT, "falloff_curve", PROPERTY_HINT_RESOURCE_TYPE, "Curve"), "set_falloff_curve", "get_falloff_curve");
}

// Hard shows `distance`, Soft shows the falloff settings. Hidden values stay in the file.
void ScatterAvoidRule::_validate_property(PropertyInfo &p_property) const {
	validate_layer_name(p_property);
	const StringName n = p_property.name;
	bool hide = false;
	if (n == StringName("distance")) hide = mode != 0;
	else if (n == StringName("hard_core") || n == StringName("falloff_distance") || n == StringName("scale_at_edge") || n == StringName("density_at_edge") || n == StringName("falloff_curve")) hide = mode != 1;
	if (hide) p_property.usage = PROPERTY_USAGE_STORAGE;
}

void ScatterAttractRule::_bind_methods() {
	SC_BIND_RANGE(ScatterAttractRule, max_distance, Variant::FLOAT, "0,100,0.01,or_greater,suffix:m")
	SC_BIND_RANGE(ScatterAttractRule, min_distance, Variant::FLOAT, "-50,50,0.01,or_less,or_greater,suffix:m")
	SC_BIND(ScatterAttractRule, scale_with_target, Variant::BOOL)
	SC_BIND(ScatterAttractRule, only_near, Variant::BOOL)
	SC_BIND_RANGE(ScatterAttractRule, strength, Variant::FLOAT, "0,20,0.01,or_greater")
	SC_BIND_RANGE(ScatterAttractRule, softness, Variant::FLOAT, "0,1,0.01")
	ClassDB::bind_method(D_METHOD("set_falloff_curve", "curve"), &ScatterAttractRule::set_falloff_curve);
	ClassDB::bind_method(D_METHOD("get_falloff_curve"), &ScatterAttractRule::get_falloff_curve);
	ADD_PROPERTY(PropertyInfo(Variant::OBJECT, "falloff_curve", PROPERTY_HINT_RESOURCE_TYPE, "Curve"), "set_falloff_curve", "get_falloff_curve");
	ClassDB::bind_method(D_METHOD("set_orient", "value"), &ScatterAttractRule::set_orient);
	ClassDB::bind_method(D_METHOD("get_orient"), &ScatterAttractRule::get_orient);
	ADD_PROPERTY(PropertyInfo(Variant::INT, "orient", PROPERTY_HINT_ENUM, "None,Away from target,Toward target"), "set_orient", "get_orient");
	SC_BIND_RANGE(ScatterAttractRule, inherit_scale, Variant::FLOAT, "0,1,0.01")
}

void ScatterAttractRule::_validate_property(PropertyInfo &p_property) const {
	validate_layer_name(p_property);
}

void ScatterLayer::set_curve_ref(Ref<Curve> &r_slot, const Ref<Curve> &p_value) {
	const Callable cb = callable_mp(this, &ScatterLayer::on_curve_changed);
	if (r_slot.is_valid() && r_slot->is_connected("changed", cb)) r_slot->disconnect("changed", cb);
	r_slot = p_value;
	if (r_slot.is_valid() && !r_slot->is_connected("changed", cb)) r_slot->connect("changed", cb); // editing points re-scatters
	emit_changed();
}

// Object outline shows outline_height; Circle uses the layer's footprint and has nothing extra.
void ScatterTerrainInfluence::_validate_property(PropertyInfo &p_property) const {
	const StringName n = p_property.name;
	bool hide = false;
	if (n == StringName("outline_height")) hide = shape != 1;
	else if (n == StringName("instance_position")) hide = type != 0 && type != 1; // flatten / sink: the ground is the instance's base anyway
	else if (n == StringName("bumpiness")) hide = type == 2;
	if (hide) p_property.usage = PROPERTY_USAGE_STORAGE;
}

void ScatterTerrainInfluence::set_profile_curve(const Ref<Curve> &v) {
	const Callable cb = callable_mp(this, &ScatterTerrainInfluence::on_sub_changed);
	if (profile_curve.is_valid() && profile_curve->is_connected("changed", cb)) profile_curve->disconnect("changed", cb);
	profile_curve = v;
	if (profile_curve.is_valid() && !profile_curve->is_connected("changed", cb)) profile_curve->connect("changed", cb);
	emit_changed();
}

void ScatterGroundPaint::_bind_methods() {
	SC_BIND(ScatterGroundPaint, enabled, Variant::BOOL)
	SC_BIND(ScatterGroundPaint, textures, Variant::PACKED_INT32_ARRAY)
	SC_BIND(ScatterGroundPaint, texture_weights, Variant::PACKED_FLOAT32_ARRAY)
	ClassDB::bind_method(D_METHOD("set_shape", "value"), &ScatterGroundPaint::set_shape);
	ClassDB::bind_method(D_METHOD("get_shape"), &ScatterGroundPaint::get_shape);
	ADD_PROPERTY(PropertyInfo(Variant::INT, "shape", PROPERTY_HINT_ENUM, "Circle,Object outline,Crown"), "set_shape", "get_shape");
	ClassDB::bind_method(D_METHOD("set_overlap", "value"), &ScatterGroundPaint::set_overlap);
	ClassDB::bind_method(D_METHOD("get_overlap"), &ScatterGroundPaint::get_overlap);
	ADD_PROPERTY(PropertyInfo(Variant::INT, "overlap", PROPERTY_HINT_ENUM, "Strongest,Add up"), "set_overlap", "get_overlap");
	SC_BIND_RANGE(ScatterGroundPaint, offset, Variant::FLOAT, "-10,50,0.01,or_less,or_greater,suffix:m")
	SC_BIND_RANGE(ScatterGroundPaint, falloff, Variant::FLOAT, "0,50,0.01,or_greater,suffix:m")
	SC_BIND_RANGE(ScatterGroundPaint, strength, Variant::FLOAT, "0,1,0.01")
	SC_BIND_RANGE(ScatterGroundPaint, noise_amount, Variant::FLOAT, "0,5,0.01,or_greater,suffix:m")
	SC_BIND_RANGE(ScatterGroundPaint, noise_scale, Variant::FLOAT, "0.05,20,0.01,or_greater,suffix:m")
	SC_BIND_RANGE(ScatterGroundPaint, mix_scale, Variant::FLOAT, "0.05,50,0.01,or_greater,suffix:m")
	SC_BIND_RANGE(ScatterGroundPaint, blend_noise, Variant::FLOAT, "0,1,0.01")
	SC_BIND(ScatterGroundPaint, clear_other_paint, Variant::BOOL)
}

void ScatterTextureOverride::_bind_methods() {
	SC_BIND(ScatterTextureOverride, enabled, Variant::BOOL)
	SC_BIND(ScatterTextureOverride, texture, Variant::INT)
	SC_BIND_RANGE(ScatterTextureOverride, strength, Variant::FLOAT, "0,1,0.01")
	ADD_GROUP("Height", "height_");
	SC_BIND_RANGE(ScatterTextureOverride, height_min, Variant::FLOAT, "-1000,5000,0.1,or_less,or_greater,suffix:m")
	SC_BIND_RANGE(ScatterTextureOverride, height_max, Variant::FLOAT, "-1000,5000,0.1,or_less,or_greater,suffix:m")
	SC_BIND_RANGE(ScatterTextureOverride, height_falloff, Variant::FLOAT, "0,200,0.1,or_greater,suffix:m")
	ADD_GROUP("Slope", "slope_");
	SC_BIND_RANGE(ScatterTextureOverride, slope_min, Variant::FLOAT, "0,90,0.1,suffix:deg")
	SC_BIND_RANGE(ScatterTextureOverride, slope_max, Variant::FLOAT, "0,90,0.1,suffix:deg")
	SC_BIND_RANGE(ScatterTextureOverride, slope_falloff, Variant::FLOAT, "0,45,0.1,suffix:deg")
	ADD_GROUP("Facing", "facing_");
	SC_BIND_RANGE(ScatterTextureOverride, facing_amount, Variant::FLOAT, "0,1,0.01")
	SC_BIND_RANGE(ScatterTextureOverride, facing_direction, Variant::FLOAT, "0,360,1,suffix:deg")
	ADD_GROUP("Ground shape", "");
	ClassDB::bind_method(D_METHOD("set_ground_shape", "value"), &ScatterTextureOverride::set_ground_shape);
	ClassDB::bind_method(D_METHOD("get_ground_shape"), &ScatterTextureOverride::get_ground_shape);
	ADD_PROPERTY(PropertyInfo(Variant::INT, "ground_shape", PROPERTY_HINT_ENUM, "Any,Hollows,Ridges"), "set_ground_shape", "get_ground_shape");
	SC_BIND_RANGE(ScatterTextureOverride, shape_depth, Variant::FLOAT, "0.05,10,0.01,or_greater,suffix:m")
	SC_BIND_RANGE(ScatterTextureOverride, shape_radius, Variant::FLOAT, "1,32,0.5,suffix:m")
	ADD_GROUP("Paths", "");
	ClassDB::bind_method(D_METHOD("set_near_paths", "value"), &ScatterTextureOverride::set_near_paths);
	ClassDB::bind_method(D_METHOD("get_near_paths"), &ScatterTextureOverride::get_near_paths);
	ADD_PROPERTY(PropertyInfo(Variant::INT, "near_paths", PROPERTY_HINT_ENUM, "Anywhere,Near paths,Away from paths"), "set_near_paths", "get_near_paths");
	SC_BIND_ENUM(ScatterTextureOverride, path_kind, "Roads and rivers,Roads,Rivers")
	SC_BIND_RANGE(ScatterTextureOverride, path_distance, Variant::FLOAT, "0,50,0.1,or_greater,suffix:m")
	SC_BIND_RANGE(ScatterTextureOverride, path_falloff, Variant::FLOAT, "0,50,0.1,or_greater,suffix:m")
	ADD_GROUP("Noise", "noise_");
	SC_BIND_RANGE(ScatterTextureOverride, noise_amount, Variant::FLOAT, "0,1,0.01")
	SC_BIND_RANGE(ScatterTextureOverride, noise_scale, Variant::FLOAT, "0.5,200,0.1,or_greater,suffix:m")
	ADD_GROUP("", "");
	SC_BIND(ScatterTextureOverride, seed, Variant::INT)
}

// Ground shape and path settings show only when the rule uses them. Hidden values stay in the file.
void ScatterTextureOverride::_validate_property(PropertyInfo &p_property) const {
	const StringName n = p_property.name;
	bool hide = false;
	if (n == StringName("shape_depth") || n == StringName("shape_radius")) hide = ground_shape == 0;
	else if (n == StringName("path_kind") || n == StringName("path_distance") || n == StringName("path_falloff")) hide = near_paths == 0;
	if (hide) p_property.usage = PROPERTY_USAGE_STORAGE;
	scatter_label_validate(this, auto_label, p_property);
}

void ScatterLayer::set_ground_paint(const Ref<ScatterGroundPaint> &v) {
	const Callable cb = callable_mp(this, &ScatterLayer::on_curve_changed);
	if (ground_paint.is_valid() && ground_paint->is_connected("changed", cb)) ground_paint->disconnect("changed", cb);
	ground_paint = v;
	if (ground_paint.is_valid() && !ground_paint->is_connected("changed", cb)) ground_paint->connect("changed", cb);
	emit_changed();
}

void ScatterTerrainInfluence::_bind_methods() {
	SC_BIND(ScatterTerrainInfluence, enabled, Variant::BOOL)
	ClassDB::bind_method(D_METHOD("set_type", "value"), &ScatterTerrainInfluence::set_type);
	ClassDB::bind_method(D_METHOD("get_type"), &ScatterTerrainInfluence::get_type);
	ADD_PROPERTY(PropertyInfo(Variant::INT, "type", PROPERTY_HINT_ENUM, "Mound,Dip,Flatten,Sink"), "set_type", "get_type");
	ClassDB::bind_method(D_METHOD("set_shape", "value"), &ScatterTerrainInfluence::set_shape);
	ClassDB::bind_method(D_METHOD("get_shape"), &ScatterTerrainInfluence::get_shape);
	ADD_PROPERTY(PropertyInfo(Variant::INT, "shape", PROPERTY_HINT_ENUM, "Circle,Object outline"), "set_shape", "get_shape");
	SC_BIND_RANGE(ScatterTerrainInfluence, outline_height, Variant::FLOAT, "0.01,10,0.01,or_greater,suffix:m")
	SC_BIND_RANGE(ScatterTerrainInfluence, height, Variant::FLOAT, "0,10,0.01,or_greater,suffix:m")
	SC_BIND_RANGE(ScatterTerrainInfluence, offset, Variant::FLOAT, "-10,50,0.01,or_less,or_greater,suffix:m")
	SC_BIND_RANGE(ScatterTerrainInfluence, falloff, Variant::FLOAT, "0,50,0.01,or_greater,suffix:m")
	ClassDB::bind_method(D_METHOD("set_profile_curve", "curve"), &ScatterTerrainInfluence::set_profile_curve);
	ClassDB::bind_method(D_METHOD("get_profile_curve"), &ScatterTerrainInfluence::get_profile_curve);
	ADD_PROPERTY(PropertyInfo(Variant::OBJECT, "profile_curve", PROPERTY_HINT_RESOURCE_TYPE, "Curve"), "set_profile_curve", "get_profile_curve");
	ClassDB::bind_method(D_METHOD("set_instance_position", "value"), &ScatterTerrainInfluence::set_instance_position);
	ClassDB::bind_method(D_METHOD("get_instance_position"), &ScatterTerrainInfluence::get_instance_position);
	ADD_PROPERTY(PropertyInfo(Variant::INT, "instance_position", PROPERTY_HINT_ENUM, "Bedded in,On top"), "set_instance_position", "get_instance_position");
	ADD_GROUP("Randomness", "");
	SC_BIND_RANGE(ScatterTerrainInfluence, height_random, Variant::FLOAT, "0,1,0.01")
	SC_BIND_RANGE(ScatterTerrainInfluence, size_random, Variant::FLOAT, "0,1,0.01")
	SC_BIND_RANGE(ScatterTerrainInfluence, noise_amount, Variant::FLOAT, "0,5,0.01,or_greater,suffix:m")
	SC_BIND_RANGE(ScatterTerrainInfluence, noise_scale, Variant::FLOAT, "0.05,20,0.01,or_greater,suffix:m")
	SC_BIND_RANGE(ScatterTerrainInfluence, bumpiness, Variant::FLOAT, "0,1,0.01")
}

void ScatterLayer::set_terrain_influence(const Ref<ScatterTerrainInfluence> &v) {
	const Callable cb = callable_mp(this, &ScatterLayer::on_curve_changed);
	if (terrain_influence.is_valid() && terrain_influence->is_connected("changed", cb)) terrain_influence->disconnect("changed", cb);
	terrain_influence = v;
	if (terrain_influence.is_valid() && !terrain_influence->is_connected("changed", cb)) terrain_influence->connect("changed", cb);
	emit_changed();
}

void ScatterLayer::relink_rules() {
	for (const Ref<ScatterRule> &r : get_rules()) r->owner_layer_id = (int64_t)get_instance_id();
	for (const Ref<ScatterTextureOverrideMask> &m : get_rule_masks()) m->owner_layer_id = (int64_t)get_instance_id();
}

std::vector<Ref<ScatterTextureOverrideMask>> ScatterLayer::get_rule_masks() const {
	std::vector<Ref<ScatterTextureOverrideMask>> out;
	for (int i = 0; i < texture_override_masks.size(); i++) {
		Ref<ScatterTextureOverrideMask> m = texture_override_masks[i];
		if (m.is_valid()) out.push_back(m);
	}
	return out;
}

std::vector<Ref<ScatterRule>> ScatterLayer::get_rules() const {
	std::vector<Ref<ScatterRule>> out;
	for (const Array *arr : { &avoid, &attract }) {
		for (int i = 0; i < arr->size(); i++) {
			Ref<ScatterRule> r = (*arr)[i];
			if (r.is_valid()) out.push_back(r);
		}
	}
	return out;
}

void ScatterLayer::refresh_sibling_rules() {
	if (owner_profile_id == 0) return;
	ScatterProfile *prof = Object::cast_to<ScatterProfile>(UtilityFunctions::instance_from_id(owner_profile_id));
	if (prof) prof->notify_rules_changed();
}

void ScatterProfile::relink() {
	for (int i = 0; i < layers.size(); i++) {
		Ref<ScatterLayer> l = layers[i];
		if (l.is_null()) continue;
		l->owner_profile_id = (int64_t)get_instance_id();
		l->relink_rules();
	}
}

void ScatterProfile::notify_rules_changed() {
	for (int i = 0; i < layers.size(); i++) {
		Ref<ScatterLayer> l = layers[i];
		if (l.is_null()) continue;
		for (const Ref<ScatterRule> &r : l->get_rules()) r->notify_property_list_changed();
	}
}

bool ScatterProfile::has_isolated() const {
	for (int i = 0; i < layers.size(); i++) {
		Ref<ScatterLayer> l = layers[i];
		if (l.is_valid() && l->get_enabled() && l->get_isolate()) return true;
	}
	return false;
}

bool ScatterProfile::layer_is_active(const ScatterLayer *p_layer) const {
	if (!p_layer || !p_layer->get_enabled()) return false;
	if (Engine::get_singleton()->is_editor_hint() && has_isolated()) return p_layer->get_isolate();
	return true;
}

PackedStringArray ScatterProfile::get_avoidable_names(const ScatterLayer *p_layer) const {
	// same order the scatter uses: enabled layers, stable-sorted by priority (high first). The asking layer takes part
	// even when disabled so that its own position is known.
	std::vector<const ScatterLayer *> order;
	for (int i = 0; i < layers.size(); i++) {
		Ref<ScatterLayer> l = layers[i];
		if (l.is_null()) continue;
		if (l.ptr() == p_layer || l->get_enabled()) order.push_back(l.ptr());
	}
	std::stable_sort(order.begin(), order.end(), [](const ScatterLayer *a, const ScatterLayer *b) { return a->get_priority() > b->get_priority(); });
	PackedStringArray out;
	for (const ScatterLayer *l : order) {
		if (l == p_layer) break;
		const String n = l->get_layer_name();
		if (!n.is_empty()) out.push_back(n);
	}
	// D7: layers of earlier TerrainScatter nodes in the stack, as "<node>/<layer>"
	if (owner_scatter_id != 0) {
		if (TerrainScatter *ts = Object::cast_to<TerrainScatter>(UtilityFunctions::instance_from_id(owner_scatter_id))) out.append_array(ts->get_upstream_layer_names());
	}
	return out;
}

// C1
void ScatterCollisionShape::_bind_methods() {
	ClassDB::bind_method(D_METHOD("set_shape_type", "value"), &ScatterCollisionShape::set_shape_type);
	ClassDB::bind_method(D_METHOD("get_shape_type"), &ScatterCollisionShape::get_shape_type);
	ADD_PROPERTY(PropertyInfo(Variant::INT, "shape_type", PROPERTY_HINT_ENUM, "Box,Sphere,Capsule,Cylinder,Convex from mesh,From scene"), "set_shape_type", "get_shape_type");
	SC_BIND_RANGE(ScatterCollisionShape, size, Variant::VECTOR3, "0.01,100,0.01,or_greater,suffix:m")
	SC_BIND_RANGE(ScatterCollisionShape, radius, Variant::FLOAT, "0.01,50,0.01,or_greater,suffix:m")
	SC_BIND_RANGE(ScatterCollisionShape, height, Variant::FLOAT, "0.02,100,0.01,or_greater,suffix:m")
	SC_BIND_RANGE(ScatterCollisionShape, offset, Variant::VECTOR3, "-50,50,0.01,or_less,or_greater,suffix:m")
	SC_BIND(ScatterCollisionShape, simplify_convex, Variant::BOOL)
	ClassDB::bind_method(D_METHOD("set_scene", "value"), &ScatterCollisionShape::set_scene);
	ClassDB::bind_method(D_METHOD("get_scene"), &ScatterCollisionShape::get_scene);
	ADD_PROPERTY(PropertyInfo(Variant::OBJECT, "scene", PROPERTY_HINT_RESOURCE_TYPE, "PackedScene"), "set_scene", "get_scene");
}

// Only the fields that matter for the chosen shape type are shown.
void ScatterCollisionShape::_validate_property(PropertyInfo &p_property) const {
	const StringName n = p_property.name;
	bool hide = false;
	if (n == StringName("size")) hide = shape_type != 0;
	else if (n == StringName("radius")) hide = shape_type < 1 || shape_type > 3;
	else if (n == StringName("height")) hide = shape_type != 2 && shape_type != 3;
	else if (n == StringName("simplify_convex")) hide = shape_type != 4;
	else if (n == StringName("scene")) hide = shape_type != 5;
	if (hide) p_property.usage = PROPERTY_USAGE_STORAGE; // kept in the file, hidden in the inspector
}

void ScatterCollisionEntry::_bind_methods() {
	SC_BIND(ScatterCollisionEntry, mesh_ids, Variant::PACKED_INT32_ARRAY)
}

void ScatterLayer::_rename_in_areas(const String &p_old, const String &p_new) {
	const ScatterProfile *prof = owner_profile_id ? Object::cast_to<ScatterProfile>(UtilityFunctions::instance_from_id(owner_profile_id)) : nullptr;
	SceneTree *tree = Object::cast_to<SceneTree>(Engine::get_singleton()->get_main_loop());
	if (!prof || !tree) return;
	PackedStringArray users;
	const TypedArray<Node> nodes = tree->get_nodes_in_group(sc_groups::nodes);
	for (int i = 0; i < nodes.size(); i++) {
		TerrainScatter *ts = Object::cast_to<TerrainScatter>((Object *)nodes[i]);
		if (ts && ts->uses_profile(prof)) users.push_back(ts->get_name());
	}
	const TypedArray<Node> areas = tree->get_nodes_in_group(sc_groups::volumes);
	for (int i = 0; i < areas.size(); i++) {
		TerrainArea *a = Object::cast_to<TerrainArea>((Object *)areas[i]);
		if (!a) continue;
		TerrainScatter *own = a->get_scatter();
		auto renamed = [&](String n) {
			if (n == p_old && own && own->uses_profile(prof)) n = p_new;
			for (int u = 0; u < users.size(); u++)
				if (n == users[u] + String("/") + p_old) n = users[u] + String("/") + p_new;
			return n;
		};
		const Array rules = a->get_layer_overrides(); // per-layer overrides follow the rename too
		for (int k = 0; k < rules.size(); k++) {
			Ref<ScatterAreaRule> r = rules[k];
			if (r.is_valid() && !r->get_layer_name().is_empty() && renamed(r->get_layer_name()) != r->get_layer_name()) r->set_layer_name(renamed(r->get_layer_name()));
		}
		if (a->get_affected_layers().is_empty()) continue;
		const PackedStringArray old = a->get_affected_layers();
		PackedStringArray names;
		for (int k = 0; k < old.size(); k++) names.push_back(renamed(old[k]));
		if (names != old) a->set_affected_layers(names);
	}
}

void ScatterLayer::_validate_property(PropertyInfo &p_property) const {
	const String n = p_property.name;
	if (!n.begins_with("path_")) return;
	// rows and Fill each show their own settings; the other's keep their values
	const bool fill = fills_path();
	if (fill ? n == "path_spacing" || n == "path_start" || n == "path_offset" || n == "path_offset_random" || n == "path_jitter" || n == "path_alternate"
			 : n == "path_fill_area" || n == "path_verge_width")
		p_property.usage = PROPERTY_USAGE_STORAGE;
	if (fill && path_fill_area == 0 && n == "path_verge_width") p_property.usage = PROPERTY_USAGE_STORAGE;
	if (fill && path_sides != 3 && n == "path_sides") p_property.hint_string = "Both,Left,Right"; // (no centre line to fill)
	if (n != "path_zone") return;
	const ScatterProfile *prof = owner_profile_id ? Object::cast_to<ScatterProfile>(UtilityFunctions::instance_from_id(owner_profile_id)) : nullptr;
	const TerrainScatter *ts = prof && prof->owner_scatter_id ? Object::cast_to<TerrainScatter>(UtilityFunctions::instance_from_id(prof->owner_scatter_id)) : nullptr;
	if (!ts) return;
	PackedStringArray names;
	for (TerrainPath *pth : ts->find_paths()) {
		if (pth->get_profile().ptr() != prof) continue;
		const PackedStringArray z = pth->get_zone_names();
		for (int i = 0; i < z.size(); i++)
			if (!names.has(z[i])) names.push_back(z[i]);
	}
	p_property.hint = PROPERTY_HINT_ENUM_SUGGESTION;
	p_property.hint_string = String(",").join(names);
}

// Property layout (groups and order) as before B5c, which renamed the groups; the original names were kept on request.
void ScatterLayer::_bind_methods() {
	SC_BIND(ScatterLayer, enabled, Variant::BOOL)
	ClassDB::bind_method(D_METHOD("_rename_in_areas", "old_name", "new_name"), &ScatterLayer::_rename_in_areas);
	// B5b isolate: toggled from the profile's layer list only. Usage NONE: not in the layer inspector, never saved.
	ClassDB::bind_method(D_METHOD("set_isolate", "value"), &ScatterLayer::set_isolate);
	ClassDB::bind_method(D_METHOD("get_isolate"), &ScatterLayer::get_isolate);
	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "isolate", PROPERTY_HINT_NONE, "", PROPERTY_USAGE_NONE), "set_isolate", "get_isolate");
	SC_BIND(ScatterLayer, layer_name, Variant::STRING)
	SC_BIND(ScatterLayer, priority, Variant::INT)
	SC_BIND(ScatterLayer, mesh_ids, Variant::PACKED_INT32_ARRAY)
	ClassDB::bind_method(D_METHOD("set_variant_source", "scene"), &ScatterLayer::set_variant_source);
	ClassDB::bind_method(D_METHOD("get_variant_source"), &ScatterLayer::get_variant_source);
	ADD_PROPERTY(PropertyInfo(Variant::OBJECT, "variant_source", PROPERTY_HINT_RESOURCE_TYPE, "PackedScene"), "set_variant_source", "get_variant_source");
	SC_BIND(ScatterLayer, variant_weights, Variant::PACKED_FLOAT32_ARRAY)
	SC_BIND(ScatterLayer, seed, Variant::INT)
	ClassDB::bind_method(D_METHOD("set_name_seed", "value"), &ScatterLayer::set_name_seed);
	ClassDB::bind_method(D_METHOD("get_name_seed"), &ScatterLayer::get_name_seed);
	ADD_PROPERTY(PropertyInfo(Variant::INT, "name_seed", PROPERTY_HINT_NONE, "", PROPERTY_USAGE_STORAGE), "set_name_seed", "get_name_seed");

	ADD_GROUP("Placement", "");
	SC_BIND_RANGE(ScatterLayer, density, Variant::FLOAT, "0.0001,64,0.0001,or_greater,suffix:/m2")
	SC_BIND_RANGE(ScatterLayer, min_spacing, Variant::FLOAT, "0,100,0.01,or_greater,suffix:m")
	SC_BIND_RANGE(ScatterLayer, footprint_radius, Variant::FLOAT, "0,50,0.01,or_greater,suffix:m")
	SC_BIND(ScatterLayer, footprint_from_mesh, Variant::BOOL)
	SC_BIND(ScatterLayer, use_exclusion_raster, Variant::BOOL)
	SC_BIND_RANGE(ScatterLayer, raster_resolution, Variant::FLOAT, "0.05,4,0.01,or_greater,suffix:m/px")
	SC_BIND_RANGE(ScatterLayer, spacing_by_size, Variant::FLOAT, "0,1,0.01")
	SC_BIND(ScatterLayer, stream_near_camera, Variant::BOOL)

	ADD_GROUP("Transform", "");
	SC_BIND_RANGE(ScatterLayer, scale_min, Variant::FLOAT, "0.01,50,0.01,or_greater")
	SC_BIND_RANGE(ScatterLayer, scale_max, Variant::FLOAT, "0.01,50,0.01,or_greater")
	SC_BIND_RANGE(ScatterLayer, y_scale_variation, Variant::FLOAT, "0,1,0.01")
	SC_BIND_RANGE(ScatterLayer, yaw_random, Variant::FLOAT, "0,1,0.01")
	SC_BIND_RANGE(ScatterLayer, tilt_max_degrees, Variant::FLOAT, "0,90,0.1,suffix:deg")
	SC_BIND_RANGE(ScatterLayer, align_to_normal, Variant::FLOAT, "0,1,0.01")
	SC_BIND_RANGE(ScatterLayer, sink_depth, Variant::FLOAT, "-5,5,0.01,or_less,or_greater,suffix:m")
	SC_BIND_RANGE(ScatterLayer, sink_on_slopes, Variant::FLOAT, "0,5,0.01,or_greater,suffix:m")
	SC_BIND_RANGE(ScatterLayer, color_variation, Variant::FLOAT, "0,1,0.01")
	SC_BIND_RANGE(ScatterLayer, scale_skew, Variant::FLOAT, "0,1,0.01")
	SC_BIND_ENUM(ScatterLayer, slope_orientation, "Random,Downhill,Across slope")

	// N1-N5: natural placement. Everything off by default (the layer is placed as before).
	ADD_GROUP("Clumps", "clump_");
	SC_BIND_RANGE(ScatterLayer, clump_amount, Variant::FLOAT, "0,1,0.01")
	SC_BIND_RANGE(ScatterLayer, clump_radius, Variant::FLOAT, "0.1,50,0.1,or_greater,suffix:m")
	SC_BIND_RANGE(ScatterLayer, clump_spacing, Variant::FLOAT, "0.5,200,0.1,or_greater,suffix:m")
	SC_BIND_RANGE(ScatterLayer, clump_size_random, Variant::FLOAT, "0,1,0.01")
	SC_BIND_RANGE(ScatterLayer, clump_falloff, Variant::FLOAT, "0,1,0.01")
	SC_BIND_RANGE(ScatterLayer, clump_center_scale, Variant::FLOAT, "0,2,0.01,or_greater")
	SC_BIND_RANGE(ScatterLayer, clump_shape_noise, Variant::FLOAT, "0,1,0.01")
	SC_BIND_RANGE(ScatterLayer, clump_count_random, Variant::FLOAT, "0,1,0.01")

	ADD_GROUP("Light", "");
	SC_BIND_RANGE(ScatterLayer, canopy_radius, Variant::FLOAT, "0,30,0.1,or_greater,suffix:m")
	SC_BIND_ENUM(ScatterLayer, light, "Any,Sun,Shade")
	SC_BIND_RANGE(ScatterLayer, light_strength, Variant::FLOAT, "0,1,0.01")
	SC_BIND_ENUM(ScatterLayer, slope_facing, "Any,Toward the sun,Away from the sun")
	SC_BIND_RANGE(ScatterLayer, slope_facing_strength, Variant::FLOAT, "0,1,0.01")
	SC_BIND_RANGE(ScatterLayer, sun_azimuth_degrees, Variant::FLOAT, "0,360,1,suffix:deg")

	ADD_GROUP("Moisture", "");
	SC_BIND_ENUM(ScatterLayer, moisture, "Any,Wet,Dry")
	SC_BIND_RANGE(ScatterLayer, moisture_strength, Variant::FLOAT, "0,1,0.01")
	SC_BIND_RANGE(ScatterLayer, moisture_range, Variant::FLOAT, "2,100,0.5,or_greater,suffix:m")

	ADD_GROUP("Edges", "edge_");
	SC_BIND_ENUM(ScatterLayer, edge_preference, "Anywhere,Near the edge,Away from the edge")
	SC_BIND_RANGE(ScatterLayer, edge_band, Variant::FLOAT, "0.5,100,0.5,or_greater,suffix:m")
	SC_BIND_RANGE(ScatterLayer, edge_strength, Variant::FLOAT, "0,1,0.01")
	SC_BIND_RANGE(ScatterLayer, edge_lean_degrees, Variant::FLOAT, "0,30,0.1,suffix:deg")

	ADD_GROUP("Filters", "");
	SC_BIND_RANGE(ScatterLayer, slope_min_degrees, Variant::FLOAT, "0,90,0.1,suffix:deg")
	SC_BIND_RANGE(ScatterLayer, slope_max_degrees, Variant::FLOAT, "0,90,0.1,suffix:deg")
	SC_BIND_RANGE(ScatterLayer, height_min, Variant::FLOAT, "-1000,1000,0.1,or_less,or_greater,suffix:m")
	SC_BIND_RANGE(ScatterLayer, height_max, Variant::FLOAT, "-1000,1000,0.1,or_less,or_greater,suffix:m")
	SC_BIND(ScatterLayer, allowed_textures, Variant::PACKED_INT32_ARRAY)
	SC_BIND(ScatterLayer, forbidden_textures, Variant::PACKED_INT32_ARRAY)
	SC_BIND_RANGE(ScatterLayer, texture_min_weight, Variant::FLOAT, "0,1,0.01")
	ClassDB::bind_method(D_METHOD("set_texture_override_masks", "value"), &ScatterLayer::set_texture_override_masks);
	ClassDB::bind_method(D_METHOD("get_texture_override_masks"), &ScatterLayer::get_texture_override_masks);
	ADD_PROPERTY(PropertyInfo(Variant::ARRAY, "texture_override_masks", PROPERTY_HINT_TYPE_STRING, typed_array_hint("ScatterTextureOverrideMask")), "set_texture_override_masks", "get_texture_override_masks");
	ADD_PROPERTY(PropertyInfo(Variant::ARRAY, "texture_rule_masks", PROPERTY_HINT_NONE, "", PROPERTY_USAGE_NONE), "set_texture_override_masks", "get_texture_override_masks"); // the old name
	SC_BIND(ScatterLayer, noise_enabled, Variant::BOOL)
	SC_BIND_RANGE(ScatterLayer, noise_frequency, Variant::FLOAT, "0.0001,2,0.0001,or_greater,suffix:/m")
	SC_BIND_RANGE(ScatterLayer, noise_threshold, Variant::FLOAT, "0,1,0.01")
	SC_BIND_RANGE(ScatterLayer, noise_softness, Variant::FLOAT, "0,0.5,0.01")
	SC_BIND_RANGE(ScatterLayer, noise_octaves, Variant::INT, "1,6,1")
	// D4
	ClassDB::bind_method(D_METHOD("set_slope_density_curve", "curve"), &ScatterLayer::set_slope_density_curve);
	ClassDB::bind_method(D_METHOD("get_slope_density_curve"), &ScatterLayer::get_slope_density_curve);
	ADD_PROPERTY(PropertyInfo(Variant::OBJECT, "slope_density_curve", PROPERTY_HINT_RESOURCE_TYPE, "Curve"), "set_slope_density_curve", "get_slope_density_curve");
	ClassDB::bind_method(D_METHOD("set_slope_scale_curve", "curve"), &ScatterLayer::set_slope_scale_curve);
	ClassDB::bind_method(D_METHOD("get_slope_scale_curve"), &ScatterLayer::get_slope_scale_curve);
	ADD_PROPERTY(PropertyInfo(Variant::OBJECT, "slope_scale_curve", PROPERTY_HINT_RESOURCE_TYPE, "Curve"), "set_slope_scale_curve", "get_slope_scale_curve");
	ClassDB::bind_method(D_METHOD("set_height_density_curve", "curve"), &ScatterLayer::set_height_density_curve);
	ClassDB::bind_method(D_METHOD("get_height_density_curve"), &ScatterLayer::get_height_density_curve);
	ADD_PROPERTY(PropertyInfo(Variant::OBJECT, "height_density_curve", PROPERTY_HINT_RESOURCE_TYPE, "Curve"), "set_height_density_curve", "get_height_density_curve");
	ClassDB::bind_method(D_METHOD("set_height_scale_curve", "curve"), &ScatterLayer::set_height_scale_curve);
	ClassDB::bind_method(D_METHOD("get_height_scale_curve"), &ScatterLayer::get_height_scale_curve);
	ADD_PROPERTY(PropertyInfo(Variant::OBJECT, "height_scale_curve", PROPERTY_HINT_RESOURCE_TYPE, "Curve"), "set_height_scale_curve", "get_height_scale_curve");
	SC_BIND_RANGE(ScatterLayer, height_curve_from, Variant::FLOAT, "-1000,1000,0.1,or_less,or_greater,suffix:m")
	SC_BIND_RANGE(ScatterLayer, height_curve_to, Variant::FLOAT, "-1000,1000,0.1,or_less,or_greater,suffix:m")
	ClassDB::bind_method(D_METHOD("set_path_rule", "value"), &ScatterLayer::set_path_rule);
	ClassDB::bind_method(D_METHOD("get_path_rule"), &ScatterLayer::get_path_rule);
	ADD_PROPERTY(PropertyInfo(Variant::INT, "path_rule", PROPERTY_HINT_ENUM, "Avoid paths,Ignore paths,Only on paths,Near paths"), "set_path_rule", "get_path_rule");
	SC_BIND_RANGE(ScatterLayer, path_distance, Variant::FLOAT, "0,100,0.1,or_greater,suffix:m")

	ADD_GROUP("Along path", ""); // 1.1: used when the layer is in a TerrainPath's profile
	SC_BIND(ScatterLayer, path_zone, Variant::STRING)
	SC_BIND_ENUM(ScatterLayer, path_distribution, "Rows,Fill")
	SC_BIND_ENUM(ScatterLayer, path_fill_area, "Path,Verges,Path and verges")
	SC_BIND_RANGE(ScatterLayer, path_verge_width, Variant::FLOAT, "0.1,50,0.1,or_greater,suffix:m")
	SC_BIND_RANGE(ScatterLayer, path_spacing, Variant::FLOAT, "0.1,100,0.1,or_greater,suffix:m")
	SC_BIND_RANGE(ScatterLayer, path_start, Variant::FLOAT, "0,100,0.1,or_greater,suffix:m")
	SC_BIND_RANGE(ScatterLayer, path_offset, Variant::FLOAT, "-20,50,0.05,or_less,or_greater,suffix:m")
	SC_BIND_RANGE(ScatterLayer, path_offset_random, Variant::FLOAT, "0,20,0.05,or_greater,suffix:m")
	SC_BIND_RANGE(ScatterLayer, path_jitter, Variant::FLOAT, "0,1,0.01")
	SC_BIND_ENUM(ScatterLayer, path_sides, "Both,Left,Right,Centre line")
	SC_BIND(ScatterLayer, path_alternate, Variant::BOOL)
	SC_BIND_ENUM(ScatterLayer, path_facing, "Random,Along the path,Toward the path,Away from the path")
	SC_BIND_RANGE(ScatterLayer, path_yaw_offset_degrees, Variant::FLOAT, "-180,180,1,suffix:deg")

	ADD_GROUP("Terrain", "");
	ClassDB::bind_method(D_METHOD("set_terrain_influence", "value"), &ScatterLayer::set_terrain_influence);
	ClassDB::bind_method(D_METHOD("get_terrain_influence"), &ScatterLayer::get_terrain_influence);
	ADD_PROPERTY(PropertyInfo(Variant::OBJECT, "terrain_influence", PROPERTY_HINT_RESOURCE_TYPE, "ScatterTerrainInfluence"), "set_terrain_influence", "get_terrain_influence");
	ClassDB::bind_method(D_METHOD("set_ground_paint", "value"), &ScatterLayer::set_ground_paint);
	ClassDB::bind_method(D_METHOD("get_ground_paint"), &ScatterLayer::get_ground_paint);
	ADD_PROPERTY(PropertyInfo(Variant::OBJECT, "ground_paint", PROPERTY_HINT_RESOURCE_TYPE, "ScatterGroundPaint"), "set_ground_paint", "get_ground_paint");
	SC_BIND(ScatterLayer, see_ground_paint, Variant::BOOL)

	ADD_GROUP("Collision", "");
	ClassDB::bind_method(D_METHOD("set_collision", "value"), &ScatterLayer::set_collision);
	ClassDB::bind_method(D_METHOD("get_collision"), &ScatterLayer::get_collision);
	ADD_PROPERTY(PropertyInfo(Variant::OBJECT, "collision", PROPERTY_HINT_RESOURCE_TYPE, "ScatterCollisionShape"), "set_collision", "get_collision");
	ADD_SIGNAL(MethodInfo("collision_changed"));

	ADD_GROUP("Overlap", "");
	ClassDB::bind_method(D_METHOD("set_avoid", "value"), &ScatterLayer::set_avoid);
	ClassDB::bind_method(D_METHOD("get_avoid"), &ScatterLayer::get_avoid);
	ADD_PROPERTY(PropertyInfo(Variant::ARRAY, "avoid", PROPERTY_HINT_TYPE_STRING, typed_array_hint("ScatterAvoidRule")), "set_avoid", "get_avoid");
	ClassDB::bind_method(D_METHOD("set_attract", "value"), &ScatterLayer::set_attract);
	ClassDB::bind_method(D_METHOD("get_attract"), &ScatterLayer::get_attract);
	ADD_PROPERTY(PropertyInfo(Variant::ARRAY, "attract", PROPERTY_HINT_TYPE_STRING, typed_array_hint("ScatterAttractRule")), "set_attract", "get_attract");
	SC_BIND(ScatterLayer, ignore_soft_rules, Variant::BOOL)

	ADD_GROUP("Wind", "wind_"); // W1: the area's wind moves this layer (needs a wind material; see the row above)
	SC_BIND(ScatterLayer, wind_enabled, Variant::BOOL)
	ClassDB::bind_method(D_METHOD("set_wind_slot", "slot"), &ScatterLayer::set_wind_slot);
	ClassDB::bind_method(D_METHOD("get_wind_slot"), &ScatterLayer::get_wind_slot);
	SC_BIND_RANGE(ScatterLayer, wind_amount, Variant::FLOAT, "0,3,0.01,or_greater")
	SC_BIND_RANGE(ScatterLayer, wind_flutter, Variant::FLOAT, "0,3,0.01,or_greater")
	SC_BIND_RANGE(ScatterLayer, wind_bend_bands, Variant::INT, "1,8,1")
	ADD_PROPERTY(PropertyInfo(Variant::INT, "wind_slot", PROPERTY_HINT_NONE, "", PROPERTY_USAGE_STORAGE), "set_wind_slot", "get_wind_slot"); // its row of the wind table
	ClassDB::bind_method(D_METHOD("make_wind_materials", "terrain_assets"), &ScatterLayer::make_wind_materials, DEFVAL(Variant()));
	ClassDB::bind_method(D_METHOD("remove_wind_materials", "terrain_assets"), &ScatterLayer::remove_wind_materials, DEFVAL(Variant()));

	// L1: settings of the Generate LODs button (an editor tool; not used while scattering). Top to bottom in the order
	// the levels take over as the camera moves away: mesh levels, voxel shell, impostor, then where drawing ends.
	ADD_GROUP("LOD", "lod_");
	SC_BIND_RANGE(ScatterLayer, lod_pixel_error, Variant::FLOAT, "0.25,20,0.05,or_greater,suffix:px") // every automatic distance
	ADD_SUBGROUP("1. Mesh levels (close up)", "");
	SC_BIND_RANGE(ScatterLayer, lod_mesh_levels, Variant::INT, "0,8,1")
	SC_BIND(ScatterLayer, lod_model_levels, Variant::BOOL)
	SC_BIND(ScatterLayer, lod_shadow_proxy, Variant::BOOL)
	SC_BIND(ScatterLayer, lod_leaf_reduction, Variant::BOOL)
	SC_BIND_RANGE(ScatterLayer, lod_leaf_pixel_error, Variant::FLOAT, "1,32,0.5,or_greater,suffix:px")
	SC_BIND_RANGE(ScatterLayer, lod_leaf_distance, Variant::FLOAT, "0,2000,1,or_greater,suffix:m")
	ADD_SUBGROUP("2. Voxel shell (middle)", "lod_voxel_");
	SC_BIND(ScatterLayer, lod_voxel, Variant::BOOL)
	SC_BIND_RANGE(ScatterLayer, lod_voxel_distance, Variant::FLOAT, "0,2000,1,or_greater,suffix:m")
	SC_BIND_RANGE(ScatterLayer, lod_voxel_resolution, Variant::INT, "16,128,1")
	ADD_SUBGROUP("3. Impostor (far)", ""); // no prefix: lod_compress_textures must stay inside (a prefix ends the subgroup at the first name without it)
	SC_BIND(ScatterLayer, lod_impostor, Variant::BOOL)
	SC_BIND_RANGE(ScatterLayer, lod_impostor_distance, Variant::FLOAT, "0,2000,1,or_greater,suffix:m")
	SC_BIND_RANGE(ScatterLayer, lod_impostor_views, Variant::INT, "4,32,1")
	SC_BIND_RANGE(ScatterLayer, lod_impostor_resolution, Variant::INT, "32,512,16,suffix:px")
	SC_BIND(ScatterLayer, lod_impostor_hemisphere, Variant::BOOL)
	SC_BIND_RANGE(ScatterLayer, lod_impostor_inner_shade, Variant::FLOAT, "0,1,0.01")
	SC_BIND(ScatterLayer, lod_compress_textures, Variant::BOOL) // the impostor's textures (the voxel shell uses them too)
	ADD_SUBGROUP("4. End of drawing", "");
	SC_BIND_RANGE(ScatterLayer, lod_view_distance, Variant::FLOAT, "0,5000,1,or_greater,suffix:m")
	ADD_SUBGROUP("", "");
	ClassDB::bind_method(D_METHOD("generate_lods", "terrain_assets"), &ScatterLayer::generate_lods, DEFVAL(Variant()));
	ClassDB::bind_method(D_METHOD("remove_generated_lods", "terrain_assets"), &ScatterLayer::remove_generated_lods, DEFVAL(Variant()));
}

Dictionary ScatterLayer::generate_lods(Object *p_assets) { return scatter_generate_lods(this, p_assets ? p_assets : scatter_find_terrain_assets()); }
Dictionary ScatterLayer::remove_generated_lods(Object *p_assets) { return scatter_remove_lods(this, p_assets ? p_assets : scatter_find_terrain_assets()); }
void ScatterLayer::push_wind() {
	// a loaded slot is registered here (before new layers take slots); a slot another live layer holds is left alone:
	// wind_slot_for_scatter gives this one a new slot at its next scatter
	if (wind_slot < 0 || scatter_wind_claim(SCATTER_WIND_LAYER, wind_slot, get_instance_id(), false) < 0) return;
	scatter_wind_set_layer(wind_slot, wind_amount, wind_flutter);
}

int ScatterLayer::wind_slot_for_scatter() {
	const int s = scatter_wind_claim(SCATTER_WIND_LAYER, wind_slot, get_instance_id(), true);
	if (s != wind_slot) {
		const bool moved = wind_slot >= 0; // a copy of another layer (same saved slot): its stored instances carry the old one
		wind_slot = s;
		push_wind();
		if (moved) callable_mp((Resource *)this, &Resource::emit_changed).call_deferred();
	}
	return s;
}

void ScatterLayer::make_wind_materials(Object *p_assets) { scatter_make_wind(this, p_assets ? p_assets : scatter_find_terrain_assets()); }
Dictionary ScatterLayer::remove_wind_materials(Object *p_assets) { return scatter_remove_wind(this, p_assets ? p_assets : scatter_find_terrain_assets()); }

void ScatterProfile::_bind_methods() {
	SC_BIND(ScatterProfile, global_seed, Variant::INT)
	ClassDB::bind_method(D_METHOD("set_layers", "value"), &ScatterProfile::set_layers);
	ClassDB::bind_method(D_METHOD("get_layers"), &ScatterProfile::get_layers);
	ClassDB::bind_method(D_METHOD("has_isolated"), &ScatterProfile::has_isolated);
	ClassDB::bind_static_method("ScatterProfile", D_METHOD("get_preset_names"), &ScatterProfile::get_preset_names);
	ClassDB::bind_static_method("ScatterProfile", D_METHOD("make_preset_layers", "name", "assets"), &ScatterProfile::make_preset_layers, DEFVAL(Variant()));
	ClassDB::bind_method(D_METHOD("apply_preset", "name", "assets"), &ScatterProfile::apply_preset, DEFVAL(Variant()));
	ADD_PROPERTY(PropertyInfo(Variant::ARRAY, "layers", PROPERTY_HINT_TYPE_STRING, typed_array_hint("ScatterLayer")), "set_layers", "get_layers");
}
