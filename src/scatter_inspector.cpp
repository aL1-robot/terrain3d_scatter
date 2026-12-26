#include "scatter_inspector.h"
#include <godot_cpp/classes/engine.hpp>
#include <godot_cpp/classes/window.hpp>
#include <godot_cpp/classes/scene_tree.hpp>
#include "scatter_lod.h"
#include "scatter_wind.h"
#include "sculpt_editor.h"
#include "terrain_path.h"
#include "terrain_area.h"
#include "scatter_variants.h"

#include <algorithm>
#include <set>

#include <godot_cpp/classes/editor_interface.hpp>
#include <godot_cpp/classes/editor_undo_redo_manager.hpp>
#include <godot_cpp/classes/popup_menu.hpp>
#include <godot_cpp/classes/resource_loader.hpp>
#include <godot_cpp/classes/style_box_flat.hpp>
#include <godot_cpp/classes/undo_redo.hpp>
#include <godot_cpp/classes/texture2d.hpp>
#include <godot_cpp/classes/theme.hpp>
#include <godot_cpp/core/class_db.hpp>
#include <godot_cpp/variant/callable_method_pointer.hpp>
#include <godot_cpp/classes/os.hpp>
#include <godot_cpp/classes/editor_inspector.hpp>
#include <godot_cpp/classes/editor_resource_picker.hpp>
#include <godot_cpp/variant/typed_array.hpp>
#include <godot_cpp/variant/utility_functions.hpp>

#include "core/layer_order.h"
#include "scatter_editor_plugin.h"
#include "scatter_status.h"
#include "scatter_resources.h"
#include "terrain_collider.h"
#include "terrain_scatter.h"

using namespace godot;

static constexpr int T3D_MAX_TEXTURES = 32; // Terrain3D's control map stores texture ids 0..31

// ------------------------------------------------------------------ helpers
Object *scatter_find_terrain_assets() {
	Object *terrain = nullptr;
	if (ScatterEditorPlugin *pl = ScatterEditorPlugin::get_singleton()) {
		if (TerrainScatter *ts = pl->get_target()) terrain = ts->get_terrain_object();
	}
	if (!terrain) {
		Node *root = nullptr;
		if (Engine::get_singleton()->is_editor_hint()) {
			EditorInterface *ei = EditorInterface::get_singleton();
			root = ei ? ei->get_edited_scene_root() : nullptr;
		} else if (SceneTree *st = Object::cast_to<SceneTree>(Engine::get_singleton()->get_main_loop())) {
			root = st->get_current_scene() ? st->get_current_scene() : (Node *)st->get_root(); // tools called from a game script
		}
		if (root) {
			if (root->is_class("Terrain3D")) terrain = root;
			else {
				TypedArray<Node> found = root->find_children("*", "Terrain3D", true, false);
				if (!found.is_empty()) terrain = (Object *)found[0];
			}
		}
	}
	if (!terrain || !terrain->has_method("get_assets")) return nullptr;
	Variant av = terrain->call("get_assets");
	return (Object *)av;
}

static int asset_count(Object *p_assets, int p_kind) {
	if (!p_assets) return -1;
	const char *m = p_kind == ScatterAssetPicker::KIND_MESH ? "get_mesh_count" : "get_texture_count";
	if (!p_assets->has_method(m)) return -1;
	return (int)(int64_t)p_assets->call(m);
}

static Ref<Resource> asset_at(Object *p_assets, int p_kind, int p_id) {
	if (!p_assets) return Ref<Resource>();
	return p_assets->call(p_kind == ScatterAssetPicker::KIND_MESH ? "get_mesh_asset" : "get_texture_asset", p_id);
}

// Terrain3D keeps an asset's name in its own `name` (get_asset_name); get_name() is the empty resource_name.
static String asset_name(const Ref<Resource> &p_asset, int p_kind, int p_id) {
	String n;
	if (p_asset.is_valid()) n = p_asset->has_method("get_asset_name") ? String(p_asset->call("get_asset_name")) : p_asset->get_name();
	if (n.is_empty()) n = String(p_kind == ScatterAssetPicker::KIND_MESH ? "Mesh " : "Texture ") + String::num_int64(p_id);
	return n;
}

String scatter_texture_name(Object *p_assets, int p_id) {
	return asset_name(asset_at(p_assets, ScatterAssetPicker::KIND_TEXTURE, p_id), ScatterAssetPicker::KIND_TEXTURE, p_id);
}

String scatter_asset_label(bool p_mesh, int p_id) {
	const int kind = p_mesh ? ScatterAssetPicker::KIND_MESH : ScatterAssetPicker::KIND_TEXTURE;
	OS *os = OS::get_singleton();
	// resources can be loaded on a worker thread: the scene tree is only read from the main thread (the inspector
	// fills in the names when it opens the owner)
	Object *assets = os && os->get_thread_caller_id() == os->get_main_thread_id() ? scatter_find_terrain_assets() : nullptr;
	const int n = asset_count(assets, kind);
	if (n >= 0 && p_id >= n) return String(p_mesh ? "Mesh " : "Texture ") + String::num_int64(p_id) + " (missing)";
	return asset_name(n > 0 ? asset_at(assets, kind, p_id) : Ref<Resource>(), kind, p_id);
}

static bool labels_pending = false;

static void redraw_label_buttons() {
	labels_pending = false;
	EditorInterface *ei = EditorInterface::get_singleton();
	EditorInspector *insp = ei ? ei->get_inspector() : nullptr;
	if (!insp) return;
	const TypedArray<Node> pickers = insp->find_children("*", "EditorResourcePicker", true, false);
	for (int i = 0; i < pickers.size(); i++) {
		EditorResourcePicker *p = Object::cast_to<EditorResourcePicker>((Object *)pickers[i]);
		const Ref<Resource> r = p ? p->get_edited_resource() : Ref<Resource>();
		if (r.is_valid() && (Object::cast_to<ScatterTextureOverride>(r.ptr()) || Object::cast_to<ScatterRule>(r.ptr()) || Object::cast_to<ScatterCollisionEntry>(r.ptr()) ||
									Object::cast_to<ScatterAreaRule>(r.ptr()) || Object::cast_to<ScatterPathRule>(r.ptr()) || Object::cast_to<ScatterPathMesh>(r.ptr()) || Object::cast_to<ScatterPathModule>(r.ptr()) || Object::cast_to<ScatterPathFilter>(r.ptr()) || Object::cast_to<ScatterPathZone>(r.ptr()) || Object::cast_to<ScatterPaintLayer>(r.ptr()) || Object::cast_to<ScatterTextureOverrideMask>(r.ptr())))
			p->set_edited_resource(r); // redraws the button's text from resource_name
	}
}

void scatter_label_renamed() {
	OS *os = OS::get_singleton();
	if (labels_pending || !os || os->get_thread_caller_id() != os->get_main_thread_id()) return;
	labels_pending = true;
	callable_mp_static(&redraw_label_buttons).call_deferred();
}

void scatter_refresh_item_labels(Object *p_owner) {
	if (!p_owner) return;
	const TypedArray<Dictionary> props = p_owner->get_property_list();
	for (int i = 0; i < props.size(); i++) {
		const Dictionary d = props[i];
		if ((int)d["type"] != Variant::ARRAY) continue;
		const Variant v = p_owner->get(d["name"]);
		if (v.get_type() != Variant::ARRAY) continue;
		const Array a = v;
		for (int j = 0; j < a.size(); j++) {
			Object *o = a[j];
			if (ScatterTextureOverride *t = Object::cast_to<ScatterTextureOverride>(o)) t->refresh_label();
			else if (ScatterCollisionEntry *c = Object::cast_to<ScatterCollisionEntry>(o)) c->refresh_label();
		}
	}
}

static Ref<Texture2D> asset_icon(const Ref<Resource> &p_asset, int p_kind) {
	if (p_asset.is_null()) return Ref<Texture2D>();
	Ref<Texture2D> t;
	if (p_asset->has_method("get_thumbnail")) t = p_asset->call("get_thumbnail");
	if (t.is_null() && p_kind == ScatterAssetPicker::KIND_TEXTURE && p_asset->has_method("get_albedo_texture")) t = p_asset->call("get_albedo_texture");
	return t;
}

static String id_list(const std::vector<int> &p_ids) {
	String s;
	for (size_t i = 0; i < p_ids.size(); i++) s += (i ? ", " : "") + String::num_int64(p_ids[i]);
	return s;
}

static const ScatterProfile *owner_profile(const ScatterLayer *p_layer) {
	if (!p_layer || p_layer->owner_profile_id == 0) return nullptr;
	return Object::cast_to<ScatterProfile>(UtilityFunctions::instance_from_id(p_layer->owner_profile_id));
}

// ------------------------------------------------------------------ warnings
static String rule_problem(const ScatterLayer *p_layer, const ScatterRule *p_rule) {
	const bool attract = Object::cast_to<ScatterAttractRule>(p_rule) != nullptr;
	const String kind = attract ? "An attract rule" : "An avoid rule";
	const String verb = attract ? "Is attracted to '" : "Avoids '";
	const String name = p_rule->get_layer_name();
	if (name.is_empty()) return kind + String(" has no layer_name, so it does nothing.");
	if (const ScatterAttractRule *a = Object::cast_to<ScatterAttractRule>(p_rule)) { // D9
		if (a->get_max_distance() <= a->get_min_distance()) return String("Attract rule for '") + name + "': max_distance must be above min_distance, otherwise " + (a->get_only_near() ? "nothing is placed." : "the rule has no effect.");
	}
	const ScatterProfile *prof = owner_profile(p_layer);
	if (!prof) return String();
	if (name.contains("/")) { // D7: a layer of an earlier TerrainScatter node
		TerrainScatter *ts = prof->owner_scatter_id ? Object::cast_to<TerrainScatter>(UtilityFunctions::instance_from_id(prof->owner_scatter_id)) : nullptr;
		if (!ts || ts->get_upstream_layer_names().has(name)) return String();
		return verb + name + String("', but no TerrainScatter above this one (in the Scene dock, on the same terrain) has an enabled layer with that name, so the rule does nothing.");
	}
	const ScatterLayer *target = nullptr;
	Array ls = prof->get_layers();
	for (int i = 0; i < ls.size(); i++) {
		Ref<ScatterLayer> l = ls[i];
		if (l.is_valid() && l.ptr() != p_layer && l->get_layer_name() == name) {
			target = l.ptr();
			break;
		}
	}
	if (!target) return verb + name + "', but this profile has no other layer with that name, so the rule does nothing.";
	if (!target->get_enabled()) return verb + name + "', which is disabled, so the rule does nothing right now.";
	if (!prof->get_avoidable_names(p_layer).has(name)) {
		return verb + name + "', which is placed after this layer, so the rule is ignored. Rules only work against layers placed first: give '" + name + "' a higher priority.";
	}
	return String();
}

std::vector<ScatterWarning> scatter_layer_warnings(const ScatterLayer *p_layer, Object *p_assets) {
	std::vector<ScatterWarning> w;
	if (!p_layer) return w;
	const ScatterProfile *prof = owner_profile(p_layer);

	if (prof && prof->has_isolated() && p_layer->get_enabled() && !p_layer->get_isolate()) {
		w.push_back({ "", "Another layer is isolated, so this layer is hidden in the editor (its instances are cleared until Isolate is off)." });
	}

	// LOD: a voxel shell or impostor distance set by hand beyond where the asset stops being drawn is left out
	if (const float end = p_layer->get_lod_view_distance(); end > 0.f) {
		PackedStringArray beyond;
		if (p_layer->get_lod_leaf_reduction() && p_layer->get_lod_leaf_distance() >= end) beyond.push_back(String("the fewer-leaves level (") + String::num(p_layer->get_lod_leaf_distance(), 0) + " m)");
		if (p_layer->get_lod_voxel() && p_layer->get_lod_voxel_distance() >= end) beyond.push_back(String("the voxel shell (") + String::num(p_layer->get_lod_voxel_distance(), 0) + " m)");
		if (p_layer->get_lod_impostor() && p_layer->get_lod_impostor_distance() >= end) beyond.push_back(String("the impostor (") + String::num(p_layer->get_lod_impostor_distance(), 0) + " m)");
		if (!beyond.is_empty())
			w.push_back({ "lod_view_distance", String(", ").join(beyond) + " would start beyond lod_view_distance (" + String::num(end, 0) + " m), where the whole asset stops being drawn, so Generate LODs leaves " + (beyond.size() > 1 ? "them" : "it") + " out. Set lod_view_distance beyond " + (beyond.size() > 1 ? "them" : "it") + ", or 0 for Auto." });
	}

	// meshes
	const PackedInt32Array ids = p_layer->get_mesh_ids();
	if (ids.is_empty()) {
		w.push_back({ "mesh_ids", "No mesh selected, so this layer places nothing. Pick one or more meshes below." });
	} else {
		const int count = asset_count(p_assets, ScatterAssetPicker::KIND_MESH);
		std::vector<int> missing;
		for (int i = 0; i < ids.size(); i++) {
			if (ids[i] < 0 || (count >= 0 && ids[i] >= count)) missing.push_back(ids[i]);
		}
		if (!missing.empty()) {
			w.push_back({ "mesh_ids", String(missing.size() > 1 ? "Meshes " : "Mesh ") + id_list(missing) + (missing.size() > 1 ? " do" : " does") +
					" not exist in Terrain3D's assets" + (count >= 0 ? String(" (it has ") + String::num_int64(count) + " mesh" + (count == 1 ? "" : "es") + ")" : String()) + "." });
		}
	}

	// D8: weights per mesh
	const PackedFloat32Array vw = p_layer->get_variant_weights();
	if (!vw.is_empty() && vw.size() != ids.size()) {
		w.push_back({ "variant_weights", String("variant_weights has ") + String::num_int64(vw.size()) + " entr" + (vw.size() == 1 ? "y" : "ies") + " for " + String::num_int64(ids.size()) +
				" mesh" + (ids.size() == 1 ? "" : "es") + ". They pair up in order; missing weights count as 1, extra ones are ignored." });
	}

	// ranges
	if (p_layer->get_scale_max() < p_layer->get_scale_min()) {
		w.push_back({ "scale_max", "scale_max is smaller than scale_min. Scales still vary between the two, but footprints for overlap rules use scale_max and come out too small." });
	}
	if (p_layer->get_slope_max_degrees() < p_layer->get_slope_min_degrees()) {
		w.push_back({ "slope_max_degrees", "slope_max_degrees is below slope_min_degrees, so no ground matches and nothing is placed." });
	}
	if (p_layer->get_height_max() < p_layer->get_height_min()) {
		w.push_back({ "height_max", "height_max is below height_min, so no ground matches and nothing is placed." });
	}

	// textures
	const int tex_count = asset_count(p_assets, ScatterAssetPicker::KIND_TEXTURE);
	auto check_tex = [&](const PackedInt32Array &p_ids, const char *p_key) {
		std::vector<int> missing;
		for (int i = 0; i < p_ids.size(); i++) {
			const int id = p_ids[i];
			if (id < 0 || id >= T3D_MAX_TEXTURES || (tex_count >= 0 && id >= tex_count)) missing.push_back(id);
		}
		if (!missing.empty()) {
			w.push_back({ p_key, String(missing.size() > 1 ? "Textures " : "Texture ") + id_list(missing) + (missing.size() > 1 ? " do" : " does") + " not exist in Terrain3D's assets." });
		}
	};
	const PackedInt32Array allowed = p_layer->get_allowed_textures(), forbidden = p_layer->get_forbidden_textures();
	check_tex(allowed, "allowed_textures");
	check_tex(forbidden, "forbidden_textures");
	std::vector<int> both;
	for (int i = 0; i < allowed.size(); i++) {
		if (forbidden.has(allowed[i])) both.push_back(allowed[i]);
	}
	if (!both.empty()) {
		w.push_back({ "forbidden_textures", String(both.size() > 1 ? "Textures " : "Texture ") + id_list(both) + " are in both lists. Forbidden wins, so nothing is placed on " + (both.size() > 1 ? "them." : "it.") });
	}

	// D4: height curves need a real range
	if ((p_layer->get_height_density_curve().is_valid() || p_layer->get_height_scale_curve().is_valid()) && p_layer->get_height_curve_to() <= p_layer->get_height_curve_from()) {
		w.push_back({ "height_curve_to", "height_curve_to must be above height_curve_from, otherwise the height curves only use their first value." });
	}

	// D2: ground paint
	Ref<ScatterGroundPaint> gp = p_layer->get_ground_paint();
	if (gp.is_valid() && gp->get_enabled()) {
		const PackedInt32Array pt = gp->get_textures();
		if (pt.is_empty()) w.push_back({ "ground_paint", "ground_paint has no textures, so it paints nothing. Pick up to 4 in its textures grid." });
		else if (pt.size() > 4) w.push_back({ "ground_paint", "ground_paint uses only its first 4 textures." });
		check_tex(pt, "ground_paint");
	}

	// 1.1 a layer of a TerrainPath's own profile is placed along that path
	bool on_path = false;
	if (prof && prof->owner_scatter_id != 0) {
		if (TerrainScatter *ts = Object::cast_to<TerrainScatter>(UtilityFunctions::instance_from_id(prof->owner_scatter_id))) {
			for (TerrainPath *pth : ts->find_paths()) on_path = on_path || pth->get_profile().ptr() == prof;
		}
	}
	if (on_path && p_layer->fills_path()) {
		if (p_layer->get_path_sides() == 3) {
			w.push_back({ "path_sides", "Centre line is for rows. With path_distribution on Fill both sides are filled; pick Both, Left or Right." });
		}
	} else if (on_path) {
		if (p_layer->get_path_facing() != 0 && p_layer->get_yaw_random() >= 0.99f) {
			w.push_back({ "path_facing", "yaw_random is 1, so the rotation is fully random and path_facing has no effect. Lower yaw_random (0 = exactly as path_facing, 0.05 = about 9 degrees either way)." });
		}
		if (p_layer->get_path_alternate() && p_layer->get_path_sides() != 0) {
			w.push_back({ "path_alternate", "path_alternate only works with path_sides set to Both. For a layer on one side use path_start: half of path_spacing puts it between the other side's." });
		}
		if (p_layer->get_min_spacing() > 0.f && p_layer->get_min_spacing() > p_layer->get_path_spacing()) {
			w.push_back({ "min_spacing", "min_spacing is larger than path_spacing, so some of the spots along the path are dropped. Lower min_spacing to keep every spot." });
		}
	}

	// noise
	if (p_layer->get_noise_enabled() && p_layer->get_noise_threshold() - p_layer->get_noise_softness() >= 1.f) {
		w.push_back({ "noise_threshold", "noise_threshold is so high that the noise mask hides the whole layer." });
	}

	// overlap and attract rules
	bool any_soft = false;
	for (const Ref<ScatterRule> &r : p_layer->get_rules()) {
		const bool attract = Object::cast_to<ScatterAttractRule>(r.ptr()) != nullptr;
		if (const ScatterAvoidRule *a = Object::cast_to<ScatterAvoidRule>(r.ptr())) any_soft = any_soft || a->get_mode() == 1;
		const String p = rule_problem(p_layer, r.ptr());
		if (!p.is_empty()) w.push_back({ attract ? "attract" : "avoid", p });
	}
	if (p_layer->get_ignore_soft_rules() && any_soft) {
		w.push_back({ "ignore_soft_rules", "ignore_soft_rules is on: this layer's Soft avoid rules only keep the footprints apart (no shrinking, no thinning)." });
	}
	return w;
}

std::vector<ScatterWarning> scatter_rule_warnings(const ScatterRule *p_rule) {
	std::vector<ScatterWarning> w;
	if (!p_rule || p_rule->owner_layer_id == 0) return w;
	const ScatterLayer *layer = Object::cast_to<ScatterLayer>(UtilityFunctions::instance_from_id(p_rule->owner_layer_id));
	if (!layer) return w;
	const String p = rule_problem(layer, p_rule);
	if (!p.is_empty()) w.push_back({ "", p });
	return w;
}

// ------------------------------------------------------------------ inline warning
ScatterInlineWarning::ScatterInlineWarning() {
	set_autowrap_mode(TextServer::AUTOWRAP_WORD_SMART);
	add_theme_color_override("font_color", Color(1.f, 0.68f, 0.3f));
	set_custom_minimum_size(Vector2(50, 0));
	hide();
}

void ScatterInlineWarning::setup(Object *p_object, const String &p_key) {
	object_id = p_object ? p_object->get_instance_id() : 0;
	key = p_key;
	recompute();
}

void ScatterInlineWarning::recompute() {
	Object *o = object_id ? UtilityFunctions::instance_from_id((int64_t)object_id) : nullptr;
	std::vector<ScatterWarning> all;
	if (ScatterLayer *l = Object::cast_to<ScatterLayer>(o)) all = scatter_layer_warnings(l, scatter_find_terrain_assets());
	else if (ScatterRule *r = Object::cast_to<ScatterRule>(o)) all = scatter_rule_warnings(r);
	String text;
	for (const ScatterWarning &w : all) {
		if (w.key != key) continue;
		if (!text.is_empty()) text += "\n";
		text += String("Warning: ") + w.text;
	}
	if (text != get_text()) set_text(text);
	set_visible(!text.is_empty());
}

void ScatterInlineWarning::_notification(int p_what) {
	if (p_what == NOTIFICATION_READY) set_process(true);
	if (p_what == NOTIFICATION_PROCESS) {
		timer -= (float)get_process_delta_time();
		if (timer > 0.f) return;
		timer = 0.3f;
		recompute();
	}
}

// ------------------------------------------------------------------ asset picker
ScatterAssetPicker::ScatterAssetPicker() {
	box = memnew(VBoxContainer);
	info = memnew(Label);
	info->set_autowrap_mode(TextServer::AUTOWRAP_WORD_SMART);
	info->set_custom_minimum_size(Vector2(50, 0));
	info->add_theme_color_override("font_color", Color(0.75f, 0.75f, 0.75f));
	box->add_child(info);
	flow = memnew(HFlowContainer);
	box->add_child(flow);
	ids_edit = memnew(LineEdit);
	ids_edit->set_placeholder("none, e.g. 0, 3");
	ids_edit->set_tooltip_text("The selected IDs. You can also type them here (comma separated) and press Enter.");
	ids_edit->set_h_size_flags(Control::SIZE_EXPAND_FILL);
	ids_edit->connect("text_submitted", callable_mp(this, &ScatterAssetPicker::on_ids_submitted));
	ids_edit->connect("focus_exited", callable_mp(this, &ScatterAssetPicker::on_ids_focus_exited));
	HBoxContainer *ids_row = memnew(HBoxContainer);
	Label *ids_label = memnew(Label);
	ids_label->set_text("Selected IDs:");
	ids_row->add_child(ids_label);
	ids_row->add_child(ids_edit);
	box->add_child(ids_row);
	add_child(box);
	set_bottom_editor(box);
	add_focusable(ids_edit);
}

void ScatterAssetPicker::set_kind(int p_kind) {
	kind = p_kind;
}

PackedInt32Array ScatterAssetPicker::current_value() {
	Object *o = get_edited_object();
	if (!o) return PackedInt32Array();
	if (single) {
		PackedInt32Array v;
		const int id = (int)(int64_t)o->get(get_edited_property());
		if (id >= 0) v.push_back(id);
		return v;
	}
	return o->get(get_edited_property());
}

void ScatterAssetPicker::apply(const PackedInt32Array &p_value) {
	if (single) emit_changed(get_edited_property(), p_value.is_empty() ? -1 : p_value[p_value.size() - 1]);
	else emit_changed(get_edited_property(), p_value);
}

// Selected look: a thick border and a tint in the editor's accent colour; unselected buttons are dimmed.
Ref<StyleBoxFlat> scatter_selected_style() {
	Color accent(0.44f, 0.73f, 0.98f);
	if (EditorInterface *ei = EditorInterface::get_singleton()) {
		Ref<Theme> th = ei->get_editor_theme();
		if (th.is_valid() && th->has_color("accent_color", "Editor")) accent = th->get_color("accent_color", "Editor");
	}
	Ref<StyleBoxFlat> sb;
	sb.instantiate();
	sb->set_bg_color(Color(accent.r, accent.g, accent.b, 0.3f));
	sb->set_border_color(accent);
	sb->set_border_width_all(3);
	sb->set_corner_radius_all(4);
	sb->set_content_margin_all(4);
	return sb;
}

void ScatterAssetPicker::show_selected(int p_id, bool p_selected) {
	if (p_id < 0 || p_id >= (int)buttons.size()) return;
	Button *b = buttons[p_id];
	b->set_pressed_no_signal(p_selected);
	b->set_modulate(p_selected ? Color(1, 1, 1) : Color(0.6f, 0.6f, 0.6f));
}

void ScatterAssetPicker::rebuild_buttons(Object *p_assets, int p_count) {
	for (Button *b : buttons) b->queue_free();
	buttons.clear();
	const bool mesh = kind == KIND_MESH;
	const Ref<StyleBoxFlat> sel = scatter_selected_style();
	for (int id = 0; id < p_count; id++) {
		const Ref<Resource> a = asset_at(p_assets, kind, id);
		const String name = asset_name(a, kind, id);
		Button *b = memnew(Button);
		b->set_toggle_mode(true);
		b->set_text(name); // just the name; the id is in the tooltip
		b->add_theme_stylebox_override("pressed", sel);
		b->add_theme_stylebox_override("hover_pressed", sel);
		b->add_theme_color_override("font_pressed_color", Color(1, 1, 1));
		b->add_theme_color_override("font_hover_pressed_color", Color(1, 1, 1));
		b->set_tooltip_text(String(mesh ? "Mesh " : "Texture ") + String::num_int64(id) + ": " + name + "\nClick to add or remove it.");
		b->set_clip_text(true);
		b->set_text_overrun_behavior(TextServer::OVERRUN_TRIM_ELLIPSIS);
		const Ref<Texture2D> icon = asset_icon(a, kind);
		if (icon.is_valid()) {
			b->set_button_icon(icon);
			b->set_expand_icon(true);
			b->set_icon_alignment(HORIZONTAL_ALIGNMENT_CENTER);
			b->set_vertical_icon_alignment(VERTICAL_ALIGNMENT_TOP);
			b->set_custom_minimum_size(Vector2(84, 96));
		} else {
			b->set_custom_minimum_size(Vector2(84, 0));
		}
		b->connect("toggled", callable_mp(this, &ScatterAssetPicker::on_toggled).bind(id));
		flow->add_child(b);
		buttons.push_back(b);
	}
}

void ScatterAssetPicker::refresh(bool p_force_rebuild) {
	Object *assets = scatter_find_terrain_assets();
	const int count = std::max(0, asset_count(assets, kind));
	String sig = String::num_int64(assets ? (int64_t)assets->get_instance_id() : 0) + ":" + String::num_int64(count);
	for (int id = 0; id < count; id++) {
		const Ref<Resource> a = asset_at(assets, kind, id);
		sig += String("|") + asset_name(a, kind, id) + (asset_icon(a, kind).is_valid() ? "*" : "");
	}
	if (p_force_rebuild || sig != asset_signature) {
		asset_signature = sig;
		rebuild_buttons(assets, count);
	}

	const PackedInt32Array value = current_value();
	for (int id = 0; id < (int)buttons.size(); id++) show_selected(id, value.has(id));

	const bool mesh = kind == KIND_MESH;
	if (!assets) {
		info->set_text(String("Terrain3D not found. Select the TerrainScatter node (or open a scene with a Terrain3D) to pick from its ") + (mesh ? "meshes" : "textures") + ", or type IDs below.");
	} else if (count == 0) {
		info->set_text(mesh ? "Terrain3D has no meshes yet. Add them in the Terrain3D asset dock, then pick them here." : "Terrain3D has no textures yet. Add them in the Terrain3D asset dock, then pick them here.");
	} else if (value.is_empty()) {
		if (single) info->set_text(Object::cast_to<TerrainArea>(get_edited_object()) ? "Click the texture for the lake's bed and shore. None selected = the ground keeps its own." : "Click the texture this override puts on the ground.");
		else info->set_text(mesh ? "Click the meshes this layer places (several = random variants)." : "Click textures to select them. None selected = no texture limit.");
	} else {
		info->set_text(String());
	}
	info->set_visible(!info->get_text().is_empty());

	if (!ids_edit->has_focus()) {
		String t;
		for (int i = 0; i < value.size(); i++) t += (i ? ", " : "") + String::num_int64(value[i]);
		ids_edit->set_text(t);
	}
}

void ScatterAssetPicker::_update_property() {
	refresh(false);
}

void ScatterAssetPicker::_notification(int p_what) {
	if (p_what == NOTIFICATION_READY) set_process(true);
	if (p_what == NOTIFICATION_PROCESS) {
		// picks up meshes/textures added in the Terrain3D dock and thumbnails generated after the inspector opened
		poll_timer -= (float)get_process_delta_time();
		if (poll_timer > 0.f) return;
		poll_timer = 1.f;
		refresh(false);
	}
}

void ScatterAssetPicker::on_toggled(bool p_pressed, int p_id) {
	show_selected(p_id, p_pressed); // immediate feedback; the inspector confirms it on its next update
	PackedInt32Array v = current_value();
	if (single) { // one texture: picking another replaces it
		for (int id = 0; id < (int)buttons.size(); id++)
			if (id != p_id) show_selected(id, false);
		v.clear();
		if (p_pressed) v.push_back(p_id);
		apply(v);
		return;
	}
	if (p_pressed) {
		if (!v.has(p_id)) v.push_back(p_id);
	} else {
		PackedInt32Array out;
		for (int i = 0; i < v.size(); i++) {
			if (v[i] != p_id) out.push_back(v[i]);
		}
		v = out;
	}
	apply(v);
}

void ScatterAssetPicker::on_ids_submitted(const String &p_text) {
	PackedInt32Array v;
	const PackedStringArray parts = p_text.replace(" ", ",").split(",", false);
	for (int i = 0; i < parts.size(); i++) {
		const String s = parts[i].strip_edges();
		if (!s.is_valid_int()) continue;
		const int id = (int)s.to_int();
		if (!v.has(id)) v.push_back(id);
	}
	if (v != current_value()) apply(v);
	refresh(false);
}

void ScatterAssetPicker::on_ids_focus_exited() {
	on_ids_submitted(ids_edit->get_text());
}

// ------------------------------------------------------------------ inspector plugin
bool ScatterInspectorPlugin::_can_handle(Object *p_object) const {
	return Object::cast_to<ScatterLayer>(p_object) || Object::cast_to<ScatterRule>(p_object) || Object::cast_to<ScatterGroundPaint>(p_object) || Object::cast_to<ScatterTextureOverride>(p_object) || Object::cast_to<TerrainArea>(p_object) || Object::cast_to<ScatterProfile>(p_object) ||
			Object::cast_to<TerrainScatter>(p_object) || Object::cast_to<TerrainCollider>(p_object);
}

void ScatterInspectorPlugin::_parse_begin(Object *p_object) {
	scatter_refresh_item_labels(p_object); // the array items' buttons show texture / mesh names: the assets may have been renamed
	if (Object::cast_to<TerrainCollider>(p_object)) return;
	if (TerrainArea *vol = Object::cast_to<TerrainArea>(p_object)) { // outline / path tools (paths are volumes too)
		if (ScatterEditorPlugin *pl = ScatterEditorPlugin::get_singleton()) {
			if (vol->paints()) { // E1 (and a lake's bed)
				SculptPanel *sp = memnew(SculptPanel);
				sp->setup(vol);
				add_custom_control(sp);
			}
			add_custom_control(pl->create_outline_panel(vol));
		}
		return;
	}
	if (Object::cast_to<ScatterProfile>(p_object)) return;
	if (TerrainScatter *ts = Object::cast_to<TerrainScatter>(p_object)) { // D7: the stack list at the top of the inspector (shown with several nodes on the terrain)
		ScatterStatusPanel *panel = memnew(ScatterStatusPanel);
		panel->setup(ts);
		add_custom_control(panel);
		return;
	}
	ScatterInlineWarning *w = memnew(ScatterInlineWarning);
	w->setup(p_object, ""); // warnings about the layer or rule as a whole
	add_custom_control(w);
}

bool ScatterInspectorPlugin::_parse_property(Object *p_object, Variant::Type p_type, const String &p_name, PropertyHint p_hint_type, const String &p_hint_string, BitField<PropertyUsageFlags> p_usage_flags, bool p_wide) {
	if (Object::cast_to<TerrainScatter>(p_object) && p_name == "texture_overrides") { // live texture overrides: Bake
		ScatterRuleBakeRow *row = memnew(ScatterRuleBakeRow);
		row->setup(p_object);
		add_custom_control(row);
		return false;
	}
	if (Object::cast_to<TerrainScatter>(p_object) || Object::cast_to<TerrainCollider>(p_object)) return false;
	if (Object::cast_to<ScatterProfile>(p_object)) {
		if (p_name != "layers") return false;
		add_property_editor(p_name, memnew(ScatterLayerList)); // B5c
		return true;
	}
	if (Object::cast_to<TerrainPath>(p_object)) { // D3: path textures from thumbnails
		if (p_type != Variant::PACKED_INT32_ARRAY || (p_name != "center_textures" && p_name != "shoulder_textures" && p_name != "side_textures")) return false;
		ScatterAssetPicker *picker = memnew(ScatterAssetPicker);
		picker->set_kind(ScatterAssetPicker::KIND_TEXTURE);
		add_property_editor(p_name, picker);
		return true;
	}
	if (Object::cast_to<TerrainArea>(p_object)) {
		if (p_type == Variant::INT && p_name == "lake_bed_texture") { // Lake: the bed's and shore's texture from thumbnails
			ScatterAssetPicker *picker = memnew(ScatterAssetPicker);
			picker->set_kind(ScatterAssetPicker::KIND_TEXTURE);
			picker->set_single(true);
			add_property_editor(p_name, picker);
			return true;
		}
		if (p_name != "affected_layers") return false;
		add_property_editor(p_name, memnew(ScatterLayerPicker));
		return true;
	}
	if (Object::cast_to<ScatterGroundPaint>(p_object)) { // D2: pick the paint textures from thumbnails
		if (p_type != Variant::PACKED_INT32_ARRAY || p_name != "textures") return false;
		ScatterAssetPicker *picker = memnew(ScatterAssetPicker);
		picker->set_kind(ScatterAssetPicker::KIND_TEXTURE);
		add_property_editor(p_name, picker);
		return true;
	}
	if (Object::cast_to<ScatterTextureOverride>(p_object)) { // texture overrides: the rule's texture from thumbnails
		if (p_type != Variant::INT || p_name != "texture") return false;
		ScatterAssetPicker *picker = memnew(ScatterAssetPicker);
		picker->set_kind(ScatterAssetPicker::KIND_TEXTURE);
		picker->set_single(true);
		add_property_editor(p_name, picker);
		return true;
	}
	if (Object::cast_to<ScatterRule>(p_object)) { // D2 / D9: pick only_mesh_ids from thumbnails like a layer's meshes
		if (p_type != Variant::PACKED_INT32_ARRAY || p_name != "only_mesh_ids") return false;
		ScatterAssetPicker *picker = memnew(ScatterAssetPicker);
		picker->set_kind(ScatterAssetPicker::KIND_MESH);
		add_property_editor(p_name, picker);
		return true;
	}
	if (!Object::cast_to<ScatterLayer>(p_object)) return false;
	static const char *warned[] = { "mesh_ids", "scale_max", "slope_max_degrees", "height_max", "allowed_textures", "forbidden_textures", "noise_threshold", "avoid", "attract", "ignore_soft_rules", "height_curve_to", "variant_weights", "ground_paint", "lod_view_distance" };
	if (p_name == "lod_pixel_error") { // L1: the Generate LODs row at the top of the LOD group
		ScatterLodTools *t = memnew(ScatterLodTools);
		t->setup(Object::cast_to<ScatterLayer>(p_object));
		add_custom_control(t);
	}
	if (p_name == "wind_enabled") { // W1: the Make wind materials row at the top of the Wind group
		ScatterWindTools *t = memnew(ScatterWindTools);
		t->setup(Object::cast_to<ScatterLayer>(p_object));
		add_custom_control(t);
	}
	if (p_name == "variant_weights") { // D8: the import button sits between variant_source and the weights
		ScatterVariantImport *imp = memnew(ScatterVariantImport);
		imp->setup(Object::cast_to<ScatterLayer>(p_object));
		add_custom_control(imp);
	}
	for (const char *k : warned) {
		if (p_name == k) {
			ScatterInlineWarning *w = memnew(ScatterInlineWarning);
			w->setup(p_object, p_name);
			add_custom_control(w); // shown right above the field
			break;
		}
	}
	if (p_type == Variant::PACKED_INT32_ARRAY && (p_name == "mesh_ids" || p_name == "allowed_textures" || p_name == "forbidden_textures")) {
		ScatterAssetPicker *picker = memnew(ScatterAssetPicker);
		picker->set_kind(p_name == "mesh_ids" ? ScatterAssetPicker::KIND_MESH : ScatterAssetPicker::KIND_TEXTURE);
		add_property_editor(p_name, picker);
		return true;
	}
	return false;
}

// ------------------------------------------------------------------ layer picker
ScatterLayerPicker::ScatterLayerPicker() {
	box = memnew(VBoxContainer);
	add_child(box);
	set_bottom_editor(box);
}

void ScatterLayerPicker::refresh() {
	TerrainArea *a = Object::cast_to<TerrainArea>(get_edited_object());
	if (!a) return;
	const PackedStringArray value = a->get_affected_layers();
	const PackedStringArray choices = a->get_layer_choices();
	PackedStringArray names = choices;
	for (int i = 0; i < value.size(); i++)
		if (!names.has(value[i])) names.push_back(value[i]); // renamed or removed: shown so it can be unticked
	if (names != shown || (names.is_empty() && box->get_child_count() == 0)) {
		for (int i = box->get_child_count() - 1; i >= 0; i--) {
			Node *c = box->get_child(i);
			box->remove_child(c);
			c->queue_free();
		}
		boxes.clear();
		shown = names;
		for (int i = 0; i < names.size(); i++) {
			CheckBox *c = memnew(CheckBox);
			c->connect("toggled", callable_mp(this, &ScatterLayerPicker::on_toggled).bind(names[i]));
			box->add_child(c);
			boxes.push_back(c);
		}
		if (names.is_empty()) {
			Label *l = memnew(Label);
			l->set_text("No layers found. Add layers to this area's profile.");
			l->set_autowrap_mode(TextServer::AUTOWRAP_WORD_SMART);
			l->set_custom_minimum_size(Vector2(50, 0));
			box->add_child(l);
		}
	}
	for (int i = 0; i < (int)boxes.size(); i++) {
		const bool known = choices.has(shown[i]);
		// a protect area's pick of another node's layer stays valid while the area is a hole
		boxes[i]->set_text(known ? shown[i] : shown[i] + String(" (not used here)"));
		boxes[i]->set_tooltip_text(known ? String("Tick: this area affects the layer '") + shown[i] + "'." : String("No layer with this name can be affected by this area. Untick to remove it from the list."));
		boxes[i]->set_pressed_no_signal(value.has(shown[i]));
		boxes[i]->set_disabled(is_read_only());
	}
}

void ScatterLayerPicker::on_toggled(bool p_on, const String &p_name) {
	Object *o = get_edited_object();
	if (!o) return;
	const PackedStringArray old = o->get(get_edited_property());
	PackedStringArray value; // a new array: the undo step keeps the old one
	for (int i = 0; i < old.size(); i++)
		if (old[i] != p_name) value.push_back(old[i]);
	if (p_on) value.push_back(p_name);
	emit_changed(get_edited_property(), value);
}

void ScatterLayerPicker::_update_property() { poll_timer = 0.f; } // refreshed in _process, never inside a box's signal

void ScatterLayerPicker::_notification(int p_what) {
	if (p_what == NOTIFICATION_READY) {
		set_process(true);
		refresh();
	}
	if (p_what == NOTIFICATION_PROCESS) { // picks up layers added, renamed or removed meanwhile
		poll_timer -= (float)get_process_delta_time();
		if (poll_timer > 0.f) return;
		poll_timer = 0.5f;
		refresh();
	}
}

// ------------------------------------------------------------------ B5c layer list
static ScatterLayerList *list_from_id(uint64_t p_id) {
	return p_id ? Object::cast_to<ScatterLayerList>(UtilityFunctions::instance_from_id((int64_t)p_id)) : nullptr;
}

Variant ScatterLayerRow::_get_drag_data(const Vector2 &p_at_position) {
	ScatterLayerList *list = list_from_id(list_id);
	if (!list || drag_label.is_empty()) return Variant(); // the footer cannot be dragged
	Dictionary d;
	d["type"] = "scatter_layer_row";
	d["list"] = (int64_t)list_id;
	d["index"] = index;
	Label *preview = memnew(Label);
	preview->set_text(drag_label);
	set_drag_preview(preview);
	return d;
}

bool ScatterLayerRow::_can_drop_data(const Vector2 &p_at_position, const Variant &p_data) const {
	if (p_data.get_type() != Variant::DICTIONARY) return false;
	const Dictionary d = p_data;
	const String type = d.get("type", "");
	if (type == "scatter_layer_row") return (int64_t)d.get("list", 0) == (int64_t)list_id;
	if (type == "files") {
		const PackedStringArray files = d.get("files", PackedStringArray());
		for (int i = 0; i < files.size(); i++) {
			const String ext = files[i].get_extension().to_lower();
			if (ext == "tres" || ext == "res") return true;
		}
	}
	return false;
}

void ScatterLayerRow::_drop_data(const Vector2 &p_at_position, const Variant &p_data) {
	ScatterLayerList *list = list_from_id(list_id);
	if (!list) return;
	const Dictionary d = p_data;
	// dropping on the lower half of a row puts it below that row
	const int at = index + ((drag_label.is_empty() || p_at_position.y < get_size().y * 0.5f) ? 0 : 1);
	if (String(d.get("type", "")) == "scatter_layer_row") {
		list->call_deferred("move_row", (int)d.get("index", 0), at);
	} else {
		list->call_deferred("insert_layer_files", d.get("files", PackedStringArray()), at);
	}
}

void ScatterLayerList::_bind_methods() {
	// called deferred from ScatterLayerRow::_drop_data, so they must be bound
	ClassDB::bind_method(D_METHOD("move_row", "from", "to"), &ScatterLayerList::move_row);
	ClassDB::bind_method(D_METHOD("insert_layer_files", "paths", "at"), &ScatterLayerList::insert_layer_files);
}

ScatterLayerList::ScatterLayerList() {
	root = memnew(VBoxContainer);

	empty_label = memnew(Label);
	empty_label->set_text("No layers yet. Add one, pick a preset, or drop ScatterLayer files here.");
	empty_label->set_autowrap_mode(TextServer::AUTOWRAP_WORD_SMART);
	empty_label->set_custom_minimum_size(Vector2(50, 0));
	root->add_child(empty_label);

	all_enabled = memnew(CheckBox);
	all_enabled->set_text("All layers");
	all_enabled->set_tooltip_text("Turn every layer of this profile on or off at once. Ticked when all of them are on.\nCtrl+Z gives each layer back the state it had.");
	all_enabled->connect("toggled", callable_mp(this, &ScatterLayerList::on_all_enabled_toggled));
	root->add_child(all_enabled);

	rows_box = memnew(VBoxContainer);
	root->add_child(rows_box);

	footer = memnew(ScatterLayerRow);
	footer->set_mouse_filter(Control::MOUSE_FILTER_STOP); // drop target for "move to the end" and for layer files
	Button *add = memnew(Button);
	add->set_text("Add layer");
	add->set_tooltip_text("Add a new layer at the bottom (placed last). Top is placed first; drag rows to reorder. Drop ScatterLayer files on the list to add saved layers.");
	add->connect("pressed", callable_mp(this, &ScatterLayerList::on_add));
	footer->add_child(add);
	// presets: one menu instead of a row of five buttons
	MenuButton *presets = memnew(MenuButton);
	presets->set_text("Preset");
	presets->set_flat(false);
	presets->set_tooltip_text("Replace the layers with a starting point. Meshes are guessed from the terrain's mesh names; layers without a match get none (a warning says so). Undo with Ctrl+Z.");
	const PackedStringArray names = ScatterProfile::get_preset_names();
	for (int i = 0; i < names.size(); i++) presets->get_popup()->add_item(names[i], i);
	presets->get_popup()->connect("id_pressed", callable_mp(this, &ScatterLayerList::on_preset_menu));
	footer->add_child(presets);
	root->add_child(footer);

	preset_dialog = memnew(ConfirmationDialog);
	preset_dialog->set_title("Replace layers?");
	preset_dialog->set_ok_button_text("Replace");
	preset_dialog->connect("confirmed", callable_mp(this, &ScatterLayerList::on_preset_confirmed));
	root->add_child(preset_dialog);

	add_child(root);
	set_bottom_editor(root);
}

Ref<ScatterProfile> ScatterLayerList::get_profile() {
	return Ref<ScatterProfile>(Object::cast_to<ScatterProfile>(get_edited_object()));
}

std::vector<Ref<ScatterLayer>> ScatterLayerList::display_layers() {
	std::vector<Ref<ScatterLayer>> all;
	Ref<ScatterProfile> p = get_profile();
	if (p.is_null()) return all;
	Array ls = p->get_layers();
	std::vector<int> prio;
	for (int i = 0; i < ls.size(); i++) {
		Ref<ScatterLayer> l = ls[i];
		if (l.is_null()) continue; // empty array slots are dropped on the next edit
		all.push_back(l);
		prio.push_back(l->get_priority());
	}
	std::vector<Ref<ScatterLayer>> out;
	for (int i : sc::placement_order(prio)) out.push_back(all[i]);
	return out;
}

Ref<Texture2D> ScatterLayerList::icon(const char *p_name) const {
	EditorInterface *ei = EditorInterface::get_singleton();
	Ref<Theme> th = ei ? ei->get_editor_theme() : Ref<Theme>();
	if (th.is_null() || !th->has_icon(p_name, "EditorIcons")) return Ref<Texture2D>();
	return th->get_icon(p_name, "EditorIcons");
}

Button *ScatterLayerList::make_button(const char *p_icon, const String &p_fallback, const String &p_tooltip) {
	Button *b = memnew(Button);
	Ref<Texture2D> ic = icon(p_icon);
	if (ic.is_valid()) b->set_button_icon(ic);
	else b->set_text(p_fallback);
	b->set_flat(true);
	b->set_tooltip_text(p_tooltip);
	return b;
}

void ScatterLayerList::rebuild_rows(const std::vector<Ref<ScatterLayer>> &p_layers) {
	for (RowUi &r : rows) {
		// a focused name field fires focus_exited when it is freed; its row index would then point at a new row
		for (const Dictionary &c : r.name->get_signal_connection_list("focus_exited")) {
			const Callable cb = c["callable"];
			if (cb.get_object() == this) r.name->disconnect("focus_exited", cb);
		}
		r.row->queue_free();
	}
	rows.clear();
	row_ids.clear();
	const uint64_t self = get_instance_id();
	for (int i = 0; i < (int)p_layers.size(); i++) {
		RowUi r;
		r.row = memnew(ScatterLayerRow);
		r.row->list_id = self;
		r.row->index = i;
		r.row->set_tooltip_text("Drag to reorder. Top is placed first.");
		r.row->set_mouse_filter(Control::MOUSE_FILTER_STOP); // drags that start on the grip or the summary land here

		Ref<Texture2D> grip = icon("TripleBar");
		if (grip.is_valid()) {
			Button *g = memnew(Button);
			g->set_button_icon(grip);
			g->set_flat(true);
			g->set_mouse_filter(Control::MOUSE_FILTER_PASS); // drags go to the row
			g->set_focus_mode(Control::FOCUS_NONE);
			g->set_tooltip_text("Drag to reorder. Top is placed first.");
			r.row->add_child(g);
		}
		r.enabled = memnew(CheckBox);
		r.enabled->set_tooltip_text("Enabled");
		r.enabled->connect("toggled", callable_mp(this, &ScatterLayerList::on_enabled_toggled).bind(i));
		r.row->add_child(r.enabled);
		r.isolate = memnew(Button);
		r.isolate->set_text("Isolate");
		r.isolate->set_toggle_mode(true);
		r.isolate->set_tooltip_text("Isolate: show only this layer in the editor (several can be isolated). The other layers' instances are cleared until you turn it off, so turn it off before saving the terrain. Not saved, ignored in the game.");
		r.isolate->connect("toggled", callable_mp(this, &ScatterLayerList::on_isolate_toggled).bind(i));
		r.row->add_child(r.isolate);
		r.name = memnew(LineEdit);
		r.name->set_h_size_flags(Control::SIZE_EXPAND_FILL);
		r.name->set_custom_minimum_size(Vector2(60, 0));
		r.name->set_tooltip_text("Layer name (avoid rules that point at the old name are renamed too).");
		r.name->connect("text_submitted", callable_mp(this, &ScatterLayerList::on_name_submitted).bind(i));
		r.name->connect("focus_exited", callable_mp(this, &ScatterLayerList::on_name_focus_exited).bind(i));
		r.row->add_child(r.name);
		r.summary = memnew(Label);
		r.summary->set_mouse_filter(Control::MOUSE_FILTER_PASS);
		r.summary->set_clip_text(true); // never forces the inspector wider; the tooltip has the details
		r.summary->set_text_overrun_behavior(TextServer::OVERRUN_TRIM_ELLIPSIS);
		r.summary->set_custom_minimum_size(Vector2(40, 0));
		r.summary->set_h_size_flags(Control::SIZE_EXPAND_FILL);
		r.summary->set_stretch_ratio(0.8f);
		r.row->add_child(r.summary);
		Button *edit = make_button("Edit", "Edit", "Edit all settings of this layer");
		edit->connect("pressed", callable_mp(this, &ScatterLayerList::on_edit).bind(i));
		r.row->add_child(edit);
		// less frequent actions in one menu, to keep the row narrow
		r.menu = memnew(MenuButton);
		Ref<Texture2D> more = icon("GuiTabMenuHl");
		if (more.is_valid()) r.menu->set_button_icon(more);
		else r.menu->set_text("...");
		r.menu->set_tooltip_text("More: move, duplicate, remove");
		PopupMenu *pm = r.menu->get_popup();
		pm->add_icon_item(icon("MoveUp"), "Move up (placed earlier)", 0);
		pm->add_icon_item(icon("MoveDown"), "Move down (placed later)", 1);
		pm->add_separator();
		pm->add_icon_item(icon("Duplicate"), "Duplicate (the copy starts without meshes)", 2);
		pm->add_separator();
		pm->add_icon_item(icon("Remove"), "Remove (its scattered instances are cleared)", 3);
		pm->connect("id_pressed", callable_mp(this, &ScatterLayerList::on_row_menu).bind(i));
		r.row->add_child(r.menu);

		rows_box->add_child(r.row);
		rows.push_back(r);
		row_ids.push_back(p_layers[i]->get_instance_id());
	}
	footer->list_id = self;
	footer->index = (int)p_layers.size();
}

void ScatterLayerList::update_rows(const std::vector<Ref<ScatterLayer>> &p_layers) {
	Object *assets = scatter_find_terrain_assets();
	for (int i = 0; i < (int)rows.size() && i < (int)p_layers.size(); i++) {
		const Ref<ScatterLayer> &l = p_layers[i];
		RowUi &r = rows[i];
		r.row->drag_label = l->get_layer_name().is_empty() ? String("(unnamed)") : l->get_layer_name();
		r.enabled->set_pressed_no_signal(l->get_enabled());
		r.isolate->set_pressed_no_signal(l->get_isolate());
		if (!r.name->has_focus() && r.name->get_text() != l->get_layer_name()) r.name->set_text(l->get_layer_name());
		PopupMenu *pm = r.menu->get_popup();
		pm->set_item_disabled(pm->get_item_index(0), i == 0);
		pm->set_item_disabled(pm->get_item_index(1), i == (int)p_layers.size() - 1);

		const int n = l->get_mesh_ids().size();
		String s = n == 0 ? String("no mesh") : (String::num_int64(n) + (n == 1 ? " mesh" : " meshes"));
		s += String("  ") + String::num(l->get_density(), 3) + "/m2";
		const std::vector<ScatterWarning> w = scatter_layer_warnings(l.ptr(), assets);
		String tip = String("Priority ") + String::num_int64(l->get_priority()) + " (set from the row order)";
		if (!w.empty()) {
			s += String("  ") + String::num_int64((int64_t)w.size()) + (w.size() == 1 ? " warning" : " warnings");
			for (const ScatterWarning &x : w) tip += String("\n- ") + x.text;
		}
		if (r.summary->get_text() != s) r.summary->set_text(s);
		r.summary->set_tooltip_text(tip);
		r.summary->add_theme_color_override("font_color", w.empty() ? Color(0.75f, 0.75f, 0.75f) : Color(1.f, 0.68f, 0.3f));
	}
	empty_label->set_visible(p_layers.empty());
	bool all_on = !p_layers.empty();
	for (const Ref<ScatterLayer> &l : p_layers) all_on = all_on && l->get_enabled();
	all_enabled->set_visible(!p_layers.empty());
	all_enabled->set_pressed_no_signal(all_on);
}

void ScatterLayerList::refresh() {
	const std::vector<Ref<ScatterLayer>> layers = display_layers();
	std::vector<uint64_t> ids;
	for (const Ref<ScatterLayer> &l : layers) ids.push_back(l->get_instance_id());
	if (ids != row_ids) rebuild_rows(layers); // structure changed (add, remove, reorder, undo)
	update_rows(layers);
}

void ScatterLayerList::_update_property() {
	needs_refresh = true; // rebuilt in _process, never inside a button or drop callback
}

void ScatterLayerList::_notification(int p_what) {
	if (p_what == NOTIFICATION_READY) {
		set_process(true);
		refresh();
		needs_refresh = false;
	}
	if (p_what == NOTIFICATION_PROCESS) {
		poll_timer -= (float)get_process_delta_time();
		if (!needs_refresh && poll_timer > 0.f) return;
		poll_timer = 0.3f; // also picks up edits made inside a layer's own inspector and undo/redo
		needs_refresh = false;
		refresh();
	}
}

// ---- edits
void ScatterLayerList::commit_rows(const String &p_action, const std::vector<Ref<ScatterLayer>> &p_rows) {
	Ref<ScatterProfile> p = get_profile();
	ScatterEditorPlugin *pl = ScatterEditorPlugin::get_singleton();
	if (p.is_null()) return;
	const Array old_layers = p->get_layers().duplicate(); // the profile keeps its own array; keep a copy for undo
	Array new_layers;
	for (const Ref<ScatterLayer> &l : p_rows) new_layers.push_back(l);
	const std::vector<int> prio = sc::priorities_for_rows((int)p_rows.size());
	EditorUndoRedoManager *ur = pl ? pl->get_undo_redo_manager() : nullptr;
	if (!ur) { // no undo available: apply directly
		for (size_t i = 0; i < p_rows.size(); i++) p_rows[i]->set_priority(prio[i]);
		p->set_layers(new_layers);
		needs_refresh = true;
		return;
	}
	ur->create_action(p_action, UndoRedo::MERGE_DISABLE, p.ptr());
	for (size_t i = 0; i < p_rows.size(); i++) ur->add_do_method(p_rows[i].ptr(), "set_priority", prio[i]);
	ur->add_do_method(p.ptr(), "set_layers", new_layers);
	for (int i = 0; i < old_layers.size(); i++) {
		Ref<ScatterLayer> l = old_layers[i];
		if (l.is_valid()) ur->add_undo_method(l.ptr(), "set_priority", l->get_priority());
	}
	ur->add_undo_method(p.ptr(), "set_layers", old_layers);
	ur->commit_action();
	needs_refresh = true;
}

void ScatterLayerList::set_layer_property(int p_index, const StringName &p_property, const Variant &p_value, const String &p_action) {
	const std::vector<Ref<ScatterLayer>> layers = display_layers();
	if (p_index < 0 || p_index >= (int)layers.size()) return;
	const Ref<ScatterLayer> l = layers[p_index];
	const Variant old = l->get(p_property);
	if (old == p_value) return;
	ScatterEditorPlugin *pl = ScatterEditorPlugin::get_singleton();
	EditorUndoRedoManager *ur = pl ? pl->get_undo_redo_manager() : nullptr;
	if (!ur) {
		l->set(p_property, p_value);
	} else {
		ur->create_action(p_action, UndoRedo::MERGE_DISABLE, l.ptr());
		ur->add_do_property(l.ptr(), p_property, p_value);
		ur->add_undo_property(l.ptr(), p_property, old);
		ur->commit_action();
	}
	needs_refresh = true;
}

void ScatterLayerList::on_enabled_toggled(bool p_on, int p_index) {
	set_layer_property(p_index, "enabled", p_on, p_on ? "Enable scatter layer" : "Disable scatter layer");
}

// Every layer on or off, one undo step; undo gives each layer its own previous state back.
void ScatterLayerList::on_all_enabled_toggled(bool p_on) {
	const std::vector<Ref<ScatterLayer>> layers = display_layers();
	std::vector<Ref<ScatterLayer>> change;
	for (const Ref<ScatterLayer> &l : layers)
		if (l->get_enabled() != p_on) change.push_back(l);
	if (change.empty()) return;
	ScatterEditorPlugin *pl = ScatterEditorPlugin::get_singleton();
	EditorUndoRedoManager *ur = pl ? pl->get_undo_redo_manager() : nullptr;
	if (!ur) {
		for (const Ref<ScatterLayer> &l : change) l->set_enabled(p_on);
	} else {
		ur->create_action(p_on ? "Enable all scatter layers" : "Disable all scatter layers", UndoRedo::MERGE_DISABLE, get_profile().ptr());
		for (const Ref<ScatterLayer> &l : change) {
			ur->add_do_property(l.ptr(), "enabled", p_on);
			ur->add_undo_property(l.ptr(), "enabled", !p_on);
		}
		ur->commit_action();
	}
	needs_refresh = true;
}

void ScatterLayerList::on_isolate_toggled(bool p_on, int p_index) {
	set_layer_property(p_index, "isolate", p_on, p_on ? "Isolate scatter layer" : "Stop isolating scatter layer");
}

void ScatterLayerList::on_name_submitted(const String &p_text, int p_index) {
	const std::vector<Ref<ScatterLayer>> layers = display_layers();
	if (p_index < 0 || p_index >= (int)layers.size()) return;
	const Ref<ScatterLayer> l = layers[p_index];
	const String old_name = l->get_layer_name();
	String name = p_text.strip_edges();
	if (name.is_empty() || name == old_name) {
		rows[p_index].name->set_text(old_name);
		return;
	}
	std::set<std::string> taken;
	for (const Ref<ScatterLayer> &o : layers) {
		if (o != l) taken.insert(std::string(o->get_layer_name().utf8().get_data()));
	}
	name = String(sc::unique_name(std::string(name.utf8().get_data()), taken).c_str());
	ScatterEditorPlugin *pl = ScatterEditorPlugin::get_singleton();
	EditorUndoRedoManager *ur = pl ? pl->get_undo_redo_manager() : nullptr;
	if (!ur) {
		l->set_layer_name(name);
		needs_refresh = true;
		return;
	}
	ur->create_action("Rename scatter layer", UndoRedo::MERGE_DISABLE, l.ptr());
	ur->add_do_method(l.ptr(), "set_layer_name", name);
	ur->add_undo_method(l.ptr(), "set_layer_name", old_name);
	// so do hole and protect areas limited to this layer (a method of the layer: areas belong to another undo history)
	ur->add_do_method(l.ptr(), "_rename_in_areas", old_name, name);
	ur->add_undo_method(l.ptr(), "_rename_in_areas", name, old_name);
	// avoid and attract rules that pointed at the old name follow the rename
	for (const Ref<ScatterLayer> &o : layers) {
		for (const Ref<ScatterRule> &r : o->get_rules()) {
			if (r->get_layer_name() == old_name) {
				ur->add_do_method(r.ptr(), "set_layer_name", name);
				ur->add_undo_method(r.ptr(), "set_layer_name", old_name);
			}
		}
	}
	ur->commit_action();
	rows[p_index].name->set_text(name);
	needs_refresh = true;
}

void ScatterLayerList::on_name_focus_exited(int p_index) {
	if (p_index >= 0 && p_index < (int)rows.size()) on_name_submitted(rows[p_index].name->get_text(), p_index);
}

void ScatterLayerList::move_row(int p_from, int p_to) {
	std::vector<Ref<ScatterLayer>> layers = display_layers();
	std::vector<Ref<ScatterLayer>> before = layers;
	if (!sc::move_item(layers, p_from, p_to)) return;
	bool same = true;
	for (size_t i = 0; i < layers.size(); i++) same = same && layers[i] == before[i];
	if (same) return;
	commit_rows("Reorder scatter layers", layers);
}

void ScatterLayerList::on_row_menu(int p_id, int p_index) {
	switch (p_id) {
		case 0: on_up(p_index); break;
		case 1: on_down(p_index); break;
		case 2: on_duplicate(p_index); break;
		case 3: on_remove(p_index); break;
	}
}

void ScatterLayerList::on_preset_menu(int p_id) {
	const PackedStringArray names = ScatterProfile::get_preset_names();
	if (p_id >= 0 && p_id < names.size()) on_preset(names[p_id]);
}

void ScatterLayerList::on_up(int p_index) {
	move_row(p_index, p_index - 1);
}

void ScatterLayerList::on_down(int p_index) {
	move_row(p_index, p_index + 2);
}

void ScatterLayerList::on_edit(int p_index) {
	const std::vector<Ref<ScatterLayer>> layers = display_layers();
	if (p_index < 0 || p_index >= (int)layers.size()) return;
	// Deferred: edit_resource rebuilds the inspector right away, which deletes this list and the button that is still
	// inside its "pressed" signal. Calling it directly crashed the editor.
	if (EditorInterface *ei = EditorInterface::get_singleton()) ei->call_deferred("edit_resource", layers[p_index]);
}

static std::set<std::string> layer_names(const std::vector<Ref<ScatterLayer>> &p_layers) {
	std::set<std::string> out;
	for (const Ref<ScatterLayer> &l : p_layers) out.insert(std::string(l->get_layer_name().utf8().get_data()));
	return out;
}

void ScatterLayerList::on_duplicate(int p_index) {
	std::vector<Ref<ScatterLayer>> layers = display_layers();
	if (p_index < 0 || p_index >= (int)layers.size()) return;
	Ref<ScatterLayer> copy = layers[p_index]->duplicate_deep(); // also copies the avoid rules and the collision shape
	if (copy.is_null()) return;
	copy->set_layer_name(String(sc::unique_name(std::string(layers[p_index]->get_layer_name().utf8().get_data()), layer_names(layers)).c_str()));
	copy->set_mesh_ids(PackedInt32Array()); // one mesh is owned by one layer
	copy->set_isolate(false);
	layers.insert(layers.begin() + p_index + 1, copy);
	commit_rows("Duplicate scatter layer", layers);
}

void ScatterLayerList::on_remove(int p_index) {
	std::vector<Ref<ScatterLayer>> layers = display_layers();
	if (p_index < 0 || p_index >= (int)layers.size()) return;
	layers.erase(layers.begin() + p_index);
	commit_rows("Remove scatter layer", layers);
}

void ScatterLayerList::on_add() {
	std::vector<Ref<ScatterLayer>> layers = display_layers();
	Ref<ScatterLayer> l;
	l.instantiate();
	l->set_layer_name(String(sc::unique_name("Layer", layer_names(layers)).c_str()));
	l->set_seed((int)layers.size() + 1);
	layers.push_back(l);
	commit_rows("Add scatter layer", layers);
}

void ScatterLayerList::insert_layer_files(const PackedStringArray &p_paths, int p_at) {
	std::vector<Ref<ScatterLayer>> layers = display_layers();
	p_at = std::max(0, std::min(p_at, (int)layers.size()));
	int added = 0;
	for (int i = 0; i < p_paths.size(); i++) {
		Ref<ScatterLayer> l = ResourceLoader::get_singleton()->load(p_paths[i]);
		if (l.is_null()) continue;
		bool present = false;
		for (const Ref<ScatterLayer> &o : layers) present = present || o == l;
		if (present) continue; // the same layer resource twice would scatter twice
		layers.insert(layers.begin() + p_at + added, l);
		added++;
	}
	if (added > 0) commit_rows(added == 1 ? "Add scatter layer" : "Add scatter layers", layers);
}

void ScatterLayerList::on_preset(const String &p_name) {
	if (display_layers().empty()) {
		apply_preset(p_name);
		return;
	}
	pending_preset = p_name;
	preset_dialog->set_text(String("Replace the ") + String::num_int64((int64_t)display_layers().size()) + " layer(s) of this profile with the " + p_name +
			" preset?\n\nThe old layers' scattered instances are cleared. Ctrl+Z brings the old layers back.");
	preset_dialog->popup_centered();
}

void ScatterLayerList::on_preset_confirmed() {
	if (!pending_preset.is_empty()) apply_preset(pending_preset);
	pending_preset = String();
}

void ScatterLayerList::apply_preset(const String &p_name) {
	const Array ls = ScatterProfile::make_preset_layers(p_name, scatter_find_terrain_assets());
	std::vector<Ref<ScatterLayer>> layers;
	for (int i = 0; i < ls.size(); i++) {
		Ref<ScatterLayer> l = ls[i];
		if (l.is_valid()) layers.push_back(l);
	}
	if (!layers.empty()) commit_rows(String("Apply scatter preset: ") + p_name, layers);
}

// ------------------------------------------------------------------ live texture overrides: Bake
ScatterRuleBakeRow::ScatterRuleBakeRow() {
	bake = memnew(Button);
	bake->set_text("Bake texture overrides");
	bake->set_tooltip_text("Texture overrides show live while you edit them (in the editor only, like Terrain3D's autoshader). Bake writes them into the terrain's control map: then the game, the saved terrain data and layers' texture filters and override masks have them.\nOne undo step (Ctrl+Z puts the previous bake back).");
	add_child(bake);
	bake->connect("pressed", callable_mp(this, &ScatterRuleBakeRow::on_bake));
	info = memnew(Label);
	info->set_h_size_flags(Control::SIZE_EXPAND_FILL);
	info->set_clip_text(true);
	info->set_text_overrun_behavior(TextServer::OVERRUN_TRIM_ELLIPSIS);
	info->set_custom_minimum_size(Vector2(40, 0));
	add_child(info);
}

void ScatterRuleBakeRow::setup(Object *p_node) {
	node_id = p_node ? p_node->get_instance_id() : 0;
	refresh();
}

static void rule_bake_run(uint64_t p_node_id) {
	TerrainScatter *ts = Object::cast_to<TerrainScatter>(UtilityFunctions::instance_from_id((int64_t)p_node_id));
	if (!ts) return;
	ScatterEditorPlugin *pl = ScatterEditorPlugin::get_singleton();
	EditorUndoRedoManager *ur = pl ? pl->get_undo_redo_manager() : nullptr;
	if (!ur) {
		ts->bake_texture_overrides();
		return;
	}
	ur->create_action("Bake texture overrides", UndoRedo::MERGE_DISABLE, ts);
	ur->add_do_method(ts, "bake_texture_overrides");
	ur->add_undo_method(ts, "set_baked_autoshade", ts->get_baked_autoshade());
	ur->add_undo_method(ts, "set_baked_texture_overrides", ts->get_baked_texture_overrides());
	ur->commit_action();
}

// deferred: the inspector may be rebuilt while it runs, which frees this row
void ScatterRuleBakeRow::on_bake() { callable_mp_static(&rule_bake_run).bind(node_id).call_deferred(); }

void ScatterRuleBakeRow::refresh() {
	TerrainScatter *ts = Object::cast_to<TerrainScatter>(UtilityFunctions::instance_from_id((int64_t)node_id));
	if (!ts) return;
	const bool baked = ts->is_texture_overrides_baked(), baking = ts->is_texture_overrides_baking();
	bake->set_disabled(baked || baking);
	String t;
	Color c(1, 1, 1, 0.7f);
	if (baking) t = "Baking...";
	else if (baked) t = ts->get_texture_overrides().is_empty() ? String("No texture overrides") : String("Baked");
	else {
		t = "Live, not baked yet";
		c = Color(1.f, 0.8f, 0.35f);
	}
	if (info->get_text() != t) {
		info->set_text(t);
		info->set_tooltip_text(baked ? String("The terrain has these overrides.") : String("You see the overrides live in the editor; the terrain data, the game and layers' texture filters and override masks still have the last bake."));
	}
	info->set_modulate(c);
}

void ScatterRuleBakeRow::_notification(int p_what) {
	if (p_what == NOTIFICATION_READY) set_process(true);
	if (p_what == NOTIFICATION_PROCESS) {
		timer -= (float)get_process_delta_time();
		if (timer > 0.f) return;
		timer = 0.25f;
		refresh();
	}
}
