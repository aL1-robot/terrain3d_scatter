#include "terrain_area.h"
#include "scatter_wind.h"

#include <cmath>

#include <godot_cpp/classes/dir_access.hpp>
#include <godot_cpp/classes/engine.hpp>
#include <godot_cpp/classes/file_access.hpp>
#include <godot_cpp/classes/os.hpp>
#include <godot_cpp/classes/time.hpp>
#include <godot_cpp/classes/scene_tree.hpp>
#include <godot_cpp/core/class_db.hpp>
#include <godot_cpp/variant/typed_array.hpp>
#include <godot_cpp/variant/utility_functions.hpp>

#include <godot_cpp/classes/editor_undo_redo_manager.hpp>
#include <godot_cpp/classes/geometry2d.hpp>

#include "core/outline_edit.h"
#include "scatter_editor_plugin.h"
#include "scatter_status.h"
#include "sculpt_brushes.h"
#include "terrain_scatter.h"
#include <godot_cpp/classes/script.hpp>
#include <godot_cpp/classes/scene_tree.hpp>
#include <godot_cpp/classes/window.hpp>
#include <godot_cpp/core/math.hpp>
#include <godot_cpp/variant/callable_method_pointer.hpp>
#include <godot_cpp/variant/transform3d.hpp>

using namespace godot;

static const char *PAINT_LOCK_MARK = "_t3ds_paint_lock_"; // ours: a copy (Ctrl+D) or a crash leftover is told by it

void TerrainArea::notify_changed() {
	if (suppress_notify) return;
	refresh_warnings();
	if (is_inside_tree()) emit_signal("volume_changed");
}

void TerrainArea::on_curve_changed() {
	update_gizmos(); // D1: the thin outline in the viewport follows every change, draping included
	notify_changed();
}

void TerrainArea::set_curve(const Ref<Curve3D> &p_curve) {
	const Callable cb = callable_mp(this, &TerrainArea::on_curve_changed);
	if (curve.is_valid() && curve->is_connected("changed", cb)) curve->disconnect("changed", cb);
	curve = p_curve;
	if (curve.is_valid()) curve->connect("changed", cb);
	update_gizmos();
	notify_changed();
}

void TerrainArea::set_surface_offset(float v) {
	surface_offset = v < 0.f ? 0.f : v;
	if (is_inside_tree()) drape_on_terrain(); // the outline moves up or down; X/Z (and so the scatter) stay the same
	update_gizmos();
}

void TerrainArea::_ready() {
	add_to_group(sc_groups::volumes); // lets a TerrainScatter find this volume even when it is not a child of it
	set_notify_transform(true);
	if (get_curve().is_null()) {
		// just added by the user: the editor sets the owner after this, and a saved, copied or undone node has a curve
		if (Engine::get_singleton()->is_editor_hint() && get_owner() == nullptr) {
			callable_mp(this, &TerrainArea::place_at_camera).call_deferred();
			callable_mp(this, &TerrainArea::give_empty_profile).call_deferred(); // Phase 4 A1
		}
		reset_to_circle(shape_radius); // new node: smooth closed circle (a path: a straight line) you can drag
	} else if (get_curve()->is_closed() != wants_closed()) {
		get_curve()->set_closed(wants_closed());
	}
	// terrain data may not be ready during the first _ready; drape once it is (also lifts volumes from older builds)
	if (Engine::get_singleton()->is_editor_hint()) call_deferred("drape_on_terrain");
	refresh_warnings();
}

// Phase 4 A1: a Scatter area the user just added gets its own new, empty profile (one undo step), so the layer list with
// Add layer / Preset is there at once. No preset layers: the user picks what to scatter. Only new areas: switching an
// existing area to Scatter mode leaves the slot empty (its warning says so), so undo / redo of modes never creates profiles.
void TerrainArea::give_empty_profile() {
	if (!is_inside_tree() || path_node || !is_scatter() || profile.is_valid()) return;
	Node *root = get_tree() ? get_tree()->get_edited_scene_root() : nullptr;
	if (!root || get_owner() != root) return; // not added to the edited scene (a script, a preview)
	Ref<ScatterProfile> sp;
	sp.instantiate();
	ScatterEditorPlugin *plugin = ScatterEditorPlugin::get_singleton();
	EditorUndoRedoManager *ur = plugin ? plugin->get_undo_redo_manager() : nullptr;
	if (ur) {
		ur->create_action("New profile for the new area", UndoRedo::MERGE_DISABLE, this);
		ur->add_do_property(this, "profile", sp);
		ur->add_undo_property(this, "profile", Ref<ScatterProfile>());
		ur->commit_action();
	} else {
		set_profile(sp);
	}
}

void TerrainArea::place_at_camera() {
	if (!is_inside_tree() || get_transform() != Transform3D()) return; // a script already placed it
	Node *root = get_tree()->get_edited_scene_root();
	if (!root || get_owner() != root) return;
	TerrainScatter *ts = get_scatter();
	Vector3 pos;
	if (ts && ts->get_camera_ground(pos)) set_global_position(pos);
}

float TerrainArea::draped_height(float p_x, float p_z, float p_fallback) const {
	TerrainScatter *ts = is_inside_tree() ? get_scatter() : nullptr;
	const float h = ts ? ts->get_terrain_height(Vector3(p_x, 0.f, p_z)) : NAN;
	return std::isfinite(h) ? h + surface_offset : p_fallback;
}

PackedVector3Array TerrainArea::get_draped_outline(float p_spacing, int p_max_points) const {
	PackedVector3Array out;
	const PackedVector2Array poly = get_polygon_xz();
	if (poly.size() < min_points()) return out;
	std::vector<sc::P2> pts;
	pts.reserve(poly.size());
	for (int i = 0; i < poly.size(); i++) pts.emplace_back(poly[i].x, poly[i].y);
	const float fallback = is_inside_tree() ? get_global_position().y : get_position().y;
	if (path_node && !auto_drape()) { // D3: a path with its own heights is drawn at them, not on the ground
		Ref<Curve3D> c = get_curve();
		const Transform3D xf = is_inside_tree() ? get_global_transform() : get_transform();
		const float len = (float)c->get_baked_length();
		if (len <= 1e-4f) return out;
		const int n = std::max(2, std::min(std::max(2, p_max_points), (int)std::ceil(len / std::max(0.1f, p_spacing)) + 1));
		for (int i = 0; i < n; i++) out.push_back(xf.xform(c->sample_baked(len * (float)i / (float)(n - 1), true)));
		return out;
	}
	if (path_node) { // D3: open line, no closing segment
		const std::vector<sc::P2> rs = sc::resample_open(pts, p_spacing, (size_t)std::max(2, p_max_points));
		for (const sc::P2 &p : rs) out.push_back(Vector3(p.x, draped_height(p.x, p.z, fallback), p.z));
		return out;
	}
	for (const sc::P2 &p : sc::resample_closed(pts, p_spacing, (size_t)std::max(3, p_max_points))) out.push_back(Vector3(p.x, draped_height(p.x, p.z, fallback), p.z));
	return out;
}

TerrainScatter *TerrainArea::get_scatter() const {
	if (!scatter_node.is_empty() && is_inside_tree()) { // D7: explicit binding wins
		if (TerrainScatter *ts = Object::cast_to<TerrainScatter>(get_node_or_null(scatter_node))) return ts;
	}
	for (Node *n = get_parent(); n; n = n->get_parent()) {
		if (TerrainScatter *ts = Object::cast_to<TerrainScatter>(n)) return ts;
	}
	if (!is_inside_tree()) return nullptr;
	SceneTree *tree = get_tree();
	if (!tree) return nullptr;
	TypedArray<Node> nodes = tree->get_nodes_in_group(sc_groups::nodes);
	for (int i = 0; i < nodes.size(); i++) {
		Object *o = nodes[i];
		TerrainScatter *ts = Object::cast_to<TerrainScatter>(o);
		if (ts && ts->is_inside_tree()) return ts; // first one in tree order
	}
	return nullptr;
}

// Yellow warning icon in the scene tree (hover for the text). Needs no editor plugin.
PackedStringArray TerrainArea::_get_configuration_warnings() const {
	PackedStringArray w;
	TerrainScatter *ts = get_scatter();
	if (!scatter_node.is_empty() && !Object::cast_to<TerrainScatter>(get_node_or_null(scatter_node))) {
		w.push_back("scatter_node does not point at a TerrainScatter, so the nearest TerrainScatter ancestor is used instead.");
	}
	if (!ts) {
		w.push_back("No TerrainScatter node found in this scene, so this volume does nothing. Add a TerrainScatter node.");
	} else {
		bool is_child = !scatter_node.is_empty() && Object::cast_to<TerrainScatter>(get_node_or_null(scatter_node)) == ts; // bound on purpose
		for (Node *n = get_parent(); n && !is_child; n = n->get_parent()) {
			if (Object::cast_to<TerrainScatter>(n)) {
				is_child = true;
				break;
			}
		}
		if (!is_child) w.push_back(String("This volume is not a child of a TerrainScatter. It is used by '") + String(ts->get_name()) + String("' because that is the first TerrainScatter in the scene. Move it under the node you want to use, or set scatter_node."));
	}
	Ref<Curve3D> c = get_curve();
	if (c.is_null() || c->get_point_count() < min_points()) {
		w.push_back(path_node ? "The path needs at least 2 points. It does nothing until it has them." : "The curve needs at least 3 points. Nothing is scattered by this volume until it has them.");
	}
	if (is_lake() && ts) {
		if (!ts->get_terrain_changes() && lake_depth > 0.f) w.push_back(String("'") + String(ts->get_name()) + "' has terrain_changes off, so no basin is dug: the water only shows where the ground is already lower.");
		if (lake_has_level && lake_level_mode == 1) { // (Automatic never spills)
			const std::shared_ptr<const sc::LakeShape> s = const_cast<TerrainArea *>(this)->get_lake_shape();
			float low = 1e30f;
			Vector3 at;
			for (size_t i = 0; s && i < s->px.size(); i++) {
				const float h = ts->get_base_height(Vector3(s->px[i], 0.f, s->pz[i]));
				if (std::isfinite(h) && h < low) {
					low = h;
					at = Vector3(s->px[i], h, s->pz[i]);
				}
			}
			if (low < lake_water_y - 0.05f) w.push_back(String("The shore is ") + String::num(lake_water_y - low, 2) + " m lower than the water near X " + String::num(at.x, 0) + ", Z " + String::num(at.z, 0) + ", so the water ends in the air there. Lower lake_height, move the outline up the slope, or set lake_level_mode to Automatic.");
		}
	}
	if (is_scatter() && !path_node && profile.is_null()) { // Phase 4 A1: no fallback to the TerrainScatter any more
		w.push_back("No profile assigned, so this Scatter area scatters nothing. Assign a ScatterProfile (New ScatterProfile, or load a saved one) in the profile slot.");
	}
	if (is_patch() && profile.is_null()) {
		w.push_back("No profile assigned, so this patch only removes the layers under it. Assign the ScatterProfile to scatter in their place.");
	}
	if (picks_layers()) {
		if (affected_layers.is_empty()) {
			w.push_back(is_protect() ? "No layers are picked in affected_layers, so no layer is held back here (paths still are). Pick layers or turn affect_all_layers on." : is_patch() ? "No layers are picked in affected_layers, so the patch is added on top without replacing anything. Pick layers or turn affect_all_layers on." : "No layers are picked in affected_layers, so this hole does nothing. Pick layers or turn affect_all_layers on.");
		} else if (ts) {
			const PackedStringArray known = ts->get_layer_choices(true);
			PackedStringArray missing;
			for (int i = 0; i < affected_layers.size(); i++)
				if (!known.has(affected_layers[i])) missing.push_back(affected_layers[i]);
			if (!missing.is_empty()) w.push_back(String("affected_layers has layers that do not exist any more: ") + String(", ").join(missing) + ".");
		}
	}
	if (uses_layer_overrides() && ts && !layer_overrides.is_empty()) {
		const PackedStringArray known = ts->get_layer_choices(true);
		PackedStringArray missing;
		for (int i = 0; i < layer_overrides.size(); i++) {
			Ref<ScatterAreaRule> r = layer_overrides[i];
			if (r.is_null()) continue;
			if (r->get_layer_name().is_empty()) missing.push_back("(no layer picked)");
			else if (!known.has(r->get_layer_name()) || (!is_protect() && r->get_layer_name().contains("/"))) missing.push_back(r->get_layer_name());
		}
		if (!missing.is_empty()) w.push_back(String("layer_overrides has rules for layers this area can't reach, so they do nothing: ") + String(", ").join(missing) + ".");
	}
	if (is_sculpt()) {
		if (ts && !ts->get_terrain_changes()) w.push_back(String("'") + String(ts->get_name()) + "' has terrain_changes off, so this paint area has no effect.");
		PackedStringArray missing;
		auto check = [&](const String &p_name) {
			if (!p_name.is_empty() && !SculptBrushes::exists(p_name) && !missing.has(p_name)) missing.push_back(p_name);
		};
		if (fill_tool > 0) check(fill_brush);
		Object *terrain = ts ? ts->get_terrain_object() : nullptr;
		Object *assets = terrain ? (Object *)terrain->call("get_assets") : nullptr;
		const int64_t textures = assets && assets->has_method("get_texture_count") ? (int64_t)assets->call("get_texture_count") : -1;
		int bad_texture = -1;
		for (const auto &s : parsed) {
			if (s->tool != sc::SCULPT_RASTER) check(String::utf8(s->brush.c_str()));
			if ((s->tool == sc::SCULPT_PAINT || s->tool == sc::SCULPT_SPRAY) && textures >= 0 && s->texture >= textures) bad_texture = s->texture;
		}
		if (!missing.is_empty()) w.push_back(String("Brush not found: ") + String(", ").join(missing) + ". A round brush is used instead. Put the file back in addons/terrain_3d/brushes or your own brush folder.");
		if (bad_texture >= 0) w.push_back(String("A stroke paints texture ") + String::num_int64(bad_texture) + ", which is not in the terrain's assets.");
		if (stamp_count > 200000) w.push_back(String("This area has ") + String::num_int64(stamp_count) + " brush stamps, so it gets slow to update and large to save. Use Collapse strokes, or continue in a new area.");
		else if (effective_stamps > 1000000) w.push_back(String("The layers' Stamps settings make ") + String::num_int64(effective_stamps) + " brush stamps to apply, so this area gets slow to update. Lower Stamps, or use Collapse strokes.");
		if (!paint_layers.is_empty()) {
			Ref<ScatterPaintLayer> l = paint_layers[std::max(0, std::min(active_paint_layer, (int)paint_layers.size() - 1))];
			if (l.is_valid() && !l->get_enabled()) w.push_back(String("The active paint layer '") + l->get_layer_name() + "' is off: turn it on to paint into it.");
		}
	}
	scatter_add_layer_warnings(w, profile.ptr()); // editor only
	return w;
}

void TerrainArea::refresh_warnings() {
	if (!is_inside_tree()) return;
	String key = String("|").join(_get_configuration_warnings());
	if (key == last_warning_key) return;
	last_warning_key = key;
	update_configuration_warnings();
}

// W1: the Sky3D node of the scene (a node whose script's class is Sky3D), or null
Object *TerrainArea::find_sky3d() {
	if (Object *o = sky3d_id ? ObjectDB::get_instance(ObjectID(sky3d_id)) : nullptr) {
		Node *n = Object::cast_to<Node>(o);
		if (n && n->is_inside_tree()) return o;
	}
	sky3d_id = 0;
	if (!is_inside_tree()) return nullptr;
	Node *top = nullptr;
	if (Engine::get_singleton()->is_editor_hint()) top = get_tree()->get_edited_scene_root();
	if (!top) top = get_tree()->get_current_scene();
	if (!top) top = get_tree()->get_root();
	std::vector<Node *> stack{ top };
	while (!stack.empty()) {
		Node *n = stack.back();
		stack.pop_back();
		Ref<Script> sc = n->get_script();
		if (sc.is_valid() && sc->get_global_name() == StringName("Sky3D")) {
			sky3d_id = n->get_instance_id();
			return n;
		}
		for (int i = n->get_child_count() - 1; i >= 0; i--) stack.push_back(n->get_child(i));
	}
	return nullptr;
}

float TerrainArea::get_wind_direction_now() {
	if (wind_follow_sky3d)
		if (Object *sky = find_sky3d()) return (float)Math::rad_to_deg((double)sky->get("wind_direction"));
	return wind_direction;
}

// W1: any enabled layer of the profile has wind
static bool profile_has_wind_layer(const Ref<ScatterProfile> &p_profile) {
	if (p_profile.is_null()) return false;
	const Array ls = p_profile->get_layers();
	for (int i = 0; i < ls.size(); i++) {
		const Ref<ScatterLayer> l = ls[i];
		if (l.is_valid() && l->get_enabled() && l->get_wind_enabled()) return true;
	}
	return false;
}

void TerrainArea::push_wind() {
	if (wind_slot < 0 || !is_inside_tree()) return; // claimed (and pushed) on entering the tree
	if (scatter_wind_claim(SCATTER_WIND_AREA, wind_slot, get_instance_id(), false) < 0) return; // another area's row
	scatter_wind_set_area(wind_slot, get_wind_direction_now(), wind_strength, wind_speed, wind_gust_strength, wind_gust_size);
}

int TerrainArea::wind_slot_for_scatter() {
	const int s = scatter_wind_claim(SCATTER_WIND_AREA, wind_slot, get_instance_id(), true);
	if (s != wind_slot) {
		wind_slot = s;
		push_wind();
	}
	return s;
}

// W1: an area following Sky3D checks its direction twice a second (editor and game) and updates the wind table.
void TerrainArea::update_wind_polling() {
	if (path_node || !is_inside_tree()) return; // a path drives its own processing
	set_process(wind_follow_sky3d);
}

TerrainArea::~TerrainArea() { free_lake_mesh(); }

void TerrainArea::_notification(int p_what) {
	if (is_lake()) lake_notification(p_what);
	if (p_what == NOTIFICATION_ENTER_TREE) {
		sky3d_id = 0;
		sky3d_seen = 1e30f;
		callable_mp(this, &TerrainArea::update_wind_polling).call_deferred();
		if (!path_node) {
			// the saved slot when it is free; a copy of an area (same saved slot) or an area from before the wind table
			// (none) takes a new one, and re-scatters, as its stored wind instances carry the old slot
			const int saved = wind_slot;
			const bool has_wind = profile.is_valid() && (is_scatter() || is_patch()) && profile_has_wind_layer(profile);
			if (saved >= 0 || has_wind) {
				const int s = scatter_wind_claim(SCATTER_WIND_AREA, saved, get_instance_id(), true);
				wind_slot = s;
				if (s != saved && has_wind) callable_mp(this, &TerrainArea::notify_changed).call_deferred();
			}
			push_wind();
		}
	}
	if (p_what == NOTIFICATION_ENTER_TREE) {
		// P2: the strokes the scene keeps in a file, before anything reads them (a game needs them only to test terrain changes)
		static const bool test_override = OS::get_singleton() && OS::get_singleton()->get_environment("T3D_SCATTER_TEST_TERRAIN_CHANGES") == "1";
		if (Engine::get_singleton()->is_editor_hint() || test_override) {
			if (!area_uid.is_empty()) {
				load_strokes_file();
				if (Engine::get_singleton()->is_editor_hint()) callable_mp(this, &TerrainArea::check_uid_clash).call_deferred();
			}
			adopt_unlayered_strokes(); // strokes without a layer get one
		}
	}
	if (p_what == NOTIFICATION_ENTER_TREE && !paint_gizmo_hidden && has_meta(PAINT_LOCK_MARK)) { // a copy of a painted area
		remove_meta("_edit_lock_");
		remove_meta(PAINT_LOCK_MARK);
	}
	if (p_what == NOTIFICATION_EDITOR_PRE_SAVE && paint_gizmo_hidden) { // the painting lock is not saved
		remove_meta("_edit_lock_");
		remove_meta(PAINT_LOCK_MARK);
	}
	if (p_what == NOTIFICATION_EDITOR_POST_SAVE && paint_gizmo_hidden) {
		set_meta("_edit_lock_", true);
		set_meta(PAINT_LOCK_MARK, true);
	}
	if (p_what == NOTIFICATION_EDITOR_PRE_SAVE) {
		prune_deleted_layer_strokes();
		write_strokes_file();
	}
	if (p_what == NOTIFICATION_EDITOR_POST_SAVE) saving_external = false;
	if (p_what == NOTIFICATION_PROCESS && wind_follow_sky3d && !path_node) {
		sky3d_poll -= (float)get_process_delta_time();
		if (sky3d_poll <= 0.f) {
			sky3d_poll = 0.5f;
			const float d = get_wind_direction_now();
			if (std::fabs(d - sky3d_seen) > 0.05f) {
				sky3d_seen = d;
				push_wind();
			}
		}
	}
	if (p_what == NOTIFICATION_EXIT_TREE && wind_slot >= 0) scatter_wind_release(SCATTER_WIND_AREA, wind_slot, get_instance_id());
	if (p_what == NOTIFICATION_EXIT_TREE && Engine::get_singleton()->is_editor_hint()) {
		// deleted, cut or moved: its node takes back everything it caused, right away (a move re-adds it on re-entry)
		if (TerrainScatter *ts = get_scatter()) ts->on_shape_exit(this);
		return;
	}
	if (p_what == NOTIFICATION_TRANSFORM_CHANGED) {
		// D1: moving the volume (or its parent) moves the outline over other ground: put the points back on it.
		// Draping changes only heights, so it does not re-scatter; the move itself does (notify_changed).
		if (Engine::get_singleton()->is_editor_hint()) drape_on_terrain();
		update_gizmos();
		notify_changed();
	}
}

// Smooth closed circle made of bezier points (handle length = 4/3 * tan(pi / 2N) * r gives a near-perfect circle).
void TerrainArea::reset_to_circle(float p_radius, int p_points) {
	if (p_points < 3) p_points = 3;
	Ref<Curve3D> c = get_curve();
	if (c.is_null()) {
		c.instantiate();
		set_curve(c);
	}
	suppress_notify = true;
	c->clear_points();
	if (path_node) { // D3: a straight line along X, 2 * radius long
		for (int i = 0; i < 3; i++) c->add_point(Vector3(-p_radius + p_radius * i, 0.f, 0.f));
		c->set_closed(false);
	} else {
		const float k = (4.f / 3.f) * Math::tan(3.14159265f / (2.f * p_points)) * p_radius;
		for (int i = 0; i < p_points; i++) {
			float a = 6.2831853f * i / p_points;
			Vector3 pos(p_radius * Math::cos(a), 0.f, p_radius * Math::sin(a));
			Vector3 out(-Math::sin(a) * k, 0.f, Math::cos(a) * k);
			c->add_point(pos, -out, out);
		}
		c->set_closed(true);
	}
	on_shape_reset();
	drape_on_terrain(); // A5: never leave the new points at height 0 when the terrain is known
	suppress_notify = false;
	notify_changed();
}

// A5: puts every curve point on the terrain surface (world height from Terrain3D), keeping its X/Z. Does not trigger a re-scatter,
// because the outline in X/Z does not change. Skipped for points over a hole or outside any region (height unknown).
bool TerrainArea::drape_on_terrain() {
	Ref<Curve3D> c = get_curve();
	if (c.is_null() || c->get_point_count() == 0 || !is_inside_tree()) return false;
	if (!auto_drape()) return true; // D3: a path with its own heights keeps them
	TerrainScatter *ts = get_scatter();
	if (!ts) return false;
	const Transform3D xf = get_global_transform();
	const Vector3 up = xf.basis.get_column(1);
	if (std::fabs(up.x) > 1e-3f || std::fabs(up.z) > 1e-3f) {
		if (!tilt_warned) UtilityFunctions::push_warning("TerrainArea '", get_name(), "': node is tilted, so its curve cannot be draped without changing its shape. Keep the node upright.");
		tilt_warned = true;
		return false;
	}
	tilt_warned = false;
	const Transform3D inv = xf.affine_inverse();
	const bool was = suppress_notify;
	suppress_notify = true;
	bool all_ok = true;
	for (int i = 0; i < c->get_point_count(); i++) {
		const Vector3 g = xf.xform(c->get_point_position(i));
		const float h = ts->get_terrain_height(g);
		if (std::isnan(h)) {
			all_ok = false;
			continue;
		}
		const Vector3 local = inv.xform(Vector3(g.x, h + surface_offset, g.z));
		if (!c->get_point_position(i).is_equal_approx(local)) c->set_point_position(i, local); // D1: no change, no signal
	}
	suppress_notify = was;
	return all_ok;
}

Array TerrainArea::get_curve_data() const {
	PackedVector3Array pos, in, out;
	Ref<Curve3D> c = get_curve();
	if (c.is_valid()) {
		for (int i = 0; i < c->get_point_count(); i++) {
			pos.push_back(c->get_point_position(i));
			in.push_back(c->get_point_in(i));
			out.push_back(c->get_point_out(i));
		}
	}
	Array a;
	a.push_back(pos);
	a.push_back(in);
	a.push_back(out);
	if (!path_node) a.push_back(stroke_offset);
	return a;
}

void TerrainArea::set_curve_data(const Array &p_data) {
	if (p_data.size() < 3) return;
	const PackedVector3Array pos = p_data[0], in = p_data[1], out = p_data[2];
	Ref<Curve3D> c = get_curve();
	if (c.is_null()) {
		c.instantiate();
		set_curve(c);
	}
	const bool was = suppress_notify;
	suppress_notify = true;
	if (c->get_point_count() != pos.size()) {
		c->clear_points();
		for (int i = 0; i < pos.size(); i++) c->add_point(pos[i], i < in.size() ? in[i] : Vector3(), i < out.size() ? out[i] : Vector3());
	} else {
		for (int i = 0; i < pos.size(); i++) {
			c->set_point_position(i, pos[i]);
			c->set_point_in(i, i < in.size() ? in[i] : Vector3());
			c->set_point_out(i, i < out.size() ? out[i] : Vector3());
		}
	}
	if (c->is_closed() != wants_closed()) c->set_closed(wants_closed());
	if (!path_node && p_data.size() > 3 && p_data[3].get_type() == Variant::VECTOR2) stroke_offset = p_data[3];
	suppress_notify = was;
	notify_changed();
}

double TerrainArea::estimate_instance_count() const {
	if (!enabled || !(is_scatter() || is_patch())) return 0.0;
	Ref<ScatterProfile> p = profile; // Phase 4 A1: an area without a profile scatters nothing
	if (p.is_null()) return 0.0;
	double density = 0.0;
	Array ls = p->get_layers();
	for (int i = 0; i < ls.size(); i++) {
		Ref<ScatterLayer> l = ls[i];
		if (l.is_valid() && p->layer_is_active(l.ptr()) && l->get_mesh_ids().size() > 0) density += l->get_density();
	}
	const PackedVector2Array poly = get_polygon_xz();
	double area = 0.0;
	for (int i = 0; i < poly.size(); i++) {
		const Vector2 a = poly[i], b = poly[(i + 1) % poly.size()];
		area += (double)a.x * b.y - (double)b.x * a.y;
	}
	return std::fabs(area * 0.5) * density;
}

PackedVector2Array TerrainArea::get_polygon_xz() const {
	PackedVector2Array out;
	Ref<Curve3D> c = get_curve();
	if (c.is_null() || c->get_point_count() < min_points()) return out;
	Transform3D xf = is_inside_tree() ? get_global_transform() : get_transform();
	PackedVector3Array pts = c->tessellate();
	for (int i = 0; i < pts.size(); i++) {
		Vector3 w = xf.xform(pts[i]);
		out.push_back(Vector2(w.x, w.z));
	}
	return out;
}

AABB TerrainArea::get_bounds() const {
	PackedVector2Array p = get_polygon_xz();
	if (p.size() < min_points()) return AABB();
	Vector2 mn = p[0], mx = p[0];
	for (int i = 1; i < p.size(); i++) {
		mn.x = Math::min(mn.x, p[i].x); mn.y = Math::min(mn.y, p[i].y);
		mx.x = Math::max(mx.x, p[i].x); mx.y = Math::max(mx.y, p[i].y);
	}
	if (paints() && !sculpt_clip() && !parsed.empty()) { // E1: strokes may reach past the outline
		const sc::SculptXform xf = get_sculpt_xform();
		sc::SculptRect r;
		for (const auto &s : parsed) r.add(sc::sculpt_stroke_rect(*s, xf, 1.f));
		if (!r.empty()) {
			mn = Vector2(Math::min(mn.x, (float)r.x0), Math::min(mn.y, (float)r.z0));
			mx = Vector2(Math::max(mx.x, (float)r.x1), Math::max(mx.y, (float)r.z1));
		}
	}
	const float m = get_bounds_margin(); // D3: a path's width
	return AABB(Vector3(mn.x - m, 0, mn.y - m), Vector3(mx.x - mn.x + 2 * m, 1, mx.y - mn.y + 2 * m));
}

void TerrainArea::set_mode(int v) {
	v = v < 0 ? 0 : (v > 5 ? 5 : v);
	if (v == mode) return;
	const bool was_lake = is_lake();
	if (was_lake && is_inside_tree()) lake_notification(NOTIFICATION_EXIT_TREE);
	mode = v;
	if (is_lake() && is_inside_tree()) lake_notification(NOTIFICATION_ENTER_TREE);
	update_gizmos();
	notify_property_list_changed();
	notify_changed();
	refresh_warnings(); // Phase 4 A1: "no profile" depends on the mode
}

void TerrainArea::set_affect_all_layers(bool v) {
	if (v == affect_all_layers) return;
	affect_all_layers = v;
	notify_property_list_changed();
	notify_changed();
	refresh_warnings();
}

PackedStringArray TerrainArea::get_layer_choices() const {
	TerrainScatter *ts = is_inside_tree() ? get_scatter() : nullptr;
	return ts ? ts->get_layer_choices(is_protect()) : PackedStringArray(); // a hole only cuts its own node's layers
}

// D5: only the settings of the chosen mode are shown (hidden ones stay saved).
void TerrainArea::_validate_property(PropertyInfo &p_property) const {
	const StringName n = p_property.name;
	if (n == StringName("strokes")) { // P2: in their file while the scene is being saved
		if (saving_external) p_property.usage = PROPERTY_USAGE_NONE;
		return;
	}
	bool hide = false;
	if (n == StringName("edge_falloff")) hide = mode != 0 && mode != 4;
	else if (n == StringName("profile")) hide = mode != 0 && mode != 4;
	else if (n == StringName("feather")) hide = mode != 2; // (a Paint area's is in the Paint tools)
	else if (n == StringName("also_block_scatter")) hide = mode != 2;
	// P1: the band's place and shape apply to a hole and to protect's feather; its width and what it does to scatter
	// only where the area blocks scatter
	else if (n == StringName("perimeter_position") || n == StringName("perimeter_curve") || n == StringName("perimeter_noise") || n == StringName("perimeter_noise_scale")) hide = (mode != 1 && mode != 2 && mode != 5) || path_node;
	else if (n == StringName("perimeter_falloff") || n == StringName("perimeter_inside_density") || n == StringName("perimeter_scale")) hide = !is_hole();
	else if (n == StringName("protect_strength")) hide = !is_protect();
	else if (n == StringName("Perimeter") && p_property.usage == PROPERTY_USAGE_GROUP) {
		if ((mode != 1 && mode != 2 && mode != 5) || path_node) p_property.usage = PROPERTY_USAGE_NONE;
		return;
	}
	else if (n == StringName("affect_all_layers")) hide = mode != 1 && mode != 2 && mode != 4 && mode != 5;
	else if (n == StringName("lake_level_offset")) hide = !is_lake() || lake_level_mode != 0;
	else if (n == StringName("lake_height")) hide = !is_lake() || lake_level_mode != 1;
	else if (n == StringName("lake_water_y") || n == StringName("lake_has_level") || n == StringName("lake_bed_version")) {
		if (!is_lake()) p_property.usage = PROPERTY_USAGE_NONE;
		return;
	}
	else if (String(n).begins_with("lake_")) hide = !is_lake();
	else if ((n == StringName("Lake") || n == StringName("Scatter") || n == StringName("Advanced")) && p_property.usage == PROPERTY_USAGE_GROUP) {
		if (!is_lake() && !(path_node && n == StringName("Scatter"))) p_property.usage = PROPERTY_USAGE_NONE;
		return; // (paths have a section Scatter of their own, which comes through here too)
	}
	else if (n == StringName("affected_layers")) hide = !picks_layers();
	else if (n == StringName("layer_overrides")) hide = !uses_layer_overrides();
	// shown in the Paint tools (SculptPanel), not as rows of the inspector
	else if (n == StringName("amount") || n == StringName("paint_layers") || n == StringName("respect_protect") || n == StringName("apply_order") || n == StringName("clip_to_outline")) hide = true;
	else if (n == StringName("active_paint_layer")) {
		hide = true;
		PackedStringArray names;
		for (int i = 0; i < paint_layers.size(); i++) {
			Ref<ScatterPaintLayer> l = paint_layers[i];
			names.push_back((l.is_valid() ? l->get_layer_name() : String("Layer")).replace(",", " ").replace(":", " "));
		}
		p_property.hint_string = String(",").join(names);
	}
	else if (n == StringName("fill_tool")) hide = mode != 3 || path_node;
	else if (n == StringName("fill_strength") || n == StringName("fill_brush")) hide = mode != 3 || fill_tool == 0;
	else if (n == StringName("fill_height")) hide = mode != 3 || (fill_tool != 1 && fill_tool != 2);
	else if (n == StringName("fill_slope_from") || n == StringName("fill_slope_to")) hide = mode != 3 || fill_tool != 4;
	else if (n == StringName("wind_direction")) {
		if (wind_follow_sky3d) p_property.usage |= PROPERTY_USAGE_READ_ONLY; // taken from Sky3D
		hide = (mode != 0 && mode != 4) || path_node;
	} else if (String(n).begins_with("wind_")) hide = (mode != 0 && mode != 4) || path_node;
	else if (n == StringName("Wind") && p_property.usage == PROPERTY_USAGE_GROUP) {
		if ((mode != 0 && mode != 4) || path_node) p_property.usage = PROPERTY_USAGE_NONE;
		return;
	} else if (n == StringName("Fill") && p_property.usage == PROPERTY_USAGE_GROUP) {
		if (mode != 3 || path_node) p_property.usage = PROPERTY_USAGE_NONE;
		return;
	}
	if (hide) p_property.usage = PROPERTY_USAGE_STORAGE;
}

// ------------------------------------------------------------------ E1: strokes
void TerrainArea::append_parsed(const PackedByteArray &p_bytes) {
	auto s = std::make_shared<sc::SculptStroke>();
	if (!sc::SculptStroke::parse(std::string(reinterpret_cast<const char *>(p_bytes.ptr()), (size_t)p_bytes.size()), *s)) {
		UtilityFunctions::push_warning("TerrainArea '", get_name(), "': a paint stroke could not be read and is ignored.");
		s->tool = sc::SCULPT_RAISE; // keeps the list in step with `strokes`, does nothing
		s->stamps.clear();
	}
	stamp_count += (int64_t)s->stamps.size();
	parsed.push_back(s);
	parsed_hash.push_back(sc::sculpt_hash(p_bytes.ptr(), (size_t)p_bytes.size()));
}

void TerrainArea::set_strokes(const Array &p_strokes) {
	if (!p_strokes.is_empty()) strokes_pending = false; // known now (an undo, a script, an older scene)
	strokes_dirty = true;
	strokes = Array();
	parsed.clear();
	parsed_hash.clear();
	stamp_count = 0;
	for (int i = 0; i < p_strokes.size(); i++) {
		if (p_strokes[i].get_type() != Variant::PACKED_BYTE_ARRAY) continue;
		const PackedByteArray b = p_strokes[i];
		strokes.push_back(b);
		append_parsed(b);
	}
	rebuild_effective();
	notify_changed();
}

void TerrainArea::push_stroke(const PackedByteArray &p_bytes) {
	strokes_dirty = true;
	strokes.push_back(p_bytes);
	append_parsed(p_bytes);
	rebuild_effective();
	notify_changed();
}

void TerrainArea::pop_stroke() {
	if (strokes.is_empty()) return;
	strokes_dirty = true;
	stamp_count -= (int64_t)parsed.back()->stamps.size();
	strokes.remove_at(strokes.size() - 1);
	parsed.pop_back();
	parsed_hash.pop_back();
	rebuild_effective();
	notify_changed();
}

// ------------------------------------------------------------------ per-layer overrides
void ScatterAreaRule::_bind_methods() {
	ClassDB::bind_method(D_METHOD("set_layer_name", "value"), &ScatterAreaRule::set_layer_name);
	ClassDB::bind_method(D_METHOD("get_layer_name"), &ScatterAreaRule::get_layer_name);
	ADD_PROPERTY(PropertyInfo(Variant::STRING, "layer_name"), "set_layer_name", "get_layer_name");
	ClassDB::bind_method(D_METHOD("set_rule", "value"), &ScatterAreaRule::set_rule);
	ClassDB::bind_method(D_METHOD("get_rule"), &ScatterAreaRule::get_rule);
	ADD_PROPERTY(PropertyInfo(Variant::INT, "rule", PROPERTY_HINT_ENUM, "Affect,Exempt"), "set_rule", "get_rule");
#define SAR_BIND(name, type, hint, hint_string) \
	ClassDB::bind_method(D_METHOD("set_" #name, "value"), &ScatterAreaRule::set_##name); \
	ClassDB::bind_method(D_METHOD("get_" #name), &ScatterAreaRule::get_##name); \
	ADD_PROPERTY(PropertyInfo(type, #name, hint, hint_string), "set_" #name, "get_" #name);
	SAR_BIND(falloff, Variant::FLOAT, PROPERTY_HINT_RANGE, "0,50,0.1,or_greater,suffix:m")
	SAR_BIND(position, Variant::INT, PROPERTY_HINT_ENUM, "Inside,Centered,Outside")
	SAR_BIND(curve, Variant::FLOAT, PROPERTY_HINT_EXP_EASING, "")
	SAR_BIND(inside_density, Variant::FLOAT, PROPERTY_HINT_RANGE, "0,1,0.01")
	SAR_BIND(scale, Variant::FLOAT, PROPERTY_HINT_RANGE, "0,1,0.01")
	SAR_BIND(strength, Variant::FLOAT, PROPERTY_HINT_RANGE, "0,1,0.01")
	SAR_BIND(noise, Variant::FLOAT, PROPERTY_HINT_RANGE, "0,10,0.05,or_greater,suffix:m")
	SAR_BIND(noise_scale, Variant::FLOAT, PROPERTY_HINT_RANGE, "0.5,100,0.5,or_greater,suffix:m")
#undef SAR_BIND
}

// layer_name as a dropdown of the layers the area can affect (another name can still be typed); the rule's names and
// fields follow the area's mode (hidden values stay in the file)
void ScatterAreaRule::_validate_property(PropertyInfo &p_property) const {
	scatter_label_validate(this, auto_label, p_property);
	const TerrainArea *a = owner_area_id ? Object::cast_to<TerrainArea>(UtilityFunctions::instance_from_id(owner_area_id)) : nullptr;
	const StringName n = p_property.name;
	const int mode = a ? a->get_mode() : -1;
	const bool cuts = !a || a->is_hole() || a->is_patch(); // the band thins the layer out
	if (n == StringName("layer_name")) {
		if (a) {
			p_property.hint = PROPERTY_HINT_ENUM_SUGGESTION;
			p_property.hint_string = String(",").join(a->get_layer_choices());
		}
		return;
	}
	if (n == StringName("rule")) {
		if (mode == 1 || mode == 5) p_property.hint_string = "Cut,Exempt";
		else if (mode == 2) p_property.hint_string = a->is_hole() ? "Protect and cut,Exempt" : "Protect,Exempt";
		else if (mode == 4) p_property.hint_string = "Replace,Exempt";
		return;
	}
	bool hide = rule != 0;
	if (n == StringName("inside_density") || n == StringName("scale")) hide = hide || !cuts;
	else if (n == StringName("strength")) hide = hide || (a && !a->is_protect());
	if (hide) p_property.usage = PROPERTY_USAGE_STORAGE;
}

void TerrainArea::set_layer_overrides(const Array &v) {
	const Callable cb = callable_mp(this, &TerrainArea::on_override_changed);
	for (int i = 0; i < layer_overrides.size(); i++) {
		Ref<ScatterAreaRule> r = layer_overrides[i];
		if (r.is_valid() && r->is_connected("changed", cb)) r->disconnect("changed", cb);
	}
	layer_overrides = v;
	for (int i = 0; i < layer_overrides.size(); i++) {
		Ref<ScatterAreaRule> r = layer_overrides[i];
		if (r.is_null()) continue;
		if (r->owner_area_id == 0 && r->layer_name.is_empty()) { // just added: start from what the area does now
			if (mode == 4) r->falloff = edge_falloff;
			else {
				r->falloff = mode == 2 ? feather : perimeter_falloff;
				r->position = perimeter_position;
				r->curve = perimeter_curve;
				r->noise = perimeter_noise;
				r->noise_scale = perimeter_noise_scale;
				r->inside_density = perimeter_inside_density;
				r->scale = perimeter_scale;
				r->strength = protect_strength;
			}
		}
		r->owner_area_id = (int64_t)get_instance_id();
		if (!r->is_connected("changed", cb)) r->connect("changed", cb);
	}
	notify_changed();
}

std::map<std::string, Ref<ScatterAreaRule>> TerrainArea::overrides_for(const String &p_prefix) const {
	std::map<std::string, Ref<ScatterAreaRule>> out;
	if (!uses_layer_overrides()) return out;
	for (int i = 0; i < layer_overrides.size(); i++) {
		Ref<ScatterAreaRule> r = layer_overrides[i];
		if (r.is_null() || r->layer_name.is_empty()) continue;
		if (!p_prefix.is_empty() && !r->layer_name.begins_with(p_prefix)) continue;
		out[std::string(r->layer_name.substr(p_prefix.length()).utf8().get_data())] = r;
	}
	return out;
}

// Item labels in the area's lists (see scatter_label_set): the layer's name.
ScatterAreaRule::ScatterAreaRule() {
	scatter_label_watch(this, callable_mp(this, &ScatterAreaRule::update_label));
	update_label();
}

void ScatterAreaRule::update_label() { scatter_label_set(this, auto_label, layer_name.is_empty() ? String("(no layer)") : layer_name); }

ScatterPaintLayer::ScatterPaintLayer() {
	scatter_label_watch(this, callable_mp(this, &ScatterPaintLayer::update_label));
	update_label();
}

void ScatterPaintLayer::update_label() { scatter_label_set(this, auto_label, layer_name.is_empty() ? String("Layer") : layer_name); }

// ------------------------------------------------------------------ paint layers
void ScatterPaintLayer::_bind_methods() {
	ClassDB::bind_method(D_METHOD("set_layer_name", "value"), &ScatterPaintLayer::set_layer_name);
	ClassDB::bind_method(D_METHOD("get_layer_name"), &ScatterPaintLayer::get_layer_name);
	ClassDB::bind_method(D_METHOD("set_enabled", "value"), &ScatterPaintLayer::set_enabled);
	ClassDB::bind_method(D_METHOD("get_enabled"), &ScatterPaintLayer::get_enabled);
	ClassDB::bind_method(D_METHOD("set_stamps", "value"), &ScatterPaintLayer::set_stamps);
	ClassDB::bind_method(D_METHOD("get_stamps"), &ScatterPaintLayer::get_stamps);
	ClassDB::bind_method(D_METHOD("set_strength", "value"), &ScatterPaintLayer::set_strength);
	ClassDB::bind_method(D_METHOD("get_strength"), &ScatterPaintLayer::get_strength);
	ClassDB::bind_method(D_METHOD("set_layer_id", "value"), &ScatterPaintLayer::set_layer_id);
	ClassDB::bind_method(D_METHOD("get_layer_id"), &ScatterPaintLayer::get_layer_id);
	ADD_PROPERTY(PropertyInfo(Variant::STRING, "layer_name"), "set_layer_name", "get_layer_name");
	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "enabled"), "set_enabled", "get_enabled");
	ADD_PROPERTY(PropertyInfo(Variant::INT, "stamps", PROPERTY_HINT_RANGE, "1,100,1,or_greater"), "set_stamps", "get_stamps");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "strength", PROPERTY_HINT_RANGE, "0,4,0.01,or_greater"), "set_strength", "get_strength");
	ADD_PROPERTY(PropertyInfo(Variant::INT, "layer_id", PROPERTY_HINT_NONE, "", PROPERTY_USAGE_STORAGE), "set_layer_id", "get_layer_id");
}

static std::vector<sc::SculptLayer> layer_params(const Array &p_layers) {
	std::vector<sc::SculptLayer> out;
	for (int i = 0; i < p_layers.size(); i++) {
		Ref<ScatterPaintLayer> l = p_layers[i];
		if (l.is_null()) continue;
		out.push_back({ l->get_layer_id(), l->get_enabled(), l->get_stamps(), l->get_strength() });
	}
	return out;
}

void TerrainArea::rebuild_effective() {
	effective.clear();
	effective_hash.clear();
	effective_stamps = 0;
	if (paint_layers.is_empty() && paint_layers_checked) return; // every layer deleted: their strokes go at the next save
	std::vector<int> ids;
	ids.reserve(parsed.size());
	for (const auto &s : parsed) ids.push_back(s->layer);
	for (const sc::SculptStep &st : sc::sculpt_order(ids, layer_params(paint_layers))) {
		const auto &s = parsed[st.index];
		if (st.stamps == 1 && st.strength == 1.f) effective.push_back(s); // as painted: shared, no copy
		else effective.push_back(std::make_shared<const sc::SculptStroke>(sc::sculpt_effective(*s, st.stamps, st.strength)));
		effective_hash.push_back(sc::sculpt_effective_hash(parsed_hash[st.index], st.stamps, st.strength));
		effective_stamps += (int64_t)effective.back()->stamps.size();
	}
}

int TerrainArea::next_paint_layer_id() const {
	std::vector<int> layer_ids, stroke_ids;
	for (int i = 0; i < paint_layers.size(); i++) {
		Ref<ScatterPaintLayer> l = paint_layers[i];
		if (l.is_valid()) layer_ids.push_back(l->get_layer_id());
	}
	for (const auto &s : parsed) stroke_ids.push_back(s->layer);
	return sc::sculpt_next_layer_id(layer_ids, stroke_ids);
}

void TerrainArea::set_paint_gizmo_hidden(bool p_hidden) {
	if (p_hidden == paint_gizmo_hidden) return;
	if (p_hidden) {
		if (has_meta("_edit_lock_")) return; // locked by the user: nothing to do, nothing to undo
		set_meta("_edit_lock_", true);
		set_meta(PAINT_LOCK_MARK, true);
	} else {
		if (has_meta(PAINT_LOCK_MARK)) {
			remove_meta("_edit_lock_");
			remove_meta(PAINT_LOCK_MARK);
		}
	}
	paint_gizmo_hidden = p_hidden;
}

bool TerrainArea::is_stroke_layer_kept(int p_layer_id) const {
	if (paint_layers.is_empty()) return !paint_layers_checked;
	for (int i = 0; i < paint_layers.size(); i++) {
		Ref<ScatterPaintLayer> l = paint_layers[i];
		if (l.is_valid() && l->get_layer_id() == p_layer_id) return true;
	}
	return false;
}

void TerrainArea::set_paint_layers_checked(bool v) {
	paint_layers_checked = v;
	rebuild_effective();
}

// Once the strokes are known (editor, or a game testing terrain changes): an area with strokes but no layers, from
// before layers (or one whose layers were all deleted by 0.9.0, which kept applying their strokes), gets a layer for
// its strokes. Same result as before, and from then on deleting the last layer takes its strokes away.
void TerrainArea::adopt_unlayered_strokes() {
	if (paint_layers_checked || strokes_pending) return;
	TerrainScatter *ts = is_inside_tree() ? get_scatter() : nullptr;
	if (ts && ts->is_read_only()) return; // a newer plugin's data: changed by nothing
	paint_layers_checked = true;
	if (!paint_layers.is_empty() || parsed.empty()) return;
	std::vector<int> stroke_ids;
	for (const auto &s : parsed) stroke_ids.push_back(s->layer);
	const std::vector<int> ids = sc::sculpt_unlayered_ids(stroke_ids);
	Array ls;
	for (size_t i = 0; i < ids.size(); i++) {
		Ref<ScatterPaintLayer> l;
		l.instantiate();
		l->set_layer_name(String("Layer ") + String::num_int64((int64_t)i + 1));
		l->set_layer_id(ids[i]);
		ls.push_back(l);
	}
	set_paint_layers(ls);
}

void TerrainArea::set_paint_layers(const Array &v) {
	const Callable cb = callable_mp(this, &TerrainArea::on_paint_layer_changed);
	for (int i = 0; i < paint_layers.size(); i++) {
		Ref<ScatterPaintLayer> l = paint_layers[i];
		if (l.is_valid() && l->is_connected("changed", cb)) l->disconnect("changed", cb);
	}
	paint_layers = Array();
	for (int i = 0; i < v.size(); i++) {
		Ref<ScatterPaintLayer> l = v[i];
		if (l.is_null()) { // an empty slot from the inspector's Add: a new layer
			l.instantiate();
			l->set_layer_name(String("Layer ") + String::num_int64(i + 1));
		}
		bool shared = false; // the same resource twice (a duplicated slot): the copy is a new layer
		for (int k = 0; k < paint_layers.size() && !shared; k++) shared = paint_layers[k] == Variant(l);
		if (shared) l = l->duplicate();
		for (int k = 0; k < paint_layers.size() && l->get_layer_id() >= 0; k++) {
			Ref<ScatterPaintLayer> o = paint_layers[k];
			if (o.is_valid() && o->get_layer_id() == l->get_layer_id()) l->set_layer_id(-1); // a copy of a layer: its own strokes
		}
		paint_layers.push_back(l);
		if (!l->is_connected("changed", cb)) l->connect("changed", cb);
	}
	// new layers get their ids once the whole list is known, so none takes an id a later entry keeps
	for (int i = 0; i < paint_layers.size(); i++) {
		Ref<ScatterPaintLayer> l = paint_layers[i];
		if (l->get_layer_id() < 0) l->set_layer_id(next_paint_layer_id());
	}
	active_paint_layer = std::max(0, std::min(active_paint_layer, (int)paint_layers.size() - 1));
	paint_layer_names = String();
	for (int i = 0; i < paint_layers.size(); i++) paint_layer_names += Ref<ScatterPaintLayer>(paint_layers[i])->get_layer_name() + "\n";
	rebuild_effective();
	notify_property_list_changed();
	notify_changed();
}

void TerrainArea::on_paint_layer_changed() {
	rebuild_effective();
	// Only a renamed layer needs the inspector rebuilt (the active layer's list shows the names): rebuilding it on every
	// change folds up the layer being edited, mid-drag.
	String names;
	for (int i = 0; i < paint_layers.size(); i++) {
		Ref<ScatterPaintLayer> l = paint_layers[i];
		names += (l.is_valid() ? l->get_layer_name() : String()) + "\n";
	}
	if (names != paint_layer_names) {
		paint_layer_names = names;
		notify_property_list_changed();
	}
	notify_changed();
}

void TerrainArea::set_active_paint_layer(int v) {
	active_paint_layer = std::max(0, std::min(v, (int)paint_layers.size() - 1));
}

int TerrainArea::get_active_layer_id() const {
	if (paint_layers.is_empty()) return next_paint_layer_id(); // the layer the first stroke makes (0 in a new area)
	Ref<ScatterPaintLayer> l = paint_layers[std::max(0, std::min(active_paint_layer, (int)paint_layers.size() - 1))];
	return l.is_valid() ? l->get_layer_id() : 0;
}

bool TerrainArea::get_layer_effect(int p_layer_id, int &r_stamps, float &r_strength) const {
	r_stamps = 1;
	r_strength = 1.f;
	// no layers: an area from before layers applies all; otherwise only the stroke being painted, whose layer it makes
	if (paint_layers.is_empty()) return !paint_layers_checked || p_layer_id == next_paint_layer_id();
	for (const sc::SculptLayer &l : layer_params(paint_layers)) {
		if (l.id != p_layer_id) continue;
		r_stamps = std::max(1, std::min(l.stamps, sc::SCULPT_MAX_STAMPS));
		r_strength = std::max(0.f, l.strength);
		return l.enabled;
	}
	return false;
}

uint64_t TerrainArea::effective_stroke_hash(uint64_t p_hash, int p_layer_id) const {
	int n = 1;
	float k = 1.f;
	get_layer_effect(p_layer_id, n, k);
	return sc::sculpt_effective_hash(p_hash, n, k);
}

// Strokes of layers that were deleted stay until the scene is saved, so undoing the deletion brings them back.
void TerrainArea::prune_deleted_layer_strokes() {
	if (strokes_pending || (paint_layers.is_empty() && !paint_layers_checked)) return; // no layers yet: all strokes apply
	TerrainScatter *ts = is_inside_tree() ? get_scatter() : nullptr;
	if (ts && ts->is_read_only()) return; // a newer plugin's data: changed by nothing
	const std::vector<sc::SculptLayer> layers = layer_params(paint_layers);
	Array keep;
	for (size_t i = 0; i < parsed.size(); i++) {
		bool known = false;
		for (const sc::SculptLayer &l : layers) known = known || l.id == parsed[i]->layer;
		if (known) keep.push_back(strokes[(int64_t)i]);
	}
	if (keep.size() != strokes.size()) set_strokes(keep);
}

// ------------------------------------------------------------------ P2: strokes file
// "SCSK", format version, stroke count, then per stroke its byte count and bytes (sc::SculptStroke::serialize), all in
// one zstd-compressed Godot file: a collapsed layer is mostly zeros and shrinks to a few MB.
static const uint32_t STROKES_FILE_VERSION = 1;

String TerrainArea::get_strokes_file_path() const {
	TerrainScatter *ts = is_inside_tree() ? get_scatter() : nullptr;
	return ts ? ts->get_strokes_path(area_uid) : String();
}

bool TerrainArea::load_strokes_file() {
	if (!strokes_pending) return true;
	const String path = get_strokes_file_path();
	if (path.is_empty() || !FileAccess::file_exists(path)) return false;
	Ref<FileAccess> f = FileAccess::open_compressed(path, FileAccess::READ, FileAccess::COMPRESSION_ZSTD);
	if (f.is_null()) return false;
	const PackedByteArray head = f->get_buffer(8);
	const std::string raw(reinterpret_cast<const char *>(head.ptr()), (size_t)head.size());
	if (raw.size() < 8 || raw.compare(0, 4, "SCSK") != 0) {
		UtilityFunctions::push_warning(String("TerrainArea '") + String(get_name()) + "': '" + path + "' is not a strokes file.");
		return false;
	}
	uint32_t ver;
	std::memcpy(&ver, raw.data() + 4, 4);
	if (ver > STROKES_FILE_VERSION) {
		if (TerrainScatter *ts = get_scatter()) ts->note_newer_file(raw, "SCSK", path); // read only from now on
		return false;
	}
	const uint32_t n = f->get_32();
	Array out;
	for (uint32_t i = 0; i < n && !f->eof_reached(); i++) {
		const uint32_t len = f->get_32();
		out.push_back(f->get_buffer(len));
	}
	if ((uint32_t)out.size() != n || (f->get_error() != OK && f->get_error() != ERR_FILE_EOF)) {
		UtilityFunctions::push_warning(String("TerrainArea '") + String(get_name()) + "': could not read '" + path + "'.");
		return false;
	}
	set_strokes(out);
	strokes_pending = false;
	strokes_dirty = false;
	return true;
}

// Before the scene is saved: the strokes go to their file, and the scene keeps only the id. Without a data folder
// (terrain data not saved, no data_directory) they stay in the scene as before.
void TerrainArea::write_strokes_file() {
	saving_external = false;
	if (strokes_pending && !load_strokes_file()) {
		saving_external = true; // not read: leave the file and the scene's reference to it as they are
		return;
	}
	TerrainScatter *ts = is_inside_tree() ? get_scatter() : nullptr;
	if (strokes.is_empty()) {
		if (strokes_in_file && ts && !ts->is_read_only()) {
			const String old = get_strokes_file_path();
			if (!old.is_empty() && FileAccess::file_exists(old)) DirAccess::remove_absolute(old);
		}
		strokes_in_file = false;
		return;
	}
	if (!ts || ts->is_read_only() || ts->get_data_dir().is_empty()) {
		strokes_in_file = false; // in the scene
		return;
	}
	if (area_uid.is_empty()) {
		const uint64_t a = Time::get_singleton()->get_ticks_usec() ^ ((uint64_t)UtilityFunctions::randi() << 20) ^ (uint64_t)get_instance_id();
		area_uid = String::num_uint64(sc::splitmix64(a), 16).lpad(16, "0");
		strokes_dirty = true;
	}
	const String path = get_strokes_file_path();
	if (strokes_dirty || !FileAccess::file_exists(path)) {
		DirAccess::make_dir_recursive_absolute(path.get_base_dir());
		const String tmp = path + String(".tmp");
		{
			Ref<FileAccess> f = FileAccess::open_compressed(tmp, FileAccess::WRITE, FileAccess::COMPRESSION_ZSTD);
			if (f.is_null()) {
				UtilityFunctions::push_warning(String("TerrainArea '") + String(get_name()) + "': could not write '" + tmp + "'; the strokes are saved in the scene.");
				strokes_in_file = false;
				return;
			}
			PackedByteArray head;
			head.resize(4);
			memcpy(head.ptrw(), "SCSK", 4);
			f->store_buffer(head);
			f->store_32(STROKES_FILE_VERSION);
			f->store_32((uint32_t)strokes.size());
			for (int i = 0; i < strokes.size(); i++) {
				const PackedByteArray b = strokes[i];
				f->store_32((uint32_t)b.size());
				f->store_buffer(b);
			}
			f->close();
		}
		if (FileAccess::file_exists(path)) DirAccess::remove_absolute(path);
		if (DirAccess::rename_absolute(tmp, path) != OK) {
			UtilityFunctions::push_warning(String("TerrainArea '") + String(get_name()) + "': could not write '" + path + "'; the strokes are saved in the scene.");
			strokes_in_file = false;
			return;
		}
		strokes_dirty = false;
	}
	strokes_in_file = true;
	saving_external = true;
}

// Ctrl+D or copy and paste copies the id: the copy (later in the tree) takes a new one and writes its own file.
void TerrainArea::check_uid_clash() {
	if (area_uid.is_empty() || !is_inside_tree()) return;
	load_strokes_file(); // still under the shared id: the copy starts with the original's strokes
	TypedArray<Node> nodes = get_tree()->get_nodes_in_group(sc_groups::volumes);
	for (int i = 0; i < nodes.size(); i++) {
		TerrainArea *a = Object::cast_to<TerrainArea>((Object *)nodes[i]);
		if (a == this) break;
		if (a && a->area_uid == area_uid) {
			area_uid = String();
			strokes_dirty = true;
			return;
		}
	}
}

sc::SculptXform TerrainArea::get_sculpt_xform() const {
	const Transform3D t = is_inside_tree() ? get_global_transform() : get_transform();
	sc::SculptXform x;
	const Vector3 cx = t.basis.get_column(0), cz = t.basis.get_column(2);
	x.m00 = cx.x;
	x.m10 = cx.z;
	x.m01 = cz.x;
	x.m11 = cz.z;
	x.ox = t.origin.x + x.m00 * stroke_offset.x + x.m01 * stroke_offset.y;
	x.oz = t.origin.z + x.m10 * stroke_offset.x + x.m11 * stroke_offset.y;
	return x;
}

void TerrainArea::add_stroke(int p_tool, const PackedVector3Array &p_points, const Dictionary &p_settings) {
	if (p_tool < 0 || p_tool >= sc::SCULPT_TOOL_COUNT || p_points.is_empty()) return;
	const sc::SculptXform xf = get_sculpt_xform();
	const float scale = std::max(1e-4f, xf.size_scale());
	sc::SculptStroke s;
	s.tool = p_tool;
	s.size = (float)(double)p_settings.get("size", 20.0) / scale;
	s.strength = (float)(double)p_settings.get("strength", 0.33);
	s.gamma = (float)(double)p_settings.get("gamma", 1.0);
	s.height = (float)(double)p_settings.get("height", 0.0);
	s.subtract = (bool)p_settings.get("subtract", false);
	s.texture = (int)(int64_t)p_settings.get("texture", 0);
	s.wetness = (float)(double)p_settings.get("wetness", 0.0);
	const Color col = p_settings.get("color", Color(1, 1, 1));
	s.color[0] = col.r;
	s.color[1] = col.g;
	s.color[2] = col.b;
	s.brush = std::string(String(p_settings.get("brush", "circle0.exr")).utf8().get_data());
	const Vector3 a = p_settings.get("slope_from", Vector3()), b = p_settings.get("slope_to", Vector3());
	xf.to_local(a.x, a.z, s.ax, s.az);
	xf.to_local(b.x, b.z, s.bx, s.bz);
	s.ah = a.y;
	s.bh = b.y;
	const float rot = (float)(double)p_settings.get("rotation", 0.0);
	if (paint_layers.is_empty() && paint_layers_checked) { // as painting does: the first stroke makes "Layer 1"
		Ref<ScatterPaintLayer> l;
		l.instantiate();
		l->set_layer_name("Layer 1");
		Array ls;
		ls.push_back(l);
		set_paint_layers(ls);
	}
	s.layer = get_active_layer_id();
	for (int i = 0; i < p_points.size(); i++) {
		sc::SculptStamp st;
		xf.to_local(p_points[i].x, p_points[i].z, st.x, st.z);
		st.rot = rot;
		s.stamps.push_back(st);
	}
	const std::string raw = s.serialize();
	PackedByteArray bytes;
	bytes.resize((int64_t)raw.size());
	memcpy(bytes.ptrw(), raw.data(), raw.size());
	push_stroke(bytes);
}

Array TerrainArea::outline_from_strokes() const {
	PackedVector2Array pts;
	const sc::SculptXform xf = get_sculpt_xform();
	for (const auto &s : parsed) {
		if (s->tool == sc::SCULPT_RASTER) {
			for (int k = 0; k < 4; k++) {
				float x, z;
				xf.to_world(s->rx + ((k & 1) ? s->rw : 0) * s->rstep, s->rz + ((k & 2) ? s->rh : 0) * s->rstep, x, z);
				pts.push_back(Vector2(x, z));
			}
			continue;
		}
		const float r = s->size * 0.5f * xf.scale();
		for (const sc::SculptStamp &st : s->stamps) {
			float x, z;
			xf.to_world(st.x, st.z, x, z);
			for (int k = 0; k < 12; k++) pts.push_back(Vector2(x + r * Math::cos(6.28318530718 * k / 12.0), z + r * Math::sin(6.28318530718 * k / 12.0)));
		}
	}
	if (pts.size() < 3 || !is_inside_tree()) return Array();
	const PackedVector2Array hull = Geometry2D::get_singleton()->convex_hull(pts);
	std::vector<sc::P2> ring;
	float len = 0.f;
	for (int i = 0; i + 1 < hull.size(); i++) {
		ring.emplace_back(hull[i].x, hull[i].y);
		len += hull[i].distance_to(hull[i + 1]);
	}
	if (ring.size() < 3) return Array();
	const std::vector<sc::P2> rs = sc::resample_closed(ring, std::max(0.5f, len / 16.f), 16);
	const Transform3D inv = get_global_transform().affine_inverse();
	PackedVector3Array pos, in, out;
	for (const sc::P2 &p : rs) pos.push_back(inv.xform(Vector3(p.x, draped_height(p.x, p.z, get_global_position().y), p.z)));
	const int n = (int)pos.size();
	if (n < 3) return Array();
	for (int i = 0; i < n; i++) { // smooth points
		Vector3 d = (pos[(i + 1) % n] - pos[(i + n - 1) % n]) / 6.f;
		d.y = 0.f;
		in.push_back(-d);
		out.push_back(d);
	}
	Array a;
	a.push_back(pos);
	a.push_back(in);
	a.push_back(out);
	a.push_back(stroke_offset);
	return a;
}

// ------------------------------------------------------------------ the old name
void TerrainArea::_bind_methods() {
	ClassDB::bind_method(D_METHOD("set_curve", "curve"), &TerrainArea::set_curve);
	ClassDB::bind_method(D_METHOD("get_curve"), &TerrainArea::get_curve);
	ClassDB::bind_method(D_METHOD("set_surface_offset", "metres"), &TerrainArea::set_surface_offset);
	ClassDB::bind_method(D_METHOD("get_surface_offset"), &TerrainArea::get_surface_offset);
	ClassDB::bind_method(D_METHOD("get_draped_outline", "spacing", "max_points"), &TerrainArea::get_draped_outline, DEFVAL(1.f), DEFVAL(1500));
	ClassDB::bind_method(D_METHOD("set_enabled", "enabled"), &TerrainArea::set_enabled);
	ClassDB::bind_method(D_METHOD("get_enabled"), &TerrainArea::get_enabled);
	ClassDB::bind_method(D_METHOD("set_mode", "mode"), &TerrainArea::set_mode);
	ClassDB::bind_method(D_METHOD("get_mode"), &TerrainArea::get_mode);
	ClassDB::bind_method(D_METHOD("set_feather", "metres"), &TerrainArea::set_feather);
	ClassDB::bind_method(D_METHOD("get_feather"), &TerrainArea::get_feather);
	ClassDB::bind_method(D_METHOD("set_also_block_scatter", "enabled"), &TerrainArea::set_also_block_scatter);
	ClassDB::bind_method(D_METHOD("get_also_block_scatter"), &TerrainArea::get_also_block_scatter);
#define TA_BIND(name) \
	ClassDB::bind_method(D_METHOD("set_" #name, "value"), &TerrainArea::set_##name); \
	ClassDB::bind_method(D_METHOD("get_" #name), &TerrainArea::get_##name);
	TA_BIND(perimeter_falloff)
	TA_BIND(perimeter_position)
	TA_BIND(perimeter_curve)
	TA_BIND(perimeter_inside_density)
	TA_BIND(perimeter_scale)
	TA_BIND(perimeter_noise)
	TA_BIND(perimeter_noise_scale)
	TA_BIND(protect_strength)
#undef TA_BIND
	ClassDB::bind_method(D_METHOD("set_negative", "negative"), &TerrainArea::set_negative);
	ClassDB::bind_method(D_METHOD("get_negative"), &TerrainArea::get_negative);
	ClassDB::bind_method(D_METHOD("set_edge_falloff", "metres"), &TerrainArea::set_edge_falloff);
	ClassDB::bind_method(D_METHOD("get_edge_falloff"), &TerrainArea::get_edge_falloff);
	ClassDB::bind_method(D_METHOD("set_profile", "profile"), &TerrainArea::set_profile);
	ClassDB::bind_method(D_METHOD("get_profile"), &TerrainArea::get_profile);
	ClassDB::bind_method(D_METHOD("set_baked_bounds", "bounds"), &TerrainArea::set_baked_bounds);
	ClassDB::bind_method(D_METHOD("get_baked_bounds"), &TerrainArea::get_baked_bounds);
	ClassDB::bind_method(D_METHOD("set_shape_radius", "metres"), &TerrainArea::set_shape_radius);
	ClassDB::bind_method(D_METHOD("get_shape_radius"), &TerrainArea::get_shape_radius);
	ClassDB::bind_method(D_METHOD("get_btn_reset_shape"), &TerrainArea::get_btn_reset_shape);
	ClassDB::bind_method(D_METHOD("reset_shape_to_radius"), &TerrainArea::reset_shape_to_radius);
	ClassDB::bind_method(D_METHOD("get_btn_drape"), &TerrainArea::get_btn_drape);
	ClassDB::bind_method(D_METHOD("drape_on_terrain"), &TerrainArea::drape_on_terrain);
	ClassDB::bind_method(D_METHOD("reset_to_circle", "radius", "points"), &TerrainArea::reset_to_circle, DEFVAL(8));
	ClassDB::bind_method(D_METHOD("get_polygon_xz"), &TerrainArea::get_polygon_xz);
	ClassDB::bind_method(D_METHOD("get_curve_data"), &TerrainArea::get_curve_data);
	ClassDB::bind_method(D_METHOD("set_curve_data", "data"), &TerrainArea::set_curve_data);
	ClassDB::bind_method(D_METHOD("estimate_instance_count"), &TerrainArea::estimate_instance_count);
	ClassDB::bind_method(D_METHOD("get_bounds"), &TerrainArea::get_bounds);

	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "enabled"), "set_enabled", "get_enabled");
	ADD_PROPERTY(PropertyInfo(Variant::INT, "mode", PROPERTY_HINT_ENUM, "Scatter,Hole,Protect terrain,Paint,Patch,Lake"), "set_mode", "get_mode");
	// The order is the inspector's. A heading that isn't for the area's mode is left out (_validate_property), so what
	// follows it stands with whatever came before.
	ADD_GROUP("Lake", "lake_");
#define TA_BIND(name) \
	ClassDB::bind_method(D_METHOD("set_" #name, "value"), &TerrainArea::set_##name); \
	ClassDB::bind_method(D_METHOD("get_" #name), &TerrainArea::get_##name);
	TA_BIND(lake_level_mode)
	TA_BIND(lake_level_offset)
	TA_BIND(lake_height)
	TA_BIND(lake_depth)
	TA_BIND(lake_shore_width)
	TA_BIND(lake_bank_width)
	TA_BIND(lake_bed_texture)
	TA_BIND(lake_texture_blend)
	TA_BIND(lake_shore_wetness)
	TA_BIND(lake_water)
	TA_BIND(lake_natural_shape)
	TA_BIND(lake_wave_strength)
	TA_BIND(lake_wave_speed)
	TA_BIND(lake_wind_direction)
	TA_BIND(lake_material)
	TA_BIND(lake_water_y)
	TA_BIND(lake_has_level)
	TA_BIND(lake_bed_version)
#undef TA_BIND
	ClassDB::bind_method(D_METHOD("get_lake_water_level"), &TerrainArea::get_lake_water_level);
	ClassDB::bind_method(D_METHOD("get_lake_water_at", "position"), &TerrainArea::get_lake_water_at);
	ClassDB::bind_method(D_METHOD("get_lake_mesh"), &TerrainArea::get_lake_mesh);
	ADD_PROPERTY(PropertyInfo(Variant::INT, "lake_level_mode", PROPERTY_HINT_ENUM, "Automatic,Fixed height"), "set_lake_level_mode", "get_lake_level_mode");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "lake_level_offset", PROPERTY_HINT_RANGE, "-10,10,0.01,or_less,or_greater,suffix:m"), "set_lake_level_offset", "get_lake_level_offset");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "lake_height", PROPERTY_HINT_RANGE, "-500,500,0.01,or_less,or_greater,suffix:m"), "set_lake_height", "get_lake_height");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "lake_depth", PROPERTY_HINT_RANGE, "0,30,0.05,or_greater,suffix:m"), "set_lake_depth", "get_lake_depth");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "lake_natural_shape", PROPERTY_HINT_RANGE, "0,1,0.01"), "set_lake_natural_shape", "get_lake_natural_shape");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "lake_shore_width", PROPERTY_HINT_RANGE, "0.5,100,0.1,or_greater,suffix:m"), "set_lake_shore_width", "get_lake_shore_width");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "lake_bank_width", PROPERTY_HINT_RANGE, "0,50,0.1,or_greater,suffix:m"), "set_lake_bank_width", "get_lake_bank_width");
	ADD_PROPERTY(PropertyInfo(Variant::INT, "lake_bed_texture", PROPERTY_HINT_RANGE, "-1,31,1"), "set_lake_bed_texture", "get_lake_bed_texture");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "lake_texture_blend", PROPERTY_HINT_RANGE, "0,30,0.1,or_greater,suffix:m"), "set_lake_texture_blend", "get_lake_texture_blend");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "lake_shore_wetness", PROPERTY_HINT_RANGE, "0,1,0.01"), "set_lake_shore_wetness", "get_lake_shore_wetness");
	ADD_PROPERTY(PropertyInfo(Variant::INT, "lake_water", PROPERTY_HINT_ENUM, "Material,Clear,Turquoise,Green river,Dark forest creek,Muddy,Same as its river"), "set_lake_water", "get_lake_water");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "lake_wave_strength", PROPERTY_HINT_RANGE, "0,2,0.01,or_greater"), "set_lake_wave_strength", "get_lake_wave_strength");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "lake_wave_speed", PROPERTY_HINT_RANGE, "0,2,0.01,or_greater,suffix:m/s"), "set_lake_wave_speed", "get_lake_wave_speed");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "lake_wind_direction", PROPERTY_HINT_RANGE, "-180,180,0.1,suffix:deg"), "set_lake_wind_direction", "get_lake_wind_direction");
	ADD_PROPERTY(PropertyInfo(Variant::OBJECT, "lake_material", PROPERTY_HINT_RESOURCE_TYPE, "ShaderMaterial,StandardMaterial3D"), "set_lake_material", "get_lake_material");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "lake_water_y", PROPERTY_HINT_NONE, "", PROPERTY_USAGE_STORAGE), "set_lake_water_y", "get_lake_water_y");
	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "lake_has_level", PROPERTY_HINT_NONE, "", PROPERTY_USAGE_STORAGE), "set_lake_has_level", "get_lake_has_level");
	ADD_PROPERTY(PropertyInfo(Variant::INT, "lake_bed_version", PROPERTY_HINT_NONE, "", PROPERTY_USAGE_STORAGE), "set_lake_bed_version", "get_lake_bed_version");
	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "negative", PROPERTY_HINT_NONE, "", PROPERTY_USAGE_NONE), "set_negative", "get_negative"); // pre-D5 scenes
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "feather", PROPERTY_HINT_RANGE, "0,100,0.1,or_greater,suffix:m"), "set_feather", "get_feather");
	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "also_block_scatter"), "set_also_block_scatter", "get_also_block_scatter");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "protect_strength", PROPERTY_HINT_RANGE, "0,1,0.01"), "set_protect_strength", "get_protect_strength");
	ClassDB::bind_method(D_METHOD("set_amount", "value"), &TerrainArea::set_amount);
	ClassDB::bind_method(D_METHOD("get_amount"), &TerrainArea::get_amount);
	ClassDB::bind_method(D_METHOD("set_apply_order", "value"), &TerrainArea::set_apply_order);
	ClassDB::bind_method(D_METHOD("get_apply_order"), &TerrainArea::get_apply_order);
	ClassDB::bind_method(D_METHOD("set_clip_to_outline", "value"), &TerrainArea::set_clip_to_outline);
	ClassDB::bind_method(D_METHOD("get_clip_to_outline"), &TerrainArea::get_clip_to_outline);
	ClassDB::bind_method(D_METHOD("set_paint_layers", "layers"), &TerrainArea::set_paint_layers);
	ClassDB::bind_method(D_METHOD("get_paint_layers"), &TerrainArea::get_paint_layers);
	ClassDB::bind_method(D_METHOD("set_active_paint_layer", "index"), &TerrainArea::set_active_paint_layer);
	ClassDB::bind_method(D_METHOD("get_active_paint_layer"), &TerrainArea::get_active_paint_layer);
	ClassDB::bind_method(D_METHOD("set_paint_layers_checked", "value"), &TerrainArea::set_paint_layers_checked);
	ClassDB::bind_method(D_METHOD("get_paint_layers_checked"), &TerrainArea::get_paint_layers_checked);
	ClassDB::bind_method(D_METHOD("set_respect_protect", "value"), &TerrainArea::set_respect_protect);
	ClassDB::bind_method(D_METHOD("get_respect_protect"), &TerrainArea::get_respect_protect);
	ADD_GROUP("", ""); // the paint settings: shown in the Paint tools
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "amount", PROPERTY_HINT_RANGE, "-10,10,0.01,or_less,or_greater"), "set_amount", "get_amount");
	ADD_PROPERTY(PropertyInfo(Variant::INT, "apply_order", PROPERTY_HINT_ENUM, "Before paths,After paths"), "set_apply_order", "get_apply_order");
	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "clip_to_outline"), "set_clip_to_outline", "get_clip_to_outline");
	ADD_PROPERTY(PropertyInfo(Variant::ARRAY, "paint_layers", PROPERTY_HINT_TYPE_STRING, String::num_int64(Variant::OBJECT) + "/" + String::num_int64(PROPERTY_HINT_RESOURCE_TYPE) + ":ScatterPaintLayer"), "set_paint_layers", "get_paint_layers");
	ADD_PROPERTY(PropertyInfo(Variant::INT, "active_paint_layer", PROPERTY_HINT_ENUM, ""), "set_active_paint_layer", "get_active_paint_layer");
	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "paint_layers_checked", PROPERTY_HINT_NONE, "", PROPERTY_USAGE_STORAGE), "set_paint_layers_checked", "get_paint_layers_checked");
	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "respect_protect"), "set_respect_protect", "get_respect_protect");
	ADD_GROUP("Scatter", ""); // a lake's: which layers it clears
	ClassDB::bind_method(D_METHOD("set_affect_all_layers", "enabled"), &TerrainArea::set_affect_all_layers);
	ClassDB::bind_method(D_METHOD("get_affect_all_layers"), &TerrainArea::get_affect_all_layers);
	ClassDB::bind_method(D_METHOD("set_affected_layers", "names"), &TerrainArea::set_affected_layers);
	ClassDB::bind_method(D_METHOD("get_affected_layers"), &TerrainArea::get_affected_layers);
	ClassDB::bind_method(D_METHOD("get_layer_choices"), &TerrainArea::get_layer_choices);
	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "affect_all_layers"), "set_affect_all_layers", "get_affect_all_layers");
	ADD_PROPERTY(PropertyInfo(Variant::PACKED_STRING_ARRAY, "affected_layers"), "set_affected_layers", "get_affected_layers");
	ClassDB::bind_method(D_METHOD("set_layer_overrides", "rules"), &TerrainArea::set_layer_overrides);
	ClassDB::bind_method(D_METHOD("get_layer_overrides"), &TerrainArea::get_layer_overrides);
	ADD_PROPERTY(PropertyInfo(Variant::ARRAY, "layer_overrides", PROPERTY_HINT_TYPE_STRING, String::num_int64(Variant::OBJECT) + "/" + String::num_int64(PROPERTY_HINT_RESOURCE_TYPE) + ":ScatterAreaRule"), "set_layer_overrides", "get_layer_overrides");
	ADD_GROUP("", "");
	ClassDB::bind_method(D_METHOD("set_add_regions", "value"), &TerrainArea::set_add_regions);
	ClassDB::bind_method(D_METHOD("get_add_regions"), &TerrainArea::get_add_regions);
	ClassDB::bind_method(D_METHOD("set_fill_tool", "value"), &TerrainArea::set_fill_tool);
	ClassDB::bind_method(D_METHOD("get_fill_tool"), &TerrainArea::get_fill_tool);
	ClassDB::bind_method(D_METHOD("set_fill_height", "value"), &TerrainArea::set_fill_height);
	ClassDB::bind_method(D_METHOD("get_fill_height"), &TerrainArea::get_fill_height);
	ClassDB::bind_method(D_METHOD("set_fill_strength", "value"), &TerrainArea::set_fill_strength);
	ClassDB::bind_method(D_METHOD("get_fill_strength"), &TerrainArea::get_fill_strength);
	ClassDB::bind_method(D_METHOD("set_fill_brush", "value"), &TerrainArea::set_fill_brush);
	ClassDB::bind_method(D_METHOD("get_fill_brush"), &TerrainArea::get_fill_brush);
	ClassDB::bind_method(D_METHOD("set_fill_slope_from", "value"), &TerrainArea::set_fill_slope_from);
	ClassDB::bind_method(D_METHOD("get_fill_slope_from"), &TerrainArea::get_fill_slope_from);
	ClassDB::bind_method(D_METHOD("set_fill_slope_to", "value"), &TerrainArea::set_fill_slope_to);
	ClassDB::bind_method(D_METHOD("get_fill_slope_to"), &TerrainArea::get_fill_slope_to);
	ClassDB::bind_method(D_METHOD("set_stroke_offset", "value"), &TerrainArea::set_stroke_offset);
	ClassDB::bind_method(D_METHOD("get_stroke_offset"), &TerrainArea::get_stroke_offset);
	ClassDB::bind_method(D_METHOD("set_strokes", "value"), &TerrainArea::set_strokes);
	ClassDB::bind_method(D_METHOD("get_strokes"), &TerrainArea::get_strokes);
	ClassDB::bind_method(D_METHOD("push_stroke", "bytes"), &TerrainArea::push_stroke);
	ClassDB::bind_method(D_METHOD("pop_stroke"), &TerrainArea::pop_stroke);
	ClassDB::bind_method(D_METHOD("get_stroke_count"), &TerrainArea::get_stroke_count);
	ClassDB::bind_method(D_METHOD("get_stamp_count"), &TerrainArea::get_stamp_count);
	ClassDB::bind_method(D_METHOD("add_stroke", "tool", "points", "settings"), &TerrainArea::add_stroke, DEFVAL(Dictionary()));
	ClassDB::bind_method(D_METHOD("clear_strokes"), &TerrainArea::clear_strokes);
	ClassDB::bind_method(D_METHOD("outline_from_strokes"), &TerrainArea::outline_from_strokes);
	ADD_GROUP("Advanced", "");
	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "add_regions"), "set_add_regions", "get_add_regions");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "edge_falloff", PROPERTY_HINT_RANGE, "0,100,0.1,or_greater,suffix:m"), "set_edge_falloff", "get_edge_falloff");
	ADD_PROPERTY(PropertyInfo(Variant::OBJECT, "profile", PROPERTY_HINT_RESOURCE_TYPE, "ScatterProfile"), "set_profile", "get_profile");
	ClassDB::bind_method(D_METHOD("set_scatter_node", "path"), &TerrainArea::set_scatter_node);
	ClassDB::bind_method(D_METHOD("get_scatter_node"), &TerrainArea::get_scatter_node);
	ADD_PROPERTY(PropertyInfo(Variant::NODE_PATH, "scatter_node", PROPERTY_HINT_NODE_PATH_VALID_TYPES, "TerrainScatter"), "set_scatter_node", "get_scatter_node");
	ADD_GROUP("Wind", "wind_"); // W1
	ClassDB::bind_method(D_METHOD("set_wind_follow_sky3d", "value"), &TerrainArea::set_wind_follow_sky3d);
	ClassDB::bind_method(D_METHOD("get_wind_follow_sky3d"), &TerrainArea::get_wind_follow_sky3d);
	ClassDB::bind_method(D_METHOD("set_wind_direction", "degrees"), &TerrainArea::set_wind_direction);
	ClassDB::bind_method(D_METHOD("get_wind_direction"), &TerrainArea::get_wind_direction);
	ClassDB::bind_method(D_METHOD("set_wind_strength", "value"), &TerrainArea::set_wind_strength);
	ClassDB::bind_method(D_METHOD("get_wind_strength"), &TerrainArea::get_wind_strength);
	ClassDB::bind_method(D_METHOD("set_wind_speed", "metres_per_second"), &TerrainArea::set_wind_speed);
	ClassDB::bind_method(D_METHOD("get_wind_speed"), &TerrainArea::get_wind_speed);
	ClassDB::bind_method(D_METHOD("set_wind_gust_strength", "value"), &TerrainArea::set_wind_gust_strength);
	ClassDB::bind_method(D_METHOD("get_wind_gust_strength"), &TerrainArea::get_wind_gust_strength);
	ClassDB::bind_method(D_METHOD("set_wind_gust_size", "metres"), &TerrainArea::set_wind_gust_size);
	ClassDB::bind_method(D_METHOD("get_wind_gust_size"), &TerrainArea::get_wind_gust_size);
	ClassDB::bind_method(D_METHOD("get_wind_direction_now"), &TerrainArea::get_wind_direction_now);
	ClassDB::bind_method(D_METHOD("set_wind_slot", "slot"), &TerrainArea::set_wind_slot);
	ClassDB::bind_method(D_METHOD("get_wind_slot"), &TerrainArea::get_wind_slot);
	ClassDB::bind_method(D_METHOD("update_wind_polling"), &TerrainArea::update_wind_polling);
	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "wind_follow_sky3d"), "set_wind_follow_sky3d", "get_wind_follow_sky3d");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "wind_direction", PROPERTY_HINT_RANGE, "-180,180,0.1,suffix:deg"), "set_wind_direction", "get_wind_direction");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "wind_strength", PROPERTY_HINT_RANGE, "0,3,0.01,or_greater"), "set_wind_strength", "get_wind_strength");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "wind_speed", PROPERTY_HINT_RANGE, "0,20,0.25,or_greater,suffix:m/s"), "set_wind_speed", "get_wind_speed");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "wind_gust_strength", PROPERTY_HINT_RANGE, "0,1,0.01"), "set_wind_gust_strength", "get_wind_gust_strength");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "wind_gust_size", PROPERTY_HINT_RANGE, "4,250,1,or_greater,suffix:m"), "set_wind_gust_size", "get_wind_gust_size");
	ADD_PROPERTY(PropertyInfo(Variant::INT, "wind_slot", PROPERTY_HINT_NONE, "", PROPERTY_USAGE_STORAGE), "set_wind_slot", "get_wind_slot"); // the area's row of the wind table
	ADD_GROUP("Perimeter", "perimeter_"); // P1
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "perimeter_falloff", PROPERTY_HINT_RANGE, "0,50,0.1,or_greater,suffix:m"), "set_perimeter_falloff", "get_perimeter_falloff");
	ADD_PROPERTY(PropertyInfo(Variant::INT, "perimeter_position", PROPERTY_HINT_ENUM, "Inside,Centered,Outside"), "set_perimeter_position", "get_perimeter_position");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "perimeter_curve", PROPERTY_HINT_EXP_EASING), "set_perimeter_curve", "get_perimeter_curve");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "perimeter_inside_density", PROPERTY_HINT_RANGE, "0,1,0.01"), "set_perimeter_inside_density", "get_perimeter_inside_density");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "perimeter_scale", PROPERTY_HINT_RANGE, "0,1,0.01"), "set_perimeter_scale", "get_perimeter_scale");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "perimeter_noise", PROPERTY_HINT_RANGE, "0,10,0.05,or_greater,suffix:m"), "set_perimeter_noise", "get_perimeter_noise");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "perimeter_noise_scale", PROPERTY_HINT_RANGE, "0.5,100,0.5,or_greater,suffix:m"), "set_perimeter_noise_scale", "get_perimeter_noise_scale");
	ADD_GROUP("Fill", "");
	ADD_PROPERTY(PropertyInfo(Variant::INT, "fill_tool", PROPERTY_HINT_ENUM, "None,Raise,Height,Smooth,Slope"), "set_fill_tool", "get_fill_tool");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "fill_height", PROPERTY_HINT_RANGE, "-500,500,0.01,or_greater,or_less,suffix:m"), "set_fill_height", "get_fill_height");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "fill_strength", PROPERTY_HINT_RANGE, "0,1,0.01"), "set_fill_strength", "get_fill_strength");
	ADD_PROPERTY(PropertyInfo(Variant::STRING, "fill_brush", PROPERTY_HINT_ENUM_SUGGESTION, "circle0.exr,circle1.exr,hill1.exr,hill2.exr,mountain1.exr,mountain2.exr,mountain3.exr,peak1.exr,ring1.exr,square1.exr,stones.exr,terrain1.exr"), "set_fill_brush", "get_fill_brush");
	ADD_PROPERTY(PropertyInfo(Variant::VECTOR3, "fill_slope_from"), "set_fill_slope_from", "get_fill_slope_from");
	ADD_PROPERTY(PropertyInfo(Variant::VECTOR3, "fill_slope_to"), "set_fill_slope_to", "get_fill_slope_to");
	ADD_GROUP("Shape", "");
	ADD_PROPERTY(PropertyInfo(Variant::OBJECT, "curve", PROPERTY_HINT_RESOURCE_TYPE, "Curve3D"), "set_curve", "get_curve"); // same name as Path3D's, so older scenes load
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "surface_offset", PROPERTY_HINT_RANGE, "0,10,0.05,or_greater,suffix:m"), "set_surface_offset", "get_surface_offset");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "shape_radius", PROPERTY_HINT_RANGE, "0.5,500,0.5,or_greater,suffix:m"), "set_shape_radius", "get_shape_radius");
	ADD_PROPERTY(PropertyInfo(Variant::CALLABLE, "reset_shape_now", PROPERTY_HINT_TOOL_BUTTON, "Reset to circle,Reload", PROPERTY_USAGE_EDITOR), "", "get_btn_reset_shape");
	ADD_PROPERTY(PropertyInfo(Variant::CALLABLE, "drape_now", PROPERTY_HINT_TOOL_BUTTON, "Drape on terrain,Terrain", PROPERTY_USAGE_EDITOR), "", "get_btn_drape");
	ADD_PROPERTY(PropertyInfo(Variant::VECTOR2, "stroke_offset", PROPERTY_HINT_NONE, "", PROPERTY_USAGE_STORAGE), "set_stroke_offset", "get_stroke_offset");
	ClassDB::bind_method(D_METHOD("set_area_uid", "uid"), &TerrainArea::set_area_uid);
	ClassDB::bind_method(D_METHOD("get_area_uid"), &TerrainArea::get_area_uid);
	ClassDB::bind_method(D_METHOD("set_strokes_in_file", "enabled"), &TerrainArea::set_strokes_in_file);
	ClassDB::bind_method(D_METHOD("get_strokes_in_file"), &TerrainArea::get_strokes_in_file);
	ADD_PROPERTY(PropertyInfo(Variant::STRING, "area_uid", PROPERTY_HINT_NONE, "", PROPERTY_USAGE_STORAGE), "set_area_uid", "get_area_uid"); // P2
	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "strokes_in_file", PROPERTY_HINT_NONE, "", PROPERTY_USAGE_STORAGE), "set_strokes_in_file", "get_strokes_in_file");
	ADD_PROPERTY(PropertyInfo(Variant::ARRAY, "strokes", PROPERTY_HINT_NONE, "", PROPERTY_USAGE_STORAGE), "set_strokes", "get_strokes");
	ADD_PROPERTY(PropertyInfo(Variant::AABB, "baked_bounds", PROPERTY_HINT_NONE, "", PROPERTY_USAGE_STORAGE), "set_baked_bounds", "get_baked_bounds");

	ADD_SIGNAL(MethodInfo("volume_changed"));
}
