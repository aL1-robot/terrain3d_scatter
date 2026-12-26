#include "terrain_scatter.h"
#include "plugin_version.h"
#include "core/river_fall.h"

#include "terrain_area.h"
#include "scatter_editor_plugin.h"
#include "scatter_status.h"

#include <algorithm>
#include <climits>
#include <cmath>
#include <cstring>
#include <limits>
#include <tuple>
#include <map>
#include <string>

#include <godot_cpp/classes/dir_access.hpp>
#include <godot_cpp/classes/engine.hpp>
#include <godot_cpp/classes/input.hpp>
#include <godot_cpp/classes/os.hpp>
#include <godot_cpp/classes/file_access.hpp>
#include <godot_cpp/classes/geometry2d.hpp>
#include <godot_cpp/classes/array_mesh.hpp>
#include <godot_cpp/classes/mesh.hpp>
#include <godot_cpp/classes/rendering_server.hpp>
#include <godot_cpp/classes/editor_undo_redo_manager.hpp>
#include <godot_cpp/classes/camera3d.hpp>
#include <godot_cpp/classes/editor_interface.hpp>
#include <godot_cpp/classes/editor_selection.hpp>
#include <godot_cpp/classes/sub_viewport.hpp>
#include <godot_cpp/classes/scene_tree.hpp>
#include <godot_cpp/classes/undo_redo.hpp>
#include <godot_cpp/classes/time.hpp>
#include <godot_cpp/classes/worker_thread_pool.hpp>
#include <godot_cpp/core/class_db.hpp>
#include <godot_cpp/variant/callable_method_pointer.hpp>
#include <godot_cpp/variant/color.hpp>
#include <godot_cpp/variant/dictionary.hpp>
#include <godot_cpp/variant/packed_color_array.hpp>
#include <godot_cpp/variant/transform3d.hpp>
#include <godot_cpp/variant/typed_array.hpp>
#include <godot_cpp/variant/utility_functions.hpp>
#include <functional>

using namespace godot;

static constexpr int T3D_CELL = 32; // Terrain3DInstancer::CELL_SIZE (pixels)
static constexpr float SETTINGS_THROTTLE_SEC = 0.15f; // max wait between a settings change and the re-scatter starting
static constexpr uint64_t DRAG_WINDOW_USEC = 350000; // B3: changes closer together than this count as one continuous drag
static constexpr int64_t UNDO_BYTES_PER_INSTANCE = 96; // B6: rough size of one stored instance (boxed Transform3D in a Variant array + colour)
static constexpr size_t UNDO_MAX_SNAPSHOTS = 16;
static constexpr int DRAG_MIN_STREAK = 3; // B3: this many such changes in a row = dragging (a single edit is never a preview)

static void begin_run_if_idle(bool idle, uint64_t &start, int64_t &count) {
	if (idle) {
		start = Time::get_singleton()->get_ticks_usec();
		count = 0;
	}
}

static void collect_owned_ids(const Ref<ScatterProfile> &p_profile, std::vector<int> &r_ids) {
	if (p_profile.is_null()) return;
	Array ls = p_profile->get_layers();
	for (int i = 0; i < ls.size(); i++) {
		Ref<ScatterLayer> l = ls[i];
		if (l.is_null()) continue;
		PackedInt32Array a = l->get_mesh_ids();
		for (int k = 0; k < a.size(); k++) r_ids.push_back(a[k]);
	}
}

// B5a: footprint radius from a Terrain3D mesh asset: half the widest horizontal extent of its mesh (bounding box, seen from
// the mesh origin so an off-centre mesh still gets covered). Returns -1 when the asset has no usable mesh, then the layer's
// footprint_radius is used. Terrain3DMeshAsset.get_mesh takes an optional LOD; the call is made to fit whatever signature the
// installed Terrain3D version has.
static Ref<Mesh> asset_mesh(const Ref<Resource> &p_asset) {
	if (p_asset.is_null() || !p_asset->has_method("get_mesh")) return Ref<Mesh>();
	int needed = 0;
	TypedArray<Dictionary> methods = p_asset->get_method_list();
	for (int i = 0; i < methods.size(); i++) {
		Dictionary m = methods[i];
		if (String(m["name"]) != "get_mesh") continue;
		Array args = m["args"];
		Array defs = m["default_args"];
		needed = (int)args.size() - (int)defs.size();
		break;
	}
	Variant mv;
	if (needed <= 0) mv = p_asset->call("get_mesh");
	else if (needed == 1) mv = p_asset->call("get_mesh", 0);
	else return Ref<Mesh>();
	return mv;
}

// F1: ground outline of an asset's LOD0 mesh (its base slice), cached per mesh resource and slice height. The cache
// only grows by one small map per mesh; a reimported mesh is a new resource and gets its own entry.
static std::shared_ptr<const sc::Footprint> mesh_footprint(const Ref<Resource> &p_asset, float p_slice) {
	static std::map<std::pair<uint64_t, int>, std::shared_ptr<const sc::Footprint>> cache;
	Ref<Mesh> mesh = asset_mesh(p_asset);
	if (mesh.is_null()) return nullptr;
	const std::pair<uint64_t, int> key(mesh->get_instance_id(), (int)std::lround(p_slice * 1000.f));
	auto it = cache.find(key);
	if (it != cache.end()) return it->second;
	std::vector<float> tris;
	Ref<ArrayMesh> am = mesh;
	for (int s = 0; s < mesh->get_surface_count(); s++) {
		if (am.is_valid() && am->surface_get_primitive_type(s) != Mesh::PRIMITIVE_TRIANGLES) continue;
		Array arr = mesh->surface_get_arrays(s);
		if (arr.size() != Mesh::ARRAY_MAX) continue;
		const PackedVector3Array v = arr[Mesh::ARRAY_VERTEX];
		const PackedInt32Array idx = arr[Mesh::ARRAY_INDEX];
		auto put = [&](int i) {
			const Vector3 p = v[i];
			tris.push_back(p.x);
			tris.push_back(p.y);
			tris.push_back(p.z);
		};
		if (!idx.is_empty()) {
			for (int i = 0; i + 2 < idx.size(); i += 3) {
				if (idx[i] >= v.size() || idx[i + 1] >= v.size() || idx[i + 2] >= v.size()) continue;
				put(idx[i]); put(idx[i + 1]); put(idx[i + 2]);
			}
		} else {
			for (int i = 0; i + 2 < v.size(); i += 3) { put(i); put(i + 1); put(i + 2); }
		}
	}
	std::shared_ptr<const sc::Footprint> fp = sc::build_footprint(tris, p_slice);
	cache[key] = fp;
	return fp;
}

static float mesh_footprint_radius(const Ref<Resource> &p_asset) {
	Ref<Mesh> mesh = asset_mesh(p_asset);
	if (mesh.is_null()) return -1.f;
	const AABB b = mesh->get_aabb();
	if (b.size.x <= 0.f && b.size.z <= 0.f) return -1.f;
	const float ex = std::max(Math::abs(b.position.x), Math::abs(b.position.x + b.size.x));
	const float ez = std::max(Math::abs(b.position.z), Math::abs(b.position.z + b.size.z));
	return std::max(ex, ez);
}

// ------------------------------------------------------------------ terrain access
Object *TerrainScatter::get_terrain() const {
	if (!is_inside_tree()) return exit_cleanup_terrain; // B5a: null except while the delete cleanup runs
	Node *n = get_node_or_null(terrain_path);
	if (!n || !n->is_class("Terrain3D")) return nullptr;
	return n;
}

Object *TerrainScatter::get_data(Object *p_terrain) const {
	if (!p_terrain) return nullptr;
	Variant v = p_terrain->call("get_data");
	Object *d = v;
	return d;
}

float TerrainScatter::get_terrain_height(const Vector3 &p_global) const {
	Object *d = get_data(get_terrain());
	if (!d) return NAN;
	Variant v = d->call("get_height", p_global);
	if (v.get_type() != Variant::FLOAT) return NAN;
	return (float)(double)v;
}

float TerrainScatter::get_base_height(const Vector3 &p_global) {
	const float h = get_terrain_height(p_global);
	if (!std::isfinite(h)) return h;
	const sc::DeltaStore &d = terrain_delta();
	Object *t = get_terrain();
	if (d.empty() || !t) return h;
	if (!sculpt_before_valid) { // E1: sculpt areas are part of the ground the paths start from
		sculpt_before_valid = true;
		if (terrain_changes_active() && !find_sculpts().empty()) build_snapshot(true);
	}
	auto own = [&](int x, int z) { return d.at(x, z) - sculpt_before.at(x, z); };
	const float vs = (float)(double)t->call("get_vertex_spacing");
	const float fx = p_global.x / vs, fz = p_global.z / vs;
	const int x0 = (int)std::floor(fx), z0 = (int)std::floor(fz);
	const float u = fx - x0, v = fz - z0;
	const float a = own(x0, z0), b = own(x0 + 1, z0), c = own(x0, z0 + 1), e = own(x0 + 1, z0 + 1);
	return h - ((a * (1.f - u) + b * u) * (1.f - v) + (c * (1.f - u) + e * u) * v);
}

void TerrainScatter::connect_terrain() {
	Object *t = get_terrain();
	Object *d = get_data(t);
	if (!d) return;
	if (d->get_instance_id() == connected_data_id) return;
	connected_data_id = d->get_instance_id();
	d->connect("maps_edited", callable_mp(this, &TerrainScatter::on_maps_edited));
}

void TerrainScatter::_ready() {
	add_to_group(sc_groups::nodes); // volumes elsewhere in the scene find us through this group
	migrate_legacy_profile(); // Phase 4 A1: before anything reads the profiles
	// Phase 4 F7: saved by a newer plugin? Then this one changes nothing (refuse_writes). Otherwise the scene is marked
	// with this plugin's data version, so an older plugin opening it later knows it may not understand it.
	if (data_version > T3DS_DATA_VERSION) refuse_writes();
	ensure_uid(); // D7
	if (!is_read_only()) data_version = wanted_data_version();
	if (Engine::get_singleton()->is_editor_hint()) check_scene_copy(false); // 0.9.0: a copy of another scene file?
	set_process(true);
	connect_terrain();
	connect_volumes();
	resync_watchers();
	connect_rules();
	migrate_baked_rules();
	update_rules_baked_state();
	track_volumes();
	track_owned_ids(); // baseline: what this scene already owns
	settings_change_scope(); // S2: baseline fingerprints of the layers
	volumes_initialized = true;
	refresh_all_warnings();
	if (scatter_on_ready && !Engine::get_singleton()->is_editor_hint()) {
		call_deferred("scatter_all");
	}
	// B1: a node the user just added has no owner yet when _ready runs (the editor sets it right after add_child);
	// a node loaded from a scene file always has one. Only a fresh node gets set up automatically.
	if (Engine::get_singleton()->is_editor_hint() && get_owner() == nullptr && get_parent() != nullptr && get_tree()) {
		Node *root = get_tree()->get_edited_scene_root();
		if (root && root != this && root->is_ancestor_of(this)) call_deferred("apply_setup", false);
	}
}

// ------------------------------------------------------------------ Phase 4 A1: profiles live on the areas
// Scenes saved before Phase 4 may give this node a profile (used by Scatter areas without their own) and
// whole_terrain_without_volumes (that profile over the whole terrain when no Scatter area exists). Both are read on load
// and moved: every Scatter area without a profile gets this node's profile (the same resource, shared), and the
// whole-terrain setting becomes a Scatter area over every terrain region without edge falloff. Placement stays the same,
// so nothing is re-scattered or cleared. Then both are cleared; they are never saved again (usage NONE). In the editor
// the scene is marked as changed: saving keeps the new layout, closing without saving leaves the file as it was.
void TerrainScatter::migrate_legacy_profile() {
	if (!is_inside_tree()) return;
	const Ref<ScatterProfile> legacy = profile;
	const bool whole = whole_terrain_without_volumes;
	if (legacy.is_null() && !whole) return;
	profile.unref();
	whole_terrain_without_volumes = false;
	PackedStringArray done;
	int moved = 0;
	bool any_scatter = false;
	int total = 0, holes_or_patches = 0;
	for (TerrainArea *v : find_volumes()) {
		if (v->is_sculpt()) continue;
		total++;
		if (v->is_hole() || v->is_patch()) holes_or_patches++;
		if (!v->is_scatter()) continue;
		if (v->get_enabled()) any_scatter = true;
		if (v->get_profile().is_null() && legacy.is_valid()) {
			v->set_profile(legacy);
			moved++;
		}
	}
	if (moved > 0) done.push_back(String::num_int64(moved) + " Scatter area(s) now hold the profile that was on this node");
	// same condition as the old whole-terrain scene: no enabled Scatter area, and either no area at all or a hole / patch
	Object *terrain = get_terrain();
	Object *data = get_data(terrain);
	if (whole && legacy.is_valid() && !any_scatter && (total == 0 || holes_or_patches > 0) && data) {
		const Array locs = data->call("get_region_locations");
		const float side = (float)(int64_t)terrain->call("get_region_size") * (float)(double)terrain->call("get_vertex_spacing");
		if (!locs.is_empty()) {
			Vector2i lo = locs[0], hi = locs[0];
			for (int i = 1; i < locs.size(); i++) {
				const Vector2i l = locs[i];
				lo = Vector2i(MIN(lo.x, l.x), MIN(lo.y, l.y));
				hi = Vector2i(MAX(hi.x, l.x), MAX(hi.y, l.y));
			}
			const float x0 = lo.x * side, z0 = lo.y * side, x1 = (hi.x + 1) * side, z1 = (hi.y + 1) * side;
			TerrainArea *a = memnew(TerrainArea);
			a->set_name("WholeTerrain");
			Ref<Curve3D> c;
			c.instantiate();
			const Transform3D inv = get_global_transform().affine_inverse(); // the area is our child: points in our space
			c->add_point(inv.xform(Vector3(x0, 0.f, z0)));
			c->add_point(inv.xform(Vector3(x1, 0.f, z0)));
			c->add_point(inv.xform(Vector3(x1, 0.f, z1)));
			c->add_point(inv.xform(Vector3(x0, 0.f, z1)));
			c->set_closed(true);
			a->set_curve(c);
			a->set_edge_falloff(0.f); // the whole terrain had no edge
			a->set_profile(legacy);
			add_child(a, true);
			if (Engine::get_singleton()->is_editor_hint() && get_tree() && get_tree()->get_edited_scene_root()) a->set_owner(get_tree()->get_edited_scene_root());
			else if (get_owner()) a->set_owner(get_owner());
			done.push_back("whole_terrain_without_volumes is now the Scatter area 'WholeTerrain' over the whole terrain");
		}
	}
	if (done.is_empty()) return;
	UtilityFunctions::print("TerrainScatter '", get_name(), "': moved to the areas (profiles now live on TerrainAreas): ", String("; ").join(done), ".");
	if (Engine::get_singleton()->is_editor_hint()) {
		if (EditorInterface *ei = EditorInterface::get_singleton()) ei->call_deferred("mark_scene_as_unsaved");
	}
}

void TerrainScatter::set_profile(const Ref<ScatterProfile> &p) {
	profile = p; // Phase 4 A1: legacy, moved onto the areas as soon as the node is in the tree
	if (is_inside_tree()) {
		migrate_legacy_profile();
		settings_known = false;
		on_settings_changed();
	}
}

void TerrainScatter::set_whole_terrain_without_volumes(bool v) {
	whole_terrain_without_volumes = v;
	if (is_inside_tree() && v) {
		migrate_legacy_profile();
		settings_known = false;
		on_settings_changed();
	}
}

// ------------------------------------------------------------------ Phase 4 F7: data of a newer plugin version
String TerrainScatter::get_plugin_version() { return String(t3ds_version()); }

bool TerrainScatter::is_read_only() const { return data_version > T3DS_DATA_VERSION || newer_files; }

// True when this node must not change anything: its scene or files were saved by a newer version of the plugin that may
// store things this one would misread or overwrite. It still shows what is there (the instances and terrain changes are
// in Terrain3D's own data), and says so once.
bool TerrainScatter::refuse_writes() {
	if (!is_read_only()) return false;
	if (!read_only_warned) {
		read_only_warned = true;
		UtilityFunctions::push_warning("TerrainScatter '", get_name(), "': this scene was saved with a newer version of Terrain3D Scatter (data version ",
				std::max(data_version, T3DS_DATA_VERSION + (newer_files ? 1 : 0)), ", this plugin understands ", T3DS_DATA_VERSION, " and is version ", t3ds_version(),
				"). Nothing is scattered, cleared or written until you update the plugin, so the newer data isn't damaged.");
		refresh_warnings();
	}
	return true;
}

// A sidecar file this plugin couldn't read: written by a newer version (its header has a higher format number)? Then the
// node goes read only, so the file is never overwritten with less than it holds.
bool TerrainScatter::note_newer_file(const std::string &p_raw, const char *p_magic, const String &p_path) {
	if (p_raw.size() < 8 || p_raw.compare(0, 4, p_magic) != 0) return false;
	uint32_t ver;
	std::memcpy(&ver, p_raw.data() + 4, 4);
	if (ver <= T3DS_SIDECAR_VERSION) return false;
	newer_files = true;
	UtilityFunctions::push_warning("TerrainScatter '", get_name(), "': '", p_path, "' was written by a newer version of Terrain3D Scatter (format ", (int64_t)ver, "). It is left as it is.");
	refuse_writes();
	return true;
}

// ------------------------------------------------------------------ B1: auto-setup
Node *TerrainScatter::find_terrain_node() const {
	if (!is_inside_tree() || !get_tree()) return nullptr;
	Node *root = get_tree()->get_edited_scene_root();
	if (!root) return nullptr;
	if (root->is_class("Terrain3D")) return root;
	TypedArray<Node> found = root->find_children("*", "Terrain3D", true, false);
	if (found.is_empty()) return nullptr;
	Object *o = found[0]; // first in tree order
	return Object::cast_to<Node>(o);
}

// B1: Trees (min spacing 4 m), Rocks (sparse, sunk 0.2 m, aligned to the ground) and Grass (dense, exclusion raster), in
// that placement order, smaller layers avoiding bigger ones. Meshes are guessed from the terrain's mesh names; a layer no
// name matches takes the next unused mesh, so something shows right away whatever the meshes are called.
// B1: tells which Starter layers found no mesh in the Terrain3D asset dock
void TerrainScatter::warn_starter_meshes(const Ref<ScatterProfile> &p_profile) {
	if (p_profile.is_null()) return;
	Array ls = p_profile->get_layers();
	PackedStringArray empty;
	for (int i = 0; i < ls.size(); i++) {
		Ref<ScatterLayer> l = ls[i];
		if (l.is_valid() && l->get_mesh_ids().is_empty()) empty.push_back(l->get_layer_name());
	}
	if (!empty.is_empty()) {
		UtilityFunctions::push_warning("TerrainScatter: no mesh for the starter layer(s) ", String(", ").join(empty),
				". Add meshes in the Terrain3D asset dock, then pick them in each layer's mesh_ids (the toolbar warnings list them).");
	}
}

Ref<ScatterProfile> TerrainScatter::make_starter_profile_bound() const { return make_starter_profile(get_terrain()); }

Ref<ScatterProfile> TerrainScatter::make_starter_profile(Object *p_terrain) const {
	Object *assets = nullptr;
	if (p_terrain) {
		Variant av = p_terrain->call("get_assets");
		assets = av;
	}
	Ref<ScatterProfile> p;
	p.instantiate();
	p->set_layers(ScatterProfile::make_preset_layers("Starter", assets));
	return p;
}

// B1: where the editor camera looks at the terrain (centre of the first 3D viewport). False when it looks past it.
static bool camera_look_at_terrain(Object *p_terrain, Object *p_data, Vector3 &r_hit) {
	EditorInterface *ei = EditorInterface::get_singleton();
	if (!ei || !p_terrain || !p_data || !p_terrain->has_method("get_intersection")) return false;
	SubViewport *sv = ei->get_editor_viewport_3d(0);
	Camera3D *cam = sv ? sv->get_camera_3d() : nullptr;
	if (!cam) return false;
	const Vector2 centre = Vector2(sv->get_size()) * 0.5f;
	const Variant hv = p_terrain->call("get_intersection", cam->project_ray_origin(centre), cam->project_ray_normal(centre), false);
	if (hv.get_type() != Variant::VECTOR3) return false;
	const Vector3 h = hv;
	if (!std::isfinite(h.x) || !std::isfinite(h.y) || !std::isfinite(h.z) || std::fabs(h.x) > 1e30f || std::fabs(h.z) > 1e30f) return false;
	const Variant gh = p_data->call("get_height", h); // must be over a region, not just the ray's far end
	if (gh.get_type() != Variant::FLOAT || std::isnan((double)gh)) return false;
	r_hit = Vector3(h.x, (float)(double)gh, h.z);
	return true;
}

bool TerrainScatter::get_camera_ground(Vector3 &r_pos) const {
	Object *terrain = get_terrain();
	Object *data = get_data(terrain);
	if (!data) return false;
	if (camera_look_at_terrain(terrain, data, r_pos)) return true;
	EditorInterface *ei = EditorInterface::get_singleton();
	SubViewport *sv = ei ? ei->get_editor_viewport_3d(0) : nullptr;
	Camera3D *cam = sv ? sv->get_camera_3d() : nullptr;
	if (!cam) return false;
	const Vector3 c = cam->get_global_position();
	const Variant gh = data->call("get_height", c);
	if (gh.get_type() != Variant::FLOAT || std::isnan((double)gh)) return false;
	r_pos = Vector3(c.x, (float)(double)gh, c.z);
	return true;
}

void TerrainScatter::select_in_editor(uint64_t p_node_id) {
	EditorInterface *ei = EditorInterface::get_singleton();
	Node *n = Object::cast_to<Node>(UtilityFunctions::instance_from_id((int64_t)p_node_id));
	if (!ei || !n || !n->is_inside_tree()) return;
	EditorSelection *sel = ei->get_selection();
	if (!sel) return;
	sel->clear();
	sel->add_node(n);
	ei->edit_node(n); // the outline editor opens on it, so its handles show at once
}

void TerrainScatter::apply_setup(bool p_force) {
	if (!Engine::get_singleton()->is_editor_hint() || !is_inside_tree() || !get_tree()) return;
	Node *root = get_tree()->get_edited_scene_root();
	if (!root) return;
	ScatterEditorPlugin *plugin = ScatterEditorPlugin::get_singleton();
	EditorUndoRedoManager *ur = plugin ? plugin->get_undo_redo_manager() : nullptr;
	const String title = p_force ? "Reset TerrainScatter to defaults" : "Set up TerrainScatter";
	PackedStringArray summary;
	bool opened = false;
	TerrainArea *new_volume = nullptr;
	auto open_action = [&]() {
		if (ur && !opened) ur->create_action(title, UndoRedo::MERGE_DISABLE, this);
		opened = true;
	};
	// property change: inside the undo action when the editor is available, direct otherwise
	auto set_prop = [&](const StringName &p_name, const Variant &p_new, const Variant &p_old) {
		if (p_new == p_old) return;
		open_action();
		if (ur) {
			ur->add_do_property(this, p_name, p_new);
			ur->add_undo_property(this, p_name, p_old);
		} else {
			set(p_name, p_new);
		}
	};

	// 1. Terrain3D link
	Node *found = find_terrain_node();
	Object *terrain = get_terrain();
	if (found && (p_force || !terrain)) {
		NodePath np = get_path_to(found);
		set_prop("terrain_path", np, terrain_path);
		terrain = found;
		summary.push_back(String("terrain_path = ") + String(np));
	} else if (!found && !terrain) {
		UtilityFunctions::push_warning("TerrainScatter: no Terrain3D node found in this scene. Set terrain_path by hand.");
	}

	// 2. Reset this node's own settings (only with p_force)
	if (p_force) {
		set_prop("auto_update", true, auto_update);
		set_prop("scatter_on_ready", false, scatter_on_ready);
		set_prop("pause_updates", false, paused);
		set_prop("preview_while_dragging", true, preview_while_dragging);
		set_prop("preview_density", 0.25f, preview_density);
		set_prop("preview_settle_seconds", 0.6f, preview_settle_seconds);
		set_prop("debounce_seconds", 0.4f, debounce_seconds);
		set_prop("apply_budget_ms", 4.f, apply_budget_ms);
		set_prop("batch_cells", 96, batch_cells);
		set_prop("redraw_after_scatter", true, redraw_after_scatter);
		set_prop("undo_memory_mb", 256, undo_memory_mb);
		set_prop("clear_on_delete", true, clear_on_delete);
		set_prop("debug_log", false, debug_log);
		summary.push_back("settings reset");
	}

	// 3. A 10 m circle Scatter area with its own empty profile (Phase 4 A1: profiles live on the areas; A1b: no preset
	// layers, the user adds layers or picks a preset), only if there is none
	if (find_volumes().empty()) {
		TerrainArea *vol = memnew(TerrainArea);
		vol->set_name("TerrainArea");
		vol->set_shape_radius(10.f);
		Ref<ScatterProfile> empty_profile;
		empty_profile.instantiate();
		vol->set_profile(empty_profile);
		// where the editor camera looks at the terrain; else this node's origin when that is over the terrain; else the
		// middle of the first terrain region
		if (terrain) {
			Object *data = get_data(terrain);
			Vector3 look;
			if (data && camera_look_at_terrain(terrain, data, look)) {
				vol->set_position(get_global_transform().affine_inverse().xform(look));
			} else if (data) {
				Variant hv = data->call("get_height", get_global_position());
				const bool over_terrain = hv.get_type() == Variant::FLOAT && !std::isnan((double)hv);
				if (!over_terrain) {
					Array locs = data->call("get_region_locations");
					if (!locs.is_empty()) {
						Vector2i loc = locs[0];
						const float side = (float)(int64_t)terrain->call("get_region_size") * (float)(double)terrain->call("get_vertex_spacing");
						Vector3 world((loc.x + 0.5f) * side, 0.f, (loc.y + 0.5f) * side);
						vol->set_position(get_global_transform().affine_inverse().xform(world));
					}
				}
			}
		}
		open_action();
		if (ur) {
			ur->add_do_method(this, "add_child", vol, true);
			ur->add_do_method(vol, "set_owner", root);
			ur->add_do_reference(vol);
			ur->add_undo_method(this, "remove_child", vol);
		} else {
			add_child(vol, true);
			vol->set_owner(root);
		}
		summary.push_back("10 m circle area with an empty profile");
		new_volume = vol;
	}

	if (opened && ur) ur->commit_action();
	// B1: select the new volume so its handles show. Deferred: the editor selects the freshly added node itself first.
	if (new_volume) callable_mp(this, &TerrainScatter::select_in_editor).call_deferred((uint64_t)new_volume->get_instance_id());
	if (summary.is_empty()) {
		if (p_force) UtilityFunctions::print("TerrainScatter: nothing to reset.");
		return;
	}
	UtilityFunctions::print("TerrainScatter: ", title, ": ", String(", ").join(summary), ". Ctrl+Z undoes it.");
}

TerrainScatter::~TerrainScatter() {
	wait_for_batch();
	finish_ground_job();
	stream_clear(); // S1
	Callable cb = callable_mp(this, &TerrainScatter::on_settings_changed);
	for (Ref<Resource> &r : watched) {
		if (r.is_valid() && r->is_connected("changed", cb)) r->disconnect("changed", cb);
	}
}

void TerrainScatter::wait_for_batch() {
	if (batch && batch->group_id >= 0 && !batch->jobs_done) {
		WorkerThreadPool::get_singleton()->wait_for_group_task_completion(batch->group_id);
		batch->jobs_done = true;
	}
}

// ------------------------------------------------------------------ volumes
std::vector<TerrainArea *> TerrainScatter::find_volumes() const {
	std::vector<TerrainArea *> out;
	for (TerrainArea *v : find_shapes())
		if (!v->is_path()) out.push_back(v);
	return out;
}

std::vector<TerrainPath *> TerrainScatter::find_paths() const {
	std::vector<TerrainPath *> out;
	for (TerrainArea *v : find_shapes())
		if (TerrainPath *p = Object::cast_to<TerrainPath>(v)) out.push_back(p);
	return out;
}

std::vector<TerrainArea *> TerrainScatter::find_shapes() const {
	std::vector<TerrainArea *> out;
	TypedArray<Node> nodes = find_children("*", "TerrainArea", true, false);
	for (int i = 0; i < nodes.size(); i++) {
		Object *o = nodes[i];
		TerrainArea *v = Object::cast_to<TerrainArea>(o);
		if (v && (!v->is_inside_tree() || v->get_scatter() == this)) out.push_back(v); // D7: a child bound to another node via scatter_node is not ours
	}
	// A3: volumes anywhere else in the scene count too, if this node is the one that uses them
	// (nearest TerrainScatter ancestor, or the first TerrainScatter in the scene for a volume with no such ancestor).
	if (is_inside_tree() && get_tree()) {
		TypedArray<Node> grouped = get_tree()->get_nodes_in_group(sc_groups::volumes);
		for (int i = 0; i < grouped.size(); i++) {
			Object *o = grouped[i];
			TerrainArea *v = Object::cast_to<TerrainArea>(o);
			if (!v || !v->is_inside_tree() || v->get_scatter() != this) continue;
			if (std::find(out.begin(), out.end(), v) == out.end()) out.push_back(v);
		}
	}
	return out;
}

// ------------------------------------------------------------------ D7: stack of TerrainScatter nodes
std::vector<TerrainScatter *> TerrainScatter::get_stack() const {
	std::vector<TerrainScatter *> out;
	Object *terrain = get_terrain();
	if (!is_inside_tree() || !get_tree() || !terrain) return out;
	TypedArray<Node> nodes = get_tree()->get_nodes_in_group(sc_groups::nodes); // tree order
	for (int i = 0; i < nodes.size(); i++) {
		TerrainScatter *ts = Object::cast_to<TerrainScatter>((Object *)nodes[i]);
		if (ts && ts->is_inside_tree() && ts->get_terrain() == terrain) out.push_back(ts);
	}
	return out;
}

int TerrainScatter::get_stack_index() const {
	const std::vector<TerrainScatter *> st = get_stack();
	for (size_t i = 0; i < st.size(); i++) {
		if (st[i] == this) return (int)i;
	}
	return -1;
}

std::vector<int> TerrainScatter::raw_owned_ids() const {
	std::vector<int> ids;
	collect_owned_ids(profile, ids);
	if (is_inside_tree()) {
		for (TerrainArea *v : find_shapes()) collect_owned_ids(v->get_profile(), ids); // 1.1: paths have profiles too
	}
	return ids;
}

std::vector<TerrainScatter *> TerrainScatter::nodes_on_terrain(Object *p_terrain, const TerrainScatter *p_exclude) {
	std::vector<TerrainScatter *> out;
	SceneTree *tree = Object::cast_to<SceneTree>(Engine::get_singleton()->get_main_loop());
	if (!tree || !p_terrain) return out;
	TypedArray<Node> nodes = tree->get_nodes_in_group(sc_groups::nodes);
	for (int i = 0; i < nodes.size(); i++) {
		TerrainScatter *ts = Object::cast_to<TerrainScatter>((Object *)nodes[i]);
		if (ts && ts != p_exclude && ts->is_inside_tree() && ts->get_terrain() == p_terrain) out.push_back(ts);
	}
	return out;
}

std::vector<TerrainScatter *> TerrainScatter::partners_using(int p_mesh_id) const {
	std::vector<TerrainScatter *> out;
	for (TerrainScatter *ts : nodes_on_terrain(get_terrain(), this)) {
		const std::vector<int> ids = ts->raw_owned_ids();
		if (std::find(ids.begin(), ids.end(), p_mesh_id) != ids.end()) out.push_back(ts);
	}
	return out;
}

std::set<int> TerrainScatter::owned_mesh_ids() const {
	const std::vector<int> ids = raw_owned_ids();
	return std::set<int>(ids.begin(), ids.end());
}

void TerrainScatter::add_partner_scenes(Snapshot &r_snap) {
	const std::set<int> mine(r_snap.mesh_ids.begin(), r_snap.mesh_ids.end()); // owned + ids being cleared
	for (TerrainScatter *p : nodes_on_terrain(get_terrain(), this)) {
		std::set<int> shared;
		for (int id : p->raw_owned_ids()) {
			if (mine.count(id)) shared.insert(id);
		}
		if (shared.empty()) continue;
		// the partner's own code builds its scenes, so its part of a shared cell is exactly what it would write itself
		p->quiet_build = true;
		std::shared_ptr<Snapshot> ps = p->build_snapshot(false); // quiet: no partners of its own (no recursion)
		p->quiet_build = false;
		if (ps) {
			for (std::unique_ptr<VolumeScene> &pvs : ps->volumes) {
				bool any = false;
				for (size_t k = 0; k < pvs->scene.layers.size(); k++) {
					bool uses = false;
					for (int id : pvs->layer_mesh_ids[k]) uses = uses || shared.count(id) > 0;
					if (!uses) pvs->scene.layers[k].emit = false; // still placed (others may avoid it), never merged
					else any = any || pvs->scene.layers[k].emit;
				}
				if (!any) continue;
				pvs->scene.terrain = &r_snap.terrain; // the partner snapshot has no terrain view of its own
				r_snap.partners.push_back(std::move(pvs));
			}
		}
		for (int id : shared) {
			r_snap.shared_ids.insert(id);
			r_snap.partner_nodes[id].push_back(p->get_instance_id());
		}
	}
}

static void profiles_of(const TerrainScatter *p_ts, std::vector<Ref<ScatterProfile>> &r_out) {
	if (p_ts->get_profile().is_valid()) r_out.push_back(p_ts->get_profile());
	TypedArray<Node> vols = p_ts->find_children("*", "TerrainArea", true, false);
	for (int i = 0; i < vols.size(); i++) {
		TerrainArea *v = Object::cast_to<TerrainArea>((Object *)vols[i]);
		if (v && v->get_profile().is_valid()) r_out.push_back(v->get_profile());
	}
}

bool TerrainScatter::is_on_path(const Vector3 &p_pos) const {
	for (TerrainPath *pth : find_paths()) {
		if (!pth->get_enabled()) continue;
		PackedVector3Array l, r;
		pth->get_draped_edges(2.f, l, r);
		for (int i = 0; i < l.size() && i < r.size(); i++) {
			const Vector2 a(l[i].x, l[i].z), b(r[i].x, r[i].z);
			if (Vector2(p_pos.x, p_pos.z).distance_to((a + b) * 0.5f) <= std::max(1.f, 0.5f * (float)a.distance_to(b))) return true;
		}
	}
	return false;
}

bool TerrainScatter::uses_profile(const ScatterProfile *p_profile) const {
	if (profile.ptr() == p_profile) return true;
	for (TerrainArea *v : find_shapes())
		if (v->get_profile().ptr() == p_profile) return true;
	return false;
}

PackedStringArray TerrainScatter::get_layer_choices(bool p_other_nodes) const {
	PackedStringArray out;
	auto add_node = [&](const TerrainScatter *p_ts, const String &p_prefix) {
		std::vector<Ref<ScatterProfile>> profs;
		if (p_ts->profile.is_valid()) profs.push_back(p_ts->profile);
		for (TerrainArea *v : p_ts->find_shapes())
			if ((v->is_scatter() || Object::cast_to<TerrainPath>(v)) && v->get_profile().is_valid()) profs.push_back(v->get_profile()); // 1.1
		for (const Ref<ScatterProfile> &p : profs) {
			std::vector<Ref<ScatterLayer>> ls;
			const Array a = p->get_layers();
			for (int i = 0; i < a.size(); i++) {
				Ref<ScatterLayer> l = a[i];
				if (l.is_valid() && !l->get_layer_name().is_empty()) ls.push_back(l);
			}
			std::stable_sort(ls.begin(), ls.end(), [](const Ref<ScatterLayer> &x, const Ref<ScatterLayer> &y) { return x->get_priority() > y->get_priority(); });
			for (const Ref<ScatterLayer> &l : ls) {
				const String n = p_prefix + l->get_layer_name();
				if (!out.has(n)) out.push_back(n);
			}
		}
	};
	add_node(this, String());
	if (p_other_nodes) {
		for (TerrainScatter *ts : nodes_on_terrain(get_terrain(), this)) add_node(ts, String(ts->get_name()) + "/");
	}
	return out;
}

PackedStringArray TerrainScatter::get_upstream_layer_names() const {
	PackedStringArray out;
	for (TerrainScatter *ts : get_stack()) {
		if (ts == this) break;
		std::vector<Ref<ScatterProfile>> profs;
		profiles_of(ts, profs);
		for (const Ref<ScatterProfile> &p : profs) {
			Array ls = p->get_layers();
			for (int i = 0; i < ls.size(); i++) {
				Ref<ScatterLayer> l = ls[i];
				if (l.is_null() || !l->get_enabled() || l->get_layer_name().is_empty()) continue;
				const String q = String(ts->get_name()) + "/" + l->get_layer_name();
				if (!out.has(q)) out.push_back(q);
			}
		}
	}
	return out;
}

bool TerrainScatter::references_node(const TerrainScatter *p_node) const {
	if (!p_node) return false;
	const String prefix = String(p_node->get_name()) + "/";
	std::vector<Ref<ScatterProfile>> profs;
	profiles_of(this, profs);
	for (const Ref<ScatterProfile> &p : profs) {
		Array ls = p->get_layers();
		for (int i = 0; i < ls.size(); i++) {
			Ref<ScatterLayer> l = ls[i];
			if (l.is_null()) continue;
			for (const Ref<ScatterRule> &r : l->get_rules())
				if (r->get_layer_name().begins_with(prefix)) return true;
		}
	}
	return false;
}

void TerrainScatter::mark_cells_dirty(const std::set<std::pair<int, int>> &p_cells, const char *p_reason) {
	if (p_cells.empty()) return;
	const size_t before = dirty.size();
	dirty.insert(p_cells.begin(), p_cells.end());
	if (before == 0) dirty_timer = SETTINGS_THROTTLE_SEC;
	else dirty_timer = std::min(dirty_timer, SETTINGS_THROTTLE_SEC);
	if (debug_log) UtilityFunctions::print("TerrainScatter '", get_name(), "': ", p_reason, ", ", (int64_t)(dirty.size() - before), " cell(s) marked dirty.");
}

void TerrainScatter::cascade_dirty(const std::set<std::pair<int, int>> &p_cells) {
	if (p_cells.empty()) return;
	bool after = false;
	std::set<std::pair<int, int>> ring; // a moved rock changes what grass may do in the neighbouring cells too
	for (TerrainScatter *ts : get_stack()) {
		if (ts == this) {
			after = true;
			continue;
		}
		if (!after || !ts->references_node(this)) continue;
		if (ring.empty()) {
			for (const auto &c : p_cells)
				for (int dz = -1; dz <= 1; dz++)
					for (int dx = -1; dx <= 1; dx++) ring.insert({ c.first + dx, c.second + dz });
		}
		ts->mark_cells_dirty(ring, (String("earlier TerrainScatter '") + String(get_name()) + "' changed").utf8().get_data());
	}
}

void TerrainScatter::add_upstream_layers(const std::vector<Ref<ScatterLayer>> &p_layers, VolumeScene &r_vs, std::map<std::string, std::vector<int>> &r_names) {
	// which layers of which earlier nodes do the rules point at?
	const std::vector<TerrainScatter *> stack = get_stack();
	std::map<TerrainScatter *, std::set<std::string>> wanted;
	for (const Ref<ScatterLayer> &l : p_layers) {
		for (const Ref<ScatterRule> &r : l->get_rules()) { // D2 / D9: avoid and attract rules alike
			const String q = r->get_layer_name();
			const int slash = q.rfind("/");
			if (slash <= 0) continue;
			const String node_name = q.substr(0, slash), layer_name = q.substr(slash + 1);
			for (TerrainScatter *ts : stack) {
				if (ts == this) break; // only earlier nodes
				if (String(ts->get_name()) == node_name) {
					wanted[ts].insert(std::string(layer_name.utf8().get_data()));
					break;
				}
			}
		}
	}
	// rebuild those nodes' scenes (their own code, so placement matches exactly) and copy them in as obstacle-only layers
	for (auto &kv : wanted) {
		TerrainScatter *up = kv.first;
		up->quiet_build = true;
		std::shared_ptr<Snapshot> us = up->build_snapshot(false);
		up->quiet_build = false;
		if (!us) continue;
		const std::string node_name(String(up->get_name()).utf8().get_data());
		for (const std::unique_ptr<VolumeScene> &uvs : us->volumes) {
			bool any = false;
			for (const sc::LayerParams &L : uvs->scene.layers) any = any || (L.emit && kv.second.count(L.name));
			if (!any) continue;
			const int base = (int)r_vs.scene.layers.size();
			for (size_t k = 0; k < uvs->scene.layers.size(); k++) {
				sc::LayerParams c = uvs->scene.layers[k]; // the whole scene comes along: its own avoid rules shape it
				const bool was_own = c.emit;
				c.emit = false;
				if (!c.has_own_masks) {
					c.has_own_masks = true;
					c.own_region = uvs->scene.region;
					c.own_holes = uvs->scene.holes;
				}
				for (sc::AvoidRule &a : c.avoid) a.layer += base;
				for (sc::AttractRule &a : c.attract) a.layer += base;
				if (was_own && kv.second.count(c.name)) r_names[node_name + "/" + c.name].push_back(base + (int)k);
				r_vs.scene.layers.push_back(std::move(c));
				r_vs.layer_mesh_ids.push_back({});
			}
		}
	}
}

void TerrainScatter::ensure_uid() {
	if (!Engine::get_singleton()->is_editor_hint()) return; // the id is stored with the scene; a game only reads it
	bool clash = false;
	if (!scatter_uid.is_empty() && is_inside_tree() && get_tree()) {
		// Ctrl+D copies the id. The copy comes later in the tree, so the later node gets a new one.
		TypedArray<Node> nodes = get_tree()->get_nodes_in_group(sc_groups::nodes);
		for (int i = 0; i < nodes.size(); i++) {
			TerrainScatter *ts = Object::cast_to<TerrainScatter>((Object *)nodes[i]);
			if (ts == this) break;
			if (ts && ts->scatter_uid == scatter_uid) clash = true;
		}
	}
	if (!scatter_uid.is_empty() && !clash) return;
	const uint64_t a = Time::get_singleton()->get_ticks_usec() ^ ((uint64_t)UtilityFunctions::randi() << 20) ^ (uint64_t)get_instance_id();
	scatter_uid = String::num_uint64(sc::splitmix64(a), 16).lpad(16, "0");
	forget_data_paths();
}

// The scene file this node is stored in (the scene that owns it; "" while that scene was never saved).
String TerrainScatter::own_scene_path() const {
	const Node *o = get_owner();
	if (!o && is_inside_tree() && get_tree()) o = get_tree()->get_edited_scene_root();
	return o ? o->get_scene_file_path() : String();
}

void TerrainScatter::check_scene_copy(bool p_after_save) {
	if (!Engine::get_singleton()->is_editor_hint() || !is_inside_tree() || is_read_only()) return;
	const String cur = own_scene_path();
	if (cur.is_empty()) return;
	if (saved_scene.is_empty() || saved_scene == cur) {
		saved_scene = cur; // (an older scene: known from now on)
		return;
	}
	// another name: a copy only if the other file is still there and still has this node's id (else it was moved or renamed)
	bool copy = FileAccess::file_exists(saved_scene) && !scatter_uid.is_empty();
	if (copy && saved_scene.get_extension() == "tscn") copy = FileAccess::get_file_as_string(saved_scene).contains(String("scatter_uid = \"") + scatter_uid + "\"");
	if (!copy) {
		saved_scene = cur;
		return;
	}
	become_copy(saved_scene);
	saved_scene = cur;
	EditorInterface *ei = EditorInterface::get_singleton();
	if (p_after_save && ei && ei->get_edited_scene_root() == get_owner()) ei->call_deferred("save_scene"); // keep the new ids
	else if (ei) ei->call_deferred("mark_scene_as_unsaved");
}

// New ids for this node and the areas and paths saved in the same scene, each with a copy of its data files, so the
// original scene and this copy no longer share them. Path meshes are copied by their next save (write_mesh_file).
void TerrainScatter::become_copy(const String &p_original) {
	flush_data_files(); // what is in memory goes to the files being copied (this runs as the scene is saved)
	auto new_id = [&](uint64_t p_salt) {
		const uint64_t a = Time::get_singleton()->get_ticks_usec() ^ ((uint64_t)UtilityFunctions::randi() << 20) ^ (uint64_t)get_instance_id() ^ (p_salt << 7);
		return String::num_uint64(sc::splitmix64(a), 16).lpad(16, "0");
	};
	int copied = 0;
	auto copy_file = [&](const String &p_from, const String &p_to) {
		if (p_from.is_empty() || p_to.is_empty() || p_from == p_to || !FileAccess::file_exists(p_from)) return;
		DirAccess::make_dir_recursive_absolute(p_to.get_base_dir());
		if (DirAccess::copy_absolute(p_from, p_to) == OK) copied++;
		else UtilityFunctions::push_warning(String("TerrainScatter: could not copy '") + p_from + "' to '" + p_to + "'.");
	};
	const String rec = get_record_path(), dl = get_delta_path(), pt = get_paint_path(), cl = get_color_path(), ru = get_rules_path();
	scatter_uid = new_id(1);
	forget_data_paths();
	copy_file(rec, get_record_path());
	copy_file(dl, get_delta_path());
	copy_file(pt, get_paint_path());
	copy_file(ru, get_rules_path());
	copy_file(cl, get_color_path());
	int areas = 0;
	for (TerrainArea *v : find_shapes()) { // areas and paths
		if (v->get_area_uid().is_empty() || v->get_owner() != get_owner()) continue; // (in another scene file: not copied)
		const String from = get_strokes_path(v->get_area_uid());
		v->set_area_uid(new_id(2 + (uint64_t)areas++));
		copy_file(from, get_strokes_path(v->get_area_uid()));
	}
	UtilityFunctions::print(String("TerrainScatter '") + String(get_name()) + "': this scene is a copy of " + p_original + ", so it got its own data ids (" +
			String::num_int64(areas) + " area(s) and path(s)) and copies of " + String::num_int64(copied) +
			" data file(s); the two scenes no longer share them. If both use the same Terrain3D data directory they still share the terrain itself.");
}

// Yellow warning icon in the scene tree (hover for the text). Needs no editor plugin.
PackedStringArray TerrainScatter::_get_configuration_warnings() const {
	PackedStringArray w;
	if (!is_inside_tree()) return w;
	if (!get_terrain()) w.push_back("terrain_path must point to a Terrain3D node.");
	// Same warning as Terrain3D's: the fallback folder works, but this node's files are easy to lose track of there.
	if (data_directory.is_empty()) {
		w.push_back(String("No data directory specified. This node's data files go to ") + get_data_dir() +
				" for now. Select a directory in data_directory (e.g. res://scatter_data/main) then save the scene.");
	}
	std::vector<TerrainArea *> vols = find_volumes();
	int positive = 0;
	int sculpts = 0; // E1
	if (is_read_only()) w.push_back(String("Saved with a newer version of Terrain3D Scatter (this is ") + t3ds_version() + "). Nothing is scattered, cleared or written until you update the plugin, so the newer data isn't damaged.");
	int without_profile = 0; // Phase 4 A1
	for (TerrainArea *v : vols) {
		if (v->is_sculpt()) sculpts++;
		if (v->get_enabled() && v->is_scatter()) {
			positive++;
			if (v->get_profile().is_null()) without_profile++;
		}
		if (v->get_enabled() && v->is_patch()) positive++; // its own layer: needs no profile here
	}
	if (vols.empty() && find_paths().empty()) {
		w.push_back("No TerrainArea found, so nothing is scattered. Add one as a child of this node.");
	} else if (positive == 0 && !vols.empty() && sculpts == 0) {
		w.push_back("Only hole, protect-terrain or disabled areas found, so there is nowhere to scatter. Add or enable a Scatter area.");
	}
	if (without_profile > 0) w.push_back(String::num_int64(without_profile) + " Scatter area(s) have no ScatterProfile, so they scatter nothing. Assign one in each area's profile slot.");
	const PackedStringArray isolated = get_isolated_layer_names();
	if (!isolated.is_empty()) {
		w.push_back(String("Isolate is on (") + String(", ").join(isolated) + "): only isolated layers are scattered, the other layers' instances are cleared until you turn Isolate off. Turn it off before saving the terrain.");
	}
	if (paused) w.push_back("pause_updates is on: edits are not re-scattered until you turn it off. Use scatter_all_now to scatter manually.");
	{ // texture overrides
		int enabled = 0, no_texture = 0;
		for (int i = 0; i < texture_overrides.size(); i++) {
			const ScatterTextureOverride *r = Object::cast_to<ScatterTextureOverride>((Object *)texture_overrides[i]);
			if (!r || !r->get_enabled()) continue;
			enabled++;
			if (r->get_texture() < 0 || r->get_texture() > 31) no_texture++;
		}
		if (enabled > 0 && !terrain_changes) w.push_back("texture_overrides need terrain_changes on (Terrain changes group): the overrides write into the terrain's control map like paint does.");
		if (no_texture > 0) w.push_back(String::num_int64(no_texture) + " texture override(s) have no texture picked, so they do nothing. Pick one in each override's texture grid.");
		if (live.unbaked && terrain_changes) w.push_back(String(live.bake_running ? "Texture overrides are being baked." : "Texture overrides changed and are not baked yet: the editor shows them live, but the terrain data, the game and layers' texture filters and override masks still have the last bake. Press Bake texture overrides (top of texture_overrides) when you're done."));
		// layers' texture override masks that name no enabled rule: an "Only here" mask then places nothing
		const PackedStringArray names = get_texture_override_names();
		PackedStringArray missing;
		auto scan = [&](const Ref<ScatterProfile> &p) {
			if (p.is_null()) return;
			const Array ls = p->get_layers();
			for (int i = 0; i < ls.size(); i++) {
				const ScatterLayer *l = Object::cast_to<ScatterLayer>((Object *)ls[i]);
				if (!l || !l->get_enabled()) continue;
				for (const Ref<ScatterTextureOverrideMask> &m : l->get_rule_masks()) {
					const String what = String("'") + l->get_layer_name() + "' (" + (m->get_override_name().is_empty() ? String("none picked") : m->get_override_name()) + ")";
					if (!names.has(m->get_override_name()) && !missing.has(what)) missing.push_back(what);
				}
			}
		};
		scan(profile);
		if (is_inside_tree())
			for (TerrainArea *v : find_shapes()) scan(v->get_profile());
		if (!missing.is_empty())
			w.push_back(String("Texture override masks of layer(s) ") + String(", ").join(missing) + " name no enabled texture override of this node with a texture: an \"Only here\" mask then places nothing, a \"Never here\" mask does nothing. Pick one in the mask's override_name.");
	}
	if ((!delta.empty() || !paint.empty() || !color.empty()) && get_delta_path().is_empty()) {
		w.push_back("This node changed the terrain, but the terrain data has no directory yet, so the record of those changes (needed to move or remove them later) cannot be saved. Save the terrain data to a directory.");
	}
	scatter_add_layer_warnings(w, profile.ptr()); // editor only
	return w;
}

PackedStringArray TerrainScatter::get_isolated_layer_names() const {
	PackedStringArray out;
	auto add = [&](const Ref<ScatterProfile> &p) {
		if (p.is_null() || !p->has_isolated()) return;
		Array ls = p->get_layers();
		for (int i = 0; i < ls.size(); i++) {
			Ref<ScatterLayer> l = ls[i];
			if (l.is_valid() && l->get_enabled() && l->get_isolate() && !out.has(l->get_layer_name())) out.push_back(l->get_layer_name());
		}
	};
	add(profile);
	if (is_inside_tree()) {
		for (TerrainArea *v : find_shapes()) add(v->get_profile());
	}
	return out;
}

void TerrainScatter::refresh_warnings() {
	if (!is_inside_tree()) return;
	String key = String("|").join(_get_configuration_warnings());
	if (key == last_warning_key) return;
	last_warning_key = key;
	update_configuration_warnings();
}

// Own warnings plus those of every volume in the scene (an orphan volume's warning depends on whether a TerrainScatter exists).
void TerrainScatter::refresh_all_warnings() {
	refresh_warnings();
	if (!is_inside_tree() || !get_tree()) return;
	TypedArray<Node> grouped = get_tree()->get_nodes_in_group(sc_groups::volumes);
	for (int i = 0; i < grouped.size(); i++) {
		Object *o = grouped[i];
		if (TerrainArea *v = Object::cast_to<TerrainArea>(o)) v->refresh_warnings();
	}
}

void TerrainScatter::connect_volumes() {
	bool added = false;
	for (TerrainArea *v : find_shapes()) {
		if (connected_volumes.insert(v->get_instance_id()).second) {
			v->connect("volume_changed", callable_mp(this, &TerrainScatter::on_volume_changed).bind(v));
			added = true;
		}
	}
	if (added) resync_watchers(); // a new volume may carry its own profile
}

// ------------------------------------------------------------------ A1: live settings updates
// Listens to `changed` on the node's profile, every layer, every avoid rule, and the same for each volume's
// own profile. Without this a parameter edit was only picked up when a terrain edit or volume move happened to fire.
void TerrainScatter::resync_watchers() {
	Callable cb = callable_mp(this, &TerrainScatter::on_settings_changed);
	for (Ref<Resource> &r : watched) {
		if (r.is_valid() && r->is_connected("changed", cb)) r->disconnect("changed", cb);
	}
	watched.clear();
	watched_ids.clear();

	auto add = [&](Resource *r) {
		if (!r) return;
		if (!watched_ids.insert(r->get_instance_id()).second) return; // already watched (shared resource)
		watched.push_back(Ref<Resource>(r));
		r->connect("changed", cb);
	};
	auto add_profile = [&](const Ref<ScatterProfile> &p) {
		if (p.is_null()) return;
		p->relink(); // B5a: owner links for the avoid dropdown, also covers layers a script appended in place
		p->owner_scatter_id = (int64_t)get_instance_id(); // D7: lets the dropdown list earlier nodes' layers
		add(p.ptr());
		Array ls = p->get_layers();
		for (int i = 0; i < ls.size(); i++) {
			Ref<ScatterLayer> l = ls[i];
			if (l.is_null()) continue;
			add(l.ptr());
			for (const Ref<ScatterRule> &r : l->get_rules()) add(r.ptr());
			for (const Ref<ScatterTextureOverrideMask> &m : l->get_rule_masks()) add(m.ptr());
		}
	};
	add_profile(profile);
	for (TerrainArea *v : find_shapes()) add_profile(v->get_profile()); // 1.1: paths have profiles too
}

// Any profile / layer / avoid-rule / whole-terrain change lands here. Layers or rules may have been added or
// removed, so the watch list is rebuilt first, then everything the volumes cover is queued again.
std::set<int> TerrainScatter::current_owned_ids() const {
	return owned_mesh_ids(); // D7: never the ids an earlier node owns
}

void TerrainScatter::track_owned_ids() {
	const std::set<int> now = current_owned_ids();
	if (owned_ids_known) {
		for (int id : last_owned_ids) {
			if (!now.count(id)) {
				extra_clear_ids.insert(id);
				if (debug_log) UtilityFunctions::print("TerrainScatter: mesh id ", id, " is no longer used by any layer; its scattered instances are cleared.");
			}
		}
	}
	last_owned_ids = now;
	owned_ids_known = true;
}

void TerrainScatter::on_settings_changed() {
	if (!is_inside_tree()) return; // property loading before the node enters the tree
	stream_kick = 0.f; // S1: show the change in the stream without waiting for the whole re-scatter
	// First, whatever the change: a rule or layer just added (to a streamed layer too) must be listened to, or editing
	// it later changes nothing until the scene is reopened.
	resync_watchers();
	if (!is_read_only()) data_version = wanted_data_version(); // a texture override mask added or removed
	refresh_warnings();
	const SettingsScope scope = settings_change_scope();
	if (scope == SettingsScope::STREAM_ONLY) { // S2: only streamed layers (and streamed ones that follow them) changed
		if (debug_log) UtilityFunctions::print("TerrainScatter: only streamed layers changed; the stored layers are left as they are.");
		return;
	}
	if (!auto_update || !get_data(get_terrain())) { // nothing re-scatters, so nothing could be cleared yet
		settings_known = false; // the next change that does re-scatter catches up on this one
		return;
	}
	track_owned_ids();
	if (scope == SettingsScope::ALL) mark_dirty_all("settings changed");
	else if (scope == SettingsScope::PROFILES) mark_profiles_dirty();
	else if (debug_log) UtilityFunctions::print("TerrainScatter: no setting that places anything changed; nothing is re-scattered.");
}

// A layer only places things in the areas and along the paths that use its profile (rules point at layers of the same
// profile, or at earlier nodes: cascade_dirty), so only those are redone, as far as their mounds and paint reach.
void TerrainScatter::mark_profiles_dirty() {
	std::set<std::pair<int, int>> cells;
	for (TerrainArea *v : find_shapes()) {
		if (!v->is_scatter() && !v->is_patch() && !v->is_path()) continue;
		const Ref<ScatterProfile> p = v->get_profile().is_valid() ? v->get_profile() : profile;
		if (p.is_null() || !settings_changed.count(p->get_instance_id())) continue;
		for (const AABB &b : { v->get_bounds(), v->get_baked_bounds() }) {
			if (b.size == Vector3()) continue;
			const std::set<std::pair<int, int>> c = cells_of(b.grow(ground_reach));
			cells.insert(c.begin(), c.end());
		}
		v->set_baked_bounds(v->get_bounds());
	}
	if (!rules_active())
		for (const auto &kv : paint.rule_cells) cells.insert(kv.first); // (as mark_dirty_all)
	note_change();
	mark_cells_dirty(cells, "settings changed");
}

// ------------------------------------------------------------------ B3: pause and low-density preview
// A "drag" is detected from the rhythm of changes: settings and volume edits that keep arriving less than 0.35 s apart.
// While that lasts, the cells that get flushed are generated at `preview_density`. When changes stop for
// `preview_settle_seconds`, every previewed cell is queued again at full density. A single edit is never previewed.
void TerrainScatter::note_change() {
	const uint64_t now = Time::get_singleton()->get_ticks_usec();
	if (now - last_change_usec < DRAG_WINDOW_USEC) change_streak++;
	else change_streak = 1;
	last_change_usec = now;
}

void TerrainScatter::enter_preview() {
	use_preview = true;
	for (const Vector2i &c : pending) preview_cells.insert({ c.x, c.y }); // already queued cells will now be generated at preview density
}

void TerrainScatter::leave_preview() {
	use_preview = false;
	change_streak = 0;
	if (preview_cells.empty()) return;
	begin_run_if_idle(pending.empty() && !batch, run_start_usec, run_instances);
	restarted_cells += drop_stale_batch_cells(preview_cells); // A1.5: a running preview batch is redone at full density anyway
	for (const auto &c : preview_cells) queue_cell(c.first, c.second);
	if (debug_log) UtilityFunctions::print("TerrainScatter: settled, re-scattering ", (int64_t)preview_cells.size(), " preview cell(s) at full density.");
	preview_cells.clear();
}

int TerrainScatter::add_needed_regions() {
	if (refuse_writes()) return 0;
	// While an area is dragged, every step would add the regions under it (and the terrain would grow along the whole
	// path of the drag): wait until it stops.
	const uint64_t now = Time::get_singleton()->get_ticks_usec();
	const bool dragging = change_streak >= DRAG_MIN_STREAK && (now - last_change_usec) < DRAG_WINDOW_USEC;
	int added = 0;
	bool wanted = false;
	for (TerrainArea *v : find_shapes()) { // every mode and paths: scatter, holes, patches and roads need ground too
		if (!v->get_enabled() || !v->get_add_regions()) continue;
		wanted = true;
		if (!dragging) added += sculpt_add_regions_for(v);
	}
	regions_after_drag = wanted && dragging;
	if (added > 0) {
		Object *data = get_data(get_terrain());
		if (data) data->call("update_maps", 3 /* TYPE_MAX */, true, false);
		if (debug_log) UtilityFunctions::print("TerrainScatter '", get_name(), "': added ", added, " region(s) under areas with add_regions.");
	}
	return added;
}

void TerrainScatter::set_pause_updates(bool v) {
	if (v == paused) return;
	paused = v;
	if (!paused) {
		change_streak = 0; // resuming is not a drag: flush everything that piled up at full density
		if (!dirty.empty() || !rule_dirty.empty()) dirty_timer = 0.f;
	}
	if (debug_log) UtilityFunctions::print("TerrainScatter: updates ", paused ? "paused" : "resumed", ", ", (int64_t)dirty.size(), " dirty cell(s) held.");
	refresh_warnings();
}

// Marks every cell under every volume (current and last-baked footprint, +-1 cell) dirty. Terrain edits keep
// marking only their own cells (on_maps_edited). The dirty set is flushed by _process after a short throttle.
// Cells already queued or in the batch that is currently running are not lost: queue_cell() dedupes pending
// cells, and each new batch builds a fresh snapshot, so it always sees the newest settings.
void TerrainScatter::mark_dirty_all(const char *p_reason) {
	Object *terrain = get_terrain();
	Object *data = get_data(terrain);
	if (!terrain || !data) return;
	const float cs = T3D_CELL * (float)(double)terrain->call("get_vertex_spacing");
	const size_t before = dirty.size();
	note_change();

	auto add_aabb = [&](const AABB &a) {
		if (a.size == Vector3()) return;
		int x0 = (int)Math::floor(a.position.x / cs) - 1, x1 = (int)Math::floor((a.position.x + a.size.x) / cs) + 1;
		int z0 = (int)Math::floor(a.position.z / cs) - 1, z1 = (int)Math::floor((a.position.z + a.size.z) / cs) + 1;
		if ((int64_t)(x1 - x0 + 1) * (z1 - z0 + 1) > 4000000) return;
		for (int cz = z0; cz <= z1; cz++)
			for (int cx = x0; cx <= x1; cx++) dirty.insert({ cx, cz });
	};

	bool has_positive = false;
	std::vector<TerrainArea *> vols = find_shapes();
	for (TerrainArea *v : vols) {
		if (v->get_enabled() && v->is_scatter()) has_positive = true;
		add_aabb(v->get_bounds());
		add_aabb(v->get_baked_bounds());
		v->set_baked_bounds(v->get_bounds());
	}
	for (const auto &kv : terrain_delta().cells) dirty.insert(kv.first); // F1: a change outside today's volumes is taken back
	for (const auto &kv : terrain_paint().cells) dirty.insert(kv.first); // D2: the same for paint
	for (const auto &kv : terrain_color().cells) dirty.insert(kv.first); // E1
	// texture overrides are redone when they change (mark_rules_dirty), not on every layer change; switched off (terrain
	// changes off, no rule left) they are taken back here
	if (!rules_active())
		for (const auto &kv : paint.rule_cells) dirty.insert(kv.first);
	(void)has_positive;

	if (before == 0) dirty_timer = SETTINGS_THROTTLE_SEC;
	else dirty_timer = std::min(dirty_timer, SETTINGS_THROTTLE_SEC); // throttle, not debounce: a dragged slider keeps updating
	if (debug_log) {
		UtilityFunctions::print("TerrainScatter: ", p_reason, ": ", (int64_t)vols.size(), " volume(s), ", (int64_t)(dirty.size() - before), " cell(s) newly marked dirty, ", (int64_t)dirty.size(), " dirty in total.");
	}
}

// Terrain3D applies queued instance updates before the next draw, and the editor may only redraw when
// something moves. Forces one redraw of all viewports after a run finishes (editor only).
void TerrainScatter::request_viewport_redraw() {
	if (!redraw_after_scatter || !Engine::get_singleton()->is_editor_hint()) return;
	RenderingServer *rs = RenderingServer::get_singleton();
	if (rs) rs->force_draw(true, 0.0);
}

// A4: remembers what every volume covers and which mesh ids it owns (by instance id, runtime only).
// - A volume that disappears (deleted in the editor) gets its footprint cleared, including its own-profile mesh ids.
// - A volume that appears (added, or brought back by undo) is scattered.
// Editor only: at runtime nothing is cleared or scattered because a node came or went.
void TerrainScatter::track_volumes() {
	const bool editor = Engine::get_singleton()->is_editor_hint();
	Object *terrain = get_terrain();
	std::vector<TerrainArea *> vols = find_shapes();
	std::set<uint64_t> alive;
	bool appeared = false, appeared_other = false;
	std::vector<TerrainArea *> appeared_here;
	for (TerrainArea *v : vols) {
		const uint64_t id = v->get_instance_id();
		alive.insert(id);
		VolumeRecord rec;
		AABB nb = v->get_bounds(), ob = v->get_baked_bounds();
		rec.bounds = (ob.size == Vector3()) ? nb : ((nb.size == Vector3()) ? ob : nb.merge(ob));
		if (v->is_scatter()) collect_owned_ids(v->get_profile().is_valid() ? v->get_profile() : profile, rec.mesh_ids);
		else if (v->is_patch()) collect_owned_ids(v->get_profile(), rec.mesh_ids);
		else if (Object::cast_to<TerrainPath>(v)) collect_owned_ids(v->get_profile(), rec.mesh_ids); // 1.1
		rec.mode = v->get_mode();
		if (removed_shape_ids.erase(id)) mark_removed_cells(cells_of(rec.bounds.grow(ground_reach)), "a removed area came back"); // N1 (undo)
		const auto old = volume_records.find(id);
		TerrainPath *pth = Object::cast_to<TerrainPath>(v);
		// (kept until on_volume_changed has redone it; a scene saved without auto_update may hold a change still waiting)
		rec.ground = pth && (pth->changes_ground() || (old != volume_records.end() ? old->second.ground : !auto_update));
		if (old == volume_records.end() && volumes_initialized) {
			appeared = true;
			// a path that only brings its own ground or meshes is redone where it is; one with a profile or layer rules can
			// change layers elsewhere
			if (pth && pth->get_profile().is_null() && pth->get_layer_rules().is_empty()) appeared_here.push_back(pth);
			else if (v->is_lake()) appeared_here.push_back(v);
			else appeared_other = true;
			if (v->is_protect() && editor && auto_update) dirty_other_nodes(cells_of(rec.bounds), "a protect-terrain area was added"); // D5
		}
		volume_records[id] = rec;
	}

	reconcile_ground();
	reconcile_instances(); // N1
	bool removed = false;
	for (auto it = volume_records.begin(); it != volume_records.end();) {
		if (alive.count(it->first)) {
			++it;
			continue;
		}
		if (editor && terrain && it->second.bounds.size != Vector3()) { // N1: whatever auto_update says
			const float cs = T3D_CELL * (float)(double)terrain->call("get_vertex_spacing");
			const AABB &a = it->second.bounds;
			int x0 = (int)Math::floor(a.position.x / cs) - 1, x1 = (int)Math::floor((a.position.x + a.size.x) / cs) + 1;
			int z0 = (int)Math::floor(a.position.z / cs) - 1, z1 = (int)Math::floor((a.position.z + a.size.z) / cs) + 1;
			if ((int64_t)(x1 - x0 + 1) * (z1 - z0 + 1) <= 4000000) {
				std::set<std::pair<int, int>> gone;
				for (int cz = z0; cz <= z1; cz++)
					for (int cx = x0; cx <= x1; cx++) gone.insert({ cx, cz });
				mark_removed_cells(gone, "a volume was removed");
				for (int mid : it->second.mesh_ids) extra_clear_ids.insert(mid);
				if (it->second.mode == 2) dirty_other_nodes(cells_of(a), "a protect-terrain area was removed"); // D5
				removed = true;
			}
		}
		it = volume_records.erase(it);
	}
	if (removed) {
		dirty_timer = std::min(dirty_timer, SETTINGS_THROTTLE_SEC);
		if (debug_log) UtilityFunctions::print("TerrainScatter: volume removed, clearing its footprint (", (int64_t)dirty.size(), " dirty cells).");
	}
	if (appeared && editor && auto_update) {
		resync_watchers();
		if (appeared_other) mark_dirty_all("volume added");
		else
			for (TerrainArea *p : appeared_here) on_volume_changed(p);
	}
}

// What a path reaches besides its own cells: texture overrides near paths and, when it changes the ground, what looks at
// the ground or the plants around it. cells_of and on_volume_changed always redo one cell more than a rect covers.
float TerrainScatter::ground_change_reach(bool p_ground) {
	Object *terrain = get_terrain();
	if (!terrain) return 0.f;
	const float vs = (float)(double)terrain->call("get_vertex_spacing");
	float m = 0.f;
	if (rules_active()) {
		const sc::TextureRuleSet set = build_rule_set(terrain);
		if (p_ground) m = set.shape_reach() + 2.f * vs;
		for (const sc::TextureRule &r : set.rules)
			if (r.near_paths != 0) m = std::max(m, r.path_distance + std::max(0.f, r.path_falloff) + vs);
	}
	if (last_dirty_margin < 0.f && !build_snapshot(false)) last_dirty_margin = 0.f; // (a snapshot works it out)
	m = std::max(m, last_dirty_margin);
	return std::max(0.f, m - T3D_CELL * vs);
}

bool TerrainScatter::path_needs_run(TerrainPath *p_path, const AABB &p_area) {
	if (p_path->get_profile().is_valid() || p_path->get_add_regions() || !extra_clear_ids.empty()) return true;
	if (p_path->get_mesh_type() != 0 || p_path->get_surface_mesh().is_valid()) return true; // its road or water is rebuilt after a run
	for (const Array &a : { texture_overrides, baked_texture_overrides })
		for (int i = 0; i < a.size(); i++) {
			const ScatterTextureOverride *r = Object::cast_to<ScatterTextureOverride>((Object *)a[i]);
			if (r && r->get_near_paths() != 0) return true;
		}
	// plants of any node on this terrain within reach (a path's bounds include its clearance)
	for (TerrainScatter *ts : nodes_on_terrain(get_terrain(), nullptr)) {
		if (ts->last_dirty_margin < 0.f && !ts->build_snapshot(false)) ts->last_dirty_margin = 0.f;
		const AABB near = p_area.grow(std::max(0.f, ts->last_dirty_margin));
		const Vector2 a(near.position.x, near.position.z), b(near.position.x + near.size.x, near.position.z + near.size.z);
		for (TerrainArea *v : ts->find_shapes()) {
			const bool along = v->is_path() && v->get_profile().is_valid();
			if (!along && !v->is_scatter() && !v->is_patch()) continue;
			const AABB now = v->get_bounds(), was = v->get_baked_bounds();
			const AABB box = was.size == Vector3() ? now : now.size == Vector3() ? was : now.merge(was);
			if (box.size == Vector3() || box.position.x > b.x || box.position.x + box.size.x < a.x || box.position.z > b.y || box.position.z + box.size.z < a.y) continue;
			if (along || (was.size != Vector3() && !was.is_equal_approx(now))) return true; // moved since: its old place counts too
			const float m = v->get_bounds_margin(); // plants beyond the outline
			PackedVector2Array rect;
			rect.push_back(Vector2(a.x - m, a.y - m));
			rect.push_back(Vector2(b.x + m, a.y - m));
			rect.push_back(Vector2(b.x + m, b.y + m));
			rect.push_back(Vector2(a.x - m, b.y + m));
			if (!Geometry2D::get_singleton()->intersect_polygons(v->get_polygon_xz(), rect).is_empty()) return true;
		}
	}
	return false;
}

// The fences and walls that open where this path crosses them (ScatterPathMesh.at_crossings) are rebuilt once it stops
// changing. p_all: also this node's own, which a run would rebuild at its end anyway.
void TerrainScatter::queue_crossed_meshes(TerrainPath *p_path, const AABB &p_area, bool p_all) {
	if (!is_inside_tree() || !Engine::get_singleton()->is_editor_hint() || p_area.size == Vector3()) return;
	const TypedArray<Node> nodes = get_tree()->get_nodes_in_group(sc_groups::volumes);
	for (int i = 0; i < nodes.size(); i++) {
		TerrainPath *p = Object::cast_to<TerrainPath>((Object *)nodes[i]);
		if (!p || p == p_path || !p->opens_at_crossings()) continue;
		TerrainScatter *ts = p->get_scatter();
		if (!ts || (ts == this && !p_all) || ts->get_terrain() != get_terrain()) continue;
		const AABB b = p->get_bounds().grow(p->others_reach());
		if (b.position.x > p_area.position.x + p_area.size.x || b.position.x + b.size.x < p_area.position.x || b.position.z > p_area.position.z + p_area.size.z || b.position.z + b.size.z < p_area.position.z) continue;
		ts->mesh_paths.insert(p->get_instance_id());
		ts->mesh_paths_timer = debounce_seconds;
	}
}

void TerrainScatter::on_volume_changed(Object *p_volume) {
	TerrainArea *v = Object::cast_to<TerrainArea>(p_volume);
	Object *terrain = get_terrain();
	if (!v || !terrain) return;
	TerrainPath *pth = Object::cast_to<TerrainPath>(v);
	TerrainPath::note_change(); // (what zones are made from)
	if (v->is_lake()) { // zones beside water
		const AABB now = v->get_bounds(), was = v->get_baked_bounds();
		queue_crossed_meshes(nullptr, was.size == Vector3() ? now : now.size == Vector3() ? was : now.merge(was), !auto_update || paused);
	}
	const auto rec = volume_records.find(v->get_instance_id());
	if (pth && rec != volume_records.end() && pth->changes_ground()) rec->second.ground = true;
	const bool live = pth && path_preview_while_dragging && Engine::get_singleton()->is_editor_hint();
	auto queue_meshes = [&]() { // no run follows: its meshes are rebuilt on their own
		if (live) {
			pth->queue_moving_path_meshes();
			return;
		}
		mesh_paths.insert(v->get_instance_id());
		mesh_paths_timer = debounce_seconds;
	};
	if (pth && pth->has_path_meshes() && (!auto_update || paused)) queue_meshes();
	if (pth) {
		const AABB now = pth->get_bounds(), was = pth->get_baked_bounds();
		queue_crossed_meshes(pth, was.size == Vector3() ? now : now.size == Vector3() ? was : now.merge(was), !auto_update || paused);
	}
	if (!auto_update) return;
	{
		// a volume got a profile we are not listening to yet: start listening and re-scatter everything it covers
		Ref<ScatterProfile> vp = v->get_profile();
		if (vp.is_valid() && watched_ids.find(vp->get_instance_id()) == watched_ids.end()) {
			on_settings_changed();
			if (settings_changed.count(vp->get_instance_id()) || !settings_known) return; // that redoes it
		}
	}
	// a path's layer rules: a layer that starts or stops growing only near / on paths changes everywhere
	const int rules = pth ? pth->take_rules_change() : 0;
	if (rules & 2) {
		mark_dirty_all("a path's layer rules changed which layers grow only near paths");
		if (rules & 4)
			for (TerrainScatter *ts : nodes_on_terrain(terrain, this)) ts->mark_dirty_all("a path's layer rules changed which layers grow only near paths");
	}
	const float cs = T3D_CELL * (float)(double)terrain->call("get_vertex_spacing");
	const bool was_empty = dirty.empty();
	AABB nb = v->get_bounds(), ob = v->get_baked_bounds();
	AABB all = nb;
	if (ob.size != Vector3()) all = (nb.size == Vector3()) ? ob : nb.merge(ob); // old footprint too, so leftovers get cleared
	// a path that leaves the terrain alone, now and when it was last redone, with no plants around: nothing to scatter
	const bool ground = !pth || rec == volume_records.end() || rec->second.ground;
	if (pth && !ground && rules == 0 && (all.size == Vector3() || !path_needs_run(pth, all))) {
		if (pth->has_path_meshes()) queue_meshes();
		queue_crossed_meshes(pth, all, true); // no run follows that would do the paths it crosses
		v->set_baked_bounds(nb);
		return;
	}
	stream_kick = 0.f; // S1
	note_change();
	if (all.size == Vector3()) return;
	if (pth) all = all.grow(ground_change_reach(ground));
	int x0 = (int)Math::floor(all.position.x / cs) - 1, x1 = (int)Math::floor((all.position.x + all.size.x) / cs) + 1;
	int z0 = (int)Math::floor(all.position.z / cs) - 1, z1 = (int)Math::floor((all.position.z + all.size.z) / cs) + 1;
	for (int cz = z0; cz <= z1; cz++)
		for (int cx = x0; cx <= x1; cx++) dirty.insert({ cx, cz });
	{
		// D5: a protect area (or one that just stopped being one) masks the terrain changes of every node
		auto rit = volume_records.find(v->get_instance_id());
		const bool was_protect = rit != volume_records.end() && rit->second.mode == 2;
		if (v->is_protect() || was_protect) dirty_other_nodes(cells_of(all), "a protect-terrain area changed");
		if (rit != volume_records.end()) rit->second.mode = v->get_mode();
	}
	if (ground) mark_dependents(all, v); // E1 (before the timer: marking shortens it, and a drag would start runs)
	// A path is redone about 6 times a second while it is dragged (less often when its own meshes are slow to build).
	// An area is not redone while it is moved or resized unless asked (area_preview_while_dragging): it is redone
	// once the changes stop for debounce_seconds, so the drag stays smooth. A paint area's run starts from a copy of the
	// whole terrain (heights, paint, every path carved again), about 330 ms on a 126-region terrain. With it on, a dragged
	// area keeps updating (throttled, at preview density with preview_while_dragging).
	if (live) {
		moving_paths.insert(v->get_instance_id());
		moving_usec = last_change_usec;
		const float wait = std::max(SETTINGS_THROTTLE_SEC, (float)moving_mesh_ms * 0.003f);
		dirty_timer = was_empty ? wait : std::min(dirty_timer, wait);
	} else if (!area_preview_while_dragging) dirty_timer = debounce_seconds;
	else if (preview_while_dragging) dirty_timer = was_empty ? SETTINGS_THROTTLE_SEC : std::min(dirty_timer, SETTINGS_THROTTLE_SEC);
	else dirty_timer = debounce_seconds;
	if ((rules & 4) && !(rules & 2)) dirty_other_nodes(cells_of(all), "a path's layer rules changed"); // rules for later nodes' layers
	v->set_baked_bounds(nb);
	if (pth && rec != volume_records.end()) rec->second.ground = pth->changes_ground();
}

// ------------------------------------------------------------------ snapshot
// The name's part of each layer's seed (ScatterLayer.name_seed): the hash of its name, taken once, so a rename doesn't
// move its instances. Taken now it is what the seed used before, so nothing moves. One exception keeps two layers from
// placing on top of each other: a copy of a layer (same name_seed and seed) that has been renamed gets its own, from its
// new name. Over all layers in list order, before Isolate hides any.
void TerrainScatter::freeze_name_seeds(const Array &p_layers) {
	std::vector<const ScatterLayer *> seen;
	for (int i = 0; i < p_layers.size(); i++) {
		Ref<ScatterLayer> l = p_layers[i];
		if (l.is_null()) continue;
		int64_t s = l->get_name_seed();
		if (s < 0) s = (int64_t)l->get_layer_name().hash();
		bool copy = false;
		for (const ScatterLayer *o : seen) copy = copy || (o->get_name_seed() == s && o->get_seed() == l->get_seed() && o->get_layer_name() != l->get_layer_name());
		if (copy) {
			s = (int64_t)l->get_layer_name().hash();
			bool taken = false;
			for (const ScatterLayer *o : seen) taken = taken || (o->get_name_seed() == s && o->get_seed() == l->get_seed());
			if (taken) s = (int64_t)(l->get_layer_name() + "#" + String::num_int64(i)).hash(); // renamed to an existing name
		}
		if (s != l->get_name_seed()) l->set_name_seed(s);
		seen.push_back(l.ptr());
	}
}

bool TerrainScatter::build_layers(Snapshot &snap, Object *assets, const Ref<ScatterProfile> &prof, VolumeScene &vs, TerrainArea *p_area) {
	struct Entry { Ref<ScatterLayer> layer; };
	std::vector<Entry> entries;
	Array layers = prof->get_layers();
	freeze_name_seeds(layers);
	for (int i = 0; i < layers.size(); i++) {
		Ref<ScatterLayer> l = layers[i];
		if (l.is_null() || !prof->layer_is_active(l.ptr())) continue; // B5b: in the editor, Isolate hides the other layers
		entries.push_back({ l });
	}
	std::stable_sort(entries.begin(), entries.end(), [](const Entry &a, const Entry &b) { return a.layer->get_priority() > b.layer->get_priority(); });

	std::map<std::string, int> name_to_index;
	std::vector<std::vector<int>> own_mesh_ids; // per kept layer
	std::vector<std::vector<float>> own_mesh_weights; // D8: per kept layer, empty = equal
	std::vector<Entry> kept;
	std::vector<float> kept_mesh_radius; // B5a: per kept layer, footprint taken from its meshes (-1 = not used / unknown)
	for (const Entry &e : entries) {
		const ScatterLayer &L = *e.layer.ptr();
		std::vector<int> ids;
		std::vector<float> weights; // D8: kept in step with ids (a skipped id drops its weight too)
		const PackedFloat32Array vw = L.variant_weights;
		float mesh_radius = -1.f;
		PackedInt32Array pid = L.mesh_ids;
		for (int k = 0; k < pid.size(); k++) {
			int id = pid[k];
			bool valid = true;
			float offset = 0.f;
			if (assets) {
				Ref<Resource> ma = assets->call("get_mesh_asset", id);
				if (ma.is_null()) valid = false;
				else {
					offset = (float)(double)ma->call("get_height_offset");
					if (L.footprint_from_mesh) mesh_radius = std::max(mesh_radius, mesh_footprint_radius(ma));
				}
			}
			if (!valid) {
				if (!quiet_build) UtilityFunctions::push_warning("TerrainScatter: layer '", L.layer_name, "' uses mesh id ", id, " which does not exist in Terrain3D assets. Skipped.");
				continue;
			}
			ids.push_back(id);
			if (!vw.is_empty()) weights.push_back(k < vw.size() ? vw[k] : 1.f);
			if (std::find(snap.mesh_ids.begin(), snap.mesh_ids.end(), id) == snap.mesh_ids.end()) {
				snap.mesh_ids.push_back(id);
				snap.mesh_height_offset.push_back(offset);
			}
		}
		if (ids.empty()) {
			if (!quiet_build) UtilityFunctions::push_warning("TerrainScatter: layer '", L.layer_name, "' has no valid mesh ids. Layer ignored.");
			continue;
		}
		if (L.footprint_from_mesh && mesh_radius <= 0.f && !quiet_build && footprint_warned.insert(std::string(L.layer_name.utf8().get_data())).second) {
			UtilityFunctions::push_warning("TerrainScatter: layer '", L.layer_name, "' has footprint_from_mesh on, but no size could be read from its mesh(es). Using footprint_radius (", L.footprint_radius, " m) instead.");
		}
		name_to_index[std::string(L.layer_name.utf8().get_data())] = (int)kept.size();
		kept.push_back(e);
		kept_mesh_radius.push_back(L.footprint_from_mesh && mesh_radius > 0.f ? mesh_radius : -1.f);
		own_mesh_ids.push_back(ids);
		own_mesh_weights.push_back(weights);
	}

	// D7: layers of earlier nodes that rules point at ("<node>/<layer>") come first, as obstacle-only layers, so this
	// node's own layers (and their indices) follow them.
	std::map<std::string, std::vector<int>> upstream_names;
	{
		std::vector<Ref<ScatterLayer>> refs;
		for (const Entry &e : kept) refs.push_back(e.layer);
		add_upstream_layers(refs, vs, upstream_names);
	}
	const int offset = (int)vs.scene.layers.size();
	for (const std::vector<int> &ids : own_mesh_ids) vs.layer_mesh_ids.push_back(ids);

	const int64_t gseed = prof->get_global_seed();
	for (size_t i = 0; i < kept.size(); i++) {
		const ScatterLayer &L = *kept[i].layer.ptr();
		sc::LayerParams p;
		p.name = std::string(L.layer_name.utf8().get_data());
		p.mesh_ids = own_mesh_ids[i];
		p.mesh_weights = own_mesh_weights[i];
		p.seed = sc::splitmix64((uint64_t)gseed * 0x9E3779B97F4A7C15ull ^ ((uint64_t)L.seed << 7) ^ ((uint64_t)L.get_name_seed() << 21));
		p.density = L.density * snap.density_scale; // B3: preview runs use a fraction of the density
		p.min_spacing = L.min_spacing;
		p.footprint = kept_mesh_radius[i] > 0.f ? kept_mesh_radius[i] : L.footprint_radius;
		p.scale_min = std::min(L.scale_min, L.scale_max);
		p.scale_max = std::max(L.scale_min, L.scale_max);
		p.y_scale_variation = L.y_scale_variation;
		p.yaw_random = L.yaw_random;
		p.tilt_max = Math::deg_to_rad(L.tilt_max_degrees);
		p.align_to_normal = L.align_to_normal;
		p.sink = L.sink_depth;
		p.sink_slope = std::max(0.f, L.sink_on_slopes);
		p.color_variation = L.color_variation;
		if (L.wind_enabled) { // W1: the instances carry their rows of the wind table; the wind itself is read from there
			const int area_slot = p_area ? p_area->wind_slot_for_scatter() : 0; // 0: the default wind
			const int layer_slot = kept[i].layer->wind_slot_for_scatter();
			if (area_slot >= 0 && layer_slot >= 0) {
				p.wind_on = true;
				p.wind_a = sc::pack_wind_slots(area_slot, layer_slot);
			} else
				UtilityFunctions::push_warning("Terrain3D Scatter: the wind table is full (", sc::WIND_AREA_SLOTS - 1, " areas, ",
						sc::WIND_LAYER_SLOTS, " layers with wind); layer '", L.layer_name, "' is scattered without wind.");
		}
		p.slope_min = L.slope_min_degrees;
		p.slope_max = L.slope_max_degrees;
		p.height_min = L.height_min;
		p.height_max = L.height_max;
		for (int k = 0; k < L.allowed_textures.size(); k++) p.allowed_tex.push_back(L.allowed_textures[k]);
		for (int k = 0; k < L.forbidden_textures.size(); k++) p.forbidden_tex.push_back(L.forbidden_textures[k]);
		p.tex_min_weight = L.texture_min_weight;
		for (const Ref<ScatterTextureOverrideMask> &m : L.get_rule_masks()) {
			sc::RuleMaskRef r;
			r.group = mask_group(snap, m->get_override_name());
			r.exclude = m->get_mode() == 1;
			r.min_weight = m->get_min_weight();
			p.rule_masks.push_back(r);
		}
		p.noise_enabled = L.noise_enabled;
		p.noise_freq = L.noise_frequency;
		p.noise_threshold = L.noise_threshold;
		p.noise_softness = L.noise_softness;
		p.noise_octaves = L.noise_octaves;
		// D4: curves -> lookup tables (64 samples across each curve's own X range)
		auto bake = [](const Ref<Curve> &c, std::vector<float> &out) {
			if (c.is_null() || c->get_point_count() == 0) return;
			const float a = c->get_min_domain(), b = c->get_max_domain();
			out.resize(64);
			for (int k = 0; k < 64; k++) out[k] = c->sample_baked(a + (b - a) * (float)k / 63.f);
		};
		bake(L.slope_density_curve, p.slope_density);
		bake(L.slope_scale_curve, p.slope_scale);
		bake(L.height_density_curve, p.height_density);
		bake(L.height_scale_curve, p.height_scale);
		p.height_curve_from = L.height_curve_from;
		p.height_curve_to = L.height_curve_to;
		p.use_raster = L.use_exclusion_raster;
		p.raster_res = L.raster_resolution;
		// N1-N6: natural placement (all off by default)
		p.spacing_by_size = std::min(1.f, std::max(0.f, L.spacing_by_size));
		p.scale_skew = std::min(1.f, std::max(0.f, L.scale_skew));
		p.slope_orient = L.slope_orientation;
		p.clump_amount = std::min(1.f, std::max(0.f, L.clump_amount));
		p.clump_radius = std::max(0.1f, L.clump_radius);
		p.clump_spacing = std::max(0.5f, L.clump_spacing);
		p.clump_size_random = L.clump_size_random;
		p.clump_falloff = L.clump_falloff;
		p.clump_center_scale = std::max(0.f, L.clump_center_scale);
		p.clump_shape_noise = L.clump_shape_noise;
		p.clump_count_random = L.clump_count_random;
		p.canopy = std::max(0.f, L.canopy_radius);
		p.light = L.light;
		p.light_strength = L.light_strength;
		p.aspect = L.slope_facing;
		p.aspect_strength = L.slope_facing_strength;
		p.sun_azimuth = Math::deg_to_rad(L.sun_azimuth_degrees);
		p.moisture = L.moisture;
		p.moisture_strength = L.moisture_strength;
		p.moisture_range = std::max(2.f, L.moisture_range);
		p.edge = L.edge_preference;
		p.edge_band = std::max(0.5f, L.edge_band);
		p.edge_strength = L.edge_strength;
		p.edge_lean = Math::deg_to_rad(std::max(0.f, L.edge_lean_degrees));
		// F1: mound / dip around each instance (while terrain_changes is on; a game works it out but never writes it)
		Ref<ScatterTerrainInfluence> ti = L.terrain_influence;
		if (terrain_changes_seen() && !stream_build && ti.is_valid() && ti->get_enabled() && ti->get_height() > 0.f) {
			p.influence.enabled = true;
			p.influence.type = ti->get_type();
			p.influence.shape = ti->get_shape();
			p.influence.height = ti->get_height();
			p.influence.offset = ti->get_offset();
			p.influence.falloff = ti->get_falloff();
			p.influence.height_random = ti->get_height_random();
			p.influence.size_random = ti->get_size_random();
			p.influence.noise_amount = ti->get_noise_amount();
			p.influence.noise_scale = ti->get_noise_scale();
			p.influence.bumpiness = ti->get_bumpiness();
			p.influence.seed = p.seed ^ 0x7E44A1Dull;
			p.influence.sit = ti->get_instance_position();
			bake(ti->get_profile_curve(), p.influence.profile);
		}
		// D2: ground paint
		Ref<ScatterGroundPaint> gp = L.ground_paint;
		if (terrain_changes_seen() && !stream_build && gp.is_valid() && gp->get_enabled() && !gp->get_textures().is_empty() && gp->get_strength() > 0.f) {
			const PackedInt32Array tx = gp->get_textures();
			const PackedFloat32Array tw = gp->get_texture_weights();
			p.paint.enabled = true;
			p.paint.count = std::min(4, (int)tx.size());
			for (int k = 0; k < p.paint.count; k++) {
				p.paint.ids[k] = std::min(31, std::max(0, (int)tx[k]));
				p.paint.weights[k] = k < tw.size() ? tw[k] : 1.f;
			}
			p.paint.shape = gp->get_shape();
			p.paint.offset = gp->get_offset();
			p.paint.falloff = gp->get_falloff();
			p.paint.strength = gp->get_strength();
			p.paint.noise_amount = gp->get_noise_amount();
			p.paint.noise_scale = gp->get_noise_scale();
			p.paint.mix_scale = gp->get_mix_scale();
			p.paint.blend_noise = gp->get_blend_noise();
			p.paint.clear_under = gp->get_clear_other_paint();
			p.paint.add_up = gp->get_overlap() == 1; // Phase 4 A3
			p.paint.seed = p.seed ^ 0x9A17Dull;
		}
		p.see_paint = L.see_ground_paint && terrain_changes_seen();
		p.path_rule = L.path_rule; // D3
		p.path_distance = std::max(0.f, L.path_distance);
		p.path_spacing = std::max(0.1f, L.path_spacing); // 1.1 Along paths
		p.path_offset = L.path_offset;
		p.path_offset_random = std::max(0.f, L.path_offset_random);
		p.path_jitter = std::min(1.f, std::max(0.f, L.path_jitter));
		p.path_sides = L.path_sides;
		p.path_fill = L.fills_path();
		p.path_fill_area = L.path_fill_area;
		p.path_verge = std::max(0.f, L.path_verge_width);
		p.path_start = std::max(0.f, L.path_start);
		p.path_alternate = L.path_alternate;
		p.path_zone = std::string(L.path_zone.utf8().get_data());
		p.path_facing = L.path_facing;
		p.path_yaw_offset = (float)Math::deg_to_rad((double)L.path_yaw_offset_degrees);
		// F1 / D2: the outline of each variant (mesh_ids order), when a mound or paint follows the object
		if (assets && ((p.influence.enabled && p.influence.shape == 1) || (p.paint.enabled && p.paint.shape == 1))) {
			const float slice = ti.is_valid() ? ti->get_outline_height() : 0.3f;
			for (int id : p.mesh_ids) {
				Ref<Resource> ma = assets->call("get_mesh_asset", id);
				std::shared_ptr<const sc::Footprint> fp = mesh_footprint(ma, slice);
				p.footprints.push_back(fp);
				if (fp) p.outline_extent = std::max(p.outline_extent, fp->extent);
			}
		}
		// Phase 4 A3: ground paint shaped like the crown: the whole mesh seen from above (cached per mesh)
		if (assets && p.paint.enabled && p.paint.shape == 2) {
			for (int id : p.mesh_ids) {
				Ref<Resource> ma = assets->call("get_mesh_asset", id);
				std::shared_ptr<const sc::Footprint> fp = mesh_footprint(ma, 1.0e6f);
				p.crowns.push_back(fp);
				if (fp) p.crown_extent = std::max(p.crown_extent, fp->extent);
			}
		}
		if (p.influence.enabled || p.paint.enabled) {
			ground_reach = std::max(ground_reach, std::max(p.influence_reach(), p.paint_reach()));
			snap.dirty_margin = std::max(snap.dirty_margin, 2.f * std::max(p.influence_reach(), p.paint_reach()) + snap.vertex_spacing);
		}
		// rule targets: a layer of this profile placed earlier, or "<node>/<layer>" of an earlier node (D7; then every
		// volume of that node that has it)
		auto targets = [&](const String &p_name, const char *p_verb) {
			std::vector<int> out;
			const std::string target(p_name.utf8().get_data());
			auto up = upstream_names.find(target);
			if (up != upstream_names.end()) return up->second;
			auto it = name_to_index.find(target);
			if (it == name_to_index.end() || it->second >= (int)i) {
				if (!quiet_build) UtilityFunctions::push_warning("TerrainScatter: layer '", L.layer_name, "' ", p_verb, " '", p_name, "' which is missing or not higher priority. Rule ignored.");
				return out;
			}
			out.push_back(it->second + offset);
			return out;
		};
		auto ids_of = [](const PackedInt32Array &a) {
			std::vector<int> v;
			for (int k = 0; k < a.size(); k++) v.push_back(a[k]);
			return v;
		};
		auto bake01 = [](const Ref<Curve> &c, std::vector<float> &out) { // a falloff curve over its own X range
			if (c.is_null() || c->get_point_count() == 0) return;
			const float a = c->get_min_domain(), b = c->get_max_domain();
			out.resize(64);
			for (int k = 0; k < 64; k++) out[k] = c->sample_baked(a + (b - a) * (float)k / 63.f);
		};
		p.ignore_soft_rules = L.ignore_soft_rules;
		float maxavoid = 0.f;
		for (int k = 0; k < L.avoid.size(); k++) {
			Ref<ScatterAvoidRule> r = L.avoid[k];
			if (r.is_null()) continue;
			sc::AvoidRule a;
			a.distance = r->get_distance(); // B5a: negative offsets are allowed (the core clamps the summed distance)
			a.soft = r->get_mode() == 1; // D2
			a.hard_core = r->get_hard_core(); // < 0: may reach that far into the target's footprint
			a.falloff = std::max(0.f, r->get_falloff_distance());
			a.scale_at_edge = r->get_scale_at_edge();
			a.density_at_edge = r->get_density_at_edge();
			bake01(r->get_falloff_curve(), a.falloff_lut);
			a.only_mesh_ids = ids_of(r->get_only_mesh_ids());
			for (int idx : targets(r->get_layer_name(), "avoids")) {
				a.layer = idx;
				p.avoid.push_back(a);
				const float tr = vs.scene.layers[idx].max_radius();
				maxavoid = std::max(maxavoid, a.soft ? tr + std::max(a.hard_core, a.falloff) : a.distance);
			}
		}
		for (int k = 0; k < L.attract.size(); k++) { // D9
			Ref<ScatterAttractRule> r = L.attract[k];
			if (r.is_null()) continue;
			sc::AttractRule a;
			a.max_distance = std::max(0.f, r->get_max_distance());
			a.min_distance = r->get_min_distance();
			a.scale_with_target = r->get_scale_with_target();
			a.only_near = r->get_only_near();
			a.strength = std::max(0.f, r->get_strength());
			a.softness = r->get_softness();
			bake01(r->get_falloff_curve(), a.falloff_lut);
			a.orient = r->get_orient();
			a.inherit_scale = r->get_inherit_scale();
			a.only_mesh_ids = ids_of(r->get_only_mesh_ids());
			for (int idx : targets(r->get_layer_name(), "is attracted to")) {
				a.layer = idx;
				p.attract.push_back(a);
				const sc::LayerParams &T = vs.scene.layers[idx];
				maxavoid = std::max(maxavoid, T.max_radius() + a.max_distance * (a.scale_with_target ? T.scale_max : 1.f));
			}
		}
		// N3-N5: shade from earlier layers' canopies, the ground's shape within moisture_range and the area's outline
		// within edge_band change this layer, so a change there re-scatters it
		if (p.light != 0)
			for (const sc::LayerParams &T : vs.scene.layers) maxavoid = std::max(maxavoid, T.canopy * T.scale_peak());
		if (p.moisture != 0) maxavoid = std::max(maxavoid, 1.25f * p.moisture_range);
		if (p.edge != 0 || p.edge_lean > 0.f) maxavoid = std::max(maxavoid, p.edge_band);
		for (const Snapshot::LayerMask &m : snap.layer_holes)
			if (m.applies_to(p.name) && (m.patch < 0 || vs.patch < m.patch)) p.holes.push_back(m.mask);
		for (const Snapshot::LayerMask &m : snap.layer_protect)
			if (m.applies_to(p.name)) p.protect.push_back(m.mask);
		snap.dirty_margin = std::max(snap.dirty_margin, 2.f * (p.max_radius() + maxavoid + p.min_spacing) + snap.vertex_spacing);
		// S1: a stream_near_camera layer is drawn by the streamer only. The normal scatter still places it where other
		// layers avoid it, but never writes it (its stored cells get cleared); the stream snapshot writes only it.
		p.emit = stream_build ? L.stream_near_camera : !L.stream_near_camera;
		vs.scene.layers.push_back(std::move(p));
	}
	return !kept.empty();
}

// The picked layer names that start with p_prefix, without it (empty prefix: all of them).
static std::set<std::string> names_set(const PackedStringArray &p_names, const String &p_prefix) {
	std::set<std::string> out;
	for (int i = 0; i < p_names.size(); i++)
		if (p_prefix.is_empty() || p_names[i].begins_with(p_prefix)) out.insert(std::string(p_names[i].substr(p_prefix.length()).utf8().get_data()));
	return out;
}

// S2: the same outline, falloff and options give the same mask, so one built for an earlier snapshot is reused while any
// snapshot still holds it (rasterising a large area with its distance field took about 70 ms). Main thread only.
// p_shape (P1): a hole's or protect area's perimeter (p_falloff and p_distance are then unused)
std::shared_ptr<const sc::Mask> mask_from_volume(const TerrainArea *v, float p_falloff, bool p_distance = false, const sc::EdgeShape *p_shape = nullptr) {
	static std::unordered_map<uint64_t, std::weak_ptr<const sc::Mask>> built;
	PackedVector2Array poly = v->get_polygon_xz();
	std::vector<std::pair<float, float>> pts;
	pts.reserve(poly.size());
	for (int i = 0; i < poly.size(); i++) pts.push_back({ poly[i].x, poly[i].y });
	sc::Hasher h;
	h.vec(pts);
	h.f(p_falloff);
	h.i(p_distance ? 1 : 0);
	if (p_shape) {
		for (float f : { p_shape->width, p_shape->curve, p_shape->noise, p_shape->noise_scale, p_shape->strength, p_shape->cut, p_shape->scale_in }) h.f(f);
		h.i(p_shape->position);
		h.word(p_shape->seed);
	}
	auto it = built.find(h.h);
	if (it != built.end()) {
		if (std::shared_ptr<const sc::Mask> m = it->second.lock()) return m;
	}
	std::shared_ptr<const sc::Mask> m = p_shape ? sc::build_edge_mask(pts, *p_shape, 0.5f) : sc::build_mask(pts, p_falloff, 0.5f, p_distance);
	if (built.size() > 256) { // forget masks nothing holds any more
		for (auto e = built.begin(); e != built.end();) e = e->second.expired() ? built.erase(e) : std::next(e);
	}
	built[h.h] = m;
	return m;
}

// P1: the perimeter of a hole (what it does to scatter) or of a protect area (its feather). The defaults give the
// masks of before: a hard hole, protect fading over `feather` inside the outline.
static sc::EdgeShape edge_shape_of(const TerrainArea *v, bool p_hole) {
	sc::EdgeShape e;
	e.position = v->get_perimeter_position();
	e.curve = v->get_perimeter_curve();
	e.noise = v->get_perimeter_noise();
	e.noise_scale = v->get_perimeter_noise_scale();
	if (p_hole) {
		e.width = v->get_perimeter_falloff();
		e.cut = 1.f - v->get_perimeter_inside_density();
		e.scale_in = v->get_perimeter_scale();
	} else {
		e.width = v->get_feather();
		e.strength = v->get_protect_strength();
	}
	return e;
}

// A per-layer override's band (TerrainArea.layer_overrides): p_hole for what it cuts (hole, patch), else protect.
static sc::EdgeShape edge_shape_of(const ScatterAreaRule *r, bool p_hole) {
	sc::EdgeShape e;
	e.width = r->get_falloff();
	e.position = r->get_position();
	e.curve = r->get_curve();
	e.noise = r->get_noise();
	e.noise_scale = r->get_noise_scale();
	if (p_hole) {
		e.cut = 1.f - r->get_inside_density();
		e.scale_in = r->get_scale();
	} else {
		e.strength = r->get_strength();
	}
	return e;
}

// How an area reaches this node's layers: p_default (its own settings) for the layers it affects without an override,
// and one mask per override that affects its layer. Without overrides: exactly as before (p_all for all layers).
template <class LayerMask> // Snapshot::LayerMask (private to TerrainScatter)
static void area_layer_masks(const TerrainArea *v, const std::shared_ptr<const sc::Mask> &p_default, const String &p_prefix, int p_patch, bool p_hole,
		std::vector<std::shared_ptr<const sc::Mask>> *r_all, std::vector<LayerMask> *r_some) {
	const std::map<std::string, Ref<ScatterAreaRule>> rules = v->overrides_for(p_prefix);
	if (rules.empty()) {
		if (v->get_affect_all_layers()) {
			if (r_all) r_all->push_back(p_default);
		} else if (r_some) {
			r_some->push_back({ p_default, names_set(v->get_affected_layers(), p_prefix), p_patch });
		}
		return;
	}
	if (!r_some) return;
	std::set<std::string> ruled;
	for (const auto &kv : rules) ruled.insert(kv.first);
	if (v->get_affect_all_layers()) r_some->push_back({ p_default, ruled, p_patch, true });
	else {
		std::set<std::string> names = names_set(v->get_affected_layers(), p_prefix);
		for (const std::string &n : ruled) names.erase(n);
		if (!names.empty()) r_some->push_back({ p_default, names, p_patch });
	}
	for (const auto &kv : rules) {
		if (kv.second->get_rule() != 0) continue; // not affected
		const sc::EdgeShape es = edge_shape_of(kv.second.ptr(), p_hole);
		if (auto m = mask_from_volume(v, 0.f, false, &es)) r_some->push_back({ m, { kv.first }, p_patch });
	}
}

// D3: a path's centre line as the core needs it. With p_terrain the target heights are worked out on it (the terrain
// this node starts from, before its paths): smoothed, downhill for rivers, or the curve's own height.
// p_parent: for a branch, its main river's def (built first), so the branch's bed runs into the main bed.
// River wetness along the path (PathSample wl / wh / wr, see PathField::wetness_at). The water surface: the simulated
// one where the river was simulated, else water_level above the bed (as the fixed-level mesh; a pool doesn't lower it).
// How high above it the banks stay wet: about 30 cm on a calm stretch (water drawn up into the soil, small waves),
// more on rapids, and a lot around a fall, whose spray wets the rocks well above and beside the plunge pool.
static void path_wetness(const TerrainPath *p_path, const std::vector<float> &p_ys, sc::PathDef &r_def) {
	const int n = (int)r_def.s.size();
	if (n < 2 || (int)p_ys.size() != n) return;
	float len = 0.f;
	for (int i = 1; i < n; i++) len += Vector2(r_def.s[i].x - r_def.s[i - 1].x, r_def.s[i].z - r_def.s[i - 1].z).length();
	const float sp = std::max(0.05f, len / (float)(n - 1)); // m between samples (about 1)
	const PackedFloat32Array sim = p_path->uses_simulated_levels() ? p_path->get_sim_levels() : PackedFloat32Array();
	const float fixed_band = p_path->get_wet_band_height();
	std::vector<float> spray(n, 0.f), spray_reach(n, 0.f);
	// falls: runs of steep bed (over 30 %), their whole drop at the foot
	for (int i = 0; i + 1 < n;) {
		if (std::fabs(p_ys[i + 1] - p_ys[i]) < 0.3f * sp) {
			i++;
			continue;
		}
		int j = i;
		while (j + 1 < n && std::fabs(p_ys[j + 1] - p_ys[j]) >= 0.3f * sp) j++;
		const float drop = std::fabs(p_ys[j] - p_ys[i]);
		const int foot = p_ys[j] < p_ys[i] ? j : i;
		if (drop >= 0.25f) {
			// spray grows with the fall, but a long cascade doesn't throw it further than a tall fall would
			const float d = std::min(drop, 8.f);
			const float reach = 2.f + 1.5f * d; // m along the river the spray carries from the foot
			const int k = (int)std::ceil(reach / sp);
			for (int q = std::max(0, i - k); q <= std::min(n - 1, j + k); q++) {
				const float dist = (float)std::abs(q - foot) * sp;
				const float f = q >= i && q <= j ? std::max(0.5f, std::exp(-dist / reach)) : std::exp(-dist / (0.5f * reach));
				spray[q] = std::max(spray[q], 0.25f * d * f); // up to 2 m above the water
				spray_reach[q] = std::max(spray_reach[q], (1.f + 0.6f * d) * f); // up to about 6 m beside it
			}
		}
		i = j + 1;
	}
	std::vector<float> wl(n);
	for (int i = 0; i < n; i++) {
		if (sim.size() > 0) {
			const int k = std::min(sim.size() - 1, (int64_t)std::lround((float)i * (float)(sim.size() - 1) / (float)(n - 1)));
			wl[i] = sim[k]; // NaN where the simulated centre is dry
		} else {
			wl[i] = p_ys[i] - r_def.depth + p_path->get_water_level();
		}
	}
	// the simulation calls the thin, fast water down a cascade dry: between wet stretches the water still runs there, so
	// its rocks are wet (the level drawn straight across, at least on the bed). Dry ends stay dry.
	for (int i = 0, last = -1; i < n; i++) {
		if (std::isnan(wl[i])) continue;
		if (last >= 0 && i - last > 1)
			for (int g = last + 1; g < i; g++) {
				const float t = (float)(g - last) / (float)(i - last);
				wl[g] = std::max(p_ys[g] - r_def.depth + 0.05f, wl[last] + (wl[i] - wl[last]) * t);
			}
		last = i;
	}
	float wet_reach = 0.f;
	for (int i = 0; i < n; i++) {
		sc::PathSample &q = r_def.s[i];
		q.wl = wl[i];
		const int a = std::max(0, i - 3), b = std::min(n - 1, i + 3);
		const float slope = std::fabs(p_ys[b] - p_ys[a]) / std::max(sp, (float)(b - a) * sp); // over about 6 m
		const float rapids = 0.35f * std::min(1.f, slope / 0.06f);
		q.wh = (fixed_band > 0.f ? fixed_band : 0.3f + rapids) + spray[i];
		q.wr = 0.75f + q.wh + spray_reach[i];
		wet_reach = std::max(wet_reach, q.wr);
	}
	r_def.wetness = std::min(1.f, std::max(0.f, p_path->get_bank_wetness()));
	r_def.wet_reach = wet_reach;
}

bool build_path_def(const TerrainPath *p_path, const sc::TerrainView *p_terrain, sc::PathDef &r_def, const sc::PathDef *p_parent = nullptr) {
	const PackedVector3Array cl = p_path->get_centerline(1.f);
	if (cl.size() < 2) return false;
	r_def = sc::PathDef();
	const int n = (int)cl.size();
	r_def.loop = p_path->is_loop();
	std::vector<float> ys(n, 0.f);
	if (p_terrain) {
		sc::TerrainView::Cursor cur;
		float last = NAN;
		for (int i = 0; i < n; i++) {
			if (p_path->get_height_mode() == 1) {
				ys[i] = cl[i].y - p_path->get_surface_offset();
				continue;
			}
			sc::TerrainSample ts;
			if (sc::sample_terrain(*p_terrain, cl[i].x, cl[i].z, ts, cur)) last = ts.y;
			ys[i] = std::isfinite(last) ? last : cl[i].y - p_path->get_surface_offset();
		}
		for (int i = 0; i < n && !std::isfinite(last); i++) ys[i] = cl[i].y; // never sampled: keep the curve
		if (p_path->get_height_mode() == 0 && p_path->get_path_mode() == 1 && p_path->get_seat_low()) {
			// a river on a side slope sits as low as the ground at its downhill edge (real ones do): seated on the centre line
			// its downhill bank would be a thin ridge piled up beside the channel, which the water runs over
			const std::vector<float> ws = p_path->widths_along(n);
			sc::TerrainView::Cursor c2;
			for (int i = 0; i < n; i++) {
				const Vector3 a = cl[std::max(0, i - 1)], b = cl[std::min(n - 1, i + 1)];
				Vector2 dir(b.x - a.x, b.z - a.z);
				if (dir.length() < 1e-5f) continue;
				dir = dir.normalized();
				float low = ys[i];
				for (float k : { -1.2f, -0.6f, 0.6f, 1.2f }) {
					sc::TerrainSample q;
					if (sc::sample_terrain(*p_terrain, cl[i].x - dir.y * 0.5f * ws[i] * k, cl[i].z + dir.x * 0.5f * ws[i] * k, q, c2)) low = std::min(low, q.y);
				}
				ys[i] = std::max(low, ys[i] - 0.5f * ws[i]); // (beside a cliff it doesn't follow it down)
			}
		}
		if (p_path->get_height_mode() == 0) {
			const std::vector<float> ground = ys; // P5: the unsmoothed ground, for the cut limit
			std::vector<sc::RiverFall> cliffs; // keep_cliffs: the smoothing stops at them
			if (p_path->get_path_mode() == 1 && p_path->get_keep_cliffs()) {
				float len = 0.f;
				for (int i = 1; i < n; i++) len += Vector2(cl[i].x - cl[i - 1].x, cl[i].z - cl[i - 1].z).length();
				sc::FallDetectParams fp;
				// (a cliff: at least 0.6 m, about 42 degrees: FallDetectParams)
				cliffs = sc::detect_falls(ground, len / (float)std::max(1, n - 1), fp);
			}
			const int window = (int)std::lround(0.5f * p_path->use_smoothing_length()); // samples are ~1 m apart
			if (r_def.loop) { // no step where it closes; and round and round there is no downhill
				sc::on_loop(ys, ground, window + 4, [&](std::vector<float> &y, const std::vector<float> &g) {
					sc::smooth_heights(y, window);
					sc::limit_cut(y, g, p_path->use_max_cut());
				});
			} else {
				sc::per_reach(ys, cliffs, [&](std::vector<float> &part, int) { sc::smooth_heights(part, window); });
				if (p_path->use_downhill()) sc::make_downhill(ys);
				sc::per_reach(ys, cliffs, [&](std::vector<float> &part, int from) { // on steep ground: rapids, not a trench
					const std::vector<float> g(ground.begin() + from, ground.begin() + from + part.size());
					sc::limit_cut(part, g, p_path->use_max_cut());
				});
			}
		}
		// a branch meets its main river's bed where it joins it: no step into the main channel (a branch higher up)
		// and no trench dug into the main bed (a branch lower down). Its last stretch eases onto the main bed.
		if (p_parent && !p_parent->s.empty() && n >= 2) {
			const Vector3 m = cl[n - 1];
			int k = 0;
			float best = 1e30f;
			for (int j = 0; j < (int)p_parent->s.size(); j++) {
				const float d = Vector2(p_parent->s[j].x - m.x, p_parent->s[j].z - m.z).length_squared();
				if (d < best) {
					best = d;
					k = j;
				}
			}
			const sc::PathSample &ps = p_parent->s[k];
			const float main_bed = ps.y - p_parent->depth - ps.dd;
			const float delta = main_bed + p_path->get_depth() - ys[n - 1];
			const float blend = std::max(8.f, 2.f * ps.hw + 2.f * p_path->get_width()); // m (samples are ~1 m apart)
			for (int i = n - 1; i >= 0; i--) {
				const float t = (float)(n - 1 - i) / blend;
				if (t >= 1.f) break;
				ys[i] += delta * (1.f - t * t * (3.f - 2.f * t));
			}
			if (p_path->use_downhill()) sc::make_downhill(ys);
		}
	}
	const std::vector<float> widths = p_path->widths_along(n); // width curve, per-point offsets and random variation
	std::vector<float> deeper = p_path->depth_offsets_along(n); // P8: pools and riffles
	std::vector<float> unstepped; // stepped bed: the profile before stepping (the shoulder beyond step_width follows it)
	if (p_terrain && p_path->uses_bed_steps()) {
		if (p_path->get_step_width() >= 0.f) unstepped = ys;
		// stepped bed: almost flat reaches, the drop in falls with a plunge pool below each (the profile it steps is the
		// one worked out above: the smoothed, downhill terrain, or the curve's own heights)
		float len = 0.f, wsum = 0.f;
		for (int i = 1; i < n; i++) len += Vector2(cl[i].x - cl[i - 1].x, cl[i].z - cl[i - 1].z).length();
		for (float w : widths) wsum += w;
		sc::StepBedParams sp;
		p_path->step_params(wsum / (float)n, sp.reach_slope, sp.max_step, sp.min_step, sp.spacing, sp.pool_depth, sp.pool_length);
		std::vector<float> pools;
		const std::vector<sc::StepFall> falls = sc::step_bed(ys, len / (float)std::max(1, n - 1), sp, p_path->step_flags_along(n), p_path->step_marks_along(n), &pools);
		PackedVector3Array marks;
		PackedFloat32Array heights;
		for (const sc::StepFall &f : falls) {
			marks.push_back(Vector3(cl[f.i].x, ys[f.i], cl[f.i].z));
			heights.push_back(f.height);
		}
		for (int i = 0; i < n; i++) deeper[i] += pools[i];
		p_path->store_step_result(pools, marks, heights);
	}
	std::vector<float> lean;
	if (p_path->get_path_mode() == 1) { // rivers lean in their bends: deep outer bank, point bar inside
		std::vector<float> xs(n), zs(n);
		for (int i = 0; i < n; i++) {
			xs[i] = cl[i].x;
			zs[i] = cl[i].z;
		}
		lean = sc::bend_lean(xs, zs, widths, p_path->get_bend_asymmetry());
	}
	for (int i = 0; i < n; i++) {
		sc::PathSample q;
		q.x = cl[i].x;
		q.z = cl[i].z;
		q.y = ys[i];
		q.hw = 0.5f * widths[i];
		q.dd = deeper[i];
		if (!unstepped.empty()) q.ys = unstepped[i];
		q.bend = lean.empty() ? 0.f : lean[i];
		q.sh = std::max(0.f, p_path->get_shoulder_width());
		r_def.s.push_back(q);
	}
	p_path->banks_along(n, r_def.banks); // points with their own bank angle or shoulder (empty: none)
	r_def.carve = p_path->get_carve();
	r_def.river = p_path->get_path_mode() == 1; // rivers that meet merge their channels
	r_def.depth = p_path->get_depth();
	r_def.flat = p_path->road_flat_reach(); // (0 without a road mesh)
	r_def.step_reach = unstepped.empty() ? -1.f : p_path->get_step_width();
	if (p_path->use_bank_angle() > 0.f) { // P5: banks no steeper than this
		r_def.bank_slope = std::tan(std::min(89.f, p_path->use_bank_angle()) * 0.017453293f);
		r_def.slope_reach = p_path->path_slope_reach();
	}
	Ref<Curve> bc = p_path->get_bank_curve();
	if (bc.is_valid() && bc->get_point_count() > 0) {
		const float a = bc->get_min_domain(), b = bc->get_max_domain();
		r_def.bank.resize(64);
		for (int k = 0; k < 64; k++) r_def.bank[k] = bc->sample_baked(a + (b - a) * (float)k / 63.f);
	} else if (p_path->use_bed_shape() == 1) {
		r_def.bank = sc::flat_bed_profile(); // water spreads across the whole width, not just down the middle
	}
	r_def.update_wall(); // (PathField::build does it again; reach() is asked before that)
	const PackedInt32Array ct = p_path->get_center_textures(), st = p_path->get_shoulder_textures();
	r_def.n_center = std::min(4, (int)ct.size());
	for (int k = 0; k < r_def.n_center; k++) r_def.center_tex[k] = std::min(31, std::max(0, (int)ct[k]));
	r_def.n_shoulder = std::min(4, (int)st.size());
	for (int k = 0; k < r_def.n_shoulder; k++) r_def.shoulder_tex[k] = std::min(31, std::max(0, (int)st[k]));
	r_def.paint_strength = p_path->get_paint_strength();
	r_def.shoulder_strength = p_path->get_shoulder_strength();
	const PackedInt32Array sdt = p_path->get_side_textures(); // Phase 4
	r_def.n_side = std::min(4, (int)sdt.size());
	for (int k = 0; k < r_def.n_side; k++) r_def.side_tex[k] = std::min(31, std::max(0, (int)sdt[k]));
	r_def.side_strength = p_path->get_side_strength();
	r_def.side_slope = p_path->get_side_slope();
	r_def.side_width = p_path->get_side_width();
	r_def.side_noise = p_path->get_side_noise();
	r_def.side_noise_scale = p_path->get_side_noise_scale();
	r_def.side_height = p_path->get_side_height();
	r_def.center_falloff = p_path->get_center_falloff();
	r_def.edge_noise = p_path->get_edge_noise();
	r_def.noise_scale = p_path->get_edge_noise_scale();
	r_def.blend_noise = p_path->get_blend_noise();
	r_def.mix_scale = p_path->get_mix_scale();
	r_def.clearance = p_path->get_clearance();
	r_def.edge_density = p_path->get_edge_density();
	r_def.edge_scale = p_path->get_edge_scale();
	r_def.seed = (uint64_t)String(p_path->get_name()).hash() * 0x9E3779B97F4A7C15ull;
	if (p_path->uses_wetness()) path_wetness(p_path, ys, r_def);
	return true;
}


// TerrainPath.layer_rules as seen by p_for's layers: a bare name is a layer of the path's own node, "<node>/<layer>" one of
// another node. Rules for other nodes' layers are left out.
void path_layer_rules(const TerrainPath *p_path, const TerrainScatter *p_for, sc::PathDef &r_def) {
	r_def.layer_rules.clear();
	const Array rules = p_path->get_layer_rules();
	if (rules.is_empty() || !p_for) return;
	const bool own = p_path->get_scatter() == p_for;
	const String prefix = String(p_for->get_name()) + "/";
	for (int i = 0; i < rules.size(); i++) {
		Ref<ScatterPathRule> r = rules[i];
		if (r.is_null()) continue;
		String name = r->get_layer_name();
		if (name.is_empty()) continue;
		if (name.begins_with(prefix)) name = name.substr(prefix.length());
		else if (!own || name.contains("/")) continue;
		sc::PathLayerRule lr;
		lr.layer = std::string(name.utf8().get_data());
		lr.mode = std::min(3, std::max(0, r->get_rule()));
		lr.range = std::max(0.f, r->get_range());
		lr.falloff = std::max(0.f, r->get_falloff());
		r_def.layer_rules.push_back(lr);
	}
}

void TerrainScatter::build_paths(Snapshot &r_snap, const std::vector<TerrainPath *> &p_own) {
	// paths the layers react to: those of the earlier nodes (already carved into the terrain) and this node's own
	auto field = std::make_shared<sc::PathField>();
	for (TerrainScatter *ts : get_stack()) {
		if (ts == this) break;
		for (TerrainPath *pth : ts->find_paths()) {
			sc::PathDef d;
			if (pth->get_enabled() && build_path_def(pth, nullptr, d)) {
				path_layer_rules(pth, this, d);
				field->paths.push_back(std::move(d));
			}
		}
	}
	auto own = std::make_shared<sc::PathField>();
	std::map<const TerrainPath *, size_t> built; // a branch comes after its main river (scene order): it reads its bed
	for (TerrainPath *pth : p_own) {
		sc::PathDef d;
		const TerrainPath *parent = pth->get_parent_river();
		const auto it = parent ? built.find(parent) : built.end();
		if (build_path_def(pth, &r_snap.terrain, d, it != built.end() ? &own->paths[it->second] : nullptr)) {
			path_layer_rules(pth, this, d);
			built[pth] = own->paths.size();
			own->paths.push_back(d);
		}
	}
	for (const sc::PathDef &d : own->paths) field->paths.push_back(d);
	if (terrain_changes_seen()) { // lakes are dug after the paths, so a river's channel runs on into them
		if (!own->paths.empty()) own->build();
		collect_lakes(r_snap, own->paths.empty() ? nullptr : own.get(), built);
	}
	const std::vector<sc::LakeDef> &lakes = r_snap.lakes;
	r_snap.own_paths = !p_own.empty() || !lakes.empty();
	if (!field->paths.empty()) {
		field->build();
		r_snap.scatter_paths = field;
		for (auto &vs : r_snap.volumes) vs->scene.paths = field;
	}
	if (own->paths.empty() && lakes.empty()) {
		path_cells_kept.clear();
		return;
	}
	for (const sc::PathDef &d : own->paths)
		if (d.wetness > 0.f) r_snap.wet_paths = own; // river wetness: worked out per cell on the final ground (run_job)
	// cells under this node's paths: their carve and paint, computed on the starting terrain, then carved into the copy
	const int n = sc::DeltaStore::N;
	const float vs = r_snap.vertex_spacing;
	const float cs = n * vs;
	std::set<std::pair<int, int>> cells;
	for (const sc::PathDef &d : own->paths) {
		const float r = d.reach();
		for (size_t i = 0; i + 1 < d.s.size(); i++) {
			const sc::PathSample &a = d.s[i], &b = d.s[i + 1];
			const int x0 = (int)std::floor((std::min(a.x, b.x) - r) / cs), x1 = (int)std::floor((std::max(a.x, b.x) + r) / cs);
			const int z0 = (int)std::floor((std::min(a.z, b.z) - r) / cs), z1 = (int)std::floor((std::max(a.z, b.z) + r) / cs);
			for (int cz = z0; cz <= z1; cz++)
				for (int cx = x0; cx <= x1; cx++) cells.insert({ cx, cz });
		}
	}
	for (const sc::LakeDef &L : lakes) {
		if (L.depth <= 0.f && L.bed_texture < 0) continue;
		const auto bx = std::minmax_element(L.shape->px.begin(), L.shape->px.end()), bz = std::minmax_element(L.shape->pz.begin(), L.shape->pz.end());
		for (int cz = (int)std::floor((*bz.first - L.outer()) / cs); cz <= (int)std::floor((*bz.second + L.outer()) / cs); cz++)
			for (int cx = (int)std::floor((*bx.first - L.outer()) / cs); cx <= (int)std::floor((*bx.second + L.outer()) / cs); cx++) cells.insert({ cx, cz });
	}
	const int per = r_snap.region_size / n;
	const bool sides = own->any_side(); // Phase 4: the slope of the carved ground is only needed for side textures
	// A cell's key: the paths that reach it, the lakes, the protect areas and the ground it starts from. With side textures
	// the pixels around the cell count too: the ground of all the cells around it, and the carve of those done before it.
	r_snap.hash_regions();
	std::vector<uint64_t> path_hash;
	for (const sc::PathDef &d : own->paths) {
		sc::Hasher h;
		sc::hash_path(h, d);
		path_hash.push_back(h.h);
	}
	sc::Hasher common;
	common.f(vs);
	common.i(r_snap.region_size);
	common.i(sides);
	for (const sc::LakeDef &L : lakes) sc::hash_lake(common, L);
	common.word(r_snap.protect.size());
	for (const auto &m : r_snap.protect) sc::hash_mask(common, m.get());
	std::map<std::pair<int, int>, uint64_t> ground_hash; // per region, before anything is carved
	auto ground_at = [&](int cx, int cz) {
		const std::pair<int, int> r(sc::TerrainView::floor_div(cx, per), sc::TerrainView::floor_div(cz, per));
		const auto it = ground_hash.find(r);
		if (it != ground_hash.end()) return it->second;
		const auto g = r_snap.terrain.regions.find(sc::TerrainView::key(r.first, r.second));
		return ground_hash[r] = g == r_snap.terrain.regions.end() ? 0 : sc::splitmix64(g->second.height_hash ^ sc::splitmix64(g->second.hole_hash));
	};
	std::map<std::pair<int, int>, uint64_t> cell_key; // without the cells around it
	std::vector<int> reach_it;
	for (const auto &c : cells) {
		sc::Hasher h;
		h.word(common.h);
		h.word(ground_at(c.first, c.second));
		own->paths_in(c.first * cs - vs, c.second * cs - vs, (c.first + 1) * cs + vs, (c.second + 1) * cs + vs, reach_it);
		for (int p : reach_it) h.word(path_hash[p]);
		cell_key[c] = h.h;
	}
	auto key_of = [&](const std::pair<int, int> &c) {
		if (!sides) return cell_key.at(c);
		sc::Hasher h;
		h.word(cell_key.at(c));
		for (int dx = -1; dx <= 1; dx++)
			for (int dz = -1; dz <= 1; dz++) {
				h.word(ground_at(c.first + dx, c.second + dz));
				if (dx < 0 || (dx == 0 && dz < 0)) { // done before this one
					const auto it = cell_key.find({ c.first + dx, c.second + dz });
					h.word(it == cell_key.end() ? 0 : it->second);
				}
			}
		return h.h;
	};
	std::map<std::pair<int, int>, PathCellKept> kept;
	// carves a finished cell into the snapshot's copy (pixel by pixel of this cell only)
	auto use = [&](const std::pair<int, int> &c, int rx, int rz, const std::shared_ptr<const Snapshot::PathCell> &pc) {
		if (!pc) return;
		if (float *h = pc->moved ? r_snap.height_rw(rx, rz) : nullptr) {
			const int ox = (c.first - rx * per) * n, oz = (c.second - rz * per) * n;
			for (int j = 0; j < n; j++)
				for (int i = 0; i < n; i++) {
					float &v = h[(size_t)(oz + j) * r_snap.region_size + ox + i];
					if (!std::isnan(v)) v += pc->delta[j * n + i];
				}
		}
		r_snap.path_cells[c] = pc;
	};
	// The cells that changed, on all cores: first the carve of each, then what needs the ground around it.
	const int m = n + 2;
	struct NewCell {
		std::pair<int, int> c;
		Snapshot::PathCell pc;
		std::vector<float> carved; // the carved ground over the cell and a pixel around it: the sides are painted by its slope (Phase 4)
		PathCellKept *kept = nullptr;
		bool any = false;
	};
	std::vector<NewCell> fresh;
	std::map<std::pair<int, int>, size_t> fresh_at;
	for (const auto &c : cells) {
		const int rx = sc::TerrainView::floor_div(c.first, per), rz = sc::TerrainView::floor_div(c.second, per);
		if (!r_snap.terrain.regions.count(sc::TerrainView::key(rx, rz))) continue; // no region here
		PathCellKept &keep_it = kept[c];
		keep_it.key = key_of(c);
		const auto was = path_cells_kept.find(c);
		if (was != path_cells_kept.end() && was->second.key == keep_it.key) {
			keep_it.cell = was->second.cell;
			continue;
		}
		fresh_at[c] = fresh.size();
		fresh.emplace_back();
		fresh.back().c = c;
		fresh.back().kept = &keep_it;
	}
	// Nothing is carved into the snapshot before all are done. A cell done before this one (their order) counts as carved.
	auto carve_pixels = [&](NewCell &r_cell, bool p_inner) {
		std::vector<sc::PathHit> tmp;
		sc::TerrainView::Cursor cur;
		const std::pair<int, int> &c = r_cell.c;
		Snapshot::PathCell &pc = r_cell.pc;
		std::vector<float> &carved = r_cell.carved;
		for (int j = -1; j <= n; j++)
			for (int i = -1; i <= n; i++) {
				const bool inner = i >= 0 && j >= 0 && i < n && j < n;
				if (inner != p_inner) continue;
				const int vx = c.first * n + i, vz = c.second * n + j;
				float base;
				if (!r_snap.terrain.vertex_height(vx, vz, base, cur)) continue;
				if (!inner) {
					const std::pair<int, int> o(c.first + (i < 0 ? -1 : i >= n ? 1 : 0), c.second + (j < 0 ? -1 : j >= n ? 1 : 0));
					if (o < c) {
						const auto f = fresh_at.find(o);
						const auto k = f == fresh_at.end() ? kept.find(o) : kept.end();
						const Snapshot::PathCell *oc = f != fresh_at.end() ? &fresh[f->second].pc : k != kept.end() ? k->second.cell.get() : nullptr;
						if (oc) base += oc->delta[(size_t)(vz - o.second * n) * n + (vx - o.first * n)];
					}
				}
				const float x = vx * vs, z = vz * vs;
				const float keep = r_snap.protect.empty() ? 1.f : 1.f - r_snap.ground_scene_protect_factor(x, z);
				const float cut = own->carve(x, z, base, tmp) * keep;
				float dl = cut;
				for (const sc::LakeDef &L : lakes) dl = std::min(dl, cut + (L.ground_channel(L.shape->at(x, z), base, cut, x, z) - (base + cut)) * keep);
				carved[(size_t)(j + 1) * m + i + 1] = base + dl;
				if (inner) pc.delta[j * n + i] = dl;
			}
	};
	scatter_parallel((int)fresh.size(), [&](int p_i) {
		NewCell &f = fresh[p_i];
		f.pc.delta.assign(sc::DeltaStore::PIXELS, 0.f);
		f.pc.tex.assign(sc::DeltaStore::PIXELS, -1);
		f.pc.blend.assign(sc::DeltaStore::PIXELS, 0.f);
		f.pc.base.assign(sc::DeltaStore::PIXELS, -1);
		f.carved.assign((size_t)m * m, NAN);
		carve_pixels(f, true);
	});
	scatter_parallel((int)fresh.size(), [&](int p_i) {
		NewCell &f = fresh[p_i];
		if (sides) carve_pixels(f, false);
		const std::pair<int, int> &c = f.c;
		Snapshot::PathCell &pc = f.pc;
		const std::vector<float> &carved = f.carved;
		std::vector<sc::PathHit> tmp;
		bool any = false, moved = false;
		auto slope_at = [&](int i, int j) { // degrees, central differences (one-sided at a hole)
			const float c0 = carved[(size_t)(j + 1) * m + i + 1];
			auto h = [&](int ii, int jj) { const float v = carved[(size_t)(jj + 1) * m + ii + 1]; return std::isnan(v) ? c0 : v; };
			const float gx = (h(i + 1, j) - h(i - 1, j)) / (2.f * vs), gz = (h(i, j + 1) - h(i, j - 1)) / (2.f * vs);
			return std::atan(std::sqrt(gx * gx + gz * gz)) * 57.29578f;
		};
		for (int j = 0; j < n; j++)
			for (int i = 0; i < n; i++) {
				const int k = j * n + i;
				if (std::isnan(carved[(size_t)(j + 1) * m + i + 1])) continue;
				const float x = (c.first * n + i) * vs, z = (c.second * n + j) * vs;
				const float keep = r_snap.protect.empty() ? 1.f : 1.f - r_snap.ground_scene_protect_factor(x, z);
				sc::PathField::PairPaint pp;
				own->paint_pair(x, z, sides ? slope_at(i, j) : 0.f, vs, pp, tmp, carved[(size_t)(j + 1) * m + i + 1]);
				if (pp.over >= 0 && pp.cover * keep >= 1.f / 255.f) {
					pc.tex[k] = pp.over;
					// protected ground keeps what it had: the paint fades out there, and so does the path's base
					pc.blend[k] = pp.base >= 0 ? (keep >= 0.999f ? pp.blend : pp.blend * keep) : pp.blend * keep;
					pc.base[k] = keep >= 0.999f ? pp.base : -1;
					pc.painted = true;
				}
				for (const sc::LakeDef &L : lakes) { // the bed and the shore: over what a river paints there
					if (L.bed_texture < 0) continue;
					const float cover = L.paint(L.shape->at(x, z), x, z) * keep;
					if (cover < 1.f / 255.f) continue;
					if (pc.tex[k] >= 0 && keep >= 0.999f && cover < 1.f) { // into the river's own texture, not into the ground under it
						const int under = pc.blend[k] >= 0.5f ? pc.tex[k] : pc.base[k];
						if (under >= 0) {
							pc.tex[k] = L.bed_texture;
							pc.blend[k] = cover;
							pc.base[k] = under;
							continue;
						}
					}
					if (pc.tex[k] >= 0 && pc.blend[k] > cover) continue;
					pc.tex[k] = L.bed_texture;
					pc.blend[k] = cover;
					pc.base[k] = -1;
					pc.painted = true;
				}
				moved = moved || pc.delta[k] != 0.f;
				any = any || pc.delta[k] != 0.f || pc.tex[k] >= 0;
			}
		pc.moved = moved;
		f.any = any;
	});
	for (NewCell &f : fresh) // (not before: the cells around it read it)
		if (f.any) f.kept->cell = std::make_shared<const Snapshot::PathCell>(std::move(f.pc));
	for (const auto &kv : kept) use(kv.first, sc::TerrainView::floor_div(kv.first.first, per), sc::TerrainView::floor_div(kv.first.second, per), kv.second.cell);
	path_cells_kept.swap(kept);
}

// The changes to take off Terrain3D's maps to get this node's starting ground: its own and the later nodes' (F1, D2).
void TerrainScatter::own_changes(std::vector<const sc::DeltaStore *> &r_subtract, std::vector<const sc::PaintStore *> &r_unpaint) {
	const std::vector<TerrainScatter *> st = get_stack();
	bool mine = st.empty();
	for (TerrainScatter *ts : st) {
		if (ts == this) mine = true;
		if (mine) {
			const sc::DeltaStore &d = ts->terrain_delta();
			if (!d.empty()) r_subtract.push_back(&d);
			const sc::PaintStore &pp = ts->terrain_paint();
			if (!pp.empty()) r_unpaint.push_back(&pp);
		}
	}
	if (st.empty() && !terrain_delta().empty()) r_subtract.push_back(&delta);
	if (st.empty() && !terrain_paint().empty()) r_unpaint.push_back(&paint);
}

std::shared_ptr<TerrainScatter::Snapshot> TerrainScatter::build_snapshot(bool p_with_terrain, bool p_async) {
	Object *terrain = get_terrain();
	Object *data = get_data(terrain);
	if (!terrain || !data) {
		UtilityFunctions::push_error("TerrainScatter: terrain_path must point to a Terrain3D node with data.");
		return nullptr;
	}
	if (terrain_changes_seen()) { // P2: paint strokes kept in a file that isn't there: change nothing rather than undo them
		for (TerrainArea *v : find_volumes()) {
			if (v->load_strokes_file()) continue;
			if (!strokes_missing_warned) {
				strokes_missing_warned = true;
				UtilityFunctions::push_warning(String("TerrainScatter: the paint strokes of '") + String(v->get_name()) + "' are kept in '" + get_strokes_path(v->get_area_uid()) +
						"', which could not be read. Nothing is scattered or changed until it is back (or data_directory points at the folder that has it).");
			}
			return nullptr;
		}
	}
	if (p_with_terrain && !stream_build) finish_ground_job(); // (waits when it still runs)
	auto snap = std::make_shared<Snapshot>();
	snap->density_scale = use_preview && !stream_build ? preview_density : 1.f;
	snap->region_size = (int)(int64_t)terrain->call("get_region_size");
	snap->vertex_spacing = (float)(double)terrain->call("get_vertex_spacing");
	snap->terrain.region_size = snap->region_size;
	snap->terrain.vertex_spacing = snap->vertex_spacing;
	Variant assets_v = terrain->call("get_assets");
	Object *assets = assets_v;
	{ // texture override masks: which names layers can use (mask_group)
		rule_name_set.clear();
		for (const String &n : baked_rule_names()) rule_name_set.insert(n); // layers see the last bake

	}

	// Volumes: positive ones define where to scatter, negative ones cut holes.
	std::vector<TerrainArea *> pos, neg, patches;
	size_t total_volumes = 0;
	for (TerrainArea *v : find_volumes()) {
		if (v->is_sculpt()) continue; // E1
		total_volumes++;
		if (!v->get_enabled()) continue;
		if (v->is_scatter()) pos.push_back(v);
		else if (v->is_patch()) patches.push_back(v);
		else if (v->is_hole()) neg.push_back(v); // D5: protect areas only cut holes with also_block_scatter
	}
	std::vector<std::shared_ptr<const sc::Mask>> holes;
	for (TerrainArea *v : neg) {
		const sc::EdgeShape es = edge_shape_of(v, true);
		auto m = mask_from_volume(v, 0.f, false, &es);
		if (!m) continue;
		area_layer_masks(v, m, String(), -1, true, &holes, &snap->layer_holes);
	}
	// Patch: a hole over edge_falloff for what it replaces, the mirror of its own scene's fade-in, so the two cross-fade.
	// It cuts every scene but its own and later patches' (index = tree order).
	std::vector<std::pair<std::shared_ptr<const sc::Mask>, int>> patch_cuts; // for all layers
	for (int k = 0; k < (int)patches.size(); k++) {
		auto m = mask_from_volume(patches[k], patches[k]->get_edge_falloff());
		if (!m) continue;
		std::vector<std::shared_ptr<const sc::Mask>> all;
		area_layer_masks(patches[k], m, String(), k, true, &all, &snap->layer_holes);
		for (auto &am : all) patch_cuts.push_back({ am, k });
	}
	if (terrain_changes_seen()) snap->protect = collect_protect_masks(terrain, &snap->protect_all, &snap->layer_protect, &snap->protect_ground); // D5: from every node on the terrain

	auto add_scene = [&](const Ref<ScatterProfile> &prof, std::shared_ptr<const sc::Mask> region, int p_patch, TerrainArea *p_area,
							 std::shared_ptr<const sc::PathDef> p_along = nullptr) {
		if (prof.is_null()) {
			if (!quiet_build) UtilityFunctions::push_error("TerrainScatter: no ScatterProfile assigned (on the node or on the volume).");
			return;
		}
		auto vs = std::make_unique<VolumeScene>();
		vs->patch = p_patch;
		vs->scene.terrain = &snap->terrain;
		vs->scene.region = region;
		vs->scene.holes = holes;
		for (const auto &pc : patch_cuts)
			if (p_patch < pc.second) vs->scene.holes.push_back(pc.first);
		vs->scene.protect = snap->protect_all;
		if (build_layers(*snap, assets, prof, *vs, p_area)) {
			if (p_along) { // 1.1: a path's own profile: every layer along that path, in a strip around it
				float reach = 0.f;
				for (sc::LayerParams &L : vs->scene.layers) {
					L.along = p_along;
					L.make_strip(); // layers that fill the path's area
					reach = std::max(reach, L.along_reach() + (L.path_fill ? 0.f : 0.5f * L.path_jitter * L.path_spacing));
				}
				if (TerrainPath *pth = Object::cast_to<TerrainPath>(p_area); pth && pth->has_layer_zones()) {
					PathZones zones(*pth);
					for (sc::LayerParams &L : vs->scene.layers) {
						if (L.path_zone.empty()) continue;
						L.along_zoned = true;
						for (int side = 0; side < 3; side++) L.along_on[side] = pth->layer_zone_parts(zones, String::utf8(L.path_zone.c_str()), side + 1);
					}
					if (!stream_build) pth->note_layer_zones(zones);
				}
				vs->scene.region = sc::build_corridor_mask(*p_along, reach + 1.f);
				if (!vs->scene.region) return;
			}
			if (stream_build) { // S1: only scenes that draw something
				bool any = false;
				for (const sc::LayerParams &L : vs->scene.layers) any = any || L.emit;
				if (!any) return;
			}
			snap->any_influence = snap->any_influence || vs->scene.has_influence();
			snap->any_paint = snap->any_paint || vs->scene.has_paint();
			snap->volumes.push_back(std::move(vs));
		}
	};

	(void)total_volumes;
	{ // Phase 4 A1: every Scatter area brings its own profile; one without scatters nothing (its warning says so)
		for (TerrainArea *v : pos) {
			Ref<ScatterProfile> prof = v->get_profile();
			if (prof.is_null()) continue;
			auto m = mask_from_volume(v, v->get_edge_falloff(), true); // N5: keeps the distance to the outline
			if (!m) {
				if (!quiet_build) UtilityFunctions::push_warning("TerrainScatter: volume '", v->get_name(), "' needs at least 3 curve points.");
				continue;
			}
			add_scene(prof, m, -1, v);
		}
	}
	for (int k = 0; k < (int)patches.size(); k++) {
		TerrainArea *v = patches[k];
		const Ref<ScatterProfile> prof = v->get_profile();
		if (prof.is_null()) continue; // no profile: only cuts (the area's warning says so)
		auto m = mask_from_volume(v, v->get_edge_falloff(), true);
		if (m) add_scene(prof, m, k, v);
	}

	// 1.1: every enabled path with a profile places its layers along itself
	for (TerrainPath *pth : find_paths()) {
		if (!pth->get_enabled()) continue;
		const Ref<ScatterProfile> prof = pth->get_profile();
		if (prof.is_null()) continue;
		auto def = std::make_shared<sc::PathDef>();
		if (!build_path_def(pth, nullptr, *def)) continue;
		def->update_arc();
		add_scene(prof, nullptr, -1, pth, def);
	}

	// A4: every mesh id this node can own goes into the snapshot even when no volume scene is valid (disabled volume,
	// fewer than 3 points, volume removed). A batch without scenes then writes empty cells, which clears the old footprint
	// instead of being dropped.
	{
		const std::set<int> mine = owned_mesh_ids();
		std::vector<int> owned(mine.begin(), mine.end());
		for (int id : extra_clear_ids) owned.push_back(id); // D7: if another node still uses it, its part is merged back in
		for (int id : owned) {
			if (std::find(snap->mesh_ids.begin(), snap->mesh_ids.end(), id) != snap->mesh_ids.end()) continue;
			float offset = 0.f;
			if (assets) {
				Ref<Resource> ma = assets->call("get_mesh_asset", id);
				if (ma.is_null()) continue; // not a valid asset, nothing to clear
				offset = (float)(double)ma->call("get_height_offset");
			}
			snap->mesh_ids.push_back(id);
			snap->mesh_height_offset.push_back(offset);
		}
	}

	if (!quiet_build && !stream_build) add_partner_scenes(*snap); // D7 shared meshes (not while building for another node: no recursion)

	if (p_with_terrain && stream_build) {
		build_stream_terrain(*snap, data); // S1: the terrain as it is now (scatter_stream.cpp)
		// texture override masks of streamed layers: worked out on the finished terrain (the rule words themselves are
		// already in its control map), with their own cache
		// (only when a streamed layer, or a layer it keeps clear of or near, directly or through others, has masks)
		bool masks_streamed = false;
		for (const auto &vs : snap->volumes) {
			const std::vector<sc::LayerParams> &ls = vs->scene.layers;
			std::vector<bool> used(ls.size(), false);
			for (int i = (int)ls.size() - 1; i >= 0; i--) { // rule targets come before the layers that use them
				used[i] = used[i] || ls[i].emit;
				if (!used[i]) continue;
				masks_streamed = masks_streamed || !ls[i].rule_masks.empty();
				for (const auto &a : ls[i].avoid)
					if (a.layer >= 0 && a.layer < i) used[a.layer] = true;
				for (const auto &a : ls[i].attract)
					if (a.layer >= 0 && a.layer < i) used[a.layer] = true;
			}
		}
		if (masks_streamed && !snap->mask_groups.empty() && rules_active()) build_rule_words(snap, terrain, stream_rule_regions, false);
		else stream_rule_regions.clear();
	} else if (p_with_terrain) {
		// F1: this node starts from Terrain3D's heights minus its own delta and the deltas of the nodes after it in the
		// stack (your terrain + the changes of the nodes before it).
		std::vector<const sc::DeltaStore *> subtract;
		std::vector<const sc::PaintStore *> unpaint; // D2: the same for paint (filters see your painting, not the plugin's)
		own_changes(subtract, unpaint);
		// D3: this node's paths are carved into the copy below, so its objects stand on the carved terrain
		std::vector<TerrainPath *> own_paths;
		if (terrain_changes_seen()) {
			for (TerrainPath *pth : find_paths())
				if (pth->get_enabled()) own_paths.push_back(pth);
		}
		std::vector<TerrainArea *> sculpts; // E1
		if (terrain_changes_seen()) sculpts = find_sculpts();
		snap->own_sculpt = !sculpts.empty();
		refresh_ground(data, snap->region_size, subtract, unpaint);
		use_ground(*snap, false);
		std::vector<SculptDesc> before, after;
		for (TerrainArea *v : sculpts)
			if (v->sculpt_order() != 1) before.push_back(sculpt_desc(v, *snap, data));
		if (!apply_sculpts_before(snap, before, p_async)) return nullptr;
		build_paths(*snap, own_paths);
		for (TerrainArea *v : sculpts)
			if (v->sculpt_order() == 1) after.push_back(sculpt_desc(v, *snap, data));
		if (!after.empty()) {
			build_sculpt(*snap, after, true);
			for (const SculptDesc &d : after)
				if (TerrainArea *v = Object::cast_to<TerrainArea>(UtilityFunctions::instance_from_id((int64_t)d.area_id))) v->sculpt_cache = d.cache;
		}
	}
	return finish_snapshot(snap, terrain, p_with_terrain, p_async) ? snap : nullptr;
}

// The rest of build_snapshot, once the ground is as it ends up. False: the texture overrides are being worked out in the
// background; when they are done this is called again (GroundJob::resume), or the snapshot is built again.
bool TerrainScatter::finish_snapshot(const std::shared_ptr<Snapshot> &snap, Object *terrain, bool p_with_terrain, bool p_async) {
	if (p_with_terrain && !stream_build) {
		snap->hash_regions();
		if (rules_active()) {
			// the layers' texture filters see the rule textures like your own painting (only worked into the snapshot's copy
			// of the control map when a layer has a texture filter)
			bool rules_to_layers = false;
			for (const auto &vs : snap->volumes)
				for (const sc::LayerParams &L : vs->scene.layers) rules_to_layers = rules_to_layers || !L.allowed_tex.empty() || !L.forbidden_tex.empty();
			if (!build_rule_words(snap, terrain, rule_regions, p_async)) return false; // on the ground as it ends up (paths and sculpt areas carved in)
			if (rules_to_layers) {
				const size_t np = (size_t)snap->region_size * snap->region_size;
				for (const auto &kv : snap->rule_words) {
					const auto rit = snap->terrain.regions.find(sc::TerrainView::key(kv.first.first, kv.first.second));
					if (rit == snap->terrain.regions.end() || !rit->second.control || !kv.second) continue;
					const uint16_t *rw = kv.second->data();
					uint32_t *cw = nullptr;
					for (size_t k = 0; k < np; k++) {
						if (rw[k] == sc::ctl::RULE_NONE || !sc::ctl::is_auto(cw ? cw[k] : rit->second.control[k])) continue;
						if (!cw) cw = snap->control_rw(kv.first.first, kv.first.second);
						cw[k] = sc::ctl::rule_apply(cw[k], rw[k]);
					}
				}
			}
		}
	}
	if (p_async) ground_retries = 0;
	snap->ground_scene.terrain = &snap->terrain;
	snap->ground_scene.protect = snap->protect_ground;
	if (p_with_terrain) assign_cache_keys(*snap); // S2
	if (!stream_build) last_dirty_margin = snap->dirty_margin;
	return true;
}

// S2: the layers other layers need (rule targets, shade casters, mounds and paint) and the light ones get a cache key:
// a hash of the scene (terrain, area, holes, protect areas, paths) and of their own and every earlier layer's
// parameters. Equal keys mean equal results, so cells, batches and later edits share them through layer_cache.
void TerrainScatter::assign_cache_keys(Snapshot &r_snap) {
	// heights and holes for every layer; the texture fields only from the first layer with a texture filter on (they
	// hold what texture overrides and paint wrote, which changes on every rule edit while no other layer reads it)
	r_snap.hash_regions();
	const uint64_t terrain_hash = sc::hash_terrain(r_snap.terrain, false);
	uint64_t texture_hash = 0; // worked out once, when a layer needs it
	auto textures = [&]() {
		if (texture_hash == 0) texture_hash = sc::splitmix64(sc::hash_terrain(r_snap.terrain, true) | 1u);
		return texture_hash;
	};
	std::set<uint64_t> live;
	auto do_scene = [&](sc::Scene &r_scene) {
		r_scene.cache = layer_cache;
		sc::Hasher env;
		env.word(terrain_hash);
		env.i(stream_build ? 1 : 0); // a stream snapshot reads the finished terrain, the normal one the starting terrain
		sc::hash_mask(env, r_scene.region.get());
		env.word(r_scene.holes.size());
		for (const auto &m : r_scene.holes) sc::hash_mask(env, m.get());
		env.word(r_scene.protect.size());
		for (const auto &m : r_scene.protect) sc::hash_mask(env, m.get());
		sc::hash_paths(env, r_scene.paths.get());
		const size_t n = r_scene.layers.size();
		std::vector<bool> needed(n, false);
		for (size_t i = 0; i < n; i++) {
			const sc::LayerParams &L = r_scene.layers[i];
			for (const sc::AvoidRule &a : L.avoid)
				if (a.layer >= 0 && a.layer < (int)n) needed[a.layer] = true;
			for (const sc::AttractRule &a : L.attract)
				if (a.layer >= 0 && a.layer < (int)n) needed[a.layer] = true;
			if (L.light != 0)
				for (size_t j = 0; j < i; j++)
					if (r_scene.layers[j].canopy > 0.f) needed[j] = true;
			if (L.influence.enabled || L.paint.enabled) needed[i] = true;
		}
		uint64_t chain = env.h;
		bool tex_in = false, masks_in = false;
		for (size_t i = 0; i < n; i++) {
			sc::LayerParams &L = r_scene.layers[i];
			if (!tex_in && (!L.allowed_tex.empty() || !L.forbidden_tex.empty())) { // this layer and every later one
				chain = sc::splitmix64(chain ^ textures());
				tex_in = true;
			}
			if (!masks_in && !L.rule_masks.empty()) { // texture override masks: the rules and the ground they were worked out on
				chain = sc::splitmix64(chain ^ r_snap.rule_mask_hash ^ 0x6D61736Bu);
				masks_in = true;
			}
			chain = sc::splitmix64(chain ^ sc::hash_layer(L));
			// dense layers nobody needs are not kept: millions of grass blades would push everything else out
			if (needed[i] || L.density <= 2.f) {
				L.cache_key = chain;
				live.insert(chain);
			} else {
				L.cache_key = 0;
			}
		}
	};
	for (auto &vs : r_snap.volumes) do_scene(vs->scene);
	for (auto &vs : r_snap.partners) do_scene(vs->scene);
	layer_cache->set_live(stream_build ? 1 : 0, live);
}

// S2: which settings changed since the last call, by a fingerprint of every saved property of each layer (rules, curves
// and other sub-resources included). STREAM_ONLY when every changed layer is streamed, is still streamed with the same
// meshes, and every layer that depends on one of them through its rules is a streamed layer of this node too: the stored
// layers can't change, so only the stream is redone. Otherwise the areas and paths that use a changed profile are redone.
uint64_t settings_fingerprint(const Object *p_object, int p_depth, const std::function<bool(const String &)> &p_skip) {
	sc::Hasher h;
	h.str(std::string(p_object->get_class().utf8().get_data()));
	const TypedArray<Dictionary> props = p_object->get_property_list();
	std::function<void(const Variant &)> add = [&](const Variant &v) {
		if (v.get_type() == Variant::OBJECT) {
			const Object *o = v;
			if (o && p_depth < 6 && o->is_class("Resource") && !o->is_class("PackedScene") && !o->is_class("Mesh") && !o->is_class("Texture"))
				h.word(settings_fingerprint(o, p_depth + 1));
			else
				h.word(o ? o->get_instance_id() : 0);
		} else if (v.get_type() == Variant::ARRAY) {
			const Array a = v;
			h.word(a.size());
			for (int i = 0; i < a.size(); i++) add(a[i]);
		} else {
			h.word(v.hash());
		}
	};
	for (int i = 0; i < props.size(); i++) {
		const Dictionary p = props[i];
		const int usage = p["usage"];
		const String name = p["name"];
		if (!(usage & PROPERTY_USAGE_STORAGE) && name != "isolate") continue;
		if (name == "resource_path" || name == "resource_name" || name == "resource_local_to_scene" || name == "collision" || (p_skip && p_skip(name))) continue;
		h.str(std::string(name.utf8().get_data()));
		add(p_object->get(name));
	}
	return h.h;
}

TerrainScatter::SettingsScope TerrainScatter::settings_change_scope() {
	std::map<uint64_t, SettingsLayer> layers_now;
	std::map<uint64_t, SettingsProfile> profiles_now;
	std::map<uint64_t, std::vector<uint64_t>> layers_of;
	std::vector<Ref<ScatterLayer>> mine;
	auto take = [&](const Ref<ScatterProfile> &p_prof) {
		if (p_prof.is_null() || profiles_now.count(p_prof->get_instance_id())) return;
		sc::Hasher ph;
		SettingsProfile &sp = profiles_now[p_prof->get_instance_id()];
		ph.i(p_prof->get_global_seed());
		const Array ls = p_prof->get_layers();
		for (int i = 0; i < ls.size(); i++) {
			Ref<ScatterLayer> l = ls[i];
			ph.word(l.is_valid() ? l->get_instance_id() : 0);
			if (l.is_null()) continue;
			layers_of[p_prof->get_instance_id()].push_back(l->get_instance_id());
			sp.ground = sp.ground || l->get_terrain_influence().is_valid() || l->get_ground_paint().is_valid();
			if (layers_now.count(l->get_instance_id())) continue;
			SettingsLayer st;
			st.fp = settings_fingerprint(l.ptr(), 0);
			st.stream = l->get_stream_near_camera() && l->get_enabled();
			st.mesh_ids = l->get_mesh_ids();
			layers_now[l->get_instance_id()] = st;
			mine.push_back(l);
		}
		sp.fp = ph.h;
	};
	take(profile);
	for (TerrainArea *v : find_shapes()) take(v->get_profile());
	const bool known = settings_known;
	const std::map<uint64_t, SettingsLayer> layers_before = std::move(settings_layers);
	const std::map<uint64_t, SettingsProfile> profiles_before = std::move(settings_profiles);
	settings_known = true;
	settings_profiles = profiles_now;
	settings_layers = layers_now;
	settings_changed.clear();
	if (!known) return SettingsScope::ALL;

	bool same_layers = true; // the profiles hold the same layers, so only settings of layers differ
	for (const auto &kv : profiles_now) {
		const auto was = profiles_before.find(kv.first);
		bool changed = was == profiles_before.end() || was->second.fp != kv.second.fp;
		if (changed) same_layers = false;
		for (uint64_t id : layers_of[kv.first]) {
			const auto l = layers_before.find(id);
			if (l == layers_before.end()) same_layers = false;
			changed = changed || l == layers_before.end() || l->second.fp != layers_now[id].fp;
		}
		if (!changed) continue;
		settings_changed.insert(kv.first);
		// how far its mounds and paint reached isn't known before the first snapshot
		if (last_dirty_margin < 0.f && was != profiles_before.end() && was->second.ground) return SettingsScope::ALL;
	}
	if (settings_changed.empty()) return SettingsScope::NOTHING;
	return same_layers && settings_stream_only(mine, layers_before) ? SettingsScope::STREAM_ONLY : SettingsScope::PROFILES;
}

bool TerrainScatter::settings_stream_only(const std::vector<Ref<ScatterLayer>> &p_mine, const std::map<uint64_t, SettingsLayer> &p_before) const {
	std::set<String> changed; // layer names
	for (const Ref<ScatterLayer> &l : p_mine) {
		const SettingsLayer &now = settings_layers.at(l->get_instance_id());
		auto it = p_before.find(l->get_instance_id());
		if (it == p_before.end()) return false;
		if (it->second.fp == now.fp) continue;
		if (!now.stream || !it->second.stream || it->second.mesh_ids != now.mesh_ids) return false;
		changed.insert(l->get_layer_name());
	}
	if (changed.empty()) return false;
	auto last_slice = [](const String &n) { return n.get_slice("/", n.get_slice_count("/") - 1); };
	// layers whose rules point at a changed one change too: they must be streamed layers of this node
	for (bool grew = true; grew;) {
		grew = false;
		for (const Ref<ScatterLayer> &l : p_mine) {
			if (changed.count(l->get_layer_name())) continue;
			for (const Ref<ScatterRule> &r : l->get_rules()) {
				if (!changed.count(last_slice(r->get_layer_name()))) continue;
				if (!settings_layers.at(l->get_instance_id()).stream) return false;
				changed.insert(l->get_layer_name());
				grew = true;
				break;
			}
		}
	}
	for (TerrainScatter *ts : nodes_on_terrain(get_terrain(), this)) { // D7: later nodes may point at this node's layers
		std::vector<Ref<ScatterProfile>> profs{ ts->get_profile() };
		for (TerrainArea *v : ts->find_shapes()) profs.push_back(v->get_profile());
		for (const Ref<ScatterProfile> &p : profs) {
			if (p.is_null()) continue;
			const Array ls = p->get_layers();
			for (int i = 0; i < ls.size(); i++) {
				Ref<ScatterLayer> l = ls[i];
				if (l.is_null()) continue;
				for (const Ref<ScatterRule> &r : l->get_rules()) {
					const String n = r->get_layer_name();
					if (n.contains("/") && n.get_slice("/", 0) == String(get_name()) && changed.count(last_slice(n))) return false;
				}
			}
		}
	}
	return true;
}

// S2: closest to the camera first, so what you look at updates first (Terrain3D's camera: the editor's or the game's).
std::vector<std::pair<int, int>> TerrainScatter::nearest_first(const std::set<std::pair<int, int>> &p_cells) const {
	std::vector<std::pair<int, int>> out(p_cells.begin(), p_cells.end());
	Object *terrain = get_terrain();
	Camera3D *cam = terrain ? Object::cast_to<Camera3D>((Object *)terrain->call("get_camera")) : nullptr;
	if (!cam || !cam->is_inside_tree() || out.size() < 2) return out;
	const Vector3 p = cam->get_global_position();
	const float cs = T3D_CELL * (float)(double)terrain->call("get_vertex_spacing");
	auto d2 = [&](const std::pair<int, int> &c) {
		const float dx = (c.first + 0.5f) * cs - p.x, dz = (c.second + 0.5f) * cs - p.z;
		return dx * dx + dz * dz;
	};
	// Region by region, the nearest first: writing into a region's maps costs the whole region (its textures go to the
	// GPU again), however few of its cells changed, so its cells are done together.
	const int per = std::max(1, (int)(int64_t)terrain->call("get_region_size") / T3D_CELL);
	auto region_of = [&](const std::pair<int, int> &c) { return std::make_pair(sc::TerrainView::floor_div(c.first, per), sc::TerrainView::floor_div(c.second, per)); };
	std::map<std::pair<int, int>, float> nearest;
	for (const auto &c : out) {
		const auto it = nearest.emplace(region_of(c), d2(c)).first;
		it->second = std::min(it->second, d2(c));
	}
	struct Item {
		float region, cell;
		std::pair<int, int> loc, c;
	};
	std::vector<Item> items;
	items.reserve(out.size());
	for (const auto &c : out) {
		const auto r = region_of(c);
		items.push_back({ nearest[r], d2(c), r, c });
	}
	std::sort(items.begin(), items.end(), [](const Item &a, const Item &b) { return std::tie(a.region, a.loc, a.cell, a.c) < std::tie(b.region, b.loc, b.cell, b.c); });
	for (size_t i = 0; i < items.size(); i++) out[i] = items[i].c;
	return out;
}

// ------------------------------------------------------------------ queueing
void TerrainScatter::queue_cell(int cx, int cz, bool p_rules_only) {
	auto key = std::make_pair(cx, cz);
	queue_serial++; // S2: new work: the next batch takes a fresh snapshot
	if (pending_set.insert(key).second) {
		pending.push_back(Vector2i(cx, cz));
		run_total_cells++;
		if (p_rules_only) pending_rules_only.insert(key);
	} else if (!p_rules_only) {
		pending_rules_only.erase(key); // queued as rules-only before: now it is done in full
	}
}

void TerrainScatter::queue_rect(float x0, float z0, float x1, float z1) {
	Object *terrain = get_terrain();
	if (!terrain) return;
	const float cs = T3D_CELL * (float)(double)terrain->call("get_vertex_spacing");
	int cx0 = (int)Math::floor(x0 / cs), cx1 = (int)Math::floor(x1 / cs);
	int cz0 = (int)Math::floor(z0 / cs), cz1 = (int)Math::floor(z1 / cs);
	if ((int64_t)(cx1 - cx0 + 1) * (cz1 - cz0 + 1) > 4000000) {
		UtilityFunctions::push_error("TerrainScatter: area too large.");
		return;
	}
	begin_run_if_idle(pending.empty() && !batch, run_start_usec, run_instances);
	for (int cz = cz0; cz <= cz1; cz++)
		for (int cx = cx0; cx <= cx1; cx++) queue_cell(cx, cz);
}

void TerrainScatter::scatter_all() { scatter_all_impl(false); }
void TerrainScatter::scatter_all_overwriting() { scatter_all_impl(true); }

void TerrainScatter::scatter_all_impl(bool p_confirmed) {
	if (refuse_writes()) return;
	Object *terrain = get_terrain();
	Object *data = get_data(terrain);
	if (!data) {
		UtilityFunctions::push_error("TerrainScatter: terrain_path must point to a Terrain3D node.");
		return;
	}
	connect_terrain();
	connect_volumes();
	use_preview = false; // an explicit scatter is always full density
	preview_cells.clear();
	change_streak = 0;
	{
		// one-line-per-volume diagnostics so it is obvious what the scatter sees
		std::vector<TerrainArea *> vols = find_volumes();
		int positive = 0;
		for (TerrainArea *v : vols) {
			AABB b = v->get_bounds();
			UtilityFunctions::print("TerrainScatter: volume '", v->get_name(), "' ", v->get_enabled() ? "enabled" : "DISABLED", ", ", v->is_sculpt() ? "PAINT" : v->is_patch() ? "PATCH" : v->is_protect() ? (v->is_hole() ? "PROTECT TERRAIN + hole" : "PROTECT TERRAIN (still scatters, no terrain changes)") : v->is_lake() ? "LAKE" : (v->is_hole() ? "HOLE" : "positive (scatters inside)"),
					", ", v->get_polygon_xz().size(), " outline points, x ", b.position.x, "..", b.position.x + b.size.x, " z ", b.position.z, "..", b.position.z + b.size.z);
			if (v->get_enabled() && (v->is_scatter() || v->is_sculpt() || v->is_patch())) positive++;
		}
		if (vols.empty())
			UtilityFunctions::push_warning("TerrainScatter: no TerrainArea found. Add one as a CHILD of this node. Nothing scattered.");
		else if (positive == 0 && !vols.empty())
			UtilityFunctions::push_warning("TerrainScatter: only hole, protect-terrain or disabled volumes found, so there is nowhere to scatter. Add or enable a Scatter volume.");
	}
	std::shared_ptr<Snapshot> snap = build_snapshot(false);
	if (!snap) return;
	const bool editor = Engine::get_singleton()->is_editor_hint();
	const int rc = snap->region_size / T3D_CELL;
	Array locs = data->call("get_region_locations");

	// 1. work out every cell this run will write (nothing is queued yet, so a cancelled confirmation leaves no trace)
	std::set<std::pair<int, int>> want;
	auto collect_rect = [&](float x0, float z0, float x1, float z1) {
		const float cs = T3D_CELL * snap->vertex_spacing;
		int cx0 = (int)Math::floor(x0 / cs), cx1 = (int)Math::floor(x1 / cs);
		int cz0 = (int)Math::floor(z0 / cs), cz1 = (int)Math::floor(z1 / cs);
		if ((int64_t)(cx1 - cx0 + 1) * (cz1 - cz0 + 1) > 4000000) {
			UtilityFunctions::push_error("TerrainScatter: area too large.");
			return;
		}
		for (int cz = cz0; cz <= cz1; cz++)
			for (int cx = cx0; cx <= cx1; cx++) want.insert({ cx, cz });
	};
	for (const auto &vs : snap->volumes) {
		if (vs->scene.region) {
			// only cells under the volume's outline
			const sc::Mask &m = *vs->scene.region;
			collect_rect(m.x0, m.z0, m.x0 + m.w * m.res, m.z0 + m.h * m.res);
		} else {
			for (int i = 0; i < locs.size(); i++) {
				Vector2i loc = locs[i];
				for (int cz = 0; cz < rc; cz++)
					for (int cx = 0; cx < rc; cx++) want.insert({ loc.x * rc + cx, loc.y * rc + cz });
			}
		}
	}
	// A4: a volume that is now invalid or disabled still has its old footprint to clear (D3: paths too, and their area)
	std::vector<TerrainArea *> all_volumes = find_shapes();
	for (TerrainPath *pth : find_paths()) {
		const AABB b = pth->get_bounds();
		if (b.size != Vector3() && pth->get_enabled()) collect_rect(b.position.x, b.position.z, b.position.x + b.size.x, b.position.z + b.size.z);
	}
	// F1 / D2: cells that hold a terrain change or paint of this node, so changes outside today's shapes are taken back
	for (const auto &kv : terrain_delta().cells) want.insert(kv.first);
	for (const auto &kv : terrain_paint().cells) want.insert(kv.first);
	for (const auto &kv : paint.rule_cells) want.insert(kv.first); // texture overrides (taken back if they are off)
	for (const auto &kv : terrain_color().cells) want.insert(kv.first);
	if (rules_active()) { // texture overrides cover every region
		for (int i = 0; i < locs.size(); i++) {
			const Vector2i l = locs[i];
			for (int cz = 0; cz < rc; cz++)
				for (int cx = 0; cx < rc; cx++) want.insert({ l.x * rc + cx, l.y * rc + cz });
		}
	}
	for (TerrainArea *v : find_sculpts()) { // E1
		const AABB b = v->get_bounds();
		if (b.size != Vector3()) collect_rect(b.position.x, b.position.z, b.position.x + b.size.x, b.position.z + b.size.z);
	}
	for (TerrainArea *v : all_volumes) {
		AABB ob = v->get_baked_bounds();
		if (ob.size != Vector3()) collect_rect(ob.position.x, ob.position.z, ob.position.x + ob.size.x, ob.position.z + ob.size.z);
	}

	// 2. B6: leftovers from earlier runs (a deleted volume, even in an earlier editor session) that no volume covers any more
	int64_t leftover_cells = 0;
	if (editor) {
		load_record();
		if (!snap->volumes.empty()) {
			const std::set<int> owned(snap->mesh_ids.begin(), snap->mesh_ids.end());
			auto covered = [&](int cx, int cz) { return want.count({ cx, cz }) > 0; };
			for (const sc::CellKey &k : record.orphans(owned, rc, covered)) {
				if (want.insert({ k.rx * rc + k.kx, k.rz * rc + k.kz }).second) leftover_cells++;
			}
		} else if (!record.cells.empty()) {
			UtilityFunctions::print("TerrainScatter: the record lists ", (int64_t)record.cells.size(), " earlier cell(s), but there is no valid volume, so none of them were cleared. Use Clear all to remove them.");
		}
	}

	// 3. B6: do not overwrite hand-painted instances without asking
	if (p_confirmed) {
		allow_overwrite = true;
	} else if (editor && !allow_overwrite) {
		int64_t fc = 0, fi = 0;
		count_foreign(want, *snap, fc, fi);
		if (fc > 0) {
			ScatterEditorPlugin *plugin = ScatterEditorPlugin::get_singleton();
			if (plugin) {
				plugin->ask_overwrite(this, fc, fi);
				return; // nothing queued; the dialog calls scatter_all_overwriting() if you confirm
			}
			UtilityFunctions::push_warning(String("TerrainScatter: overwriting ") + String::num_int64(fc) + " cell(s) with " + String::num_int64(fi) + " instance(s) that this scatter did not write (hand-painted?). Undo is not available without the editor plugin.");
		}
	}

	// 4. go
	begin_recording("Scatter all");
	begin_run_if_idle(pending.empty() && !batch, run_start_usec, run_instances);
	restarted_cells += drop_stale_batch_cells(want); // A1.5: Scatter all redoes them with the current settings
	cascade_dirty(want); // D7
	for (const auto &c : nearest_first(want)) queue_cell(c.first, c.second); // S2
	for (TerrainArea *v : all_volumes) v->set_baked_bounds(v->get_bounds());
	UtilityFunctions::print("TerrainScatter: queued ", (int64_t)pending.size(), " cells", leftover_cells > 0 ? (String(" (") + String::num_int64(leftover_cells) + " of them clear leftovers of removed volumes)") : String(), ".");
}

// B6: how many of the given cells hold instances of an owned mesh id that the record does not explain.
void TerrainScatter::count_foreign(const std::set<std::pair<int, int>> &p_cells, const Snapshot &p_snap, int64_t &r_cells, int64_t &r_instances) {
	r_cells = 0;
	r_instances = 0;
	Object *terrain = get_terrain();
	Object *data = get_data(terrain);
	if (!data) return;
	const int rc = p_snap.region_size / T3D_CELL;
	std::map<std::pair<int, int>, Dictionary> cache; // region -> its instances
	for (const auto &c : p_cells) {
		const int rx = sc::TerrainView::floor_div(c.first, rc), rz = sc::TerrainView::floor_div(c.second, rc);
		const auto rkey = std::make_pair(rx, rz);
		auto it = cache.find(rkey);
		if (it == cache.end()) {
			Ref<Resource> region = data->call("get_region", Vector2i(rx, rz));
			Dictionary d;
			if (region.is_valid()) d = region->call("get_instances");
			it = cache.emplace(rkey, d).first;
		}
		Dictionary inst = it->second;
		if (inst.is_empty()) continue;
		const Vector2i key(sc::TerrainView::posmod(c.first, rc), sc::TerrainView::posmod(c.second, rc));
		bool foreign = false;
		for (int mid : p_snap.mesh_ids) {
			if (!inst.has(mid)) continue;
			Dictionary md = inst[mid];
			if (!md.has(key)) continue;
			Array t = md[key];
			if (t.is_empty()) continue;
			Array xa = t[0];
			sc::CellKey ck;
			ck.mid = mid; ck.rx = rx; ck.rz = rz; ck.kx = key.x; ck.kz = key.y;
			if (record.classify(ck, (int)xa.size()) == sc::CellState::Foreign) {
				foreign = true;
				r_instances += xa.size();
			}
		}
		if (foreign) r_cells++;
	}
}

void TerrainScatter::scatter_area(const AABB &p_area) {
	if (refuse_writes()) return;
	std::shared_ptr<Snapshot> s = build_snapshot(false);
	float m = s ? s->dirty_margin : 0.f;
	queue_rect(p_area.position.x - m, p_area.position.z - m, p_area.position.x + p_area.size.x + m, p_area.position.z + p_area.size.z + m);
}

void TerrainScatter::clear_all() {
	if (refuse_writes()) return;
	Object *terrain = get_terrain();
	if (!terrain) return;
	if (is_busy()) cancel_run(); // a running batch would keep writing after the clear
	// every mesh id any layer (node profile or volume profile) owns
	std::vector<int> ids;
	PackedStringArray kept_shared;
	for (int id : owned_mesh_ids()) {
		// D7: a mesh another node also uses stays: clearing it would take that node's instances too, and the nodes merge
		// each other's part back in on their next update anyway. Take it out of this node's layers to remove this part.
		const std::vector<TerrainScatter *> users = partners_using(id);
		if (users.empty()) ids.push_back(id);
		else kept_shared.push_back(String::num_int64(id) + " (also used by '" + String(users[0]->get_name()) + "')");
	}
	if (!kept_shared.is_empty()) UtilityFunctions::print("TerrainScatter: Clear all left shared mesh(es) alone: ", String(", ").join(kept_shared), ".");
	std::sort(ids.begin(), ids.end());
	ids.erase(std::unique(ids.begin(), ids.end()), ids.end());
	Variant iv = terrain->call("get_instancer");
	Object *instancer = iv;
	if (!instancer) return;
	pending.clear();
	pending_set.clear();
	pending_rules_only.clear();
	reset_progress();
	use_preview = false;
	preview_cells.clear();

	const bool editor = Engine::get_singleton()->is_editor_hint();
	if (editor) {
		// B6: keep a before-image of every cell that is about to be emptied, so Ctrl+Z brings it back
		load_record();
		begin_recording("Clear all");
		recorder.stream_cleared_before = stream_cleared;
		Object *data = get_data(terrain);
		if (data && recorder.active) {
			Array locs = data->call("get_region_locations");
			for (int i = 0; i < locs.size(); i++) {
				Vector2i loc = locs[i];
				Ref<Resource> region = data->call("get_region", loc);
				if (region.is_null()) continue;
				Dictionary inst = region->call("get_instances");
				for (int id : ids) {
					if (!inst.has(id)) continue;
					Dictionary md = inst[id];
					Array keys = md.keys();
					for (int k = 0; k < keys.size(); k++) {
						Vector2i kv = keys[k];
						Array t = md[kv];
						if (t.is_empty()) continue;
						Array xa = t[0];
						if (xa.is_empty()) continue;
						sc::CellKey ck;
						ck.mid = id; ck.rx = loc.x; ck.rz = loc.y; ck.kx = kv.x; ck.kz = kv.y;
						note_before(ck, t, (int)xa.size());
					}
				}
			}
		}
	}
	for (int id : ids) {
		instancer->call("clear_by_mesh", id);
		if (editor) record.erase_mesh(id);
	}
	if (editor) record_dirty = true;
	// F1: and this node's terrain changes (part of the same undo step; a game leaves the terrain as saved)
	if (terrain_writes_allowed() && !terrain_delta().empty()) {
		static const std::vector<float> zeros(sc::DeltaStore::PIXELS, 0.f);
		const int rs = (int)(int64_t)terrain->call("get_region_size");
		std::vector<std::pair<int, int>> keys;
		for (const auto &kv : delta.cells) keys.push_back(kv.first);
		for (const auto &k : keys) write_delta_cell(k.first, k.second, zeros.data(), rs);
	}
	if (terrain_writes_allowed() && !terrain_paint().empty()) { // D2
		const int rs = (int)(int64_t)terrain->call("get_region_size");
		std::set<std::pair<int, int>> keys; // paint and texture overrides
		paint.cell_keys(keys);
		for (const auto &k : keys) queue_paint_cell(k.first, k.second, nullptr, nullptr, rs);
	}
	if (terrain_writes_allowed() && !terrain_color().empty()) { // E1
		const int rs = (int)(int64_t)terrain->call("get_region_size");
		std::vector<std::pair<int, int>> keys;
		for (const auto &kv : color.cells) keys.push_back(kv.first);
		for (const auto &k : keys) queue_color_cell(k.first, k.second, {}, {}, rs);
	}
	flush_ground(terrain);
	// S1: streamed layers are never stored in the terrain, so emptying it leaves them drawn. Hide them too, until the next
	// scatter run (finish_run) brings both back.
	stream_cleared = true;
	stream_clear();
	stream_snap.reset();
	stream_dirty = true;
	end_run_cleanup("");
}

// ------------------------------------------------------------------ B5a: deleting the node removes its scatter
void TerrainScatter::_notification(int p_what) {
	if (p_what == NOTIFICATION_EDITOR_PRE_SAVE) { // 0.9.0: older files into their subfolders, as the scene is saved
		flush_data_files(); // N1: the data files are written with the terrain, never before
		if (!is_read_only()) data_version = wanted_data_version(); // 0.10.0: back to 3 once the rules and their record are gone
		move_legacy_files();
		const String cur = own_scene_path(); // (Save As: still the old name here; checked after the save)
		if (!cur.is_empty()) saved_scene = cur;
		return;
	}
	if (p_what == NOTIFICATION_EDITOR_POST_SAVE) { // Save As: the scene has its new name once the save is done
		callable_mp(this, &TerrainScatter::check_scene_copy).call_deferred(true);
		return;
	}
	if (p_what == NOTIFICATION_EXIT_TREE) { // S1: drawn cells belong to this world
		live_rules_uninstall(); // the terrain shader goes back to Terrain3D's own
		finish_ground_job();
		ground_regions.clear();
		sculpt_stage.reset();
		stream_clear();
		stream_snap.reset();
		stream_dirty = true;
	}
	if (!Engine::get_singleton()->is_editor_hint()) return; // a running game never clears because a node came or went
	if (p_what == NOTIFICATION_EXIT_TREE) {
		if (!clear_on_delete || exit_check_queued) return;
		Object *t = get_terrain(); // still inside the tree during this notification
		exit_terrain_id = t ? (int64_t)t->get_instance_id() : 0;
		if (exit_terrain_id == 0) return;
		exit_check_queued = true;
		call_deferred("_check_removed");
	} else if (p_what == NOTIFICATION_ENTER_TREE) {
		if (removed_cleanup_done) {
			removed_cleanup_done = false;
			call_deferred("_restore_after_removal");
		}
	}
}

// Runs one frame after the node left the tree. A move or re-parent has put it back by now. A scene switch or close takes the
// terrain out of the tree too. What is left is a real delete (editor Delete, cut, a script's remove_child), and the terrain stays.
void TerrainScatter::_check_removed() {
	exit_check_queued = false;
	if (!Engine::get_singleton()->is_editor_hint() || !clear_on_delete || is_inside_tree()) return;
	Node *tn = Object::cast_to<Node>(UtilityFunctions::instance_from_id(exit_terrain_id));
	if (!tn || !tn->is_inside_tree() || !tn->is_class("Terrain3D")) return;
	remove_scattered(tn);
}

// Clears every mesh id this node owns or ever wrote: ids of its profile and its volumes' profiles, ids of volumes removed earlier,
// and every id in the scatter record. Same ownership rule as Clear all: hand-painted instances of those ids go too.
void TerrainScatter::remove_scattered(Object *p_terrain) {
	if (refuse_writes()) return;
	// nothing may keep running or writing for a node that is gone
	wait_for_batch();
	batch.reset();
	pending.clear();
	pending_set.clear();
	pending_rules_only.clear();
	dirty.clear();
	rule_dirty.clear();
	preview_cells.clear();
	use_preview = false;
	change_streak = 0;
	reset_progress();
	recorder = Recorder();
	allow_overwrite = false;
	skipped_foreign_cells = 0;

	exit_cleanup_terrain = p_terrain; // get_terrain() and with it the record path work while the node is outside the tree
	load_record();
	std::vector<int> ids;
	for (int id : owned_mesh_ids()) ids.push_back(id); // D7: not the ids an earlier node owns
	for (const auto &vr : volume_records) ids.insert(ids.end(), vr.second.mesh_ids.begin(), vr.second.mesh_ids.end());
	for (int id : extra_clear_ids) ids.push_back(id);
	for (const auto &kv : record.cells) ids.push_back(kv.first.mid);
	std::sort(ids.begin(), ids.end());
	ids.erase(std::unique(ids.begin(), ids.end()), ids.end());

	// D7: a mesh another node still uses is not wiped (that would take the other node's instances too). Instead the other
	// nodes redo the cells this node wrote; this node is out of the tree, so their merge leaves its part out.
	const std::vector<TerrainScatter *> others = nodes_on_terrain(p_terrain, this);
	const int rc = (int)(int64_t)p_terrain->call("get_region_size") / T3D_CELL;
	int shared_count = 0;
	Variant iv = p_terrain->call("get_instancer");
	Object *instancer = iv;
	if (instancer) {
		for (int id : ids) {
			std::vector<TerrainScatter *> users;
			for (TerrainScatter *o : others) {
				const std::vector<int> oi = o->raw_owned_ids();
				if (std::find(oi.begin(), oi.end(), id) != oi.end()) users.push_back(o);
			}
			if (users.empty()) {
				instancer->call("clear_by_mesh", id);
			} else {
				shared_count++;
				std::set<std::pair<int, int>> cells;
				for (const auto &kv : record.cells) {
					if (kv.first.mid == id) cells.insert({ kv.first.rx * rc + kv.first.kx, kv.first.rz * rc + kv.first.kz });
				}
				for (TerrainScatter *u : users) u->mark_cells_dirty(cells, "a TerrainScatter sharing a mesh was deleted");
			}
			record.erase_mesh(id);
		}
		record_dirty = true;
		save_record();
	}
	if (shared_count > 0) {
		UtilityFunctions::print(String("TerrainScatter: ") + String::num_int64(shared_count) + " of its mesh(es) are shared with other TerrainScatter nodes; they redo those cells without this node's part (needs auto_update on and not paused there).");
	}
	// F1: take this node's terrain changes out; every other node redoes those cells (their starting terrain changed)
	if (!terrain_delta().empty() || !terrain_paint().empty() || !terrain_color().empty()) {
		static const std::vector<float> zeros(sc::DeltaStore::PIXELS, 0.f);
		const int rs = (int)(int64_t)p_terrain->call("get_region_size");
		std::set<std::pair<int, int>> cells, painted;
		for (const auto &kv : delta.cells) cells.insert(kv.first);
		paint.cell_keys(painted); // paint and texture overrides
		for (const auto &k : cells) write_delta_cell(k.first, k.second, zeros.data(), rs);
		for (const auto &k : painted) queue_paint_cell(k.first, k.second, nullptr, nullptr, rs);
		std::set<std::pair<int, int>> colored; // E1
		for (const auto &kv : color.cells) colored.insert(kv.first);
		for (const auto &k : colored) queue_color_cell(k.first, k.second, {}, {}, rs);
		cells.insert(painted.begin(), painted.end());
		cells.insert(colored.begin(), colored.end());
		flush_heights(p_terrain);
		flush_controls(p_terrain);
		flush_colors(p_terrain);
		delta_changed_cells.clear(); // the cascade below covers every other node
		std::set<std::pair<int, int>> ring;
		for (const auto &c : cells)
			for (int dz = -1; dz <= 1; dz++)
				for (int dx = -1; dx <= 1; dx++) ring.insert({ c.first + dx, c.second + dz });
		for (TerrainScatter *o : others) o->mark_cells_dirty(ring, "a TerrainScatter with terrain changes was deleted");
		save_delta();
		save_paint();
		save_color();
	}
	exit_cleanup_terrain = nullptr;
	extra_clear_ids.clear();
	removed_cleanup_done = true;
	request_viewport_redraw();
	UtilityFunctions::print(String("TerrainScatter: '") + String(get_name()) + "' was deleted, removed what it scattered (" + String::num_int64((int64_t)ids.size()) + " mesh id(s)). Ctrl+Z restores the node and scatters again. Save the terrain data to keep the change.");
}

// The node came back (Ctrl+Z on the delete): the instances were removed with it, so scatter again.
void TerrainScatter::_restore_after_removal() {
	if (!is_inside_tree()) return;
	connect_terrain();
	connect_volumes();
	resync_watchers();
	track_volumes();
	refresh_all_warnings();
	if (auto_update) mark_dirty_all("node restored");
}

void TerrainScatter::clear_area(const AABB &p_area) {
	if (refuse_writes()) return;
	Object *terrain = get_terrain();
	Object *data = get_data(terrain);
	std::shared_ptr<Snapshot> s = build_snapshot(false);
	if (!s || !data) return;
	float cs = T3D_CELL * s->vertex_spacing;
	int x0 = (int)Math::floor(p_area.position.x / cs), x1 = (int)Math::floor((p_area.position.x + p_area.size.x) / cs);
	int z0 = (int)Math::floor(p_area.position.z / cs), z1 = (int)Math::floor((p_area.position.z + p_area.size.z) / cs);
	for (int cz = z0; cz <= z1; cz++)
		for (int cx = x0; cx <= x1; cx++) {
			CellParts empty;
			empty.cx = cx;
			empty.cz = cz;
			apply_cell(empty, *s, data);
		}
	flush_touched(terrain);
}

void TerrainScatter::on_maps_edited(const AABB &p_area) {
	ground_revision++;
	if (live.installed) { // live texture overrides: sculpting or painting by hand
		Object *t = get_terrain();
		if (t) {
			const float size = (float)(double)t->call("get_region_size") * (float)(double)t->call("get_vertex_spacing");
			std::set<std::pair<int, int>> regs;
			const int x0 = (int)std::floor(p_area.position.x / size), x1 = (int)std::floor((p_area.position.x + p_area.size.x) / size);
			const int z0 = (int)std::floor(p_area.position.z / size), z1 = (int)std::floor((p_area.position.z + p_area.size.z) / size);
			for (int z = z0; z <= z1; z++)
				for (int x = x0; x <= x1; x++) regs.insert({ x, z });
			live_rules_regions_changed(regs, true);
		}
	}
	// D1: sculpting under a volume moves its ground: put its points back on the surface (no re-scatter, X/Z unchanged)
	if (Engine::get_singleton()->is_editor_hint()) {
		for (TerrainArea *v : find_shapes()) {
			const AABB b = v->get_bounds().grow(2.f);
			if (b.size == Vector3()) continue;
			const bool x = b.position.x <= p_area.position.x + p_area.size.x && p_area.position.x <= b.position.x + b.size.x;
			const bool z = b.position.z <= p_area.position.z + p_area.size.z && p_area.position.z <= b.position.z + b.size.z;
			if (x && z) v->drape_on_terrain();
		}
	}
	if (!auto_update) return;
	// D3: a path's heights come from the terrain along it (smoothed, downhill): sculpting near a path redoes all of it
	for (TerrainPath *pth : find_paths()) {
		const AABB b = pth->get_bounds();
		if (b.size == Vector3()) continue;
		const bool x = b.position.x <= p_area.position.x + p_area.size.x && p_area.position.x <= b.position.x + b.size.x;
		const bool z = b.position.z <= p_area.position.z + p_area.size.z && p_area.position.z <= b.position.z + b.size.z;
		if (x && z && pth->get_height_mode() == 0) mark_cells_dirty(cells_of(b), "terrain sculpted under a path");
	}
	mark_dependents(p_area); // E1: Height, Smooth and Slope strokes that meet the change are worked out again on the new ground
	if (rules_active()) { // texture overrides follow the new ground (slopes and hollows look a little way around)
		Object *terrain = get_terrain();
		const float vs = terrain ? (float)(double)terrain->call("get_vertex_spacing") : 1.f;
		const std::set<std::pair<int, int>> cells = cells_of(p_area.grow(build_rule_set(terrain).shape_reach() + 2.f * vs));
		dirty.insert(cells.begin(), cells.end());
		dirty_timer = debounce_seconds;
	}
	std::shared_ptr<Snapshot> s = build_snapshot(false);
	if (!s || s->volumes.empty()) return;
	float cs = T3D_CELL * s->vertex_spacing;
	float m = s->dirty_margin;
	int x0 = (int)Math::floor((p_area.position.x - m) / cs), x1 = (int)Math::floor((p_area.position.x + p_area.size.x + m) / cs);
	int z0 = (int)Math::floor((p_area.position.z - m) / cs), z1 = (int)Math::floor((p_area.position.z + p_area.size.z + m) / cs);
	for (int cz = z0; cz <= z1; cz++)
		for (int cx = x0; cx <= x1; cx++) dirty.insert({ cx, cz });
	dirty_timer = debounce_seconds;
}

// ------------------------------------------------------------------ batches
// texture overrides: this cell's part of its region's rule words (none when the rules are off)
void TerrainScatter::copy_rule_words(const Snapshot &p_snap, CellParts &r_out) {
	if (p_snap.rule_words.empty()) return;
	const int n = sc::PaintStore::N, per = p_snap.region_size / n;
	const int rx = sc::TerrainView::floor_div(r_out.cx, per), rz = sc::TerrainView::floor_div(r_out.cz, per);
	auto it = p_snap.rule_words.find({ rx, rz });
	if (it == p_snap.rule_words.end()) return;
	const int ox = (r_out.cx - rx * per) * n, oz = (r_out.cz - rz * per) * n;
	r_out.rule.resize(sc::PaintStore::PIXELS);
	for (int y = 0; y < n; y++) memcpy(r_out.rule.data() + y * n, it->second->data() + (size_t)(oz + y) * p_snap.region_size + ox, 2 * n);
}

void TerrainScatter::run_job(int p_index) {
	Batch *b = batch.get();
	CellParts &out = b->results[p_index];
	out.cx = b->cells[p_index].x;
	out.cz = b->cells[p_index].y;
	if (b->stale && b->stale[p_index].load(std::memory_order_relaxed)) return; // A1.5: a newer change will redo this cell
	if (b->rules_only[p_index]) { // texture overrides changed, nothing else: only this cell's rule words
		out.rules_only = true;
		copy_rule_words(*b->snap, out);
		return;
	}
	out.parts.resize(b->snap->volumes.size());
	auto pit = b->snap->path_cells.find({ out.cx, out.cz });
	const Snapshot::PathCell *pathc = pit == b->snap->path_cells.end() ? nullptr : pit->second.get();
	const Snapshot::SculptCell *sculptc = b->snap->sculpt_cell({ out.cx, out.cz }); // E1
	const bool ground = b->snap->any_influence || b->snap->any_paint || b->snap->own_paths || b->snap->own_sculpt;
	std::unique_ptr<sc::CellGround> cg;
	if (ground) cg.reset(new sc::CellGround());
	for (size_t v = 0; v < b->snap->volumes.size(); v++) {
		sc::CellGenerator gen(b->snap->volumes[v]->scene);
		out.parts[v] = gen.generate(out.cx, out.cz);
		const sc::Scene &sc_ = b->snap->volumes[v]->scene;
		if (ground && (sc_.has_influence() || sc_.has_paint())) gen.cell_ground(out.cx, out.cz, *cg); // F1 / D2
	}
	if (ground) {
		out.delta.resize(sc::DeltaStore::PIXELS);
		out.tex.resize(sc::DeltaStore::PIXELS);
		out.blend.resize(sc::DeltaStore::PIXELS);
		sc::finish_cell_ground(b->snap->ground_scene, out.cx, out.cz, *cg, out.delta.data(), out.tex.data(), out.blend.data());
		bool wet_lakes = false;
		for (const sc::LakeDef &L : b->snap->lakes) wet_lakes = wet_lakes || L.wetness > 0.f;
		if (b->snap->wet_paths || wet_lakes) { // river wetness, on the ground as it ends up: the snapshot's terrain holds the carve of the
			// paths and sculpt areas already, out.delta (so far) what objects add
			const int n = sc::DeltaStore::N;
			const float vs = b->snap->vertex_spacing;
			std::vector<sc::PathHit> tmp;
			sc::TerrainView::Cursor cur;
			for (int j = 0; j < n; j++)
				for (int i = 0; i < n; i++) {
					const int k = j * n + i, vx = out.cx * n + i, vz = out.cz * n + j;
					float h;
					if (!b->snap->terrain.vertex_height(vx, vz, h, cur)) continue;
					const float x = vx * vs, z = vz * vs;
					const float keep = b->snap->protect.empty() ? 1.f : 1.f - b->snap->ground_scene_protect_factor(x, z);
					float wet = b->snap->wet_paths ? b->snap->wet_paths->wetness_at(x, z, h + out.delta[k], tmp) : 0.f;
					for (const sc::LakeDef &L : b->snap->lakes)
						if (L.wetness > 0.f) wet = std::max(wet, L.wet(L.shape->at(x, z), h + out.delta[k]));
					const int wv = (int)std::lround(255.f * keep * wet);
					if (wv <= 0) continue;
					if (out.wet.empty()) out.wet.assign(sc::DeltaStore::PIXELS, 0);
					out.wet[k] = (uint8_t)std::min(255, wv);
				}
		}
		if (pathc) { // D3: the path carve comes first (objects already stand on it); object paint wins where it is stronger
			for (int k = 0; k < sc::DeltaStore::PIXELS; k++) {
				out.delta[k] += pathc->delta[k];
				if (sculptc && !sculptc->over_path.empty() && sculptc->over_path[k]) continue;
				if (pathc->tex[k] >= 0 && (out.tex[k] < 0 || out.blend[k] < pathc->blend[k])) {
					out.tex[k] = pathc->tex[k];
					out.blend[k] = pathc->blend[k];
				}
			}
		}
		if (sculptc) { // E1: under everything else
			for (int k = 0; k < sc::DeltaStore::PIXELS; k++) out.delta[k] += sculptc->delta[k];
			out.mask = sculptc->mask;
			out.bits = sculptc->bits;
			out.color_on = sculptc->color_on;
			out.color = sculptc->color;
		}
		if (pathc && !pathc->base.empty()) { // Phase 4: the base texture of the path's texture pair (and out of the autoshader)
			constexpr uint32_t FIELDS = sc::ctl::BASE_MASK | sc::ctl::AUTO_BIT;
			for (int k = 0; k < sc::DeltaStore::PIXELS; k++) {
				if (pathc->base[k] < 0 || out.tex[k] != pathc->tex[k]) continue; // none, or an object's paint took this pixel
				if (sculptc && !sculptc->over_path.empty() && sculptc->over_path[k]) continue;
				if (out.mask.empty()) {
					out.mask.assign(sc::DeltaStore::PIXELS, 0u);
					out.bits.assign(sc::DeltaStore::PIXELS, 0u);
				}
				out.mask[k] |= FIELDS;
				out.bits[k] = (out.bits[k] & ~FIELDS) | ((uint32_t)(pathc->base[k] & 0x1F) << 27);
			}
		}

		out.has_delta = b->snap->any_influence || b->snap->own_paths || b->snap->own_sculpt;
		out.has_paint = b->snap->any_paint || b->snap->own_paths;
	}
	copy_rule_words(*b->snap, out);
	out.partner_parts.resize(b->snap->partners.size()); // D7: the other nodes' part of shared meshes in this cell
	for (size_t v = 0; v < b->snap->partners.size(); v++) {
		sc::CellGenerator gen(b->snap->partners[v]->scene);
		out.partner_parts[v] = gen.generate(out.cx, out.cz);
	}
}

// A1.5: cancel-and-restart. Every batch takes a fresh snapshot of the settings, so queued cells always use the latest
// values; only the batch that is running when a change arrives holds old ones. Its unwritten cells that the change queues
// again are dropped here (workers skip them if not started, the main thread never writes them). Cells outside the change
// keep their results, they are still valid. A cell that is being generated right now finishes; its result is discarded.
int64_t TerrainScatter::drop_stale_batch_cells(const std::set<std::pair<int, int>> &p_cells) {
	if (!batch || !batch->stale || p_cells.empty()) return 0;
	int64_t n = 0;
	for (size_t i = batch->applied; i < batch->cells.size(); i++) {
		if (batch->stale[i].load(std::memory_order_relaxed)) continue;
		if (p_cells.count({ batch->cells[i].x, batch->cells[i].y })) {
			batch->stale[i].store(true, std::memory_order_relaxed);
			n++;
		}
	}
	return n;
}

void TerrainScatter::start_next_batch() {
	if (ground_job && !ground_job_done()) return; // the ground this run needs is being worked out
	if (refuse_writes()) { // data of a newer plugin version: nothing is written (see refuse_writes)
		pending.clear();
		pending_set.clear();
		pending_rules_only.clear();
		reset_progress();
		return;
	}
	if (Engine::get_singleton()->is_editor_hint()) load_record(); // B6: needed before the first cell of any run (live runs included)
	if (terrain_changes_active()) add_needed_regions(); // E1 (the snapshot below then sees them)
	const uint64_t snap_t0 = Time::get_singleton()->get_ticks_usec();
	// S2: a run's cells are queued together, so while nothing new was queued and nothing is waiting to be marked dirty,
	// the settings and the terrain are the ones the last batch used: reuse its snapshot (building one took 70 ms a batch)
	std::shared_ptr<Snapshot> snap;
	// (cells waiting to be marked are redone after this run: while a path is dragged there always are some)
	if (last_batch_snap && last_snap_serial == queue_serial && ((dirty.empty() && rule_dirty.empty()) || paths_moving()) && last_snap_preview == use_preview) {
		snap = last_batch_snap;
	} else {
		if (ground_job && ground_job->resume && ground_job->serial == queue_serial && ground_job->preview == use_preview) {
			snap = ground_job->snap;
			finish_ground_job();
			if (!finish_snapshot(snap, get_terrain(), true, false)) snap.reset();
		} else snap = build_snapshot(true, true);
		if (!snap && ground_job) return; // later, see above
		last_batch_snap = snap;
		last_snap_serial = queue_serial;
		last_snap_preview = use_preview;
	}
	prof_snapshot_us += Time::get_singleton()->get_ticks_usec() - snap_t0;
	prof_batches++;
	if (!snap) {
		UtilityFunctions::push_warning("TerrainScatter: ", (int64_t)pending.size(), " queued cell(s) dropped because the terrain is not available.");
		pending.clear();
		pending_set.clear();
		pending_rules_only.clear();
		reset_progress();
		return;
	}
	if (snap->volumes.empty() && snap->mesh_ids.empty() && terrain_delta().empty() && terrain_paint().empty() && terrain_color().empty() && !snap->own_paths && !snap->own_sculpt && snap->rule_words.empty()) {
		// nothing to scatter, no owned mesh id to clear and no terrain change to take back (F1)
		if (debug_log) UtilityFunctions::print("TerrainScatter: ", (int64_t)pending.size(), " queued cell(s) skipped: no valid volume and no owned mesh ids.");
		pending.clear();
		pending_set.clear();
		pending_rules_only.clear();
		reset_progress();
		return;
	}
	if (snap->volumes.empty() && debug_log) {
		UtilityFunctions::print("TerrainScatter: no valid volume, clearing ", (int64_t)pending.size(), " queued cell(s).");
	}
	auto b = std::make_unique<Batch>();
	b->snap = snap;
	// S2: batches grow while they finish within a frame (fewer frames per run) and shrink when they get slow
	const int want_cells = std::max(batch_cells, dyn_batch_cells);
	while (!pending.empty() && (int)b->cells.size() < want_cells) {
		Vector2i c = pending.front();
		pending.pop_front();
		pending_set.erase({ c.x, c.y });
		b->cells.push_back(c);
		b->rules_only.push_back(pending_rules_only.erase({ c.x, c.y }) > 0 ? 1 : 0);
	}
	b->results.resize(b->cells.size());
	b->stale.reset(new std::atomic<bool>[b->cells.size()]);
	for (size_t i = 0; i < b->cells.size(); i++) b->stale[i].store(false, std::memory_order_relaxed);
	batch = std::move(b);
	batch->started_usec = Time::get_singleton()->get_ticks_usec();
	batch->group_id = WorkerThreadPool::get_singleton()->add_group_task(callable_mp(this, &TerrainScatter::run_job), (int)batch->cells.size(), -1, false, "TerrainScatter");
}

// ------------------------------------------------------------------ apply (main thread)
void TerrainScatter::apply_cell(const CellParts &p_res, Snapshot &p_snap, Object *p_data) {
	if (p_res.rules_only) {
		if (!terrain_writes_allowed()) return;
		if (paint.find(p_res.cx, p_res.cz)) { // this node painted the cell since it was queued: its paint goes over the rules
			queue_cell(p_res.cx, p_res.cz);
			return;
		}
		queue_paint_cell(p_res.cx, p_res.cz, nullptr, nullptr, p_snap.region_size, nullptr, nullptr, &p_res.rule);
		return;
	}
	const int rc = p_snap.region_size / T3D_CELL;
	const int rx = sc::TerrainView::floor_div(p_res.cx, rc), rz = sc::TerrainView::floor_div(p_res.cz, rc);
	const Vector2i key(sc::TerrainView::posmod(p_res.cx, rc), sc::TerrainView::posmod(p_res.cz, rc));
	Ref<Resource> region = p_data->call("get_region", Vector2i(rx, rz));
	if (region.is_null()) return;

	const size_t nm = p_snap.mesh_ids.size();
	const bool editor = Engine::get_singleton()->is_editor_hint();
	std::vector<TypedArray<Transform3D>> xf(nm);
	std::vector<PackedColorArray> col(nm);
	const float ox = (float)rx * p_snap.region_size * p_snap.vertex_spacing;
	const float oz = (float)rz * p_snap.region_size * p_snap.vertex_spacing;
	auto add = [&](size_t mi, const sc::Instance &in, const sc::LayerParams &L) {
		Basis basis(Vector3(in.b[0], in.b[1], in.b[2]), Vector3(in.b[3], in.b[4], in.b[5]), Vector3(in.b[6], in.b[7], in.b[8]));
		Vector3 origin(in.ox - ox, in.oy, in.oz - oz);
		origin += basis.get_column(1) * p_snap.mesh_height_offset[mi]; // same as Terrain3DInstancer::add_transforms
		xf[mi].push_back(Transform3D(basis, origin));
		col[mi].push_back(Color(in.color, in.color, in.color, L.wind_on ? L.wind_a : 1.f)); // W1: A = wind table slots
	};
	// all volumes overlapping this cell are merged before writing, so shared mesh ids don't overwrite each other
	for (size_t v = 0; v < p_res.parts.size(); v++) {
		const sc::CellResult &part = p_res.parts[v];
		for (size_t l = 0; l < part.per_layer.size(); l++) {
			for (const sc::Instance &in : part.per_layer[l]) {
				int mid = p_snap.volumes[v]->layer_mesh_ids[l][in.mesh_slot];
				size_t mi = std::find(p_snap.mesh_ids.begin(), p_snap.mesh_ids.end(), mid) - p_snap.mesh_ids.begin();
				add(mi, in, p_snap.volumes[v]->scene.layers[l]);
				run_instances++;
			}
		}
	}
	// D7: the same goes for other TerrainScatter nodes that use some of these meshes: their part of the cell is merged in
	for (size_t v = 0; v < p_res.partner_parts.size(); v++) {
		const sc::CellResult &part = p_res.partner_parts[v];
		for (size_t l = 0; l < part.per_layer.size(); l++) {
			for (const sc::Instance &in : part.per_layer[l]) {
				const int mid = p_snap.partners[v]->layer_mesh_ids[l][in.mesh_slot];
				if (!p_snap.shared_ids.count(mid)) continue; // only the meshes both nodes use
				const size_t mi = std::find(p_snap.mesh_ids.begin(), p_snap.mesh_ids.end(), mid) - p_snap.mesh_ids.begin();
				if (mi < nm) add(mi, in, p_snap.partners[v]->scene.layers[l]);
			}
		}
	}
	// D7: other nodes sharing a mesh keep the same count in their record, so neither sees the merged cell as hand-painted
	auto partners_of = [&](int mid) {
		std::vector<TerrainScatter *> out;
		auto it = p_snap.partner_nodes.find(mid);
		if (it == p_snap.partner_nodes.end()) return out;
		for (uint64_t id : it->second) {
			if (TerrainScatter *p = Object::cast_to<TerrainScatter>(UtilityFunctions::instance_from_id((int64_t)id))) out.push_back(p);
		}
		return out;
	};

	// B6 (editor only): the record says which cells are the scatter's own output. A cell that holds instances of an owned mesh id
	// which the record does not explain was painted or changed by hand: leave it alone unless the run was confirmed to overwrite.
	const bool guard = editor && !allow_overwrite;
	Dictionary inst = region->call("get_instances");
	for (size_t mi = 0; mi < nm; mi++) {
		const int mid = p_snap.mesh_ids[mi];
		bool has_mesh = inst.has(mid);
		Dictionary md;
		if (has_mesh) md = inst[mid];
		bool has_cell = has_mesh && md.has(key);
		if (xf[mi].is_empty() && !has_cell) continue; // nothing to write, nothing to clear
		if (has_cell && !xf[mi].is_empty()) { // S2: same instances as stored (an earlier layer of a change): leave it
			const Array cur = md[key];
			if (cur.size() >= 2) {
				const TypedArray<Transform3D> cx = cur[0];
				const PackedColorArray cc = cur[1];
				bool same = cx.size() == xf[mi].size() && cc == col[mi];
				for (int64_t k = 0; same && k < cx.size(); k++) same = (Transform3D)cx[k] == (Transform3D)xf[mi][k];
				if (same) {
					sc::CellKey sk;
					sk.mid = mid; sk.rx = rx; sk.rz = rz; sk.kx = key.x; sk.kz = key.y;
					if (!editor || record.classify(sk, (int)cx.size()) == sc::CellState::Ours) {
						skipped_same_cells++;
						continue;
					}
				}
			}
		}
		sc::CellKey ck;
		ck.mid = mid; ck.rx = rx; ck.rz = rz; ck.kx = key.x; ck.kz = key.y;
		if (editor) {
			Variant before; // the cell as it is now (nil = it did not exist)
			int existing = 0;
			if (has_cell) {
				before = md[key];
				Array bt = before;
				if (!bt.is_empty()) {
					Array xa = bt[0];
					existing = (int)xa.size();
				}
			}
			if (guard && record.classify(ck, existing) == sc::CellState::Foreign) {
				bool explained = false; // D7: a node sharing this mesh may have written the cell last
				for (TerrainScatter *p : partners_of(mid)) {
					p->load_record();
					explained = explained || p->record.classify(ck, existing) == sc::CellState::Ours;
				}
				if (!explained) {
					skipped_foreign_cells++;
					continue;
				}
			}
			note_before(ck, before, existing);
		}
		if (!has_mesh) md = Dictionary();
		Array triple;
		triple.resize(3);
		triple[0] = xf[mi]; // an empty cell makes Terrain3D destroy that cell's MultiMesh
		triple[1] = col[mi];
		triple[2] = true;
		md[key] = triple;
		inst[mid] = md; // write back (same pattern Terrain3D uses)
		touched.insert({ mid, { rx, rz } });
		if (editor) {
			record.set(ck, (int)xf[mi].size());
			record_dirty = true;
			for (TerrainScatter *p : partners_of(mid)) {
				p->load_record();
				p->record.set(ck, (int)xf[mi].size());
				p->record_dirty = true;
				partner_records_touched.insert(p->get_instance_id());
			}
		}
	}
	// A game leaves the terrain as saved: it writes objects only. (Its results carry no changes where it had no record
	// of them, and "none" below would take the saved ones out.)
	if (!terrain_writes_allowed()) return;
	// F1: this node's terrain change for the cell. No result (no layer changes the terrain, terrain_changes off, or a
	// clear) means "none": a cell that had a change gets it taken back out.
	if (p_res.has_delta || terrain_delta().find(p_res.cx, p_res.cz)) {
		static const std::vector<float> zeros(sc::DeltaStore::PIXELS, 0.f);
		write_delta_cell(p_res.cx, p_res.cz, p_res.has_delta ? p_res.delta.data() : zeros.data(), p_snap.region_size);
	}
	// D2: and its paint (none = take this node's paint back out)
	queue_paint_cell(p_res.cx, p_res.cz, p_res.has_paint ? p_res.tex.data() : nullptr, p_res.has_paint ? p_res.blend.data() : nullptr, p_snap.region_size, &p_res.mask, &p_res.bits, &p_res.rule);
	queue_color_cell(p_res.cx, p_res.cz, p_res.color_on, p_res.color, p_snap.region_size, p_res.wet); // E1, river wetness
}

void TerrainScatter::flush_touched(Object *p_terrain) {
	flush_ground(p_terrain); // F1 / D2
	if (touched.empty() || !p_terrain) return;
	Object *data = get_data(p_terrain);
	Variant iv = p_terrain->call("get_instancer");
	Object *instancer = iv;
	for (const auto &t : touched) {
		Vector2i loc(t.second.first, t.second.second);
		Ref<Resource> region = data->call("get_region", loc);
		if (region.is_valid()) region->call("set_modified", true);
		if (instancer) instancer->call("update_mmis", t.first, loc, false);
	}
	touched.clear();
}

// A path is being dragged: it changed a moment ago, or the mouse button that drags it is still down.
bool TerrainScatter::paths_moving() const {
	if (moving_paths.empty()) return false;
	return Time::get_singleton()->get_ticks_usec() - moving_usec < std::max(DRAG_WINDOW_USEC, (uint64_t)(debounce_seconds * 1000000.f)) || Input::get_singleton()->is_mouse_button_pressed(MOUSE_BUTTON_LEFT);
}

void TerrainScatter::update_meshes() {
	meshes_due = false;
	for (TerrainPath *p : find_paths()) { // E1: road / water meshes follow the terrain that was just written
		p->update_surface_mesh();
		if (p->has_path_meshes()) p->rebuild_path_meshes();
	}
	for (TerrainArea *v : TerrainArea::lakes())
		if (v->get_scatter() == this) v->rebuild_lake_mesh();
	zone_check = true;
}

// Layers in a zone of a path (ScatterLayer.path_zone) were placed for the ground before the run, and a road that crosses
// may have moved since: where a zone is elsewhere now, they are placed again. Twice at most: it settles at once unless a
// zone depends on what the layers themselves do to the ground.
void TerrainScatter::check_layer_zones() {
	zone_check = false;
	bool again = false;
	for (TerrainPath *p : find_paths()) {
		if (!p->layer_zones_moved()) continue;
		again = true;
		if (zone_reruns < 2) on_volume_changed(p);
	}
	zone_reruns = again && zone_reruns < 2 ? zone_reruns + 1 : 0;
}

void TerrainScatter::finish_run() {
	if (paths_moving()) { // only what moves, and quickly
		const uint64_t t0 = Time::get_singleton()->get_ticks_usec();
		for (TerrainPath *p : find_paths()) {
			const TerrainPath *main = p->get_parent_river();
			if (!moving_paths.count(p->get_instance_id()) && !(main && moving_paths.count(main->get_instance_id()))) continue;
			if (!p->has_simulation()) p->update_surface_mesh(); // (simulated water waits: it may be simulated again)
			if (p->has_path_meshes()) p->update_moving_path_meshes();
		}
		moving_mesh_ms = (Time::get_singleton()->get_ticks_usec() - t0) / 1000.0;
		meshes_due = true;
	} else update_meshes();
	last_duration_ms = (Time::get_singleton()->get_ticks_usec() - run_start_usec) / 1000.0;
	last_instance_count = run_instances;
	stream_dirty = true; // S1: the terrain or the settings changed
	stream_cleared = false; // and a Clear all is over: streamed layers come back with the stored ones
	if (dirty.empty() && pending.empty() && removal_dirty.empty()) extra_clear_ids.clear(); // N1: not while removals wait
	last_batch_snap.reset(); // S2: the next run starts from a fresh snapshot
	dyn_batch_cells = batch_cells; // and with normal batches
	reset_progress();
	last_skipped_foreign_cells = skipped_foreign_cells;
	last_restarted_cells = restarted_cells;
	restarted_cells = 0;
	// Said once per new count, not after every live update (the toolbar's Done line keeps showing it).
	if (skipped_foreign_cells > 0 && skipped_foreign_cells != warned_foreign_cells) {
		UtilityFunctions::push_warning(String("TerrainScatter: left ") + String::num_int64(skipped_foreign_cells) + " cell(s) alone because they hold instances of an owned mesh id that this scatter did not write (hand-painted?). Use Scatter all to review and overwrite them.");
	}
	warned_foreign_cells = skipped_foreign_cells;
	skipped_foreign_cells = 0;
	for (uint64_t id : partner_records_touched) { // D7: records of the nodes sharing meshes with this one
		if (TerrainScatter *p = Object::cast_to<TerrainScatter>(UtilityFunctions::instance_from_id((int64_t)id))) p->save_record();
	}
	partner_records_touched.clear();
	end_run_cleanup("");
	if (debug_log) UtilityFunctions::print("TerrainScatter: run finished", use_preview ? " (low-density preview)" : "", ", ", last_instance_count, " instances in ", last_duration_ms, " ms; ", skipped_same_cells, " unchanged cell(s) not rewritten; layer cache ", (int64_t)layer_cache->size_instances(), " instances, ", (int64_t)layer_cache->hits, " hits / ", (int64_t)layer_cache->misses, " misses.");
	if (debug_log) UtilityFunctions::print("TerrainScatter: run time: ", prof_batches, " batches, snapshots ", prof_snapshot_us / 1000, " ms, generating (wall) ", prof_generate_us / 1000, " ms, writing ", prof_apply_us / 1000, " ms over ", prof_apply_frames, " frames.");
	skipped_same_cells = 0;
	prof_snapshot_us = prof_generate_us = prof_apply_us = 0;
	prof_batches = prof_apply_frames = 0;
	emit_signal("scatter_finished", last_instance_count, last_duration_ms);
	request_viewport_redraw();
}

void TerrainScatter::_process(double p_delta) {
	stream_process(p_delta); // S1
	if (Engine::get_singleton()->is_editor_hint() && is_busy() != gizmo_busy) {
		gizmo_busy = is_busy();
		update_gizmos(); // A2: icon turns orange while busy
	}
	volume_scan_timer -= (float)p_delta;
	if (volume_scan_timer <= 0.f) {
		volume_scan_timer = 1.f;
		connect_volumes(); // pick up volumes added later
		track_volumes(); // refresh footprints, notice removed / returned volumes
		if (Engine::get_singleton()->is_editor_hint()) refresh_all_warnings(); // (nobody sees them in a game)
		// texture overrides start from the material's autoshader: a change shows live and waits for Bake like a rule edit
		if (!texture_overrides.is_empty() || !baked_texture_overrides.is_empty()) update_rules_baked_state();
	}
	if (Engine::get_singleton()->is_editor_hint()) live_rules_process(p_delta);
	if (!mesh_paths.empty() && (mesh_paths_timer -= (float)p_delta) <= 0.f) {
		std::set<uint64_t> ids;
		ids.swap(mesh_paths);
		for (TerrainPath *p : find_paths())
			if (ids.count(p->get_instance_id())) p->rebuild_path_meshes();
		zone_check = true;
	}
	process_removals(); // N1
	const bool moving = paths_moving();
	if (!moving && !moving_paths.empty()) moving_paths.clear();
	if (meshes_due && !moving && !is_busy() && dirty.empty()) update_meshes(); // (else the coming run does it)
	if (zone_check && !moving && !is_busy() && dirty.empty() && auto_update && !paused && (Engine::get_singleton()->is_editor_hint() || terrain_changes_seen())) check_layer_zones();
	// debounce terrain/volume edits into pending cells (held while paused)
	const uint64_t now_usec = Time::get_singleton()->get_ticks_usec();
	if (moving && !dirty.empty() && is_busy()) dirty_timer -= (float)p_delta; // (the next one starts right after this run)
	if ((!dirty.empty() || !rule_dirty.empty()) && auto_update && !paused && !sculpt_live_id && // E1: not while a stroke is being painted
			!(moving && is_busy())) { // a dragged path's run is finished first: restarted at every step, it never would be
		dirty_timer -= (float)p_delta;
		if (dirty_timer <= 0.f) {
			// texture overrides only: a cell that is dirty for another reason too, or holds this node's paint (painted over the
			// rule words, so it is worked out again with them), is done in full; the others only get their rule words
			std::vector<std::pair<int, int>> rule_cells;
			if (!rule_dirty.empty()) {
				load_paint();
				const bool full = rules_reach_layers();
				for (const auto &c : rule_dirty) {
					if (full || dirty.count(c) || paint.find(c.first, c.second)) dirty.insert(c);
					else rule_cells.push_back(c);
				}
				rule_dirty.clear();
				if (debug_log && !rule_cells.empty()) UtilityFunctions::print("TerrainScatter '", get_name(), "': ", (int64_t)rule_cells.size(), " cell(s) get their texture overrides repainted only (no layer is placed again).");
			}
			const bool dragging = !dirty.empty() && preview_while_dragging && change_streak >= DRAG_MIN_STREAK && (now_usec - last_change_usec) < DRAG_WINDOW_USEC;
			cascade_dirty(dirty); // D7: later nodes whose rules point at this node redo these cells too
			const int64_t dropped = drop_stale_batch_cells(dirty); // A1.5: don't finish work the change makes stale
			restarted_cells += dropped;
			if (dropped > 0 && debug_log) UtilityFunctions::print("TerrainScatter: settings changed mid-run, ", dropped, " cell(s) of the running batch restarted with the new values.");
			begin_run_if_idle(pending.empty() && !batch, run_start_usec, run_instances);
			if (dragging) enter_preview();
			for (const auto &c : nearest_first(dirty)) { // S2: nearest to the camera first
				queue_cell(c.first, c.second);
				if (dragging) preview_cells.insert(c);
			}
			dirty.clear();
			if (!rule_cells.empty()) {
				// a rules-only cell in the running batch is not dropped: it writes the old words and the new job follows
				const std::set<std::pair<int, int>> rc(rule_cells.begin(), rule_cells.end());
				for (const auto &c : nearest_first(rc)) queue_cell(c.first, c.second, true);
			}
			if (!dragging && use_preview) leave_preview(); // not dragging any more: these cells (and old previews) get full density
			if (debug_log && dragging) UtilityFunctions::print("TerrainScatter: dragging, generating at ", preview_density, " density.");
		}
	}
	// an area with add_regions was dragged past the terrain: now that it has stopped, add the regions it touches and redo it there
	if (regions_after_drag && (now_usec - last_change_usec) > DRAG_WINDOW_USEC && !sculpt_live_id && terrain_changes_active()) {
		const int added = add_needed_regions();
		if (added > 0)
			for (TerrainArea *v : find_shapes())
				if (v->get_enabled() && v->get_add_regions()) mark_cells_dirty(cells_of(v->get_bounds()), "regions added under an area");
	}
	// B3: changes stopped, bring the previewed cells to full density
	if (auto_update && !paused && !sculpt_live_id && dirty.empty() && !preview_cells.empty() &&
			(now_usec - last_change_usec) > (uint64_t)(preview_settle_seconds * 1000000.f)) {
		leave_preview();
	}

	if (batch) {
		if (!batch->jobs_done) {
			WorkerThreadPool *pool = WorkerThreadPool::get_singleton();
			if (pool->is_group_task_completed(batch->group_id)) {
				pool->wait_for_group_task_completion(batch->group_id);
				batch->jobs_done = true;
				const uint64_t took = Time::get_singleton()->get_ticks_usec() - batch->started_usec;
				prof_generate_us += took;
				if (took < 25000 && (int)batch->cells.size() >= std::max(batch_cells, dyn_batch_cells)) dyn_batch_cells = std::min(1024, std::max(batch_cells, dyn_batch_cells) * 2);
				else if (took > 100000) dyn_batch_cells = std::max(batch_cells, dyn_batch_cells / 2);
			}
		}
		if (batch->jobs_done) {
			Object *terrain = get_terrain();
			Object *data = get_data(terrain);
			if (!data) {
				batch.reset();
				pending.clear();
				pending_set.clear();
				pending_rules_only.clear();
				reset_progress();
				recorder = Recorder();
				allow_overwrite = false;
				return;
			}
			const uint64_t budget = (uint64_t)(apply_budget_ms * 1000.f);
			const uint64_t t0 = Time::get_singleton()->get_ticks_usec();
			while (batch->applied < batch->cells.size()) {
				if (batch->stale && batch->stale[batch->applied].load(std::memory_order_relaxed)) { // A1.5: requeued, skip
					batch->results[batch->applied] = CellParts();
					batch->applied++;
					run_done_cells++; // its requeued copy was added to the total, so progress stays consistent
					continue;
				}
				apply_cell(batch->results[batch->applied], *batch->snap, data);
				batch->results[batch->applied] = CellParts(); // free memory early
				batch->applied++;
				run_done_cells++;
				if (Time::get_singleton()->get_ticks_usec() - t0 > budget) break;
			}
			flush_touched(terrain);
			prof_apply_us += Time::get_singleton()->get_ticks_usec() - t0;
			prof_apply_frames++;
			if (batch->applied >= batch->cells.size()) {
				batch.reset();
				if (pending.empty()) finish_run();
				else if (!sculpt_live_id) start_next_batch(); // S2: no idle frame between batches
			}
		}
		return;
	}
	if (!pending.empty() && sculpt_live_id) return; // E1
	if (!pending.empty()) {
		start_next_batch();
		return;
	}
	// B6: a user-started run ended without finish_run (nothing was queued, or the queue was dropped): close its undo step
	if (recorder.active || allow_overwrite) end_run_cleanup("");
}

// A2: stops everything queued or running. A batch that is generating is waited for (it cannot be interrupted mid-cell),
// then its results are thrown away; cells already written to the terrain are kept and flushed so the view matches the data.
void TerrainScatter::cancel_run() {
	const bool was_busy = is_busy() || !dirty.empty() || !rule_dirty.empty();
	wait_for_batch();
	last_batch_snap.reset(); // S2
	flush_touched(get_terrain());
	batch.reset();
	pending.clear();
	pending_set.clear();
	pending_rules_only.clear();
	dirty.clear();
	rule_dirty.clear();
	for (auto &kv : volume_records) kv.second.ground = true; // what was cancelled may still have to be taken back
	preview_cells.clear();
	use_preview = false;
	change_streak = 0;
	reset_progress();
	last_skipped_foreign_cells = skipped_foreign_cells;
	skipped_foreign_cells = 0;
	restarted_cells = 0;
	end_run_cleanup(" (cancelled)"); // B6: what was written before the cancel becomes one undo step
	if (debug_log) UtilityFunctions::print("TerrainScatter: cancelled.");
	if (was_busy) emit_signal("scatter_cancelled");
	request_viewport_redraw();
}

// ------------------------------------------------------------------ B6: record, undo
// The record lives next to the terrain data (one text file per TerrainScatter node, named after the node).
// 0.9.0: there is always a folder (DEFAULT_DATA_DIR when neither data_directory nor the terrain data has one), so no
// data ends up in the scene.
static const char *DEFAULT_DATA_DIR = "res://terrain_scatter_data";
String TerrainScatter::get_data_dir() const {
	if (!data_directory.is_empty()) return data_directory.trim_suffix("/");
	Object *terrain = get_terrain();
	Object *data = get_data(terrain);
	String dir;
	if (data && data->has_method("get_directory")) dir = data->call("get_directory");
	if (dir.is_empty() && terrain && terrain->has_method("get_data_directory")) dir = terrain->call("get_data_directory");
	return dir.is_empty() ? String(DEFAULT_DATA_DIR) : dir.trim_suffix("/");
}

// 0.9.0: each kind of file has its own subfolder of the data folder. Files from before sit directly in the folder:
// they are used where they are until the scene is saved, then moved into their subfolder (move_legacy_files), so the
// scene on disk and its files always match (the saved scene's data_version then tells an older plugin to keep off).
const char *const TerrainScatter::SUB_RECORDS = "scatter_records";
const char *const TerrainScatter::SUB_TERRAIN = "scatter_terrain_changes";
const char *const TerrainScatter::SUB_STROKES = "scatter_paint_strokes";
const char *const TerrainScatter::SUB_MESHES = "scatter_path_meshes";
String TerrainScatter::data_file(const char *p_sub, const String &p_name) const {
	const String dir = get_data_dir();
	if (dir.is_empty() || p_name.is_empty()) return String();
	const String now = dir.path_join(p_sub).path_join(p_name), legacy = dir.path_join(p_name);
	if (!FileAccess::file_exists(now) && FileAccess::file_exists(legacy)) return legacy;
	return now;
}

// The files still directly in the data folder move into their subfolders (when the scene is saved). Everything waiting
// in memory is written first, where it was read from, and is then known by its new place, so nothing is read again.
void TerrainScatter::move_legacy_files() {
	if (is_read_only() || !Engine::get_singleton()->is_editor_hint()) return;
	flush_data_files();
	const String dir = get_data_dir();
	int moved = 0;
	auto move = [&](const String &p_from, const char *p_sub) {
		if (p_from.is_empty() || p_from.get_base_dir() != dir || !FileAccess::file_exists(p_from)) return p_from;
		const String to = dir.path_join(p_sub).path_join(p_from.get_file());
		DirAccess::make_dir_recursive_absolute(to.get_base_dir());
		if (FileAccess::file_exists(to)) DirAccess::remove_absolute(to);
		Error e = DirAccess::rename_absolute(p_from, to);
		if (e != OK && DirAccess::copy_absolute(p_from, to) == OK) e = DirAccess::remove_absolute(p_from);
		if (e != OK) {
			UtilityFunctions::push_warning(String("TerrainScatter: could not move '") + p_from + "' to '" + to + "'.");
			return p_from;
		}
		moved++;
		return to;
	};
	const String rec = move(get_record_path(), SUB_RECORDS);
	if (record_loaded && !record_loaded_path.is_empty() && record_loaded_path.get_file() == rec.get_file()) record_loaded_path = rec;
	const String dl = move(get_delta_path(), SUB_TERRAIN);
	if (delta_loaded && !delta_loaded_path.is_empty() && delta_loaded_path.get_file() == dl.get_file()) delta_loaded_path = dl;
	const String pt = move(get_paint_path(), SUB_TERRAIN);
	if (paint_loaded && !paint_loaded_path.is_empty() && paint_loaded_path.get_file() == pt.get_file()) paint_loaded_path = pt;
	const String cl = move(get_color_path(), SUB_TERRAIN);
	if (color_loaded && !color_loaded_path.is_empty() && color_loaded_path.get_file() == cl.get_file()) color_loaded_path = cl;
	forget_data_paths();
	for (TerrainArea *v : find_volumes())
		if (!Object::cast_to<TerrainPath>(v)) move(get_strokes_path(v->get_area_uid()), SUB_STROKES);
	// (path meshes: the scene refers to their file, so each path writes its mesh to the subfolder itself when saved)
	if (moved) UtilityFunctions::print(String("TerrainScatter '") + String(get_name()) + "': moved " + String::num_int64(moved) + " data file(s) into subfolders of " + dir + ".");
}

String TerrainScatter::get_path_mesh_path(const String &p_area_uid) const {
	const String dir = get_data_dir();
	if (dir.is_empty() || p_area_uid.is_empty()) return String();
	return dir.path_join(SUB_MESHES).path_join(String("scatter_mesh_") + p_area_uid + ".res"); // (TerrainPath::write_mesh_file moves an older one)
}

String TerrainScatter::get_strokes_path(const String &p_area_uid) const {
	if (p_area_uid.is_empty()) return String();
	return data_file(SUB_STROKES, String("scatter_strokes_") + p_area_uid + ".dat");
}

// P2: a new folder takes this node's files along (saved first, so nothing waiting in memory is lost); a file already
// in the new folder is replaced. Areas' strokes files are named after the area, so they move as they are.
void TerrainScatter::set_data_directory(const String &p) {
	const String nd = p.strip_edges();
	if (nd == data_directory) return;
	const bool move = is_inside_tree() && Engine::get_singleton()->is_editor_hint() && !is_read_only();
	std::vector<String> before;
	auto files = [&](std::vector<String> &r) {
		r.clear();
		r.push_back(get_record_path());
		r.push_back(get_delta_path());
		r.push_back(get_paint_path());
		r.push_back(get_rules_path());
		r.push_back(get_color_path());
		for (TerrainArea *v : find_volumes()) r.push_back(get_strokes_path(v->get_area_uid()));
	};
	if (move) {
		flush_data_files();
		files(before);
	}
	data_directory = nd;
	forget_data_paths();
	refresh_warnings(); // the "no data directory" warning
	if (!move) return;
	std::vector<String> after;
	files(after);
	const String dir = get_data_dir();
	int moved = 0;
	for (size_t i = 0; i < before.size() && i < after.size(); i++) {
		if (before[i].is_empty() || after[i].is_empty() || before[i] == after[i] || !FileAccess::file_exists(before[i])) continue;
		DirAccess::make_dir_recursive_absolute(after[i].get_base_dir());
		if (FileAccess::file_exists(after[i])) DirAccess::remove_absolute(after[i]);
		Error e = DirAccess::rename_absolute(before[i], after[i]);
		if (e != OK && DirAccess::copy_absolute(before[i], after[i]) == OK) e = DirAccess::remove_absolute(before[i]);
		if (e == OK) moved++;
		else UtilityFunctions::push_warning(String("TerrainScatter: could not move '") + before[i] + "' to '" + after[i] + "'.");
	}
	if (moved) UtilityFunctions::print(String("TerrainScatter '") + String(get_name()) + "': moved " + String::num_int64(moved) + " data file(s) to " + dir + ".");
}

String TerrainScatter::get_record_path() const {
	const String dir = get_data_dir();
	if (dir.is_empty()) return String(); // terrain data not saved yet
	if (scatter_uid.is_empty()) return data_file(SUB_RECORDS, String("scatter_record_") + String(get_name()) + ".txt"); // game without an id
	return data_file(SUB_RECORDS, String("scatter_record_") + scatter_uid + ".txt"); // D7: stable id, survives renames
}

// True when this kind of file was already looked up in this frame (and marks it as looked up).
bool TerrainScatter::file_checked_now(int p_kind) {
	const uint64_t frame = Engine::get_singleton()->get_process_frames() + 1;
	if (file_checked[p_kind] == frame) return true;
	file_checked[p_kind] = frame;
	return false;
}

void TerrainScatter::load_record() {
	if (record_loaded && file_checked_now(FILE_RECORD)) return;
	const String path = get_record_path();
	if (record_loaded && path == record_loaded_path) return;
	record = sc::WriteRecord();
	record_loaded = true;
	record_loaded_path = path;
	record_dirty = false;
	String read_path = path;
	if (!path.is_empty() && !FileAccess::file_exists(path)) {
		// D7: records used to be named after the node; read the old file once (the next save uses the id)
		const String legacy = get_data_dir().path_join(String("scatter_record_") + String(get_name()) + ".txt");
		if (FileAccess::file_exists(legacy)) {
			read_path = legacy;
			record_dirty = true;
		}
	}
	if (read_path.is_empty() || !FileAccess::file_exists(read_path)) return;
	Ref<FileAccess> f = FileAccess::open(read_path, FileAccess::READ);
	if (f.is_null()) return;
	const CharString cs = f->get_as_text().utf8();
	if (!sc::WriteRecord::parse(std::string(cs.get_data(), (size_t)cs.length()), record)) {
		UtilityFunctions::push_warning(String("TerrainScatter: could not read the scatter record '") + path + "'. It is ignored, so existing instances count as hand-painted until the next scatter.");
		record = sc::WriteRecord();
	}
}

// N1: writes everything waiting in memory. Called as the scene is saved (Terrain3D writes its data at the same moment) and
// when the files are copied or moved; never after a run, so the files never describe a terrain that wasn't saved.
void TerrainScatter::flush_data_files() {
	const bool was = file_flush;
	file_flush = true;
	save_record();
	save_delta();
	save_paint();
	save_color();
	file_flush = was;
}

void TerrainScatter::save_record() {
	if (refuse_writes()) return;
	if (!record_dirty || !Engine::get_singleton()->is_editor_hint()) return;
	if (!file_flush) return; // N1: kept in memory until the scene (and with it the terrain) is saved: flush_data_files
	const String path = get_record_path();
	if (path.is_empty()) {
		if (!record_unsaved_warned) {
			record_unsaved_warned = true;
			UtilityFunctions::push_warning("TerrainScatter: the terrain data has no directory yet, so the scatter record is kept for this editor session only. Save the terrain data to a directory.");
		}
		return;
	}
	DirAccess::make_dir_recursive_absolute(path.get_base_dir());
	Ref<FileAccess> f = FileAccess::open(path, FileAccess::WRITE);
	if (f.is_null()) {
		UtilityFunctions::push_warning(String("TerrainScatter: could not write the scatter record '") + path + "'.");
		return;
	}
	const std::string txt = record.serialize();
	f->store_string(String::utf8(txt.c_str(), (int64_t)txt.size()));
	record_dirty = false;
}

void TerrainScatter::begin_recording(const String &p_title) {
	if (!Engine::get_singleton()->is_editor_hint() || undo_memory_mb <= 0 || recorder.active) return;
	recorder = Recorder();
	recorder.active = true;
	recorder.title = p_title;
}

void TerrainScatter::note_before(const sc::CellKey &p_key, const Variant &p_before, int p_existing_count) {
	if (!recorder.active || recorder.overflow) return;
	if (recorder.entries.find(p_key) != recorder.entries.end()) return; // first change wins: that is the state to go back to
	UndoEntry e;
	e.before = p_before;
	e.rec_before = record.get(p_key);
	recorder.entries[p_key] = e;
	recorder.instances += p_existing_count;
	if (recorder.instances * UNDO_BYTES_PER_INSTANCE > (int64_t)undo_memory_mb * 1024 * 1024) {
		recorder.overflow = true; // too big to keep: free it now, the run itself carries on
		recorder.entries.clear();
		recorder.instances = 0;
	}
}

void TerrainScatter::trim_undo_store() {
	const int64_t limit = (int64_t)undo_memory_mb * 1024 * 1024 / UNDO_BYTES_PER_INSTANCE;
	while (undo_store.size() > 1 && (undo_store_instances > limit || undo_store.size() > UNDO_MAX_SNAPSHOTS)) {
		auto it = undo_store.begin(); // oldest
		undo_store_instances -= it->second.instances;
		undo_store.erase(it);
	}
}

// Closes the current recording: captures the after-image of every changed cell and registers ONE editor undo step.
void TerrainScatter::end_recording(const String &p_suffix) {
	if (!recorder.active) return;
	Recorder r = std::move(recorder);
	recorder = Recorder();
	if (r.overflow) {
		UtilityFunctions::push_warning(String("TerrainScatter: '") + r.title + "' was too large to keep an undo step (limit undo_memory_mb = " + String::num_int64(undo_memory_mb) + " MB). It cannot be undone with Ctrl+Z.");
		return;
	}
	if (r.entries.empty() && r.delta_before.empty() && r.paint_before.empty() && r.color_before.empty() && r.stream_cleared_before == stream_cleared) return;
	Object *terrain = get_terrain();
	Object *data = get_data(terrain);
	ScatterEditorPlugin *plugin = ScatterEditorPlugin::get_singleton();
	EditorUndoRedoManager *ur = plugin ? plugin->get_undo_redo_manager() : nullptr;
	if (!data || !ur) return;

	std::map<std::pair<int, int>, Dictionary> cache;
	UndoSnapshot snap;
	snap.title = r.title + p_suffix;
	snap.instances = r.instances;
	snap.stream_cleared_before = r.stream_cleared_before;
	snap.stream_cleared_after = stream_cleared;
	for (auto &kv : r.entries) {
		UndoEntry e = kv.second;
		const sc::CellKey &k = kv.first;
		const auto rkey = std::make_pair(k.rx, k.rz);
		auto it = cache.find(rkey);
		if (it == cache.end()) {
			Ref<Resource> region = data->call("get_region", Vector2i(k.rx, k.rz));
			Dictionary d;
			if (region.is_valid()) d = region->call("get_instances");
			it = cache.emplace(rkey, d).first;
		}
		Dictionary inst = it->second;
		if (inst.has(k.mid)) {
			Dictionary md = inst[k.mid];
			const Vector2i ckey(k.kx, k.kz);
			if (md.has(ckey)) e.after = md[ckey];
		}
		e.rec_after = record.get(k);
		snap.entries[k] = e;
	}
	for (auto &kv : r.delta_before) { // F1: terrain-change cells, before and after
		const std::vector<float> *now = delta.find(kv.first.first, kv.first.second);
		snap.delta_before[kv.first] = kv.second;
		snap.delta_after[kv.first] = now ? *now : std::vector<float>();
		snap.instances += 2 * (int64_t)sizeof(float) * sc::DeltaStore::PIXELS / UNDO_BYTES_PER_INSTANCE; // memory estimate
	}
	auto keep_paint = [&](PaintCells &r_rec, PaintCells &r_before, PaintCells &r_after, const sc::PaintStore &p_store, bool p_color) { // D2 / E1: words and record, before and after
		if (r_rec.empty()) return;
		std::vector<std::pair<int, int>> cells;
		for (auto &kv : r_rec) cells.push_back(kv.first);
		std::map<std::pair<int, int>, std::vector<uint32_t>> now;
		read_control_cells(terrain, cells, now, p_color);
		for (auto &kv : r_rec) {
			PaintUndo after;
			auto it = now.find(kv.first);
			if (it == now.end()) continue;
			after.pixels = it->second;
			const sc::PaintCell *pc = p_store.find(kv.first.first, kv.first.second);
			after.had = pc != nullptr;
			if (pc) after.cell = *pc;
			const sc::RuleCell *rc = p_store.find_rule(kv.first.first, kv.first.second); // texture overrides
			after.had_rule = rc != nullptr;
			if (rc) after.rule = *rc;
			r_before[kv.first] = std::move(kv.second);
			r_after[kv.first] = std::move(after);
			snap.instances += 34 * 1024 / UNDO_BYTES_PER_INSTANCE;
		}
	};
	keep_paint(r.paint_before, snap.paint_before, snap.paint_after, paint, false);
	keep_paint(r.color_before, snap.color_before, snap.color_after, color, true);
	const int64_t id = next_undo_id++;
	const String title = snap.title;
	const int64_t n_cells = (int64_t)snap.entries.size();
	undo_store_instances += snap.instances;
	undo_store[id] = std::move(snap);
	trim_undo_store();

	ur->create_action(title, UndoRedo::MERGE_DISABLE, this);
	ur->add_do_method(this, "_apply_undo_snapshot", id, true);
	ur->add_undo_method(this, "_apply_undo_snapshot", id, false);
	ur->commit_action(false); // the work is already done; the action only has to know how to go back and forth
	if (debug_log) UtilityFunctions::print("TerrainScatter: undo step '", title, "' kept (", n_cells, " cells).");
}

void TerrainScatter::end_run_cleanup(const String &p_suffix) {
	end_recording(p_suffix);
	allow_overwrite = false;
	// N1: the run changed the terrain and this node's data in memory; both are written when the scene is saved. Make
	// sure the editor asks to save it (a run without an undo step would not), else closing Godot would drop the run.
	if ((record_dirty || delta_dirty || paint_dirty || color_dirty) && Engine::get_singleton()->is_editor_hint() && is_inside_tree()) {
		if (EditorInterface *ei = EditorInterface::get_singleton()) ei->call_deferred("mark_scene_as_unsaved");
	}
}

void TerrainScatter::_apply_undo_snapshot(int64_t p_id, bool p_use_after) {
	if (refuse_writes()) return;
	auto it = undo_store.find(p_id);
	if (it == undo_store.end()) {
		UtilityFunctions::push_warning("TerrainScatter: this undo step is no longer available (it was dropped to stay within undo_memory_mb or the last 16 steps). Use Scatter all to rebuild.");
		return;
	}
	Object *terrain = get_terrain();
	Object *data = get_data(terrain);
	if (!data) {
		UtilityFunctions::push_warning("TerrainScatter: cannot undo, the terrain is not available.");
		return;
	}
	load_record();
	stream_cleared = p_use_after ? it->second.stream_cleared_after : it->second.stream_cleared_before; // S1
	stream_dirty = true;
	if (stream_cleared) stream_clear();
	for (const auto &kv : it->second.entries) {
		const sc::CellKey &k = kv.first;
		const Variant &v = p_use_after ? kv.second.after : kv.second.before;
		const int rec = p_use_after ? kv.second.rec_after : kv.second.rec_before;
		Ref<Resource> region = data->call("get_region", Vector2i(k.rx, k.rz));
		if (region.is_null()) continue; // the region was deleted since
		Dictionary inst = region->call("get_instances");
		Dictionary md;
		if (inst.has(k.mid)) md = inst[k.mid];
		Array triple;
		if (v.get_type() == Variant::ARRAY) {
			triple = v;
		} else {
			// the cell did not exist: an empty cell makes Terrain3D remove that cell's MultiMesh (same as apply_cell)
			triple.resize(3);
			triple[0] = TypedArray<Transform3D>();
			triple[1] = PackedColorArray();
			triple[2] = true;
		}
		md[Vector2i(k.kx, k.kz)] = triple;
		inst[k.mid] = md;
		touched.insert({ k.mid, { k.rx, k.rz } });
		record.set(k, rec < 0 ? 0 : rec);
	}
	// F1: terrain changes back to how they were (the height difference is applied, so sculpting since then is kept)
	const DeltaCells &dc = p_use_after ? it->second.delta_after : it->second.delta_before;
	if (!dc.empty()) {
		static const std::vector<float> zeros(sc::DeltaStore::PIXELS, 0.f);
		const int rs = (int)(int64_t)terrain->call("get_region_size");
		Recorder held = std::move(recorder); // never record the undo itself
		recorder = Recorder();
		for (const auto &kv : dc) write_delta_cell(kv.first.first, kv.first.second, kv.second.empty() ? zeros.data() : kv.second.data(), rs);
		recorder = std::move(held);
	}
	// D2: control words and the paint record back as they were
	auto put_back = [&](const PaintCells &pcs, sc::PaintStore &r_store, bool &r_dirty, bool p_color) {
		if (pcs.empty()) return;
		std::map<std::pair<int, int>, const std::vector<uint32_t> *> px;
		for (const auto &kv : pcs) {
			px[kv.first] = &kv.second.pixels;
			if (kv.second.had) r_store.cells[kv.first] = kv.second.cell;
			else r_store.cells.erase(kv.first);
			if (kv.second.had_rule) r_store.rule_cells[kv.first] = kv.second.rule; // texture overrides
			else r_store.rule_cells.erase(kv.first);
		}
		write_control_cells(terrain, px, p_color);
		r_dirty = true;
	};
	load_paint();
	load_color();
	put_back(p_use_after ? it->second.paint_after : it->second.paint_before, paint, paint_dirty, false);
	put_back(p_use_after ? it->second.color_after : it->second.color_before, color, color_dirty, true);
	record_dirty = true;
	flush_touched(terrain);
	save_record();
	save_delta();
	save_paint();
	save_color();
	for (TerrainPath *p : find_paths()) { // E1: the meshes follow the restored terrain
		p->update_surface_mesh();
		if (p->has_path_meshes()) p->rebuild_path_meshes();
	}
	request_viewport_redraw();
	if (debug_log) UtilityFunctions::print("TerrainScatter: ", p_use_after ? "redo" : "undo", " '", it->second.title, "'.");
}

void TerrainScatter::on_shape_exit(TerrainArea *p_shape) {
	if (!p_shape || !Engine::get_singleton()->is_editor_hint() || !is_inside_tree()) return;
	AABB nb = p_shape->get_bounds(), ob = p_shape->get_baked_bounds();
	AABB all = nb;
	if (ob.size != Vector3()) all = (nb.size == Vector3()) ? ob : nb.merge(ob);
	if (all.size == Vector3()) return;
	all = all.grow(ground_reach);
	std::set<std::pair<int, int>> cells = cells_of(all);
	if (p_shape->is_scatter()) {
		std::vector<int> ids;
		collect_owned_ids(p_shape->get_profile().is_valid() ? p_shape->get_profile() : profile, ids);
		for (int id : ids) extra_clear_ids.insert(id);
	} else if (p_shape->is_patch() || Object::cast_to<TerrainPath>(p_shape)) { // 1.1: a path's own profile
		std::vector<int> ids;
		collect_owned_ids(p_shape->get_profile(), ids);
		for (int id : ids) extra_clear_ids.insert(id);
	}
	if (TerrainPath *pth = Object::cast_to<TerrainPath>(p_shape)) queue_crossed_meshes(pth, all, true); // the openings it made close again
	if (p_shape->is_protect()) dirty_other_nodes(cells, "a protect-terrain area was removed");
	const auto rec = volume_records.find(p_shape->get_instance_id());
	if (!p_shape->is_path() || rec == volume_records.end() || rec->second.ground) mark_dependents(all, p_shape); // E1
	mark_removed_cells(cells, p_shape->is_path() ? "a path was removed" : "a volume was removed");
	// N1: with nothing re-scattering by itself, an undo that brings the shape back puts its result back too
	if (!auto_update || paused) removed_shape_ids.insert(p_shape->get_instance_id());
}

// N1: removing an area or path always takes back what it made, also with auto_update off or paused (only its cells are
// redone). With auto_update on they join the normal dirty cells (same throttle); else they are queued right away.
void TerrainScatter::mark_removed_cells(const std::set<std::pair<int, int>> &p_cells, const char *p_reason) {
	if (p_cells.empty()) return;
	removal_dirty.insert(p_cells.begin(), p_cells.end());
	if (debug_log) UtilityFunctions::print("TerrainScatter '", get_name(), "': ", p_reason, ", ", (int64_t)p_cells.size(), " cell(s) to redo.");
}

void TerrainScatter::process_removals() {
	if (removal_dirty.empty() || sculpt_live_id || refuse_writes()) return;
	if (auto_update && !paused) {
		const bool was_empty = dirty.empty();
		dirty.insert(removal_dirty.begin(), removal_dirty.end());
		dirty_timer = was_empty ? SETTINGS_THROTTLE_SEC : std::min(dirty_timer, SETTINGS_THROTTLE_SEC);
		removal_dirty.clear();
		return;
	}
	std::set<std::pair<int, int>> cells;
	cells.swap(removal_dirty);
	cascade_dirty(cells); // D7: later nodes whose rules point at this node redo these cells too
	restarted_cells += drop_stale_batch_cells(cells);
	begin_run_if_idle(pending.empty() && !batch, run_start_usec, run_instances);
	for (const auto &c : nearest_first(cells)) queue_cell(c.first, c.second);
	if (debug_log) UtilityFunctions::print("TerrainScatter '", get_name(), "': ", (int64_t)cells.size(), " cell(s) of removed areas redone (auto_update off or paused).");
}

void TerrainScatter::reconcile_ground() {
	if (!Engine::get_singleton()->is_editor_hint()) return; // N1: also with auto_update off: nothing may stay behind
	if (terrain_delta().empty() && terrain_paint().empty() && terrain_color().empty()) {
		reconcile_queued.clear();
		return;
	}
	Object *terrain = get_terrain();
	if (!terrain) return;
	const float cs = T3D_CELL * (float)(double)terrain->call("get_vertex_spacing");
	// what the current shapes can reach: their bounds, grown by the widest mound / paint (paths include their width)
	std::vector<AABB> areas;
	bool everywhere = false;
	for (TerrainArea *v : find_shapes()) {
		if (!v->get_enabled() || (v->is_hole() && !v->is_lake()) || (v->is_protect() && !v->is_scatter())) continue;
		const AABB b = v->get_bounds();
		if (b.size != Vector3()) areas.push_back(b.grow(ground_reach + cs));
	}
	if (everywhere) return;
	sc::Hasher seen; // (asked for every second: nothing to do while the shapes and the changes are the same)
	seen.word(ground_revision);
	seen.word(delta.cells.size());
	seen.word(paint.cells.size());
	seen.word(color.cells.size());
	for (const AABB &a : areas) seen.bytes(&a, sizeof(a));
	if (reconciled == (seen.h | 1u)) return;
	reconciled = seen.h | 1u;
	auto covered = [&](const std::pair<int, int> &c) {
		const float x0 = c.first * cs, z0 = c.second * cs, x1 = x0 + cs, z1 = z0 + cs;
		for (const AABB &a : areas) {
			if (x1 >= a.position.x && x0 <= a.position.x + a.size.x && z1 >= a.position.z && z0 <= a.position.z + a.size.z) return true;
		}
		return false;
	};
	std::set<std::pair<int, int>> stray, all;
	for (const auto &kv : delta.cells) all.insert(kv.first);
	for (const auto &kv : paint.cells) all.insert(kv.first);
	for (const auto &kv : color.cells) all.insert(kv.first);
	for (const auto &c : all) {
		if (covered(c)) continue;
		if (reconcile_queued.insert(c).second) stray.insert(c);
	}
	for (auto it = reconcile_queued.begin(); it != reconcile_queued.end();) { // forget cells that are covered again or gone
		if (!all.count(*it) || covered(*it)) it = reconcile_queued.erase(it);
		else ++it;
	}
	if (!stray.empty()) mark_removed_cells(stray, "terrain changes nothing explains any more");
}

// N1: the same for scattered instances. A recorded cell of mesh M is explained when an enabled Scatter or Patch area with a
// profile that uses M (of this node or another node on the terrain, D7) reaches it. Anything else was left behind (an area
// deleted while its cleanup could not run, a scene closed first) and is redone, which clears it. Hand-painted instances
// are never in the record, so they are never touched.
void TerrainScatter::reconcile_instances() {
	if (!Engine::get_singleton()->is_editor_hint() || is_read_only()) return;
	Object *terrain = get_terrain();
	if (!terrain) return;
	load_record();
	if (record.cells.empty()) {
		reconcile_inst_queued.clear();
		return;
	}
	const float cs = T3D_CELL * (float)(double)terrain->call("get_vertex_spacing");
	const int cpr = (int)(int64_t)terrain->call("get_region_size") / T3D_CELL;
	if (cs <= 0.f || cpr <= 0) return;
	std::map<int, std::vector<AABB>> reach; // mesh id -> where it may be placed (area bounds, one cell wider)
	std::vector<TerrainScatter *> nodes = nodes_on_terrain(terrain, this);
	nodes.push_back(this);
	for (TerrainScatter *n : nodes) {
		for (TerrainArea *v : n->find_shapes()) { // as build_snapshot picks them (1.1: paths with a profile too)
			if (v->is_sculpt() || !v->get_enabled() || !(v->is_scatter() || v->is_patch() || Object::cast_to<TerrainPath>(v))) continue;
			const Ref<ScatterProfile> prof = v->get_profile();
			const AABB b = v->get_bounds();
			if (prof.is_null() || b.size == Vector3()) continue;
			std::vector<int> ids;
			collect_owned_ids(prof, ids);
			for (int id : ids) reach[id].push_back(b.grow(cs));
		}
	}
	std::set<std::pair<int, int>> stray;
	for (const auto &kv : record.cells) {
		const sc::CellKey &k = kv.first;
		const int cx = k.rx * cpr + k.kx, cz = k.rz * cpr + k.kz;
		const float x0 = cx * cs, z0 = cz * cs, x1 = x0 + cs, z1 = z0 + cs;
		bool covered = false;
		auto it = reach.find(k.mid);
		if (it != reach.end()) {
			for (const AABB &a : it->second) {
				if (x1 >= a.position.x && x0 <= a.position.x + a.size.x && z1 >= a.position.z && z0 <= a.position.z + a.size.z) {
					covered = true;
					break;
				}
			}
		}
		if (covered) {
			reconcile_inst_queued.erase(k);
			continue;
		}
		if (!reconcile_inst_queued.insert(k).second) continue; // queued before: once is enough
		stray.insert({ cx, cz });
		extra_clear_ids.insert(k.mid); // cleared there even when no layer owns the mesh any more
	}
	for (auto it = reconcile_inst_queued.begin(); it != reconcile_inst_queued.end();) { // forget keys no longer recorded
		if (!record.cells.count(*it)) it = reconcile_inst_queued.erase(it);
		else ++it;
	}
	if (!stray.empty()) {
		UtilityFunctions::print("TerrainScatter '", get_name(), "': ", (int64_t)stray.size(), " cell(s) hold scattered instances that no area explains any more (left by an area removed earlier); clearing them.");
		mark_removed_cells(stray, "scattered instances nothing explains any more");
	}
}

// ------------------------------------------------------------------ F1: non-destructive terrain changes
bool TerrainScatter::terrain_writes_allowed() const {
	// Editor only: a game uses the terrain as saved. (Recomputing there without the sidecar file, which an export may
	// not include, would add every change a second time.)
	// Testing only: the environment variable T3D_SCATTER_TEST_TERRAIN_CHANGES=1 lets a game session make them too (in
	// memory: nothing is saved), so path paint and carving can be checked from a script.
	static const bool test_override = OS::get_singleton() && OS::get_singleton()->get_environment("T3D_SCATTER_TEST_TERRAIN_CHANGES") == "1";
	return Engine::get_singleton()->is_editor_hint() || test_override;
}

bool TerrainScatter::terrain_changes_active() const {
	return terrain_changes && terrain_writes_allowed();
}

bool TerrainScatter::terrain_changes_seen() {
	if (!terrain_changes) return false;
	if (terrain_writes_allowed()) return true;
	// A game: only with this node's record of its changes, which gives the terrain they started from. Without it (an
	// export that left the data files out) the terrain as saved is all there is.
	return !terrain_delta().empty() || !terrain_paint().empty() || !paint.rule_cells.empty() || !terrain_color().empty();
}

String TerrainScatter::terrain_file_name(const char *p_kind) const {
	return String("scatter_terrain_") + p_kind + "_" + (scatter_uid.is_empty() ? String(get_name()) : scatter_uid) + ".dat";
}

String TerrainScatter::get_delta_path() const {
	return data_file(SUB_TERRAIN, terrain_file_name("delta"));
}

void TerrainScatter::load_delta() {
	if (delta_loaded && file_checked_now(FILE_DELTA)) return;
	const String path = get_delta_path();
	if (delta_loaded && (path == delta_loaded_path || path.is_empty())) return;
	if (delta_loaded && delta_dirty && delta_loaded_path.is_empty() && !path.is_empty()) { // kept in memory until now
		delta_loaded_path = path;
		return;
	}
	delta = sc::DeltaStore();
	delta_loaded = true;
	delta_loaded_path = path;
	delta_dirty = false;
	if (path.is_empty() || !FileAccess::file_exists(path)) return;
	const PackedByteArray bytes = FileAccess::get_file_as_bytes(path);
	const std::string raw(reinterpret_cast<const char *>(bytes.ptr()), (size_t)bytes.size());
	if (!sc::DeltaStore::parse(raw, delta)) {
		delta = sc::DeltaStore();
		if (note_newer_file(raw, "SCTD", path)) return; // a newer version wrote it: read only, never overwritten
		UtilityFunctions::push_warning(String("TerrainScatter: could not read the terrain-change record '") + path + "'. Changes this node made earlier stay in the terrain but can no longer be moved or removed automatically.");
	}
}

void TerrainScatter::save_delta() {
	if (refuse_writes()) return;
	if (!delta_dirty || !Engine::get_singleton()->is_editor_hint()) return;
	if (!file_flush) return; // N1: kept in memory until the scene (and with it the terrain) is saved: flush_data_files
	const String path = get_delta_path();
	if (path.is_empty()) {
		if (!delta_unsaved_warned && !delta.empty()) {
			delta_unsaved_warned = true;
			UtilityFunctions::push_warning("TerrainScatter: the terrain data has no directory yet, so the record of this node's terrain changes is kept for this editor session only. Save the terrain data to a directory.");
		}
		return;
	}
	if (delta.empty()) {
		if (FileAccess::file_exists(path)) DirAccess::remove_absolute(path);
		delta_dirty = false;
		return;
	}
	DirAccess::make_dir_recursive_absolute(path.get_base_dir());
	Ref<FileAccess> f = FileAccess::open(path, FileAccess::WRITE);
	if (f.is_null()) {
		UtilityFunctions::push_warning(String("TerrainScatter: could not write the terrain-change record '") + path + "'.");
		return;
	}
	const std::string raw = delta.serialize();
	PackedByteArray bytes;
	bytes.resize((int64_t)raw.size());
	memcpy(bytes.ptrw(), raw.data(), raw.size());
	f->store_buffer(bytes);
	delta_dirty = false;
}

const sc::DeltaStore &TerrainScatter::terrain_delta() {
	load_delta();
	return delta;
}

void TerrainScatter::write_delta_cell(int p_cx, int p_cz, const float *p_new, int p_region_size) {
	load_delta();
	const int n = sc::DeltaStore::N;
	const std::vector<float> *old = delta.find(p_cx, p_cz);
	float diff[sc::DeltaStore::PIXELS];
	float maxd = 0.f;
	for (int k = 0; k < sc::DeltaStore::PIXELS; k++) {
		diff[k] = p_new[k] - (old ? (*old)[k] : 0.f);
		maxd = std::max(maxd, std::fabs(diff[k]));
	}
	if (maxd < sc::DeltaStore::EPS) return;
	const std::pair<int, int> cell(p_cx, p_cz);
	if (recorder.active && !recorder.overflow && recorder.delta_before.find(cell) == recorder.delta_before.end()) {
		recorder.delta_before[cell] = old ? *old : std::vector<float>();
	}
	const int per = p_region_size / n;
	const int rx = sc::TerrainView::floor_div(p_cx, per), rz = sc::TerrainView::floor_div(p_cz, per);
	std::vector<float> &buf = height_diffs[{ rx, rz }][cell];
	if (buf.empty()) buf.assign(diff, diff + sc::DeltaStore::PIXELS);
	else
		for (int k = 0; k < sc::DeltaStore::PIXELS; k++) buf[k] += diff[k];
	delta.put(p_cx, p_cz, p_new);
	delta_dirty = true;
	delta_changed_cells.insert(cell);
}

static void update_collision(Object *p_terrain, const std::vector<Vector2i> &locs) {
	if (p_terrain->has_method("get_collision")) {
		Object *col = p_terrain->call("get_collision");
		if (col && col->has_method("update")) {
			const bool dynamic = col->has_method("is_dynamic_mode") && (bool)col->call("is_dynamic_mode");
			if (dynamic) col->call("update", Vector2i(INT32_MAX, INT32_MAX), true);
			else
				for (const Vector2i &l : locs) col->call("update", l, false);
		}
	}
}

void TerrainScatter::flush_heights(Object *p_terrain, bool p_live) {
	if (height_diffs.empty() || !p_terrain) return;
	Object *data = get_data(p_terrain);
	if (!data) {
		height_diffs.clear();
		return;
	}
	const int rs = (int)(int64_t)p_terrain->call("get_region_size");
	std::vector<Ref<Resource>> edited;
	std::vector<Vector2i> locs;
	for (auto &kv : height_diffs) {
		const Vector2i loc(kv.first.first, kv.first.second);
		Ref<Resource> region = data->call("get_region", loc);
		if (region.is_null()) continue;
		Ref<Image> hm = region->call("get_height_map");
		if (hm.is_null() || hm->get_format() != Image::FORMAT_RF || hm->get_width() != rs || hm->get_height() != rs) continue;
		float *h = reinterpret_cast<float *>(hm->ptrw()); // in place (a buffer someone still holds is copied first)
		const int n = sc::DeltaStore::N, per = rs / n;
		for (const auto &c : kv.second) {
			float *row = h + (size_t)(c.first.second - loc.y * per) * n * rs + (c.first.first - loc.x * per) * n;
			const float *d = c.second.data();
			for (int j = 0; j < n; j++, row += rs, d += n)
				for (int i = 0; i < n; i++)
					if (d[i] != 0.f && !std::isnan(row[i])) row[i] += d[i];
		}
		region->call("set_edited", true);
		region->call("set_modified", true);
		if (!p_live) { // Terrain3DRegion::calc_height_range, without a call per pixel
			float lo = std::numeric_limits<float>::max(), hi = -std::numeric_limits<float>::max();
			for (size_t i = 0; i < (size_t)rs * rs; i++) {
				if (h[i] < lo) lo = h[i];
				if (h[i] > hi) hi = h[i];
			}
			const Vector2 range(lo, hi);
			if ((Vector2)region->call("get_height_range") != range) region->call("set_height_range", range);
		}
		else sculpt_live_regions.insert(kv.first);
		edited.push_back(region);
		locs.push_back(loc);
	}
	height_diffs.clear();
	if (!edited.empty()) {
		ground_revision++;
		data->call("update_maps", 0 /* TYPE_HEIGHT */, false, false);
		for (const Ref<Resource> &r : edited) r->call("set_edited", false);
		if (p_live) return; // E1: the height range and the collision follow when the stroke ends
		data->call("calc_height_range", false);
		update_collision(p_terrain, locs);
	}
}

void TerrainScatter::finish_heights(Object *p_terrain, const std::set<std::pair<int, int>> &p_regions) {
	Object *data = get_data(p_terrain);
	if (!data || p_regions.empty()) return;
	std::vector<Vector2i> locs;
	for (const auto &r : p_regions) {
		Ref<Resource> region = data->call("get_region", Vector2i(r.first, r.second));
		if (region.is_null()) continue;
		region->call("calc_height_range");
		locs.push_back(Vector2i(r.first, r.second));
	}
	data->call("calc_height_range", false);
	update_collision(p_terrain, locs);
	live_rules_regions_changed(p_regions, true);
}

void TerrainScatter::cascade_ground_changes() {
	// D7 terrain cascade: every later node's starting terrain changed in these cells (plus a ring: its objects near the
	// cell border may sit on it)
	if (!delta_changed_cells.empty()) {
		std::set<std::pair<int, int>> ring;
		for (const auto &c : delta_changed_cells)
			for (int dz = -1; dz <= 1; dz++)
				for (int dx = -1; dx <= 1; dx++) ring.insert({ c.first + dx, c.second + dz });
		delta_changed_cells.clear();
		bool after = false;
		for (TerrainScatter *ts : get_stack()) {
			if (ts == this) {
				after = true;
				continue;
			}
			if (after) ts->mark_cells_dirty(ring, (String("the terrain under it changed (TerrainScatter '") + String(get_name()) + "')").utf8().get_data());
		}
	}
}

void TerrainScatter::flush_ground(Object *p_terrain) {
	flush_heights(p_terrain);
	flush_controls(p_terrain);
	flush_colors(p_terrain);
	cascade_ground_changes();
}

// ------------------------------------------------------------------ D2: ground paint
String TerrainScatter::get_paint_path() const {
	return data_file(SUB_TERRAIN, terrain_file_name("paint"));
}

void TerrainScatter::load_paint() {
	if (paint_loaded && file_checked_now(FILE_PAINT)) return;
	const String path = get_paint_path();
	if (paint_loaded && (path == paint_loaded_path || path.is_empty())) return;
	if (paint_loaded && paint_dirty && paint_loaded_path.is_empty() && !path.is_empty()) {
		paint_loaded_path = path;
		return;
	}
	paint = sc::PaintStore();
	paint_loaded = true;
	paint_loaded_path = path;
	paint_dirty = false;
	if (path.is_empty()) return;
	if (FileAccess::file_exists(path)) {
		const PackedByteArray bytes = FileAccess::get_file_as_bytes(path);
		if (!sc::PaintStore::parse(std::string(reinterpret_cast<const char *>(bytes.ptr()), (size_t)bytes.size()), paint) &&
				!note_newer_file(std::string(reinterpret_cast<const char *>(bytes.ptr()), (size_t)bytes.size()), "SCTP", path)) {
			UtilityFunctions::push_warning(String("TerrainScatter: could not read the ground-paint record '") + path + "'. Paint this node made earlier stays in the terrain but can no longer be moved or removed automatically.");
			paint = sc::PaintStore();
		}
	}
	// texture overrides: "SCTR", version, size of the record, then the record compressed (zstd)
	const String rpath = get_rules_path();
	if (rpath.is_empty() || !FileAccess::file_exists(rpath)) return;
	const PackedByteArray rb = FileAccess::get_file_as_bytes(rpath);
	const std::string raw(reinterpret_cast<const char *>(rb.ptr()), (size_t)rb.size());
	bool ok = false;
	if (raw.size() >= 12 && raw.compare(0, 4, "SCTR") == 0) {
		uint32_t ver, size;
		std::memcpy(&ver, raw.data() + 4, 4);
		std::memcpy(&size, raw.data() + 8, 4);
		if (ver == 1) {
			const PackedByteArray body = rb.slice(12).decompress((int64_t)size, FileAccess::COMPRESSION_ZSTD);
			ok = body.size() == (int64_t)size && sc::PaintStore::parse_rules(std::string(reinterpret_cast<const char *>(body.ptr()), (size_t)body.size()), paint);
		}
	}
	if (!ok && !note_newer_file(raw, "SCTR", rpath)) {
		UtilityFunctions::push_warning(String("TerrainScatter: could not read the texture-override record '") + rpath + "'. Textures the overrides wrote stay in the terrain as if you had painted them.");
		paint.rule_cells.clear();
	}
}

void TerrainScatter::save_paint() {
	if (refuse_writes()) return;
	if (!paint_dirty || !Engine::get_singleton()->is_editor_hint()) return;
	if (!file_flush) return; // N1: kept in memory until the scene (and with it the terrain) is saved: flush_data_files
	const String path = get_paint_path();
	if (path.is_empty()) return; // the delta's warning covers it
	const String rpath = get_rules_path(); // texture overrides: their own file, compressed (a whole terrain's worth)
	if (paint.rule_cells.empty()) {
		if (FileAccess::file_exists(rpath)) DirAccess::remove_absolute(rpath);
	} else {
		const std::string raw = paint.serialize_rules();
		PackedByteArray body;
		body.resize((int64_t)raw.size());
		memcpy(body.ptrw(), raw.data(), raw.size());
		const PackedByteArray packed = body.compress(FileAccess::COMPRESSION_ZSTD);
		PackedByteArray out;
		out.resize(12);
		const uint32_t head[2] = { 1u, (uint32_t)raw.size() };
		memcpy(out.ptrw(), "SCTR", 4);
		memcpy(out.ptrw() + 4, head, 8);
		out.append_array(packed);
		DirAccess::make_dir_recursive_absolute(rpath.get_base_dir());
		Ref<FileAccess> f = FileAccess::open(rpath, FileAccess::WRITE);
		if (f.is_null()) {
			UtilityFunctions::push_warning(String("TerrainScatter: could not write the texture-override record '") + rpath + "'.");
			return;
		}
		f->store_buffer(out);
	}
	if (paint.cells.empty()) {
		if (FileAccess::file_exists(path)) DirAccess::remove_absolute(path);
		paint_dirty = false;
		return;
	}
	DirAccess::make_dir_recursive_absolute(path.get_base_dir());
	Ref<FileAccess> f = FileAccess::open(path, FileAccess::WRITE);
	if (f.is_null()) {
		UtilityFunctions::push_warning(String("TerrainScatter: could not write the ground-paint record '") + path + "'.");
		return;
	}
	const std::string raw = paint.serialize();
	PackedByteArray bytes;
	bytes.resize((int64_t)raw.size());
	memcpy(bytes.ptrw(), raw.data(), raw.size());
	f->store_buffer(bytes);
	paint_dirty = false;
}

String TerrainScatter::get_rules_path() const {
	return data_file(SUB_TERRAIN, terrain_file_name("rules"));
}

const sc::PaintStore &TerrainScatter::terrain_paint() {
	load_paint();
	return paint;
}

void TerrainScatter::queue_paint_cell(int p_cx, int p_cz, const int *p_tex, const float *p_blend, int p_region_size, const std::vector<uint32_t> *p_mask, const std::vector<uint32_t> *p_bits,
		const std::vector<uint16_t> *p_rule) {
	load_paint();
	bool any = false;
	if (p_tex)
		for (int k = 0; k < sc::PaintStore::PIXELS && !any; k++) any = p_tex[k] >= 0;
	const bool patch = p_mask && !p_mask->empty(); // E1
	bool rule = false; // texture overrides
	if (p_rule && p_rule->size() == (size_t)sc::PaintStore::PIXELS)
		for (int k = 0; k < sc::PaintStore::PIXELS && !rule; k++) rule = (*p_rule)[k] != sc::ctl::RULE_NONE;
	if (!any && !patch && !rule && !paint.find(p_cx, p_cz) && !paint.find_rule(p_cx, p_cz)) return; // nothing to paint, nothing to take back
	PaintJob j;
	j.cx = p_cx;
	j.cz = p_cz;
	if (any) {
		j.tex.assign(p_tex, p_tex + sc::PaintStore::PIXELS);
		j.blend.assign(p_blend, p_blend + sc::PaintStore::PIXELS);
	}
	if (patch) {
		j.mask = *p_mask;
		j.bits = *p_bits;
	}
	if (rule) j.rule = *p_rule;
	const int per = p_region_size / sc::PaintStore::N;
	paint_jobs[{ sc::TerrainView::floor_div(p_cx, per), sc::TerrainView::floor_div(p_cz, per) }].push_back(std::move(j));
}

TerrainScatter::AutoShade TerrainScatter::get_autoshade(Object *p_terrain) {
	AutoShade r;
	if (!p_terrain) return r; // no terrain found (yet): this used to crash the editor
	Object *mat = p_terrain->call("get_material");
	if (!mat) return r;
	if (mat->has_method("get_auto_shader_enabled")) r.on = mat->call("get_auto_shader_enabled");
	else if (mat->has_method("get_auto_shader")) r.on = mat->call("get_auto_shader");
	if (!mat->has_method("get_shader_param")) return r;
	const Variant a = mat->call("get_shader_param", "auto_slope"), b = mat->call("get_shader_param", "auto_height_reduction");
	const Variant c = mat->call("get_shader_param", "auto_base_texture"), d = mat->call("get_shader_param", "auto_overlay_texture");
	if (a.get_type() == Variant::FLOAT || a.get_type() == Variant::INT) r.slope = (float)(double)a;
	if (b.get_type() == Variant::FLOAT || b.get_type() == Variant::INT) r.reduction = (float)(double)b;
	if (c.get_type() == Variant::INT || c.get_type() == Variant::FLOAT) r.base = (int)(int64_t)c;
	if (d.get_type() == Variant::INT || d.get_type() == Variant::FLOAT) r.over = (int)(int64_t)d;
	return r;
}

// ------------------------------------------------------------------ texture overrides
// A stack of ScatterTextureOverride over Terrain3D's autoshader (core/texture_rules.h). Worked out per region when a snapshot
// is built, kept by content (the rules, the region's and its neighbours' heights and holes, the paths and protect areas),
// so only regions whose ground or rules changed are redone. Each cell then writes its part with the paint (apply_cell),
// on autoshaded pixels only. Written in the editor only, like every terrain change: a game draws what was saved (and works
// the rules out only so the layers' texture filters see what the editor's saw).
bool TerrainScatter::rules_reach_layers() const {
	auto reads = [](const Ref<ScatterProfile> &p) {
		if (p.is_null()) return false;
		const Array ls = p->get_layers();
		for (int i = 0; i < ls.size(); i++) {
			const ScatterLayer *l = Object::cast_to<ScatterLayer>((Object *)ls[i]);
			if (l && (!l->get_allowed_textures().is_empty() || !l->get_forbidden_textures().is_empty() || !l->get_texture_override_masks().is_empty())) return true;
		}
		return false;
	};
	// this node and the nodes after it in the stack see this node's rule textures (the ones before it don't)
	const std::vector<TerrainScatter *> st = get_stack();
	bool mine = st.empty();
	std::vector<const TerrainScatter *> nodes;
	for (TerrainScatter *ts : st) {
		if (ts == this) mine = true;
		if (mine) nodes.push_back(ts);
	}
	if (st.empty()) nodes.push_back(this);
	for (const TerrainScatter *ts : nodes) {
		if (reads(ts->profile)) return true;
		for (TerrainArea *v : ts->find_shapes())
			if (reads(v->get_profile())) return true;
		for (TerrainPath *pth : ts->find_paths())
			if (reads(pth->get_profile())) return true;
	}
	return false;
}

bool TerrainScatter::rules_active() {
	if (!terrain_changes_seen()) return false;
	for (int i = 0; i < baked_texture_overrides.size(); i++) {
		const ScatterTextureOverride *r = Object::cast_to<ScatterTextureOverride>((Object *)baked_texture_overrides[i]);
		if (r && r->get_enabled() && r->get_texture() >= 0 && r->get_texture() < 32) return true;
	}
	return false;
}

PackedStringArray TerrainScatter::get_texture_override_names() const {
	Object *terrain = get_terrain();
	Object *assets = nullptr;
	if (terrain) {
		Variant a = terrain->call("get_assets");
		assets = a;
	}
	PackedStringArray out;
	for (int i = 0; i < texture_overrides.size(); i++) {
		const ScatterTextureOverride *r = Object::cast_to<ScatterTextureOverride>((Object *)texture_overrides[i]);
		if (!r || !r->get_enabled() || r->get_texture() < 0 || r->get_texture() > 31) continue;
		const String n = r->mask_name(assets);
		if (!out.has(n)) out.push_back(n);
	}
	return out;
}

std::vector<String> TerrainScatter::baked_rule_names() const {
	Object *terrain = get_terrain();
	Object *assets = nullptr;
	if (terrain) {
		Variant a = terrain->call("get_assets");
		assets = a;
	}
	std::vector<String> out;
	for (int i = 0; i < baked_texture_overrides.size(); i++) {
		const ScatterTextureOverride *r = Object::cast_to<ScatterTextureOverride>((Object *)baked_texture_overrides[i]);
		if (!r || !r->get_enabled() || r->get_texture() < 0 || r->get_texture() > 31) continue;
		const String n = r->mask_name(assets);
		if (std::find(out.begin(), out.end(), n) == out.end()) out.push_back(n);
	}
	return out;
}

int TerrainScatter::mask_group(Snapshot &r_snap, const String &p_name) {
	if (!rule_name_set.count(p_name)) return -1;
	for (size_t i = 0; i < r_snap.mask_groups.size(); i++)
		if (r_snap.mask_groups[i] == p_name) return (int)i;
	r_snap.mask_groups.push_back(p_name);
	return (int)r_snap.mask_groups.size() - 1;
}

sc::TextureRuleSet TerrainScatter::build_rule_set(Object *p_terrain, const std::vector<String> *p_groups) const {
	sc::TextureRuleSet set;
	Object *assets = nullptr;
	if (p_groups && !p_groups->empty() && p_terrain) {
		Variant a = p_terrain->call("get_assets");
		assets = a;
		set.groups = (int)p_groups->size();
	}
	if (baked_autoshade.size() == 4) { // the bake's (a live change of the material waits for Bake)
		set.auto_slope = baked_autoshade[0];
		set.auto_reduction = baked_autoshade[1];
		set.auto_base = (int)baked_autoshade[2];
		set.auto_over = (int)baked_autoshade[3];
	} else if (p_terrain) {
		const AutoShade as = get_autoshade(p_terrain);
		set.auto_slope = as.slope;
		set.auto_reduction = as.reduction;
		set.auto_base = as.base;
		set.auto_over = as.over;
	}
	for (int i = 0; i < baked_texture_overrides.size(); i++) { // what is written is always the last bake
		const ScatterTextureOverride *r = Object::cast_to<ScatterTextureOverride>((Object *)baked_texture_overrides[i]);
		if (!r || !r->get_enabled() || r->get_texture() < 0 || r->get_texture() > 31) continue;
		sc::TextureRule t;
		scatter_core_rule(r, t);
		if (set.groups > 0) {
			const String n = r->mask_name(assets);
			for (size_t g = 0; g < p_groups->size(); g++)
				if ((*p_groups)[g] == n) t.group = (int)g;
		}
		set.rules.push_back(t);
	}
	return set;
}

bool TerrainScatter::build_rule_words(const std::shared_ptr<Snapshot> &p_snap, Object *p_terrain, std::map<std::pair<int, int>, RuleRegion> &r_cache, bool p_async) {
	Snapshot &r_snap = *p_snap;
	const sc::TextureRuleSet set = build_rule_set(p_terrain, &r_snap.mask_groups);
	if (set.empty()) return true;
	r_snap.hash_regions();
	const int rs = r_snap.region_size;
	const size_t np = (size_t)rs * rs;
	sc::Hasher env; // what every region's words depend on besides its ground
	env.word(set.hash());
	env.f(r_snap.vertex_spacing);
	env.i(rs);
	if (set.uses_paths()) sc::hash_paths(env, r_snap.scatter_paths.get());
	env.word(r_snap.protect_ground.size());
	for (const auto &m : r_snap.protect_ground) sc::hash_mask(env, m.get());
	std::map<std::pair<int, int>, uint64_t> ground; // each region's heights and holes
	for (const auto &kv : r_snap.terrain.regions) {
		sc::Hasher h;
		h.word(kv.second.height_hash);
		h.word(kv.second.hole_hash);
		ground[{ (int32_t)(kv.first >> 32), (int32_t)(uint32_t)kv.first }] = h.h;
	}
	std::map<std::pair<int, int>, RuleRegion> next;
	std::vector<std::pair<int, int>> todo;
	std::vector<uint64_t> keys;
	for (const auto &g : ground) {
		sc::Hasher k; // slopes and hollows look across the region's edges: its neighbours' ground counts too
		k.word(env.h);
		for (int dz = -1; dz <= 1; dz++)
			for (int dx = -1; dx <= 1; dx++) {
				const auto it = ground.find({ g.first.first + dx, g.first.second + dz });
				k.word(it == ground.end() ? 0 : it->second);
			}
		const auto c = r_cache.find(g.first);
		if (c != r_cache.end() && c->second.key == k.h && c->second.words) {
			next[g.first] = c->second;
			continue;
		}
		todo.push_back(g.first);
		keys.push_back(k.h);
	}
	if (!todo.empty()) {
		const uint64_t t0 = Time::get_singleton()->get_ticks_usec();
		auto job = std::make_unique<GroundJob>();
		job->snap = p_snap;
		job->rules = set;
		job->regions = todo;
		job->keys = keys;
		job->words.resize(todo.size());
		job->masks.resize(todo.size());
		auto region = [](void *p_job, uint32_t i) {
			GroundJob &j = *static_cast<GroundJob *>(p_job);
			const std::pair<int, int> &reg = j.regions[i];
			auto out = std::make_shared<std::vector<uint16_t>>((size_t)j.snap->region_size * j.snap->region_size);
			std::shared_ptr<std::vector<uint8_t>> mask;
			if (j.rules.groups > 0) mask = std::make_shared<std::vector<uint8_t>>(out->size() * j.rules.groups);
			sc::texture_rules_region(j.snap->terrain, reg.first, reg.second, j.rules, j.snap->scatter_paths.get(), j.snap->protect_ground, out->data(), mask ? mask->data() : nullptr);
			if (mask && std::all_of(mask->begin(), mask->end(), [](uint8_t v) { return v == 0; })) mask.reset(); // shows nowhere here: keep nothing
			j.words[i] = out;
			j.masks[i] = mask;
		};
		WorkerThreadPool *pool = WorkerThreadPool::get_singleton();
		const bool resume = p_async && paths_moving(); // a dragged path: no pause at every step, and it won't be the same again
		const bool background = resume || (p_async && (int)todo.size() > ASYNC_REGIONS && ground_retries < 4);
		job->group = pool->add_native_group_task(region, job.get(), (int)todo.size(), -1, !background, "TerrainScatter texture overrides");
		if (background) {
			if (!resume) ground_retries++;
			job->resume = resume;
			job->serial = queue_serial;
			job->preview = use_preview;
			r_cache = std::move(next);
			ground_job = std::move(job);
			return false;
		}
		pool->wait_for_group_task_completion(job->group);
		for (size_t i = 0; i < todo.size(); i++) next[todo[i]] = { keys[i], job->words[i], job->masks[i] };
		if (debug_log) UtilityFunctions::print("TerrainScatter '", get_name(), "': texture overrides worked out for ", (int64_t)todo.size(), " region(s) in ", (Time::get_singleton()->get_ticks_usec() - t0) / 1000.0, " ms (", (int64_t)(ground.size() - todo.size()), " unchanged).");
	}
	r_cache = std::move(next);
	for (const auto &kv : r_cache) r_snap.rule_words[kv.first] = kv.second.words;
	if (set.groups > 0) { // the layers' texture override masks read this
		sc::Hasher mh; // every region's key covers the rules (with their groups), paths, protect areas and ground
		for (const auto &kv : r_cache) {
			mh.i(kv.first.first);
			mh.i(kv.first.second);
			mh.word(kv.second.key);
		}
		r_snap.rule_mask_hash = mh.h;
		auto view = std::make_shared<sc::RuleMaskView>();
		view->region_size = rs;
		view->vertex_spacing = r_snap.vertex_spacing;
		view->groups = set.groups;
		for (const auto &kv : r_cache)
			if (kv.second.masks) view->regions[sc::TerrainView::key(kv.first.first, kv.first.second)] = kv.second.masks;
		r_snap.rule_masks = view;
		for (auto &vs : r_snap.volumes) vs->scene.rule_masks = view;
	}
	return true;
}

void TerrainScatter::set_texture_overrides(const Array &p_rules) {
	texture_overrides = scatter_upgrade_overrides(p_rules); // old scenes: ScatterTextureRule -> ScatterTextureOverride
	connect_rules();
	on_rules_changed();
}

// Listens to `changed` on every rule (editing a value redoes the rules).
void TerrainScatter::connect_rules() {
	const Callable cb = callable_mp(this, &TerrainScatter::on_rules_changed);
	for (Ref<Resource> &r : rule_watched)
		if (r.is_valid() && r->is_connected("changed", cb)) r->disconnect("changed", cb);
	rule_watched.clear();
	for (int i = 0; i < texture_overrides.size(); i++) {
		Ref<Resource> r = texture_overrides[i];
		if (r.is_null() || r->is_connected("changed", cb)) continue;
		r->connect("changed", cb);
		rule_watched.push_back(r);
	}
}

// A rule edit writes nothing: the editor's terrain shader shows it live (scatter_live_rules.cpp) until Bake.
void TerrainScatter::on_rules_changed() {
	if (!is_inside_tree()) return; // loading: what the rules wrote is in the terrain already
	if (!is_read_only()) data_version = wanted_data_version();
	live.params_dirty = true;
	update_rules_baked_state();
	refresh_warnings();
}

// Every cell of every region (with rules), and every cell the rules wrote before (to take them back where they stop).
void TerrainScatter::mark_rules_dirty(const char *p_reason) {
	Object *terrain = get_terrain();
	Object *data = get_data(terrain);
	if (!terrain || !data) return;
	// rule_dirty: when the queue fires, cells that need nothing else only get their rule words repainted
	const bool was_empty = dirty.empty() && rule_dirty.empty();
	const size_t before = rule_dirty.size();
	load_paint();
	for (const auto &kv : paint.rule_cells) rule_dirty.insert(kv.first);
	if (rules_active()) {
		const int rc = (int)(int64_t)terrain->call("get_region_size") / T3D_CELL;
		const Array locs = data->call("get_region_locations");
		for (int i = 0; i < locs.size(); i++) {
			const Vector2i l = locs[i];
			for (int cz = 0; cz < rc; cz++)
				for (int cx = 0; cx < rc; cx++) rule_dirty.insert({ l.x * rc + cx, l.y * rc + cz });
		}
	}
	if (was_empty) dirty_timer = SETTINGS_THROTTLE_SEC;
	else dirty_timer = std::min(dirty_timer, SETTINGS_THROTTLE_SEC);
	if (debug_log) UtilityFunctions::print("TerrainScatter '", get_name(), "': ", p_reason, ", ", (int64_t)(rule_dirty.size() - before), " cell(s) newly marked for texture overrides.");
}

// The data version this node's saved data needs (plugin_version.h): a scene without texture overrides stays readable and
// editable by the plugin versions before them.
int TerrainScatter::wanted_data_version() const {
	// zones, modules with filters, layers that fill a path and points with their own banks: an older plugin would place
	// them all along the path or in rows, carve the path's own banks, and lose the settings on saving
	if (is_inside_tree())
		for (TerrainPath *pth : find_paths())
			if (pth->uses_rules()) return T3DS_DATA_VERSION;
	for (const TerrainArea *l : TerrainArea::lakes())
		if (is_inside_tree() && l->get_scatter() == this) return T3DS_DATA_VERSION_NO_ZONES;
	auto masks = [](const Ref<ScatterProfile> &p) {
		if (p.is_null()) return false;
		const Array ls = p->get_layers();
		for (int i = 0; i < ls.size(); i++) {
			const ScatterLayer *l = Object::cast_to<ScatterLayer>((Object *)ls[i]);
			if (l && !l->get_texture_override_masks().is_empty()) return true;
		}
		return false;
	};
	bool uses_masks = masks(profile);
	if (is_inside_tree()) {
		for (TerrainArea *v : find_shapes()) uses_masks = uses_masks || masks(v->get_profile());
		for (TerrainPath *pth : find_paths()) uses_masks = uses_masks || masks(pth->get_profile());
	}
	// layers' texture override masks: an older plugin would scatter those layers everywhere and write that
	if (uses_masks || !texture_overrides.is_empty() || !baked_texture_overrides.is_empty() || !paint.rule_cells.empty()) return T3DS_DATA_VERSION_NO_LAKES;
	return T3DS_DATA_VERSION_NO_RULES;
}

void TerrainScatter::flush_controls(Object *p_terrain) {
	if (paint_jobs.empty() || !p_terrain) return;
	Object *data = get_data(p_terrain);
	if (!data) {
		paint_jobs.clear();
		return;
	}
	load_paint();
	const int rs = (int)(int64_t)p_terrain->call("get_region_size");
	const int n = sc::PaintStore::N, per = rs / n;
	const float vs = (float)(double)p_terrain->call("get_vertex_spacing");
	// D2: painted pixels leave the autoshader (it would hide the paint). Their base becomes the autoshader texture that
	// dominates there, worked out like Terrain3D's shader, so the ground around the paint looks the same.
	const AutoShade as = get_autoshade(p_terrain);
	std::vector<Vector2i> hole_regions;
	std::vector<Ref<Resource>> edited;
	for (auto &kv : paint_jobs) {
		const Vector2i loc(kv.first.first, kv.first.second);
		Ref<Resource> region = data->call("get_region", loc);
		if (region.is_null()) continue;
		Ref<Image> cm = region->call("get_control_map");
		if (cm.is_null() || cm->get_format() != Image::FORMAT_RF || cm->get_width() != rs || cm->get_height() != rs) continue;
		const PackedByteArray bytes = cm->get_data(); // (shared; the image gets its own only when something changes)
		const uint32_t *c = reinterpret_cast<const uint32_t *>(bytes.ptr());
		uint32_t *cw = nullptr;
		PackedByteArray hbytes; // current heights (with this node's changes), only when an autoshaded pixel is painted
		const float *hh = nullptr;
		bool holes = false; // E1: a hole was cut or closed: the collision follows
		for (const PaintJob &j : kv.second) {
			const int ox = (j.cx - loc.x * per) * n, oz = (j.cz - loc.y * per) * n;
			uint32_t cur[sc::PaintStore::PIXELS];
			for (int y = 0; y < n; y++) memcpy(cur + y * n, c + (size_t)(oz + y) * rs + ox, 4 * n);
			const std::pair<int, int> cell(j.cx, j.cz);
			if (recorder.active && !recorder.overflow && recorder.paint_before.find(cell) == recorder.paint_before.end()) {
				PaintUndo u;
				u.pixels.assign(cur, cur + sc::PaintStore::PIXELS);
				const sc::PaintCell *pc = paint.find(j.cx, j.cz);
				u.had = pc != nullptr;
				if (pc) u.cell = *pc;
				const sc::RuleCell *rc = paint.find_rule(j.cx, j.cz); // texture overrides
				u.had_rule = rc != nullptr;
				if (rc) u.rule = *rc;
				recorder.paint_before[cell] = std::move(u);
			}
			int abase[sc::PaintStore::PIXELS];
			bool use_auto = false;
			std::fill(abase, abase + sc::PaintStore::PIXELS, -1);
			if (as.on && !j.tex.empty()) {
				for (int k = 0; k < sc::PaintStore::PIXELS; k++) {
					// the ground under the paint: a repaint goes over the original word, which may still be autoshaded
					if (j.tex[k] < 0) continue;
					uint32_t under = paint.base_word(j.cx, j.cz, k, cur[k]);
					if (!j.mask.empty()) under = (under & ~j.mask[k]) | (j.bits[k] & j.mask[k]); // E1
					if (!sc::ctl::is_auto(under)) continue;
					if (!j.rule.empty() && j.rule[k] != sc::ctl::RULE_NONE) continue; // a texture override takes it out of the autoshader
					if (!hh) {
						Ref<Image> hm = region->call("get_height_map");
						if (hm.is_null() || hm->get_format() != Image::FORMAT_RF || hm->get_width() != rs) break;
						hbytes = hm->get_data();
						hh = reinterpret_cast<const float *>(hbytes.ptr());
					}
					const int px = ox + k % n, pz = oz + k / n;
					auto H = [&](int x, int z) {
						x = std::min(rs - 1, std::max(0, x));
						z = std::min(rs - 1, std::max(0, z));
						const float v = hh[(size_t)z * rs + x];
						return std::isnan(v) ? hh[(size_t)pz * rs + px] : v;
					};
					const float h = H(px, pz);
					const float gx = (H(px + 1, pz) - H(px - 1, pz)) / (2.f * vs), gz = (H(px, pz + 1) - H(px, pz - 1)) / (2.f * vs);
					const float ny = 1.f / std::sqrt(1.f + gx * gx + gz * gz);
					abase[k] = sc::ctl::auto_dominant(ny, h, as.slope, as.reduction, as.base, as.over);
					use_auto = true;
				}
			}
			uint32_t was[sc::PaintStore::PIXELS];
			memcpy(was, cur, sizeof(was));
			const bool ch = paint.apply_cell(j.cx, j.cz, cur, j.tex.empty() ? nullptr : j.tex.data(), j.blend.empty() ? nullptr : j.blend.data(), use_auto ? abase : nullptr,
					j.mask.empty() ? nullptr : j.mask.data(), j.bits.empty() ? nullptr : j.bits.data(), j.rule.empty() ? nullptr : j.rule.data());
			for (int k = 0; k < sc::PaintStore::PIXELS && !holes; k++) holes = ((was[k] ^ cur[k]) & sc::sctl::HOLE) != 0;
			paint_dirty = true;
			if (!ch) continue;
			if (!cw) c = cw = reinterpret_cast<uint32_t *>(cm->ptrw());
			for (int y = 0; y < n; y++) memcpy(cw + (size_t)(oz + y) * rs + ox, cur + y * n, 4 * n);
			delta_changed_cells.insert(cell);
		}
		if (!cw) continue;
		region->call("set_edited", true);
		region->call("set_modified", true);
		edited.push_back(region);
		if (holes) hole_regions.push_back(loc);
	}
	paint_jobs.clear();
	if (!edited.empty()) {
		ground_revision++;
		data->call("update_maps", 1 /* TYPE_CONTROL */, false, false);
		std::set<std::pair<int, int>> locs;
		for (const Ref<Resource> &r : edited) {
			r->call("set_edited", false);
			const Vector2i l = r->call("get_location");
			locs.insert({ l.x, l.y });
		}
		if (!hole_regions.empty()) update_collision(p_terrain, hole_regions);
		live_rules_regions_changed(locs, false); // live texture overrides: which pixels they may draw on
	}
}

void TerrainScatter::read_control_cells(Object *p_terrain, const std::vector<std::pair<int, int>> &p_cells, std::map<std::pair<int, int>, std::vector<uint32_t>> &r_out, bool p_color) const {
	Object *data = get_data(p_terrain);
	if (!data || p_cells.empty()) return;
	const int rs = (int)(int64_t)p_terrain->call("get_region_size");
	const int n = sc::PaintStore::N, per = rs / n;
	std::map<std::pair<int, int>, std::vector<std::pair<int, int>>> by_region;
	for (const auto &c : p_cells) by_region[{ sc::TerrainView::floor_div(c.first, per), sc::TerrainView::floor_div(c.second, per) }].push_back(c);
	for (auto &kv : by_region) {
		Ref<Resource> region = data->call("get_region", Vector2i(kv.first.first, kv.first.second));
		if (region.is_null()) continue;
		Ref<Image> cm = region->call(p_color ? "get_color_map" : "get_control_map");
		if (cm.is_null() || cm->get_format() != (p_color ? Image::FORMAT_RGBA8 : Image::FORMAT_RF) || cm->get_width() != rs) continue;
		const PackedByteArray bytes = cm->get_data();
		const uint32_t *c = reinterpret_cast<const uint32_t *>(bytes.ptr());
		for (const auto &cell : kv.second) {
			const int ox = (cell.first - kv.first.first * per) * n, oz = (cell.second - kv.first.second * per) * n;
			std::vector<uint32_t> &v = r_out[cell];
			v.resize(sc::PaintStore::PIXELS);
			for (int y = 0; y < n; y++) memcpy(v.data() + y * n, c + (size_t)(oz + y) * rs + ox, 4 * n);
		}
	}
}

void TerrainScatter::write_control_cells(Object *p_terrain, const std::map<std::pair<int, int>, const std::vector<uint32_t> *> &p_cells, bool p_color) {
	Object *data = get_data(p_terrain);
	if (!data || p_cells.empty()) return;
	const int rs = (int)(int64_t)p_terrain->call("get_region_size");
	const int n = sc::PaintStore::N, per = rs / n;
	std::map<std::pair<int, int>, std::vector<std::pair<std::pair<int, int>, const std::vector<uint32_t> *>>> by_region;
	for (const auto &kv : p_cells) by_region[{ sc::TerrainView::floor_div(kv.first.first, per), sc::TerrainView::floor_div(kv.first.second, per) }].push_back(kv);
	std::vector<Ref<Resource>> edited;
	for (auto &kv : by_region) {
		Ref<Resource> region = data->call("get_region", Vector2i(kv.first.first, kv.first.second));
		if (region.is_null()) continue;
		Ref<Image> cm = region->call(p_color ? "get_color_map" : "get_control_map");
		if (cm.is_null() || cm->get_format() != (p_color ? Image::FORMAT_RGBA8 : Image::FORMAT_RF) || cm->get_width() != rs) continue;
		uint32_t *c = reinterpret_cast<uint32_t *>(cm->ptrw());
		for (const auto &e : kv.second) {
			if (!e.second || e.second->size() != (size_t)sc::PaintStore::PIXELS) continue;
			const int ox = (e.first.first - kv.first.first * per) * n, oz = (e.first.second - kv.first.second * per) * n;
			for (int y = 0; y < n; y++) memcpy(c + (size_t)(oz + y) * rs + ox, e.second->data() + y * n, 4 * n);
			delta_changed_cells.insert(e.first);
		}
		if (p_color && cm->has_mipmaps()) cm->generate_mipmaps();
		region->call("set_edited", true);
		region->call("set_modified", true);
		edited.push_back(region);
	}
	if (!edited.empty()) {
		ground_revision++;
		data->call("update_maps", p_color ? 2 : 1, false, false);
		for (const Ref<Resource> &r : edited) r->call("set_edited", false);
	}
}

PackedByteArray TerrainScatter::_get_paint_data() const {
	const std::string raw = paint.serialize_all(); // paint and texture overrides
	PackedByteArray bytes;
	bytes.resize((int64_t)raw.size());
	memcpy(bytes.ptrw(), raw.data(), raw.size());
	return bytes;
}

void TerrainScatter::_set_paint_data(const PackedByteArray &p_data) {
	load_paint();
	std::set<std::pair<int, int>> cells;
	paint.cell_keys(cells);
	sc::PaintStore next;
	if (!p_data.is_empty() && !sc::PaintStore::parse_all(std::string(reinterpret_cast<const char *>(p_data.ptr()), (size_t)p_data.size()), next)) return;
	next.cell_keys(cells);
	paint = std::move(next);
	paint_dirty = true;
	save_paint();
	for (TerrainScatter *ts : get_stack()) {
		if (ts == this) break;
		ts->mark_cells_dirty(cells, "a later TerrainScatter baked its ground paint");
	}
}

std::vector<std::shared_ptr<const sc::Mask>> TerrainScatter::collect_protect_masks(Object *p_terrain, std::vector<std::shared_ptr<const sc::Mask>> *r_all, std::vector<Snapshot::LayerMask> *r_some, std::vector<std::shared_ptr<const sc::Mask>> *r_ground) const {
	std::vector<std::shared_ptr<const sc::Mask>> out;
	std::vector<TerrainScatter *> nodes = nodes_on_terrain(p_terrain, nullptr);
	if (std::find(nodes.begin(), nodes.end(), this) == nodes.end()) nodes.push_back(const_cast<TerrainScatter *>(this));
	std::set<uint64_t> seen;
	for (TerrainScatter *ts : nodes) {
		for (TerrainArea *v : ts->find_volumes()) {
			if (!v->get_enabled() || !v->is_protect() || !seen.insert(v->get_instance_id()).second) continue;
			const sc::EdgeShape es = edge_shape_of(v, false);
			auto m = mask_from_volume(v, v->get_feather(), false, &es);
			if (!m) continue;
			out.push_back(m);
			if (r_ground && v->get_affect_all_layers()) r_ground->push_back(m);
			area_layer_masks(v, m, ts == this ? String() : String(get_name()) + "/", -1, false, r_all, r_some);
		}
	}
	return out;
}

uint64_t TerrainScatter::ground_revision = 0;
uint64_t TerrainScatter::ground_print(const PackedVector3Array &p_line, float p_reach) const {
	Object *terrain = get_terrain();
	Object *data = get_data(terrain);
	if (!data || p_line.is_empty()) return 0;
	const int rs = (int)(int64_t)terrain->call("get_region_size"), n = T3D_CELL, per = rs / n;
	const float cs = n * (float)(double)terrain->call("get_vertex_spacing");
	std::set<std::pair<int, int>> cells;
	for (int i = 0; i < p_line.size(); i++) {
		const Vector3 a = p_line[std::max(0, i - 1)], b = p_line[i];
		const int x0 = (int)std::floor((std::min(a.x, b.x) - p_reach) / cs), x1 = (int)std::floor((std::max(a.x, b.x) + p_reach) / cs);
		const int z0 = (int)std::floor((std::min(a.z, b.z) - p_reach) / cs), z1 = (int)std::floor((std::max(a.z, b.z) + p_reach) / cs);
		for (int x = x0; x <= x1; x++)
			for (int z = z0; z <= z1; z++) cells.insert({ x, z });
	}
	struct Maps {
		PackedByteArray h, c; // (shared with the images: nothing is copied)
	};
	std::map<std::pair<int, int>, Maps> regions;
	const int64_t need = (int64_t)rs * rs * 4;
	sc::Hasher r;
	r.f(cs);
	const AutoShade as = get_autoshade(terrain); // (which texture lies where the control map leaves it to the terrain)
	r.i(as.on);
	r.f(as.slope);
	r.f(as.reduction);
	r.i(as.base);
	r.i(as.over);
	for (const auto &c : cells) {
		const std::pair<int, int> loc(sc::TerrainView::floor_div(c.first, per), sc::TerrainView::floor_div(c.second, per));
		auto it = regions.find(loc);
		if (it == regions.end()) {
			it = regions.emplace(loc, Maps()).first;
			const Ref<Resource> region = data->call("get_region", Vector2i(loc.first, loc.second));
			const Ref<Image> hm = region.is_valid() ? region->call("get_height_map") : Variant(), cm = region.is_valid() ? region->call("get_control_map") : Variant();
			if (hm.is_valid()) it->second.h = hm->get_data();
			if (cm.is_valid()) it->second.c = cm->get_data();
		}
		r.i(c.first);
		r.i(c.second);
		for (const PackedByteArray *m : { &it->second.h, &it->second.c }) {
			r.word(m->size() >= need);
			if (m->size() < need) continue;
			const uint8_t *p = m->ptr() + ((int64_t)(c.second - loc.second * per) * n * rs + (c.first - loc.first * per) * n) * 4;
			for (int j = 0; j < n; j++) r.bytes(p + (int64_t)j * rs * 4, n * 4);
		}
	}
	return r.h;
}

std::set<std::pair<int, int>> TerrainScatter::cells_of(const AABB &p_area) const {
	std::set<std::pair<int, int>> out;
	Object *terrain = get_terrain();
	if (!terrain || p_area.size == Vector3()) return out;
	const float cs = T3D_CELL * (float)(double)terrain->call("get_vertex_spacing");
	const int x0 = (int)Math::floor(p_area.position.x / cs) - 1, x1 = (int)Math::floor((p_area.position.x + p_area.size.x) / cs) + 1;
	const int z0 = (int)Math::floor(p_area.position.z / cs) - 1, z1 = (int)Math::floor((p_area.position.z + p_area.size.z) / cs) + 1;
	if ((int64_t)(x1 - x0 + 1) * (z1 - z0 + 1) > 4000000) return out;
	for (int cz = z0; cz <= z1; cz++)
		for (int cx = x0; cx <= x1; cx++) out.insert({ cx, cz });
	return out;
}

void TerrainScatter::dirty_other_nodes(const std::set<std::pair<int, int>> &p_cells, const char *p_reason) {
	if (p_cells.empty()) return;
	for (TerrainScatter *ts : nodes_on_terrain(get_terrain(), this)) ts->mark_cells_dirty(p_cells, p_reason);
}

void TerrainScatter::set_terrain_changes(bool v) {
	if (v == terrain_changes) return;
	terrain_changes = v;
	settings_known = false; // everything
	on_settings_changed(); // re-scatter: switching off takes the changes back out, switching on puts them in
}

PackedByteArray TerrainScatter::_get_delta_data() const {
	const std::string raw = delta.serialize();
	PackedByteArray bytes;
	bytes.resize((int64_t)raw.size());
	memcpy(bytes.ptrw(), raw.data(), raw.size());
	return bytes;
}

void TerrainScatter::_set_delta_data(const PackedByteArray &p_data) {
	load_delta();
	std::set<std::pair<int, int>> cells;
	for (const auto &kv : delta.cells) cells.insert(kv.first);
	sc::DeltaStore next;
	if (!p_data.is_empty() && !sc::DeltaStore::parse(std::string(reinterpret_cast<const char *>(p_data.ptr()), (size_t)p_data.size()), next)) return;
	for (const auto &kv : next.cells) cells.insert(kv.first);
	delta = std::move(next);
	delta_dirty = true;
	save_delta();
	// the terrain did not change, but what counts as "your terrain" did: earlier nodes now stand on (or no longer stand
	// on) these changes
	for (TerrainScatter *ts : get_stack()) {
		if (ts == this) break;
		ts->mark_cells_dirty(cells, "a later TerrainScatter baked its terrain changes");
	}
}

void TerrainScatter::bake_terrain_changes() {
	if (refuse_writes()) return;
	load_delta();
	load_paint();
	load_color();
	if (delta.empty() && paint.empty() && color.empty()) {
		UtilityFunctions::print("TerrainScatter: '", get_name(), "' has no terrain changes to bake.");
		return;
	}
	const PackedByteArray before = _get_delta_data();
	const PackedByteArray paint_before = _get_paint_data();
	const PackedByteArray color_before = _get_color_data();
	const int64_t cells = (int64_t)delta.cells.size() + (int64_t)paint.cells.size();
	ScatterEditorPlugin *plugin = ScatterEditorPlugin::get_singleton();
	EditorUndoRedoManager *ur = plugin ? plugin->get_undo_redo_manager() : nullptr;
	if (ur) {
		ur->create_action("Bake terrain changes", UndoRedo::MERGE_DISABLE, this);
		ur->add_do_method(this, "_set_delta_data", PackedByteArray());
		ur->add_do_method(this, "_set_paint_data", PackedByteArray());
		ur->add_do_method(this, "_set_color_data", PackedByteArray());
		ur->add_do_method(this, "set_terrain_changes", false);
		ur->add_undo_method(this, "_set_delta_data", before);
		ur->add_undo_method(this, "_set_paint_data", paint_before);
		ur->add_undo_method(this, "_set_color_data", color_before);
		ur->add_undo_method(this, "set_terrain_changes", terrain_changes);
		ur->commit_action();
	} else {
		_set_delta_data(PackedByteArray());
		_set_paint_data(PackedByteArray());
		_set_color_data(PackedByteArray());
		set_terrain_changes(false);
	}
	UtilityFunctions::print(String("TerrainScatter: '") + String(get_name()) + "' baked its terrain changes (" + String::num_int64(cells) + " cells): they are now part of your terrain, and terrain_changes is off. Ctrl+Z undoes it.");
}

// ------------------------------------------------------------------ bindings
void TerrainScatter::_bind_methods() {
	ClassDB::bind_method(D_METHOD("set_terrain_path", "path"), &TerrainScatter::set_terrain_path);
	ClassDB::bind_method(D_METHOD("get_terrain_path"), &TerrainScatter::get_terrain_path);
	ClassDB::bind_method(D_METHOD("set_profile", "profile"), &TerrainScatter::set_profile);
	ClassDB::bind_method(D_METHOD("make_starter_profile"), &TerrainScatter::make_starter_profile_bound);
	ClassDB::bind_method(D_METHOD("get_profile"), &TerrainScatter::get_profile);
	ClassDB::bind_method(D_METHOD("set_auto_update", "enabled"), &TerrainScatter::set_auto_update);
	ClassDB::bind_method(D_METHOD("get_auto_update"), &TerrainScatter::get_auto_update);
	ClassDB::bind_method(D_METHOD("set_scatter_on_ready", "enabled"), &TerrainScatter::set_scatter_on_ready);
	ClassDB::bind_method(D_METHOD("get_scatter_on_ready"), &TerrainScatter::get_scatter_on_ready);
	ClassDB::bind_method(D_METHOD("set_whole_terrain_without_volumes", "enabled"), &TerrainScatter::set_whole_terrain_without_volumes);
	ClassDB::bind_method(D_METHOD("get_whole_terrain_without_volumes"), &TerrainScatter::get_whole_terrain_without_volumes);
	ClassDB::bind_method(D_METHOD("set_debounce_seconds", "seconds"), &TerrainScatter::set_debounce_seconds);
	ClassDB::bind_method(D_METHOD("get_debounce_seconds"), &TerrainScatter::get_debounce_seconds);
	ClassDB::bind_method(D_METHOD("set_apply_budget_ms", "ms"), &TerrainScatter::set_apply_budget_ms);
	ClassDB::bind_method(D_METHOD("get_apply_budget_ms"), &TerrainScatter::get_apply_budget_ms);
	ClassDB::bind_method(D_METHOD("set_batch_cells", "cells"), &TerrainScatter::set_batch_cells);
	ClassDB::bind_method(D_METHOD("get_batch_cells"), &TerrainScatter::get_batch_cells);
	ClassDB::bind_method(D_METHOD("set_debug_log", "enabled"), &TerrainScatter::set_debug_log);
	ClassDB::bind_method(D_METHOD("get_debug_log"), &TerrainScatter::get_debug_log);
	ClassDB::bind_method(D_METHOD("set_pause_updates", "paused"), &TerrainScatter::set_pause_updates);
	ClassDB::bind_method(D_METHOD("get_pause_updates"), &TerrainScatter::get_pause_updates);
	ClassDB::bind_method(D_METHOD("set_preview_while_dragging", "enabled"), &TerrainScatter::set_preview_while_dragging);
	ClassDB::bind_method(D_METHOD("get_preview_while_dragging"), &TerrainScatter::get_preview_while_dragging);
	ClassDB::bind_method(D_METHOD("set_area_preview_while_dragging", "enabled"), &TerrainScatter::set_area_preview_while_dragging);
	ClassDB::bind_method(D_METHOD("get_area_preview_while_dragging"), &TerrainScatter::get_area_preview_while_dragging);
	// the same setting under its first name (paint areas only, never in a release): scenes that saved it still load
	ClassDB::bind_method(D_METHOD("set_path_preview_while_dragging", "enabled"), &TerrainScatter::set_path_preview_while_dragging);
	ClassDB::bind_method(D_METHOD("get_path_preview_while_dragging"), &TerrainScatter::get_path_preview_while_dragging);
	ClassDB::bind_method(D_METHOD("set_paint_preview_while_dragging", "enabled"), &TerrainScatter::set_area_preview_while_dragging);
	ClassDB::bind_method(D_METHOD("get_paint_preview_while_dragging"), &TerrainScatter::get_area_preview_while_dragging);
	ClassDB::bind_method(D_METHOD("set_preview_density", "fraction"), &TerrainScatter::set_preview_density);
	ClassDB::bind_method(D_METHOD("get_preview_density"), &TerrainScatter::get_preview_density);
	ClassDB::bind_method(D_METHOD("set_preview_settle_seconds", "seconds"), &TerrainScatter::set_preview_settle_seconds);
	ClassDB::bind_method(D_METHOD("get_preview_settle_seconds"), &TerrainScatter::get_preview_settle_seconds);
	ClassDB::bind_method(D_METHOD("is_preview_active"), &TerrainScatter::is_preview_active);
	ClassDB::bind_method(D_METHOD("set_clear_on_delete", "enabled"), &TerrainScatter::set_clear_on_delete);
	ClassDB::bind_method(D_METHOD("get_clear_on_delete"), &TerrainScatter::get_clear_on_delete);
	ClassDB::bind_method(D_METHOD("set_stream_cleared", "cleared"), &TerrainScatter::set_stream_cleared);
	ClassDB::bind_method(D_METHOD("get_stream_cleared"), &TerrainScatter::get_stream_cleared);
	ClassDB::bind_method(D_METHOD("_check_removed"), &TerrainScatter::_check_removed);
	ClassDB::bind_method(D_METHOD("_restore_after_removal"), &TerrainScatter::_restore_after_removal);
	ClassDB::bind_method(D_METHOD("set_redraw_after_scatter", "enabled"), &TerrainScatter::set_redraw_after_scatter);
	ClassDB::bind_method(D_METHOD("get_redraw_after_scatter"), &TerrainScatter::get_redraw_after_scatter);
	ClassDB::bind_method(D_METHOD("get_btn_scatter_all"), &TerrainScatter::get_btn_scatter_all);
	ClassDB::bind_method(D_METHOD("get_btn_clear_all"), &TerrainScatter::get_btn_clear_all);

	ClassDB::bind_method(D_METHOD("reset_to_defaults"), &TerrainScatter::reset_to_defaults);
	ClassDB::bind_method(D_METHOD("get_btn_reset_defaults"), &TerrainScatter::get_btn_reset_defaults);
	ClassDB::bind_method(D_METHOD("apply_setup", "force"), &TerrainScatter::apply_setup);
	ClassDB::bind_method(D_METHOD("scatter_all"), &TerrainScatter::scatter_all);
	ClassDB::bind_method(D_METHOD("scatter_all_overwriting"), &TerrainScatter::scatter_all_overwriting);
	ClassDB::bind_method(D_METHOD("get_last_skipped_foreign_cells"), &TerrainScatter::get_last_skipped_foreign_cells);
	ClassDB::bind_method(D_METHOD("get_last_restarted_cells"), &TerrainScatter::get_last_restarted_cells);
	// D7
	ClassDB::bind_method(D_METHOD("set_scatter_uid", "uid"), &TerrainScatter::set_scatter_uid);
	ClassDB::bind_method(D_METHOD("get_scatter_uid"), &TerrainScatter::get_scatter_uid);
	ADD_PROPERTY(PropertyInfo(Variant::STRING, "scatter_uid", PROPERTY_HINT_NONE, "", PROPERTY_USAGE_STORAGE), "set_scatter_uid", "get_scatter_uid");
	ClassDB::bind_method(D_METHOD("set_saved_scene", "path"), &TerrainScatter::set_saved_scene);
	ClassDB::bind_method(D_METHOD("get_saved_scene"), &TerrainScatter::get_saved_scene);
	ADD_PROPERTY(PropertyInfo(Variant::STRING, "saved_scene", PROPERTY_HINT_NONE, "", PROPERTY_USAGE_STORAGE), "set_saved_scene", "get_saved_scene"); // 0.9.0
	ClassDB::bind_method(D_METHOD("get_stack_index"), &TerrainScatter::get_stack_index);
	ClassDB::bind_method(D_METHOD("get_upstream_layer_names"), &TerrainScatter::get_upstream_layer_names);
	ClassDB::bind_method(D_METHOD("get_layer_choices", "other_nodes"), &TerrainScatter::get_layer_choices);
	ClassDB::bind_method(D_METHOD("_apply_undo_snapshot", "id", "use_after"), &TerrainScatter::_apply_undo_snapshot);
	ClassDB::bind_method(D_METHOD("_set_delta_data", "data"), &TerrainScatter::_set_delta_data);
	ClassDB::bind_method(D_METHOD("_set_paint_data", "data"), &TerrainScatter::_set_paint_data);
	ClassDB::bind_method(D_METHOD("_set_color_data", "data"), &TerrainScatter::_set_color_data);
	ClassDB::bind_method(D_METHOD("set_added_regions", "regions"), &TerrainScatter::set_added_regions);
	ClassDB::bind_method(D_METHOD("get_added_regions"), &TerrainScatter::get_added_regions);
	ClassDB::bind_method(D_METHOD("remove_empty_added_regions"), &TerrainScatter::remove_empty_added_regions);
	ClassDB::bind_method(D_METHOD("_remove_added_regions_pressed"), &TerrainScatter::_remove_added_regions_pressed);
	ClassDB::bind_method(D_METHOD("get_btn_remove_regions"), &TerrainScatter::get_btn_remove_regions);
	ClassDB::bind_method(D_METHOD("get_base_height", "global_position"), &TerrainScatter::get_base_height);
	ClassDB::bind_method(D_METHOD("set_terrain_changes", "enabled"), &TerrainScatter::set_terrain_changes);
	ClassDB::bind_method(D_METHOD("get_terrain_changes"), &TerrainScatter::get_terrain_changes);
	ClassDB::bind_method(D_METHOD("bake_terrain_changes"), &TerrainScatter::bake_terrain_changes);
	ClassDB::bind_method(D_METHOD("get_btn_bake_terrain"), &TerrainScatter::get_btn_bake_terrain);
	ClassDB::bind_method(D_METHOD("get_terrain_delta_cell_count"), &TerrainScatter::get_terrain_delta_cell_count);
	ClassDB::bind_method(D_METHOD("set_undo_memory_mb", "megabytes"), &TerrainScatter::set_undo_memory_mb);
	ClassDB::bind_method(D_METHOD("get_undo_memory_mb"), &TerrainScatter::get_undo_memory_mb);
	ClassDB::bind_method(D_METHOD("scatter_area", "area"), &TerrainScatter::scatter_area);
	ClassDB::bind_method(D_METHOD("clear_all"), &TerrainScatter::clear_all);
	ClassDB::bind_method(D_METHOD("clear_area", "area"), &TerrainScatter::clear_area);
	ClassDB::bind_method(D_METHOD("get_terrain_height", "global_position"), &TerrainScatter::get_terrain_height);
	ClassDB::bind_method(D_METHOD("is_busy"), &TerrainScatter::is_busy);
	ClassDB::bind_method(D_METHOD("get_last_duration_ms"), &TerrainScatter::get_last_duration_ms);
	ClassDB::bind_method(D_METHOD("get_last_instance_count"), &TerrainScatter::get_last_instance_count);
	ClassDB::bind_method(D_METHOD("get_progress_total_cells"), &TerrainScatter::get_progress_total_cells);
	ClassDB::bind_method(D_METHOD("get_progress_done_cells"), &TerrainScatter::get_progress_done_cells);
	ClassDB::bind_method(D_METHOD("cancel_run"), &TerrainScatter::cancel_run);
	ClassDB::bind_method(D_METHOD("get_stream_stats"), &TerrainScatter::get_stream_stats); // S1

	ADD_PROPERTY(PropertyInfo(Variant::NODE_PATH, "terrain_path", PROPERTY_HINT_NODE_PATH_VALID_TYPES, "Terrain3D"), "set_terrain_path", "get_terrain_path");
	ClassDB::bind_method(D_METHOD("set_data_directory", "path"), &TerrainScatter::set_data_directory);
	ClassDB::bind_method(D_METHOD("get_data_directory"), &TerrainScatter::get_data_directory);
	ADD_PROPERTY(PropertyInfo(Variant::STRING, "data_directory", PROPERTY_HINT_DIR), "set_data_directory", "get_data_directory");
	// Phase 4 A1: read from scenes saved before profiles moved to the areas (and from scripts), moved there at once
	ADD_PROPERTY(PropertyInfo(Variant::OBJECT, "profile", PROPERTY_HINT_RESOURCE_TYPE, "ScatterProfile", PROPERTY_USAGE_NONE), "set_profile", "get_profile");
	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "auto_update"), "set_auto_update", "get_auto_update");
	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "scatter_on_ready"), "set_scatter_on_ready", "get_scatter_on_ready");
	ClassDB::bind_method(D_METHOD("set_texture_overrides", "overrides"), &TerrainScatter::set_texture_overrides);
	ClassDB::bind_method(D_METHOD("get_texture_overrides"), &TerrainScatter::get_texture_overrides);
	ClassDB::bind_method(D_METHOD("get_texture_override_names"), &TerrainScatter::get_texture_override_names);
	ClassDB::bind_method(D_METHOD("set_baked_texture_overrides", "overrides"), &TerrainScatter::set_baked_texture_overrides);
	ClassDB::bind_method(D_METHOD("get_baked_texture_overrides"), &TerrainScatter::get_baked_texture_overrides);
	ClassDB::bind_method(D_METHOD("set_baked_autoshade", "values"), &TerrainScatter::set_baked_autoshade);
	ClassDB::bind_method(D_METHOD("get_baked_autoshade"), &TerrainScatter::get_baked_autoshade);
	ADD_PROPERTY(PropertyInfo(Variant::ARRAY, "baked_texture_overrides", PROPERTY_HINT_NONE, "", PROPERTY_USAGE_STORAGE), "set_baked_texture_overrides", "get_baked_texture_overrides");
	// the names before the rename to texture overrides, so scenes saved with them load
	ADD_PROPERTY(PropertyInfo(Variant::ARRAY, "baked_texture_rules", PROPERTY_HINT_NONE, "", PROPERTY_USAGE_NONE), "set_baked_texture_overrides", "get_baked_texture_overrides");
	ADD_PROPERTY(PropertyInfo(Variant::ARRAY, "texture_rules", PROPERTY_HINT_NONE, "", PROPERTY_USAGE_NONE), "set_texture_overrides", "get_texture_overrides");
	ADD_PROPERTY(PropertyInfo(Variant::PACKED_FLOAT32_ARRAY, "baked_autoshade", PROPERTY_HINT_NONE, "", PROPERTY_USAGE_STORAGE), "set_baked_autoshade", "get_baked_autoshade");
	ClassDB::bind_method(D_METHOD("bake_texture_overrides"), &TerrainScatter::bake_texture_overrides);
	ClassDB::bind_method(D_METHOD("is_texture_overrides_baked"), &TerrainScatter::is_texture_overrides_baked);
	ClassDB::bind_method(D_METHOD("is_texture_overrides_baking"), &TerrainScatter::is_texture_overrides_baking);
	ADD_GROUP("Texture overrides", "");
	ADD_PROPERTY(PropertyInfo(Variant::ARRAY, "texture_overrides", PROPERTY_HINT_TYPE_STRING, String::num_int64(Variant::OBJECT) + "/" + String::num_int64(PROPERTY_HINT_RESOURCE_TYPE) + ":ScatterTextureOverride"), "set_texture_overrides", "get_texture_overrides");
	ADD_GROUP("", "");
	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "whole_terrain_without_volumes", PROPERTY_HINT_NONE, "", PROPERTY_USAGE_NONE), "set_whole_terrain_without_volumes", "get_whole_terrain_without_volumes");
	// Phase 4 F7: saved with the scene, not shown: the data version this node was last opened with (see plugin_version.h)
	ClassDB::bind_method(D_METHOD("set_data_version", "version"), &TerrainScatter::set_data_version);
	ClassDB::bind_method(D_METHOD("get_data_version"), &TerrainScatter::get_data_version);
	ADD_PROPERTY(PropertyInfo(Variant::INT, "data_version", PROPERTY_HINT_NONE, "", PROPERTY_USAGE_STORAGE), "set_data_version", "get_data_version");
	ClassDB::bind_method(D_METHOD("is_read_only"), &TerrainScatter::is_read_only);
	ClassDB::bind_static_method("TerrainScatter", D_METHOD("get_plugin_version"), &TerrainScatter::get_plugin_version);
	ADD_GROUP("Live updates", "");
	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "pause_updates"), "set_pause_updates", "get_pause_updates");
	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "preview_while_dragging"), "set_preview_while_dragging", "get_preview_while_dragging");
	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "area_preview_while_dragging"), "set_area_preview_while_dragging", "get_area_preview_while_dragging");
	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "path_preview_while_dragging"), "set_path_preview_while_dragging", "get_path_preview_while_dragging");
	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "paint_preview_while_dragging", PROPERTY_HINT_NONE, "", PROPERTY_USAGE_NONE), "set_paint_preview_while_dragging", "get_paint_preview_while_dragging");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "preview_density", PROPERTY_HINT_RANGE, "0.02,1,0.01"), "set_preview_density", "get_preview_density");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "preview_settle_seconds", PROPERTY_HINT_RANGE, "0.1,3,0.05,suffix:s"), "set_preview_settle_seconds", "get_preview_settle_seconds");
	ADD_GROUP("Performance", "");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "debounce_seconds", PROPERTY_HINT_RANGE, "0,5,0.05,suffix:s"), "set_debounce_seconds", "get_debounce_seconds");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "apply_budget_ms", PROPERTY_HINT_RANGE, "0.5,50,0.5,suffix:ms"), "set_apply_budget_ms", "get_apply_budget_ms");
	ADD_PROPERTY(PropertyInfo(Variant::INT, "batch_cells", PROPERTY_HINT_RANGE, "1,1024,1"), "set_batch_cells", "get_batch_cells");
	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "redraw_after_scatter"), "set_redraw_after_scatter", "get_redraw_after_scatter");
	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "debug_log"), "set_debug_log", "get_debug_log");
	ADD_GROUP("Terrain changes", "");
	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "terrain_changes"), "set_terrain_changes", "get_terrain_changes");
	ADD_PROPERTY(PropertyInfo(Variant::CALLABLE, "bake_terrain_changes_now", PROPERTY_HINT_TOOL_BUTTON, "Bake terrain changes,Terrain", PROPERTY_USAGE_EDITOR), "", "get_btn_bake_terrain");
	ADD_PROPERTY(PropertyInfo(Variant::CALLABLE, "remove_empty_added_regions_now", PROPERTY_HINT_TOOL_BUTTON, "Remove empty added regions,Remove", PROPERTY_USAGE_EDITOR), "", "get_btn_remove_regions");
	ADD_PROPERTY(PropertyInfo(Variant::ARRAY, "added_regions", PROPERTY_HINT_NONE, "", PROPERTY_USAGE_STORAGE), "set_added_regions", "get_added_regions");
	ADD_GROUP("Safety", "");
	ADD_PROPERTY(PropertyInfo(Variant::INT, "undo_memory_mb", PROPERTY_HINT_RANGE, "0,4096,16,suffix:MB"), "set_undo_memory_mb", "get_undo_memory_mb");
	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "clear_on_delete"), "set_clear_on_delete", "get_clear_on_delete");
	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "stream_cleared", PROPERTY_HINT_NONE, "", PROPERTY_USAGE_STORAGE), "set_stream_cleared", "get_stream_cleared");
	ADD_GROUP("Actions", "");
	ADD_PROPERTY(PropertyInfo(Variant::CALLABLE, "scatter_all_now", PROPERTY_HINT_TOOL_BUTTON, "Scatter all,Play", PROPERTY_USAGE_EDITOR), "", "get_btn_scatter_all");
	ADD_PROPERTY(PropertyInfo(Variant::CALLABLE, "clear_all_now", PROPERTY_HINT_TOOL_BUTTON, "Clear all,Clear", PROPERTY_USAGE_EDITOR), "", "get_btn_clear_all");
	ADD_PROPERTY(PropertyInfo(Variant::CALLABLE, "reset_to_defaults_now", PROPERTY_HINT_TOOL_BUTTON, "Reset to defaults,Reload", PROPERTY_USAGE_EDITOR), "", "get_btn_reset_defaults");

	ADD_SIGNAL(MethodInfo("scatter_cancelled"));
	ADD_SIGNAL(MethodInfo("scatter_finished", PropertyInfo(Variant::INT, "instances"), PropertyInfo(Variant::FLOAT, "duration_ms")));
}
