// TerrainArea mode Lake: a basin and one flat water surface inside the outline (core/lake.h). Rivers that run in or out keep
// their own water mesh; TerrainPath::mesh_over_lakes fades it out over this one.
#include "terrain_area.h"

#include <cmath>

#include <godot_cpp/classes/array_mesh.hpp>
#include <godot_cpp/classes/engine.hpp>
#include <godot_cpp/classes/rendering_server.hpp>
#include <godot_cpp/classes/resource_loader.hpp>
#include <godot_cpp/classes/shader.hpp>
#include <godot_cpp/classes/shader_material.hpp>
#include <godot_cpp/classes/world3d.hpp>
#include <godot_cpp/variant/utility_functions.hpp>

#include "river_live.h"
#include "terrain_path.h"
#include "terrain_scatter.h"

using namespace godot;

static std::vector<TerrainArea *> &lake_list() {
	static std::vector<TerrainArea *> l;
	return l;
}
const std::vector<TerrainArea *> &TerrainArea::lakes() { return lake_list(); }

bool TerrainArea::shows_lake() const { return is_lake() && enabled && lake_has_level && is_inside_tree() && is_visible_in_tree(); }

std::shared_ptr<const sc::LakeShape> TerrainArea::get_lake_shape() {
	const PackedVector2Array poly = get_polygon_xz();
	if (poly.size() < 3) return nullptr;
	TerrainScatter *ts = is_inside_tree() ? get_scatter() : nullptr;
	Object *t = ts ? ts->get_terrain_object() : nullptr;
	const float vs = t ? (float)(double)t->call("get_vertex_spacing") : 1.f;
	const float margin = std::max(26.f, std::max(lake_bank_width, lake_bed_texture >= 0 ? lake_texture_blend : 0.f) + 2.f);
	uint64_t key = sc::sculpt_hash(poly.ptr(), (size_t)poly.size() * sizeof(Vector2), 11ull);
	key = sc::sculpt_hash(&vs, sizeof(vs), key);
	key = sc::sculpt_hash(&margin, sizeof(margin), key);
	if (lake_shape && lake_shape_key == key) return lake_shape;
	std::vector<float> x, z;
	for (int i = 0; i < poly.size(); i++) {
		if (!x.empty() && std::fabs(poly[i].x - x.back()) + std::fabs(poly[i].y - z.back()) < 1e-3f) continue;
		x.push_back(poly[i].x);
		z.push_back(poly[i].y);
	}
	if (x.size() > 3 && std::fabs(x[0] - x.back()) + std::fabs(z[0] - z.back()) < 1e-3f) {
		x.pop_back();
		z.pop_back();
	}
	auto s = std::make_shared<sc::LakeShape>();
	s->build(x, z, vs, margin); // on the terrain's vertices
	lake_shape = s->valid() ? s : nullptr;
	lake_shape_key = key;
	return lake_shape;
}

bool TerrainArea::make_lake_def(sc::LakeDef &r_def) {
	r_def.shape = get_lake_shape();
	if (!r_def.shape) return false;
	r_def.level = lake_water_y;
	r_def.depth = lake_depth;
	r_def.shore = lake_shore_width;
	r_def.bank = lake_bank_width;
	r_def.wetness = lake_shore_wetness;
	r_def.bed_texture = lake_bed_texture;
	r_def.texture_blend = lake_texture_blend;
	r_def.natural = lake_natural_shape;
	// the same for every lake (the noise is in world metres, so each differs by its place). Not from the area's id: a new
	// lake has none until its scene is saved, and its bed would change shape then.
	r_def.seed = sc::sculpt_hash("", 0, 0x1A4Eull);
	return true;
}

bool TerrainArea::put_lake_level(float p_y) {
	if (!std::isfinite(p_y)) return false;
	const bool moved = !lake_has_level || std::fabs(p_y - lake_water_y) > 0.005f;
	if (!moved) return false;
	lake_water_y = p_y;
	lake_has_level = true;
	refresh_warnings();
	return true;
}

void TerrainArea::set_lake_level_mode(int v) {
	v = v == 1 ? 1 : 0;
	if (v == lake_level_mode) return;
	lake_level_mode = v;
	if (v == 1 && is_node_ready() && lake_has_level) lake_height = std::round(lake_water_y * 100.f) / 100.f; // it stays where it is
	notify_property_list_changed();
	notify_changed();
}

void TerrainArea::on_lake_look_changed() { // the water alone: nothing is scattered
	if (is_node_ready() && is_lake()) rebuild_lake_mesh();
}

// ------------------------------------------------------------------ rivers
std::vector<TerrainPath *> TerrainArea::lake_rivers() const {
	std::vector<TerrainPath *> out;
	TerrainScatter *ts = is_inside_tree() ? get_scatter() : nullptr;
	if (!ts) return out;
	const AABB b = get_bounds().grow(30.f);
	for (TerrainPath *p : ts->find_paths()) {
		if (!p->get_enabled() || !p->is_inside_tree() || p->get_mesh_type() != 2) continue;
		const AABB r = p->get_bounds();
		if (r.size == Vector3() || r.position.x > b.position.x + b.size.x || r.position.x + r.size.x < b.position.x || r.position.z > b.position.z + b.size.z || r.position.z + r.size.z < b.position.z) continue;
		out.push_back(p);
	}
	return out;
}

void TerrainArea::refresh_lake_rivers() {
	for (TerrainPath *p : lake_rivers()) p->lakes_changed();
}

// ------------------------------------------------------------------ the surface
void TerrainArea::free_lake_mesh() {
	if (lake_instance.is_valid())
		if (RenderingServer *rs = RenderingServer::get_singleton()) rs->free_rid(lake_instance);
	lake_instance = RID();
	lake_mesh.unref();
}

// Clear water as deep as a lake's is not colourless: water itself takes red within metres, green over tens, blue last
// (Pope & Fry 1997), and the little it scatters back is blue. A river's Clear stream (no tint) is right in a stream a
// few decimetres deep; over a lake's metres the bed would show through as if there were no water.
static void clear_lake_look(Vector3 &r_absorption, Vector3 &r_scatter, float &r_turbidity) {
	r_absorption = Vector3(0.3f, 0.06f, 0.035f);
	const Color lin = Color(0.03f, 0.09f, 0.12f).srgb_to_linear();
	r_scatter = Vector3(lin.r, lin.g, lin.b);
	r_turbidity = 0.15f;
}

// In the editor an empty Material slot gets the lake's own copy of its river's water material (the addon's without a
// river), with the river's colour and refraction written into it, so it looks as before and every parameter can be
// edited right there, for this lake only (as a river's empty slot does). Saved with the scene.
void TerrainArea::fill_lake_material() {
	if (lake_material.is_valid() || !Engine::get_singleton()->is_editor_hint() || !is_inside_tree()) return;
	TerrainPath *like = nullptr;
	for (TerrainPath *p : lake_rivers()) {
		const std::shared_ptr<const sc::LakeShape> s = get_lake_shape();
		if (s && !p->mouths_in(*s).empty()) {
			like = p;
			break;
		}
	}
	const Ref<Material> from = lake_surface_material(like);
	if (from.is_null()) return;
	Ref<Material> m = from->duplicate(); // (the shader stays shared: its updates apply)
	Ref<ShaderMaterial> sm = m;
	if (like && sm.is_valid() && sm->get_shader().is_valid()) {
		Vector3 absorb, scatter;
		float turbidity;
		like->water_look(absorb, scatter, turbidity);
		if (like->get_water_preset() == 1) clear_lake_look(absorb, scatter, turbidity);
		if (absorb.x >= 0.f) { // a preset or the river's own colour: into the copy (the material's own otherwise)
			sm->set_shader_parameter("absorption", absorb);
			sm->set_shader_parameter("scatter_color", Color(scatter.x, scatter.y, scatter.z).linear_to_srgb());
			sm->set_shader_parameter("turbidity", turbidity);
		}
		sm->set_shader_parameter("refraction", like->get_water_refraction());
	}
	lake_material = m;
	notify_property_list_changed();
}

Ref<Material> TerrainArea::lake_surface_material(TerrainPath *p_river) const {
	if (lake_material.is_valid()) return lake_material;
	if (p_river) return p_river->get_water_material();
	static const char *PATH = "res://addons/terrain3d_scatter/materials/river_water.tres";
	return ResourceLoader::get_singleton()->exists(PATH) ? Ref<Material>(ResourceLoader::get_singleton()->load(PATH)) : Ref<Material>();
}

void TerrainArea::rebuild_lake_mesh() {
	if (!is_inside_tree()) return;
	TerrainScatter *ts = get_scatter();
	if (is_lake() && enabled && !lake_has_level && ts) ts->update_lake_level(this); // (a run works it out with the terrain)
	const std::shared_ptr<const sc::LakeShape> shape = is_lake() && enabled && lake_has_level ? get_lake_shape() : nullptr;
	RenderingServer *rs = RenderingServer::get_singleton();
	Ref<World3D> world = get_world_3d();
	if (!shape || !rs || world.is_null()) {
		free_lake_mesh();
		river_live::lakes_changed();
		return;
	}
	const std::vector<TerrainPath *> rivers = lake_rivers();
	std::vector<sc::LakeMouth> mouths;
	TerrainPath *like = nullptr; // the river whose look the lake takes: the first that meets it
	float offset = 0.f;
	for (TerrainPath *p : rivers) {
		const std::vector<sc::LakeMouth> m = p->mouths_in(*shape);
		if (!m.empty() && !like) like = p;
		mouths.insert(mouths.end(), m.begin(), m.end());
	}
	const sc::LakeMesh M = sc::lake_mesh(*shape, mouths, shape->cell);
	const int n = (int)M.x.size();
	if (n < 3 || M.index.size() < 3) {
		free_lake_mesh();
		return;
	}
	PackedVector3Array pos, nrm;
	PackedVector2Array uv2;
	PackedColorArray col;
	PackedFloat32Array tan, c0, c1;
	PackedInt32Array idx;
	pos.resize(n);
	nrm.resize(n);
	uv2.resize(n);
	col.resize(n);
	tan.resize(n * 4);
	c0.resize(n * 4);
	c1.resize(n * 4);
	idx.resize((int64_t)M.index.size());
	const float to = Math::deg_to_rad(lake_wind_direction); // as the wind settings: where it comes from, 0 north (-Z), 90 east (+X)
	const float wu = -std::sin(to) * lake_wave_speed, wv = std::cos(to) * lake_wave_speed;
	for (int i = 0; i < n; i++) {
		pos.set(i, Vector3(M.x[i], lake_water_y, M.z[i]));
		nrm.set(i, Vector3(0, 1, 0));
		uv2.set(i, Vector2(M.x[i], M.z[i])); // world metres, like a simulated river's
		col.set(i, Color(M.fade[i], 1, 1, 1));
		float u = wu, v = wv;
		sc::lake_current(mouths, M.x[i], M.z[i], u, v);
		const float sp = std::sqrt(u * u + v * v);
		const float t[4] = { 1, 0, 0, -1 }; // U along +X, V along +Z
		const float a[4] = { sp > 1e-4f ? u / sp : 1.f, sp > 1e-4f ? v / sp : 0.f, -(sp + 0.001f), 0.f };
		const float b[4] = { 0.f, std::max(0.05f, lake_depth * sc::lake_ease(shape->at(M.x[i], M.z[i]) / std::max(0.5f, lake_shore_width))), 0.f, 1.f };
		for (int k = 0; k < 4; k++) {
			tan.set(i * 4 + k, t[k]);
			c0.set(i * 4 + k, a[k]);
			c1.set(i * 4 + k, b[k]);
		}
	}
	for (size_t i = 0; i < M.index.size(); i++) idx.set((int64_t)i, M.index[i]);
	Array arr;
	arr.resize(Mesh::ARRAY_MAX);
	arr[Mesh::ARRAY_VERTEX] = pos;
	arr[Mesh::ARRAY_NORMAL] = nrm;
	arr[Mesh::ARRAY_TANGENT] = tan;
	arr[Mesh::ARRAY_COLOR] = col;
	arr[Mesh::ARRAY_TEX_UV] = uv2;
	arr[Mesh::ARRAY_TEX_UV2] = uv2;
	arr[Mesh::ARRAY_CUSTOM0] = c0;
	arr[Mesh::ARRAY_CUSTOM1] = c1;
	arr[Mesh::ARRAY_INDEX] = idx;
	lake_mesh.instantiate();
	lake_mesh->add_surface_from_arrays(Mesh::PRIMITIVE_TRIANGLES, arr, TypedArray<Array>(), Dictionary(),
			(int64_t)Mesh::ARRAY_CUSTOM_RGBA_FLOAT << Mesh::ARRAY_FORMAT_CUSTOM0_SHIFT | (int64_t)Mesh::ARRAY_CUSTOM_RGBA_FLOAT << Mesh::ARRAY_FORMAT_CUSTOM1_SHIFT);
	const Ref<Material> mat = lake_surface_material(like);
	lake_mesh->surface_set_material(0, mat);
	if (!lake_instance.is_valid()) {
		lake_instance = rs->instance_create();
		rs->instance_set_scenario(lake_instance, world->get_scenario());
		rs->instance_set_transform(lake_instance, Transform3D());
		rs->instance_attach_object_instance_id(lake_instance, get_instance_id());
		rs->instance_geometry_set_cast_shadows_setting(lake_instance, RenderingServer::SHADOW_CASTING_SETTING_OFF);
	}
	rs->instance_set_base(lake_instance, lake_mesh->get_rid());
	rs->instance_set_visible(lake_instance, is_visible_in_tree());
	// drawn before the rivers that fade out over it: water is sorted by the middle of its mesh
	const Vector3 c = lake_mesh->get_aabb().get_center();
	for (TerrainPath *p : rivers)
		if (p->get_surface_mesh().is_valid()) offset = std::max(offset, (float)c.distance_to(p->get_surface_mesh()->get_aabb().get_center()));
	rs->instance_set_pivot_data(lake_instance, -(offset + 5.f), true);
	const Ref<ShaderMaterial> sm = mat;
	if (sm.is_valid() && sm->get_shader().is_valid() && sm->get_shader()->get_code().contains("flow_speed_mult")) {
		auto set = [&](const char *p_name, const Variant &p_value) { rs->instance_geometry_set_shader_parameter(lake_instance, p_name, p_value); };
		Vector3 absorb(-1, -1, -1), scatter(-1, -1, -1);
		float turbidity = -1.f;
		const bool own = lake_material.is_valid() && lake_water == 0; // the colour and refraction of the lake's material
		if (lake_water == 1) clear_lake_look(absorb, scatter, turbidity);
		else if (lake_water >= 2 && lake_water <= 5) TerrainPath::preset_look(lake_water, absorb, scatter, turbidity);
		else if (like && !own) like->water_look(absorb, scatter, turbidity);
		set("river_absorption", absorb);
		set("river_scatter", scatter);
		set("river_turbidity", turbidity);
		set("wave_strength_mult", lake_wave_strength);
		set("river_ior", own ? -1.f : (like ? like->get_water_refraction() : 1.333f));
		set("reflectivity_mult", like ? like->get_water_reflectivity() : 1.f);
		set("caustics_mult", like ? like->get_water_caustics() : 1.f);
		set("shore_mult", like ? like->get_water_shore_softness() : 1.f);
		set("wave_size_mult", like ? like->get_water_wave_size() : 1.f);
		set("foam_mult", 0.25f * (like ? like->get_water_foam() : 1.f)); // still water: only a little foam along the shore
		set("debug_view", like ? (float)like->get_water_debug_view() : 0.f);
	}
	river_live::lakes_changed();
}

void TerrainArea::lake_notification(int p_what) {
	switch (p_what) {
		case NOTIFICATION_ENTER_TREE:
			if (std::find(lake_list().begin(), lake_list().end(), this) == lake_list().end()) lake_list().push_back(this);
			callable_mp(this, &TerrainArea::refresh_lake).call_deferred(); // once the terrain and the rivers are there
			break;
		case NOTIFICATION_EXIT_TREE: {
			const std::vector<TerrainPath *> rivers = lake_rivers();
			auto &l = lake_list();
			l.erase(std::remove(l.begin(), l.end(), this), l.end());
			free_lake_mesh();
			river_live::lakes_changed();
			for (TerrainPath *p : rivers) callable_mp(p, &TerrainPath::lakes_changed).call_deferred();
		} break;
		case NOTIFICATION_VISIBILITY_CHANGED:
			if (lake_instance.is_valid()) RenderingServer::get_singleton()->instance_set_visible(lake_instance, is_visible_in_tree());
			if (is_node_ready()) refresh_lake_rivers();
			break;
	}
}

void TerrainArea::refresh_lake() {
	if (!is_inside_tree() || !is_lake()) return;
	fill_lake_material();
	if (lake_bed_version < 1 && Engine::get_singleton()->is_editor_hint()) { // saved before the natural shape: dug again once
		lake_bed_version = 1;
		notify_changed();
	}
	rebuild_lake_mesh();
	refresh_lake_rivers();
}

Dictionary TerrainArea::get_lake_water_at(const Vector3 &p_position) {
	Dictionary d;
	const std::shared_ptr<const sc::LakeShape> s = is_lake() && enabled && lake_has_level ? get_lake_shape() : nullptr;
	TerrainScatter *ts = s && is_inside_tree() ? get_scatter() : nullptr;
	const float ground = ts && s->at(p_position.x, p_position.z) > 0.f ? ts->get_terrain_height(p_position) : NAN;
	const bool in = std::isfinite(ground) && ground < lake_water_y;
	float u = 0.f, v = 0.f;
	if (in) {
		std::vector<sc::LakeMouth> mouths;
		for (TerrainPath *p : lake_rivers()) {
			const std::vector<sc::LakeMouth> m = p->mouths_in(*s);
			mouths.insert(mouths.end(), m.begin(), m.end());
		}
		sc::lake_current(mouths, p_position.x, p_position.z, u, v);
	}
	d["in_water"] = in;
	d["level"] = in ? lake_water_y : 0.f;
	d["depth"] = in ? lake_water_y - ground : 0.f;
	d["current"] = Vector3(u, 0.f, v);
	return d;
}

// ------------------------------------------------------------------ TerrainScatter's part
// The level of an Automatic lake: as high as its lowest shore holds (a little under it), and no higher than the rivers that
// meet it. p_ground: the terrain before this node's paths.
float TerrainScatter::find_lake_level(TerrainArea *p_lake, const std::function<float(float, float)> &p_ground, const std::function<float(const TerrainPath *, float, float)> &p_river) {
	if (p_lake->get_lake_level_mode() == 1) return p_lake->get_lake_height();
	const std::shared_ptr<const sc::LakeShape> s = p_lake->get_lake_shape();
	if (!s) return NAN;
	float low = 1e30f;
	const int n = (int)s->px.size();
	for (int i = 0; i < n; i++) {
		const int q = (i + 1) % n;
		const float len = std::hypot(s->px[q] - s->px[i], s->pz[q] - s->pz[i]);
		const int steps = std::max(1, (int)std::ceil(len / s->cell));
		for (int k = 0; k < steps; k++) {
			const float h = p_ground(s->px[i] + (s->px[q] - s->px[i]) * k / steps, s->pz[i] + (s->pz[q] - s->pz[i]) * k / steps);
			if (std::isfinite(h)) low = std::min(low, h);
		}
	}
	if (low > 1e29f) return NAN; // no terrain under it
	float level = low - sc::LakeDef::RIM;
	for (TerrainPath *p : p_lake->lake_rivers())
		for (const sc::LakeMouth &m : p->mouths_in(*s)) {
			const float y = p_river(p, m.x, m.z);
			if (std::isfinite(y)) level = std::min(level, y);
		}
	return level + p_lake->get_lake_level_offset();
}

void TerrainScatter::update_lake_level(TerrainArea *p_lake) {
	const float y = find_lake_level(p_lake, [&](float x, float z) { return get_base_height(Vector3(x, 0.f, z)); },
			[&](const TerrainPath *p, float x, float z) { return get_base_height(Vector3(x, 0.f, z)) - p->get_depth() + p->get_water_level(); });
	p_lake->put_lake_level(y);
}

// This node's enabled lakes for a snapshot, at the level the ground and the carved rivers (p_own, p_index) give them.
void TerrainScatter::collect_lakes(Snapshot &r_snap, const sc::PathField *p_own, const std::map<const TerrainPath *, size_t> &p_index) {
	std::vector<sc::PathHit> tmp;
	sc::TerrainView::Cursor cur;
	auto ground = [&](float x, float z) {
		sc::TerrainSample s;
		return sc::sample_terrain(r_snap.terrain, x, z, s, cur) ? s.y : NAN;
	};
	for (TerrainArea *v : find_volumes()) {
		if (!v->is_lake() || !v->get_enabled()) continue;
		const bool had = v->has_lake_level();
		const float y = find_lake_level(v, ground, [&](const TerrainPath *p, float x, float z) {
			const float h = ground(x, z);
			return p_own && p_index.count(p) ? h + p_own->carve(x, z, h, tmp) + p->get_water_level() : NAN;
		});
		if (v->put_lake_level(y) && had) callable_mp(this, &TerrainScatter::on_lake_level_changed).call_deferred(v); // its shore is elsewhere now: all of it is redone
		sc::LakeDef d;
		if (v->has_lake_level() && v->make_lake_def(d)) {
			d.prepare(ground);
			r_snap.lakes.push_back(d);
		}
	}
}

void TerrainScatter::on_lake_level_changed(Object *p_lake) {
	if (TerrainArea *v = Object::cast_to<TerrainArea>(p_lake)) mark_cells_dirty(cells_of(v->get_bounds()), "a lake's level changed");
}
