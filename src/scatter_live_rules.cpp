// Live texture overrides: while texture overrides are edited, the editor's terrain shader works them out per pixel, like
// Terrain3D's own autoshader, so a slider moves the textures on the next frame. Nothing is written until Bake, which
// copies the rules into baked_texture_overrides; only those are written into the control map (terrain_scatter.cpp), and
// layers' texture filters and override masks see them.
//
// How: the rule maths of core/texture_rules.h, mirrored in GLSL (texture_rules_glsl below), is added to Terrain3D's
// terrain shader on the rendering server only (RenderingServer::shader_set_code on Terrain3D's shader RID): no
// resource changes, nothing of it is saved. Terrain3D regenerates that code now and then (switching editor tools); the
// rules are put back within 0.1 s. What a shader can't work out quickly per pixel comes from small maps per region,
// made once (and again for regions whose ground changes): 2 m slopes, distances to roads and rivers, hollows / ridges
// (rule_fields_region), and where the rules may draw (rule_live_mask: autoshaded pixels and those the last bake wrote).
// The rules' settings are shader uniforms set on the material RID directly (Terrain3D hides and never saves uniforms
// whose name starts with "_").
#include "terrain_scatter.h"
#include <algorithm>
#include <cmath>
#include <cstring>
#include <godot_cpp/classes/engine.hpp>
#include <godot_cpp/classes/image.hpp>
#include <godot_cpp/classes/rendering_server.hpp>
#include <godot_cpp/classes/time.hpp>
#include <godot_cpp/classes/worker_thread_pool.hpp>
#include <godot_cpp/variant/callable_method_pointer.hpp>
#include <godot_cpp/variant/utility_functions.hpp>

using namespace godot;

bool build_path_def(const TerrainPath *p_path, const sc::TerrainView *p_terrain, sc::PathDef &r_def, const sc::PathDef *p_parent);
void path_layer_rules(const TerrainPath *p_path, const TerrainScatter *p_for, sc::PathDef &r_def);

static constexpr int LIVE_MAX_RULES = 32;
static const char *LIVE_MARK = "// Terrain3D Scatter: live texture overrides";

bool scatter_core_rule(const ScatterTextureOverride *r, sc::TextureRule &t) {
	if (!r || !r->get_enabled() || r->get_texture() < 0 || r->get_texture() > 31) return false;
	t.texture = r->get_texture();
	t.strength = r->get_strength();
	t.height_min = r->get_height_min();
	t.height_max = r->get_height_max();
	t.height_falloff = r->get_height_falloff();
	t.slope_min = r->get_slope_min();
	t.slope_max = r->get_slope_max();
	t.slope_falloff = r->get_slope_falloff();
	t.facing_amount = r->get_facing_amount();
	t.facing_direction = r->get_facing_direction();
	t.ground_shape = r->get_ground_shape();
	t.shape_depth = r->get_shape_depth();
	t.shape_radius = r->get_shape_radius();
	t.near_paths = r->get_near_paths();
	t.path_kind = r->get_path_kind();
	t.path_distance = r->get_path_distance();
	t.path_falloff = r->get_path_falloff();
	t.noise_amount = r->get_noise_amount();
	t.noise_scale = r->get_noise_scale();
	t.seed = sc::splitmix64((uint64_t)(int64_t)r->get_seed() ^ 0x7E7u);
	return true;
}

// ------------------------------------------------------------------ shader code
// Mirrors texture_rule_weight / texture_rules_stack / rule_fbm / the live map encodings of core/texture_rules.h.
static const char *GLSL_TOP = R"(
// Terrain3D Scatter: live texture overrides (added by the plugin while its texture overrides are not baked; never saved)
uniform int _sc_rule_count = 0;
uniform vec4 _sc_ra[32]; // texture, strength, height min, height max
uniform vec4 _sc_rb[32]; // height falloff, slope min, slope max, slope falloff
uniform vec4 _sc_rc[32]; // facing amount, facing direction (rad), ground shape, shape depth
uniform vec4 _sc_rd[32]; // near paths, path kind, path distance, path falloff
uniform vec4 _sc_re[32]; // noise amount, noise scale, -, shape slot
uniform int _sc_seed[32];
uniform vec4 _sc_auto = vec4(1.0, 0.1, 0.0, 1.0); // autoshader: slope, height reduction, base, overlay
uniform int _sc_shapes_on = 0;
uniform highp sampler2DArray _sc_rule_mask : filter_nearest, repeat_disable;
uniform highp sampler2DArray _sc_rule_fields : filter_linear, repeat_disable;
uniform highp sampler2DArray _sc_rule_shapes : filter_linear, repeat_disable;

uint sc_hash(uint x) {
	x ^= x >> 16u;
	x *= 0x7feb352du;
	x ^= x >> 15u;
	x *= 0x846ca68bu;
	x ^= x >> 16u;
	return x;
}
float sc_corner(uint seed, int a, int b) {
	return float(sc_hash(seed ^ sc_hash(uint(a) ^ sc_hash(uint(b)))) >> 8u) * (1.0 / 16777216.0);
}
float sc_vnoise(uint seed, vec2 p) {
	vec2 p0 = floor(p);
	ivec2 i = ivec2(p0);
	vec2 f = p - p0;
	vec2 s = f * f * (3.0 - 2.0 * f);
	float a = sc_corner(seed, i.x, i.y), b = sc_corner(seed, i.x + 1, i.y);
	float c = sc_corner(seed, i.x, i.y + 1), d = sc_corner(seed, i.x + 1, i.y + 1);
	float ab = a + (b - a) * s.x, cd = c + (d - c) * s.x;
	return ab + (cd - ab) * s.y;
}
float sc_fbm(uint seed, vec2 p) {
	float sum = 0.0, amp = 0.5, norm = 0.0;
	for (uint k = 0u; k < 3u; k++) {
		sum += amp * sc_vnoise(seed + k * 101u, p);
		norm += amp;
		p *= 2.0;
		amp *= 0.5;
	}
	return sum / norm;
}
float sc_smooth(float a, float b, float x) {
	if (b <= a) return x >= b ? 1.0 : 0.0;
	float t = clamp((x - a) / (b - a), 0.0, 1.0);
	return t * t * (3.0 - 2.0 * t);
}
float sc_range(float v, float lo, float hi, float fo) {
	if (fo <= 0.0) return (v >= lo && v <= hi) ? 1.0 : 0.0;
	return sc_smooth(lo - fo, lo, v) * (1.0 - sc_smooth(hi, hi + fo, v));
}
float sc_dec_signed(float b, float m) {
	float t = (b * 255.0 - 128.0) / 127.0;
	return sign(t) * t * t * m;
}
float sc_dec_dist(float b) {
	return b * 255.0 > 254.5 ? 1e30 : b * b * 128.0;
}
// The rule word for this pixel (control map fields: base << 27, overlay << 22, blend << 14).
uint sc_texture_rules(vec3 pos, vec4 fl, vec4 sh) {
	float gx = sc_dec_signed(fl.r, 8.0), gz = sc_dec_signed(fl.g, 8.0);
	float g = sqrt(gx * gx + gz * gz);
	float ny = 1.0 / sqrt(1.0 + g * g);
	float slope = acos(clamp(ny, -1.0, 1.0)) * (180.0 / 3.14159265);
	float road = sc_dec_dist(fl.b), river = sc_dec_dist(fl.a);
	// each rule's weight first; then what each shows: its weight times what the rules after it leave (the same sums as
	// the bake's stack, without a 32-texture table per rule)
	float rw[32];
	for (int r = 0; r < _sc_rule_count; r++) {
		rw[r] = 0.0;
		vec4 qa = _sc_ra[r], qb = _sc_rb[r], qc = _sc_rc[r], qd = _sc_rd[r], qe = _sc_re[r];
		float w = clamp(qa.y, 0.0, 1.0);
		if (w <= 0.0) continue;
		w *= sc_range(pos.y, qa.z, qa.w, qb.x);
		if (w <= 0.0) continue;
		w *= sc_range(slope, qb.y, qb.z, qb.w);
		if (w <= 0.0) continue;
		if (qc.x > 0.0 && g > 1e-6) {
			float dx = sin(qc.y), dz = -cos(qc.y);
			float f = 0.5 + 0.5 * (-(gx * dx + gz * dz) / g);
			w *= 1.0 - min(1.0, qc.x) * sc_smooth(2.0, 15.0, slope) * (1.0 - f);
		}
		if (qc.z > 0.5) {
			int slot = int(qe.w);
			float s = slot == 0 ? sh.r : slot == 1 ? sh.g : slot == 2 ? sh.b : sh.a;
			float c = sc_dec_signed(s, 16.0);
			w *= sc_smooth(0.0, max(0.01, qc.w), qc.z < 1.5 ? c : -c);
			if (w <= 0.0) continue;
		}
		if (qd.x > 0.5) {
			float d = qd.y > 1.5 ? river : qd.y > 0.5 ? road : min(road, river);
			float near = 1.0 - sc_smooth(qd.z, qd.z + max(0.0, qd.w), max(0.0, d));
			w *= qd.x < 1.5 ? near : 1.0 - near;
		}
		if (qe.x > 0.0 && w > 0.0) {
			float s = max(0.05, qe.y);
			float n = clamp((sc_fbm(uint(_sc_seed[r]), pos.xz / s) - 0.5) / 0.3, -1.0, 1.0);
			w = clamp(w + 2.0 * min(1.0, qe.x) * n, 0.0, 1.0);
		}
		rw[r] = max(w, 0.0);
	}
	int ids[34];
	float ws[34];
	int m = 0;
	float cover = 1.0;
	for (int r = _sc_rule_count - 1; r >= -2; r--) {
		float c;
		int id;
		if (r >= 0) {
			c = rw[r] * cover;
			cover *= 1.0 - rw[r];
			id = int(_sc_ra[r].x) & 31;
		} else { // the autoshader underneath: overlay on flat, low ground, base on slopes
			float ab = clamp(_sc_auto.x * 2.0 * (ny - 1.0) + 1.0 - _sc_auto.y * 0.01 * pos.y, 0.0, 1.0);
			c = (r == -1 ? 1.0 - ab : ab) * cover;
			id = int(r == -1 ? _sc_auto.z : _sc_auto.w) & 31;
		}
		if (c <= 0.0) continue;
		int k = 0;
		while (k < m && ids[k] != id) k++;
		if (k == m) {
			ids[m] = id;
			ws[m] = 0.0;
			m++;
		}
		ws[k] += c;
	}
	// the two strongest (ties: the lower texture id, like the bake)
	int t1 = 0, t2 = -1;
	float w1 = 0.0, w2 = 0.0;
	if (m > 0) {
		int i1 = 0;
		for (int k = 1; k < m; k++) if (ws[k] > ws[i1] || (ws[k] == ws[i1] && ids[k] < ids[i1])) i1 = k;
		t1 = ids[i1];
		w1 = ws[i1];
		for (int k = 0; k < m; k++) {
			if (k == i1) continue;
			if (t2 < 0 || ws[k] > w2 || (ws[k] == w2 && ids[k] < t2)) {
				t2 = ids[k];
				w2 = ws[k];
			}
		}
	}
	uint b6 = 0u;
	int over = t1;
	if (t2 >= 0) {
		over = t2;
		b6 = uint(floor(clamp(w2 / (w1 + w2), 0.0, 1.0) * 63.0 + 0.5));
	}
	return (uint(t1) << 27u) | (uint(over) << 22u) | (((b6 * 255u + 31u) / 63u) << 14u);
}
)";

// Right before Terrain3D decodes the control words: vertices where the rules may draw get the rules' word (the other
// control bits, e.g. UV rotation, stay).
static const char *GLSL_APPLY = R"(
	// Terrain3D Scatter: live texture overrides (where the last bake wrote and where the autoshader draws)
	if (region_uv.z > -1.0) {
		uvec4 sc_on = uvec4(
			index[0].z >= 0 ? uint(texelFetch(_sc_rule_mask, index[0], 0).r > 0.5) : 0u,
			index[1].z >= 0 ? uint(texelFetch(_sc_rule_mask, index[1], 0).r > 0.5) : 0u,
			index[2].z >= 0 ? uint(texelFetch(_sc_rule_mask, index[2], 0).r > 0.5) : 0u,
			index[3].z >= 0 ? uint(texelFetch(_sc_rule_mask, index[3], 0).r > 0.5) : 0u);
		if (any(greaterThan(sc_on, uvec4(0u)))) {
			vec4 sc_f = textureLod(_sc_rule_fields, region_uv, 0.0);
			vec4 sc_s = _sc_shapes_on > 0 ? textureLod(_sc_rule_shapes, region_uv, 0.0) : vec4(128.0 / 255.0);
			uint sc_word = sc_texture_rules(v_vertex, sc_f, sc_s);
			control = control * (1u - sc_on) + ((control & uvec4(0x00003FFEu)) | uvec4(sc_word)) * sc_on;
		}
	}
)";

// Terrain3D's shader code with the rules added; empty when it isn't the shader we know.
static String inject_rules(const String &p_code) {
	if (p_code.contains(LIVE_MARK)) return p_code;
	const int frag = p_code.find("void fragment()");
	const int decode = p_code.find("ivec4 t_id[2]");
	if (frag < 0 || decode < frag || !p_code.contains("region_uv") || !p_code.contains("v_vertex")) return String();
	const int line = p_code.rfind("\n", decode); // the start of the decode's line
	if (line < frag) return String();
	String out = p_code.insert(line, String(GLSL_APPLY));
	return out.insert(frag, String(GLSL_TOP) + "\n");
}

// ------------------------------------------------------------------ baked or not
uint64_t TerrainScatter::rule_settings_hash(const Array &p_rules, const float *p_autoshade) {
	sc::TextureRuleSet set;
	for (int i = 0; i < p_rules.size(); i++) {
		const ScatterTextureOverride *r = Object::cast_to<ScatterTextureOverride>((Object *)p_rules[i]);
		sc::TextureRule t;
		if (scatter_core_rule(r, t)) set.rules.push_back(t);
	}
	if (p_autoshade) {
		set.auto_slope = p_autoshade[0];
		set.auto_reduction = p_autoshade[1];
		set.auto_base = (int)p_autoshade[2];
		set.auto_over = (int)p_autoshade[3];
	}
	sc::Hasher h;
	h.word(set.hash());
	for (int i = 0; i < p_rules.size(); i++) { // names: override masks find rules by them
		const ScatterTextureOverride *r = Object::cast_to<ScatterTextureOverride>((Object *)p_rules[i]);
		if (!r || !r->get_enabled()) continue;
		const CharString n = r->mask_name(nullptr).utf8();
		h.bytes(n.get_data(), n.length());
	}
	return h.h;
}

void TerrainScatter::update_rules_baked_state() {
	Object *t = get_terrain();
	const AutoShade as = t ? get_autoshade(t) : AutoShade();
	const float now[4] = { as.slope, as.reduction, (float)as.base, (float)as.over };
	const uint64_t lh = rule_settings_hash(texture_overrides, now);
	const uint64_t bh = rule_settings_hash(baked_texture_overrides, baked_autoshade.size() == 4 ? baked_autoshade.ptr() : now);
	if (lh != live.live_hash) live.params_dirty = true;
	live.live_hash = lh;
	live.baked_hash = bh;
	const bool unbaked = lh != bh;
	if (unbaked != live.unbaked) {
		live.unbaked = unbaked;
		refresh_warnings();
	}
}

bool TerrainScatter::is_texture_overrides_baked() {
	update_rules_baked_state();
	return !live.unbaked;
}

// Scenes from before Bake: the rules in the scene are what the terrain has (when there is a record of what they wrote).
void TerrainScatter::migrate_baked_rules() {
	if (!baked_texture_overrides.is_empty() || texture_overrides.is_empty()) return;
	load_paint();
	if (paint.rule_cells.empty()) return;
	Array copy;
	for (int i = 0; i < texture_overrides.size(); i++) {
		Ref<Resource> r = texture_overrides[i];
		copy.push_back(r.is_valid() ? Variant(r->duplicate()) : Variant());
	}
	baked_texture_overrides = copy; // baked_autoshade stays empty: the material's settings, as before
}

void TerrainScatter::set_baked_texture_overrides(const Array &p_rules) {
	baked_texture_overrides = scatter_upgrade_overrides(p_rules); // old scenes: ScatterTextureRule -> ScatterTextureOverride
	if (!is_inside_tree()) return; // loading
	if (!is_read_only()) data_version = wanted_data_version();
	update_rules_baked_state();
	if (Engine::get_singleton()->is_editor_hint()) live.bake_running = true; // the live view stays until it is written
	mark_rules_dirty("texture overrides baked");
	refresh_warnings();
}

void TerrainScatter::bake_texture_overrides() {
	if (refuse_writes()) return;
	Array copy;
	for (int i = 0; i < texture_overrides.size(); i++) {
		Ref<Resource> r = texture_overrides[i];
		copy.push_back(r.is_valid() ? Variant(r->duplicate()) : Variant());
	}
	Object *t = get_terrain();
	const AutoShade as = t ? get_autoshade(t) : AutoShade();
	PackedFloat32Array a;
	a.push_back(as.slope);
	a.push_back(as.reduction);
	a.push_back((float)as.base);
	a.push_back((float)as.over);
	baked_autoshade = a;
	set_baked_texture_overrides(copy);
}

// ------------------------------------------------------------------ the live view
void TerrainScatter::live_rules_regions_changed(const std::set<std::pair<int, int>> &p_regions, bool p_ground) {
	if (!live.installed) return;
	for (const auto &r : p_regions) {
		live.mask_dirty.insert(r);
		if (!p_ground) continue;
		live.heights.erase(r);
		for (int dz = -1; dz <= 1; dz++) // slopes and hollows look across region edges
			for (int dx = -1; dx <= 1; dx++) live.ground_dirty.insert({ r.first + dx, r.second + dz });
	}
	live.delay = 0.25f; // a brush stroke sends many: work them out when it pauses
}

void TerrainScatter::live_map_job(int p_index) {
	const LiveJobs &J = live_jobs;
	const std::pair<int, int> reg = J.regions[p_index];
	const int rs = J.region_size, hs = rs / 2;
	const float vs = J.vertex_spacing;
	if (!J.fields.empty()) {
		PackedByteArray f, sh;
		f.resize((int64_t)hs * hs * 4);
		if (live.shapes_used) sh.resize((int64_t)hs * hs * 4);
		sc::rule_fields_region(*J.view, reg.first, reg.second, live.radii, live.path_max > 0.f ? live.paths.get() : nullptr, live.path_max, f.ptrw(),
				live.shapes_used ? sh.ptrw() : nullptr);
		live_jobs.fields[p_index] = f;
		live_jobs.shapes[p_index] = sh;
	}
	// the mask: this node's rule record for the region, per vertex
	std::vector<uint16_t> rules((size_t)rs * rs, sc::ctl::RULE_NONE);
	const int n = sc::PaintStore::N, per = rs / n;
	bool any = false;
	for (int b = 0; b < per; b++)
		for (int a = 0; a < per; a++) {
			const sc::RuleCell *rc = paint.find_rule(reg.first * per + a, reg.second * per + b);
			if (!rc) continue;
			any = true;
			for (int y = 0; y < n; y++) memcpy(&rules[(size_t)(b * n + y) * rs + a * n], &rc->w[(size_t)y * n], n * sizeof(uint16_t));
		}
	const PackedByteArray &cb = J.control[p_index];
	auto hit = live.heights.find(reg);
	PackedByteArray m;
	m.resize((int64_t)rs * rs);
	if (cb.size() != (int64_t)rs * rs * 4 || hit == live.heights.end()) {
		memset(m.ptrw(), 0, m.size());
	} else {
		const auto &protect = live.protect;
		const int vx0 = reg.first * rs, vz0 = reg.second * rs;
		std::vector<std::shared_ptr<const sc::Mask>> near;
		for (const auto &pm : protect)
			if (pm && pm->intersects(vx0 * vs, vz0 * vs, (vx0 + rs) * vs, (vz0 + rs) * vs)) near.push_back(pm);
		sc::rule_live_mask(reinterpret_cast<const uint32_t *>(cb.ptr()), any ? rules.data() : nullptr, reinterpret_cast<const float *>(hit->second.ptr()), rs, vx0, vz0, vs,
				[&](float x, float z) {
					float p = 0.f;
					for (const auto &pm : near) p = std::max(p, pm->sample(x, z));
					return p;
				},
				m.ptrw());
	}
	live_jobs.mask[p_index] = m;
}

// Makes the live maps (p_all: every region and new textures; else the regions in live.ground_dirty / mask_dirty).
bool TerrainScatter::live_rules_build_maps(Object *p_terrain, bool p_all) {
	Object *data = get_data(p_terrain);
	if (!data) return false;
	RenderingServer *rs_srv = RenderingServer::get_singleton();
	const uint64_t t0 = Time::get_singleton()->get_ticks_usec();
	const int rs = (int)(int64_t)p_terrain->call("get_region_size");
	const float vs = (float)(double)p_terrain->call("get_vertex_spacing");
	const int hs = rs / 2;
	const Array locs = data->call("get_region_locations");
	std::vector<Vector2i> layers;
	for (int i = 0; i < locs.size(); i++) layers.push_back(locs[i]);
	if (layers.empty()) return false;
	if (layers != live.layers) p_all = true; // regions added or removed: Terrain3D's layer order changed
	// what the live rules look at: shape radii (up to 4), whether any is near paths
	std::vector<float> radii;
	bool paths_used = false;
	for (int i = 0; i < texture_overrides.size(); i++) {
		sc::TextureRule t;
		if (!scatter_core_rule(Object::cast_to<ScatterTextureOverride>((Object *)texture_overrides[i]), t)) continue;
		if (t.near_paths != 0) paths_used = true;
		if (t.ground_shape == 0) continue;
		const float r = std::min(sc::TEXTURE_RULE_MAX_RADIUS, std::max(vs, t.shape_radius));
		if (radii.size() < 4 && std::find(radii.begin(), radii.end(), r) == radii.end()) radii.push_back(r);
	}
	std::sort(radii.begin(), radii.end());
	sc::Hasher key;
	for (float r : radii) key.f(r);
	key.i(paths_used ? 1 : 0);
	if (key.h != live.fields_key) p_all = true;
	if (p_all) {
		live.radii = radii;
		live.shapes_used = !radii.empty();
		live.path_max = paths_used ? sc::live::DIST_MAX : 0.f;
		live.fields_key = key.h;
		live.layers = layers;
		live.heights.clear();
		live.protect.clear();
		collect_protect_masks(p_terrain, nullptr, nullptr, &live.protect);
		live.paths.reset();
		if (paths_used) { // the paths layers react to: this node's and the earlier nodes' (like a stream snapshot)
			auto field = std::make_shared<sc::PathField>();
			for (TerrainScatter *ts : get_stack()) {
				for (TerrainPath *pth : ts->find_paths()) {
					sc::PathDef d;
					if (pth->get_enabled() && build_path_def(pth, nullptr, d, nullptr)) {
						path_layer_rules(pth, this, d);
						field->paths.push_back(std::move(d));
					}
				}
				if (ts == this) break;
			}
			if (get_stack().empty())
				for (TerrainPath *pth : find_paths()) {
					sc::PathDef d;
					if (pth->get_enabled() && build_path_def(pth, nullptr, d, nullptr)) {
						path_layer_rules(pth, this, d);
						field->paths.push_back(std::move(d));
					}
				}
			if (!field->paths.empty()) {
				field->build();
				live.paths = field;
			}
		}
	}
	// regions to redo
	std::set<std::pair<int, int>> field_regs, mask_regs;
	std::set<std::pair<int, int>> have;
	for (const Vector2i &l : layers) have.insert({ l.x, l.y });
	if (p_all) {
		field_regs = have;
		mask_regs = have;
	} else {
		for (const auto &r : live.ground_dirty)
			if (have.count(r)) field_regs.insert(r);
		for (const auto &r : live.mask_dirty)
			if (have.count(r)) mask_regs.insert(r);
		for (const auto &r : field_regs) mask_regs.insert(r);
	}
	live.ground_dirty.clear();
	live.mask_dirty.clear();
	if (mask_regs.empty()) return true;
	// heights of every region the fields look at (cached), the control words of the ones being redone
	for (const Vector2i &l : layers) {
		const std::pair<int, int> k = { l.x, l.y };
		if (live.heights.count(k)) continue;
		Ref<Resource> region = data->call("get_region", l);
		Ref<Image> hm = region.is_valid() ? (Ref<Image>)region->call("get_height_map") : Ref<Image>();
		if (hm.is_null() || hm->get_format() != Image::FORMAT_RF || hm->get_width() != rs) continue;
		live.heights[k] = hm->get_data();
	}
	sc::TerrainView view;
	view.region_size = rs;
	view.vertex_spacing = vs;
	for (const auto &kv : live.heights) view.add_region(kv.first.first, kv.first.second, reinterpret_cast<const float *>(kv.second.ptr()), nullptr);
	load_paint();
	live_jobs = LiveJobs();
	live_jobs.view = &view;
	live_jobs.region_size = rs;
	live_jobs.vertex_spacing = vs;
	for (const auto &r : mask_regs) {
		live_jobs.regions.push_back(r);
		Ref<Resource> region = data->call("get_region", Vector2i(r.first, r.second));
		Ref<Image> cm = region.is_valid() ? (Ref<Image>)region->call("get_control_map") : Ref<Image>();
		live_jobs.control.push_back(cm.is_valid() && cm->get_format() == Image::FORMAT_RF && cm->get_width() == rs ? cm->get_data() : PackedByteArray());
	}
	const size_t n = live_jobs.regions.size();
	live_jobs.mask.resize(n);
	// fields only for the regions whose ground changed (a mask-only region keeps its fields)
	std::vector<std::pair<int, int>> mask_only;
	if (!field_regs.empty()) {
		live_jobs.fields.resize(n);
		live_jobs.shapes.resize(n);
	}
	const int64_t gid = WorkerThreadPool::get_singleton()->add_group_task(callable_mp(this, &TerrainScatter::live_map_job), (int)n, -1, true, "TerrainScatter live texture overrides");
	WorkerThreadPool::get_singleton()->wait_for_group_task_completion(gid);
	// to the GPU
	std::map<std::pair<int, int>, int> layer_of;
	for (size_t i = 0; i < layers.size(); i++) layer_of[{ layers[i].x, layers[i].y }] = (int)i;
	auto image = [](int p_size, Image::Format p_format, const PackedByteArray &p_bytes) { return Image::create_from_data(p_size, p_size, false, p_format, p_bytes); };
	PackedByteArray empty_mask, empty_fields, empty_shapes;
	empty_mask.resize((int64_t)rs * rs);
	memset(empty_mask.ptrw(), 0, empty_mask.size());
	empty_fields.resize((int64_t)hs * hs * 4);
	memset(empty_fields.ptrw(), 128, empty_fields.size());
	empty_shapes = empty_fields;
	if (p_all) {
		std::map<std::pair<int, int>, size_t> job_of;
		for (size_t i = 0; i < n; i++) job_of[live_jobs.regions[i]] = i;
		TypedArray<Ref<Image>> mi, fi, si;
		for (const Vector2i &l : layers) {
			auto it = job_of.find({ l.x, l.y });
			const bool ok = it != job_of.end();
			mi.push_back(image(rs, Image::FORMAT_R8, ok && live_jobs.mask[it->second].size() ? live_jobs.mask[it->second] : empty_mask));
			fi.push_back(image(hs, Image::FORMAT_RGBA8, ok && live_jobs.fields[it->second].size() ? live_jobs.fields[it->second] : empty_fields));
			if (live.shapes_used) si.push_back(image(hs, Image::FORMAT_RGBA8, ok && live_jobs.shapes[it->second].size() ? live_jobs.shapes[it->second] : empty_shapes));
		}
		const RID old_m = live.mask_tex, old_f = live.fields_tex, old_s = live.shapes_tex;
		live.mask_tex = rs_srv->texture_2d_layered_create(mi, RenderingServer::TEXTURE_LAYERED_2D_ARRAY);
		live.fields_tex = rs_srv->texture_2d_layered_create(fi, RenderingServer::TEXTURE_LAYERED_2D_ARRAY);
		live.shapes_tex = live.shapes_used ? rs_srv->texture_2d_layered_create(si, RenderingServer::TEXTURE_LAYERED_2D_ARRAY) : RID();
		Object *mat = p_terrain->call("get_material");
		if (mat) {
			const RID m = mat->call("get_material_rid");
			rs_srv->material_set_param(m, "_sc_rule_mask", live.mask_tex);
			rs_srv->material_set_param(m, "_sc_rule_fields", live.fields_tex);
			rs_srv->material_set_param(m, "_sc_rule_shapes", live.shapes_used ? Variant(live.shapes_tex) : Variant());
			rs_srv->material_set_param(m, "_sc_shapes_on", live.shapes_used ? 1 : 0);
		}
		if (old_m.is_valid()) rs_srv->free_rid(old_m);
		if (old_f.is_valid()) rs_srv->free_rid(old_f);
		if (old_s.is_valid()) rs_srv->free_rid(old_s);
	} else {
		for (size_t i = 0; i < n; i++) {
			const auto it = layer_of.find(live_jobs.regions[i]);
			if (it == layer_of.end()) continue;
			if (live_jobs.mask[i].size()) rs_srv->texture_2d_update(live.mask_tex, image(rs, Image::FORMAT_R8, live_jobs.mask[i]), it->second);
			if (!field_regs.count(live_jobs.regions[i]) || live_jobs.fields.empty()) continue;
			if (live_jobs.fields[i].size()) rs_srv->texture_2d_update(live.fields_tex, image(hs, Image::FORMAT_RGBA8, live_jobs.fields[i]), it->second);
			if (live.shapes_used && live_jobs.shapes[i].size()) rs_srv->texture_2d_update(live.shapes_tex, image(hs, Image::FORMAT_RGBA8, live_jobs.shapes[i]), it->second);
		}
	}
	live_jobs = LiveJobs();
	if (debug_log) UtilityFunctions::print("TerrainScatter '", get_name(), "': live texture override maps for ", (int64_t)n, " region(s) (", (int64_t)field_regs.size(), " with ground) in ", (Time::get_singleton()->get_ticks_usec() - t0) / 1000.0, " ms.");
	return true;
}

void TerrainScatter::live_rules_push_params(Object *p_terrain) {
	Object *mat = p_terrain ? (Object *)p_terrain->call("get_material") : nullptr;
	if (!mat) return;
	const RID m = mat->call("get_material_rid");
	RenderingServer *rsv = RenderingServer::get_singleton();
	PackedFloat32Array A, B, C, D, E;
	PackedInt32Array seeds;
	A.resize(LIVE_MAX_RULES * 4);
	B.resize(LIVE_MAX_RULES * 4);
	C.resize(LIVE_MAX_RULES * 4);
	D.resize(LIVE_MAX_RULES * 4);
	E.resize(LIVE_MAX_RULES * 4);
	seeds.resize(LIVE_MAX_RULES);
	A.fill(0.f);
	B.fill(0.f);
	C.fill(0.f);
	D.fill(0.f);
	E.fill(0.f);
	seeds.fill(0);
	int n = 0;
	for (int i = 0; i < texture_overrides.size() && n < LIVE_MAX_RULES; i++) {
		sc::TextureRule t;
		if (!scatter_core_rule(Object::cast_to<ScatterTextureOverride>((Object *)texture_overrides[i]), t)) continue;
		int slot = 0;
		const float r = std::min(sc::TEXTURE_RULE_MAX_RADIUS, std::max(1e-3f, t.shape_radius));
		for (int k = 1; k < (int)live.radii.size(); k++)
			if (std::fabs(live.radii[k] - r) < std::fabs(live.radii[slot] - r)) slot = k;
		const float a[4] = { (float)t.texture, t.strength, t.height_min, t.height_max };
		const float b[4] = { t.height_falloff, t.slope_min, t.slope_max, t.slope_falloff };
		const float c[4] = { t.facing_amount, t.facing_direction * (3.14159265f / 180.f), (float)t.ground_shape, t.shape_depth };
		const float d[4] = { (float)t.near_paths, (float)t.path_kind, t.path_distance, t.path_falloff };
		const float e[4] = { t.noise_amount, t.noise_scale, 0.f, (float)slot };
		for (int k = 0; k < 4; k++) {
			A.set(n * 4 + k, a[k]);
			B.set(n * 4 + k, b[k]);
			C.set(n * 4 + k, c[k]);
			D.set(n * 4 + k, d[k]);
			E.set(n * 4 + k, e[k]);
		}
		seeds.set(n, (int32_t)t.seed32());
		n++;
	}
	const AutoShade as = get_autoshade(p_terrain);
	sc::Hasher h; // only when something changed: setting 8 uniforms every frame isn't free either
	h.i(n);
	h.bytes(A.ptr(), A.size() * 4);
	h.bytes(B.ptr(), B.size() * 4);
	h.bytes(C.ptr(), C.size() * 4);
	h.bytes(D.ptr(), D.size() * 4);
	h.bytes(E.ptr(), E.size() * 4);
	h.bytes(seeds.ptr(), seeds.size() * 4);
	h.f(as.slope);
	h.f(as.reduction);
	h.i(as.base);
	h.i(as.over);
	h.word(m.get_id());
	if (h.h == live.params_hash) return;
	live.params_hash = h.h;
	rsv->material_set_param(m, "_sc_rule_count", n);
	rsv->material_set_param(m, "_sc_ra", A);
	rsv->material_set_param(m, "_sc_rb", B);
	rsv->material_set_param(m, "_sc_rc", C);
	rsv->material_set_param(m, "_sc_rd", D);
	rsv->material_set_param(m, "_sc_re", E);
	rsv->material_set_param(m, "_sc_seed", seeds);
	rsv->material_set_param(m, "_sc_auto", Vector4(as.slope, as.reduction, (float)as.base, (float)as.over));
}

bool TerrainScatter::live_rules_install(Object *p_terrain) {
	Object *mat = p_terrain->call("get_material");
	if (!mat) return false;
	const RID shader = mat->call("get_shader_rid");
	if (!shader.is_valid()) return false;
	RenderingServer *rsv = RenderingServer::get_singleton();
	const String code = rsv->shader_get_code(shader);
	const String inj = inject_rules(code);
	if (inj.is_empty()) {
		static bool warned = false;
		if (!warned && !code.is_empty()) { // empty: no renderer (headless), nothing to show anyway
			warned = true;
			UtilityFunctions::push_warning("TerrainScatter: Terrain3D's terrain shader isn't the one the live texture overrides know (no autoshader and control decoding found), so edits show only after Bake texture overrides.");
		}
		return false;
	}
	if (!live_rules_build_maps(p_terrain, true)) return false;
	rsv->shader_set_code(shader, inj);
	live.shader = shader;
	live.injected_code = inj;
	live.installed = true;
	live.rebuild = false;
	live.delay = 0.f;
	live.params_hash = 0;
	live_rules_push_params(p_terrain);
	if (debug_log) UtilityFunctions::print("TerrainScatter '", get_name(), "': texture overrides are shown live (not baked).");
	return true;
}

void TerrainScatter::live_rules_uninstall() {
	RenderingServer *rsv = RenderingServer::get_singleton();
	if (!rsv) return;
	if (live.installed && live.shader.is_valid()) {
		// put Terrain3D's code back unless it has replaced ours itself (then that is its current code)
		const String code = rsv->shader_get_code(live.shader);
		if (code == live.injected_code) {
			String orig = code;
			const int top = orig.find(GLSL_TOP);
			if (top >= 0) orig = orig.substr(0, top) + orig.substr(top + String(GLSL_TOP).length() + 1);
			const int app = orig.find(GLSL_APPLY);
			if (app >= 0) orig = orig.substr(0, app) + orig.substr(app + String(GLSL_APPLY).length());
			rsv->shader_set_code(live.shader, orig);
		}
	}
	Object *t = get_terrain();
	Object *mat = t ? (Object *)t->call("get_material") : nullptr;
	if (mat) {
		const RID m = mat->call("get_material_rid");
		for (const char *p : { "_sc_rule_mask", "_sc_rule_fields", "_sc_rule_shapes" }) rsv->material_set_param(m, p, Variant());
	}
	for (RID *r : { &live.mask_tex, &live.fields_tex, &live.shapes_tex })
		if (r->is_valid()) {
			rsv->free_rid(*r);
			*r = RID();
		}
	const bool was = live.installed;
	live.installed = false;
	live.shader = RID();
	live.injected_code = String();
	live.layers.clear();
	live.heights.clear();
	live.paths.reset();
	live.protect.clear();
	live.fields_key = 0;
	live.ground_dirty.clear();
	live.mask_dirty.clear();
	if (was && debug_log) UtilityFunctions::print("TerrainScatter '", get_name(), "': texture overrides baked; the live view is off.");
}

void TerrainScatter::live_rules_process(double p_delta) {
	if (!is_inside_tree()) return;
	if (live.bake_running && rule_dirty.empty() && dirty.empty() && pending_set.empty() && !is_busy()) {
		live.bake_running = false; // written
		refresh_warnings();
	}
	Object *terrain = get_terrain();
	const bool want = live.unbaked && terrain_changes && terrain && !is_read_only();
	if (!want) {
		if (live.installed && !live.bake_running) live_rules_uninstall();
		return;
	}
	live.poll -= (float)p_delta;
	if (!live.installed) {
		if (live.poll > 0.f) return;
		live.poll = 2.f; // no terrain, regions or known shader yet: try again later
		live_rules_install(terrain);
		return;
	}
	if (live.poll <= 0.f) {
		live.poll = 0.1f;
		Object *mat = terrain->call("get_material");
		const RID shader = mat ? (RID)mat->call("get_shader_rid") : RID();
		RenderingServer *rsv = RenderingServer::get_singleton();
		if (shader != live.shader || rsv->shader_get_code(shader) != live.injected_code) { // Terrain3D made its shader again
			const String inj = shader.is_valid() ? inject_rules(rsv->shader_get_code(shader)) : String();
			if (inj.is_empty()) {
				live.installed = false;
				live_rules_uninstall();
				return;
			}
			rsv->shader_set_code(shader, inj);
			live.shader = shader;
			live.injected_code = inj;
			live.params_hash = 0;
		}
		// regions added or removed, or the radii / paths the rules look at changed: everything again
		Object *data = get_data(terrain);
		const Array locs = data ? (Array)data->call("get_region_locations") : Array();
		bool same = (int)live.layers.size() == locs.size();
		for (int i = 0; same && i < locs.size(); i++) same = live.layers[i] == (Vector2i)locs[i];
		std::vector<float> radii;
		bool paths_used = false;
		const float vs = (float)(double)terrain->call("get_vertex_spacing");
		for (int i = 0; i < texture_overrides.size(); i++) {
			sc::TextureRule t;
			if (!scatter_core_rule(Object::cast_to<ScatterTextureOverride>((Object *)texture_overrides[i]), t)) continue;
			paths_used = paths_used || t.near_paths != 0;
			const float r = std::min(sc::TEXTURE_RULE_MAX_RADIUS, std::max(vs, t.shape_radius));
			if (t.ground_shape != 0 && radii.size() < 4 && std::find(radii.begin(), radii.end(), r) == radii.end()) radii.push_back(r);
		}
		std::sort(radii.begin(), radii.end());
		sc::Hasher key;
		for (float r : radii) key.f(r);
		key.i(paths_used ? 1 : 0);
		if (!same || key.h != live.fields_key) {
			if (live.delay <= 0.f) live.delay = 0.3f; // a radius slider being dragged: once it pauses
			live.rebuild = true;
		}
	}
	if (live.delay > 0.f) {
		live.delay -= (float)p_delta;
		if (live.delay <= 0.f) {
			live_rules_build_maps(terrain, live.rebuild);
			live.rebuild = false;
			live.params_hash = 0; // the shape slots may have moved
		}
	} else if (!live.mask_dirty.empty() || !live.ground_dirty.empty()) {
		live.delay = 0.25f;
	}
	live_rules_push_params(terrain);
}
