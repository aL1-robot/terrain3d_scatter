// Texture rules: Terrain3D's autoshader with any number of textures. Engine-free, unit-tested in tests/core_test.cpp.
//
// Terrain3D's autoshader picks between two textures per pixel, every frame, from slope and height. Texture rules are a
// stack of rules (texture + where it goes: height, slope, facing, hollows / ridges, near roads and rivers, noise),
// worked out once per terrain vertex at scatter time and written into the control map like hand painting. The shader
// then only draws stored textures: no runtime cost, any number of rules.
//
// Stacking: the stack starts from what the autoshader shows (its base / overlay textures, mixed by slope and height), and
// each rule covers what is below it by its weight (0..1), like layers in an image editor. A control word holds two
// textures, so each vertex keeps the two strongest: the strongest as base, the next as overlay, blended by their ratio.
// Terrain3D's blending between neighbouring vertices takes care of the rest.
//
// How others do it: rule stacks baked into splat maps (Far Cry 5, GDC 2018 "Terrain Rendering in Far Cry 5"; Ghost Recon
// Wildlands, GDC 2017), or evaluated per pixel at runtime (Unity MicroSplat's procedural texturing). Baking costs nothing
// at runtime and can be painted over by hand.
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <memory>
#include <vector>

#include "path_field.h"
#include "scatter_core.h"
#include "terrain_paint.h"

namespace sc {

struct TextureRule {
	int texture = 0; // Terrain3D texture id, 0..31
	float strength = 1.f; // 0..1
	// height range (m) with a soft edge outside it
	float height_min = -100000.f, height_max = 100000.f, height_falloff = 5.f;
	// slope range (degrees) with a soft edge outside it
	float slope_min = 0.f, slope_max = 90.f, slope_falloff = 5.f;
	// facing: slopes that face facing_direction (degrees, 0 = north (-Z), 90 = east (+X)) keep the rule; 0 = no preference,
	// 1 = only those. Flat ground faces every way, so it always keeps it.
	float facing_amount = 0.f, facing_direction = 0.f;
	// ground shape: 0 Any, 1 Hollows, 2 Ridges. Full strength where the ground lies shape_depth metres below (hollows) or
	// above (ridges) the average height within shape_radius metres.
	int ground_shape = 0;
	float shape_depth = 0.5f, shape_radius = 8.f;
	// paths: 0 Anywhere, 1 Near paths, 2 Away from paths. Distance from the path's edge (m); path_kind 0 roads and
	// rivers, 1 roads only, 2 rivers only.
	int near_paths = 0;
	int path_kind = 0;
	float path_distance = 3.f, path_falloff = 2.f;
	// noise: breaks up the edges and makes patches (0 = smooth). noise_scale: size of the patches (m).
	float noise_amount = 0.f, noise_scale = 20.f;
	uint64_t seed = 0;
	int group = -1; // the mask group of layers' rule masks that name this rule (-1 = no mask names it)
	// the noise's 32-bit seed (the live preview's shader works it out the same way)
	uint32_t seed32() const { return (uint32_t)(seed ^ (seed >> 32)) ^ 0x7E57u; }
};

// The rules' noise. 32-bit integer hashing only, so the terrain shader of the live preview (texture_rules_glsl in
// scatter_live_rules.cpp) gives the same pattern as the bake. "lowbias32" by Chris Wellons (hash-prospector).
inline uint32_t rule_hash32(uint32_t x) {
	x ^= x >> 16;
	x *= 0x7feb352du;
	x ^= x >> 15;
	x *= 0x846ca68bu;
	x ^= x >> 16;
	return x;
}
inline float rule_value_noise(uint32_t seed, float x, float y) {
	const float x0 = std::floor(x), y0 = std::floor(y);
	const int ix = (int)x0, iy = (int)y0;
	const float fx = x - x0, fy = y - y0;
	const float sx = fx * fx * (3.f - 2.f * fx), sy = fy * fy * (3.f - 2.f * fy);
	auto v = [&](int a, int b) { return (float)(rule_hash32(seed ^ rule_hash32((uint32_t)a ^ rule_hash32((uint32_t)b))) >> 8) * (1.f / 16777216.f); };
	const float a = v(ix, iy), b = v(ix + 1, iy), c = v(ix, iy + 1), d = v(ix + 1, iy + 1);
	const float ab = a + (b - a) * sx, cd = c + (d - c) * sx;
	return ab + (cd - ab) * sy;
}
inline float rule_fbm(uint32_t seed, float x, float y) { // 3 octaves
	float sum = 0.f, amp = 0.5f, norm = 0.f;
	for (uint32_t i = 0; i < 3; i++) {
		sum += amp * rule_value_noise(seed + i * 101u, x, y);
		norm += amp;
		x *= 2.f;
		y *= 2.f;
		amp *= 0.5f;
	}
	return sum / norm;
}

constexpr float TEXTURE_RULE_MAX_RADIUS = 32.f; // m: hollows / ridges look no further (a cell is redone with its neighbours)
constexpr float TEXTURE_RULE_SLOPE_RADIUS = 2.f; // m: slope and facing are measured across this distance each way

struct TextureRuleSet {
	std::vector<TextureRule> rules;
	// the autoshader the stack starts from (Terrain3D's material, auto_shader.glsl)
	float auto_slope = 1.f, auto_reduction = 0.1f;
	int auto_base = 0, auto_over = 1;
	int groups = 0; // mask groups (TextureRule::group): texture_rules_region also writes where each group shows
	static constexpr int MAX_MASK_RULES = 64; // rules beyond this many don't count for masks

	bool empty() const { return rules.empty(); }
	bool uses_shape() const {
		for (const TextureRule &r : rules)
			if (r.ground_shape != 0) return true;
		return false;
	}
	bool uses_paths() const {
		for (const TextureRule &r : rules)
			if (r.near_paths != 0) return true;
		return false;
	}
	float shape_reach() const {
		float m = 0.f;
		for (const TextureRule &r : rules)
			if (r.ground_shape != 0) m = std::max(m, std::min(TEXTURE_RULE_MAX_RADIUS, r.shape_radius));
		return m;
	}
	uint64_t hash() const {
		Hasher h;
		h.f(auto_slope);
		h.f(auto_reduction);
		h.i(auto_base);
		h.i(auto_over);
		h.word(rules.size());
		for (const TextureRule &r : rules) {
			h.i(r.texture);
			h.f(r.strength);
			h.f(r.height_min); h.f(r.height_max); h.f(r.height_falloff);
			h.f(r.slope_min); h.f(r.slope_max); h.f(r.slope_falloff);
			h.f(r.facing_amount); h.f(r.facing_direction);
			h.i(r.ground_shape); h.f(r.shape_depth); h.f(r.shape_radius);
			h.i(r.near_paths); h.i(r.path_kind); h.f(r.path_distance); h.f(r.path_falloff);
			h.f(r.noise_amount); h.f(r.noise_scale);
			h.word(r.seed);
			h.i(r.group);
		}
		h.i(groups);
		return h.h;
	}
};

// 1 inside [p_lo, p_hi], fading to 0 over p_falloff outside it.
inline float rule_range(float p_v, float p_lo, float p_hi, float p_falloff) {
	if (p_falloff <= 0.f) return (p_v >= p_lo && p_v <= p_hi) ? 1.f : 0.f;
	return smoothstep(p_lo - p_falloff, p_lo, p_v) * (1.f - smoothstep(p_hi, p_hi + p_falloff, p_v));
}

// Everything a rule looks at, for one vertex.
struct RuleInput {
	float x = 0.f, z = 0.f, h = 0.f;
	float ny = 1.f; // up component of the normal
	float gx = 0.f, gz = 0.f; // height gradient (dh/dx, dh/dz)
	float shape = 0.f; // average height around (shape_radius) minus h: > 0 in hollows (only when a rule needs it)
	float road = 1e30f, river = 1e30f; // m from the nearest road / river edge (only when a rule needs it)
};

inline float texture_rule_weight(const TextureRule &r, const RuleInput &in) {
	float w = std::min(1.f, std::max(0.f, r.strength));
	if (w <= 0.f) return 0.f;
	w *= rule_range(in.h, r.height_min, r.height_max, r.height_falloff);
	if (w <= 0.f) return 0.f;
	const float slope = std::acos(std::min(1.f, std::max(-1.f, in.ny))) * (180.f / 3.14159265f);
	w *= rule_range(slope, r.slope_min, r.slope_max, r.slope_falloff);
	if (w <= 0.f) return 0.f;
	if (r.facing_amount > 0.f) {
		// downhill direction (-gradient) against the wanted direction; flat ground counts as facing every way
		const float g = std::sqrt(in.gx * in.gx + in.gz * in.gz);
		if (g > 1e-6f) {
			const float a = r.facing_direction * (3.14159265f / 180.f);
			const float dx = std::sin(a), dz = -std::cos(a); // 0 = north = -Z
			const float f = 0.5f + 0.5f * (-(in.gx * dx + in.gz * dz) / g);
			const float t = smoothstep(2.f, 15.f, slope);
			w *= 1.f - std::min(1.f, r.facing_amount) * t * (1.f - f);
		}
	}
	if (r.ground_shape != 0) {
		const float c = r.ground_shape == 1 ? in.shape : -in.shape;
		w *= smoothstep(0.f, std::max(0.01f, r.shape_depth), c);
		if (w <= 0.f) return 0.f;
	}
	if (r.near_paths != 0) {
		const float d = r.path_kind == 1 ? in.road : r.path_kind == 2 ? in.river : std::min(in.road, in.river);
		const float near = 1.f - smoothstep(r.path_distance, r.path_distance + std::max(0.f, r.path_falloff), std::max(0.f, d));
		w *= r.near_paths == 1 ? near : 1.f - near;
	}
	if (r.noise_amount > 0.f && w > 0.f) {
		// only where the conditions give the rule some weight (inside its ranges and their soft edges): noise shapes the
		// rule, it never puts it where its conditions don't hold. fbm is about 0.5 +- 0.14: stretched to about -1..1, so
		// noise_amount 1 takes a full-strength rule off about a third of its area and fills its soft edges elsewhere.
		const float s = std::max(0.05f, r.noise_scale);
		const float n = std::min(1.f, std::max(-1.f, (rule_fbm(r.seed32(), in.x / s, in.z / s) - 0.5f) / 0.3f));
		w = std::min(1.f, std::max(0.f, w + 2.f * std::min(1.f, r.noise_amount) * n));
	}
	return w;
}

// The encoded rule result (ctl::rule_encode) for one vertex. p_shape_of(rule): the ground shape that rule sees (rules
// may look at different radii).
// r_groups (may be null; p_set.groups entries): how much each mask group's rules show here, 0..1. A rule shows by its
// weight, less what the rules after it cover (each covers what is below it by its own weight).
template <typename ShapeFn>
inline uint16_t texture_rules_stack(const TextureRuleSet &p_set, RuleInput in, ShapeFn p_shape_of, float *r_groups = nullptr) {
	float rw[TextureRuleSet::MAX_MASK_RULES];
	const int nmask = r_groups ? std::min((int)p_set.rules.size(), TextureRuleSet::MAX_MASK_RULES) : 0;
	float wt[32] = {};
	{ // the autoshader underneath (Terrain3D's auto_shader.glsl): overlay on flat, low ground, base on slopes
		const float b = std::min(1.f, std::max(0.f, p_set.auto_slope * 2.f * (in.ny - 1.f) + 1.f - p_set.auto_reduction * 0.01f * in.h));
		wt[p_set.auto_base & 31] += 1.f - b;
		wt[p_set.auto_over & 31] += b;
	}
	for (size_t ri = 0; ri < p_set.rules.size(); ri++) {
		const TextureRule &r = p_set.rules[ri];
		if (r.ground_shape != 0) in.shape = p_shape_of(r);
		const float w = texture_rule_weight(r, in);
		if ((int)ri < nmask) rw[ri] = std::max(0.f, w);
		if (w <= 0.f) continue;
		for (float &v : wt) v *= 1.f - w;
		wt[r.texture & 31] += w;
	}
	if (r_groups) {
		for (int g = 0; g < p_set.groups; g++) r_groups[g] = 0.f;
		float cover = 1.f; // what the rules after this one leave showing
		for (int ri = nmask - 1; ri >= 0; ri--) {
			const int g = p_set.rules[ri].group;
			if (g >= 0 && g < p_set.groups) r_groups[g] += rw[ri] * cover;
			cover *= 1.f - rw[ri];
		}
	}
	int t1 = 0, t2 = -1;
	for (int t = 1; t < 32; t++)
		if (wt[t] > wt[t1]) t1 = t;
	for (int t = 0; t < 32; t++)
		if (t != t1 && wt[t] > 0.f && (t2 < 0 || wt[t] > wt[t2])) t2 = t;
	if (t2 < 0) return ctl::rule_encode(t1, t1, 0.f);
	return ctl::rule_encode(t1, t2, wt[t2] / (wt[t1] + wt[t2]));
}

inline uint16_t texture_rules_eval(const TextureRuleSet &p_set, const RuleInput &in) {
	return texture_rules_stack(p_set, in, [&](const TextureRule &) { return in.shape; });
}

// Distance from (x, z) to the nearest road and river edge (metres, 0 inside), looking up to p_max away.
inline void path_edge_distances(const PathField &p_paths, float x, float z, float p_max, float &r_road, float &r_river) {
	r_road = r_river = 1e30f;
	const int r = (int)std::ceil(std::max(0.f, p_max) / p_paths.bucket);
	const int bx = (int)std::floor(x / p_paths.bucket), bz = (int)std::floor(z / p_paths.bucket);
	for (int dz = -r; dz <= r; dz++)
		for (int dx = -r; dx <= r; dx++) {
			auto it = p_paths.grid.find(PathField::key(bx + dx, bz + dz));
			if (it == p_paths.grid.end()) continue;
			for (const auto &ps : it->second) {
				const PathDef &P = p_paths.paths[ps.first];
				const PathSample &a = P.s[ps.second], &b = P.s[ps.second + 1];
				const float vx = b.x - a.x, vz = b.z - a.z;
				const float len2 = vx * vx + vz * vz;
				float u = len2 > 1e-12f ? ((x - a.x) * vx + (z - a.z) * vz) / len2 : 0.f;
				u = std::min(1.f, std::max(0.f, u));
				const float px = a.x + vx * u - x, pz = a.z + vz * u - z;
				const float d = std::max(0.f, std::sqrt(px * px + pz * pz) - (a.hw + (b.hw - a.hw) * u));
				float &best = P.river ? r_river : r_road;
				best = std::min(best, d);
			}
		}
}

// The ground of one region as the rules see it: heights with a border, slopes across 2 m, average heights (hollows and
// ridges). Shared by the bake (texture_rules_region) and the live preview's maps (rule_fields_region).
struct RuleGround {
	int rs = 0, pad = 0, W = 0, GR = 1, vx0 = 0, vz0 = 0;
	float vs = 1.f, gnorm = 1.f;
	std::vector<float> hh;
	std::vector<double> sum;
	std::vector<int32_t> cnt;
	std::vector<float> colsum, rowsum;

	// p_reach: the largest shape radius used (m); p_shape: build the summed-area tables
	void build(const TerrainView &t, int rx, int rz, float p_reach, bool p_shape) {
		rs = t.region_size;
		vs = t.vertex_spacing;
		vx0 = rx * rs;
		vz0 = rz * rs;
		TerrainView::Cursor cur;
		// slope and facing come from height differences across a 2 m box (gradient over 5 x 5 vertices at 1 m spacing),
		// not from the immediate neighbours: on rough rock the 1 m slope jumps several degrees from vertex to vertex,
		// which switched slope rules on and off in hard-edged specks. Terrain tools smooth their slope masks the same way.
		GR = std::max(1, (int)std::lround(TEXTURE_RULE_SLOPE_RADIUS / std::max(0.01f, vs)));
		pad = std::max(GR + 1, 1 + (int)std::ceil(p_reach / std::max(0.01f, vs)));
		W = rs + 2 * pad;
		hh.assign((size_t)W * W, 0.f);
		for (int j = 0; j < W; j++)
			for (int i = 0; i < W; i++) {
				float h;
				hh[(size_t)j * W + i] = t.vertex_height(vx0 + i - pad, vz0 + j - pad, h, cur) ? h : NAN;
			}
		// summed-area tables of the valid heights and their count: the average height within any radius in O(1)
		sum.clear();
		cnt.clear();
		if (p_shape) {
			sum.assign((size_t)(W + 1) * (W + 1), 0.0);
			cnt.assign((size_t)(W + 1) * (W + 1), 0);
			for (int j = 0; j < W; j++)
				for (int i = 0; i < W; i++) {
					const float v = hh[(size_t)j * W + i];
					const size_t k = (size_t)(j + 1) * (W + 1) + (i + 1);
					sum[k] = (std::isnan(v) ? 0.0 : v) + sum[k - 1] + sum[k - (W + 1)] - sum[k - (W + 1) - 1];
					cnt[k] = (std::isnan(v) ? 0 : 1) + cnt[k - 1] + cnt[k - (W + 1)] - cnt[k - (W + 1) - 1];
				}
		}
		// box sums across the gradient direction: colsum(i, j) = heights (i, j-GR..j+GR), rowsum(i, j) = (i-GR..i+GR, j);
		// a box with a missing height is marked NaN and that vertex falls back to the 1 m difference
		colsum.assign((size_t)W * W, NAN);
		rowsum.assign((size_t)W * W, NAN);
		for (int j = GR; j < W - GR; j++)
			for (int i = GR; i < W - GR; i++) {
				float c = 0.f, r = 0.f;
				for (int k = -GR; k <= GR; k++) {
					c += hh[(size_t)(j + k) * W + i];
					r += hh[(size_t)j * W + i + k];
				}
				colsum[(size_t)j * W + i] = c;
				rowsum[(size_t)j * W + i] = r;
			}
		gnorm = 1.f / ((2 * GR + 1) * 2.f * GR * vs);
	}
	// region vertex (i, j), may be in the border
	float H(int i, int j) const { return hh[(size_t)(j + pad) * W + (i + pad)]; }
	// height gradient (dh/dx, dh/dz) at region vertex (i, j) whose height is h
	void gradient(int i, int j, float h, float &r_gx, float &r_gz) const {
		const size_t pi = (size_t)(j + pad) * W + (i + pad);
		const float gx = (colsum[pi + GR] - colsum[pi - GR]) * gnorm;
		const float gz = (rowsum[pi + (size_t)GR * W] - rowsum[pi - (size_t)GR * W]) * gnorm;
		if (!std::isnan(gx) && !std::isnan(gz)) {
			r_gx = gx;
			r_gz = gz;
			return;
		}
		auto nb = [&](int a, int b) { // next to a hole or the terrain's edge
			const float v = H(a, b);
			return std::isnan(v) ? h : v;
		};
		r_gx = (nb(i + 1, j) - nb(i - 1, j)) / (2.f * vs);
		r_gz = (nb(i, j + 1) - nb(i, j - 1)) / (2.f * vs);
	}
	// the average height within p_radius of region vertex (i, j) minus h (> 0 in hollows); needs build(.., true)
	float shape(int i, int j, float h, float p_radius) const {
		if (sum.empty()) return 0.f;
		const float radius = std::min(TEXTURE_RULE_MAX_RADIUS, std::max(vs, p_radius));
		const int R = std::max(1, std::min(pad - 1, (int)std::lround(radius / vs)));
		const int a0 = i + pad - R, a1 = i + pad + R + 1, b0 = j + pad - R, b1 = j + pad + R + 1; // half open, padded
		auto S = [&](int a, int b) { return sum[(size_t)b * (W + 1) + a]; };
		auto C = [&](int a, int b) { return cnt[(size_t)b * (W + 1) + a]; };
		const int n = C(a1, b1) - C(a0, b1) - C(a1, b0) + C(a0, b0);
		return n > 0 ? (float)((S(a1, b1) - S(a0, b1) - S(a1, b0) + S(a0, b0)) / n) - h : 0.f;
	}
};

// The paths near region (rx, rz) of size rs (p_paths if any of its buckets come within p_max of it, else null).
inline const PathField *paths_near_region(const PathField *p_paths, int vx0, int vz0, int rs, float vs, float p_max) {
	if (!p_paths || p_paths->empty()) return nullptr;
	const float x0 = vx0 * vs - p_max - p_paths->bucket, z0 = vz0 * vs - p_max - p_paths->bucket;
	const float x1 = (vx0 + rs) * vs + p_max + p_paths->bucket, z1 = (vz0 + rs) * vs + p_max + p_paths->bucket;
	for (const auto &kv : p_paths->grid) {
		const int bx = (int32_t)(kv.first >> 32), bz = (int32_t)(uint32_t)kv.first;
		if ((bx + 1) * p_paths->bucket >= x0 && bx * p_paths->bucket <= x1 && (bz + 1) * p_paths->bucket >= z0 && bz * p_paths->bucket <= z1) return p_paths;
	}
	return nullptr;
}

// Rule results for every vertex of region (rx, rz): p_out gets region_size^2 encoded words, ctl::RULE_NONE where the
// terrain has no ground (no height, hole) or a protect area keeps the ground as it is. p_paths may be null.
// p_mask (may be null): region_size^2 * p_set.groups bytes, where each mask group shows (0..255, interleaved per vertex);
// 0 where p_out gets RULE_NONE.
inline void texture_rules_region(const TerrainView &t, int rx, int rz, const TextureRuleSet &p_set, const PathField *p_paths,
		const std::vector<std::shared_ptr<const Mask>> &p_protect, uint16_t *p_out, uint8_t *p_mask = nullptr) {
	const int rs = t.region_size;
	const float vs = t.vertex_spacing;
	const size_t np = (size_t)rs * rs;
	std::fill(p_out, p_out + np, ctl::RULE_NONE);
	const int G = p_mask ? p_set.groups : 0;
	if (G > 0) std::fill(p_mask, p_mask + np * G, (uint8_t)0);
	if (p_set.empty()) return;
	RuleGround g;
	g.build(t, rx, rz, p_set.shape_reach(), p_set.uses_shape());
	const int vx0 = g.vx0, vz0 = g.vz0;
	// paths: only when one is near this region at all
	float path_max = 0.f;
	for (const TextureRule &r : p_set.rules)
		if (r.near_paths != 0) path_max = std::max(path_max, r.path_distance + std::max(0.f, r.path_falloff));
	const PathField *paths = p_set.uses_paths() ? paths_near_region(p_paths, vx0, vz0, rs, vs, path_max) : nullptr;
	std::vector<std::shared_ptr<const Mask>> protect;
	for (const auto &m : p_protect)
		if (m && m->intersects(vx0 * vs, vz0 * vs, (vx0 + rs) * vs, (vz0 + rs) * vs)) protect.push_back(m);

	for (int j = 0; j < rs; j++)
		for (int i = 0; i < rs; i++) {
			const float h = g.H(i, j);
			if (std::isnan(h)) continue;
			RuleInput in;
			in.x = (vx0 + i) * vs;
			in.z = (vz0 + j) * vs;
			if (!protect.empty()) {
				float p = 0.f;
				for (const auto &m : protect) p = std::max(p, m->sample(in.x, in.z));
				if (p >= 0.5f) continue;
			}
			in.h = h;
			g.gradient(i, j, h, in.gx, in.gz);
			in.ny = 1.f / std::sqrt(1.f + in.gx * in.gx + in.gz * in.gz);
			if (paths) path_edge_distances(*paths, in.x, in.z, path_max, in.road, in.river);
			float last_radius = -1.f, last_shape = 0.f;
			auto shape_of = [&](const TextureRule &r) {
				if (r.shape_radius == last_radius) return last_shape;
				last_radius = r.shape_radius;
				last_shape = g.shape(i, j, h, r.shape_radius);
				return last_shape;
			};
			if (G > 0) {
				float gw[64];
				float *gp = G <= 64 ? gw : nullptr;
				std::vector<float> big;
				if (!gp) {
					big.resize(G);
					gp = big.data();
				}
				p_out[(size_t)j * rs + i] = texture_rules_stack(p_set, in, shape_of, gp);
				uint8_t *m = p_mask + ((size_t)j * rs + i) * G;
				for (int k = 0; k < G; k++) m[k] = (uint8_t)std::lround(std::min(1.f, std::max(0.f, gp[k])) * 255.f);
			} else {
				p_out[(size_t)j * rs + i] = texture_rules_stack(p_set, in, shape_of);
			}
		}
}

// ---------------------------------------------------------------- live preview (scatter_live_rules.cpp)
// While texture rules are edited they are not baked: the terrain shader works them out per pixel (like Terrain3D's
// autoshader), from small maps of what a shader can't work out quickly. Per region, at half resolution (texel (i, j) =
// vertex (2i + 1, 2j + 1), which is where a linear-filtered texture has that texel's centre), 4 bytes per texel:
//   fields: slope gradient x, gradient z, distance to the nearest road edge, to the nearest river edge
//   shapes: the ground shape (average height minus height) at up to 4 radii
// The encodings are mirrored in the shader (texture_rules_glsl): keep them in step.
namespace live {
constexpr float GRAD_MAX = 8.f; // about 83 deg
constexpr float DIST_MAX = 128.f; // m; further counts as far away
constexpr float SHAPE_MAX = 16.f; // m
inline uint8_t enc_signed(float v, float p_max) {
	const float t = std::sqrt(std::min(1.f, std::fabs(v) / p_max));
	return (uint8_t)(128 + (int)std::lround((v < 0.f ? -t : t) * 127.f));
}
inline float dec_signed(uint8_t b, float p_max) {
	const float t = ((float)b - 128.f) / 127.f;
	return (t < 0.f ? -t * t : t * t) * p_max;
}
inline uint8_t enc_dist(float d) { return (uint8_t)std::lround(std::sqrt(std::min(1.f, std::max(0.f, d) / DIST_MAX)) * 255.f); }
inline float dec_dist(uint8_t b) { return b >= 255 ? 1e30f : ((float)b / 255.f) * ((float)b / 255.f) * DIST_MAX; }
} // namespace live

// The live maps of region (rx, rz): p_fields (and p_shapes when p_radii isn't empty, up to 4) get (rs / 2)^2 * 4 bytes.
inline void rule_fields_region(const TerrainView &t, int rx, int rz, const std::vector<float> &p_radii, const PathField *p_paths, float p_path_max,
		uint8_t *p_fields, uint8_t *p_shapes) {
	const int rs = t.region_size, hs = rs / 2;
	const float vs = t.vertex_spacing;
	float reach = 0.f;
	for (float r : p_radii) reach = std::max(reach, std::min(TEXTURE_RULE_MAX_RADIUS, r));
	RuleGround g;
	g.build(t, rx, rz, reach, !p_radii.empty() && p_shapes);
	const PathField *paths = paths_near_region(p_paths, g.vx0, g.vz0, rs, vs, p_path_max);
	for (int j = 0; j < hs; j++)
		for (int i = 0; i < hs; i++) {
			const int vi = std::min(rs - 1, 2 * i + 1), vj = std::min(rs - 1, 2 * j + 1);
			uint8_t *f = p_fields + ((size_t)j * hs + i) * 4;
			float h = g.H(vi, vj);
			if (std::isnan(h)) h = 0.f;
			float gx, gz;
			g.gradient(vi, vj, h, gx, gz);
			f[0] = live::enc_signed(gx, live::GRAD_MAX);
			f[1] = live::enc_signed(gz, live::GRAD_MAX);
			float road = 1e30f, river = 1e30f;
			if (paths) path_edge_distances(*paths, (g.vx0 + vi) * vs, (g.vz0 + vj) * vs, p_path_max, road, river);
			f[2] = road > live::DIST_MAX ? 255 : live::enc_dist(road);
			f[3] = river > live::DIST_MAX ? 255 : live::enc_dist(river);
			if (p_shapes) {
				uint8_t *s = p_shapes + ((size_t)j * hs + i) * 4;
				for (int k = 0; k < 4; k++) s[k] = k < (int)p_radii.size() ? live::enc_signed(g.shape(vi, vj, h, p_radii[k]), live::SHAPE_MAX) : 128;
			}
		}
}

// Where the live preview draws the rules, per vertex of a region (255 = here, 0 = not): pixels the autoshader draws
// (outside protect areas, with ground, not holes) and pixels the last bake wrote and nobody painted over since.
// p_rules: the rule words of the last bake per vertex (RULE_NONE = none), may be null. p_protect(x, z): 0..1.
template <typename ProtectFn>
inline void rule_live_mask(const uint32_t *p_control, const uint16_t *p_rules, const float *p_height, int rs, int vx0, int vz0, float vs, ProtectFn p_protect,
		uint8_t *p_out) {
	for (int j = 0; j < rs; j++)
		for (int i = 0; i < rs; i++) {
			const size_t k = (size_t)j * rs + i;
			const uint32_t c = p_control[k];
			uint8_t on = 0;
			if (!std::isnan(p_height[k]) && !(c & 4u)) {
				if (p_rules && p_rules[k] != ctl::RULE_NONE && !ctl::is_auto(c) && ctl::rule_holds(c, p_rules[k])) on = 255;
				else if (ctl::is_auto(c) && p_protect((vx0 + i) * vs, (vz0 + j) * vs) < 0.5f) on = 255;
			}
			p_out[k] = on;
		}
}

} // namespace sc
