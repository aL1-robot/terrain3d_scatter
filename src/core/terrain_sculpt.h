// E1: non-destructive sculpting. Engine-free, unit-tested in tests/core_test.cpp.
//
// A TerrainArea in Sculpt mode stores brush STROKES (tool, settings, stamp positions), never the heights they produced.
// They are replayed on the terrain the area starts from, so a Height, Smooth or Slope stroke stays right when whatever
// is under it changes. The result is written as a delta (DeltaStore) and, for the paint tools, as control / colour words.
#pragma once

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <functional>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "terrain_paint.h"
#include "texture_rules.h"

namespace sc {

// A brush image: one float per pixel, 0..1.
struct Brush {
	int w = 0, h = 0;
	std::vector<float> a;
	// p_u, p_v over the brush, 0..1. Outside = 0.
	float sample(float p_u, float p_v) const {
		if (w <= 0 || h <= 0 || !(p_u >= 0.f && p_u <= 1.f && p_v >= 0.f && p_v <= 1.f)) return 0.f;
		const float x = std::min(std::max(p_u * w - 0.5f, 0.f), (float)(w - 1)), y = std::min(std::max(p_v * h - 0.5f, 0.f), (float)(h - 1));
		const int x0 = (int)x, y0 = (int)y, x1 = std::min(x0 + 1, w - 1), y1 = std::min(y0 + 1, h - 1);
		const float fx = x - x0, fy = y - y0;
		const float t = a[(size_t)y0 * w + x0] * (1.f - fx) + a[(size_t)y0 * w + x1] * fx;
		const float b = a[(size_t)y1 * w + x0] * (1.f - fx) + a[(size_t)y1 * w + x1] * fx;
		return t * (1.f - fy) + b * fy;
	}
	// Used when no brush image can be loaded: a soft round brush.
	static std::shared_ptr<Brush> round(int p_size = 64) {
		auto b = std::make_shared<Brush>();
		b->w = b->h = p_size;
		b->a.resize((size_t)p_size * p_size);
		for (int j = 0; j < p_size; j++)
			for (int i = 0; i < p_size; i++) {
				const float x = (i + 0.5f) / p_size * 2.f - 1.f, y = (j + 0.5f) / p_size * 2.f - 1.f;
				const float d = std::min(1.f, std::sqrt(x * x + y * y));
				b->a[(size_t)j * p_size + i] = (1.f - d * d) * (1.f - d * d);
			}
		return b;
	}
};

enum SculptTool {
	SCULPT_RAISE = 0,
	SCULPT_LOWER = 1,
	SCULPT_SMOOTH = 2,
	SCULPT_HEIGHT = 3,
	SCULPT_SLOPE = 4,
	SCULPT_PAINT = 5, // base texture
	SCULPT_SPRAY = 6, // overlay texture
	SCULPT_AUTOSHADER = 7,
	SCULPT_COLOR = 8,
	SCULPT_WETNESS = 9,
	SCULPT_HOLES = 10,
	SCULPT_NAVIGATION = 11,
	SCULPT_TOOL_COUNT = 12,
	SCULPT_RASTER = 100, // collapsed strokes: stored height changes
};
inline bool sculpt_is_height(int t) { return t <= SCULPT_SLOPE || t == SCULPT_RASTER; }
inline bool sculpt_is_color(int t) { return t == SCULPT_COLOR || t == SCULPT_WETNESS; }
inline bool sculpt_is_control(int t) { return !sculpt_is_height(t) && !sculpt_is_color(t); }

// Positions and size are in the area's local space (X/Z), heights are world heights.
struct SculptStamp {
	float x = 0.f, z = 0.f, rot = 0.f;
};
struct SculptStroke {
	int tool = SCULPT_RAISE;
	bool subtract = false; // paint tools: take it off instead (autoshader off, hole closed, colour back to white ...)
	float size = 20.f, strength = 0.33f, gamma = 1.f;
	float height = 0.f; // SCULPT_HEIGHT
	float ax = 0.f, az = 0.f, ah = 0.f, bx = 0.f, bz = 0.f, bh = 0.f; // SCULPT_SLOPE
	int texture = 0;
	float color[3] = { 1.f, 1.f, 1.f };
	float wetness = 0.f; // -1..1, + = wetter
	std::string brush;
	std::vector<SculptStamp> stamps;
	// SCULPT_RASTER: grid of height changes in local space
	float rx = 0.f, rz = 0.f, rstep = 1.f;
	int rw = 0, rh = 0;
	std::vector<float> raster;
	int layer = 0; // the paint layer (ScatterPaintLayer.layer_id) it was painted into

	// "SCS1" for layer 0, so strokes from before paint layers keep their bytes (and their cache hashes); "SCS2" adds the
	// layer at the end.
	std::string serialize() const {
		std::string s(layer == 0 ? "SCS1" : "SCS2", 4);
		auto put = [&](const void *p, size_t n) { s.append(reinterpret_cast<const char *>(p), n); };
		auto i32 = [&](int32_t v) { put(&v, 4); };
		auto f32 = [&](float v) { put(&v, 4); };
		i32(tool);
		i32(subtract ? 1 : 0);
		for (float v : { size, strength, gamma, height, ax, az, ah, bx, bz, bh }) f32(v);
		i32(texture);
		for (float v : { color[0], color[1], color[2], wetness, rx, rz, rstep }) f32(v);
		i32(rw);
		i32(rh);
		i32((int32_t)brush.size());
		put(brush.data(), brush.size());
		i32((int32_t)stamps.size());
		for (const SculptStamp &st : stamps) put(&st, sizeof(SculptStamp));
		put(raster.data(), raster.size() * sizeof(float));
		if (layer != 0) i32(layer);
		return s;
	}
	static bool parse(const std::string &p_s, SculptStroke &r) {
		r = SculptStroke();
		size_t off = 4;
		if (p_s.size() < 4) return false;
		const bool v2 = p_s.compare(0, 4, "SCS2") == 0;
		if (!v2 && p_s.compare(0, 4, "SCS1") != 0) return false;
		bool ok = true;
		auto get = [&](void *p, size_t n) {
			if (!ok || n > p_s.size() - off) {
				ok = false;
				return;
			}
			std::memcpy(p, p_s.data() + off, n);
			off += n;
		};
		int32_t v = 0;
		auto i32 = [&]() { v = 0; get(&v, 4); return v; };
		r.tool = i32();
		r.subtract = i32() != 0;
		for (float *f : { &r.size, &r.strength, &r.gamma, &r.height, &r.ax, &r.az, &r.ah, &r.bx, &r.bz, &r.bh }) get(f, 4);
		r.texture = i32();
		for (float *f : { &r.color[0], &r.color[1], &r.color[2], &r.wetness, &r.rx, &r.rz, &r.rstep }) get(f, 4);
		r.rw = i32();
		r.rh = i32();
		const int32_t bn = i32();
		if (!ok || bn < 0 || (size_t)bn > p_s.size() - off) return false;
		r.brush.assign(p_s, off, (size_t)bn);
		off += (size_t)bn;
		const int32_t sn = i32();
		if (!ok || sn < 0 || (size_t)sn > (p_s.size() - off) / sizeof(SculptStamp)) return false;
		r.stamps.resize((size_t)sn);
		if (sn) get(r.stamps.data(), (size_t)sn * sizeof(SculptStamp));
		if (r.rw < 0 || r.rh < 0 || r.rw > 65536 || r.rh > 65536) return false;
		const size_t rn = (size_t)r.rw * (size_t)r.rh;
		if (rn > (p_s.size() - off) / sizeof(float)) return false;
		r.raster.resize(rn);
		if (rn) get(r.raster.data(), rn * sizeof(float));
		if (v2) r.layer = i32();
		return ok && off == p_s.size() && (r.tool == SCULPT_RASTER || (r.tool >= 0 && r.tool < SCULPT_TOOL_COUNT));
	}
};

inline uint64_t sculpt_hash(const void *p_data, size_t p_n, uint64_t p_seed = 1469598103934665603ull) {
	const unsigned char *d = static_cast<const unsigned char *>(p_data);
	uint64_t h = p_seed;
	for (size_t i = 0; i < p_n; i++) h = (h ^ d[i]) * 1099511628211ull;
	return h;
}

// Paint layers (TerrainArea.paint_layers): strokes are grouped by the layer they were painted into. Layers apply in list
// order, each one's strokes in painting order; a layer can be off, repeat every stamp (`stamps`: one click with 20 =
// holding still for a second) and scale its strokes' strength.
struct SculptLayer {
	int id = 0;
	bool enabled = true;
	int stamps = 1;
	float strength = 1.f;
};
struct SculptStep {
	size_t index = 0; // into the strokes
	int stamps = 1;
	float strength = 1.f;
};
constexpr int SCULPT_MAX_STAMPS = 10000;
// The order strokes are applied in. No layers: all of them as painted (an area from before layers). Strokes of a layer
// that is not in the list (deleted) or off are left out.
inline std::vector<SculptStep> sculpt_order(const std::vector<int> &p_stroke_layers, const std::vector<SculptLayer> &p_layers) {
	std::vector<SculptStep> out;
	if (p_layers.empty()) {
		for (size_t i = 0; i < p_stroke_layers.size(); i++) out.push_back({ i, 1, 1.f });
		return out;
	}
	for (const SculptLayer &l : p_layers) {
		if (!l.enabled) continue;
		for (size_t i = 0; i < p_stroke_layers.size(); i++)
			if (p_stroke_layers[i] == l.id) out.push_back({ i, std::max(1, std::min(l.stamps, SCULPT_MAX_STAMPS)), std::max(0.f, l.strength) });
	}
	return out;
}
// A new layer's id: above every layer's and every stroke's. A deleted layer's strokes stay until the scene is saved
// (so undo brings them back): reusing its id would hand them to the new layer.
inline int sculpt_next_layer_id(const std::vector<int> &p_layer_ids, const std::vector<int> &p_stroke_layers) {
	int id = 0;
	for (int l : p_layer_ids) id = std::max(id, l + 1);
	for (int l : p_stroke_layers) id = std::max(id, l + 1);
	return id;
}
// The layers an area with strokes but no layers gets when it loads (an area from before layers: all its strokes are
// layer 0, so one layer and the same result): one per layer id its strokes use, in id order.
inline std::vector<int> sculpt_unlayered_ids(const std::vector<int> &p_stroke_layers) {
	std::vector<int> ids = p_stroke_layers;
	std::sort(ids.begin(), ids.end());
	ids.erase(std::unique(ids.begin(), ids.end()), ids.end());
	return ids;
}
// The stroke as its layer applies it: every stamp p_stamps times in place (as if held still there), the strength scaled.
// A collapsed (raster) stroke is scaled by p_strength; its stamps don't apply.
inline SculptStroke sculpt_effective(const SculptStroke &p_s, int p_stamps, float p_strength) {
	SculptStroke e = p_s;
	if (e.tool == SCULPT_RASTER) {
		if (p_strength != 1.f)
			for (float &v : e.raster) v *= p_strength;
		return e;
	}
	e.strength *= p_strength;
	if (p_stamps > 1) {
		e.stamps.clear();
		e.stamps.reserve(p_s.stamps.size() * (size_t)p_stamps);
		for (const SculptStamp &st : p_s.stamps) e.stamps.insert(e.stamps.end(), (size_t)p_stamps, st);
	}
	return e;
}
// Its cache key: the stroke's own hash when the layer leaves it as painted.
inline uint64_t sculpt_effective_hash(uint64_t p_hash, int p_stamps, float p_strength) {
	if (p_stamps == 1 && p_strength == 1.f) return p_hash;
	uint64_t h = p_hash ^ 0x9E3779B97F4A7C15ull;
	h = (h ^ (uint64_t)(uint32_t)p_stamps) * 1099511628211ull;
	uint32_t f;
	std::memcpy(&f, &p_strength, 4);
	return (h ^ f) * 1099511628211ull;
}

// Local X/Z -> world X/Z: w = o + M * l.
struct SculptXform {
	float ox = 0.f, oz = 0.f, m00 = 1.f, m01 = 0.f, m10 = 0.f, m11 = 1.f;
	void to_world(float lx, float lz, float &wx, float &wz) const {
		wx = ox + m00 * lx + m01 * lz;
		wz = oz + m10 * lx + m11 * lz;
	}
	bool to_local(float wx, float wz, float &lx, float &lz) const {
		const float det = m00 * m11 - m01 * m10;
		if (std::fabs(det) < 1e-12f) return false;
		const float x = wx - ox, z = wz - oz;
		lx = (m11 * x - m01 * z) / det;
		lz = (m00 * z - m10 * x) / det;
		return true;
	}
	float scale() const { return std::max(std::sqrt(m00 * m00 + m10 * m10), std::sqrt(m01 * m01 + m11 * m11)); }
	// how much metres grow (size-dependent rates)
	float size_scale() const { return std::sqrt(std::fabs(m00 * m11 - m01 * m10)); }
};

// Control word fields (Terrain3D control map).
namespace sctl {
constexpr uint32_t BASE = 0x1Fu << 27, OVER = 0x1Fu << 22, BLEND = 0xFFu << 14, HOLE = 1u << 2, NAV = 1u << 1, AUTO = 1u;
inline uint32_t set(uint32_t w, uint32_t mask, int shift, uint32_t v) { return (w & ~mask) | ((v << shift) & mask); }
// The fields in which p_new differs from p_old.
inline uint32_t changed_fields(uint32_t p_old, uint32_t p_new) {
	const uint32_t d = p_old ^ p_new;
	uint32_t m = 0;
	for (uint32_t f : { BASE, OVER, BLEND, HOLE, NAV, AUTO })
		if (d & f) m |= f;
	return m;
}
} // namespace sctl

struct SculptRect { // vertices, half open
	int x0 = 0, z0 = 0, x1 = 0, z1 = 0;
	bool empty() const { return x1 <= x0 || z1 <= z0; }
	void add(const SculptRect &o) {
		if (o.empty()) return;
		if (empty()) {
			*this = o;
			return;
		}
		x0 = std::min(x0, o.x0); z0 = std::min(z0, o.z0);
		x1 = std::max(x1, o.x1); z1 = std::max(z1, o.z1);
	}
	bool contains(const SculptRect &o) const { return o.empty() || (o.x0 >= x0 && o.z0 >= z0 && o.x1 <= x1 && o.z1 <= z1); }
};

// The vertices a stamp (or a raster stroke, p_stamp ignored) can change, plus one for Smooth's neighbours.
inline SculptRect sculpt_stamp_rect(const SculptStroke &s, const SculptStamp &p_stamp, const SculptXform &xf, float vs) {
	SculptRect r;
	float x0, z0, x1, z1;
	if (s.tool == SCULPT_RASTER) {
		if (s.rw <= 0 || s.rh <= 0) return r;
		x0 = z0 = std::numeric_limits<float>::max();
		x1 = z1 = -x0;
		for (int k = 0; k < 4; k++) {
			float wx, wz;
			xf.to_world(s.rx + ((k & 1) ? s.rw : -1) * s.rstep, s.rz + ((k & 2) ? s.rh : -1) * s.rstep, wx, wz);
			x0 = std::min(x0, wx); x1 = std::max(x1, wx);
			z0 = std::min(z0, wz); z1 = std::max(z1, wz);
		}
	} else {
		float wx, wz;
		xf.to_world(p_stamp.x, p_stamp.z, wx, wz);
		const float e = s.size * 0.7072f * xf.scale();
		x0 = wx - e; x1 = wx + e;
		z0 = wz - e; z1 = wz + e;
	}
	r.x0 = (int)std::floor(x0 / vs) - 1;
	r.z0 = (int)std::floor(z0 / vs) - 1;
	r.x1 = (int)std::ceil(x1 / vs) + 2;
	r.z1 = (int)std::ceil(z1 / vs) + 2;
	return r;
}
inline SculptRect sculpt_stroke_rect(const SculptStroke &s, const SculptXform &xf, float vs) {
	SculptRect r;
	if (s.tool == SCULPT_RASTER) return sculpt_stamp_rect(s, SculptStamp(), xf, vs);
	for (const SculptStamp &st : s.stamps) r.add(sculpt_stamp_rect(s, st, xf, vs));
	return r;
}

// Where the strokes' result can differ when the ground they start from changed inside p_change: that rect itself, plus one
// vertex for every Smooth stamp that meets it (its neighbours' mean; every other tool looks at its own vertex only).
// Empty when no stroke reaches the change. p_strokes in the order they are applied.
inline SculptRect sculpt_change_reach(const SculptRect &p_change, const std::vector<std::shared_ptr<const SculptStroke>> &p_strokes, const SculptXform &xf, float vs) {
	SculptRect r = p_change;
	if (r.empty()) return r;
	bool hit = false;
	for (const auto &s : p_strokes) {
		const bool smooth = s->tool == SCULPT_SMOOTH;
		if (hit && !smooth) continue;
		const size_t n = s->tool == SCULPT_RASTER ? 1 : s->stamps.size();
		for (size_t k = 0; k < n && (smooth || !hit); k++) {
			SculptRect t = sculpt_stamp_rect(*s, s->tool == SCULPT_RASTER ? SculptStamp() : s->stamps[k], xf, vs);
			if (t.empty() || t.x0 >= r.x1 || r.x0 >= t.x1 || t.z0 >= r.z1 || r.z0 >= t.z1) continue;
			hit = true;
			if (!smooth) continue;
			t.x0 = std::max(t.x0, r.x0 - 1); t.z0 = std::max(t.z0, r.z0 - 1);
			t.x1 = std::min(t.x1, r.x1 + 1); t.z1 = std::min(t.z1, r.z1 + 1);
			r.add(t);
		}
	}
	return hit ? r : SculptRect();
}

// One operation over the whole outline, before the strokes.
struct SculptFill {
	int tool = -1; // -1 none, else SCULPT_RAISE / SMOOTH / HEIGHT / SLOPE
	float height = 0.f, strength = 1.f;
	std::shared_ptr<const Brush> brush; // stretched over the bounds below (null = flat)
	float bx0 = 0.f, bz0 = 0.f, bx1 = 1.f, bz1 = 1.f; // world bounds of the outline
	float ax = 0.f, az = 0.f, ah = 0.f, cx = 0.f, cz = 0.f, ch = 0.f; // slope from / to (world); equal = fit to the outline
};

// Runs fn(0) .. fn(n - 1), possibly on several threads, and returns when all are done (empty = one after the other).
using ParallelFor = std::function<void(int, const std::function<void(int)> &)>;

// What the texture overrides show on autoshaded ground, for a brush that takes a vertex out of the autoshader.
struct ShownRules {
	TextureRuleSet set;
	std::shared_ptr<const PathField> paths; // null = none
	std::vector<std::shared_ptr<const Mask>> protect; // the overrides leave these alone
	float path_max() const {
		float m = 0.f;
		for (const TextureRule &r : set.rules)
			if (r.near_paths != 0) m = std::max(m, r.path_distance + std::max(0.f, r.path_falloff));
		return m;
	}
	// how far from a vertex its result looks (vertices)
	int reach(float p_vs) const { return 2 + (int)std::ceil(std::max(TEXTURE_RULE_SLOPE_RADIUS, set.shape_reach()) / std::max(0.01f, p_vs)); }
	uint64_t hash() const {
		Hasher h;
		h.word(set.hash());
		if (paths) hash_paths(h, paths.get());
		h.word(protect.size());
		for (const auto &m : protect) hash_mask(h, m.get());
		return h.h;
	}
};

// The terrain under an area, at vertex resolution, and what its strokes make of it.
struct SculptField {
	SculptRect rect;
	float vs = 1.f;
	int w = 0, h = 0;
	std::vector<float> base, cur; // NaN = no terrain
	std::vector<uint32_t> control_base, control; // empty when no stroke paints the control map
	std::vector<uint32_t> color_base, color; // RGBA8, empty when no stroke paints colour or wetness
	bool auto_on = false; // the terrain's autoshader: a sprayed pixel leaves it looking the same
	float auto_slope = 1.f, auto_reduction = 0.1f;
	int auto_base = 0, auto_over = 1;
	std::shared_ptr<const ShownRules> rules; // the texture overrides on it (null = none)

	size_t index(int vx, int vz) const { return (size_t)(vz - rect.z0) * w + (vx - rect.x0); }
	void setup(const SculptRect &p_rect, float p_vs) {
		rect = p_rect;
		vs = p_vs;
		w = std::max(0, rect.x1 - rect.x0);
		h = std::max(0, rect.z1 - rect.z0);
	}
	void reset() {
		cur = base;
		control = control_base;
		color = color_base;
	}

	// Takes over what p_from made of the ground both cover. Right when no stroke of p_from reaches outside its rect, as the
	// rest of this field then is the ground itself. False (nothing changed): that ground is not the same. After reset().
	bool carry(const SculptField &p_from, float p_tolerance, const ParallelFor *p_par = nullptr) {
		if (p_from.vs != vs) return false;
		SculptRect r = p_from.rect;
		clip(r);
		if (r.empty()) return true;
		const bool ctl = !control.empty() && !p_from.control.empty(), col = !color.empty() && !p_from.color.empty();
		const size_t len = (size_t)(r.x1 - r.x0);
		std::atomic<bool> same(true);
		rows(r.z0, r.z1, (int)len, p_par, [&](int za, int zb) {
			for (int z = za; z < zb && same.load(std::memory_order_relaxed); z++) {
				const size_t a = index(r.x0, z), b = p_from.index(r.x0, z);
				bool ok = (!ctl || std::memcmp(&control_base[a], &p_from.control_base[b], len * 4) == 0) && (!col || std::memcmp(&color_base[a], &p_from.color_base[b], len * 4) == 0);
				for (size_t k = 0; ok && k < len; k++) {
					const float x = base[a + k], y = p_from.base[b + k];
					ok = std::fabs(x - y) <= p_tolerance || (std::isnan(x) && std::isnan(y));
				}
				if (!ok) same.store(false, std::memory_order_relaxed);
			}
		});
		if (!same.load()) return false;
		rows(r.z0, r.z1, (int)len, p_par, [&](int za, int zb) {
			for (int z = za; z < zb; z++) {
				const size_t a = index(r.x0, z), b = p_from.index(r.x0, z);
				std::memcpy(&base[a], &p_from.base[b], len * 4);
				std::memcpy(&cur[a], &p_from.cur[b], len * 4);
				if (ctl) std::memcpy(&control[a], &p_from.control[b], len * 4);
				if (col) std::memcpy(&color[a], &p_from.color[b], len * 4);
			}
		});
		return true;
	}

	// p_rows(z0, z1) over bands of rows; on several threads when there is enough to do (no row may depend on another)
	template <typename F>
	static void rows(int p_z0, int p_z1, int p_width, const ParallelFor *p_par, const F &p_rows) {
		constexpr int BAND = 32;
		if (!p_par || !*p_par || (int64_t)(p_z1 - p_z0) * p_width < 65536) {
			p_rows(p_z0, p_z1);
			return;
		}
		(*p_par)((p_z1 - p_z0 + BAND - 1) / BAND, [&](int b) { p_rows(p_z0 + b * BAND, std::min(p_z1, p_z0 + (b + 1) * BAND)); });
	}
	void smooth_rect(int x0, int z0, int x1, int z1, std::vector<float> &r_tmp, const ParallelFor *p_par = nullptr) const { // neighbour mean of [x0,x1) x [z0,z1)
		r_tmp.resize((size_t)(x1 - x0) * (z1 - z0));
		rows(z0, z1, x1 - x0, p_par, [&](int za, int zb) {
		for (int z = za; z < zb; z++)
			for (int x = x0; x < x1; x++) {
				float sum = 0.f;
				int n = 0;
				for (int k = 0; k < 5; k++) {
					static const int dx[] = { 0, 1, -1, 0, 0 }, dz[] = { 0, 0, 0, 1, -1 };
					const int nx = x + dx[k], nz = z + dz[k];
					if (nx < 0 || nz < 0 || nx >= w || nz >= h) continue;
					const float v = cur[(size_t)nz * w + nx];
					if (std::isnan(v)) continue;
					sum += v;
					n++;
				}
				r_tmp[(size_t)(z - z0) * (x1 - x0) + (x - x0)] = n ? sum / n : cur[(size_t)z * w + x];
			}
		});
	}
	static float ramp(float x, float z, float ax, float az, float ah, float bx, float bz, float bh) {
		const float dx = bx - ax, dz = bz - az, l2 = dx * dx + dz * dz;
		if (l2 < 1e-8f) return ah;
		const float t = std::min(1.f, std::max(0.f, ((x - ax) * dx + (z - az) * dz) / l2));
		return ah + (bh - ah) * t;
	}

	// Applies stamps [p_from, end) of a stroke (a raster stroke as a whole). Returns the vertices touched.
	SculptRect apply(const SculptStroke &s, size_t p_from, const SculptXform &xf, const Brush &p_brush, const ParallelFor *p_par = nullptr) {
		SculptRect touched;
		if (w <= 0 || h <= 0) return touched;
		if (s.tool == SCULPT_RASTER) {
			SculptRect r = sculpt_stamp_rect(s, SculptStamp(), xf, vs);
			clip(r);
			rows(r.z0, r.z1, r.x1 - r.x0, p_par, [&](int za, int zb) {
			for (int vz = za; vz < zb; vz++)
				for (int vx = r.x0; vx < r.x1; vx++) {
					float lx, lz;
					if (!xf.to_local(vx * vs, vz * vs, lx, lz)) continue;
					cur[index(vx, vz)] += raster_at(s, (lx - s.rx) / s.rstep, (lz - s.rz) / s.rstep);
				}
			});
			return r;
		}
		const float size = std::max(1e-3f, s.size);
		const bool is_ctl = sculpt_is_control(s.tool), is_col = sculpt_is_color(s.tool);
		if ((is_ctl && control.empty()) || (is_col && color.empty())) return touched;
		float wax = 0, waz = 0, wbx = 0, wbz = 0;
		if (s.tool == SCULPT_SLOPE) {
			xf.to_world(s.ax, s.az, wax, waz);
			xf.to_world(s.bx, s.bz, wbx, wbz);
		}
		const float rate = s.strength * 0.015f * size * xf.size_scale(); // metres per stamp (Raise / Lower)
		std::vector<float> mean;
		for (size_t k = p_from; k < s.stamps.size(); k++) {
			const SculptStamp &st = s.stamps[k];
			SculptRect r = sculpt_stamp_rect(s, st, xf, vs);
			clip(r);
			if (r.empty()) continue;
			touched.add(r);
			const float c = std::cos(st.rot), sn = std::sin(st.rot);
			if (s.tool == SCULPT_SMOOTH) smooth_rect(r.x0 - rect.x0, r.z0 - rect.z0, r.x1 - rect.x0, r.z1 - rect.z0, mean, p_par);
			// (a vertex reads only itself, the mean above and, for Spray, heights that a paint stroke does not change)
			rows(r.z0, r.z1, r.x1 - r.x0, p_par, [&](int za, int zb) {
			for (int vz = za; vz < zb; vz++)
				for (int vx = r.x0; vx < r.x1; vx++) {
					float lx, lz;
					if (!xf.to_local(vx * vs, vz * vs, lx, lz)) continue;
					const float dx = lx - st.x, dz = lz - st.z;
					float a = p_brush.sample((c * dx + sn * dz) / size + 0.5f, (c * dz - sn * dx) / size + 0.5f);
					if (a <= 0.f) continue;
					if (s.gamma != 1.f) a = std::pow(a, s.gamma);
					const size_t i = index(vx, vz);
					const float as = std::min(1.f, a * s.strength);
					if (is_ctl) {
						uint32_t word = control[i];
						if (s.tool == SCULPT_SPRAY && ctl::is_auto(word) && spray_add(as) > 0) word = shown_word(cur, vx - rect.x0, vz - rect.z0, word);
						control[i] = paint_control(s, word, a, as);
					}
					else if (is_col) color[i] = paint_color(s, color[i], as);
					else {
						float &v = cur[i];
						if (std::isnan(v)) continue;
						switch (s.tool) {
							case SCULPT_RAISE: v += a * rate; break;
							case SCULPT_LOWER: v -= a * rate; break;
							case SCULPT_SMOOTH: {
								const float t = std::min(1.f, 2.f * as);
								v += (mean[(size_t)(vz - r.z0) * (r.x1 - r.x0) + (vx - r.x0)] - v) * t;
							} break;
							case SCULPT_HEIGHT: v += (s.height - v) * as; break;
							case SCULPT_SLOPE: v += (ramp(vx * vs, vz * vs, wax, waz, s.ah, wbx, wbz, s.bh) - v) * as; break;
							default: break;
						}
					}
				}
			});
		}
		return touched;
	}

	// p_weight(x, z): 0..1, how much of the fill a spot gets (0 = outside the outline).
	template <typename W>
	void fill(const SculptFill &f, const W &p_weight) {
		if (f.tool < 0 || w <= 0 || h <= 0) return;
		float pa = 0.f, pb = 0.f, pc = 0.f, mx = 0.f, mz = 0.f;
		const bool fit = f.tool == SCULPT_SLOPE && std::fabs(f.ax - f.cx) < 1e-4f && std::fabs(f.az - f.cz) < 1e-4f;
		if (fit) fit_plane(p_weight, mx, mz, pa, pb, pc);
		const int passes = f.tool == SCULPT_SMOOTH ? std::max(1, (int)std::lround(std::min(1.f, f.strength) * 40.f)) : 1;
		std::vector<float> mean;
		for (int p = 0; p < passes; p++) {
			if (f.tool == SCULPT_SMOOTH) smooth_rect(0, 0, w, h, mean);
			for (int j = 0; j < h; j++)
				for (int i = 0; i < w; i++) {
					float &v = cur[(size_t)j * w + i];
					if (std::isnan(v)) continue;
					const float x = (rect.x0 + i) * vs, z = (rect.z0 + j) * vs;
					float k = p_weight(x, z);
					if (k <= 0.f) continue;
					if (f.brush) k *= f.brush->sample((x - f.bx0) / std::max(1e-3f, f.bx1 - f.bx0), (z - f.bz0) / std::max(1e-3f, f.bz1 - f.bz0));
					switch (f.tool) {
						case SCULPT_RAISE: v += f.height * f.strength * k; break;
						case SCULPT_SMOOTH: v += (mean[(size_t)j * w + i] - v) * k; break;
						case SCULPT_HEIGHT: v += (f.height - v) * std::min(1.f, f.strength * k); break;
						case SCULPT_SLOPE: {
							const float t = fit ? pa + pb * (x - mx) + pc * (z - mz) : ramp(x, z, f.ax, f.az, f.ah, f.cx, f.cz, f.ch);
							v += (t - v) * std::min(1.f, f.strength * k);
						} break;
						default: break;
					}
				}
		}
	}

private:
	void clip(SculptRect &r) const {
		r.x0 = std::max(r.x0, rect.x0); r.z0 = std::max(r.z0, rect.z0);
		r.x1 = std::min(r.x1, rect.x1); r.z1 = std::min(r.z1, rect.z1);
	}
	static float raster_at(const SculptStroke &s, float gx, float gz) {
		const int x = (int)std::floor(gx), z = (int)std::floor(gz);
		const float fx = gx - x, fz = gz - z;
		auto at = [&](int i, int j) { return (i < 0 || j < 0 || i >= s.rw || j >= s.rh) ? 0.f : s.raster[(size_t)j * s.rw + i]; };
		return (at(x, z) * (1.f - fx) + at(x + 1, z) * fx) * (1.f - fz) + (at(x, z + 1) * (1.f - fx) + at(x + 1, z + 1) * fx) * fz;
	}
	template <typename W>
	void fit_plane(const W &p_weight, float &mx, float &mz, float &a, float &b, float &c) const {
		double sw = 0, sx = 0, sz = 0, sy = 0;
		for (int j = 0; j < h; j++)
			for (int i = 0; i < w; i++) {
				const float v = base[(size_t)j * w + i];
				const float x = (rect.x0 + i) * vs, z = (rect.z0 + j) * vs;
				if (std::isnan(v) || p_weight(x, z) <= 0.f) continue;
				sw += 1; sx += x; sz += z; sy += v;
			}
		if (sw < 1) return;
		mx = (float)(sx / sw);
		mz = (float)(sz / sw);
		a = (float)(sy / sw);
		double xx = 0, xz = 0, zz = 0, xy = 0, zy = 0;
		for (int j = 0; j < h; j++)
			for (int i = 0; i < w; i++) {
				const float v = base[(size_t)j * w + i];
				const float x = (rect.x0 + i) * vs, z = (rect.z0 + j) * vs;
				if (std::isnan(v) || p_weight(x, z) <= 0.f) continue;
				const double dx = x - mx, dz = z - mz, dy = v - a;
				xx += dx * dx; xz += dx * dz; zz += dz * dz; xy += dx * dy; zy += dz * dy;
			}
		const double det = xx * zz - xz * xz;
		if (std::fabs(det) < 1e-9) return;
		b = (float)((xy * zz - zy * xz) / det);
		c = (float)((zy * xx - xy * xz) / det);
	}
	static constexpr int FADE = 3, HIDDEN = 38; // Spray: how much faster than it paints; of 255, too little to be seen between two textures
	static int spray_add(float as) { return (int)std::lround(std::min(0.5f, as * 0.25f) * 255.f); }
public:
	// What an autoshaded vertex shows, as a word of its own: the texture overrides' two textures, else the autoshader's mix.
	// A brush that takes the vertex out of the autoshader starts from it. p_heights: the ground (this field's size). p_rules_only: the word as it is where no
	// override shows.
	uint32_t shown_word(const std::vector<float> &p_heights, int x, int z, uint32_t p_word, bool p_rules_only = false) const {
		const float c = p_heights[(size_t)z * w + x];
		if (std::isnan(c)) return p_word;
		auto raw = [&](int i, int j) { return i < 0 || j < 0 || i >= w || j >= h ? NAN : p_heights[(size_t)j * w + i]; };
		auto H = [&](int i, int j) {
			const float v = raw(i, j);
			return std::isnan(v) ? c : v;
		};
		const float gx = (H(x + 1, z) - H(x - 1, z)) / (2.f * vs), gz = (H(x, z + 1) - H(x, z - 1)) / (2.f * vs);
		const uint16_t rule = rules ? rule_word(raw, x, z, c, gx, gz) : ctl::RULE_NONE;
		if (rule != ctl::RULE_NONE) return ctl::rule_apply(p_word, rule);
		if (!auto_on || p_rules_only) return p_word;
		const float b = std::min(1.f, std::max(0.f, auto_slope * 2.f * (1.f / std::sqrt(1.f + gx * gx + gz * gz) - 1.f) + 1.f - auto_reduction * 0.01f * c)); // auto_shader.glsl
		return ctl::compose(ctl::deauto(p_word, auto_base), auto_over, b);
	}
private:
	// The overrides' word at a vertex, as the bake works it out (texture_rules_region): slopes across 2 m, else gx, gz.
	template <typename Raw>
	uint16_t rule_word(const Raw &p_raw, int x, int z, float p_h, float p_gx, float p_gz) const {
		RuleInput in;
		in.x = (rect.x0 + x) * vs;
		in.z = (rect.z0 + z) * vs;
		for (const auto &m : rules->protect)
			if (m && m->sample(in.x, in.z) >= 0.5f) return ctl::RULE_NONE;
		in.h = p_h;
		const int R = std::max(1, (int)std::lround(TEXTURE_RULE_SLOPE_RADIUS / std::max(0.01f, vs)));
		float sx = 0.f, sz = 0.f;
		for (int k = -R; k <= R; k++) { // (NaN next to a hole)
			sx += p_raw(x + R, z + k) - p_raw(x - R, z + k);
			sz += p_raw(x + k, z + R) - p_raw(x + k, z - R);
		}
		const float norm = 1.f / ((2 * R + 1) * 2.f * R * vs);
		const bool ok = !std::isnan(sx) && !std::isnan(sz);
		in.gx = ok ? sx * norm : p_gx;
		in.gz = ok ? sz * norm : p_gz;
		in.ny = 1.f / std::sqrt(1.f + in.gx * in.gx + in.gz * in.gz);
		if (rules->paths) path_edge_distances(*rules->paths, in.x, in.z, rules->path_max(), in.road, in.river);
		return texture_rules_stack(rules->set, in, [&](const TextureRule &r) { // the average height around, from at most 17 x 17 spots
			const int S = std::max(1, (int)std::lround(std::min(TEXTURE_RULE_MAX_RADIUS, std::max(vs, r.shape_radius)) / vs)), step = std::max(1, (S + 7) / 8);
			double sum = 0.0;
			int n = 0;
			for (int j = -(S / step) * step; j <= S; j += step)
				for (int i = -(S / step) * step; i <= S; i += step) {
					const float v = p_raw(x + i, z + j);
					if (std::isnan(v)) continue;
					sum += v;
					n++;
				}
			return n ? (float)(sum / n) - p_h : 0.f;
		});
	}
public:
	static uint32_t paint_control(const SculptStroke &s, uint32_t c, float a, float as) {
		using namespace sctl;
		const bool hit = a > 0.5f;
		switch (s.tool) {
			case SCULPT_PAINT:
				if (!hit) return c;
				c = set(c, BASE, 27, (uint32_t)s.texture);
				return c & ~(BLEND | AUTO);
			case SCULPT_SPRAY: {
				const int add = spray_add(as);
				if (add <= 0) return c;
				const int base = (int)(c >> 27), over = (int)((c & OVER) >> 22);
				int bl = (int)((c & BLEND) >> 14);
				if (base == s.texture) bl = std::max(0, bl - add); // spraying the base texture clears what covers it
				else if (over == s.texture) bl = std::min(255, bl + add);
				else { // a pixel holds two textures: the weaker one fades out, then the new one takes its place at that weight
					const bool swap = bl >= 128; // the overlay shows most: it becomes the base
					int weak = swap ? 255 - bl : bl;
					weak = std::max(0, weak - FADE * add);
					if (weak > HIDDEN) bl = swap ? 255 - weak : weak;
					else {
						if (swap) c = set(c, BASE, 27, (uint32_t)over);
						c = set(c, OVER, 22, (uint32_t)s.texture);
						bl = std::max(add, weak);
					}
				}
				return set(c, BLEND, 14, (uint32_t)bl) & ~AUTO;
			}
			case SCULPT_AUTOSHADER: return hit ? (s.subtract ? c & ~AUTO : c | AUTO) : c;
			case SCULPT_HOLES: return hit ? (s.subtract ? c & ~HOLE : c | HOLE) : c;
			case SCULPT_NAVIGATION: return hit ? (s.subtract ? c & ~NAV : c | NAV) : c;
			default: return c;
		}
	}
	static uint32_t paint_color(const SculptStroke &s, uint32_t c, float as) {
		auto mix = [&](int shift, float to) { // at least one step, so weak strokes still arrive
			const float from = (float)((c >> shift) & 255), t = std::min(1.f, std::max(0.f, to)) * 255.f;
			float v = std::round(from + (t - from) * as);
			if (v == from && as > 0.02f && std::fabs(t - from) >= 1.f) v += t > from ? 1.f : -1.f;
			c = (c & ~(255u << shift)) | ((uint32_t)std::min(255.f, std::max(0.f, v)) << shift);
		};
		if (s.tool == SCULPT_COLOR)
			for (int k = 0; k < 3; k++) mix(8 * k, s.subtract ? 1.f : s.color[k]);
		else mix(24, s.subtract ? 0.5f : 0.5f - 0.5f * s.wetness); // the map stores roughness: 0.5 is neutral, 0 is wet
		return c;
	}
};

} // namespace sc
