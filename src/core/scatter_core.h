// Engine-independent scatter core. No Godot types: plain C++17, thread-safe per job.
// Every random decision is a pure function of (global grid index, layer seed), so any cell
// can be generated independently and neighbouring cells always agree (no seams, no ordering).
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <map>
#include <memory>
#include <mutex>
#include <set>
#include <string>
#include <tuple>
#include <unordered_map>
#include <vector>

#include "footprint.h"
#include "path_field.h"
#include "terrain_delta.h"
#include "terrain_paint.h"
#include "variant_import.h"

namespace sc {

// ---------------------------------------------------------------- hashing / rng
inline uint64_t splitmix64(uint64_t x) {
	x += 0x9E3779B97F4A7C15ull;
	x = (x ^ (x >> 30)) * 0xBF58476D1CE4E5B9ull;
	x = (x ^ (x >> 27)) * 0x94D049BB133111EBull;
	return x ^ (x >> 31);
}
inline uint64_t hash_i(uint64_t seed, int64_t a, int64_t b, uint64_t salt = 0) {
	uint64_t h = splitmix64(seed ^ (salt * 0xD6E8FEB86659FD93ull));
	h = splitmix64(h ^ (uint64_t)a);
	h = splitmix64(h ^ ((uint64_t)b * 0xA24BAED4963EE407ull));
	return h;
}
// Uniform [0,1) from a hash and a stream index.
inline float u01(uint64_t h, uint32_t stream) {
	uint64_t v = splitmix64(h + stream * 0x9E3779B97F4A7C15ull);
	return float(v >> 40) * (1.0f / 16777216.0f);
}

inline float smoothstep(float a, float b, float x) {
	if (b <= a) return x >= b ? 1.f : 0.f;
	float t = std::min(1.f, std::max(0.f, (x - a) / (b - a)));
	return t * t * (3.f - 2.f * t);
}

// Hash-based value noise, FBM. Cheap, seedable, deterministic.
inline float value_noise(uint64_t seed, float x, float y) {
	int ix = (int)std::floor(x), iy = (int)std::floor(y);
	float fx = x - ix, fy = y - iy;
	float sx = fx * fx * (3.f - 2.f * fx), sy = fy * fy * (3.f - 2.f * fy);
	auto v = [&](int a, int b) { return u01(hash_i(seed, a, b), 0); };
	float a = v(ix, iy), b = v(ix + 1, iy), c = v(ix, iy + 1), d = v(ix + 1, iy + 1);
	float ab = a + (b - a) * sx, cd = c + (d - c) * sx;
	return ab + (cd - ab) * sy;
}
inline float fbm(uint64_t seed, float x, float y, int octaves) {
	float sum = 0.f, amp = 0.5f, norm = 0.f;
	for (int i = 0; i < octaves; i++) {
		sum += amp * value_noise(seed + i * 101, x, y);
		norm += amp;
		x *= 2.f;
		y *= 2.f;
		amp *= 0.5f;
	}
	return sum / norm;
}

// ---------------------------------------------------------------- terrain access
// A read-only view over Terrain3D region maps. Pointers must outlive the view.
struct RegionView {
	const float *height = nullptr; // region_size^2 floats (row-major, y*size+x)
	const uint32_t *control = nullptr; // region_size^2 packed control words (may be null)
	uint64_t height_hash = 0, hole_hash = 0, control_hash = 0; // of what they hold (0 = not worked out), see hash_terrain
};

struct TerrainView {
	int region_size = 256;
	float vertex_spacing = 1.f;
	std::unordered_map<uint64_t, RegionView> regions; // key = pack(rx, ry)

	static uint64_t key(int rx, int ry) { return ((uint64_t)(uint32_t)rx << 32) | (uint32_t)ry; }
	static int floor_div(int a, int b) { int q = a / b; return (a % b != 0 && ((a < 0) != (b < 0))) ? q - 1 : q; }
	static int posmod(int a, int b) { int m = a % b; return m < 0 ? m + b : m; }

	void add_region(int rx, int ry, const float *h, const uint32_t *c) { regions[key(rx, ry)] = { h, c }; }

	// Cached last-region lookup (per thread: TerrainView::Cursor).
	struct Cursor {
		int rx = INT32_MIN, ry = INT32_MIN;
		const RegionView *rv = nullptr;
	};

	const RegionView *region_at(int vx, int vy, int &px, int &py, Cursor &cur) const {
		int rx = floor_div(vx, region_size), ry = floor_div(vy, region_size);
		px = posmod(vx, region_size);
		py = posmod(vy, region_size);
		if (rx != cur.rx || ry != cur.ry) {
			auto it = regions.find(key(rx, ry));
			cur.rx = rx;
			cur.ry = ry;
			cur.rv = it == regions.end() ? nullptr : &it->second;
		}
		return cur.rv;
	}

	bool vertex_height(int vx, int vy, float &h, Cursor &cur) const {
		int px, py;
		const RegionView *rv = region_at(vx, vy, px, py, cur);
		if (!rv || !rv->height) return false;
		h = rv->height[py * region_size + px];
		if (std::isnan(h)) return false;
		if (rv->control && ((rv->control[py * region_size + px] >> 2) & 1u)) return false; // hole
		return true;
	}
};

struct TerrainSample {
	float y = 0.f;
	float nx = 0.f, ny = 1.f, nz = 0.f;
	int base = 0, overlay = 0;
	float blend = 0.f; // 0..1 (overlay weight)
	float env_mul = 1.f; // D3: scale multiplier near paths (set by the generator, not by sample_terrain)
};

// Bilinear height, slope normal from the quad, nearest control pixel. No raycasts.
inline bool sample_terrain(const TerrainView &t, float x, float z, TerrainSample &out, TerrainView::Cursor &cur) {
	const float vs = t.vertex_spacing;
	float gx = x / vs, gz = z / vs;
	int vx = (int)std::floor(gx), vz = (int)std::floor(gz);
	float fx = gx - vx, fz = gz - vz;
	float h00, h10, h01, h11;
	if (!t.vertex_height(vx, vz, h00, cur) || !t.vertex_height(vx + 1, vz, h10, cur) ||
			!t.vertex_height(vx, vz + 1, h01, cur) || !t.vertex_height(vx + 1, vz + 1, h11, cur))
		return false;
	float h0 = h00 + (h10 - h00) * fx, h1 = h01 + (h11 - h01) * fx;
	out.y = h0 + (h1 - h0) * fz;
	// Gradient of the bilinear patch at (fx, fz)
	float dhdx = ((h10 - h00) * (1.f - fz) + (h11 - h01) * fz) / vs;
	float dhdz = ((h01 - h00) * (1.f - fx) + (h11 - h10) * fx) / vs;
	float inv = 1.f / std::sqrt(dhdx * dhdx + 1.f + dhdz * dhdz);
	out.nx = -dhdx * inv;
	out.ny = inv;
	out.nz = -dhdz * inv;
	// Control: nearest vertex
	int cx = (int)std::floor(gx + 0.5f), cz = (int)std::floor(gz + 0.5f);
	int px, py;
	const RegionView *rv = t.region_at(cx, cz, px, py, cur);
	out.base = out.overlay = 0;
	out.blend = 0.f;
	if (rv && rv->control) {
		uint32_t c = rv->control[py * t.region_size + px];
		out.base = (c >> 27) & 0x1F;
		out.overlay = (c >> 22) & 0x1F;
		out.blend = float((c >> 14) & 0xFF) / 255.f;
	}
	return true;
}


// ---------------------------------------------------------------- texture rule masks
// Where texture rules show (texture_rules.h), per vertex and per mask group (the rules a layer's masks name): 0..255,
// interleaved, region_size^2 * groups bytes per region. Read by layers with rule masks (LayerParams::rule_masks).
struct RuleMaskView {
	int region_size = 256;
	float vertex_spacing = 1.f;
	int groups = 0;
	std::unordered_map<uint64_t, std::shared_ptr<const std::vector<uint8_t>>> regions; // key = TerrainView::key
	float vertex(int vx, int vz, int g) const {
		const int rx = TerrainView::floor_div(vx, region_size), rz = TerrainView::floor_div(vz, region_size);
		auto it = regions.find(TerrainView::key(rx, rz));
		if (it == regions.end() || !it->second) return 0.f;
		const int px = TerrainView::posmod(vx, region_size), pz = TerrainView::posmod(vz, region_size);
		return (*it->second)[((size_t)pz * region_size + px) * groups + g] * (1.f / 255.f);
	}
	// bilinear between the four vertices around (x, z); 0 for no group or no data
	float sample(float x, float z, int g) const {
		if (g < 0 || g >= groups) return 0.f;
		const float gx = x / vertex_spacing, gz = z / vertex_spacing;
		const int ix = (int)std::floor(gx), iz = (int)std::floor(gz);
		const float fx = gx - ix, fz = gz - iz;
		const float a = vertex(ix, iz, g), b = vertex(ix + 1, iz, g), c = vertex(ix, iz + 1, g), d = vertex(ix + 1, iz + 1, g);
		return (a + (b - a) * fx) * (1.f - fz) + (c + (d - c) * fx) * fz;
	}
};

// One of a layer's texture rule masks: only where the group's rules show (density follows how much they show), or
// never there (density follows how little). Below min_weight a mask counts as 0.
struct RuleMaskRef {
	int group = -1; // -1: the named rule doesn't exist (or the rules are off): shows nowhere
	bool exclude = false;
	float min_weight = 0.f;
};

// ---------------------------------------------------------------- polygon masks
// Rasterised closed polygon (even-odd). Weight 1 inside, fading to 0 towards the edge over `falloff` metres.
// O(1) lookups, so millions of candidates can be tested cheaply.
struct Mask {
	float x0 = 0.f, z0 = 0.f, res = 1.f;
	int w = 0, h = 0;
	std::vector<uint8_t> v;
	// N5: metres from the outline inside the shape, in decimetres (only when built with p_distance; empty otherwise)
	std::vector<uint16_t> dist;
	mutable uint64_t content_hash = 0; // S2: hash_mask's result, kept (a mask never changes once built); 0 = not yet
	// P1 (holes only): at a texel of value s, scatter keeps 1 - cut * s of its density and is scaled by 1 + (scale_in - 1) * s
	float cut = 1.f;
	float scale_in = 1.f;
	bool intersects(float ax0, float az0, float ax1, float az1) const {
		return !(ax1 <= x0 || ax0 >= x0 + w * res || az1 <= z0 || az0 >= z0 + h * res);
	}
	float sample(float x, float z) const {
		int i = (int)std::floor((x - x0) / res), j = (int)std::floor((z - z0) / res);
		if (i < 0 || j < 0 || i >= w || j >= h) return 0.f;
		return v[(size_t)j * w + i] * (1.f / 255.f);
	}
	bool has_distance() const { return !dist.empty(); }
	// N5: metres from the outline (0 outside); -1 when the mask keeps no distance
	float distance(float x, float z) const {
		if (dist.empty()) return -1.f;
		int i = (int)std::floor((x - x0) / res), j = (int)std::floor((z - z0) / res);
		if (i < 0 || j < 0 || i >= w || j >= h) return 0.f;
		return dist[(size_t)j * w + i] * 0.1f;
	}
};

// p_distance (N5): also keep each texel's distance to the outline (Mask::distance)
inline std::shared_ptr<Mask> build_mask(const std::vector<std::pair<float, float>> &poly, float falloff, float min_res = 0.5f, bool p_distance = false) {
	if (poly.size() < 3) return nullptr;
	float minx = 1e30f, maxx = -1e30f, minz = 1e30f, maxz = -1e30f;
	for (auto &p : poly) {
		minx = std::min(minx, p.first); maxx = std::max(maxx, p.first);
		minz = std::min(minz, p.second); maxz = std::max(maxz, p.second);
	}
	auto m = std::make_shared<Mask>();
	m->res = std::max(min_res, std::max(maxx - minx, maxz - minz) / 2048.f);
	m->x0 = minx - m->res;
	m->z0 = minz - m->res;
	m->w = (int)std::ceil((maxx - minx) / m->res) + 3;
	m->h = (int)std::ceil((maxz - minz) / m->res) + 3;
	const int W = m->w, H = m->h;
	std::vector<uint8_t> in((size_t)W * H, 0);
	std::vector<float> xs;
	for (int j = 0; j < H; j++) {
		float zc = m->z0 + (j + 0.5f) * m->res;
		xs.clear();
		for (size_t k = 0; k < poly.size(); k++) {
			const auto &a = poly[k], &b = poly[(k + 1) % poly.size()];
			if ((a.second <= zc && b.second > zc) || (b.second <= zc && a.second > zc))
				xs.push_back(a.first + (zc - a.second) / (b.second - a.second) * (b.first - a.first));
		}
		std::sort(xs.begin(), xs.end());
		for (size_t k = 0; k + 1 < xs.size(); k += 2) {
			int i0 = std::max(0, (int)std::ceil((xs[k] - m->x0) / m->res - 0.5f));
			int i1 = std::min(W - 1, (int)std::floor((xs[k + 1] - m->x0) / m->res - 0.5f));
			for (int i = i0; i <= i1; i++) in[(size_t)j * W + i] = 1;
		}
	}
	m->v.assign((size_t)W * H, 0);
	if (falloff <= 0.f && !p_distance) {
		for (size_t i = 0; i < in.size(); i++) m->v[i] = in[i] ? 255 : 0;
		return m;
	}
	// two-pass chamfer distance to the nearest outside texel
	const float INF = 1e9f, D = 1.4142f;
	std::vector<float> d((size_t)W * H);
	for (size_t i = 0; i < d.size(); i++) d[i] = in[i] ? INF : 0.f;
	auto at = [&](int i, int j) -> float { return (i < 0 || j < 0 || i >= W || j >= H) ? 0.f : d[(size_t)j * W + i]; };
	for (int j = 0; j < H; j++)
		for (int i = 0; i < W; i++) {
			float &c = d[(size_t)j * W + i];
			if (c == 0.f) continue;
			c = std::min({ c, at(i - 1, j) + 1.f, at(i, j - 1) + 1.f, at(i - 1, j - 1) + D, at(i + 1, j - 1) + D });
		}
	for (int j = H - 1; j >= 0; j--)
		for (int i = W - 1; i >= 0; i--) {
			float &c = d[(size_t)j * W + i];
			if (c == 0.f) continue;
			c = std::min({ c, at(i + 1, j) + 1.f, at(i, j + 1) + 1.f, at(i + 1, j + 1) + D, at(i - 1, j + 1) + D });
		}
	if (p_distance) m->dist.assign(d.size(), 0);
	for (size_t i = 0; i < d.size(); i++) {
		if (!in[i]) continue;
		float dist = std::max(0.f, (d[i] - 0.5f) * m->res);
		m->v[i] = falloff > 0.f ? (uint8_t)std::lround(smoothstep(0.f, falloff, dist) * 255.f) : 255;
		if (p_distance) m->dist[i] = (uint16_t)std::min(65535L, std::lround(dist * 10.f));
	}
	return m;
}

// 1.1: the strip within p_reach metres of a path's centre line (its own profile scatters only there).
inline std::shared_ptr<Mask> build_corridor_mask(const PathDef &P, float p_reach, float min_res = 0.5f) {
	if (P.s.size() < 2) return nullptr;
	float minx = 1e30f, maxx = -1e30f, minz = 1e30f, maxz = -1e30f;
	for (const PathSample &q : P.s) {
		minx = std::min(minx, q.x); maxx = std::max(maxx, q.x);
		minz = std::min(minz, q.z); maxz = std::max(maxz, q.z);
	}
	auto m = std::make_shared<Mask>();
	m->res = std::max(min_res, (std::max(maxx - minx, maxz - minz) + 2.f * p_reach) / 2048.f);
	const float R = p_reach + m->res; // a texel counts when any of it can hold a spot
	m->x0 = minx - R - m->res;
	m->z0 = minz - R - m->res;
	m->w = (int)std::ceil((maxx - minx + 2.f * R) / m->res) + 3;
	m->h = (int)std::ceil((maxz - minz + 2.f * R) / m->res) + 3;
	m->v.assign((size_t)m->w * m->h, 0);
	const float R2 = R * R;
	for (size_t k = 0; k + 1 < P.s.size(); k++) {
		const PathSample &a = P.s[k], &b = P.s[k + 1];
		const float vx = b.x - a.x, vz = b.z - a.z, len2 = vx * vx + vz * vz;
		const int i0 = std::max(0, (int)std::floor((std::min(a.x, b.x) - R - m->x0) / m->res));
		const int i1 = std::min(m->w - 1, (int)std::floor((std::max(a.x, b.x) + R - m->x0) / m->res));
		const int j0 = std::max(0, (int)std::floor((std::min(a.z, b.z) - R - m->z0) / m->res));
		const int j1 = std::min(m->h - 1, (int)std::floor((std::max(a.z, b.z) + R - m->z0) / m->res));
		for (int j = j0; j <= j1; j++)
			for (int i = i0; i <= i1; i++) {
				uint8_t &t = m->v[(size_t)j * m->w + i];
				if (t) continue;
				const float x = m->x0 + (i + 0.5f) * m->res, z = m->z0 + (j + 0.5f) * m->res;
				float u = len2 > 1e-12f ? ((x - a.x) * vx + (z - a.z) * vz) / len2 : 0.f;
				u = std::min(1.f, std::max(0.f, u));
				const float dx = x - (a.x + vx * u), dz = z - (a.z + vz * u);
				if (dx * dx + dz * dz <= R2) t = 255;
			}
	}
	return m;
}

// P1: Godot's ease(): c 1 = linear, > 1 starts slowly, 0..1 starts quickly, < 0 in-out.
inline float ease_curve(float x, float c) {
	x = std::min(1.f, std::max(0.f, x));
	if (c > 0.f) return c < 1.f ? 1.f - std::pow(1.f - x, 1.f / c) : std::pow(x, c);
	if (c < 0.f) return x < 0.5f ? std::pow(x * 2.f, -c) * 0.5f : (1.f - std::pow(1.f - (x - 0.5f) * 2.f, -c)) * 0.5f + 0.5f;
	return 0.f;
}

// P1: how a hole's or protect area's mask fades along its outline. Defaults = build_mask(poly, width): unchanged scenes.
struct EdgeShape {
	float width = 0.f; // m: the band the mask rises from 0 to full across
	int position = 0; // where that band lies: 0 inside the outline, 1 centred on it, 2 outside it
	float curve = 1.f; // ease_curve() applied over the band (after the smoothstep)
	float noise = 0.f; // m: the band wobbles in and out by up to this much
	float noise_scale = 8.f; // m: size of those wobbles
	float strength = 1.f; // the mask's full value (protect: how much of the terrain changes it blocks)
	float cut = 1.f, scale_in = 1.f; // stored on the mask (Mask::cut / scale_in)
	uint64_t seed = 0x9E11ull;
	bool plain_shape() const { return position == 0 && curve == 1.f && noise <= 0.f; }
};

inline std::shared_ptr<Mask> build_edge_mask(const std::vector<std::pair<float, float>> &poly, const EdgeShape &e, float min_res = 0.5f) {
	if (poly.size() < 3) return nullptr;
	const float width = std::max(0.f, e.width), noise = std::max(0.f, e.noise);
	std::shared_ptr<Mask> m;
	if (e.plain_shape()) {
		m = build_mask(poly, width, min_res); // the old masks, texel for texel
	} else {
		// the same raster with room around it for a band that reaches outside, and the signed distance to the outline
		const float out = (e.position == 2 ? width : e.position == 1 ? 0.5f * width : 0.f) + noise;
		auto base = build_mask(poly, 0.f, min_res);
		if (!base) return nullptr;
		m = std::make_shared<Mask>();
		m->res = base->res;
		const int pad = (int)std::ceil(out / m->res) + 1;
		m->x0 = base->x0 - pad * m->res;
		m->z0 = base->z0 - pad * m->res;
		m->w = base->w + 2 * pad;
		m->h = base->h + 2 * pad;
		const int W = m->w, H = m->h;
		std::vector<uint8_t> in((size_t)W * H, 0);
		for (int j = 0; j < base->h; j++)
			for (int i = 0; i < base->w; i++) in[(size_t)(j + pad) * W + i + pad] = base->v[(size_t)j * base->w + i] ? 1 : 0;
		// two-pass chamfer distances: inside texels to the nearest outside one, outside texels to the nearest inside one
		const float INF = 1e9f, D = 1.4142f;
		auto chamfer = [&](std::vector<float> &d, uint8_t p_zero, float p_border) {
			d.assign((size_t)W * H, 0.f);
			for (size_t i = 0; i < d.size(); i++) d[i] = in[i] == p_zero ? 0.f : INF;
			auto at = [&](int i, int j) -> float { return (i < 0 || j < 0 || i >= W || j >= H) ? p_border : d[(size_t)j * W + i]; };
			for (int j = 0; j < H; j++)
				for (int i = 0; i < W; i++) {
					float &c = d[(size_t)j * W + i];
					if (c == 0.f) continue;
					c = std::min({ c, at(i - 1, j) + 1.f, at(i, j - 1) + 1.f, at(i - 1, j - 1) + D, at(i + 1, j - 1) + D });
				}
			for (int j = H - 1; j >= 0; j--)
				for (int i = W - 1; i >= 0; i--) {
					float &c = d[(size_t)j * W + i];
					if (c == 0.f) continue;
					c = std::min({ c, at(i + 1, j) + 1.f, at(i, j + 1) + 1.f, at(i + 1, j + 1) + D, at(i - 1, j + 1) + D });
				}
		};
		std::vector<float> din, dout;
		chamfer(din, 0, 0.f); // beyond the grid is outside
		chamfer(dout, 1, INF);
		const float lo = e.position == 2 ? -width : e.position == 1 ? -0.5f * width : 0.f;
		const float ns = std::max(0.1f, e.noise_scale);
		m->v.assign((size_t)W * H, 0);
		for (int j = 0; j < H; j++)
			for (int i = 0; i < W; i++) {
				const size_t k = (size_t)j * W + i;
				float d = in[k] ? std::max(0.f, (din[k] - 0.5f) * m->res) : -std::max(0.f, (dout[k] - 0.5f) * m->res);
				if (!in[k] && dout[k] >= INF) continue;
				if (noise > 0.f) {
					const float x = m->x0 + (i + 0.5f) * m->res, z = m->z0 + (j + 0.5f) * m->res;
					d += noise * (2.f * fbm(e.seed, x / ns, z / ns, 2) - 1.f);
				}
				const float t = width > 0.f ? smoothstep(lo, lo + width, d) : (d > lo ? 1.f : 0.f);
				m->v[k] = (uint8_t)std::lround(ease_curve(t, e.curve) * 255.f);
			}
	}
	if (!m) return nullptr;
	const float st = std::min(1.f, std::max(0.f, e.strength));
	if (st < 1.f)
		for (uint8_t &b : m->v) b = (uint8_t)std::lround(b * st);
	m->cut = std::min(1.f, std::max(0.f, e.cut));
	m->scale_in = std::max(0.f, e.scale_in);
	return m;
}

// ---------------------------------------------------------------- layer params
struct AvoidRule {
	int layer = -1; // index into LayerSet::layers (must be higher priority = lower index)
	// Overlap offset in metres, added to the two footprint radii. > 0 keeps a gap, 0 = just don't overlap,
	// < 0 lets the footprints overlap by that much (the summed distance never drops below 0).
	float distance = 0.f;
	// D2 soft mode: instead of only keeping the footprints apart, the layer shrinks and thins out near the target.
	// Distances are measured from the edge of the target's footprint to the candidate's position.
	bool soft = false;
	float hard_core = 0.f; // nothing closer than this (m) to the footprint's edge; < 0: up to that far inside it
	float falloff = 2.f; // the effect fades out over this distance from the edge (m)
	float scale_at_edge = 0.3f; // scale multiplier right at the edge
	float density_at_edge = 0.2f; // density multiplier right at the edge
	std::vector<float> falloff_lut; // influence 1 (full effect) .. 0 (none) over t = 0 (edge) .. 1 (falloff); empty = linear
	// D2: only these mesh ids of the target layer count (empty = all of them). Applies to hard rules too.
	std::vector<int> only_mesh_ids;
};

// D9: the opposite of avoid: stay near the instances of a higher-priority layer.
struct AttractRule {
	int layer = -1; // index into the scene's layers (higher priority = lower index)
	float max_distance = 4.f; // m from the target's footprint edge; beyond it no influence
	float min_distance = 0.f; // m: nothing closer than this (keep out of the trunk)
	bool scale_with_target = false; // both distances follow the target instance's scale
	bool only_near = true; // nothing of this layer beyond max_distance
	float strength = 1.f; // density multiplier right at the target
	float softness = 1.f; // 0 = hard ring up to max_distance, 1 = smooth fade across the whole range
	std::vector<float> falloff_lut; // replaces softness: influence 1..0 over t = 0 (min) .. 1 (max distance)
	int orient = 0; // 0 none, 1 local +Z points away from the target, 2 toward it
	float inherit_scale = 0.f; // 0..1: how much of the target's scale the instance takes on
	std::vector<int> only_mesh_ids; // only these mesh ids of the target count (empty = all)
};

// F1 / D6 (first part): how a layer's instances change the terrain around them. Distances are in metres for an
// unscaled instance and grow with each instance's scale.
struct TerrainInfluence {
	bool enabled = false;
	int type = 0; // 0 mound (raise), 1 dip (lower), 2 flatten (level to the instance's base), 3 sink (lower inside the shape only)
	int shape = 1; // 0 circle (the layer's footprint), 1 object outline (LayerParams::footprints, circle when missing)
	float height = 0.3f; // m at full strength (flatten: how strongly it levels, 0..1 of the way is height-independent)
	float offset = 0.15f; // m beyond the shape that is still at full strength (< 0: inside the shape)
	float falloff = 1.f; // m: then fades to 0 over this distance (sink: the fade lies inside the shape)
	float height_random = 0.3f; // 0..1: each instance's mound is up to this much lower
	float size_random = 0.25f; // 0..1: each instance's offset and falloff are up to this much smaller
	float noise_amount = 0.25f; // m: the edge wobbles in and out by up to this much
	float noise_scale = 1.5f; // m: size of the wobbles and bumps
	float bumpiness = 0.3f; // 0..1: the top goes up and down by up to this fraction of the height
	std::vector<float> profile; // D6: strength from the inner edge (t = 0) to the outer edge (t = 1); empty = smooth
	int sit = 0; // D6: 0 the instance stays bedded into its own mound, 1 it sits on top of it
	uint64_t seed = 0;
};

// D2: ground textures around each instance, mixed by noise (leaf, dirt, moss), written as Terrain3D's overlay texture.
struct GroundPaint {
	bool enabled = false;
	int count = 0;
	int ids[4] = { -1, -1, -1, -1 }; // Terrain3D texture ids
	float weights[4] = { 1.f, 1.f, 1.f, 1.f };
	int shape = 1; // like TerrainInfluence::shape
	float offset = 0.5f; // m beyond the shape at full strength
	float falloff = 1.5f; // m: then fades out
	float strength = 1.f; // 0..1: overlay blend at full strength
	float noise_amount = 0.4f; // m: ragged edge
	float noise_scale = 2.f; // m: size of the edge wobbles
	float mix_scale = 3.f; // m: size of the patches of each texture
	float blend_noise = 0.f; // 0..1: the strength varies by up to this much, so the ground shows through in places
	bool clear_under = false; // D6 clear_ground_layers: other layers' paint is removed under this instance
	bool add_up = false; // Phase 4 A3: overlapping instances of the layer add their paint (capped at strength)
	uint64_t seed = 0;
};

struct LayerParams {
	std::string name;
	std::vector<int> mesh_ids; // owned Terrain3D mesh asset ids (variants)
	std::vector<float> mesh_weights; // D8: relative weight per mesh_ids entry (empty = all equal)
	uint64_t seed = 0;

	float density = 0.05f; // candidates per m^2 (one per jittered grid cell)
	float min_spacing = 0.f; // same-layer blue-noise spacing; 0 = off
	float footprint = 0.5f; // radius used for overlap rules (before scale)

	float scale_min = 0.8f, scale_max = 1.2f;
	float y_scale_variation = 0.f; // extra random stretch on Y, 0..1
	float yaw_random = 1.f; // 0..1 of full circle
	float tilt_max = 0.f; // radians of random tilt
	float align_to_normal = 0.f; // 0..1
	float sink = 0.f; // metres into the ground (scaled)
	float sink_slope = 0.f; // radius (m, scaled) of the base whose downhill edge must reach sloping ground; 0 = off
	float color_variation = 0.f; // darkening 0..1

	float slope_min = 0.f, slope_max = 90.f; // degrees
	float height_min = -1e9f, height_max = 1e9f;
	std::vector<int> allowed_tex; // empty = any
	std::vector<int> forbidden_tex;
	float tex_min_weight = 0.5f;
	std::vector<RuleMaskRef> rule_masks; // texture rule masks (Scene::rule_masks): "only here" ones together, "never" each

	bool noise_enabled = false;
	float noise_freq = 0.02f, noise_threshold = 0.5f, noise_softness = 0.1f;
	int noise_octaves = 3;

	// D4: soft fades by slope and height. Each is a lookup table of multipliers (0..1) sampled evenly over its domain
	// (slope: 0..90 degrees; height: height_curve_from..height_curve_to metres). Empty = 1 (no effect).
	// Density multipliers thin instances out (deterministic acceptance); scale multipliers shrink them.
	std::vector<float> slope_density, slope_scale, height_density, height_scale;
	float height_curve_from = 0.f, height_curve_to = 100.f;

	std::vector<AvoidRule> avoid;
	std::vector<AttractRule> attract; // D9
	bool ignore_soft_rules = false; // D2: soft avoid rules act like hard ones (full size, full density)
	bool use_raster = false; // dense layers: O(1) exclusion lookups
	float raster_res = 0.5f; // metres per texel

	// D7: a layer of an earlier TerrainScatter node, rebuilt here only so this node's rules can see it. It is placed
	// exactly as that node places it (same seed, same rules) but never emitted (never written by this node).
	bool emit = true;
	// D7: such a layer lives inside the earlier node's volumes, not this scene's: it brings its own masks.
	bool has_own_masks = false;
	std::shared_ptr<const Mask> own_region; // null = everywhere (that node scatters the whole terrain)
	std::vector<std::shared_ptr<const Mask>> own_holes;
	// Hole and protect areas limited to some layers: the ones that apply to this layer, on top of the scene's.
	std::vector<std::shared_ptr<const Mask>> holes, protect;
	float protect_keep(float x, float z) const {
		float p = 0.f;
		for (const auto &m : protect) p = std::max(p, m->sample(x, z));
		return 1.f - p;
	}

	TerrainInfluence influence; // F1
	GroundPaint paint; // D2
	bool see_paint = false; // D2: this layer's texture filters see the paint of layers placed before it (same node)
	int path_rule = 0; // D3: 0 avoid paths (thin and shrink toward them), 1 ignore, 2 only on paths, 3 only near paths
	float path_distance = 3.f; // D3 "near": metres from the path's edge
	// 1.1 a layer of a TerrainPath's own profile: one spot every path_spacing metres of that path's centre line,
	// path_offset metres beyond its edge (fences, tree rows, lamp posts) instead of the density grid. Sides: 0 both,
	// 1 left, 2 right (of the path's direction, first point to last), 3 on the centre line. Facing: 0 random, 1 along
	// the path (local +Z), 2 toward the path, 3 away from it; yaw_random spreads around it, path_yaw_offset turns it
	// (radians). path_start: metres to the first spot. path_alternate (sides 0): the right side's spots stand half way
	// between the left's. `along` is the path (null: an ordinary layer).
	std::shared_ptr<const PathDef> along;
	float path_spacing = 4.f, path_offset = 0.5f, path_offset_random = 0.f, path_jitter = 0.f, path_yaw_offset = 0.f, path_start = 0.f;
	int path_sides = 0, path_facing = 1;
	bool path_alternate = false;
	// path_fill: the density grid over the path's area instead of rows (density, clumps, attract rules as anywhere else).
	// Area: 0 the path itself, 1 its verges (path_verge metres beyond each edge), 2 both; path_sides 1 / 2: only that half.
	// strip: the path's area to look spots up in (make_strip), shared by the layers of the path.
	bool path_fill = false;
	int path_fill_area = 0;
	float path_verge = 2.f;
	std::shared_ptr<const PathStrip> strip;
	// path_zone: spots only in these parts of the path. along_on: per side (left, right, centre line) from, to, from, to ...
	// as shares of its length, in order.
	std::string path_zone;
	bool along_zoned = false;
	std::vector<float> along_on[3];
	bool in_zone(int p_side, float p_share) const {
		if (!along_zoned) return true;
		const std::vector<float> &v = along_on[p_side];
		return (std::upper_bound(v.begin(), v.end(), p_share) - v.begin()) & 1; // inside a part: an odd number of ends before it
	}
	bool along_paths() const { return (bool)along; }
	// how far from the path's centre line a spot can stand (m)
	float along_reach() const {
		if (!along) return 0.f;
		if (path_fill) return along->max_hw + (path_fill_area != 0 ? std::max(0.f, path_verge) : 0.f);
		return path_sides == 3 ? 0.f : along->max_hw + std::fabs(path_offset) + std::fabs(path_offset_random);
	}
	void make_strip() {
		if (along && path_fill) strip = std::make_shared<PathStrip>(along, along_reach());
	}
	// path_fill: whether (x, z) is in the area to fill (zones included). r_edge: metres to the nearest edge of that area.
	bool in_fill(float x, float z, PathSpot &r_spot, float &r_edge) const {
		if (!strip || !strip->find(x, z, r_spot)) return false;
		const PathSpot &p = r_spot;
		const float out = p.d - p.hw; // beyond the path's edge
		if (path_fill_area == 0) r_edge = -out;
		else if (path_fill_area == 1) r_edge = std::min(out, path_verge - out);
		else r_edge = path_verge - out;
		if (r_edge < 0.f) return false;
		if ((path_sides == 1 && p.side < 0.f) || (path_sides == 2 && p.side > 0.f)) return false;
		return in_zone(out <= 0.f ? 2 : p.side > 0.f ? 0 : 1, p.s / std::max(1e-6f, along->length()));
	}
	std::vector<std::shared_ptr<const Footprint>> footprints; // F1: ground outline per mesh slot (null = circle)
	float outline_extent = 0.f; // mesh units: furthest outline point of any footprint (0 = no outline)
	// Phase 4 A3: the whole mesh seen from above per mesh slot (ground paint shape Crown; null = circle), and its reach
	std::vector<std::shared_ptr<const Footprint>> crowns;
	float crown_extent = 0.f;

	// N1 clumps: part of the plants grow in groups around clump centres (a jittered grid clump_spacing apart). The
	// average density stays `density`; it is moved from between the clumps into them. 0 amount = off.
	float clump_amount = 0.f; // 0..1: share of the density that goes into clumps
	float clump_radius = 3.f; // m
	float clump_spacing = 15.f; // m between clump centres (on average)
	float clump_size_random = 0.5f; // 0..1: each clump is up to this much smaller
	float clump_falloff = 0.5f; // 0 = even inside the clump, 1 = dense centre thinning out to the edge
	float clump_center_scale = 0.f; // plants in a clump's middle are up to this much bigger (0.5 = +50 %)
	float clump_shape_noise = 0.f; // 0..1: outlines wobble (lobed, stretched) instead of round
	float clump_count_random = 0.f; // 0..1: how many plants each clump gets varies (many sparse, few packed)
	// N2 sizes
	float scale_skew = 0.f; // 0..1: 0 = sizes evenly between scale_min and scale_max, more = many small, few large
	float spacing_by_size = 0.f; // 0..1: min_spacing shrinks for small instances (the larger of a pair decides)
	// N3 light. canopy: this layer shades later layers within canopy * instance scale (m), 0 = casts no shade.
	float canopy = 0.f;
	int light = 0; // 0 any, 1 sun (thins out in shade), 2 shade (only in shade)
	float light_strength = 1.f;
	int aspect = 0; // 0 any, 1 slopes facing the sun, 2 slopes facing away
	float aspect_strength = 1.f;
	float sun_azimuth = 3.14159265f; // radians clockwise from north (-Z): pi = the sun is in the south (+Z)
	// N4 moisture: from the ground's shape (hollows wet, ridges dry) and rivers, within moisture_range metres
	int moisture = 0; // 0 any, 1 wet, 2 dry
	float moisture_strength = 1.f;
	float moisture_range = 15.f;
	// N5 edges of the area: distance from its outline
	int edge = 0; // 0 anywhere, 1 near the edge, 2 away from the edge
	float edge_band = 10.f; // m
	float edge_strength = 1.f;
	float edge_lean = 0.f; // radians: lean outward (toward the open side) near the edge, fading over edge_band
	// N6: 0 random yaw, 1 local +Z points downhill, 2 +Z across the slope (yaw_random spreads around it)
	int slope_orient = 0;
	// W1 wind: the instance colour's A (see pack_wind_slots); R, G, B stay the brightness. Off = A stays 1 as before.
	bool wind_on = false;
	float wind_a = 1.f;
	// S2: set when other layers need this layer's instances (rules, mounds, shade): its results per cell are shared
	// through Scene::cache under this key, which covers everything they depend on (see chain keys). 0 = not shared.
	uint64_t cache_key = 0;

	bool clumps_on() const { return clump_amount > 0.f && clump_radius > 0.f && clump_spacing > 0.f; }
	// N1: the densest a clump gets, relative to the average (the smallest clump, at its centre)
	float clump_peak() const {
		if (!clumps_on()) return 1.f;
		const float rmin = clump_radius * std::max(0.05f, 1.f - std::min(1.f, std::max(0.f, clump_size_random)));
		const float shape = 1.f - (2.f / 3.f) * std::min(1.f, std::max(0.f, clump_falloff));
		const float packed = 1.f + 2.f * std::min(1.f, std::max(0.f, clump_count_random)); // the fullest clump: 3x
		return packed * clump_spacing * clump_spacing / (3.14159265f * rmin * rmin * shape);
	}
	// N1: candidates come from a grid this much denser, the clump density brings them back to the average
	float clump_grid() const {
		if (!clumps_on()) return 1.f;
		const float a = std::min(1.f, clump_amount);
		return std::max(1.f, std::min(32.f, (1.f - a) + a * 1.25f * clump_peak()));
	}
	// the largest scale an instance can have (N1 clumps make the middle bigger)
	float scale_peak() const { return scale_max * (clumps_on() ? 1.f + std::max(0.f, clump_center_scale) : 1.f); }
	// N3-N5: needs the per-candidate pass (nature_ok)
	bool has_nature() const { return light != 0 || aspect != 0 || moisture != 0 || edge != 0; }

	// derived
	float max_radius() const { return footprint * scale_peak(); }
	float influence_reach() const {
		if (!influence.enabled) return 0.f;
		return shape_reach(influence.shape, influence.offset, influence.falloff, influence.noise_amount);
	}
	float paint_reach() const {
		if (!paint.enabled) return 0.f;
		return shape_reach(paint.shape, paint.offset, paint.falloff, paint.noise_amount);
	}
	float shape_reach(int p_shape, float p_offset, float p_falloff, float p_noise) const {
		const float sh = p_shape == 1 && outline_extent > 0.f ? outline_extent : p_shape == 2 && crown_extent > 0.f ? crown_extent : footprint;
		return (sh + std::max(0.f, p_offset) + std::max(0.f, p_falloff)) * scale_peak() + std::max(0.f, p_noise);
	}
	bool changes_ground() const { return emit && (influence.enabled || paint.enabled); }
	bool rule_is_soft(const AvoidRule &a) const { return a.soft && !ignore_soft_rules; }
	bool has_hard_rules() const {
		for (const AvoidRule &a : avoid)
			if (!rule_is_soft(a)) return true;
		return false;
	}
	bool has_soft_rules() const {
		for (const AvoidRule &a : avoid)
			if (rule_is_soft(a)) return true;
		return false;
	}
	// D9: attraction can make a layer denser than its density, so candidates come from a denser grid and the
	// acceptance probability brings them back down (far from targets: exactly `density` again).
	float grid_multiplier() const {
		float g = 1.f;
		if (along_paths() && !path_fill) return g; // 1.1: spots come from the paths, not from a denser grid
		for (const AttractRule &a : attract) g = std::max(g, a.strength);
		return g;
	}
};

// N1: the clump field at (x, z): density multiplier (1 on average over the terrain) and scale multiplier (bigger toward
// a clump's middle). Each clump centre's kernel integrates to clump_spacing^2, one centre per clump_spacing^2: the
// average stays exactly 1, so turning clumps on moves plants into groups without changing how many there are.
inline void clump_at(const LayerParams &L, float x, float z, float &r_density, float &r_scale) {
	const float S = L.clump_spacing, R = L.clump_radius;
	const float rr = std::min(1.f, std::max(0.f, L.clump_size_random)), f = std::min(1.f, std::max(0.f, L.clump_falloff));
	const float shape = 1.f - (2.f / 3.f) * f; // integral of the kernel over the unit disc / pi
	const float sn = std::min(1.f, std::max(0.f, L.clump_shape_noise)), cr = std::min(1.f, std::max(0.f, L.clump_count_random));
	// a wobbly outline r(1 + sn n(angle)) covers (1 + 0.19 sn^2) times the disc's area on average (n's mean square)
	const float area = 1.f + 0.19f * sn * sn;
	const uint64_t seed = L.seed ^ 0xC1A3B5D7ull;
	const int reach = (int)std::ceil(R * (1.f + sn) / S) + 1;
	const int ci = (int)std::floor(x / S), cj = (int)std::floor(z / S);
	float c = 0.f, tbest = 2.f;
	for (int dj = -reach; dj <= reach; dj++)
		for (int di = -reach; di <= reach; di++) {
			const uint64_t h = hash_i(seed, ci + di, cj + dj);
			const float r = R * (1.f - rr * u01(h, 2));
			if (r <= 1e-3f) continue;
			const float dx = x - (float(ci + di) + u01(h, 0)) * S, dz = z - (float(cj + dj) + u01(h, 1)) * S;
			const float d2 = dx * dx + dz * dz;
			float re = r; // the clump's radius in this direction
			if (sn > 0.f && d2 < r * r * (1.f + sn) * (1.f + sn)) {
				// three harmonics with this clump's own phases: 2 stretches it, 3 and 5 make lobes. n in -1..1.
				const float a = std::atan2(dz, dx);
				const float n = 0.5f * std::sin(2.f * a + 6.2831853f * u01(h, 4)) + 0.3f * std::sin(3.f * a + 6.2831853f * u01(h, 5)) +
						0.2f * std::sin(5.f * a + 6.2831853f * u01(h, 6));
				re = r * std::max(0.05f, 1.f + sn * n);
			}
			if (d2 >= re * re) continue;
			const float t = std::sqrt(d2) / re, q = 1.f - t * t;
			// each clump's share of plants: 1 on average; with count_random 3u^2 (mean 1): many sparse, a few packed
			const float u = u01(h, 3);
			const float w = (1.f - cr) + cr * 3.f * u * u;
			c += w * ((1.f - f) + f * q * q) * S * S / (3.14159265f * r * r * shape * area);
			tbest = std::min(tbest, t);
		}
	const float a = std::min(1.f, std::max(0.f, L.clump_amount));
	r_density = (1.f - a) + a * c;
	r_scale = tbest < 1.f ? 1.f + std::max(0.f, L.clump_center_scale) * (1.f - smoothstep(0.f, 1.f, tbest)) : 1.f;
}

// S2: clump_at over a whole rectangle. Each clump centre's hashes (position, radius, phases, share) are worked out once
// instead of once per candidate; the sums run in the same order with the same expressions, so results are bit-identical.
struct ClumpTable {
	struct Centre {
		float px, pz, r, p4, p5, p6, w;
	};
	int i0 = 0, j0 = 0, ni = 0, nj = 0, reach = 0;
	std::vector<Centre> c;
	// per TILE x TILE m tile of the rectangle: the centres whose widest outline (r x (1 + shape noise)) reaches it, in
	// the order the full loop visits them (rows, then columns). The others can only be skipped there, so leaving them
	// out changes nothing. Packed: tile t's centres are list[start[t] .. start[t + 1]).
	static constexpr float TILE = 2.f;
	float tx0 = 0.f, tz0 = 0.f;
	int tw = 0, th = 0;
	std::vector<int> start, list;
	// per tile: the most sample() can return there (every listed clump at full strength). A candidate whose draw fails
	// against it fails against the real value too, so it is rejected without evaluating the field.
	std::vector<float> ceiling;
	float upper(float x, float z) const {
		const int tx = std::min(tw - 1, std::max(0, (int)std::floor((x - tx0) / TILE)));
		const int ty = std::min(th - 1, std::max(0, (int)std::floor((z - tz0) / TILE)));
		return ceiling[(size_t)ty * tw + tx];
	}

	void build(const LayerParams &L, float x0, float z0, float x1, float z1) {
		const float S = L.clump_spacing, R = L.clump_radius;
		const float rr = std::min(1.f, std::max(0.f, L.clump_size_random));
		const float sn = std::min(1.f, std::max(0.f, L.clump_shape_noise)), cr = std::min(1.f, std::max(0.f, L.clump_count_random));
		const uint64_t seed = L.seed ^ 0xC1A3B5D7ull;
		reach = (int)std::ceil(R * (1.f + sn) / S) + 1;
		i0 = (int)std::floor(x0 / S) - reach;
		j0 = (int)std::floor(z0 / S) - reach;
		ni = (int)std::floor(x1 / S) + reach - i0 + 1;
		nj = (int)std::floor(z1 / S) + reach - j0 + 1;
		c.resize((size_t)ni * nj);
		for (int j = 0; j < nj; j++)
			for (int i = 0; i < ni; i++) {
				const uint64_t h = hash_i(seed, i0 + i, j0 + j);
				Centre &e = c[(size_t)j * ni + i];
				e.r = R * (1.f - rr * u01(h, 2));
				e.px = (float(i0 + i) + u01(h, 0)) * S;
				e.pz = (float(j0 + j) + u01(h, 1)) * S;
				e.p4 = 6.2831853f * u01(h, 4);
				e.p5 = 6.2831853f * u01(h, 5);
				e.p6 = 6.2831853f * u01(h, 6);
				const float u = u01(h, 3);
				e.w = (1.f - cr) + cr * 3.f * u * u;
			}
		tx0 = x0;
		tz0 = z0;
		tw = std::max(1, (int)std::ceil((x1 - x0) / TILE));
		th = std::max(1, (int)std::ceil((z1 - z0) / TILE));
		start.assign((size_t)tw * th + 1, 0);
		list.clear();
		std::vector<int> near_;
		for (int ty = 0; ty < th; ty++)
			for (int tx = 0; tx < tw; tx++) {
				start[(size_t)ty * tw + tx] = (int)list.size();
				const float ax = tx0 + tx * TILE, az = tz0 + ty * TILE, bx = ax + TILE, bz = az + TILE;
				for (int k = 0; k < (int)c.size(); k++) { // c is in row order already
					const Centre &e = c[k];
					if (e.r <= 1e-3f) continue;
					const float bound = e.r * (1.f + sn) * 1.001f + 1e-3f; // the outline never reaches further (|n| <= 1)
					const float dx = std::max({ ax - e.px, 0.f, e.px - bx }), dz = std::max({ az - e.pz, 0.f, e.pz - bz });
					if (dx * dx + dz * dz < bound * bound) list.push_back(k);
				}
			}
		start[(size_t)tw * th] = (int)list.size();
		// each term of sample()'s sum is at most its value at the clump's middle (q = 1); float rounding keeps that order
		const float f = std::min(1.f, std::max(0.f, L.clump_falloff));
		const float shape = 1.f - (2.f / 3.f) * f;
		const float area = 1.f + 0.19f * sn * sn;
		const float a = std::min(1.f, std::max(0.f, L.clump_amount));
		ceiling.resize((size_t)tw * th);
		for (size_t t = 0; t < ceiling.size(); t++) {
			float cs = 0.f;
			for (int q = start[t]; q < start[t + 1]; q++) {
				const Centre &e = c[list[q]];
				cs += e.w * ((1.f - f) + f) * S * S / (3.14159265f * e.r * e.r * shape * area);
			}
			ceiling[t] = ((1.f - a) + a * cs) * 1.0001f + 1e-6f; // a hair above, never below
		}
	}
	// the same as clump_at(L, x, z, ...) for (x, z) inside the rectangle given to build
	void sample(const LayerParams &L, float x, float z, float &r_density, float &r_scale) const {
		const float S = L.clump_spacing;
		const float f = std::min(1.f, std::max(0.f, L.clump_falloff));
		const float shape = 1.f - (2.f / 3.f) * f;
		const float sn = std::min(1.f, std::max(0.f, L.clump_shape_noise));
		const float area = 1.f + 0.19f * sn * sn;
		const int ci = (int)std::floor(x / S), cj = (int)std::floor(z / S);
		float cs = 0.f, tbest = 2.f;
		const int tx = std::min(tw - 1, std::max(0, (int)std::floor((x - tx0) / TILE)));
		const int ty = std::min(th - 1, std::max(0, (int)std::floor((z - tz0) / TILE)));
		const size_t tile = (size_t)ty * tw + tx;
		for (int qi = start[tile]; qi < start[tile + 1]; qi++) {
			const int k = list[qi];
			const int di = (i0 + k % ni) - ci, dj = (j0 + k / ni) - cj;
			if (di < -reach || di > reach || dj < -reach || dj > reach) continue; // outside the window clump_at looks at
			const Centre &e = c[k];
				const float r = e.r;
				if (r <= 1e-3f) continue;
				const float dx = x - e.px, dz = z - e.pz;
				const float d2 = dx * dx + dz * dz;
				float re = r;
				if (sn > 0.f && d2 < r * r * (1.f + sn) * (1.f + sn)) {
					const float a = std::atan2(dz, dx);
					const float n = 0.5f * std::sin(2.f * a + e.p4) + 0.3f * std::sin(3.f * a + e.p5) + 0.2f * std::sin(5.f * a + e.p6);
					re = r * std::max(0.05f, 1.f + sn * n);
				}
				if (d2 >= re * re) continue;
				const float t = std::sqrt(d2) / re, q = 1.f - t * t;
				cs += e.w * ((1.f - f) + f * q * q) * S * S / (3.14159265f * r * r * shape * area);
				tbest = std::min(tbest, t);
			}
		const float a = std::min(1.f, std::max(0.f, L.clump_amount));
		r_density = (1.f - a) + a * cs;
		r_scale = tbest < 1.f ? 1.f + std::max(0.f, L.clump_center_scale) * (1.f - smoothstep(0.f, 1.f, tbest)) : 1.f;
	}
};

// W1 wind in the instance colour. A wind instance carries its brightness in R, G and B (as without wind) and
// A = -(1 + area slot + 256 x layer slot): which row of the wind table (scatter_wind.gdshaderinc, global shader parameter
// scatter_wind_table) holds its area's wind (direction, strength, speed, gusts) and its layer's amounts. The values
// themselves live only in that table, so changing them updates the running wind without re-scattering. A negative A
// marks wind (every A here is an exact integer in a float); an instance without wind has A = 1.
constexpr int WIND_AREA_SLOTS = 256;
constexpr int WIND_LAYER_SLOTS = 512;
inline float pack_wind_slots(int p_area, int p_layer) {
	const int a = p_area < 0 ? 0 : (p_area >= WIND_AREA_SLOTS ? WIND_AREA_SLOTS - 1 : p_area);
	const int l = p_layer < 0 ? 0 : (p_layer >= WIND_LAYER_SLOTS ? WIND_LAYER_SLOTS - 1 : p_layer);
	return -(1.f + (float)(a + WIND_AREA_SLOTS * l));
}
// the shader's decoding, for tests
inline bool unpack_wind_slots(float p_a, int &r_area, int &r_layer) {
	if (!(p_a < -0.5f)) return false;
	const uint32_t p = (uint32_t)(-p_a) - 1u;
	r_area = (int)(p % WIND_AREA_SLOTS);
	r_layer = (int)(p / WIND_AREA_SLOTS);
	return true;
}

struct Instance {
	float ox, oy, oz; // output origin (world, after sink)
	float gx, gz; // ground position used for overlap tests
	float b[9]; // basis columns: x(3) y(3) z(3), includes scale
	float color; // brightness multiplier
	int mesh_slot; // index into layer.mesh_ids
	float r; // scaled footprint radius
	float rank; // blue-noise rank
	float gy; // F1: ground height at (gx, gz) the instance was placed on (flatten levels to it)
};

inline float lut_sample(const std::vector<float> &p_lut, float p_t); // below

// F1 / D2: distance (m) from an instance's shape (object outline or footprint circle) to (x, z), edge noise included.
// False when (x, z) is beyond p_bound (scaled with the instance). s = the instance's scale.
inline bool shape_distance(const LayerParams &L, const Instance &o, int p_shape, float x, float z, float p_noise, float p_noise_scale,
		uint64_t p_seed, float p_bound, float &r_d, float &r_s) {
	r_s = L.footprint > 1e-6f ? o.r / L.footprint : 1.f;
	const float wx = x - o.gx, wz = z - o.gz;
	const float d2 = wx * wx + wz * wz;
	const float reach = p_bound * (r_s / std::max(1e-6f, L.scale_peak())) + std::max(0.f, p_noise);
	if (d2 >= reach * reach) return false; // cheap circle test first
	const Footprint *fp = nullptr;
	if (p_shape == 1 && o.mesh_slot >= 0 && o.mesh_slot < (int)L.footprints.size()) fp = L.footprints[o.mesh_slot].get();
	if (p_shape == 2 && o.mesh_slot >= 0 && o.mesh_slot < (int)L.crowns.size()) fp = L.crowns[o.mesh_slot].get(); // A3
	if (fp) {
		// into the mesh's own XZ plane: inverse of the basis' XZ part (yaw, scale, a little tilt)
		const float a = o.b[0], b = o.b[6], c = o.b[2], e = o.b[8];
		const float det = a * e - b * c;
		if (std::fabs(det) < 1e-12f) return false;
		const float lx = (e * wx - b * wz) / det, lz = (-c * wx + a * wz) / det;
		r_d = fp->distance(lx, lz) * std::sqrt(std::fabs(det));
	} else {
		r_d = std::sqrt(d2) - o.r;
	}
	if (p_noise > 0.f) {
		const float ns = std::max(0.05f, p_noise_scale);
		r_d -= p_noise * (2.f * value_noise(p_seed ^ 0x51ED27ull, x / ns, z / ns) - 1.f);
	}
	return true;
}

inline uint64_t instance_hash(const Instance &o, uint64_t p_seed) {
	uint32_t bx, bz;
	std::memcpy(&bx, &o.gx, 4);
	std::memcpy(&bz, &o.gz, 4);
	return hash_i(p_seed, bx, bz, 31);
}

// Mounds take the highest, dips the deepest value (overlaps do not pile up); flatten pulls toward the base height of the
// instance with the strongest flatten at that point.
struct InflAcc {
	float pos = 0.f, neg = 0.f;
	float fw = 0.f, ft = 0.f; // flatten weight and target height (absolute)
	bool any() const { return pos != 0.f || neg != 0.f || fw > 0.f; }
	// height change at a point whose terrain (without these changes) is p_base
	float result(float p_base) const {
		const float h = pos + neg;
		return fw > 0.f ? h + (ft - p_base - h) * fw : h;
	}
};

// p_keep: 0..1, what the layer's own protect areas leave of it
inline void influence_add(const LayerParams &L, const Instance &o, float x, float z, InflAcc &r, float p_keep = 1.f) {
	const TerrainInfluence &t = L.influence;
	float d, s;
	if (!shape_distance(L, o, t.shape, x, z, t.noise_amount, t.noise_scale, t.seed, L.influence_reach(), d, s)) return;
	const uint64_t ih = instance_hash(o, t.seed);
	const float ks = 1.f - std::min(1.f, std::max(0.f, t.size_random)) * u01(ih, 0);
	const float kh = 1.f - std::min(1.f, std::max(0.f, t.height_random)) * u01(ih, 1);
	const float R = t.offset * s * ks, F = std::max(0.f, t.falloff) * s * ks;
	const float a = t.type == 3 ? R - F : R, b = t.type == 3 ? R : R + F; // sink: the fade lies inside the shape
	if (d >= b) return;
	float v;
	if (b - a <= 1e-6f) v = d < a ? 1.f : 0.f;
	else {
		const float tt = std::min(1.f, std::max(0.f, (d - a) / (b - a)));
		v = t.profile.empty() ? 1.f - tt * tt * (3.f - 2.f * tt) : lut_sample(t.profile, tt);
	}
	if (v <= 0.f) return;
	if (t.type == 2) { // flatten: the strongest one wins
		const float w = v * std::min(1.f, std::max(0.f, t.height)) * kh * p_keep;
		if (w > r.fw) {
			r.fw = w;
			r.ft = o.gy;
		}
		return;
	}
	float h = t.height * s * kh * p_keep;
	if (t.bumpiness > 0.f) {
		const float ns = std::max(0.05f, t.noise_scale);
		h *= std::max(0.f, 1.f + t.bumpiness * (2.f * value_noise(t.seed ^ 0xB0B5ull, x / ns + 17.3f, z / ns - 9.1f) - 1.f));
	}
	if (t.type == 0) r.pos = std::max(r.pos, h * v);
	else r.neg = std::min(r.neg, -h * v);
}

// F1: height change of a mound or dip (not flatten) of one instance at (x, z). For tests and tools.
inline float influence_value(const LayerParams &L, const Instance &o, float x, float z) {
	InflAcc a;
	influence_add(L, o, x, z, a);
	return a.pos + a.neg;
}

// D2: the strongest paint at a point; the texture is picked from the winning layer's mix. clear_under removes the paint
// of other layers inside the outline of a clearing instance.
struct PaintAcc {
	float w = 0.f;
	const LayerParams *src = nullptr;
	const LayerParams *cleared_by = nullptr;
	float clear_w = 0.f;
	// texture id and blend at (x, z), or tex -1
	void result(float x, float z, int &r_tex, float &r_blend) const {
		r_tex = -1;
		r_blend = 0.f;
		float w_ = w;
		if (cleared_by && cleared_by != src) w_ *= 1.f - clear_w;
		if (!src || w_ < 1.f / 255.f) return;
		const GroundPaint &p = src->paint;
		if (p.blend_noise > 0.f) {
			const float bs = std::max(0.05f, 0.5f * p.noise_scale);
			w_ *= 1.f - std::min(1.f, p.blend_noise) * value_noise(p.seed ^ 0xB1E4Dull, x / bs, z / bs);
			if (w_ < 1.f / 255.f) return;
		}
		float total = 0.f;
		for (int i = 0; i < p.count; i++) total += std::max(0.f, p.weights[i]);
		if (total <= 0.f) return;
		const float ms = std::max(0.05f, p.mix_scale);
		// two noise layers averaged look less blobby; stretched to cover 0..1 evenly enough
		float n = 0.5f * (value_noise(p.seed ^ 0x3C0FFEEull, x / ms, z / ms) + value_noise(p.seed ^ 0xD1CEull, x / (ms * 0.43f) + 3.1f, z / (ms * 0.43f) - 7.7f));
		n = std::min(0.9999f, std::max(0.f, (n - 0.5f) * 1.8f + 0.5f));
		float acc = 0.f;
		for (int i = 0; i < p.count; i++) {
			acc += std::max(0.f, p.weights[i]) / total;
			if (n < acc || i == p.count - 1) {
				r_tex = p.ids[i];
				break;
			}
		}
		r_blend = w_;
	}
};

inline void paint_add(const LayerParams &L, const Instance &o, float x, float z, PaintAcc &r, float p_keep = 1.f) {
	const GroundPaint &p = L.paint;
	float d, s;
	if (!shape_distance(L, o, p.shape, x, z, p.noise_amount, p.noise_scale, p.seed, L.paint_reach(), d, s)) return;
	if (p.clear_under && d < 0.f) {
		const float cw = std::min(1.f, -d / std::max(1e-3f, 0.25f * s)) * p_keep; // full inside, soft over the last 25 cm
		if (cw > r.clear_w) {
			r.clear_w = cw;
			r.cleared_by = &L;
		}
	}
	const float R = p.offset * s, F = std::max(0.f, p.falloff) * s;
	if (d >= R + F) return;
	const float v = F > 0.f ? 1.f - smoothstep(R, R + F, d) : (d < R ? 1.f : 0.f);
	const float cap = std::min(1.f, std::max(0.f, p.strength));
	const float w = v * cap * p_keep;
	if (p.add_up && r.src == &L) { // A3: crowns of one layer that overlap add up, like a forest floor
		r.w = std::min(cap * p_keep, r.w + w);
		return;
	}
	if (w > r.w) {
		r.w = w;
		r.src = &L;
	}
}

// ---------------------------------------------------------------- S2: shared layer results
// A layer's instances in a cell are a pure function of its parameters, the parameters of the layers before it and the
// scene (terrain, areas, paths). Keyed by a hash of all of that, they can be shared between cells, batches and edits:
// a change to a later layer finds the earlier layers' results here instead of placing them again. Thread-safe.
struct LayerCache {
	using Ptr = std::shared_ptr<const std::vector<Instance>>;
	struct Key {
		uint64_t chain;
		int cx, cz;
		bool operator==(const Key &o) const { return chain == o.chain && cx == o.cx && cz == o.cz; }
	};
	struct KeyHash {
		size_t operator()(const Key &k) const { return (size_t)hash_i(k.chain, k.cx, k.cz); }
	};
	size_t max_instances = 3000000; // about 230 MB; over it, results of settings no longer in use go, then all

	Ptr get(uint64_t p_chain, int cx, int cz) {
		std::lock_guard<std::mutex> l(mutex);
		auto it = map.find({ p_chain, cx, cz });
		if (it == map.end()) return nullptr;
		hits++;
		return it->second;
	}
	void put(uint64_t p_chain, int cx, int cz, const Ptr &p_value) {
		std::lock_guard<std::mutex> l(mutex);
		misses++;
		if (instances + p_value->size() > max_instances) {
			trim_locked();
			if (instances + p_value->size() > max_instances) {
				map.clear();
				instances = 0;
			}
		}
		if (map.emplace(Key{ p_chain, cx, cz }, p_value).second) instances += p_value->size();
	}
	// Keys still in use (the latest snapshots'); the rest is dropped when the cache runs full.
	void set_live(int p_slot, const std::set<uint64_t> &p_keys) {
		std::lock_guard<std::mutex> l(mutex);
		if (p_slot >= (int)live.size()) live.resize(p_slot + 1);
		live[p_slot] = p_keys;
	}
	void clear() {
		std::lock_guard<std::mutex> l(mutex);
		map.clear();
		instances = 0;
	}
	size_t size_instances() {
		std::lock_guard<std::mutex> l(mutex);
		return instances;
	}
	uint64_t hits = 0, misses = 0;

private:
	std::mutex mutex;
	std::unordered_map<Key, Ptr, KeyHash> map;
	size_t instances = 0;
	std::vector<std::set<uint64_t>> live;
	void trim_locked() {
		for (auto it = map.begin(); it != map.end();) {
			bool keep = false;
			for (const auto &s : live) keep = keep || s.count(it->first.chain);
			if (keep) {
				++it;
				continue;
			}
			instances -= it->second->size();
			it = map.erase(it);
		}
	}
};

// S2: content hashes for the cache keys (FNV-style over 8-byte words; collisions would need 2^32 different settings).
struct Hasher {
	uint64_t h = 0xCBF29CE484222325ull;
	void word(uint64_t v) { h = splitmix64(h ^ v); }
	void bytes(const void *p_data, size_t p_size) {
		const uint8_t *b = static_cast<const uint8_t *>(p_data);
		uint64_t acc = h ^ (uint64_t)p_size;
		size_t i = 0;
		for (; i + 8 <= p_size; i += 8) {
			uint64_t v;
			std::memcpy(&v, b + i, 8);
			acc = (acc ^ v) * 0x100000001B3ull;
			acc ^= acc >> 29;
		}
		uint64_t tail = 0;
		if (i < p_size) std::memcpy(&tail, b + i, p_size - i);
		h = splitmix64(acc ^ tail);
	}
	void f(float v) {
		uint32_t u;
		std::memcpy(&u, &v, 4);
		word(u);
	}
	void i(int64_t v) { word((uint64_t)v); }
	template <typename T>
	void vec(const std::vector<T> &v) {
		word(v.size());
		if (!v.empty()) bytes(v.data(), v.size() * sizeof(T));
	}
	void str(const std::string &v) { bytes(v.data(), v.size()); }
};

inline void hash_mask(Hasher &r, const Mask *m) {
	if (!m) {
		r.word(0x6D61736B30ull);
		return;
	}
	if (!m->content_hash) { // masks are shared between snapshots: hash the texels once
		Hasher c;
		c.f(m->x0);
		c.f(m->z0);
		c.f(m->res);
		c.i(m->w);
		c.i(m->h);
		c.vec(m->v);
		c.vec(m->dist);
		if (m->cut != 1.f || m->scale_in != 1.f) { // P1 (only when set, so the keys of older masks stay)
			c.f(m->cut);
			c.f(m->scale_in);
		}
		m->content_hash = c.h | 1;
	}
	r.word(m->content_hash);
}

// Everything one path carves, paints and asks of the layers (built: PathField::build).
inline void hash_path(Hasher &r, const PathDef &d) {
	r.vec(d.s); // PathSample is plain floats
	r.i(d.carve);
	r.i(d.river);
	r.f(d.depth);
	r.vec(d.bank);
	r.f(d.bank_slope);
	r.f(d.slope_reach);
	if (!d.banks.empty()) { // points with their own bank angle or shoulder: only then in the key
		r.word(0x62616e6b73ull);
		r.vec(d.banks); // plain floats
	}
	if (d.wall_reach > 0.f) { // laid-back walls (0.9.0): only paths they change get a new key
		r.f(d.wall_reach);
		r.f(d.wall_m);
		r.f(d.wall_t0);
	}
	if (d.flat > 0.f) { // under a road mesh's edges (0.10.0)
		r.word(0x666c6174ull);
		r.f(d.flat);
	}
	r.f(d.step_reach);
	r.bytes(d.center_tex, sizeof(d.center_tex));
	r.i(d.n_center);
	r.bytes(d.shoulder_tex, sizeof(d.shoulder_tex));
	r.i(d.n_shoulder);
	r.bytes(d.side_tex, sizeof(d.side_tex));
	r.i(d.n_side);
	r.f(d.side_strength);
	r.f(d.side_slope);
	r.f(d.side_width);
	r.f(d.side_noise);
	r.f(d.side_noise_scale);
	r.f(d.side_height);
	r.f(d.paint_strength);
	r.f(d.shoulder_strength);
	r.f(d.center_falloff);
	r.f(d.edge_noise);
	r.f(d.noise_scale);
	r.f(d.blend_noise);
	r.f(d.mix_scale);
	r.f(d.clearance);
	r.f(d.edge_density);
	r.f(d.edge_scale);
	r.f(d.wetness);
	r.f(d.wet_reach);
	r.word(d.seed);
	if (d.loop) r.word(0x6c6f6f70ull);
	r.word(d.layer_rules.size());
	for (const PathLayerRule &lr : d.layer_rules) {
		r.word(lr.layer.size());
		r.bytes(lr.layer.data(), lr.layer.size());
		r.i(lr.mode);
		r.f(lr.range);
		r.f(lr.falloff);
	}
}

inline void hash_paths(Hasher &r, const PathField *p_paths) {
	if (!p_paths) {
		r.word(0x7061746830ull);
		return;
	}
	r.word(p_paths->paths.size());
	for (const PathDef &d : p_paths->paths) hash_path(r, d);
}

// What a region's maps hold, never 0. The hole bit alone (see sample, region_at) is all a layer without a texture filter
// reads of the control words.
inline uint64_t region_height_hash(const float *p_h, size_t p_n) {
	Hasher r;
	r.bytes(p_h, p_n * sizeof(float));
	return r.h ? r.h : 1;
}
inline uint64_t region_control_hash(const uint32_t *p_c, size_t p_n) {
	Hasher r;
	r.bytes(p_c, p_n * sizeof(uint32_t));
	return r.h ? r.h : 1;
}
inline uint64_t region_hole_hash(const uint32_t *p_c, size_t p_n) {
	Hasher r;
	for (size_t i = 0; i < p_n; i++)
		if (p_c[i] & 4u) r.word(i);
	return r.h ? r.h : 1;
}

// Every region's heights and control words, in key order (the map's order is not stable). A region that carries its hashes
// is not read again: on a big terrain most regions are the ones the last snapshot had.
// p_textures false: the heights and the hole bit only, which is all a layer without a texture filter reads (sample takes the
// texture fields too, but only texture filters look at them). Texture rules rewrite those fields on every edit, so
// layers without a texture filter keep their cache keys across rule edits.
inline uint64_t hash_terrain(const TerrainView &t, bool p_textures = true) {
	std::vector<uint64_t> keys;
	for (const auto &kv : t.regions) keys.push_back(kv.first);
	std::sort(keys.begin(), keys.end());
	Hasher r;
	r.i(t.region_size);
	r.f(t.vertex_spacing);
	r.i(p_textures ? 1 : 0);
	const size_t n = (size_t)t.region_size * t.region_size;
	for (uint64_t k : keys) {
		const RegionView &rv = t.regions.at(k);
		r.word(k);
		if (rv.height) r.word(rv.height_hash ? rv.height_hash : region_height_hash(rv.height, n));
		if (!rv.control) continue;
		if (p_textures) r.word(rv.control_hash ? rv.control_hash : region_control_hash(rv.control, n));
		else r.word(rv.hole_hash ? rv.hole_hash : region_hole_hash(rv.control, n));
	}
	return r.h;
}

// Everything in a layer's parameters that changes where its instances go (not cache_key itself). Masks by content.
inline uint64_t hash_layer(const LayerParams &L) {
	Hasher r;
	r.str(L.name);
	r.vec(L.mesh_ids);
	r.vec(L.mesh_weights);
	r.word(L.seed);
	for (float v : { L.density, L.min_spacing, L.footprint, L.scale_min, L.scale_max, L.y_scale_variation, L.yaw_random, L.tilt_max,
				 L.align_to_normal, L.sink, L.color_variation, L.slope_min, L.slope_max, L.height_min, L.height_max, L.tex_min_weight,
				 L.noise_freq, L.noise_threshold, L.noise_softness, L.height_curve_from, L.height_curve_to, L.raster_res,
				 L.path_distance, L.outline_extent, L.clump_amount, L.clump_radius, L.clump_spacing, L.clump_size_random,
				 L.clump_falloff, L.clump_center_scale, L.clump_shape_noise, L.clump_count_random, L.scale_skew, L.spacing_by_size,
				 L.canopy, L.light_strength, L.aspect_strength, L.sun_azimuth, L.moisture_strength, L.moisture_range, L.edge_band,
				 L.edge_strength, L.edge_lean })
		r.f(v);
	for (int v : { (int)L.noise_enabled, L.noise_octaves, (int)L.ignore_soft_rules, (int)L.use_raster, (int)L.emit, (int)L.has_own_masks,
				 (int)L.see_paint, L.path_rule, L.light, L.aspect, L.moisture, L.edge, L.slope_orient })
		r.i(v);
	if (L.along_paths()) { // 1.1: only for layers along a path, so every other layer keeps its key
		for (float v : { L.path_spacing, L.path_offset, L.path_offset_random, L.path_jitter, L.path_yaw_offset }) r.f(v);
		r.i(L.path_sides);
		r.i(L.path_facing);
		if (L.path_start != 0.f) r.f(L.path_start), r.word(0x7374617274ull); // (only when used: other layers keep their key)
		if (L.path_alternate && L.path_sides == 0) r.word(0x616c746e74ull);
		r.vec(L.along->s); // the path's centre line (PathSample is plain floats)
		r.word(L.along->seed);
		if (L.along->loop) r.word(0x6c6f6f70ull);
		if (L.path_fill) { // (only when used: rows keep their key)
			r.word(0x66696c6cull);
			r.i(L.path_fill_area);
			r.f(L.path_fill_area != 0 ? L.path_verge : 0.f);
		}
		if (L.along_zoned) {
			r.word(0x7a6f6e65ull);
			for (const std::vector<float> &v : L.along_on) {
				r.word(v.size());
				r.vec(v);
			}
		}
	}
	if (L.sink_slope > 0.f) r.f(L.sink_slope), r.word(0x73696e6b736cull); // only when used: other layers keep their key
	if (L.wind_on) { // W1: only when on, so the keys of every layer without wind stay as they were
		r.i(1);
		r.f(L.wind_a); // the table slots only: the wind's values are read live from the table
	}
	r.vec(L.allowed_tex);
	r.vec(L.forbidden_tex);
	r.word(L.rule_masks.size());
	for (const RuleMaskRef &m : L.rule_masks) { // what the masks hold is in the cache key's chain (assign_cache_keys)
		r.i(m.group);
		r.i(m.exclude ? 1 : 0);
		r.f(m.min_weight);
	}
	r.vec(L.slope_density);
	r.vec(L.slope_scale);
	r.vec(L.height_density);
	r.vec(L.height_scale);
	r.word(L.avoid.size());
	for (const AvoidRule &a : L.avoid) {
		r.i(a.layer);
		r.f(a.distance);
		r.i(a.soft);
		r.f(a.hard_core);
		r.f(a.falloff);
		r.f(a.scale_at_edge);
		r.f(a.density_at_edge);
		r.vec(a.falloff_lut);
		r.vec(a.only_mesh_ids);
	}
	r.word(L.attract.size());
	for (const AttractRule &a : L.attract) {
		r.i(a.layer);
		r.f(a.max_distance);
		r.f(a.min_distance);
		r.i(a.scale_with_target);
		r.i(a.only_near);
		r.f(a.strength);
		r.f(a.softness);
		r.vec(a.falloff_lut);
		r.i(a.orient);
		r.f(a.inherit_scale);
		r.vec(a.only_mesh_ids);
	}
	const TerrainInfluence &ti = L.influence;
	r.i(ti.enabled);
	if (ti.enabled) {
		r.i(ti.type);
		r.i(ti.shape);
		for (float v : { ti.height, ti.offset, ti.falloff, ti.height_random, ti.size_random, ti.noise_amount, ti.noise_scale, ti.bumpiness })
			r.f(v);
		r.vec(ti.profile);
		r.i(ti.sit);
		r.word(ti.seed);
	}
	const GroundPaint &gp = L.paint;
	r.i(gp.enabled);
	if (gp.enabled) {
		r.i(gp.count);
		r.bytes(gp.ids, sizeof(gp.ids));
		r.bytes(gp.weights, sizeof(gp.weights));
		r.i(gp.shape);
		for (float v : { gp.offset, gp.falloff, gp.strength, gp.noise_amount, gp.noise_scale, gp.mix_scale, gp.blend_noise })
			r.f(v);
		r.i(gp.clear_under);
		r.i(gp.add_up);
		r.word(gp.seed);
	}
	r.word(L.footprints.size());
	for (const auto &fp : L.footprints) {
		r.i(fp ? fp->n : -1);
		if (fp) {
			r.f(fp->x0);
			r.f(fp->z0);
			r.f(fp->cell);
			r.f(fp->extent);
			r.vec(fp->d);
		}
	}
	r.word(L.crowns.size()); // A3
	for (const auto &fp : L.crowns) {
		r.i(fp ? fp->n : -1);
		if (fp) {
			r.f(fp->x0);
			r.f(fp->z0);
			r.f(fp->cell);
			r.f(fp->extent);
			r.vec(fp->d);
		}
	}
	r.f(L.crown_extent);
	hash_mask(r, L.own_region.get());
	r.word(L.own_holes.size());
	for (const auto &m : L.own_holes) hash_mask(r, m.get());
	r.word(L.holes.size());
	for (const auto &m : L.holes) hash_mask(r, m.get());
	r.word(L.protect.size());
	for (const auto &m : L.protect) hash_mask(r, m.get());
	return r.h;
}

struct CellResult {
	int cx = 0, cz = 0;
	std::vector<std::vector<Instance>> per_layer; // [layer] -> instances emitted by this cell
};

struct Scene {
	std::vector<LayerParams> layers; // sorted: index 0 = highest priority
	const TerrainView *terrain = nullptr; // not owned
	std::shared_ptr<const Mask> region; // optional: only scatter inside (null = everywhere)
	std::vector<std::shared_ptr<const Mask>> holes; // optional: never scatter inside
	// D5: protect-terrain areas (of every node on the terrain). Terrain changes are multiplied by 1 - mask there.
	std::vector<std::shared_ptr<const Mask>> protect;
	// D3: paths the layers react to (this node's and earlier nodes'), null = none
	std::shared_ptr<const PathField> paths;
	// S2: shared results of the layers other layers need (null = none). Layers opt in through LayerParams::cache_key.
	std::shared_ptr<LayerCache> cache;
	// where the texture rules show, for layers with rule masks (null = nowhere)
	std::shared_ptr<const RuleMaskView> rule_masks;
	float cell_size() const { return 32.f * terrain->vertex_spacing; }
	bool has_influence() const {
		for (const LayerParams &L : layers)
			if (L.emit && L.influence.enabled) return true;
		return false;
	}
	bool has_paint() const {
		for (const LayerParams &L : layers)
			if (L.emit && L.paint.enabled) return true;
		return false;
	}
	float protect_factor(float x, float z) const {
		float p = 0.f;
		for (const auto &m : protect) p = std::max(p, m->sample(x, z));
		return p;
	}
};

// D4: linear lookup in an evenly sampled table of multipliers over t = 0..1. Empty = 1. Result clamped to 0..1.
inline float lut_sample(const std::vector<float> &p_lut, float p_t) {
	if (p_lut.empty()) return 1.f;
	if (p_lut.size() == 1) return std::min(1.f, std::max(0.f, p_lut[0]));
	const float t = std::min(1.f, std::max(0.f, p_t)) * (float)(p_lut.size() - 1);
	const size_t i = std::min((size_t)t, p_lut.size() - 2);
	const float f = t - (float)i;
	const float v = p_lut[i] + (p_lut[i + 1] - p_lut[i]) * f;
	return std::min(1.f, std::max(0.f, v));
}
inline float slope_degrees(const TerrainSample &ts) {
	return std::acos(std::min(1.f, std::max(-1.f, ts.ny))) * (180.f / 3.14159265f);
}
inline float height_t(const LayerParams &L, float y) {
	const float span = L.height_curve_to - L.height_curve_from;
	return span > 1e-6f ? (y - L.height_curve_from) / span : 0.f;
}
// D4: scale multiplier of a candidate from its ground (slope and height)
inline float env_scale(const LayerParams &L, const TerrainSample &ts) {
	if (L.slope_scale.empty() && L.height_scale.empty()) return ts.env_mul;
	return lut_sample(L.slope_scale, slope_degrees(ts) / 90.f) * lut_sample(L.height_scale, height_t(L, ts.y)) * ts.env_mul;
}

// F1 / D2: what one cell changes in the terrain: heights (delta) and textures (tex -1 = no paint).
struct CellGround {
	std::vector<InflAcc> height;
	std::vector<PaintAcc> paint;
	CellGround() : height(DeltaStore::PIXELS), paint(DeltaStore::PIXELS) {}
};

// Turns the accumulated changes of all scenes into what is written, with the protect areas (D5) masked out. Flatten
// needs the terrain the node starts from (scene.terrain).
inline void finish_cell_ground(const Scene &p_scene, int cx, int cz, const CellGround &p_g, float *r_delta, int *r_tex, float *r_blend) {
	const int n = DeltaStore::N;
	const float vs = p_scene.terrain->vertex_spacing;
	TerrainView::Cursor cur;
	for (int j = 0; j < n; j++)
		for (int i = 0; i < n; i++) {
			const int k = j * n + i;
			const float x = (cx * n + i) * vs, z = (cz * n + j) * vs;
			const float keep = p_scene.protect.empty() ? 1.f : 1.f - p_scene.protect_factor(x, z);
			float h = 0.f;
			if (p_g.height[k].any()) {
				float base = 0.f;
				if (p_g.height[k].fw > 0.f && !p_scene.terrain->vertex_height(cx * n + i, cz * n + j, base, cur)) base = p_g.height[k].ft; // no data: nothing to level
				h = p_g.height[k].result(base) * keep;
			}
			r_delta[k] = h;
			int tex;
			float bl;
			p_g.paint[k].result(x, z, tex, bl);
			bl *= keep;
			r_tex[k] = bl >= 1.f / 255.f ? tex : -1;
			r_blend[k] = r_tex[k] >= 0 ? bl : 0.f;
		}
}

// ---------------------------------------------------------------- generator
class CellGenerator {
public:
	explicit CellGenerator(const Scene &p_scene) :
			scene(p_scene) {}

	// All instances emitted by cell (cx, cz) for every layer.
	CellResult generate(int cx, int cz) {
		CellResult res;
		res.cx = cx;
		res.cz = cz;
		res.per_layer.resize(scene.layers.size());
		if (scene.region) {
			const float cs = scene.cell_size();
			if (!scene.region->intersects(cx * cs, cz * cs, (cx + 1) * cs, (cz + 1) * cs)) return res; // untouched cell
		}
		for (size_t i = 0; i < scene.layers.size(); i++) {
			if (!scene.layers[i].emit) continue; // D7: obstacle-only layer of an earlier node
			res.per_layer[i] = placed((int)i, cx, cz); // copy out of memo
		}
		return res;
	}

	// F1 / D2: this scene's terrain changes for cell (cx, cz), 32 x 32 pixels (row-major, pixel (i, j) at world
	// ((cx*32+i)*spacing, (cz*32+j)*spacing)). Accumulates, so several scenes (volumes) combine the same way instances
	// of one scene do. Protect masks are applied in finish_cell_ground.
	void cell_ground(int cx, int cz, CellGround &r_g) {
		const int n = DeltaStore::N;
		const float vs = scene.terrain->vertex_spacing;
		const float x0 = cx * n * vs, z0 = cz * n * vs, x1 = x0 + n * vs, z1 = z0 + n * vs;
		if (scene.region) { // nothing of this scene can reach a cell far from its volume
			float reach = 0.f;
			for (const LayerParams &L : scene.layers)
				if (L.emit) reach = std::max({ reach, L.influence_reach(), L.paint_reach() });
			if (!scene.region->intersects(x0 - reach, z0 - reach, x1 + reach, z1 + reach)) return;
		}
		std::vector<Infl> infl;
		influences_near((int)scene.layers.size(), x0, z0, x1, z1, infl, true);
		if (infl.empty()) return;
		for (int j = 0; j < n; j++)
			for (int i = 0; i < n; i++) {
				const float x = (cx * n + i) * vs, z = (cz * n + j) * vs;
				const int k = j * n + i;
				for (const Infl &f : infl) {
					const float keep = f.L->protect_keep(x, z);
					if (keep <= 0.f) continue;
					if (f.L->influence.enabled) influence_add(*f.L, *f.o, x, z, r_g.height[k], keep);
					if (f.L->paint.enabled) paint_add(*f.L, *f.o, x, z, r_g.paint[k], keep);
				}
			}
	}

private:
	const Scene &scene;
	TerrainView::Cursor cursor;
	std::map<std::tuple<int, int, int>, LayerCache::Ptr> memo;

	struct Cand {
		float x, z;
		uint64_t h;
		float rank;
		TerrainSample ts;
		float mul = 1.f; // D2 / D9: scale multiplier from soft avoid and inherit_scale
		bool has_yaw = false; // D9 orient: base yaw toward / away from the target
		float yaw = 0.f;
	};

	// Candidates of a layer in [x0,x1) x [z0,z1) from the global jittered grid. fn(x, z, hash, clump scale multiplier).
	// N1: with clumps the grid is denser and each candidate is kept by the clump density there.
	template <typename F>
	void for_each_candidate(const LayerParams &L, float x0, float z0, float x1, float z1, F &&fn) {
		const bool clumps = L.clumps_on();
		const float cg = L.clump_grid();
		float step = 1.f / std::sqrt(std::max(L.density * L.grid_multiplier() * cg, 1e-6f));
		long long i0 = (long long)std::floor(x0 / step), i1 = (long long)std::floor(x1 / step);
		long long j0 = (long long)std::floor(z0 / step), j1 = (long long)std::floor(z1 / step);
		ClumpTable clump_tab; // S2: clump centres once per call, not once per candidate
		if (clumps) clump_tab.build(L, x0, z0, x1, z1);
		for (long long j = j0; j <= j1; j++) {
			for (long long i = i0; i <= i1; i++) {
				uint64_t h = hash_i(L.seed, i, j);
				float x = (float(i) + u01(h, 0)) * step;
				float z = (float(j) + u01(h, 1)) * step;
				if (x < x0 || x >= x1 || z < z0 || z >= z1) continue;
				float cm = 1.f;
				if (clumps) {
					float cd;
					if (u01(h, 16) * cg >= clump_tab.upper(x, z)) continue; // S2: fails below the ceiling too
					clump_tab.sample(L, x, z, cd, cm);
					if (u01(h, 16) * cg >= cd) continue;
				}
				fn(x, z, h, cm);
			}
		}
	}

	// 1.1: spots of a layer along its path (LayerParams::along) in [x0,x1) x [z0,z1). Spot k sits at start + k * spacing
	// along the centre line (moved by jitter; the right side half a spacing on when they alternate), on each chosen side,
	// path_offset beyond the edge. A spot belongs to the segment its unjittered distance falls in, so every spot is
	// visited once and neighbouring cells agree.
	// fn(x, z, hash, has_yaw, yaw).
	template <typename F>
	void for_each_path_spot(const LayerParams &L, float x0, float z0, float x1, float z1, F &&fn) {
		if (!L.along) return;
		const PathDef &P = *L.along;
		if (P.s.size() < 2 || P.arc.size() != P.s.size()) return;
		float sp = std::max(0.1f, L.path_spacing);
		long long once = 0; // a closed path: so many spots, evenly all the way round, and none twice at its seam
		if (P.loop) {
			once = std::max(1ll, (long long)std::llround(P.length() / sp));
			sp = P.length() / (float)once;
		}
		const float jit = std::min(1.f, std::max(0.f, L.path_jitter));
		const float lat = L.along_reach() + 0.5f * jit * sp + 1.f; // furthest a spot can lie from its segment
		const bool centre = L.path_sides == 3, alternate = L.path_alternate && L.path_sides == 0;
		const float start = std::max(0.f, L.path_start);
		const uint64_t base = hash_i(L.seed, (int64_t)(P.seed >> 1), 0, 0xA1);
		for (int i = 0; i + 1 < (int)P.s.size(); i++) {
			const PathSample &a = P.s[i], &b = P.s[i + 1];
			if (std::max(a.x, b.x) + lat < x0 || std::min(a.x, b.x) - lat >= x1 || std::max(a.z, b.z) + lat < z0 || std::min(a.z, b.z) - lat >= z1) continue;
			const bool last = i + 2 == (int)P.arc.size();
			const float sa = P.arc[i], sb = P.arc[i + 1];
			for (int row = 0; row < (alternate ? 2 : 1); row++) { // alternating: the left side's spots, then the right's
				float shift = start + (row ? 0.5f * sp : 0.f);
				if (once) shift = std::fmod(shift, sp); // (evenly all the way round: a whole spacing further is the same)
				// (moved spots: from one too early, s0 itself says which segment has it, as rounding may differ)
				for (long long k = std::max(0ll, shift > 0.f ? (long long)std::floor((sa - shift) / sp) - 1 : (long long)std::ceil(sa / sp - 1e-6f));; k++) {
					const float s0 = shift + (float)k * sp;
					if (shift > 0.f && s0 < sa) continue;
					if (last ? s0 > sb + 1e-4f : s0 >= sb) break;
					if (once && k >= once) break;
					const uint64_t hk = hash_i(base, k, 0);
					float s = s0 + (u01(hk, 20) - 0.5f) * jit * sp;
					if (once) s -= P.length() * std::floor(s / P.length());
					s = std::min(P.length(), std::max(0.f, s));
					float cx, cz, hw, dx, dz;
					P.at_arc(s, cx, cz, hw, dx, dz);
					const float nx = dz, nz = -dx; // left of the direction (Y up)
					for (int side = 0; side < 2; side++) {
						if (alternate && side != row) continue;
						float sgn; // +1 left, -1 right, 0 on the centre line
						if (centre) {
							if (side) break;
							sgn = 0.f;
						} else if (L.path_sides == 1) {
							if (side) break;
							sgn = 1.f;
						} else if (L.path_sides == 2) {
							if (side) break;
							sgn = -1.f;
						} else sgn = side ? -1.f : 1.f;
						if (!L.in_zone(centre ? 2 : sgn > 0.f ? 0 : 1, s / std::max(1e-6f, P.length()))) continue;
						const uint64_t h = hash_i(base, k, side + 1);
						const float d = sgn == 0.f ? 0.f : hw + L.path_offset + L.path_offset_random * (u01(h, 21) * 2.f - 1.f);
						const float x = cx + nx * sgn * d, z = cz + nz * sgn * d;
						if (x < x0 || x >= x1 || z < z0 || z >= z1) continue;
						float fx = dx, fz = dz; // the way local +Z should point
						if (L.path_facing == 2 && sgn != 0.f) { fx = -nx * sgn; fz = -nz * sgn; }
						else if (L.path_facing == 3 && sgn != 0.f) { fx = nx * sgn; fz = nz * sgn; }
						fn(x, z, h, L.path_facing != 0, std::atan2(-fx, fz) + L.path_yaw_offset); // yaw 0 = local +Z along world +Z (finalize)
					}
				}
			}
		}
	}

	// Spots of a layer that fills its path's area: the density grid, where it lies in that area.
	// fn(x, z, hash, clump scale multiplier, has_yaw, yaw).
	template <typename F>
	void for_each_fill_spot(const LayerParams &L, float x0, float z0, float x1, float z1, F &&fn) {
		if (!L.strip) return;
		const Mask *region = L.has_own_masks ? L.own_region.get() : scene.region.get();
		if (region && !region->intersects(x0, z0, x1, z1)) return;
		for_each_candidate(L, x0, z0, x1, z1, [&](float x, float z, uint64_t h, float cm) {
			if (region && region->sample(x, z) <= 0.f) return; // cheap: most of a cell isn't on the path
			PathSpot p;
			float edge;
			if (!L.in_fill(x, z, p, edge)) return;
			float fx = p.dx, fz = p.dz; // the way local +Z should point
			if (L.path_facing == 2) { fx = -p.dz * p.side; fz = p.dx * p.side; }
			else if (L.path_facing == 3) { fx = p.dz * p.side; fz = -p.dx * p.side; }
			fn(x, z, h, cm, L.path_facing != 0, std::atan2(-fx, fz) + L.path_yaw_offset);
		});
	}

	// Candidates of the layer in the rect: from the density grid, or (1.1) along its path.
	// fn(x, z, hash, clump scale multiplier, has_yaw, yaw).
	template <typename F>
	void for_each_source(const LayerParams &L, float x0, float z0, float x1, float z1, F &&fn) {
		if (L.along_paths()) {
			if (L.path_fill) return for_each_fill_spot(L, x0, z0, x1, z1, fn);
			for_each_path_spot(L, x0, z0, x1, z1, [&](float x, float z, uint64_t h, bool hy, float yaw) { fn(x, z, h, 1.f, hy, yaw); });
			return;
		}
		for_each_candidate(L, x0, z0, x1, z1, [&](float x, float z, uint64_t h, float cm) { fn(x, z, h, cm, false, 0.f); });
	}

	struct Infl {
		const Instance *o;
		const LayerParams *L;
	};
	// F1 / D2: instances of the emitted layers placed before layer p_below (all layers: p_below = size) whose mound,
	// dip, flatten or paint reaches the rect. Paint only when p_paint (layers that see paint, and the writer).
	void influences_near(int p_below, float x0, float z0, float x1, float z1, std::vector<Infl> &r_out, bool p_paint) {
		for (int j = 0; j < p_below && j < (int)scene.layers.size(); j++) {
			const LayerParams &T = scene.layers[j];
			if (!T.emit) continue;
			const float reach = std::max(T.influence_reach(), p_paint ? T.paint_reach() : 0.f);
			if (reach <= 0.f) continue;
			std::vector<const Instance *> tmp;
			obstacles_near(j, x0, z0, x1, z1, reach, tmp);
			for (const Instance *o : tmp) r_out.push_back({ o, &T });
		}
	}
	float influence_height(const std::vector<Infl> &p_infl, float x, float z, float p_base) const {
		InflAcc a;
		for (const Infl &f : p_infl)
			if (f.L->influence.enabled) influence_add(*f.L, *f.o, x, z, a, f.L->protect_keep(x, z));
		if (!a.any()) return 0.f;
		const float h = a.result(p_base);
		return scene.protect.empty() ? h : h * (1.f - scene.protect_factor(x, z));
	}

	// D3: what a layer does near paths. Each path uses its own rule for the layer (PathDef::layer_rules), or else the
	// layer's path_rule. Avoid: nothing on the path, thinner and smaller toward it (the path's clearance, edge_density,
	// edge_scale). Keep away: nothing within range of the edge, back to full over falloff. Near / Grow near: only close
	// to the edge, densest there. Only on: on the path itself. A layer some path grows near or only on (or whose own rule
	// is Near or Only on) is "restricted": it grows only where a path wants it, less wherever another keeps it away.
	struct LayerPaths {
		bool restricted = false, any_rule = false;
		std::vector<int> rule; // per path: index into its layer_rules, -1 = the layer's own rule
	};
	std::vector<PathHit> path_tmp;
	std::unordered_map<const LayerParams *, LayerPaths> path_layers;
	const LayerParams *last_layer = nullptr; // candidates come layer by layer: skip the map lookup for the same one
	const LayerPaths *last_paths = nullptr;
	const LayerPaths &layer_paths(const LayerParams &L) {
		if (&L == last_layer) return *last_paths;
		last_layer = &L;
		auto it = path_layers.find(&L);
		if (it != path_layers.end()) return *(last_paths = &it->second);
		LayerPaths &lp = path_layers[&L];
		last_paths = &lp;
		lp.restricted = L.path_rule == 2 || L.path_rule == 3;
		for (const PathDef &P : scene.paths->paths) {
			const int k = P.rule_for(L.name);
			lp.rule.push_back(k);
			if (k < 0) continue;
			lp.any_rule = true;
			const int m = P.layer_rules[k].mode;
			if (m == PATH_GROW_NEAR || m == PATH_ONLY_ON) lp.restricted = true;
		}
		return lp;
	}
	bool path_ok(const LayerParams &L, float x, float z, uint64_t h, float &r_scale) {
		const LayerPaths &lp = layer_paths(L);
		if (L.path_rule == 1 && !lp.any_rule && !L.along_paths()) return true;
		scene.paths->query(x, z, path_tmp);
		if (L.along_paths()) { // 1.1: a spot may stand on its own path; other paths it crosses keep it off their bed
			float dens = 1.f;
			for (const PathHit &e : path_tmp) {
				const PathDef &Q = scene.paths->paths[e.path];
				if (Q.seed == L.along->seed && !Q.s.empty() && !L.along->s.empty() && std::fabs(Q.s[0].x - L.along->s[0].x) < 0.01f &&
						std::fabs(Q.s[0].z - L.along->s[0].z) < 0.01f)
					continue; // its own path (same name, same start)
				const PathDef &P = scene.paths->paths[e.path];
				const float edge = e.d - e.hw;
				const int k = e.path < (int)lp.rule.size() ? lp.rule[e.path] : -1;
				const int m = k >= 0 ? P.layer_rules[k].mode : -1;
				if (m == PATH_IGNORE) continue;
				if (m == PATH_KEEP_AWAY) {
					const PathLayerRule &R = P.layer_rules[k];
					const float a = std::max(0.f, R.range), t = smoothstep(a, a + std::max(0.f, R.falloff), edge);
					if (edge < 0.f || t <= 0.f) return false;
					dens = std::min(dens, t);
				} else if (edge < 0.f) return false;
			}
			return dens >= 1.f || u01(h, 14) < dens;
		}
		float dens = 1.f, want = 0.f; // want: the most any path wants a restricted layer here
		for (const PathHit &e : path_tmp) {
			const PathDef &P = scene.paths->paths[e.path];
			const float edge = e.d - e.hw;
			const int k = e.path < (int)lp.rule.size() ? lp.rule[e.path] : -1;
			if (k >= 0) {
				const PathLayerRule &R = P.layer_rules[k];
				const float a = std::max(0.f, R.range), b = a + std::max(0.f, R.falloff);
				switch (R.mode) {
					case PATH_KEEP_AWAY: {
						if (edge < 0.f) return false;
						const float t = smoothstep(a, b, edge);
						if (t <= 0.f) return false;
						dens = std::min(dens, t);
						r_scale = std::min(r_scale, P.edge_scale + (1.f - P.edge_scale) * t);
					} break;
					case PATH_GROW_NEAR:
						if (edge >= 0.f) want = std::max(want, 1.f - smoothstep(a, b, edge));
						break;
					case PATH_ONLY_ON:
						if (edge < 0.f) want = 1.f;
						break;
					default: break; // ignore
				}
				continue;
			}
			if (L.path_rule == 2) {
				if (edge < 0.f) want = 1.f;
			} else if (L.path_rule == 3) {
				if (edge >= 0.f && edge < L.path_distance) want = std::max(want, 1.f - smoothstep(0.f, std::max(1e-3f, L.path_distance), edge));
			} else if (L.path_rule == 0) {
				if (edge < 0.f) return false;
				const float t = smoothstep(0.f, std::max(1e-3f, e.sh + P.clearance), edge);
				dens = std::min(dens, P.edge_density + (1.f - P.edge_density) * t);
				r_scale = std::min(r_scale, P.edge_scale + (1.f - P.edge_scale) * t);
			}
		}
		if (lp.restricted) {
			if (want <= 0.f) return false;
			dens *= want;
		}
		return dens >= 1.f || u01(h, 14) < dens;
	}

	bool terrain_ok(const LayerParams &L, float x, float z, uint64_t h, TerrainSample &ts, const std::vector<Infl> *p_infl = nullptr) {
		// volume mask first: cheap O(1), rejects most points outside the shape
		float f = 1.f;
		const std::shared_ptr<const Mask> &region = L.has_own_masks ? L.own_region : scene.region;
		const std::vector<std::shared_ptr<const Mask>> &holes = L.has_own_masks ? L.own_holes : scene.holes;
		if (region) {
			f = region->sample(x, z);
			if (f <= 0.f) return false;
		}
		float hole_scale = 1.f; // P1: a hole's perimeter can make what still grows there smaller
		auto cut_by = [&](const Mask &hm) {
			const float s = hm.sample(x, z);
			f *= 1.f - hm.cut * s;
			if (hm.scale_in != 1.f) hole_scale *= 1.f + (hm.scale_in - 1.f) * s;
		};
		for (const auto &hm : holes) {
			cut_by(*hm);
			if (f <= 0.f) return false;
		}
		for (const auto &hm : L.holes) {
			cut_by(*hm);
			if (f <= 0.f) return false;
		}
		if (f < 1.f && u01(h, 11) >= f) return false; // soft edge: thin out density
		float path_scale = 1.f;
		if (scene.paths && !path_ok(L, x, z, h, path_scale)) return false; // D3 (and the paths' own layer rules)
		if (!sample_terrain(*scene.terrain, x, z, ts, cursor)) return false;
		ts.env_mul = path_scale * hole_scale;
		if (p_infl && !p_infl->empty()) { // F1: stands on the mounds of earlier layers, D6: and leans with them
			const float h0 = influence_height(*p_infl, x, z, ts.y);
			if (h0 != 0.f) {
				const float e = 0.25f * scene.terrain->vertex_spacing;
				const float dhx = (influence_height(*p_infl, x + e, z, ts.y) - influence_height(*p_infl, x - e, z, ts.y)) / (2.f * e);
				const float dhz = (influence_height(*p_infl, x, z + e, ts.y) - influence_height(*p_infl, x, z - e, ts.y)) / (2.f * e);
				const float gx = -ts.nx / ts.ny + dhx, gz = -ts.nz / ts.ny + dhz; // terrain slope + mound slope
				const float inv = 1.f / std::sqrt(gx * gx + 1.f + gz * gz);
				ts.nx = -gx * inv;
				ts.ny = inv;
				ts.nz = -gz * inv;
			}
			ts.y += h0;
			if (L.see_paint) { // D2: the texture filters see the paint of earlier layers
				PaintAcc pa;
				for (const Infl &f : *p_infl)
					if (f.L->paint.enabled) paint_add(*f.L, *f.o, x, z, pa, f.L->protect_keep(x, z));
				int tex;
				float bl;
				pa.result(x, z, tex, bl);
				if (tex >= 0 && !scene.protect.empty()) bl *= 1.f - scene.protect_factor(x, z);
				if (tex >= 0 && bl >= 1.f / 255.f) {
					if (ts.overlay == tex) ts.blend = std::max(ts.blend, bl);
					else {
						ts.overlay = tex;
						ts.blend = bl;
					}
				}
			}
		}
		if (ts.y < L.height_min || ts.y > L.height_max) return false;
		float slope = std::acos(std::min(1.f, std::max(-1.f, ts.ny))) * (180.f / 3.14159265f);
		if (slope < L.slope_min || slope > L.slope_max) return false;
		if (!L.allowed_tex.empty() || !L.forbidden_tex.empty()) {
			float wb = ts.base == ts.overlay ? 1.f : 1.f - ts.blend;
			float wo = ts.base == ts.overlay ? 0.f : ts.blend;
			auto weight = [&](int id) { return (ts.base == id ? wb : 0.f) + (ts.overlay == id ? wo : 0.f); };
			for (int id : L.forbidden_tex)
				if (weight(id) >= L.tex_min_weight * 0.5f) return false; // forbidden is stricter
			if (!L.allowed_tex.empty()) {
				bool ok = false;
				for (int id : L.allowed_tex)
					if (weight(id) >= L.tex_min_weight) { ok = true; break; }
				if (!ok) return false;
			}
		}
		if (!L.rule_masks.empty()) { // texture rule masks: density follows how much the rules show here
			float only = -1.f, keep = 1.f;
			for (const RuleMaskRef &m : L.rule_masks) {
				float w = scene.rule_masks ? scene.rule_masks->sample(x, z, m.group) : 0.f;
				if (w < m.min_weight) w = 0.f;
				if (m.exclude) keep *= 1.f - w;
				else only = std::max(only, w); // several "only here" masks: any of them
			}
			if (only >= 0.f) keep *= only;
			if (keep <= 0.f || (keep < 1.f && u01(h, 22) >= keep)) return false;
		}
		if (!L.slope_density.empty() || !L.height_density.empty()) { // D4: soft fade by slope / height
			const float m = lut_sample(L.slope_density, slope / 90.f) * lut_sample(L.height_density, height_t(L, ts.y));
			if (u01(h, 12) >= m) return false;
		}
		if (L.noise_enabled) {
			float n = fbm(L.seed ^ 0x6A09E667ull, x * L.noise_freq, z * L.noise_freq, L.noise_octaves);
			float m = smoothstep(L.noise_threshold - L.noise_softness, L.noise_threshold + L.noise_softness, n);
			if (u01(h, 2) >= m) return false;
		}
		return true;
	}

	// N3-N5: shade, slope facing, moisture and the area's edge thin the layer out (one acceptance draw for all of them).
	// N5: metres from (x, z) to the outline of the area the layer grows in: its area's, or its path's when it fills that.
	// -1: no outline.
	float outline_distance(const LayerParams &L, float x, float z) const {
		if (L.along_paths() && L.path_fill) {
			PathSpot p;
			float edge;
			return L.in_fill(x, z, p, edge) ? edge : 0.f;
		}
		const Mask *reg = L.has_own_masks ? L.own_region.get() : scene.region.get();
		return reg ? reg->distance(x, z) : -1.f;
	}
	bool nature_ok(const LayerParams &L, const Cand &c, const std::vector<Infl> &p_casters) {
		float m = 1.f;
		auto apply = [&](float p_fit, float p_strength) { // p_fit: 1 = ideal spot, 0 = unsuitable
			m *= 1.f - std::min(1.f, std::max(0.f, p_strength)) * (1.f - std::min(1.f, std::max(0.f, p_fit)));
		};
		if (L.light != 0) {
			const float sh = shade_at(c.x, c.z, p_casters);
			apply(L.light == 1 ? 1.f - sh : sh, L.light_strength);
		}
		if (L.aspect != 0) {
			// horizontal part of the ground's normal toward the sun: > 0 the slope faces the sun. Flat ground fits both.
			const float a = c.ts.nx * std::sin(L.sun_azimuth) - c.ts.nz * std::cos(L.sun_azimuth);
			apply(L.aspect == 1 ? 1.f + 3.f * a : 1.f - 3.f * a, L.aspect_strength);
		}
		if (L.moisture != 0) {
			const float w = wetness(c.x, c.z, std::max(1.f, L.moisture_range));
			apply(L.moisture == 1 ? smoothstep(0.35f, 0.75f, w) : 1.f - smoothstep(0.45f, 0.85f, w), L.moisture_strength);
		}
		if (L.edge != 0) {
			const float d = outline_distance(L, c.x, c.z);
			if (d >= 0.f) {
				const float t = smoothstep(0.f, std::max(0.1f, L.edge_band), d); // 0 at the outline, 1 deep inside
				apply(L.edge == 1 ? 1.f - t : t, L.edge_strength);
			}
		}
		return m >= 1.f || u01(c.h, 15) < m;
	}

	// N3: 0 open sky .. 1 under the canopies (overlapping canopies darken further)
	float shade_at(float x, float z, const std::vector<Infl> &p_casters) const {
		float lit = 1.f;
		for (const Infl &f : p_casters) {
			const float s = f.L->footprint > 1e-6f ? f.o->r / f.L->footprint : 1.f;
			const float R = f.L->canopy * s;
			const float dx = f.o->gx - x, dz = f.o->gz - z, d2 = dx * dx + dz * dz;
			if (d2 >= R * R) continue;
			lit *= 1.f - (1.f - smoothstep(0.6f * R, R, std::sqrt(d2)));
		}
		return 1.f - lit;
	}

	// N4: 0 dry .. 1 wet. A coarse grid of nodes on world-aligned positions (so neighbouring cells agree), bilinear
	// between them. Each node: how far the ground lies below its surroundings within the range (hollows are wet, ridges
	// dry, flat ground 0.5), and how close a river's channel is.
	std::unordered_map<uint64_t, float> wet_memo;
	float wet_node(int ix, int iz, float g, float R) {
		const uint64_t key = hash_i((uint64_t)std::lround(R * 10.f), ix, iz, 41);
		auto it = wet_memo.find(key);
		if (it != wet_memo.end()) return it->second;
		const float x = ix * g, z = iz * g;
		float w = 0.5f;
		TerrainSample ts;
		if (sample_terrain(*scene.terrain, x, z, ts, cursor)) {
			const float h0 = ts.y;
			float sum = 0.f;
			int n = 0;
			for (int ring = 0; ring < 2; ring++)
				for (int k = 0; k < 8; k++) {
					const float a = 0.785398f * (k + 0.5f * ring), r = ring ? R : 0.5f * R;
					TerrainSample q;
					if (sample_terrain(*scene.terrain, x + r * std::cos(a), z + r * std::sin(a), q, cursor)) {
						sum += q.y;
						n++;
					}
				}
			if (n > 0) w = 0.5f + 0.5f * std::min(1.f, std::max(-1.f, (sum / n - h0) / (0.15f * R)));
		}
		if (scene.paths) {
			const float d = scene.paths->river_edge_distance(x, z, R);
			if (d < R) w = std::max(w, 1.f - smoothstep(0.f, R, std::max(0.f, d)));
		}
		wet_memo.emplace(key, w);
		return w;
	}
	float wetness(float x, float z, float R) {
		const float g = std::min(8.f, std::max(0.5f, R / 8.f));
		const float fx = x / g, fz = z / g;
		const int ix = (int)std::floor(fx), iz = (int)std::floor(fz);
		const float tx = fx - ix, tz = fz - iz;
		const float a = wet_node(ix, iz, g, R), b = wet_node(ix + 1, iz, g, R);
		const float c = wet_node(ix, iz + 1, g, R), d = wet_node(ix + 1, iz + 1, g, R);
		return (a + (b - a) * tx) * (1.f - tz) + (c + (d - c) * tx) * tz;
	}

	// Instances of layer li emitted by cell (cx,cz). Memoised; recursion only goes to higher-priority layers.
	const std::vector<Instance> &placed(int li, int cx, int cz) {
		auto key = std::make_tuple(li, cx, cz);
		auto it = memo.find(key);
		if (it != memo.end()) return *it->second;

		const LayerParams &L = scene.layers[li];
		// S2: another cell, batch or an earlier edit may have placed this layer here already
		LayerCache *shared = L.cache_key && scene.cache ? scene.cache.get() : nullptr;
		if (shared) {
			if (LayerCache::Ptr hit = shared->get(L.cache_key, cx, cz)) return *memo.emplace(key, hit).first->second;
		}
		auto keep = [&](std::vector<Instance> &&p_out) -> const std::vector<Instance> & {
			LayerCache::Ptr ptr = std::make_shared<const std::vector<Instance>>(std::move(p_out));
			if (shared) shared->put(L.cache_key, cx, cz, ptr);
			return *memo.emplace(key, ptr).first->second;
		};
		const float cs = scene.cell_size();
		const float x0 = cx * cs, z0 = cz * cs, x1 = x0 + cs, z1 = z0 + cs;

		// 0) D9: targets of the attract rules. A layer that only lives near its targets skips cells without any.
		std::vector<std::vector<const Instance *>> attract_obs(L.attract.size());
		if (!L.attract.empty()) {
			bool all_only_near = true, any = false;
			for (size_t r = 0; r < L.attract.size(); r++) {
				const AttractRule &a = L.attract[r];
				all_only_near = all_only_near && a.only_near;
				if (a.layer < 0 || a.layer >= (int)scene.layers.size()) continue;
				std::vector<const Instance *> tmp;
				obstacles_near(a.layer, x0, z0, x1, z1, attract_reach(a), tmp);
				for (const Instance *o : tmp)
					if (mesh_matches(a.only_mesh_ids, a.layer, *o)) attract_obs[r].push_back(o);
				any = any || !attract_obs[r].empty();
			}
			if (all_only_near && !any) return keep(std::vector<Instance>());
		}

		// F1: mounds and dips of layers placed before this one, so this layer sits on them
		std::vector<Infl> infl;
		influences_near(li, x0 - L.min_spacing, z0 - L.min_spacing, x1 + L.min_spacing, z1 + L.min_spacing, infl, L.see_paint);

		// N3: canopies of the layers placed before this one that cast shade (also around the spacing margin)
		std::vector<Infl> casters;
		if (L.light != 0) {
			for (int j = 0; j < li; j++) {
				const LayerParams &T = scene.layers[j];
				if (T.canopy <= 0.f) continue;
				std::vector<const Instance *> tmp;
				obstacles_near(j, x0 - L.min_spacing, z0 - L.min_spacing, x1 + L.min_spacing, z1 + L.min_spacing, T.canopy * T.scale_peak(), tmp);
				for (const Instance *o : tmp) casters.push_back({ o, &T });
			}
		}
		auto candidate = [&](float x, float z, uint64_t h, float cm, Cand &c) {
			c = Cand{ x, z, h, u01(h, 3), {} };
			c.mul = cm; // N1: bigger in a clump's middle
			return terrain_ok(L, x, z, h, c.ts, &infl) && (!L.has_nature() || nature_ok(L, c, casters));
		};

		// 1) own candidates (+ neighbours within min_spacing for blue-noise ranking)
		std::vector<Cand> own;
		for_each_source(L, x0, z0, x1, z1, [&](float x, float z, uint64_t h, float cm, bool hy, float yaw) {
			Cand c;
			if (!candidate(x, z, h, cm, c)) return;
			c.has_yaw = hy; // 1.1: facing along / toward / away from the path
			c.yaw = yaw;
			own.push_back(c);
		});

		if (L.min_spacing > 0.f && !own.empty()) {
			std::vector<Cand> near_;
			const float m = L.min_spacing;
			for_each_source(L, x0 - m, z0 - m, x1 + m, z1 + m, [&](float x, float z, uint64_t h, float cm, bool, float) {
				Cand c;
				if (candidate(x, z, h, cm, c)) near_.push_back(c);
			});
			const float m2 = m * m;
			// N2: small instances may stand closer: the spacing of a pair follows the larger one's size
			const float k = std::min(1.f, std::max(0.f, L.spacing_by_size)), peak = L.scale_peak();
			std::vector<float> qs;
			if (k > 0.f)
				for (const Cand &q : near_) qs.push_back(std::min(1.f, lerp_scale(L, q.h) * q.mul / peak));
			std::vector<Cand> kept;
			for (const Cand &p : own) {
				bool ok = true;
				const float ps = k > 0.f ? std::min(1.f, lerp_scale(L, p.h) * p.mul / peak) : 1.f;
				for (size_t qi = 0; qi < near_.size(); qi++) {
					const Cand &q = near_[qi];
					if (q.h == p.h) continue;
					float dx = q.x - p.x, dz = q.z - p.z;
					float lim = m2;
					if (k > 0.f) {
						const float f = 1.f - k + k * std::max(ps, qs[qi]);
						lim = m2 * f * f;
					}
					if (dx * dx + dz * dz < lim && q.rank < p.rank) { ok = false; break; }
				}
				if (ok) kept.push_back(p);
			}
			own.swap(kept);
		}

		// 2a) D2 soft avoid and D9 attract: thin out, shrink, orient
		if (L.has_soft_rules() || !L.attract.empty()) own = apply_soft(L, own, attract_obs, x0, z0, x1, z1);

		// 2b) overlap rules against higher-priority layers
		std::vector<Cand> accepted;
		if (!L.has_hard_rules()) {
			accepted.swap(own);
		} else if (L.use_raster) {
			accepted = filter_raster(L, own, x0, z0, x1, z1);
		} else {
			accepted = filter_exact(L, own, x0, z0, x1, z1);
		}

		// 3) finalize transforms
		std::vector<Instance> out;
		out.reserve(accepted.size());
		for (const Cand &c : accepted) out.push_back(finalize(L, c));
		return keep(std::move(out));
	}

	// Collect obstacle instances of layer `ol` whose influence can reach the rect.
	void obstacles_near(int ol, float x0, float z0, float x1, float z1, float reach, std::vector<const Instance *> &out) {
		const float cs = scene.cell_size();
		int ca = (int)std::floor((x0 - reach) / cs), cb = (int)std::floor((x1 + reach) / cs);
		int da = (int)std::floor((z0 - reach) / cs), db = (int)std::floor((z1 + reach) / cs);
		for (int dz = da; dz <= db; dz++)
			for (int dx = ca; dx <= cb; dx++) {
				const std::vector<Instance> &v = placed(ol, dx, dz);
				for (const Instance &o : v) out.push_back(&o);
			}
	}

	std::vector<Cand> filter_exact(const LayerParams &L, const std::vector<Cand> &in, float x0, float z0, float x1, float z1) {
		std::vector<const Instance *> obs;
		std::vector<std::pair<const Instance *, float>> list; // obstacle, extra distance
		for (const AvoidRule &a : L.avoid) {
			if (a.layer < 0 || a.layer >= (int)scene.layers.size() || L.rule_is_soft(a)) continue;
			float r = std::max(0.f, scene.layers[a.layer].max_radius() + a.distance + L.max_radius());
			std::vector<const Instance *> tmp;
			obstacles_near(a.layer, x0, z0, x1, z1, r, tmp);
			for (auto *o : tmp)
				if (mesh_matches(a.only_mesh_ids, a.layer, *o)) list.push_back({ o, a.distance });
		}
		std::vector<Cand> out;
		for (const Cand &c : in) {
			float rp = L.footprint * lerp_scale(L, c.h) * env_scale(L, c.ts) * c.mul; // D4 / D2: footprint shrinks with the instance
			bool ok = true;
			for (auto &pr : list) {
				const Instance &o = *pr.first;
				float dx = o.gx - c.x, dz = o.gz - c.z;
				float rr = o.r + pr.second + rp;
				if (rr <= 0.f) continue; // negative offset larger than both footprints: nothing can collide
				if (dx * dx + dz * dz < rr * rr) { ok = false; break; }
			}
			if (ok) out.push_back(c);
		}
		return out;
	}

	std::vector<Cand> filter_raster(const LayerParams &L, const std::vector<Cand> &in, float x0, float z0, float x1, float z1) {
		const float res = std::max(0.05f, L.raster_res);
		const int n = (int)std::ceil((x1 - x0) / res);
		std::vector<uint8_t> mask((size_t)n * n, 0);
		for (const AvoidRule &a : L.avoid) {
			if (a.layer < 0 || a.layer >= (int)scene.layers.size() || L.rule_is_soft(a)) continue;
			float reachMax = std::max(0.f, scene.layers[a.layer].max_radius() + a.distance + L.footprint);
			std::vector<const Instance *> tmp;
			obstacles_near(a.layer, x0, z0, x1, z1, reachMax, tmp);
			for (const Instance *o : tmp) {
				if (!mesh_matches(a.only_mesh_ids, a.layer, *o)) continue;
				float R = o->r + a.distance + L.footprint;
				if (R <= 0.f) continue; // negative offset larger than both footprints
				int ia = std::max(0, (int)std::floor((o->gx - R - x0) / res));
				int ib = std::min(n - 1, (int)std::floor((o->gx + R - x0) / res));
				int ja = std::max(0, (int)std::floor((o->gz - R - z0) / res));
				int jb = std::min(n - 1, (int)std::floor((o->gz + R - z0) / res));
				float R2 = R * R;
				for (int j = ja; j <= jb; j++) {
					float tz = z0 + (j + 0.5f) * res - o->gz;
					for (int i = ia; i <= ib; i++) {
						float tx = x0 + (i + 0.5f) * res - o->gx;
						if (tx * tx + tz * tz < R2) mask[(size_t)j * n + i] = 1;
					}
				}
			}
		}
		std::vector<Cand> out;
		out.reserve(in.size());
		for (const Cand &c : in) {
			int i = std::min(n - 1, std::max(0, (int)((c.x - x0) / res)));
			int j = std::min(n - 1, std::max(0, (int)((c.z - z0) / res)));
			if (!mask[(size_t)j * n + i]) out.push_back(c);
		}
		return out;
	}

	bool mesh_matches(const std::vector<int> &p_only, int p_layer, const Instance &o) const {
		if (p_only.empty()) return true;
		const LayerParams &T = scene.layers[p_layer];
		if (o.mesh_slot < 0 || o.mesh_slot >= (int)T.mesh_ids.size()) return false;
		return std::find(p_only.begin(), p_only.end(), T.mesh_ids[o.mesh_slot]) != p_only.end();
	}
	float target_scale(int p_layer, const Instance &o) const {
		const float f = scene.layers[p_layer].footprint;
		return f > 1e-6f ? o.r / f : 1.f;
	}
	float attract_reach(const AttractRule &a) const {
		const LayerParams &T = scene.layers[a.layer];
		return T.max_radius() + std::max(0.f, a.max_distance) * (a.scale_with_target ? T.scale_max : 1.f);
	}

	// D2 / D9: one pass over the candidates. Soft avoid rules multiply scale and density by how close the nearest
	// target is; attract rules raise density near their targets (the strongest rule wins) and may orient and scale the
	// instance after the target it is tied to. Every choice comes from the candidate's own hash: no seams.
	std::vector<Cand> apply_soft(const LayerParams &L, const std::vector<Cand> &in, const std::vector<std::vector<const Instance *>> &attract_obs,
			float x0, float z0, float x1, float z1) {
		std::vector<std::pair<const AvoidRule *, std::vector<const Instance *>>> soft;
		for (const AvoidRule &a : L.avoid) {
			if (!L.rule_is_soft(a) || a.layer < 0 || a.layer >= (int)scene.layers.size()) continue;
			std::vector<const Instance *> tmp, keep;
			obstacles_near(a.layer, x0, z0, x1, z1, scene.layers[a.layer].max_radius() + std::max(a.hard_core, a.falloff), tmp);
			for (const Instance *o : tmp)
				if (mesh_matches(a.only_mesh_ids, a.layer, *o)) keep.push_back(o);
			soft.push_back({ &a, std::move(keep) });
		}
		const float grid = L.grid_multiplier();
		std::vector<Cand> out;
		out.reserve(in.size());
		for (Cand c : in) {
			float dens = 1.f;
			bool ok = true;
			for (const auto &sr : soft) {
				const AvoidRule &a = *sr.first;
				float d = 1e30f; // nearest edge distance
				for (const Instance *o : sr.second) {
					const float dx = o->gx - c.x, dz = o->gz - c.z;
					d = std::min(d, std::sqrt(dx * dx + dz * dz) - o->r);
				}
				if (d < a.hard_core) { ok = false; break; }
				if (a.falloff <= 0.f || d >= a.falloff) continue;
				const float t = std::max(0.f, d) / a.falloff;
				const float infl = a.falloff_lut.empty() ? 1.f - t : lut_sample(a.falloff_lut, t);
				c.mul *= 1.f - (1.f - std::max(0.f, a.scale_at_edge)) * infl;
				dens *= 1.f - (1.f - std::min(1.f, std::max(0.f, a.density_at_edge))) * infl;
			}
			if (!ok) continue;
			if (!L.attract.empty()) {
				float best = -1.f; // strongest rule factor
				const Instance *tie = nullptr; // target the instance is tied to (strongest influence)
				const AttractRule *tie_rule = nullptr;
				float tie_infl = -1.f;
				for (size_t r = 0; r < L.attract.size() && ok; r++) {
					const AttractRule &a = L.attract[r];
					if (a.layer < 0 || a.layer >= (int)scene.layers.size()) continue;
					float infl = 0.f;
					const Instance *near_ = nullptr;
					for (const Instance *o : attract_obs[r]) {
						const float k = a.scale_with_target ? target_scale(a.layer, *o) : 1.f;
						const float mind = a.min_distance * k, maxd = a.max_distance * k;
						const float dx = o->gx - c.x, dz = o->gz - c.z;
						const float d = std::sqrt(dx * dx + dz * dz) - o->r;
						if (d < mind) { ok = false; break; }
						if (d > maxd) continue;
						const float t = maxd > mind ? (d - mind) / (maxd - mind) : 0.f;
						const float v = !a.falloff_lut.empty() ? lut_sample(a.falloff_lut, t) : 1.f - smoothstep(1.f - std::min(1.f, std::max(0.f, a.softness)), 1.f, t);
						if (v > infl || !near_) { infl = std::max(infl, v); near_ = o; }
					}
					if (!ok) break;
					const float f = a.only_near ? a.strength * infl : 1.f + (a.strength - 1.f) * infl;
					best = std::max(best, f);
					if (near_ && infl > tie_infl) { tie_infl = infl; tie = near_; tie_rule = &a; }
				}
				if (!ok) continue;
				dens *= std::max(0.f, best) / grid;
				if (tie && tie_rule) {
					if (tie_rule->orient != 0) {
						float dx = c.x - tie->gx, dz = c.z - tie->gz; // away
						if (tie_rule->orient == 2) { dx = -dx; dz = -dz; }
						if (dx * dx + dz * dz > 1e-8f) {
							c.has_yaw = true;
							c.yaw = std::atan2(-dx, dz); // yaw 0 = local +Z along world +Z (see finalize)
						}
					}
					if (tie_rule->inherit_scale > 0.f) c.mul *= 1.f + (target_scale(tie_rule->layer, *tie) - 1.f) * std::min(1.f, tie_rule->inherit_scale);
				}
			}
			if (dens < 1.f && u01(c.h, 13) >= dens) continue;
			out.push_back(c);
		}
		return out;
	}

	static float lerp_scale(const LayerParams &L, uint64_t h) {
		float u = u01(h, 4);
		if (L.scale_skew > 0.f) u = std::pow(u, 1.f + 4.f * std::min(1.f, L.scale_skew)); // N2: many small, few large
		return L.scale_min + (L.scale_max - L.scale_min) * u;
	}

	Instance finalize(const LayerParams &L, const Cand &c) {
		Instance in{};
		const float s = lerp_scale(L, c.h) * env_scale(L, c.ts) * c.mul; // D4: smaller on steep / high ground; D2 / D9
		const float ys = s * (1.f + L.y_scale_variation * (u01(c.h, 5) * 2.f - 1.f));
		// up vector: blend world-up with terrain normal, then random tilt
		float ux = c.ts.nx * L.align_to_normal, uy = 1.f + (c.ts.ny - 1.f) * L.align_to_normal, uz = c.ts.nz * L.align_to_normal;
		if (L.tilt_max > 0.f) {
			float ta = L.tilt_max * u01(c.h, 6), td = 6.2831853f * u01(c.h, 7);
			ux += std::sin(ta) * std::cos(td);
			uz += std::sin(ta) * std::sin(td);
		}
		if (L.edge_lean > 0.f) { // N5: lean toward the open side near the area's edge
			const Mask *reg = L.has_own_masks ? L.own_region.get() : scene.region.get();
			const float d = outline_distance(L, c.x, c.z);
			if (d >= 0.f && d < L.edge_band) {
				const float e = L.along_paths() && L.path_fill ? 0.1f : reg->res;
				const float gx = outline_distance(L, c.x + e, c.z) - outline_distance(L, c.x - e, c.z);
				const float gz = outline_distance(L, c.x, c.z + e) - outline_distance(L, c.x, c.z - e);
				const float gl = std::sqrt(gx * gx + gz * gz);
				if (gl > 1e-6f) {
					const float lean = std::sin(L.edge_lean * (1.f - smoothstep(0.f, std::max(0.1f, L.edge_band), d)));
					ux -= lean * gx / gl; // outward: where the distance to the outline shrinks
					uz -= lean * gz / gl;
				}
			}
		}
		float ul = std::sqrt(ux * ux + uy * uy + uz * uz);
		ux /= ul; uy /= ul; uz /= ul;
		// right = normalize(cross(up, ref))
		float rx, ry, rz;
		if (std::fabs(uz) < 0.99f) { rx = uy; ry = -ux; rz = 0.f; /* up x (0,0,1) */ }
		else { rx = 0.f; ry = uz; rz = -uy; /* up x (1,0,0) */ }
		float rl = std::sqrt(rx * rx + ry * ry + rz * rz);
		rx /= rl; ry /= rl; rz /= rl;
		// forward = cross(right, up)
		float fx = ry * uz - rz * uy, fy = rz * ux - rx * uz, fz = rx * uy - ry * ux;
		// yaw around up
		// D9 orient: yaw_random then spreads around the direction (0.1 = +-18 degrees) instead of the full circle
		bool has_yaw = c.has_yaw;
		float yaw0 = c.yaw;
		if (!has_yaw && L.slope_orient != 0) { // N6: along the fall line, or across it (logs, rocks, shrubs on slopes)
			float hx = c.ts.nx, hz = c.ts.nz; // the normal's horizontal part points downhill
			if (hx * hx + hz * hz > 3e-4f) { // steeper than about 1 degree
				if (L.slope_orient == 2) {
					const float t = hx;
					hx = -hz;
					hz = t;
				}
				has_yaw = true;
				yaw0 = std::atan2(-hx, hz);
			}
		}
		float yaw = has_yaw ? yaw0 + 6.2831853f * L.yaw_random * (u01(c.h, 8) - 0.5f) : 6.2831853f * L.yaw_random * u01(c.h, 8);
		float cy = std::cos(yaw), sy = std::sin(yaw);
		float r2x = rx * cy + fx * sy, r2y = ry * cy + fy * sy, r2z = rz * cy + fz * sy;
		// z axis = x cross y = r2 cross up (right-handed, like Godot's Basis). The old code used up cross r2,
		// which is the negated vector: the basis was mirrored (determinant < 0) and normals/winding came out flipped.
		float f2x = r2y * uz - r2z * uy, f2y = r2z * ux - r2x * uz, f2z = r2x * uy - r2y * ux;
		in.b[0] = r2x * s; in.b[1] = r2y * s; in.b[2] = r2z * s;
		in.b[3] = ux * ys; in.b[4] = uy * ys; in.b[5] = uz * ys;
		in.b[6] = f2x * s; in.b[7] = f2y * s; in.b[8] = f2z * s;
		in.ox = c.x - ux * L.sink * s;
		in.oy = c.ts.y - uy * L.sink * s;
		in.oz = c.z - uz * L.sink * s;
		if (L.sink_slope > 0.f) {
			// The base's downhill edge hangs radius * tan(angle) above the ground. The angle is between the ground and the
			// instance's own up, so one aligned to the slope isn't sunk for it. Capped at 60 degrees: on cliffs tan runs away.
			const float ca = std::min(1.f, std::max(0.5f, ux * c.ts.nx + uy * c.ts.ny + uz * c.ts.nz));
			const float extra = L.sink_slope * s * std::sqrt(1.f - ca * ca) / ca;
			in.ox -= ux * extra;
			in.oy -= uy * extra;
			in.oz -= uz * extra;
		}
		in.r = L.footprint * s;
		in.rank = c.rank;
		in.color = 1.f - L.color_variation * u01(c.h, 9);
		in.mesh_slot = L.mesh_ids.empty() ? 0 : pick_weighted(L.mesh_weights, (int)L.mesh_ids.size(), u01(c.h, 10)); // D8 weights
		in.gx = c.x;
		in.gz = c.z;
		in.gy = c.ts.y;
		// D6 sit on mound: the instance stands on its own mound (or in its own dip) instead of being bedded in
		if (L.influence.enabled && L.influence.sit == 1 && (L.influence.type == 0 || L.influence.type == 1)) {
			const float h = influence_value(L, in, in.gx, in.gz) * L.protect_keep(in.gx, in.gz);
			in.oy += scene.protect.empty() ? h : h * (1.f - scene.protect_factor(in.gx, in.gz));
		}
		return in;
	}
};

} // namespace sc
