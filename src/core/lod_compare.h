// L4 a model's own LOD levels: how far (m) a hand-made LOD level is off from the full mesh, so Generate LODs can use the
// levels a model ships with (most game-ready trees have LOD1, LOD2 ... made by the artist, with far fewer branches and
// fewer, larger leaf cards) at a switch distance worked out like its own levels' (sc::lod_switch_distance).
// The error is a quantile of the distances between the two surfaces, both ways (points sampled evenly over the area of
// one, nearest point on the other): a Hausdorff distance (Cignoni, Rocchini & Scopigno, "Metro: Measuring Error on
// Simplified Surfaces", 1998) with the largest few percent left out, because a level that drops thin twigs inside a
// crown is off by the twig's length at those points but looks the same from a few metres away; the maximum would keep
// the full mesh far beyond where anyone can tell. Deterministic (fixed sample seed). Engine-free (tests/core_test.cpp).
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

#include "voxel_shell.h" // V3 helpers

namespace sc {

inline V3 closest_on_triangle(const V3 &p, const V3 &a, const V3 &b, const V3 &c) {
	// Ericson, "Real-Time Collision Detection", 5.1.5
	const V3 ab = vsub(b, a), ac = vsub(c, a), ap = vsub(p, a);
	const float d1 = dot(ab, ap), d2 = dot(ac, ap);
	if (d1 <= 0.f && d2 <= 0.f) return a;
	const V3 bp = vsub(p, b);
	const float d3 = dot(ab, bp), d4 = dot(ac, bp);
	if (d3 >= 0.f && d4 <= d3) return b;
	const float vc = d1 * d4 - d3 * d2;
	if (vc <= 0.f && d1 >= 0.f && d3 <= 0.f) {
		const float v = d1 / (d1 - d3);
		return { a.x + v * ab.x, a.y + v * ab.y, a.z + v * ab.z };
	}
	const V3 cp = vsub(p, c);
	const float d5 = dot(ab, cp), d6 = dot(ac, cp);
	if (d6 >= 0.f && d5 <= d6) return c;
	const float vb = d5 * d2 - d1 * d6;
	if (vb <= 0.f && d2 >= 0.f && d6 <= 0.f) {
		const float w = d2 / (d2 - d6);
		return { a.x + w * ac.x, a.y + w * ac.y, a.z + w * ac.z };
	}
	const float va = d3 * d6 - d5 * d4;
	if (va <= 0.f && (d4 - d3) >= 0.f && (d5 - d6) >= 0.f) {
		const float w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
		return { b.x + w * (c.x - b.x), b.y + w * (c.y - b.y), b.z + w * (c.z - b.z) };
	}
	const float denom = 1.f / (va + vb + vc);
	const float v = vb * denom, w = vc * denom;
	return { a.x + ab.x * v + ac.x * w, a.y + ab.y * v + ac.y * w, a.z + ab.z * v + ac.z * w };
}

// The triangles of one mesh in a uniform grid of cells, for nearest-point queries.
struct TriGrid {
	const std::vector<V3> *pos = nullptr;
	const std::vector<int> *idx = nullptr;
	V3 lo;
	float cell = 1.f;
	int nx = 1, ny = 1, nz = 1;
	std::vector<std::vector<int>> cells; // triangle numbers
	mutable std::vector<uint32_t> stamp;
	mutable uint32_t query = 0;

	void build(const std::vector<V3> &p_pos, const std::vector<int> &p_idx) {
		pos = &p_pos;
		idx = &p_idx;
		const int tris = (int)p_idx.size() / 3;
		V3 hi = { -1e30f, -1e30f, -1e30f };
		lo = { 1e30f, 1e30f, 1e30f };
		for (int i : p_idx) {
			const V3 &v = p_pos[(size_t)i];
			lo = { std::min(lo.x, v.x), std::min(lo.y, v.y), std::min(lo.z, v.z) };
			hi = { std::max(hi.x, v.x), std::max(hi.y, v.y), std::max(hi.z, v.z) };
		}
		if (tris == 0) return;
		const float ext = std::max({ hi.x - lo.x, hi.y - lo.y, hi.z - lo.z, 1e-4f });
		// about two triangles per cell over the box's volume, at most 128 cells along the longest side
		const float vol = std::max(1e-9f, (hi.x - lo.x + ext * 0.01f) * (hi.y - lo.y + ext * 0.01f) * (hi.z - lo.z + ext * 0.01f));
		cell = std::max(ext / 128.f, std::cbrt(vol * 2.f / (float)tris));
		nx = std::max(1, (int)std::ceil((hi.x - lo.x) / cell) + 1);
		ny = std::max(1, (int)std::ceil((hi.y - lo.y) / cell) + 1);
		nz = std::max(1, (int)std::ceil((hi.z - lo.z) / cell) + 1);
		cells.assign((size_t)nx * ny * nz, std::vector<int>());
		for (int t = 0; t < tris; t++) {
			const V3 &a = p_pos[(size_t)p_idx[3 * t]], &b = p_pos[(size_t)p_idx[3 * t + 1]], &c = p_pos[(size_t)p_idx[3 * t + 2]];
			const int x0 = cx(std::min({ a.x, b.x, c.x })), x1 = cx(std::max({ a.x, b.x, c.x }));
			const int y0 = cy(std::min({ a.y, b.y, c.y })), y1 = cy(std::max({ a.y, b.y, c.y }));
			const int z0 = cz(std::min({ a.z, b.z, c.z })), z1 = cz(std::max({ a.z, b.z, c.z }));
			for (int z = z0; z <= z1; z++)
				for (int y = y0; y <= y1; y++)
					for (int x = x0; x <= x1; x++) cells[((size_t)z * ny + y) * nx + x].push_back(t);
		}
		stamp.assign((size_t)tris, 0u);
	}
	int cx(float v) const { return std::min(nx - 1, std::max(0, (int)((v - lo.x) / cell))); }
	int cy(float v) const { return std::min(ny - 1, std::max(0, (int)((v - lo.y) / cell))); }
	int cz(float v) const { return std::min(nz - 1, std::max(0, (int)((v - lo.z) / cell))); }

	// Distance from p to the nearest triangle (searching outward ring by ring; p_cap: stop looking beyond it).
	float nearest(const V3 &p, float p_cap) const {
		if (cells.empty()) return p_cap;
		query++;
		if (query == 0) { // wrapped: clear the stamps
			std::fill(stamp.begin(), stamp.end(), 0u);
			query = 1;
		}
		const int px = cx(p.x), py = cy(p.y), pz = cz(p.z);
		// how far p lies outside the grid's box (rings are counted from the clamped cell)
		const float ox = std::max({ 0.f, lo.x - p.x, p.x - (lo.x + nx * cell) });
		const float oy = std::max({ 0.f, lo.y - p.y, p.y - (lo.y + ny * cell) });
		const float oz = std::max({ 0.f, lo.z - p.z, p.z - (lo.z + nz * cell) });
		const float outside = std::sqrt(ox * ox + oy * oy + oz * oz);
		float best2 = p_cap * p_cap;
		const int rmax = std::max({ nx, ny, nz });
		for (int r = 0; r <= rmax; r++) {
			// everything in ring r is at least (r - 1) cells away from p (p may sit anywhere in its own cell)
			const float ring = outside + std::max(0, r - 1) * cell;
			if (ring * ring >= best2) break;
			for (int z = pz - r; z <= pz + r; z++) {
				if (z < 0 || z >= nz) continue;
				for (int y = py - r; y <= py + r; y++) {
					if (y < 0 || y >= ny) continue;
					for (int x = px - r; x <= px + r; x++) {
						if (x < 0 || x >= nx) continue;
						if (std::max({ std::abs(x - px), std::abs(y - py), std::abs(z - pz) }) != r) continue; // the ring's shell only
						for (int t : cells[((size_t)z * ny + y) * nx + x]) {
							if (stamp[(size_t)t] == query) continue;
							stamp[(size_t)t] = query;
							const V3 q = closest_on_triangle(p, (*pos)[(size_t)(*idx)[3 * t]], (*pos)[(size_t)(*idx)[3 * t + 1]], (*pos)[(size_t)(*idx)[3 * t + 2]]);
							const V3 d = vsub(q, p);
							best2 = std::min(best2, dot(d, d));
						}
					}
				}
			}
		}
		return std::sqrt(best2);
	}
};

// p_samples points spread over the triangles of a mesh by area (fixed seed: the same points every time).
inline std::vector<V3> sample_surface(const std::vector<V3> &p_pos, const std::vector<int> &p_idx, int p_samples, uint32_t p_seed = 0x9E3779B9u) {
	std::vector<V3> out;
	const int tris = (int)p_idx.size() / 3;
	if (tris == 0 || p_samples <= 0) return out;
	std::vector<double> cum((size_t)tris);
	double total = 0.0;
	for (int t = 0; t < tris; t++) {
		const V3 &a = p_pos[(size_t)p_idx[3 * t]], &b = p_pos[(size_t)p_idx[3 * t + 1]], &c = p_pos[(size_t)p_idx[3 * t + 2]];
		const V3 n = cross(vsub(b, a), vsub(c, a));
		total += 0.5 * std::sqrt((double)dot(n, n));
		cum[(size_t)t] = total;
	}
	if (total <= 0.0) return out;
	uint32_t s = p_seed;
	auto rnd = [&s]() { // xorshift32, 0..1
		s ^= s << 13;
		s ^= s >> 17;
		s ^= s << 5;
		return (float)((s >> 8) * (1.0 / 16777216.0));
	};
	out.reserve((size_t)p_samples);
	for (int i = 0; i < p_samples; i++) {
		// stratified along the area: one sample in each of p_samples equal slices, so small meshes are covered evenly
		const double at = (i + rnd()) / p_samples * total;
		const int t = (int)(std::lower_bound(cum.begin(), cum.end(), at) - cum.begin());
		const int tt = std::min(tris - 1, t);
		const V3 &a = p_pos[(size_t)p_idx[3 * tt]], &b = p_pos[(size_t)p_idx[3 * tt + 1]], &c = p_pos[(size_t)p_idx[3 * tt + 2]];
		float u = rnd(), v = rnd();
		if (u + v > 1.f) {
			u = 1.f - u;
			v = 1.f - v;
		}
		out.push_back({ a.x + u * (b.x - a.x) + v * (c.x - a.x), a.y + u * (b.y - a.y) + v * (c.y - a.y), a.z + u * (b.z - a.z) + v * (c.z - a.z) });
	}
	return out;
}

// The p_quantile (0..1) of the distances from points on mesh A to the surface of mesh B.
inline float one_sided_distance(const std::vector<V3> &p_pos_a, const std::vector<int> &p_idx_a, const TriGrid &p_grid_b, float p_quantile, int p_samples, float p_cap) {
	const std::vector<V3> pts = sample_surface(p_pos_a, p_idx_a, p_samples);
	if (pts.empty()) return 0.f;
	std::vector<float> d;
	d.reserve(pts.size());
	for (const V3 &p : pts) d.push_back(p_grid_b.nearest(p, p_cap));
	const size_t k = std::min(d.size() - 1, (size_t)std::floor(std::max(0.f, std::min(1.f, p_quantile)) * (float)(d.size() - 1)));
	std::nth_element(d.begin(), d.begin() + (long)k, d.end());
	return d[k];
}

// How far (m) a lower level B is off from the full mesh A: the larger of the two one-sided quantile distances (A's
// detail missing from B, and B's stand-in geometry where A has none, such as grown leaf cards). An empty B (a surface
// the level leaves out) is off by p_cap.
inline float lod_level_error(const std::vector<V3> &p_pos_a, const std::vector<int> &p_idx_a, const std::vector<V3> &p_pos_b, const std::vector<int> &p_idx_b, float p_quantile = 0.9f, int p_samples = 20000) {
	if (p_idx_a.size() < 3) return 0.f;
	TriGrid ga, gb;
	ga.build(p_pos_a, p_idx_a);
	const float cap = std::max({ (float)ga.nx, (float)ga.ny, (float)ga.nz }) * ga.cell; // about the mesh's size
	if (p_idx_b.size() < 3) return cap;
	gb.build(p_pos_b, p_idx_b);
	return std::max(one_sided_distance(p_pos_a, p_idx_a, gb, p_quantile, p_samples, cap), one_sided_distance(p_pos_b, p_idx_b, ga, p_quantile, p_samples, cap));
}

} // namespace sc
