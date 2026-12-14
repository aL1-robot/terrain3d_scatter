// L2 voxel shell: the LOD level between the last mesh level and the octahedral impostor. A closed surface around the
// object, built from the impostor's own baked views (so it works for any material, cut-out and alpha hash leaves
// included) and textured by them in the shader (impostor_shell.gdshaderinc):
// 1. carve_voxels: space carving (Kutulakos & Seitz, "A Theory of Shape by Space Carving", 2000). A voxel stays only
//    if every view sees something at it or behind it: outside a view's silhouette, or in front of the surface that
//    view shows (its baked depth), it is empty. Conservative: a voxel is tested over its whole footprint.
// 2. surface_nets: a smooth closed mesh around the kept voxels, Gibson's constrained elastic surface nets ("Constrained
//    Elastic Surface Nets", 1998): one vertex per cell on the boundary, relaxed toward its neighbours but kept inside
//    its cell (smooth, yet never further than a voxel from the voxels).
// 3. max_deviation: how far a simplification of it strays (measured, so it can be grown back around the object).
// Engine-free (tests/core_test.cpp). Uses the view layout of auto_lod.h.
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

#include "auto_lod.h"

namespace sc {

inline V3 vsub(const V3 &a, const V3 &b) { return { a.x - b.x, a.y - b.y, a.z - b.z }; }
inline V3 vadd(const V3 &a, const V3 &b) { return { a.x + b.x, a.y + b.y, a.z + b.z }; }
inline V3 vmul(const V3 &a, float s) { return { a.x * s, a.y * s, a.z * s }; }

// The impostor's atlases as baked: albedo RGBA8 (sRGB colour, alpha = coverage) and normal RGBA8 (object-space normal
// rgb * 0.5 + 0.5, alpha = depth 0.5 + 0.5 z when `depth`), n x n views of f x f texels each.
struct BakedViews {
	int n = 12, f = 128;
	bool hemi = true, depth = true;
	V3 center;
	float radius = 1.f;
	const uint8_t *albedo = nullptr, *normal = nullptr;
	// optional, per atlas texel: the depth of the nearest surface any part of the texel shows (-2: none). The atlas'
	// depth is an average over the texel, which lies behind a sparse leaf in front of others: carving by it strips the
	// crown's outer leaves.
	const float *nearest = nullptr;
	std::vector<V3> dir, bx, by; // per view: toward its camera, and its image's x and y (prepare())

	void prepare() {
		dir.resize((size_t)n * n);
		bx.resize(dir.size());
		by.resize(dir.size());
		for (int k = 0; k < n * n; k++) {
			dir[k] = view_direction(k % n, k / n, n, hemi);
			frame_basis(dir[k], bx[k], by[k]);
		}
	}
	// where object-space point p shows in view k: texel coordinates (0..f, y down) and its depth (radii toward the view)
	void project(int k, const V3 &p, float &r_tx, float &r_ty, float &r_z) const {
		const V3 h = vsub(p, center);
		r_tx = (dot(h, bx[k]) / (2.f * radius) + 0.5f) * f;
		r_ty = (0.5f - dot(h, by[k]) / (2.f * radius)) * f;
		r_z = dot(h, dir[k]) / radius;
	}
	const uint8_t *at(const uint8_t *p_atlas, int k, int x, int y) const {
		const int W = n * f;
		return p_atlas + (((size_t)((k / n) * f + y) * W) + (size_t)(k % n) * f + x) * 4;
	}
};

// Occupancy (1 = kept) of g^3 voxels filling the cube centre +- radius, x fastest, then y, then z. With b.nearest a
// texel shows something if any part of it does, at its nearest depth; else from coverage p_cut (0..1), at the average
// depth.
inline std::vector<uint8_t> carve_voxels(const BakedViews &b, int g, float p_cut) {
	std::vector<uint8_t> occ((size_t)g * g * g, 0);
	const float h = 2.f * b.radius / g, reach = 0.8660254f * h; // half the voxel's diagonal
	const float rt = reach / (2.f * b.radius) * b.f; // ... in texels of a view
	const float zreach = reach / b.radius, zeps = 2.f / 255.f; // 8-bit depth
	const int cut = (int)std::lround(std::min(1.f, std::max(0.f, p_cut)) * 255.f);
	const int views = b.n * b.n;
	for (int z = 0; z < g; z++)
		for (int y = 0; y < g; y++)
			for (int x = 0; x < g; x++) {
				const V3 p = { b.center.x - b.radius + (x + 0.5f) * h, b.center.y - b.radius + (y + 0.5f) * h, b.center.z - b.radius + (z + 0.5f) * h };
				const V3 d = vsub(p, b.center);
				if (dot(d, d) > (b.radius + reach) * (b.radius + reach)) continue; // the views see nothing out there
				bool keep = true;
				for (int k = 0; k < views && keep; k++) {
					float tx, ty, zp;
					b.project(k, p, tx, ty, zp);
					const int x0 = std::max(0, (int)std::floor(tx - rt)), x1 = std::min(b.f - 1, (int)std::floor(tx + rt));
					const int y0 = std::max(0, (int)std::floor(ty - rt)), y1 = std::min(b.f - 1, (int)std::floor(ty + rt));
					bool any = false;
					float zmax = -2.f; // the nearest surface (toward the view) this voxel's footprint shows
					for (int yy = y0; yy <= y1; yy++)
						for (int xx = x0; xx <= x1; xx++) {
							if (b.nearest) {
								const float zn = b.nearest[((size_t)((k / b.n) * b.f + yy) * (b.n * b.f)) + (size_t)(k % b.n) * b.f + xx];
								if (zn > -1.5f) {
									any = true;
									zmax = std::max(zmax, zn);
								}
								continue;
							}
							if (b.at(b.albedo, k, xx, yy)[3] < cut) continue;
							any = true;
							if (b.depth) zmax = std::max(zmax, b.at(b.normal, k, xx, yy)[3] * (2.f / 255.f) - 1.f);
						}
					if (!any) keep = false; // the view looks straight through it
					else if ((b.depth || b.nearest) && zp - zreach > zmax + zeps) keep = false; // in front of everything the view shows
				}
				occ[((size_t)z * g + y) * g + x] = keep;
			}
	return occ;
}

// A closed triangle mesh, counter-clockwise seen from outside (cross(b - a, c - a) points out).
struct ShellMesh {
	std::vector<V3> pos, nrm;
	std::vector<int> tri;
};

// Area-weighted vertex normals, pointing out.
inline void shell_normals(ShellMesh &m) {
	m.nrm.assign(m.pos.size(), V3{ 0.f, 0.f, 0.f });
	for (size_t t = 0; t + 2 < m.tri.size(); t += 3) {
		const V3 &a = m.pos[m.tri[t]], &b = m.pos[m.tri[t + 1]], &c = m.pos[m.tri[t + 2]];
		const V3 n = cross(vsub(b, a), vsub(c, a));
		for (int i = 0; i < 3; i++) m.nrm[m.tri[t + i]] = vadd(m.nrm[m.tri[t + i]], n);
	}
	for (V3 &n : m.nrm) n = normalized(n);
}

// The surface around the kept voxels of carve_voxels (g^3, voxel size h, the grid's corner at p_origin). p_relax:
// smoothing passes (each vertex toward the mean of its neighbours, kept inside its cell).
inline ShellMesh surface_nets(const std::vector<uint8_t> &p_occ, int g, const V3 &p_origin, float h, int p_relax) {
	ShellMesh m;
	const int S = g + 2, C = g + 1; // samples: the voxels plus an empty border; cells: between 2 x 2 x 2 samples
	auto sample = [&](int i, int j, int k) -> int {
		if (i < 1 || j < 1 || k < 1 || i > g || j > g || k > g) return 0;
		return p_occ[((size_t)(k - 1) * g + (j - 1)) * g + (i - 1)] ? 1 : 0;
	};
	auto spos = [&](int i, int j, int k) { return V3{ p_origin.x + (i - 0.5f) * h, p_origin.y + (j - 0.5f) * h, p_origin.z + (k - 0.5f) * h }; };
	std::vector<int> cell((size_t)C * C * C, -1);
	std::vector<V3> lo; // each vertex's cell: its lowest corner (the cell spans h on every axis)
	static const int corner[8][3] = { { 0, 0, 0 }, { 1, 0, 0 }, { 0, 1, 0 }, { 1, 1, 0 }, { 0, 0, 1 }, { 1, 0, 1 }, { 0, 1, 1 }, { 1, 1, 1 } };
	static const int edge[12][2] = { { 0, 1 }, { 2, 3 }, { 4, 5 }, { 6, 7 }, { 0, 2 }, { 1, 3 }, { 4, 6 }, { 5, 7 }, { 0, 4 }, { 1, 5 }, { 2, 6 }, { 3, 7 } };
	for (int k = 0; k < C; k++)
		for (int j = 0; j < C; j++)
			for (int i = 0; i < C; i++) {
				int s[8], sum = 0;
				for (int c = 0; c < 8; c++) sum += s[c] = sample(i + corner[c][0], j + corner[c][1], k + corner[c][2]);
				if (sum == 0 || sum == 8) continue;
				V3 acc{ 0.f, 0.f, 0.f };
				int n = 0;
				for (const auto &e : edge) // the mean of the crossing edges' midpoints
					if (s[e[0]] != s[e[1]]) {
						const V3 a = spos(i + corner[e[0]][0], j + corner[e[0]][1], k + corner[e[0]][2]);
						const V3 b = spos(i + corner[e[1]][0], j + corner[e[1]][1], k + corner[e[1]][2]);
						acc = vadd(acc, vmul(vadd(a, b), 0.5f));
						n++;
					}
				cell[((size_t)k * C + j) * C + i] = (int)m.pos.size();
				m.pos.push_back(vmul(acc, 1.f / n));
				lo.push_back(spos(i, j, k));
			}
	// a quad around every sample edge whose ends differ: the four cells sharing it, counter-clockwise around the axis
	// (u x v = axis), turned to face from the kept sample to the empty one
	std::vector<std::vector<int>> nb(m.pos.size());
	auto link = [&](int a, int b) {
		if (std::find(nb[a].begin(), nb[a].end(), b) == nb[a].end()) nb[a].push_back(b);
		if (std::find(nb[b].begin(), nb[b].end(), a) == nb[b].end()) nb[b].push_back(a);
	};
	std::vector<int> quads;
	for (int k = 0; k < S; k++)
		for (int j = 0; j < S; j++)
			for (int i = 0; i < S; i++) {
				const int s0 = sample(i, j, k), p0[3] = { i, j, k };
				for (int a = 0; a < 3; a++) {
					int p1[3] = { i, j, k };
					p1[a]++;
					if (p1[a] >= S) continue;
					const int s1 = sample(p1[0], p1[1], p1[2]);
					if (s0 == s1) continue;
					const int u = (a + 1) % 3, v = (a + 2) % 3;
					int q[4];
					bool ok = true;
					static const int uv[4][2] = { { 0, 0 }, { 1, 0 }, { 1, 1 }, { 0, 1 } };
					for (int c = 0; c < 4 && ok; c++) {
						int cc[3] = { p0[0], p0[1], p0[2] };
						cc[u] += uv[c][0] - 1;
						cc[v] += uv[c][1] - 1;
						ok = cc[0] >= 0 && cc[1] >= 0 && cc[2] >= 0 && cc[0] < C && cc[1] < C && cc[2] < C;
						if (ok) q[c] = cell[((size_t)cc[2] * C + cc[1]) * C + cc[0]];
						ok = ok && q[c] >= 0;
					}
					if (!ok) continue;
					if (!s0) std::swap(q[1], q[3]); // the kept sample is on the +axis side: face the other way
					for (int c = 0; c < 4; c++) {
						quads.push_back(q[c]);
						link(q[c], q[(c + 1) % 4]);
					}
				}
			}
	for (int it = 0; it < p_relax; it++) {
		std::vector<V3> next(m.pos.size());
		for (size_t vi = 0; vi < m.pos.size(); vi++) {
			if (nb[vi].empty()) {
				next[vi] = m.pos[vi];
				continue;
			}
			V3 acc{ 0.f, 0.f, 0.f };
			for (int o : nb[vi]) acc = vadd(acc, m.pos[o]);
			V3 p = vmul(acc, 1.f / nb[vi].size());
			p.x = std::min(lo[vi].x + h, std::max(lo[vi].x, p.x));
			p.y = std::min(lo[vi].y + h, std::max(lo[vi].y, p.y));
			p.z = std::min(lo[vi].z + h, std::max(lo[vi].z, p.z));
			next[vi] = p;
		}
		m.pos.swap(next);
	}
	// each quad as two triangles, split along its shorter diagonal
	for (size_t t = 0; t + 3 < quads.size(); t += 4) {
		const int a = quads[t], b = quads[t + 1], c = quads[t + 2], d = quads[t + 3];
		const V3 ac = vsub(m.pos[c], m.pos[a]), bd = vsub(m.pos[d], m.pos[b]);
		if (dot(ac, ac) <= dot(bd, bd)) m.tri.insert(m.tri.end(), { a, b, c, a, c, d });
		else m.tri.insert(m.tri.end(), { a, b, d, b, c, d });
	}
	// pieces the smoothing pulled together to (almost) a point: a lone voxel's cells all share its centre, so its eight
	// vertices meet there. Nothing to see, and they would only trouble the simplifier.
	std::vector<int> root(m.pos.size());
	for (size_t i = 0; i < root.size(); i++) root[i] = (int)i;
	auto find = [&](int x) {
		while (root[x] != x) x = root[x] = root[root[x]];
		return x;
	};
	for (size_t t = 0; t + 2 < m.tri.size(); t += 3)
		for (int e = 1; e < 3; e++) root[find(m.tri[t + e])] = find(m.tri[t]);
	std::vector<V3> blo(m.pos.size(), V3{ 1e30f, 1e30f, 1e30f }), bhi(m.pos.size(), V3{ -1e30f, -1e30f, -1e30f });
	for (size_t i = 0; i < m.pos.size(); i++) {
		const int r = find((int)i);
		const V3 &p = m.pos[i];
		blo[r] = { std::min(blo[r].x, p.x), std::min(blo[r].y, p.y), std::min(blo[r].z, p.z) };
		bhi[r] = { std::max(bhi[r].x, p.x), std::max(bhi[r].y, p.y), std::max(bhi[r].z, p.z) };
	}
	std::vector<int> kept;
	kept.reserve(m.tri.size());
	for (size_t t = 0; t + 2 < m.tri.size(); t += 3) {
		const int r = find(m.tri[t]);
		const V3 ext = vsub(bhi[r], blo[r]);
		if (dot(ext, ext) < 0.25f * h * h) continue; // under half a voxel across
		kept.insert(kept.end(), { m.tri[t], m.tri[t + 1], m.tri[t + 2] });
	}
	m.tri.swap(kept);
	std::vector<int> remap(m.pos.size(), -1); // only the vertices still used
	std::vector<V3> used;
	for (int &v : m.tri) {
		if (remap[v] < 0) {
			remap[v] = (int)used.size();
			used.push_back(m.pos[v]);
		}
		v = remap[v];
	}
	m.pos.swap(used);
	shell_normals(m);
	return m;
}

// Distance from p to triangle abc (Ericson, "Real-Time Collision Detection", 5.1.5).
inline float point_triangle_distance(const V3 &p, const V3 &a, const V3 &b, const V3 &c) {
	const V3 ab = vsub(b, a), ac = vsub(c, a), ap = vsub(p, a);
	const float d1 = dot(ab, ap), d2 = dot(ac, ap);
	V3 q;
	if (d1 <= 0.f && d2 <= 0.f) q = a;
	else {
		const V3 bp = vsub(p, b);
		const float d3 = dot(ab, bp), d4 = dot(ac, bp);
		const V3 cp = vsub(p, c);
		const float d5 = dot(ab, cp), d6 = dot(ac, cp);
		const float vc = d1 * d4 - d3 * d2, vb = d5 * d2 - d1 * d6, va = d3 * d6 - d5 * d4;
		if (d3 >= 0.f && d4 <= d3) q = b;
		else if (d6 >= 0.f && d5 <= d6) q = c;
		else if (vc <= 0.f && d1 >= 0.f && d3 <= 0.f) q = vadd(a, vmul(ab, d1 / (d1 - d3)));
		else if (vb <= 0.f && d2 >= 0.f && d6 <= 0.f) q = vadd(a, vmul(ac, d2 / (d2 - d6)));
		else if (va <= 0.f && (d4 - d3) >= 0.f && (d5 - d6) >= 0.f) q = vadd(b, vmul(vsub(c, b), (d4 - d3) / ((d4 - d3) + (d5 - d6))));
		else {
			const float den = 1.f / (va + vb + vc);
			q = vadd(a, vadd(vmul(ab, vb * den), vmul(ac, vc * den)));
		}
	}
	const V3 d = vsub(p, q);
	return std::sqrt(dot(d, d));
}

// How far the points (the full shell's vertices) are at most from the triangles (a simplified shell): the
// simplification's real error, measured. Only distances up to p_cap are looked for (a grid of p_cap cells): beyond
// it, returns more than p_cap.
inline float max_deviation(const std::vector<V3> &p_pts, const std::vector<V3> &p_pos, const std::vector<int> &p_tri, float p_cap) {
	if (p_pts.empty() || p_tri.empty()) return p_pts.empty() ? 0.f : 2.f * p_cap;
	V3 lo = p_pts[0], hi = p_pts[0];
	for (const V3 &q : p_pts) {
		lo = { std::min(lo.x, q.x), std::min(lo.y, q.y), std::min(lo.z, q.z) };
		hi = { std::max(hi.x, q.x), std::max(hi.y, q.y), std::max(hi.z, q.z) };
	}
	const float cs = std::max(p_cap, 1e-6f);
	const int nx = (int)((hi.x - lo.x) / cs) + 1, ny = (int)((hi.y - lo.y) / cs) + 1, nz = (int)((hi.z - lo.z) / cs) + 1;
	if ((double)nx * ny * nz > 4e7) return 2.f * p_cap; // (never with a shell: its cap is about a voxel)
	auto ci = [&](float v, float l, int n) { return std::min(n - 1, std::max(0, (int)((v - l) / cs))); };
	std::vector<std::vector<int>> cells((size_t)nx * ny * nz);
	for (size_t t = 0; t + 2 < p_tri.size(); t += 3) { // each triangle in every cell its box (grown by the cap) touches
		const V3 &a = p_pos[p_tri[t]], &b = p_pos[p_tri[t + 1]], &c = p_pos[p_tri[t + 2]];
		const int x0 = ci(std::min({ a.x, b.x, c.x }) - p_cap, lo.x, nx), x1 = ci(std::max({ a.x, b.x, c.x }) + p_cap, lo.x, nx);
		const int y0 = ci(std::min({ a.y, b.y, c.y }) - p_cap, lo.y, ny), y1 = ci(std::max({ a.y, b.y, c.y }) + p_cap, lo.y, ny);
		const int z0 = ci(std::min({ a.z, b.z, c.z }) - p_cap, lo.z, nz), z1 = ci(std::max({ a.z, b.z, c.z }) + p_cap, lo.z, nz);
		for (int z = z0; z <= z1; z++)
			for (int y = y0; y <= y1; y++)
				for (int x = x0; x <= x1; x++) cells[((size_t)z * ny + y) * nx + x].push_back((int)t);
	}
	float worst = 0.f;
	for (const V3 &q : p_pts) {
		float best = 2.f * p_cap;
		for (int t : cells[((size_t)ci(q.z, lo.z, nz) * ny + ci(q.y, lo.y, ny)) * nx + ci(q.x, lo.x, nx)]) {
			best = std::min(best, point_triangle_distance(q, p_pos[p_tri[t]], p_pos[p_tri[t + 1]], p_pos[p_tri[t + 2]]));
			if (best == 0.f) break;
		}
		worst = std::max(worst, best);
		if (worst > p_cap) return worst;
	}
	return worst;
}

} // namespace sc
