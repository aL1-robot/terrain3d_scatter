// How a river's branch turns into its main river when they aren't simulated together. As a river does in a lake (lake.h):
// the main water goes on under the branch, whole. The branch comes to its surface (which slopes and steps, so it is read
// from the main water's mesh), covers its edge across the mouth, and fades out over it.
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <map>
#include <tuple>
#include <unordered_map>
#include <vector>

#include "lake.h"

namespace sc {

// The part of a water mesh within a box, looked up from above.
struct WaterSurface {
	struct Sample {
		bool ok = false; // false: farther than asked
		float d = -1e30f; // metres to the water's edge: > 0 inside, < 0 beside it
		float y = 0.f; // the surface there (beside it: at the nearest place of its edge)
		int v[3] = { 0, 0, 0 }; // the mesh's vertices it lies between, and their weights
		float w[3] = { 1.f, 0.f, 0.f };
	};
	static constexpr float CELL = 4.f;

	// p_pos: x y z per vertex, p_index: triangles. Both must outlive this. Box: x0 z0 x1 z1.
	WaterSurface(const std::vector<float> &p_pos, const std::vector<int> &p_index, float p_x0, float p_z0, float p_x1, float p_z1) :
			pos(p_pos), index(p_index) {
		std::unordered_map<uint64_t, int> count;
		auto outside = [&](int a, int b, int c) {
			const float ax = X(a), bx = X(b), cx = X(c), az = Z(a), bz = Z(b), cz = Z(c);
			return std::max(ax, std::max(bx, cx)) < p_x0 || std::min(ax, std::min(bx, cx)) > p_x1 || std::max(az, std::max(bz, cz)) < p_z0 || std::min(az, std::min(bz, cz)) > p_z1;
		};
		for (size_t t = 0; t + 2 < index.size(); t += 3) {
			const int a = index[t], b = index[t + 1], c = index[t + 2];
			if (outside(a, b, c)) continue;
			put(tris, (int)t, std::min(X(a), std::min(X(b), X(c))), std::min(Z(a), std::min(Z(b), Z(c))), std::max(X(a), std::max(X(b), X(c))), std::max(Z(a), std::max(Z(b), Z(c))));
			for (int k = 0; k < 3; k++) count[key(index[t + k], index[t + (k + 1) % 3])]++;
		}
		for (const auto &e : count) { // the water's edge: sides of one triangle (not those where the box cuts the mesh)
			const int a = (int)(e.first >> 32), b = (int)(uint32_t)e.first;
			if (e.second != 1 || outside(a, b, b)) continue;
			put(sides, (int)edges.size(), std::min(X(a), X(b)), std::min(Z(a), Z(b)), std::max(X(a), X(b)), std::max(Z(a), Z(b)));
			edges.push_back({ a, b });
		}
	}

	// The topmost water at a place, if there is any.
	bool top(float p_x, float p_z, float &r_y) const {
		Sample s;
		if (!over(p_x, p_z, s)) return false;
		r_y = s.y;
		return true;
	}

	bool empty() const { return tris.empty() || edges.empty(); }

	Sample at(float p_x, float p_z, float p_reach) const {
		Sample s;
		const bool in = over(p_x, p_z, s);
		float best = p_reach;
		const int cx = at_cell(p_x), cz = at_cell(p_z), rings = (int)std::ceil(p_reach / CELL);
		for (int r = 0; r <= rings && (float)(r - 1) * CELL < best; r++)
			for (int gz = cz - r; gz <= cz + r; gz++)
				for (int gx = cx - r; gx <= cx + r; gx += (gz == cz - r || gz == cz + r || r == 0) ? 1 : 2 * r) {
					const auto f = sides.find(cell(gx, gz));
					if (f == sides.end()) continue;
					for (int e : f->second) {
						const int a = edges[e].first, b = edges[e].second;
						const float vx = X(b) - X(a), vz = Z(b) - Z(a), l2 = vx * vx + vz * vz;
						const float u = l2 > 1e-12f ? std::min(1.f, std::max(0.f, ((p_x - X(a)) * vx + (p_z - Z(a)) * vz) / l2)) : 0.f;
						const float d = std::hypot(p_x - X(a) - vx * u, p_z - Z(a) - vz * u);
						if (d >= best) continue;
						best = d;
						if (in) continue;
						s.ok = true;
						s.y = Y(a) + (Y(b) - Y(a)) * u;
						s.v[0] = a, s.v[1] = b, s.v[2] = b;
						s.w[0] = 1.f - u, s.w[1] = u, s.w[2] = 0.f;
					}
				}
		if (in) s.ok = true;
		if (s.ok) s.d = in ? best : -best;
		return s;
	}

private:
	bool over(float p_x, float p_z, Sample &r_s) const {
		bool in = false;
		const auto it = tris.find(cell(at_cell(p_x), at_cell(p_z)));
		if (it != tris.end())
			for (int t : it->second) {
				const int a = index[t], b = index[t + 1], c = index[t + 2];
				const float ux = X(b) - X(a), uz = Z(b) - Z(a), vx = X(c) - X(a), vz = Z(c) - Z(a), px = p_x - X(a), pz = p_z - Z(a);
				const float det = ux * vz - uz * vx;
				if (std::fabs(det) < 1e-9f) continue;
				const float wb = (px * vz - pz * vx) / det, wc = (ux * pz - uz * px) / det;
				if (wb < -1e-4f || wc < -1e-4f || wb + wc > 1.0001f) continue;
				const float y = Y(a) + (Y(b) - Y(a)) * wb + (Y(c) - Y(a)) * wc;
				if (in && y <= r_s.y) continue; // the topmost
				in = true;
				r_s.y = y;
				r_s.v[0] = a, r_s.v[1] = b, r_s.v[2] = c;
				r_s.w[0] = 1.f - wb - wc, r_s.w[1] = wb, r_s.w[2] = wc;
			}
		return in;
	}
	const std::vector<float> &pos;
	const std::vector<int> &index;
	std::unordered_map<int64_t, std::vector<int>> tris, sides;
	std::vector<std::pair<int, int>> edges;
	float X(int i) const { return pos[(size_t)i * 3]; }
	float Y(int i) const { return pos[(size_t)i * 3 + 1]; }
	float Z(int i) const { return pos[(size_t)i * 3 + 2]; }
	static uint64_t key(int a, int b) { return ((uint64_t)(uint32_t)std::min(a, b) << 32) | (uint32_t)std::max(a, b); }
	static int64_t cell(int x, int z) { return (int64_t)(((uint64_t)(uint32_t)x << 32) | (uint32_t)z); }
	static int at_cell(float v) { return (int)std::floor(v / CELL); }
	static void put(std::unordered_map<int64_t, std::vector<int>> &r_grid, int p_id, float x0, float z0, float x1, float z1) {
		for (int z = at_cell(z0); z <= at_cell(z1); z++)
			for (int x = at_cell(x0); x <= at_cell(x1); x++) r_grid[cell(x, z)].push_back(p_id);
	}
};

// A branch's water mesh over its main river's. Its triangles there are split up, so that it follows the main surface.
struct RiverJoin {
	struct Vert {
		int v[3]; // the branch's vertices it lies between, and their weights
		float w[3];
		float y;
		float fade = 1.f; // 1 the branch .. 0 only the main water is seen
		float flat = 0.f; // 0 as it was .. 1 the main surface (normal, steepness, foam)
		float turn = 0.f; // 0 its own current .. 1 the main river's
		WaterSurface::Sample main; // what it takes them from
	};
	std::vector<Vert> verts;
	std::vector<int> index;
	bool any = false; // false: it doesn't reach the main water, nothing else is filled in
	float gap = 0.f; // how far (m) its own surface lies under the main one along the main water's edge
};

inline RiverJoin river_join(const std::vector<float> &p_pos, const std::vector<int> &p_index, const WaterSurface &p_main, float p_width) {
	RiverJoin out;
	const int n = (int)p_pos.size() / 3;
	const float reach = std::min(20.f, std::max(6.f, 3.f * p_width)); // how far up the branch the main level backs up
	const float rim = std::min(2.f, std::max(0.8f, 0.3f * p_width)); // the fade along the branch's own edge in the main water
	auto P = [&](int i, int k) { return p_pos[(size_t)i * 3 + k]; };
	std::vector<WaterSurface::Sample> S(n);
	float most = 0.f, sum = 0.f, above = 0.f;
	int c = 0;
	for (int i = 0; i < n; i++) {
		S[i] = p_main.at(P(i, 0), P(i, 2), reach);
		if (!S[i].ok) continue;
		most = std::max(most, S[i].d);
		if (std::fabs(S[i].d) < 1.5f) {
			sum += S[i].y - P(i, 1);
			above += std::max(0.f, P(i, 1) - S[i].y);
			c++;
		}
	}
	if (most < 0.5f) return out;
	out.any = true;
	out.gap = c > 0 ? sum / (float)c : 0.f;

	// split the triangles near and in the main water
	auto near = [&](size_t t) { return S[p_index[t]].ok || S[p_index[t + 1]].ok || S[p_index[t + 2]].ok; };
	float longest = 0.f;
	int64_t touched = 0;
	for (size_t t = 0; t + 2 < p_index.size(); t += 3) {
		if (!near(t)) continue;
		touched++;
		for (int k = 0; k < 3; k++) {
			const int a = p_index[t + k], b = p_index[t + (k + 1) % 3];
			longest = std::max(longest, std::hypot(P(a, 0) - P(b, 0), P(a, 2) - P(b, 2)));
		}
	}
	int split = std::min(12, std::max(1, (int)std::ceil(longest / std::min(1.f, std::max(0.35f, p_width / 12.f)))));
	while (split > 1 && touched * split * split > 60000) split--;
	out.verts.resize(n);
	for (int i = 0; i < n; i++) out.verts[i] = { { i, i, i }, { 1.f, 0.f, 0.f }, P(i, 1) };
	std::map<std::tuple<int, int, int>, int> on_side; // shared by the triangles on both sides of an edge: no cracks
	std::vector<int> tri;
	std::vector<int> grid((size_t)(split + 1) * (split + 1));
	for (size_t t = 0; t + 2 < p_index.size(); t += 3) {
		const int v[3] = { p_index[t], p_index[t + 1], p_index[t + 2] };
		if (split == 1 || !near(t)) {
			tri.insert(tri.end(), v, v + 3);
			continue;
		}
		auto side = [&](int a, int b, int k) { // k / split of the way from a to b
			if (k == 0) return a;
			if (k == split) return b;
			if (a > b) {
				std::swap(a, b);
				k = split - k;
			}
			const auto it = on_side.insert({ std::make_tuple(a, b, k), (int)out.verts.size() });
			if (it.second) {
				const float w = (float)k / (float)split;
				out.verts.push_back({ { a, b, b }, { 1.f - w, w, 0.f }, P(a, 1) + (P(b, 1) - P(a, 1)) * w });
			}
			return it.first->second;
		};
		auto G = [&](int i, int j) -> int & { return grid[(size_t)i * (split + 1) + j]; }; // i toward v1, j toward v2
		for (int i = 0; i <= split; i++)
			for (int j = 0; i + j <= split; j++) {
				if (j == 0) G(i, j) = side(v[0], v[1], i);
				else if (i == 0) G(i, j) = side(v[0], v[2], j);
				else if (i + j == split) G(i, j) = side(v[1], v[2], j);
				else {
					const float w1 = (float)i / (float)split, w2 = (float)j / (float)split;
					G(i, j) = (int)out.verts.size();
					out.verts.push_back({ { v[0], v[1], v[2] }, { 1.f - w1 - w2, w1, w2 }, P(v[0], 1) * (1.f - w1 - w2) + P(v[1], 1) * w1 + P(v[2], 1) * w2 });
				}
			}
		for (int i = 0; i < split; i++)
			for (int j = 0; i + j < split; j++) {
				const int a[3] = { G(i, j), G(i + 1, j), G(i, j + 1) };
				tri.insert(tri.end(), a, a + 3);
				if (i + j + 1 < split) {
					const int b[3] = { G(i + 1, j), G(i + 1, j + 1), G(i, j + 1) };
					tri.insert(tri.end(), b, b + 3);
				}
			}
	}

	// how far in it has come to the main surface, and from where to where it fades
	const float high = c > 0 ? above / (float)c : 0.f;
	const float down = std::max(0.3f, std::min(std::min(15.f, 2.f + 4.f * high), 0.6f * most));
	const float from = 0.75f * down, over = std::max(0.2f, std::min(std::min(12.f, std::max(4.f, 1.2f * p_width)), most - from));
	// the branch's own edge where it lies in the main water: it fades along it too
	float x0 = 1e30f, z0 = 1e30f, x1 = -1e30f, z1 = -1e30f;
	for (int i = 0; i < n; i++)
		if (S[i].ok) {
			x0 = std::min(x0, P(i, 0) - rim), x1 = std::max(x1, P(i, 0) + rim);
			z0 = std::min(z0, P(i, 2) - rim), z1 = std::max(z1, P(i, 2) + rim);
		}
	const WaterSurface own(p_pos, p_index, x0, z0, x1, z1);
	for (int i = 0; i < (int)out.verts.size(); i++) {
		RiverJoin::Vert &v = out.verts[i];
		float x = 0.f, z = 0.f;
		for (int k = 0; k < 3; k++) {
			x += P(v.v[k], 0) * v.w[k];
			z += P(v.v[k], 2) * v.w[k];
		}
		v.main = i < n ? S[i] : p_main.at(x, z, reach);
		if (!v.main.ok) continue;
		const float d = v.main.d, want = v.main.y + LakeBlend::LIFT, y = v.y;
		if (d <= 0.f) {
			v.y = y + std::max(0.f, want - y) * (1.f - lake_ease(-d / reach));
			continue;
		}
		// (the edge counts from half a metre into the main water: at the main water's own edge the banks hold both)
		const float e = own.at(x, z, rim).d;
		const float at_edge = 1.f - (1.f - lake_ease(std::max(0.f, e) / rim)) * lake_ease(d / 0.5f);
		v.flat = std::max(lake_ease(d / down), (1.f - at_edge) * lake_ease(2.f * d / down));
		v.y = std::max(y, want) + (want - std::max(y, want)) * v.flat;
		v.turn = lake_ease(d / (from + 0.5f * over));
		v.fade = at_edge * (1.f - lake_ease((d - from) / over));
	}
	// Between its vertices the main surface may still rise over it (a step, or rows folded over each other in a bend):
	// lifted there, or the main water would show through in patches.
	for (int pass = 0; pass < 2; pass++)
		for (size_t t = 0; t + 2 < tri.size(); t += 3) {
			RiverJoin::Vert *q[3] = { &out.verts[tri[t]], &out.verts[tri[t + 1]], &out.verts[tri[t + 2]] };
			if (std::max(q[0]->main.d, std::max(q[1]->main.d, q[2]->main.d)) <= 0.f || q[0]->fade + q[1]->fade + q[2]->fade <= 0.f) continue;
			float x[3] = { 0.f, 0.f, 0.f }, z[3] = { 0.f, 0.f, 0.f };
			for (int i = 0; i < 3; i++)
				for (int k = 0; k < 3; k++) {
					x[i] += P(q[i]->v[k], 0) * q[i]->w[k];
					z[i] += P(q[i]->v[k], 2) * q[i]->w[k];
				}
			static const float at[4][3] = { { 0.5f, 0.5f, 0.f }, { 0.f, 0.5f, 0.5f }, { 0.5f, 0.f, 0.5f }, { 1.f / 3.f, 1.f / 3.f, 1.f / 3.f } };
			for (const float *w : at) {
				float y;
				if (!p_main.top(x[0] * w[0] + x[1] * w[1] + x[2] * w[2], z[0] * w[0] + z[1] * w[1] + z[2] * w[2], y)) continue;
				const float low = y + 0.5f * LakeBlend::LIFT - (q[0]->y * w[0] + q[1]->y * w[1] + q[2]->y * w[2]);
				if (low <= 0.f) continue;
				for (RiverJoin::Vert *v : q) v->y += std::min(0.25f, low);
			}
		}
	for (size_t t = 0; t + 2 < tri.size(); t += 3)
		if (out.verts[tri[t]].fade + out.verts[tri[t + 1]].fade + out.verts[tri[t + 2]].fade > 0.f) out.index.insert(out.index.end(), &tri[t], &tri[t] + 3);
	return out;
}

} // namespace sc
