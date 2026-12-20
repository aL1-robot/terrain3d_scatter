// Lakes (TerrainArea mode Lake): the basin, where rivers meet the lake, and how a river's water turns into the lake's.
// Engine-free, unit-tested in tests/core_test.cpp.
//
// The lake is one flat surface at one level. A river keeps its own water mesh, fixed-level or simulated: where it enters or
// leaves, its surface is brought to the lake's level and it fades out over the lake's water, which goes on under it. Both
// are drawn complete (colour, refraction, reflection), so the fade is a plain cross-fade: no edge, whatever the two look
// like, and a simulated river needs no new simulation for it.
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <memory>
#include <unordered_map>
#include <vector>

namespace sc {

inline float value_noise(uint64_t seed, float x, float y); // scatter_core.h

inline float lake_ease(float t) {
	t = std::min(1.f, std::max(0.f, t));
	return t * t * (3.f - 2.f * t);
}

// The outline as a grid of signed distances: metres inside (> 0) or outside (< 0), down to -margin.
struct LakeShape {
	std::vector<float> px, pz;
	float x0 = 0.f, z0 = 0.f, cell = 1.f, margin = 0.f, deepest = 0.f;
	int nx = 0, nz = 0;
	std::vector<float> sd;

	bool valid() const { return nx > 1 && nz > 1; }
	float exact(float x, float z, const std::vector<int> *p_edges = nullptr, float *r_ox = nullptr, float *r_oz = nullptr) const {
		const int n = (int)px.size();
		float best = 1e30f;
		auto edge = [&](int k) {
			const int q = (k + 1) % n;
			const float ax = px[k], az = pz[k], vx = px[q] - ax, vz = pz[q] - az, l2 = vx * vx + vz * vz;
			const float u = l2 > 1e-12f ? std::min(1.f, std::max(0.f, ((x - ax) * vx + (z - az) * vz) / l2)) : 0.f;
			const float ex = ax + vx * u, ez = az + vz * u, d = (x - ex) * (x - ex) + (z - ez) * (z - ez);
			if (d < best) {
				best = d;
				if (r_ox) *r_ox = ex;
				if (r_oz) *r_oz = ez;
			}
		};
		if (p_edges) for (int k : *p_edges) edge(k);
		else for (int k = 0; k < n; k++) edge(k);
		return std::sqrt(best);
	}
	// p_x / p_z: the closed outline; p_margin: how far outside it distances are kept
	void build(const std::vector<float> &p_x, const std::vector<float> &p_z, float p_cell, float p_margin) {
		px = p_x;
		pz = p_z;
		sd.clear();
		nx = nz = 0;
		deepest = 0.f;
		const int n = (int)px.size();
		if (n < 3) return;
		margin = std::max(1.f, p_margin);
		cell = std::max(0.1f, p_cell);
		const auto bx = std::minmax_element(px.begin(), px.end()), bz = std::minmax_element(pz.begin(), pz.end());
		const double w = *bx.second - *bx.first + 2.0 * margin, h = *bz.second - *bz.first + 2.0 * margin;
		while (w / cell * h / cell > 4.0e6) cell *= 2.f; // very large lakes: distances every other vertex, blended between
		x0 = std::floor((*bx.first - margin) / cell) * cell;
		z0 = std::floor((*bz.first - margin) / cell) * cell;
		nx = (int)std::ceil((*bx.second + margin - x0) / cell) + 2;
		nz = (int)std::ceil((*bz.second + margin - z0) / cell) + 2;
		sd.assign((size_t)nx * nz, -margin);
		const int T = 16;
		const float half = 0.5f * T * cell * 1.41421356f;
		std::vector<float> xs;
		std::vector<std::vector<int>> near((size_t)(nx + T - 1) / T);
		for (int j = 0; j < nz; j++) {
			const float z = z0 + j * cell;
			if (j % T == 0) // the edges that can be the nearest somewhere in each tile
				for (int t = 0; t < (int)near.size(); t++) {
					const float cx = x0 + (t + 0.5f) * T * cell, cz = z0 + (j + 0.5f * T) * cell;
					std::vector<float> d(n);
					float lo = 1e30f;
					std::vector<int> one(1);
					for (int k = 0; k < n; k++) {
						one[0] = k;
						d[k] = exact(cx, cz, &one);
						lo = std::min(lo, d[k]);
					}
					near[t].clear();
					if (lo > margin + half && !inside(cx, cz)) continue;
					for (int k = 0; k < n; k++)
						if (d[k] <= lo + 2.f * half) near[t].push_back(k);
				}
			xs.clear();
			for (int k = 0; k < n; k++) {
				const int q = (k + 1) % n;
				if ((pz[k] <= z) != (pz[q] <= z)) xs.push_back(px[k] + (z - pz[k]) / (pz[q] - pz[k]) * (px[q] - px[k]));
			}
			std::sort(xs.begin(), xs.end());
			for (int i = 0; i < nx; i++) {
				const std::vector<int> &e = near[i / T];
				if (e.empty()) continue;
				const float x = x0 + i * cell;
				const bool in = (std::upper_bound(xs.begin(), xs.end(), x) - xs.begin()) & 1;
				const float d = exact(x, z, &e);
				sd[(size_t)j * nx + i] = in ? d : -std::min(d, margin);
				if (in) deepest = std::max(deepest, d);
			}
		}
	}
	bool inside(float x, float z) const {
		bool in = false;
		const int n = (int)px.size();
		for (int k = 0, q = n - 1; k < n; q = k++)
			if ((pz[k] <= z) != (pz[q] <= z) && x < px[k] + (z - pz[k]) / (pz[q] - pz[k]) * (px[q] - px[k])) in = !in;
		return in;
	}
	float at(float x, float z) const {
		if (!valid()) return -1e30f;
		const float fx = (x - x0) / cell, fz = (z - z0) / cell;
		if (fx < 0.f || fz < 0.f || fx > nx - 1 || fz > nz - 1) return -margin;
		const int i = std::min(nx - 2, (int)fx), j = std::min(nz - 2, (int)fz);
		const float u = fx - i, v = fz - j;
		const float *a = &sd[(size_t)j * nx + i], *b = a + nx;
		return (a[0] * (1.f - u) + a[1] * u) * (1.f - v) + (b[0] * (1.f - u) + b[1] * u) * v;
	}
};

struct LakeDef {
	std::shared_ptr<const LakeShape> shape;
	float level = 0.f; // the water
	float depth = 3.f; // m below it in the middle; 0: the ground stays as it is
	float shore = 10.f; // m from the outline to the full depth
	float bank = 6.f; // m outside the outline over which higher ground comes down to the shore
	float wetness = 0.f;
	int bed_texture = -1;
	float texture_blend = 0.f; // m outside the outline over which the bed's texture fades into the ground
	static constexpr float RIM = 0.15f; // m: the shore at the outline lies this far above the water
	float shore_width() const { return std::max(0.5f, std::min(shore, 0.8f * shape->deepest)); } // a small lake still gets its depth
	// The ground at p_sd metres inside the outline. Only ever dug: a hollow deeper than the basin, and the channel of a river
	// that runs in or out, stay as they are.
	float ground(float p_sd, float p_h) const {
		if (depth <= 0.f) return p_h;
		const float top = level + RIM;
		if (p_sd >= 0.f) return std::min(p_h, top - (depth + RIM) * lake_ease(p_sd / shore_width()));
		if (p_h <= top || bank <= 0.f || -p_sd >= bank) return p_h;
		return top + (p_h - top) * lake_ease(-p_sd / bank);
	}
	// The same with a river's channel (p_carve: what the path adds to p_h, < 0 where it digs): the channel comes down with
	// the bank around it, as deep under it as before, and ends in the basin. Left at its own height it would be shallower the
	// nearer the lake, and its water would run over its sides there. Never dug deeper than the lake.
	float ground(float p_sd, float p_h, float p_carve) const {
		const float own = p_h + p_carve;
		if (p_carve >= 0.f || depth <= 0.f) return ground(p_sd, own);
		const float w = p_sd <= 0.f ? 1.f : 1.f - lake_ease(p_sd / shore_width());
		const float with = std::max(ground(p_sd, p_h) + p_carve * w, level - depth);
		return std::min(ground(p_sd, own), with);
	}
	// how far outside the outline it changes the ground
	float outer() const { return std::max(bank, bed_texture >= 0 ? texture_blend : 0.f); }
	// 0..1: how much of the bed's texture is seen: all of it in the lake, fading up the shore with an uneven edge
	float paint(float p_sd, float p_x, float p_z) const {
		if (bed_texture < 0) return 0.f;
		if (p_sd >= 0.f) return 1.f;
		const float t = -p_sd / std::max(1e-3f, texture_blend);
		if (t >= 1.f) return 0.f;
		const float size = std::max(1.f, 0.6f * texture_blend);
		const float n = 0.65f * value_noise(0x1A4Eull, p_x / size, p_z / size) + 0.35f * value_noise(0x1A4Full, p_x * 2.7f / size, p_z * 2.7f / size);
		return 1.f - lake_ease(t + 2.4f * (n - 0.5f) * t * (1.f - t)); // (the noise dies at both ends)
	}
	// 0..1: ground under the water, and what its small waves and the soil draw up beside it
	float wet(float p_sd, float p_h) const {
		const float above = p_h - level;
		float w = above <= 0.f ? 1.f : std::exp(-above / 0.25f);
		if (p_sd < 0.f) w *= 1.f - lake_ease(-p_sd / 3.f);
		return wetness * w;
	}
};

// Where a river's centre line crosses the outline.
struct LakeMouth {
	int sample = 0; // the first sample on the other side
	float x = 0.f, z = 0.f, dx = 0.f, dz = 1.f; // direction downstream
	float hw = 1.f, speed = 0.f;
	bool into = true; // false: the river leaves the lake here
};
// p_reversed: the line is drawn from the mouth up
inline std::vector<LakeMouth> lake_mouths(const LakeShape &p_shape, const std::vector<float> &p_x, const std::vector<float> &p_z, const std::vector<float> &p_width, bool p_reversed = false) {
	std::vector<LakeMouth> out;
	const int n = (int)p_x.size();
	float before = n > 0 ? p_shape.at(p_x[0], p_z[0]) : 0.f;
	for (int i = 1; i < n; i++) {
		const float d = p_shape.at(p_x[i], p_z[i]);
		if ((before > 0.f) != (d > 0.f)) {
			LakeMouth m;
			const float u = std::fabs(before - d) > 1e-6f ? before / (before - d) : 0.f;
			m.sample = i;
			m.x = p_x[i - 1] + (p_x[i] - p_x[i - 1]) * u;
			m.z = p_z[i - 1] + (p_z[i] - p_z[i - 1]) * u;
			float dx = p_x[i] - p_x[i - 1], dz = p_z[i] - p_z[i - 1];
			const float l = std::max(1e-6f, std::sqrt(dx * dx + dz * dz)), s = p_reversed ? -1.f : 1.f;
			m.dx = s * dx / l;
			m.dz = s * dz / l;
			m.hw = 0.5f * p_width[i];
			m.into = (d > 0.f) != p_reversed;
			out.push_back(m);
		}
		before = d;
	}
	return out;
}

// A fixed-level river's levels (rows in downstream order) where it meets a lake: never under the lake's level inside and,
// upstream of it, as far as the lake backs up into the channel. A river that leaves starts at the lake's level and eases
// into its own. p_sd: metres inside; p_along: metres; p_bed: the bed; p_width: the river's.
inline void lake_river_levels(std::vector<float> &r_level, const std::vector<float> &p_sd, const std::vector<float> &p_along, const std::vector<float> &p_bed, const std::vector<float> &p_width, float p_lake) {
	const int n = (int)r_level.size();
	const std::vector<float> own = r_level;
	for (int i = 0; i < n; i++) {
		if (p_sd[i] <= 0.f) continue;
		r_level[i] = std::max(own[i], p_lake);
		for (int k = i - 1; k >= 0 && p_sd[k] <= 0.f && own[k] < p_lake; k--) r_level[k] = p_lake;
		if (i + 1 < n && p_sd[i + 1] <= 0.f) { // it leaves here
			const float reach = std::max(6.f, 3.f * p_width[i]);
			r_level[i] = p_lake;
			for (int k = i - 1; k >= 0 && p_sd[k] > 0.f && own[k] < own[i] + 0.5f; k--) r_level[k] = p_lake; // its first metres lie in the lake
			for (int k = i + 1; k < n && p_sd[k] <= 0.f; k++) {
				const float w = 1.f - lake_ease((p_along[k] - p_along[i]) / reach);
				const float l = own[k] > p_lake ? p_lake : own[k] + (p_lake - own[k]) * w;
				if (own[k] <= p_lake && w <= 0.f) break;
				r_level[k] = std::max(l, p_bed[k] + 0.03f);
			}
		}
	}
}

// A river's water mesh where it meets lakes.
struct LakeWater {
	const LakeShape *shape = nullptr;
	float level = 0.f;
};
struct LakeBlend {
	std::vector<float> y; // per vertex: its height
	std::vector<float> fade; // 1 the river .. 0 only the lake is seen
	std::vector<float> calm; // 0 as it was .. 1 flat lake water (normal, steepness, speed)
	std::vector<int> index; // the triangles that are still seen
	bool any = false;
	static constexpr float LIFT = 0.012f; // m over the lake: both write depth, and the river is drawn over the lake
};
// p_pos: x y z per vertex; p_width: the river's (how far its current is seen in the lake)
inline LakeBlend lake_blend(const std::vector<float> &p_pos, const std::vector<int> &p_index, const std::vector<LakeWater> &p_lakes, float p_width) {
	LakeBlend out;
	const int n = (int)p_pos.size() / 3;
	out.y.resize(n);
	for (int i = 0; i < n; i++) out.y[i] = p_pos[(size_t)i * 3 + 1];
	out.fade.assign(n, 1.f);
	out.calm.assign(n, 0.f);
	const float rim = std::min(2.f, std::max(0.8f, 0.3f * p_width)); // the fade along the mesh's own edge in the lake
	std::vector<float> d(n), edge;
	std::vector<std::pair<int, int>> open;
	for (const LakeWater &lake : p_lakes) {
		float most = -1e30f, sum = 0.f;
		int c = 0;
		for (int i = 0; i < n; i++) {
			d[i] = lake.shape->at(p_pos[(size_t)i * 3], p_pos[(size_t)i * 3 + 2]);
			most = std::max(most, d[i]);
			if (std::fabs(d[i]) < 1.5f) {
				sum += out.y[i] - lake.level;
				c++;
			}
		}
		const float reach = std::min(0.95f * lake.shape->margin, std::max(6.f, 3.f * p_width));
		if (most <= -reach) continue;
		if (!out.any) { // the mesh's open edges: used by one triangle
			std::unordered_map<uint64_t, int> count;
			auto key = [](int a, int b) { return ((uint64_t)(uint32_t)std::min(a, b) << 32) | (uint32_t)std::max(a, b); };
			for (size_t t = 0; t + 2 < p_index.size(); t += 3)
				for (int k = 0; k < 3; k++) count[key(p_index[t + k], p_index[t + (k + 1) % 3])]++;
			for (const auto &e : count)
				if (e.second == 1) open.push_back({ (int)(e.first >> 32), (int)(uint32_t)e.first });
			out.any = true;
		}
		// metres to the mesh's edge, for vertices within `rim` of an edge that lies in the lake
		edge.assign(n, 1e30f);
		{
			std::unordered_map<int64_t, std::vector<int>> grid;
			auto cell = [&](int x, int z) { return ((int64_t)x << 32) ^ (uint32_t)z; };
			for (int i = 0; i < n; i++)
				if (d[i] > 0.f) grid[cell((int)std::floor(p_pos[(size_t)i * 3] / 4.f), (int)std::floor(p_pos[(size_t)i * 3 + 2] / 4.f))].push_back(i);
			for (const auto &e : open) {
				if (d[e.first] < 0.5f || d[e.second] < 0.5f) continue;
				const float ax = p_pos[(size_t)e.first * 3], az = p_pos[(size_t)e.first * 3 + 2], bx = p_pos[(size_t)e.second * 3], bz = p_pos[(size_t)e.second * 3 + 2];
				const float vx = bx - ax, vz = bz - az, l2 = vx * vx + vz * vz;
				for (int gz = (int)std::floor((std::min(az, bz) - rim) / 4.f); gz <= (int)std::floor((std::max(az, bz) + rim) / 4.f); gz++)
					for (int gx = (int)std::floor((std::min(ax, bx) - rim) / 4.f); gx <= (int)std::floor((std::max(ax, bx) + rim) / 4.f); gx++) {
						const auto it = grid.find(cell(gx, gz));
						if (it == grid.end()) continue;
						for (int i : it->second) {
							const float x = p_pos[(size_t)i * 3], z = p_pos[(size_t)i * 3 + 2];
							const float u = l2 > 1e-12f ? std::min(1.f, std::max(0.f, ((x - ax) * vx + (z - az) * vz) / l2)) : 0.f;
							edge[i] = std::min(edge[i], std::hypot(x - ax - vx * u, z - az - vz * u));
						}
					}
			}
		}
		// how far in it has come down to the lake, and from where to where it fades
		const float high = c > 0 ? std::max(0.f, sum / (float)c) : 0.f;
		const float down = std::max(0.5f, std::min(std::min(15.f, 2.f + 4.f * high), 0.6f * most));
		const float from = 0.75f * down, over = std::max(0.5f, std::min(std::min(12.f, std::max(4.f, 1.2f * p_width)), most - from));
		const float want = lake.level + LakeBlend::LIFT;
		for (int i = 0; i < n; i++) {
			if (d[i] <= -reach) continue;
			const float y = out.y[i];
			if (d[i] <= 0.f) {
				out.y[i] = y + std::max(0.f, want - y) * (1.f - lake_ease(-d[i] / reach));
				continue;
			}
			const float at_edge = lake_ease(edge[i] / rim);
			const float flat = std::max(lake_ease(d[i] / down), (1.f - at_edge) * lake_ease(2.f * d[i] / down)); // (at once along the edge would be a step)
			out.y[i] = std::max(y, want) + (want - std::max(y, want)) * flat;
			out.calm[i] = std::max(out.calm[i], flat);
			out.fade[i] = std::min(out.fade[i], at_edge * (1.f - lake_ease((d[i] - from) / over)));
		}
	}
	for (size_t t = 0; t + 2 < p_index.size(); t += 3)
		if (out.fade[p_index[t]] + out.fade[p_index[t + 1]] + out.fade[p_index[t + 2]] > 0.f)
			for (int k = 0; k < 3; k++) out.index.push_back(p_index[t + k]);
	return out;
}

// The lake's own current at a place: where a river runs in, a jet that goes on at its speed for a few widths, spreads and
// dies (a plane jet's speed falls with the root of the distance, and a lake's bed and still water stop it sooner); where one
// leaves, the water gathers toward it.
inline void lake_current(const std::vector<LakeMouth> &p_mouths, float x, float z, float &r_u, float &r_v) {
	for (const LakeMouth &m : p_mouths) {
		const float w = 2.f * std::max(0.25f, m.hw), rx = x - m.x, rz = z - m.z;
		if (m.into) {
			const float along = rx * m.dx + rz * m.dz, side = rx * m.dz - rz * m.dx, a = std::max(0.f, along);
			const float b = m.hw + 0.11f * a; // half width of the jet
			const float q = side / b;
			const float v = m.speed * std::min(1.f, std::sqrt(5.f * w / std::max(1e-3f, a))) * std::exp(-a / (5.f * w)) * std::exp(-0.7f * q * q * q * q) * (along < 0.f ? std::exp(along / w) : 1.f);
			// it opens like a fan
			const float open = 0.11f * std::max(-1.5f, std::min(1.5f, q));
			r_u += v * (m.dx + m.dz * open);
			r_v += v * (m.dz - m.dx * open);
		} else {
			const float r = std::sqrt(rx * rx + rz * rz);
			const float near = std::min(1.f, r / m.hw); // at the mouth: the river's own direction
			const float v = m.speed * m.hw / std::max(m.hw, r) * std::exp(-r / (5.f * w));
			const float dx = r > 1e-3f ? -rx / r : m.dx, dz = r > 1e-3f ? -rz / r : m.dz;
			r_u += v * (m.dx + (dx - m.dx) * near);
			r_v += v * (m.dz + (dz - m.dz) * near);
		}
	}
}

// The lake's surface: a grid over the outline (its outermost vertices on it), and on into the channels of its rivers, where
// it fades out under their water.
struct LakeMesh {
	std::vector<float> x, z, fade;
	std::vector<int> index; // clockwise from above
};
inline LakeMesh lake_mesh(const LakeShape &p_shape, const std::vector<LakeMouth> &p_mouths, float p_cell) {
	LakeMesh out;
	if (!p_shape.valid()) return out;
	const auto bx = std::minmax_element(p_shape.px.begin(), p_shape.px.end()), bz = std::minmax_element(p_shape.pz.begin(), p_shape.pz.end());
	const float ext = 2.f;
	float cell = std::max(0.25f, p_cell);
	while ((double)(*bx.second - *bx.first) / cell * (*bz.second - *bz.first) / cell > 60000.0) cell *= 1.25f;
	const float x0 = std::floor((*bx.first - ext) / cell) * cell, z0 = std::floor((*bz.first - ext) / cell) * cell;
	const int nx = (int)std::ceil((*bx.second + ext - x0) / cell) + 1, nz = (int)std::ceil((*bz.second + ext - z0) / cell) + 1;
	std::vector<float> d((size_t)nx * nz);
	for (int j = 0; j < nz; j++)
		for (int i = 0; i < nx; i++) d[(size_t)j * nx + i] = p_shape.at(x0 + i * cell, z0 + j * cell);
	auto channel = [&](float x, float z) {
		for (const LakeMouth &m : p_mouths)
			if (std::fabs((x - m.x) * m.dz - (z - m.z) * m.dx) < m.hw + 1.f && std::fabs((x - m.x) * m.dx + (z - m.z) * m.dz) < 2.f * m.hw + ext + cell) return true;
		return false;
	};
	std::vector<int> at((size_t)nx * nz, -1);
	auto vertex = [&](int i, int j) {
		int &v = at[(size_t)j * nx + i];
		if (v >= 0) return v;
		float x = x0 + i * cell, z = z0 + j * cell, f = 1.f;
		const float s = d[(size_t)j * nx + i];
		if (s < 0.f) {
			if (channel(x, z)) f = 1.f - lake_ease(-s / ext);
			else { // onto the outline: the shore beyond may drop below the water
				float ox = x, oz = z;
				p_shape.exact(x, z, nullptr, &ox, &oz);
				x = ox;
				z = oz;
			}
		}
		v = (int)out.x.size();
		out.x.push_back(x);
		out.z.push_back(z);
		out.fade.push_back(f);
		return v;
	};
	for (int j = 0; j + 1 < nz; j++)
		for (int i = 0; i + 1 < nx; i++) {
			const float a = d[(size_t)j * nx + i], b = d[(size_t)j * nx + i + 1], c = d[(size_t)(j + 1) * nx + i], e = d[(size_t)(j + 1) * nx + i + 1];
			const float most = std::max(std::max(a, b), std::max(c, e));
			if (most <= 0.f && !(most > -ext && channel(x0 + (i + 0.5f) * cell, z0 + (j + 0.5f) * cell))) continue;
			const int va = vertex(i, j), vb = vertex(i + 1, j), vc = vertex(i, j + 1), ve = vertex(i + 1, j + 1);
			auto add = [&](int p, int q, int r) { // (moved onto the outline a triangle can fold over its neighbour)
				if ((out.x[q] - out.x[p]) * (out.z[r] - out.z[p]) - (out.z[q] - out.z[p]) * (out.x[r] - out.x[p]) <= 1e-6f) return;
				for (int v : { p, q, r }) out.index.push_back(v);
			};
			add(va, vb, vc);
			add(vb, ve, vc);
		}
	return out;
}

} // namespace sc
