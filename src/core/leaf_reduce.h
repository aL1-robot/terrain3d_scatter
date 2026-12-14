// L3 leaf card reduction: the LOD levels of foliage made of many separate leaf cards, which a mesh simplifier can't
// reduce (it never removes or merges whole pieces). Each level keeps a share of the cards and grows the ones it keeps
// about their own centre so the total leaf area stays the same: Cook, Halstead, Planck & Ryu, "Stochastic
// Simplification of Aggregate Detail" (SIGGRAPH 2007); SpeedTree's leaf LOD does the same. The cards are ranked once,
// so a card kept at a coarser level is kept at every finer one (levels don't flicker between different leaves), and
// cards deep inside the crown go first (SpeedTree: interior leaves are removed before those outside), the ones the
// outline is made of last. Deterministic: generating again gives the same levels. Engine-free (tests/core_test.cpp).
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

#include "voxel_shell.h" // V3 helpers

namespace sc {

// The separate pieces (connected by shared vertices) of one surface's triangles.
struct LeafCards {
	std::vector<int> card_of_vertex; // -1: no triangle uses it
	std::vector<V3> centre; // area-weighted
	std::vector<float> area, radius; // m^2; m: half the diagonal of its box
	std::vector<int> triangles;
	int count = 0;
};

inline float tri_area(const V3 &a, const V3 &b, const V3 &c) {
	const V3 n = cross(vsub(b, a), vsub(c, a));
	return 0.5f * std::sqrt(dot(n, n));
}

inline LeafCards find_cards(const std::vector<V3> &p_pos, const std::vector<int> &p_idx) {
	LeafCards c;
	std::vector<int> root(p_pos.size());
	for (size_t i = 0; i < root.size(); i++) root[i] = (int)i;
	auto find = [&](int x) {
		while (root[x] != x) x = root[x] = root[root[x]];
		return x;
	};
	for (size_t t = 0; t + 2 < p_idx.size(); t += 3)
		for (int e = 1; e < 3; e++) root[find(p_idx[t + e])] = find(p_idx[t]);
	std::vector<int> id(p_pos.size(), -1);
	c.card_of_vertex.assign(p_pos.size(), -1);
	for (int v : p_idx) {
		const int r = find(v);
		if (id[r] < 0) id[r] = c.count++;
		c.card_of_vertex[v] = id[r];
	}
	c.centre.assign(c.count, V3{ 0.f, 0.f, 0.f });
	c.area.assign(c.count, 0.f);
	c.radius.assign(c.count, 0.f);
	c.triangles.assign(c.count, 0);
	std::vector<V3> lo(c.count, V3{ 1e30f, 1e30f, 1e30f }), hi(c.count, V3{ -1e30f, -1e30f, -1e30f });
	for (size_t t = 0; t + 2 < p_idx.size(); t += 3) {
		const int k = c.card_of_vertex[p_idx[t]];
		const V3 &a = p_pos[p_idx[t]], &b = p_pos[p_idx[t + 1]], &d = p_pos[p_idx[t + 2]];
		const float ar = std::max(1e-12f, tri_area(a, b, d));
		c.centre[k] = vadd(c.centre[k], vmul(vadd(vadd(a, b), d), ar / 3.f));
		c.area[k] += ar;
		c.triangles[k]++;
		for (const V3 *p : { &a, &b, &d }) {
			lo[k] = { std::min(lo[k].x, p->x), std::min(lo[k].y, p->y), std::min(lo[k].z, p->z) };
			hi[k] = { std::max(hi[k].x, p->x), std::max(hi[k].y, p->y), std::max(hi[k].z, p->z) };
		}
	}
	for (int k = 0; k < c.count; k++) {
		c.centre[k] = vmul(c.centre[k], 1.f / c.area[k]);
		const V3 e = vsub(hi[k], lo[k]);
		c.radius[k] = 0.5f * std::sqrt(dot(e, e));
	}
	return c;
}

// Is a surface made of leaf cards: many small separate pieces (a few triangles each), not one connected mesh?
inline bool is_leaf_cards(const LeafCards &p_cards, int p_triangles) {
	return p_cards.count >= 32 && p_triangles <= 64 * p_cards.count;
}

// The order in which cards are kept (most important first): a weighted random draw without replacement (Efraimidis
// & Spirakis, key u^(1/w)), the weight growing from the crown's centre to its outside.
inline std::vector<int> rank_cards(const LeafCards &p_cards) {
	V3 lo{ 1e30f, 1e30f, 1e30f }, hi{ -1e30f, -1e30f, -1e30f };
	for (const V3 &p : p_cards.centre) {
		lo = { std::min(lo.x, p.x), std::min(lo.y, p.y), std::min(lo.z, p.z) };
		hi = { std::max(hi.x, p.x), std::max(hi.y, p.y), std::max(hi.z, p.z) };
	}
	const V3 mid = vmul(vadd(lo, hi), 0.5f);
	float far = 1e-6f;
	for (const V3 &p : p_cards.centre) far = std::max(far, std::sqrt(dot(vsub(p, mid), vsub(p, mid))));
	std::vector<std::pair<float, int>> key((size_t)p_cards.count);
	for (int k = 0; k < p_cards.count; k++) {
		uint32_t h = (uint32_t)k * 2654435761u + 0x9e3779b9u; // fixed hash: the same ranking every time
		h ^= h >> 16;
		h *= 0x85ebca6bu;
		h ^= h >> 13;
		h *= 0xc2b2ae35u;
		h ^= h >> 16;
		const float u = ((h >> 8) + 0.5f) / 16777216.f; // (0, 1)
		const float d = std::sqrt(dot(vsub(p_cards.centre[k], mid), vsub(p_cards.centre[k], mid))) / far;
		key[k] = { std::log(u) / (0.25f + d), k }; // log of u^(1/w): larger is kept first
	}
	std::sort(key.begin(), key.end(), [](const auto &a, const auto &b) { return a.first > b.first || (a.first == b.first && a.second < b.second); });
	std::vector<int> order((size_t)p_cards.count);
	for (int k = 0; k < p_cards.count; k++) order[k] = key[k].second;
	return order;
}

// One reduced level: the kept triangles (indices into the surface's vertices), the vertices with every kept card
// grown, how much they grew (linear) and the level's error (m): how far a grown card's edge moves, on average.
struct LeafLevel {
	std::vector<int> idx;
	std::vector<V3> pos;
	float grow = 1.f, error = 0.f;
};

// Levels keeping p_shares (0..1, of the triangles) of the cards, in the order of rank_cards. Growth is capped at 3x.
inline std::vector<LeafLevel> reduce_leaves(const std::vector<V3> &p_pos, const std::vector<int> &p_idx, const LeafCards &p_cards, const std::vector<float> &p_shares) {
	std::vector<LeafLevel> out;
	const std::vector<int> order = rank_cards(p_cards);
	float total_area = 0.f, mean_r = 0.f;
	int total_tris = 0;
	for (int k = 0; k < p_cards.count; k++) {
		total_area += p_cards.area[k];
		mean_r += p_cards.radius[k] * p_cards.area[k];
		total_tris += p_cards.triangles[k];
	}
	mean_r /= std::max(1e-12f, total_area);
	for (float share : p_shares) {
		std::vector<uint8_t> keep((size_t)p_cards.count, 0);
		float area = 0.f;
		int tris = 0;
		for (int k : order) {
			if (tris >= share * total_tris) break;
			keep[k] = 1;
			area += p_cards.area[k];
			tris += p_cards.triangles[k];
		}
		LeafLevel L;
		L.grow = std::min(3.f, std::sqrt(total_area / std::max(1e-12f, area)));
		L.error = mean_r * (L.grow - 1.f);
		L.pos = p_pos;
		for (size_t v = 0; v < p_pos.size(); v++) {
			const int k = p_cards.card_of_vertex[v];
			if (k >= 0 && keep[k]) L.pos[v] = vadd(p_cards.centre[k], vmul(vsub(p_pos[v], p_cards.centre[k]), L.grow));
		}
		for (size_t t = 0; t + 2 < p_idx.size(); t += 3)
			if (keep[p_cards.card_of_vertex[p_idx[t]]]) L.idx.insert(L.idx.end(), { p_idx[t], p_idx[t + 1], p_idx[t + 2] });
		out.push_back(L);
	}
	return out;
}

} // namespace sc
