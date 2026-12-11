#pragma once
// Live interaction: bodies (the player, animals, thrown things) push the water of a finished river around while the game
// runs. Nothing to do with the baked simulation (river_sim.h, river_swe.h): that makes the water, this disturbs it.
//
// A grid of wave heights that stays near the player. Every step:
//   1. what is there drifts with the river's current;
//   2. each body adds the change of the water it displaces, against the water that carried it: B(now) - B(before, drifted).
//      Standing in a current, wading and jumping in all come out of that: a bow wave, a wake, a ring;
//   3. waves spread (a wave equation; the speed follows the depth, so they slow down and bend in the shallows);
//   4. foam is made where the water is torn up, drifts and fades.
#include "river_obstacle.h"
#include "small_pool.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <unordered_map>
#include <vector>

namespace sc {

// The surface of the river(s): level, current and wave speed, looked up by position. Made from the water meshes.
struct WaterMap {
	static constexpr int N = 32; // cells per tile
	static constexpr float CELL = 0.5f;
	struct Sample {
		float y = 0.f, fx = 0.f, fz = 0.f, c = 0.f; // level, current (m/s), wave speed (m/s); c 0 = no water
	};
	struct Tile {
		Sample s[N * N];
	};
	std::unordered_map<uint64_t, Tile> tiles;

	static uint64_t key(int x, int z) { return ((uint64_t)(uint32_t)x << 32) | (uint32_t)z; }
	static int floor_div(int a) { return a >= 0 ? a / N : -((N - 1 - a) / N); }
	const Sample *cell(int x, int z) const {
		const int tx = floor_div(x), tz = floor_div(z);
		auto it = tiles.find(key(tx, tz));
		if (it == tiles.end()) return nullptr;
		const Sample &s = it->second.s[(z - tz * N) * N + (x - tx * N)];
		return s.c > 0.f ? &s : nullptr;
	}
	struct Vert {
		float x, y, z, fx, fz, c;
	};
	void add_triangle(const Vert &a, const Vert &b, const Vert &d) {
		const float den = (b.z - d.z) * (a.x - d.x) + (d.x - b.x) * (a.z - d.z);
		if (std::fabs(den) < 1e-8f) return; // seen edge-on from above
		const int x0 = (int)std::floor(std::min(a.x, std::min(b.x, d.x)) / CELL - 0.5f), x1 = (int)std::ceil(std::max(a.x, std::max(b.x, d.x)) / CELL - 0.5f);
		const int z0 = (int)std::floor(std::min(a.z, std::min(b.z, d.z)) / CELL - 0.5f), z1 = (int)std::ceil(std::max(a.z, std::max(b.z, d.z)) / CELL - 0.5f);
		for (int z = z0; z <= z1; z++)
			for (int x = x0; x <= x1; x++) {
				const float px = (x + 0.5f) * CELL, pz = (z + 0.5f) * CELL;
				const float u = ((b.z - d.z) * (px - d.x) + (d.x - b.x) * (pz - d.z)) / den;
				const float v = ((d.z - a.z) * (px - d.x) + (a.x - d.x) * (pz - d.z)) / den;
				const float w = 1.f - u - v;
				if (u < -1e-4f || v < -1e-4f || w < -1e-4f) continue;
				const float c = u * a.c + v * b.c + w * d.c;
				if (c <= 0.f) continue;
				Sample &s = tiles[key(floor_div(x), floor_div(z))].s[(z - floor_div(z) * N) * N + (x - floor_div(x) * N)];
				const float y = u * a.y + v * b.y + w * d.y;
				if (s.c > 0.f && s.y >= y) continue; // the upper surface counts
				s = { y, u * a.fx + v * b.fx + w * d.fx, u * a.fz + v * b.fz + w * d.fz, c };
			}
	}
	// false: no water there. Blended between the cells around the place that have water.
	bool at(float p_x, float p_z, Sample &r) const {
		const float gx = p_x / CELL - 0.5f, gz = p_z / CELL - 0.5f;
		const int x = (int)std::floor(gx), z = (int)std::floor(gz);
		const float tx = gx - x, tz = gz - z;
		const Sample *best = cell(tx < 0.5f ? x : x + 1, tz < 0.5f ? z : z + 1);
		if (!best) return false;
		Sample o;
		float sum = 0.f;
		for (int k = 0; k < 4; k++) {
			const Sample *s = cell(x + (k & 1), z + (k >> 1));
			if (!s || std::fabs(s->y - best->y) > 1.5f) continue; // not across a fall
			const float w = ((k & 1) ? tx : 1.f - tx) * ((k >> 1) ? tz : 1.f - tz);
			o.y += s->y * w;
			o.fx += s->fx * w;
			o.fz += s->fz * w;
			o.c += s->c * w;
			sum += w;
		}
		if (sum < 1e-4f) {
			r = *best;
			return true;
		}
		r = { o.y / sum, o.fx / sum, o.fz / sum, o.c / sum };
		return true;
	}
};

// One collision shape of a body, where it was at the last step and where it is.
struct LiveShape {
	enum Type { SPHERE, CAPSULE, CYLINDER, BOX };
	struct Pose {
		float o[3] = { 0, 0, 0 };
		float ax[9] = { 1, 0, 0, 0, 1, 0, 0, 0, 1 }; // the shape's own unit axes X, Y, Z in world space
	};
	Type type = SPHERE;
	float radius = 0.4f; // sphere, capsule, cylinder
	float half[3] = { 0.4f, 0.4f, 0.4f }; // box half size; capsule, cylinder: half[1] = half the full height
	Pose before, now;

	float reach() const { return type == SPHERE ? radius : type == BOX ? std::sqrt(half[0] * half[0] + half[1] * half[1] + half[2] * half[2]) : half[1] + radius; }
	// signed distance (inside < 0)
	float sdf(const Pose &p, float wx, float wy, float wz) const {
		const float d[3] = { wx - p.o[0], wy - p.o[1], wz - p.o[2] };
		float q[3];
		for (int i = 0; i < 3; i++) q[i] = d[0] * p.ax[i * 3] + d[1] * p.ax[i * 3 + 1] + d[2] * p.ax[i * 3 + 2];
		switch (type) {
			case SPHERE: return std::sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2]) - radius;
			case CAPSULE: {
				const float h = std::max(0.f, half[1] - radius);
				const float y = q[1] - std::min(h, std::max(-h, q[1]));
				return std::sqrt(q[0] * q[0] + y * y + q[2] * q[2]) - radius;
			}
			case CYLINDER: return std::max(std::sqrt(q[0] * q[0] + q[2] * q[2]) - radius, std::fabs(q[1]) - half[1]);
			default: return std::max(std::fabs(q[0]) - half[0], std::max(std::fabs(q[1]) - half[1], std::fabs(q[2]) - half[2]));
		}
	}
};

// A rock: how high it stands, on a grid of its own (river_obstacle.h finds what of a mesh is solid). It doesn't move.
struct LiveRock {
	static constexpr float CELL = 0.125f;
	int x0 = 0, z0 = 0, w = 0, d = 0; // in cells of the world
	std::vector<float> top; // -1e30: nothing
	float gain = -1.f; // how hard it stirs the water: a river's live_obstacle_strength; < 0: as the bodies (strength)

	float bottom = 0.f; // its lowest point

	// Points all over the mesh, close enough together to leave no cell out: upright walls cover no cell's middle.
	template <typename F>
	void over_surface(const std::vector<float> &p_tris, F p_do) const {
		for (size_t t = 0; t + 8 < p_tris.size(); t += 9) {
			const float *a = &p_tris[t];
			float u[3], v[3], lu = 0.f, lv = 0.f;
			for (int q = 0; q < 3; q++) {
				u[q] = a[3 + q] - a[q];
				v[q] = a[6 + q] - a[q];
				lu += u[q] * u[q];
				lv += v[q] * v[q];
			}
			const int nu = std::min(1024, 1 + (int)std::ceil(std::sqrt(lu) / (0.7f * CELL))), nv = std::min(1024, 1 + (int)std::ceil(std::sqrt(lv) / (0.7f * CELL)));
			for (int i = 0; i <= nu; i++)
				for (int j = 0; j <= nv && i * nv + j * nu <= nu * nv; j++) {
					const float s = (float)i / nu, r = (float)j / nv;
					const int x = (int)std::floor((a[0] + u[0] * s + v[0] * r) / CELL) - x0, z = (int)std::floor((a[2] + u[2] * s + v[2] * r) / CELL) - z0;
					if (x >= 0 && z >= 0 && x < w && z < d) p_do((size_t)z * w + x, a[1] + u[1] * s + v[1] * r);
				}
		}
	}
	// A mesh that moves around (build_moving): how much of the water near the surface it displaces at a column, when it is
	// moved by (dx, dy, dz) from where it was built. An open mesh counts as filled down to its lowest point.
	float displaced(float p_x, float p_z, float p_level, float dx, float dy, float dz, float p_reach) const {
		const float gx = (p_x - dx) / CELL - x0 - 0.5f, gz = (p_z - dz) / CELL - z0 - 0.5f;
		const int x = (int)std::floor(gx), z = (int)std::floor(gz);
		if (x < 0 || z < 0 || x + 1 >= w || z + 1 >= d) return 0.f;
		const float u = gx - x, v = gz - z;
		float s = 0.f;
		for (int q = 0; q < 4; q++) {
			const float t = top[(size_t)(z + (q >> 1)) * w + x + (q & 1)];
			if (t < -1e29f) continue;
			const float d0 = std::max(0.f, p_level - t - dy), d1 = std::max(0.f, p_level - bottom - dy);
			if (d1 <= d0) continue;
			s += ((q & 1) ? u : 1.f - u) * ((q >> 1) ? v : 1.f - v) * p_reach * (std::exp(-d0 / p_reach) - std::exp(-d1 / p_reach));
		}
		return s;
	}
	void build_moving(const std::vector<float> &p_tris) {
		float mn[3] = { 1e30f, 1e30f, 1e30f }, mx[3] = { -1e30f, -1e30f, -1e30f };
		for (size_t k = 0; k < p_tris.size(); k++) {
			mn[k % 3] = std::min(mn[k % 3], p_tris[k]);
			mx[k % 3] = std::max(mx[k % 3], p_tris[k]);
		}
		top.clear();
		if (p_tris.size() < 9 || mx[0] - mn[0] > 60.f || mx[2] - mn[2] > 60.f) return;
		bottom = mn[1];
		x0 = (int)std::floor(mn[0] / CELL) - 2;
		z0 = (int)std::floor(mn[2] / CELL) - 2;
		w = (int)std::ceil(mx[0] / CELL) + 2 - x0;
		d = (int)std::ceil(mx[2] / CELL) + 2 - z0;
		top.assign((size_t)w * d, -1e30f);
		for (size_t t = 0; t + 8 < p_tris.size(); t += 9) {
			const float *a = &p_tris[t], *b = a + 3, *c = a + 6;
			const float den = (b[2] - c[2]) * (a[0] - c[0]) + (c[0] - b[0]) * (a[2] - c[2]);
			if (std::fabs(den) < 1e-10f) continue;
			const int i0 = (int)std::floor(std::min(a[0], std::min(b[0], c[0])) / CELL - 0.5f) - x0, i1 = (int)std::ceil(std::max(a[0], std::max(b[0], c[0])) / CELL - 0.5f) - x0;
			const int j0 = (int)std::floor(std::min(a[2], std::min(b[2], c[2])) / CELL - 0.5f) - z0, j1 = (int)std::ceil(std::max(a[2], std::max(b[2], c[2])) / CELL - 0.5f) - z0;
			for (int j = std::max(0, j0); j <= std::min(d - 1, j1); j++)
				for (int i = std::max(0, i0); i <= std::min(w - 1, i1); i++) {
					const float px = (x0 + i + 0.5f) * CELL, pz = (z0 + j + 0.5f) * CELL;
					const float l0 = ((b[2] - c[2]) * (px - c[0]) + (c[0] - b[0]) * (pz - c[2])) / den, l1 = ((c[2] - a[2]) * (px - c[0]) + (a[0] - c[0]) * (pz - c[2])) / den, l2 = 1.f - l0 - l1;
					if (l0 < -1e-4f || l1 < -1e-4f || l2 < -1e-4f) continue;
					top[(size_t)j * w + i] = std::max(top[(size_t)j * w + i], l0 * a[1] + l1 * b[1] + l2 * c[1]);
				}
		}
		over_surface(p_tris, [&](size_t k, float y) { top[k] = std::max(top[k], y); });
	}

	float at(float p_x, float p_z) const {
		const int x = (int)std::floor(p_x / CELL) - x0, z = (int)std::floor(p_z / CELL) - z0;
		return x >= 0 && z >= 0 && x < w && z < d ? top[z * w + x] : -1e30f;
	}
	// p_tris: 9 floats per triangle. A place is solid when water can't get under the mesh there; the water level stands in
	// for the ground (the rock's rim may be just under it).
	void build(const std::vector<float> &p_tris, const WaterMap &p_map) {
		float mn[3] = { 1e30f, 1e30f, 1e30f }, mx[3] = { -1e30f, -1e30f, -1e30f };
		for (size_t k = 0; k < p_tris.size(); k++) {
			mn[k % 3] = std::min(mn[k % 3], p_tris[k]);
			mx[k % 3] = std::max(mx[k % 3], p_tris[k]);
		}
		if (p_tris.size() < 9 || mx[0] - mn[0] > 60.f || mx[2] - mn[2] > 60.f) return; // a cliff isn't a rock
		x0 = (int)std::floor(mn[0] / CELL) - 2;
		z0 = (int)std::floor(mn[2] / CELL) - 2;
		w = (int)std::ceil(mx[0] / CELL) + 2 - x0;
		d = (int)std::ceil(mx[2] / CELL) + 2 - z0;
		RiverSim G;
		G.cell = CELL;
		G.resize(w, d);
		G.ox = (x0 + 0.5f) * CELL;
		G.oz = (z0 + 0.5f) * CELL;
		double sum = 0.0;
		int n = 0;
		std::vector<uint8_t> has((size_t)w * d, 0);
		for (int z = 0; z < d; z++)
			for (int x = 0; x < w; x++) {
				WaterMap::Sample s;
				if (!p_map.at(G.ox + x * CELL, G.oz + z * CELL, s)) continue;
				has[G.idx(x, z)] = 1;
				G.b[G.idx(x, z)] = s.y;
				sum += s.y;
				n++;
			}
		if (n == 0) {
			// the simulated water has a hole where it stands: the level around it
			for (float m = 0.5f; m < 3.f && n == 0; m += 0.5f)
				for (int q = 0; q < 8; q++) {
					WaterMap::Sample s;
					const float a = q * 0.785398f;
					if (!p_map.at(0.5f * (mn[0] + mx[0]) + std::cos(a) * (0.5f * (mx[0] - mn[0]) + m), 0.5f * (mn[2] + mx[2]) + std::sin(a) * (0.5f * (mx[2] - mn[2]) + m), s)) continue;
					sum += s.y;
					n++;
				}
		}
		top.clear();
		if (n == 0) return;
		const float mean = (float)(sum / n);
		if (mx[1] < mean - 1.5f || mn[1] > mean + 1.f) return; // deep under it, or over it
		for (size_t i = 0; i < has.size(); i++)
			if (!has[i]) G.b[i] = mean;
		top.assign((size_t)w * d, -1e30f);
		add_obstacle(G, p_tris, top, 0.3f);
		// walls and sheets that come through the surface stand in the water too, with nothing on top or behind them
		std::vector<float> lo(top.size(), 1e30f), hi(top.size(), -1e30f);
		over_surface(p_tris, [&](size_t k, float y) {
			lo[k] = std::min(lo[k], y);
			hi[k] = std::max(hi[k], y);
		});
		for (size_t k = 0; k < top.size(); k++)
			if (hi[k] > -1e29f && lo[k] <= G.b[k] + 0.05f) top[k] = std::max(top[k], hi[k]);
	}
};

// A waterfall landing here (core/river_curtain.h): its water hits the pool all along a line, every moment somewhere
// else, like heavy rain. Each hit kicks the water down where it lands and up in a ring around it (a crater and its rim:
// no water made or lost), and the waves (step 3) carry it out as rings, which cross and add up, as around a real fall.
struct LiveFall {
	float x = 0.f, z = 0.f; // the landing line's middle (m)
	float ax = 1.f, az = 0.f; // along it (unit)
	float half_w = 1.f; // half its length (m)
	float kick = 1.f; // how hard each hit pushes the surface down (m/s at its middle)
};

// A mesh on the move: its shape and how far from there it was and is.
struct LiveMover {
	const LiveRock *rock = nullptr;
	float before[3] = { 0, 0, 0 }, now[3] = { 0, 0, 0 };
};

// The waves around everything within reach of the camera. The grid is fixed to the world and wraps around: a cell's place
// in the arrays is its world cell modulo N, so nothing is copied or moved when the camera does; what comes into reach
// starts calm, what leaves is forgotten. It is worked on in blocks of 16 x 16 cells, and only in those where something
// happens: the cost follows what moves, not the reach.
struct RiverLive {
	static constexpr int BLOCK = 16;
	static constexpr float DT = 1.f / 60.f;
	static constexpr float MAX_H = 0.4f;
	static constexpr float REACH = 0.35f; // what a body does this deep (m) counts 1/e
	static constexpr float QUIET = 0.025f; // a block with less energy than this is calm (near the camera)

	const int N, MASK, BLOCKS; // cells a side (a power of two), blocks a side
	const float DX; // m per cell
	int ox = 0, oz = 0; // the window's corner, in cells of the world (whole blocks)
	bool placed = false;
	std::vector<float> h, v, foam; // wave height (m), its speed (m/s), foam 0..1
	std::vector<float> level, fx, fz, c2, bank; // of the river: level, current, wave speed squared (0: no water), what is kept per step near a bank
	struct Block {
		int bx = INT32_MIN, bz = 0; // which of the world's
		bool ready = false, water = false; // its river is known; has any
		bool used = false; // may hold waves
		float energy = 0.f;
	};
	std::vector<Block> blocks;
	std::vector<int> active; // slots of the blocks worked on in the last step
	std::vector<LiveFall> falls; // where waterfalls land (set before run)
	static constexpr float FALL_HITS = 8.f; // hits per second per metre of a fall's width
	float energy = 0.f; // of the last step: 0 when all is calm
	float strength = 1.f;
	float eye_x = 0.f, eye_z = 0.f; // small waves far from here rest sooner
	SmallPool *pool = nullptr; // (optional)
	bool rocks_on = true;
	double time = 0.0;
	std::vector<uint16_t> out; // what the shader reads: height, foam (half floats), same places as the cells
	bool out_changed = false;

	explicit RiverLive(int p_n = 256, float p_dx = 0.125f) : N(p_n), MASK(p_n - 1), BLOCKS(p_n / BLOCK), DX(p_dx) {
		const size_t n = (size_t)N * N;
		for (auto *a : { &h, &v, &foam, &level, &fx, &fz, &c2, &bank, &th, &tv, &tf }) a->assign(n, 0.f);
		blocks.assign((size_t)BLOCKS * BLOCKS, Block());
		mark.assign(blocks.size(), 0);
		out.assign(n * 2, 0);
	}
	float size() const { return N * DX; }
	int index(int i, int j) const { return (j & MASK) * N + (i & MASK); } // of a cell of the world
	float x_of(int i) const { return (i + 0.5f) * DX; }

	void clear() {
		placed = false;
		energy = 0.f;
		for (size_t s = 0; s < blocks.size(); s++) wipe((int)s);
		for (Block &b : blocks) b = Block();
		active.clear();
	}

	// The window around (p_x, p_z). p_map must stay until the next call; p_force: it, or the rocks, changed.
	void follow(float p_x, float p_z, const WaterMap &p_map, bool p_force = false, const std::vector<LiveRock> *p_rocks = nullptr) {
		map = &p_map;
		const int wx = ((int)std::floor(p_x / DX / BLOCK + 0.5f) - BLOCKS / 2) * BLOCK, wz = ((int)std::floor(p_z / DX / BLOCK + 0.5f) - BLOCKS / 2) * BLOCK;
		const bool first = !placed;
		if (p_force || first || p_rocks != rocks) {
			rocks = p_rocks;
			fields.assign(rocks ? rocks->size() : 0, RockField());
			for (Block &b : blocks) b.ready = false;
		}
		if (!first && !p_force && wx == ox && wz == oz) return;
		ox = wx;
		oz = wz;
		placed = true;
		const int bx0 = ox / BLOCK, bz0 = oz / BLOCK;
		for (int z = bz0; z < bz0 + BLOCKS; z++)
			for (int x = bx0; x < bx0 + BLOCKS; x++) {
				Block &b = blocks[slot(x, z)];
				if (b.bx == x && b.bz == z) continue;
				wipe(slot(x, z));
				b = Block();
				b.bx = x;
				b.bz = z;
			}
		for (size_t r = 0; r < fields.size(); r++) // the rocks that came into reach
			if (!fields[r].made && near(*rocks, r)) make_field((*rocks)[r], fields[r]);
	}

	// p_steps steps of DT, the bodies moving from before to now over them.
	void run(const std::vector<LiveShape> &p_shapes, int p_steps, const std::vector<LiveMover> *p_movers = nullptr) {
		for (int s = 0; s < p_steps; s++) {
			pick();
			advect();
			time += DT;
			push_rocks();
			add_falls();
			for (const LiveShape &b : p_shapes) add_body(b, (float)s / p_steps, (float)(s + 1) / p_steps);
			if (p_movers)
				for (const LiveMover &m : *p_movers) add_mover(m, (float)s / p_steps, (float)(s + 1) / p_steps);
			pick_pushed();
			waves();
		}
		output();
	}
	void wake_all() { // (tests: waves were written by hand)
		for (Block &b : blocks) {
			b.energy = 1.f;
			b.used = true;
		}
	}

private:
	const WaterMap *map = nullptr;
	const std::vector<LiveRock> *rocks = nullptr;
	std::vector<float> th, tv, tf;
	std::vector<uint8_t> mark; // per slot: in active
	std::vector<int> pushed; // slots pushed in this step

	float quiet(const Block &b) const { // nobody sees a wave of a centimetre from 60 m
		const float x = (b.bx + 0.5f) * BLOCK * DX - eye_x, z = (b.bz + 0.5f) * BLOCK * DX - eye_z;
		return QUIET * (1.f + std::sqrt(x * x + z * z) / 12.f);
	}
	template <typename F>
	void each(F p_do) { // p_do(slot) over the active blocks
		const int n = (int)active.size();
		auto part = [&](int a, int b) {
			for (int q = a; q < b; q++) p_do(active[q]);
		};
		if (pool) pool->run(n, 8, part);
		else part(0, n);
	}
	int slot(int bx, int bz) const { return (bz & (BLOCKS - 1)) * BLOCKS + (bx & (BLOCKS - 1)); }
	static int block_of(int i) { return i >= 0 ? i / BLOCK : -((BLOCK - 1 - i) / BLOCK); }
	// not in the window's outermost ring of blocks, which stays calm: past it the arrays wrap around to the other side
	bool inner(int bx, int bz) const {
		const int x = bx - ox / BLOCK, z = bz - oz / BLOCK;
		return x >= 1 && z >= 1 && x < BLOCKS - 1 && z < BLOCKS - 1;
	}
	void wipe(int s) { // calm
		Block &b = blocks[s];
		if (!b.used) return;
		const int x0 = (s % BLOCKS) * BLOCK, z0 = (s / BLOCKS) * BLOCK;
		for (int z = z0; z < z0 + BLOCK; z++) {
			for (auto *a : { &h, &v, &foam }) std::fill_n(a->begin() + (size_t)z * N + x0, BLOCK, 0.f);
			std::fill_n(out.begin() + ((size_t)z * N + x0) * 2, BLOCK * 2, (uint16_t)0);
		}
		out_changed = true;
		b.used = false;
		b.energy = 0.f;
	}

	// --- the river
	struct RockCell {
		int i, j;
		float s; // the change a step makes (m), as a body's
		float u; // speed of the current that meets it
		float side; // which side of the rock: -1 .. 1
		float phase;
	};
	struct RockField { // what a rock does, on its own piece of the grid
		bool made = false;
		float gain = -1.f; // the rock's
		int x0 = 0, z0 = 0, w = 0, d = 0;
		std::vector<WaterMap::Sample> filled; // where the simulated water has a hole (c 0: not here)
		std::vector<RockCell> cells;
	};
	std::vector<RockField> fields;

	bool water_at(int i, int j, WaterMap::Sample &r) const {
		if (map->at(x_of(i), x_of(j), r)) return true;
		for (const RockField &f : fields) {
			if (!f.made || f.filled.empty() || i < f.x0 || j < f.z0 || i >= f.x0 + f.w || j >= f.z0 + f.d) continue;
			r = f.filled[(size_t)(j - f.z0) * f.w + (i - f.x0)];
			if (r.c > 0.f) return true;
		}
		return false;
	}
	bool near(const std::vector<LiveRock> &p_rocks, size_t r) const {
		const LiveRock &q = p_rocks[r];
		const float m = 4.f;
		return q.x0 * q.CELL - m < ox * DX + size() && q.z0 * q.CELL - m < oz * DX + size() && (q.x0 + q.w) * q.CELL + m > ox * DX && (q.z0 + q.d) * q.CELL + m > oz * DX;
	}

	// The river in a block. False: not in reach.
	bool ensure(int bx, int bz) {
		if (!inner(bx, bz)) return false;
		Block &b = blocks[slot(bx, bz)];
		if (b.ready) return true;
		b.ready = true;
		b.water = false;
		// banks: a current that runs into a bank would push the waves it carries against their own reflection, over and
		// over: they gain energy from it without end. So it is turned along the bank, and banks swallow waves the more the
		// faster the water beside them is (in still water they reflect).
		static constexpr int R = 3, P = BLOCK + 2 * R;
		WaterMap::Sample w[P * P];
		float fast = 0.f;
		bool dry_any = false;
		for (int z = 0; z < P; z++)
			for (int x = 0; x < P; x++) {
				WaterMap::Sample &q = w[z * P + x];
				if (!water_at(bx * BLOCK + x - R, bz * BLOCK + z - R, q)) {
					q.c = 0.f;
					dry_any = true;
				} else fast = std::max(fast, q.fx * q.fx + q.fz * q.fz);
			}
		fast = std::min(2.5f, std::sqrt(fast));
		for (int z = 0; z < BLOCK; z++)
			for (int x = 0; x < BLOCK; x++) {
				const WaterMap::Sample &q = w[(z + R) * P + x + R];
				const int k = index(bx * BLOCK + x, bz * BLOCK + z);
				bank[k] = 1.f;
				if (q.c <= 0.f) {
					c2[k] = h[k] = v[k] = foam[k] = 0.f;
					continue;
				}
				b.water = true;
				level[k] = q.y;
				fx[k] = q.fx;
				fz[k] = q.fz;
				c2[k] = q.c * q.c;
				if (!dry_any) continue;
				float nx = 0.f, nz = 0.f;
				int dry = 0;
				for (int e = -R; e <= R; e++)
					for (int a = -R; a <= R; a++)
						if (w[(z + R + e) * P + x + R + a].c <= 0.f) {
							dry++;
							nx -= a;
							nz -= e;
						}
				if (dry == 0) continue;
				const float len = std::sqrt(nx * nx + nz * nz);
				if (len > 1e-3f) {
					nx /= len;
					nz /= len;
					const float into = fx[k] * nx + fz[k] * nz;
					if (into < 0.f) {
						fx[k] -= into * nx;
						fz[k] -= into * nz;
					}
				}
				const float f = std::min(1.f, dry / (0.35f * (2 * R + 1) * (2 * R + 1)));
				bank[k] = std::max(0.5f, 1.f - DT * 12.f * f * fast);
			}
		return true;
	}

	static void blur(std::vector<float> &a, std::vector<float> &t, int w, int d, int r) { // box, both ways
		t.resize(a.size());
		for (int pass = 0; pass < 2; pass++) {
			const int n = pass ? d : w, lines = pass ? w : d, step = pass ? w : 1, line = pass ? 1 : w;
			for (int l = 0; l < lines; l++) {
				float sum = 0.f;
				for (int i = -r; i <= r; i++) sum += a[(size_t)l * line + std::min(n - 1, std::max(0, i)) * step];
				for (int i = 0; i < n; i++) {
					t[(size_t)l * line + i * step] = sum / (2 * r + 1);
					sum += a[(size_t)l * line + std::min(n - 1, i + r + 1) * step] - a[(size_t)l * line + std::max(0, i - r) * step];
				}
			}
			a.swap(t);
		}
	}

	// A rock stands in the grid like a body that never moves: a push where the current meets it. The waves run on under it,
	// where nobody sees it (as a bank it would swallow its own ripples); a hole that simulated water has there is filled.
	// That current is the one around it (a simulated one already bends and dies down beside it).
	void make_field(const LiveRock &r, RockField &f) {
		f.made = true;
		f.gain = r.gain;
		if (r.top.empty()) return;
		const int wide = std::max(2, (int)std::lround(1.5f / DX)), pad = 2 * wide + 2;
		f.x0 = (int)std::floor(r.x0 * r.CELL / DX) - pad;
		f.z0 = (int)std::floor(r.z0 * r.CELL / DX) - pad;
		f.w = (int)std::ceil((r.x0 + r.w) * r.CELL / DX) + pad - f.x0;
		f.d = (int)std::ceil((r.z0 + r.d) * r.CELL / DX) + pad - f.z0;
		const size_t n = (size_t)f.w * f.d;
		std::vector<float> b(n, 0.f), um(n, 0.f), vm(n, 0.f), lm(n, 0.f), cm(n, 0.f), ww(n, 0.f), t;
		std::vector<WaterMap::Sample> w(n);
		const int sub = std::max(1, (int)std::lround(DX / r.CELL));
		bool any = false;
		for (size_t k = 0; k < n; k++) {
			const int i = f.x0 + (int)(k % f.w), j = f.z0 + (int)(k / f.w);
			if (map->at(x_of(i), x_of(j), w[k])) {
				um[k] = w[k].fx;
				vm[k] = w[k].fz;
				lm[k] = w[k].y;
				cm[k] = w[k].c;
				ww[k] = 1.f;
			} else w[k].c = 0.f;
			float sum = 0.f;
			for (int q = 0; q < sub * sub; q++) { // (a cell coarser than the rock's: the mean over it)
				const float top = r.at(x_of(i) + ((q % sub + 0.5f) / sub - 0.5f) * DX, x_of(j) + ((q / sub + 0.5f) / sub - 0.5f) * DX);
				if (top < -1e29f) continue;
				const float under = w[k].c > 0.f ? w[k].y - top : 0.f;
				if (under <= 1.2f) sum += REACH * std::exp(-std::max(0.f, under) / REACH);
			}
			b[k] = sum / (sub * sub);
			any = any || sum > 0.f;
		}
		if (!any) return;
		for (auto *a : { &um, &vm, &lm, &cm, &ww })
			for (int q = 0; q < 2; q++) blur(*a, t, f.w, f.d, wide);
		for (size_t k = 0; k < n; k++)
			if (b[k] > 0.f && w[k].c <= 0.f && ww[k] > 0.02f) { // (near some water)
				if (f.filled.empty()) f.filled.assign(n, WaterMap::Sample());
				f.filled[k] = { lm[k] / ww[k], um[k] / ww[k], vm[k] / ww[k], cm[k] / ww[k] };
				w[k] = f.filled[k];
			}
		for (int q = 0; q < 2; q++) blur(b, t, f.w, f.d, std::max(1, (int)std::lround(0.25f / DX)));
		for (int z = 1; z + 1 < f.d; z++)
			for (int x = 1; x + 1 < f.w; x++) {
				const size_t k = (size_t)z * f.w + x;
				if (w[k].c <= 0.f || ww[k] < 1e-3f) continue;
				const float gx = (b[k + 1] - b[k - 1]) / (2.f * DX), gz = (b[k + f.w] - b[k - f.w]) / (2.f * DX), g = std::sqrt(gx * gx + gz * gz);
				const float cu = um[k] / ww[k], cv = vm[k] / ww[k], u = std::sqrt(cu * cu + cv * cv);
				if (g < 0.01f || u < 0.05f) continue;
				const int i = f.x0 + x, j = f.z0 + z;
				f.cells.push_back({ i, j, DT * (cu * gx + cv * gz), u, (cu * gz - cv * gx) / (u * g), x_of(i) * 0.9f + x_of(j) * 1.3f });
			}
	}

	// --- what pushes the water
	void add(int k, float p_h, float p_v, float p_foam) {
		h[k] = std::min(MAX_H, std::max(-MAX_H, h[k] + p_h));
		v[k] += p_v;
		foam[k] = std::min(1.f, foam[k] + p_foam);
	}
	// The place of a cell that has water and is in reach (its block is worked on in this step), or -1.
	int cell(int i, int j) {
		const int bx = block_of(i), bz = block_of(j);
		if (bx != last_bx || bz != last_bz || !last_ok) {
			last_bx = bx;
			last_bz = bz;
			last_ok = ensure(bx, bz);
			if (last_ok) last_ok = blocks[slot(bx, bz)].water;
		}
		if (!last_ok) return -1;
		const int k = index(i, j);
		return c2[k] > 0.f ? k : -1;
	}
	void touch(int i, int j) { // it was pushed
		Block &b = blocks[slot(block_of(i), block_of(j))];
		b.used = true;
		if (b.energy < 1.f) {
			b.energy = 1.f;
			pushed.push_back(slot(block_of(i), block_of(j)));
		}
	}
	int last_bx = INT32_MIN, last_bz = 0;
	bool last_ok = false;

	void push_rocks() {
		last_bx = INT32_MIN;
		if (!rocks_on) return;
		const float t = (float)std::fmod(time, 1000.0);
		for (const RockField &f : fields) {
			if (f.cells.empty() || f.x0 + f.w < ox || f.z0 + f.d < oz || f.x0 > ox + N || f.z0 > oz + N) continue;
			const float strength = f.gain < 0.f ? this->strength : f.gain; // (a rock's own, not the bodies')
			if (strength <= 0.f) continue;
			for (const RockCell &q : f.cells) {
				const int k = cell(q.i, q.j);
				if (k < 0) continue;
				const float tear = std::min(1.f, std::max(0.f, (q.u - 0.3f) / 1.7f));
				const float s = q.s * waver(t, q.phase);
				float dv = (s * 1.1f * std::min(2.5f, q.u) + q.s * lapping(t, q.phase) * tear) * strength;
				float swing = 0.f;
				if (q.s <= 0.f) {
					swing = std::sin(t * (0.9f + 0.5f * q.u) + (q.side > 0.f ? 0.f : 3.14159f));
					dv += swing * std::fabs(q.side) * 0.9f * tear * DT * strength;
				}
				add(k, s * 0.4f * strength, dv, (std::fabs(s) * 2.5f * tear + DT * 0.9f * tear * std::fabs(q.side) * std::max(0.f, 0.4f + 0.6f * swing)) * std::min(1.5f, strength));
				touch(q.i, q.j);
			}
		}
	}
	// Water at a thing that doesn't move isn't still: the push of the current wavers, and it laps at it in short waves
	// that travel off as ripples. p_phase changes along the thing, so they don't come as one ring.
	static float waver(float t, float p_phase) { return 1.f + 0.35f * std::sin(t * 2.3f + p_phase) + 0.25f * std::sin(t * 4.1f - 1.7f * p_phase); }
	float lapping(float t, float p_phase) const {
		const float a = std::sin(t * 9.f + 0.6f * p_phase), b = DX < 0.3f ? 0.8f * std::sin(t * 13.f - 0.9f * p_phase) : 0.f, c = DX < 0.2f ? 0.6f * std::sin(t * 18.5f + 1.3f * p_phase) : 0.f; // (what the cells can hold)
		return 26.f * (a + b + c) * (0.7f + 0.5f * std::sin(t * 1.1f + 0.5f * p_phase));
	}

	// Water displaced near the surface by p_shape at a column (m, weighted by depth).
	float displaced(const LiveShape &p_shape, const LiveShape::Pose &p_pose, float wx, float wz, float p_level) const {
		static constexpr int S = 5;
		static constexpr float STEP = 0.14f;
		float sum = 0.f;
		for (int s = 0; s < S; s++) {
			const float d = (s + 0.5f) * STEP;
			const float in = std::min(1.f, std::max(0.f, 0.5f - p_shape.sdf(p_pose, wx, p_level - d, wz) / (2.f * DX))); // soft over two cells
			if (in > 0.f) sum += in * STEP * std::exp(-d / REACH);
		}
		return sum;
	}

	// What a body does to the water of a cell: p_s the change of what it displaces there, p_rel its speed through the water,
	// p_rise its vertical speed. A body at rest in a current wavers like a rock does, or its waves would stand still.
	void disturb(int k, float p_s, float p_rel, float p_rise, float p_rest, float p_phase, float p_side) {
		float s = p_s, dv = 0.f;
		const float t = (float)std::fmod(time, 1000.0);
		const float tear = std::min(1.f, std::max(0.f, (p_rel - 0.5f) / 2.5f));
		if (p_rest > 0.f) {
			s *= 1.f + p_rest * (waver(t, p_phase) - 1.f);
			dv += p_s * p_rest * lapping(t, p_phase) * 0.6f * tear * strength;
			if (p_s < 0.f) dv += p_rest * std::sin(t * (0.9f + 0.5f * p_rel) + (p_side > 0.f ? 0.f : 3.14159f)) * std::fabs(p_side) * 0.9f * tear * DT * strength;
		}
		// the push of the water it holds back: piles up before it, dips behind it (waves alone come out the same on both
		// sides when the water is slower than they are)
		dv += s * 2.2f * std::min(2.5f, p_rel) * strength;
		// torn up around the body: more the faster it goes through the water
		add(k, s * 0.4f * strength, dv, std::fabs(s) * (4.f * tear + 2.f * std::min(1.f, p_rise / 3.f)) * strength);
	}

	// the current that meets something around (p_x, p_z): the mean of the water within a few metres
	void current_at(float p_x, float p_z, float &r_u, float &r_v) const {
		r_u = r_v = 0.f;
		int n = 0;
		for (int b = -3; b <= 3; b++)
			for (int a = -3; a <= 3; a++) {
				WaterMap::Sample s;
				if (!map->at(p_x + a, p_z + b, s)) continue;
				r_u += s.fx;
				r_v += s.fz;
				n++;
			}
		if (n > 0) {
			r_u /= n;
			r_v /= n;
		}
	}
	bool in_reach(float p_x0, float p_z0, float p_x1, float p_z1) const {
		return p_x1 > ox * DX && p_z1 > oz * DX && p_x0 < (ox + N) * DX && p_z0 < (oz + N) * DX;
	}

	void add_mover(const LiveMover &p_m, float p_t0, float p_t1) {
		last_bx = INT32_MIN;
		if (!p_m.rock || p_m.rock->top.empty()) return;
		const LiveRock &R = *p_m.rock;
		float a[3], b[3];
		for (int q = 0; q < 3; q++) {
			a[q] = p_m.before[q] + (p_m.now[q] - p_m.before[q]) * p_t0;
			b[q] = p_m.before[q] + (p_m.now[q] - p_m.before[q]) * p_t1;
		}
		const float gx0 = R.x0 * R.CELL, gz0 = R.z0 * R.CELL, gx1 = gx0 + R.w * R.CELL, gz1 = gz0 + R.d * R.CELL;
		if (!in_reach(gx0 + b[0] - 1.f, gz0 + b[2] - 1.f, gx1 + b[0] + 1.f, gz1 + b[2] + 1.f)) return;
		const float mx = 0.5f * (gx0 + gx1) + b[0], mz = 0.5f * (gz0 + gz1) + b[2];
		float cu, cv;
		current_at(mx, mz, cu, cv);
		const float rx = (b[0] - a[0]) / DT - cu, rz = (b[2] - a[2]) / DT - cv, rel = std::sqrt(rx * rx + rz * rz), rise = std::fabs(b[1] - a[1]) / DT;
		const float own = std::sqrt((b[0] - a[0]) * (b[0] - a[0]) + (b[2] - a[2]) * (b[2] - a[2])) / DT;
		const float rest = std::max(0.f, 1.f - own / 0.4f);
		const int m = 3;
		const int i0 = (int)std::floor((gx0 + std::min(a[0], b[0])) / DX) - m, i1 = (int)std::ceil((gx1 + std::max(a[0], b[0])) / DX) + m;
		const int j0 = (int)std::floor((gz0 + std::min(a[2], b[2])) / DX) - m, j1 = (int)std::ceil((gz1 + std::max(a[2], b[2])) / DX) + m;
		for (int j = j0; j <= j1; j++)
			for (int i = i0; i <= i1; i++) {
				const int k = cell(i, j);
				if (k < 0) continue;
				const float wx = x_of(i), wz = x_of(j);
				const float s = R.displaced(wx, wz, level[k], b[0], b[1], b[2], REACH) - R.displaced(wx, wz, level[k], a[0] + cu * DT, a[1], a[2] + cv * DT, REACH);
				if (std::fabs(s) < 1e-7f) continue;
				const float dx = wx - mx, dz = wz - mz;
				disturb(k, s, rel, rise, rest, wx * 0.9f + wz * 1.3f, (rx * dz - rz * dx) / std::max(0.1f, rel * std::sqrt(dx * dx + dz * dz)));
				touch(i, j);
			}
	}

	uint32_t fall_seed = 0x9E3779B9u;
	float fall_rnd() { // 0..1
		fall_seed = fall_seed * 1664525u + 1013904223u;
		return (float)(fall_seed >> 8) * (1.f / 16777216.f);
	}
	void add_falls() {
		for (const LiveFall &f : falls) {
			const float e = f.half_w + 1.f;
			if (f.kick <= 0.f || strength <= 0.f || !in_reach(f.x - e, f.z - e, f.x + e, f.z + e)) continue;
			const int n = (int)std::floor(FALL_HITS * 2.f * f.half_w * DT + fall_rnd());
			for (int c = 0; c < n; c++) {
				const float s = (2.f * fall_rnd() - 1.f) * f.half_w, o = (fall_rnd() - 0.5f) * 0.4f, r = DX * (1.2f + 0.8f * fall_rnd()); // (wider than a cell: it adds up to no water)
				const float x = f.x + f.ax * s - f.az * o, z = f.z + f.az * s + f.ax * o, kick = f.kick * strength * (0.6f + 0.8f * fall_rnd());
				last_bx = INT32_MIN;
				const float R = 3.f * r;
				const int i0 = (int)std::floor((x - R) / DX), i1 = (int)std::ceil((x + R) / DX);
				const int j0 = (int)std::floor((z - R) / DX), j1 = (int)std::ceil((z + R) / DX);
				// down in the middle, up around it, the rim scaled so the two add up to nothing over the cells there are
				// (no water made or lost, also at a bank)
				float down = 0.f, up = 0.f;
				for (int pass = 0; pass < 2; pass++)
					for (int j = j0; j <= j1; j++)
						for (int i = i0; i <= i1; i++) {
							const int k = cell(i, j);
							if (k < 0) continue;
							const float dx = x_of(i) - x, dz = x_of(j) - z, q = (dx * dx + dz * dz) / (r * r);
							const float a = std::exp(-q), b = std::exp(-0.5f * q);
							if (pass == 0) {
								down += a, up += b;
								continue;
							}
							const float w = a - (up > 0.f ? down / up : 0.f) * b;
							if (std::fabs(w) < 1e-4f) continue;
							add(k, 0.f, -kick * w, 0.f);
							touch(i, j);
						}
			}
		}
	}
	void add_body(const LiveShape &p_shape, float p_t0, float p_t1) {
		last_bx = INT32_MIN;
		// the poses at the start and end of this step
		auto mix = [&](float t) {
			LiveShape::Pose o = p_shape.now;
			for (int k = 0; k < 3; k++) o.o[k] = p_shape.before.o[k] + (p_shape.now.o[k] - p_shape.before.o[k]) * t;
			return o;
		};
		const LiveShape::Pose a = mix(p_t0), b = mix(p_t1);
		const float r = p_shape.reach() + 4.f * DX + 0.15f;
		if (!in_reach(b.o[0] - r, b.o[2] - r, b.o[0] + r, b.o[2] + r)) return;
		const int i0 = (int)std::floor((std::min(a.o[0], b.o[0]) - r) / DX), i1 = (int)std::ceil((std::max(a.o[0], b.o[0]) + r) / DX);
		const int j0 = (int)std::floor((std::min(a.o[2], b.o[2]) - r) / DX), j1 = (int)std::ceil((std::max(a.o[2], b.o[2]) + r) / DX);
		// the same current for the whole body, or the water it displaces would not add up to zero
		float cx, cz;
		current_at(b.o[0], b.o[2], cx, cz);
		LiveShape::Pose drifted = a;
		drifted.o[0] += cx * DT;
		drifted.o[2] += cz * DT;
		const float rx = (b.o[0] - drifted.o[0]) / DT, rz = (b.o[2] - drifted.o[2]) / DT; // its speed through the water
		const float rel = std::sqrt(rx * rx + rz * rz);
		const float rest = std::max(0.f, 1.f - std::sqrt((b.o[0] - a.o[0]) * (b.o[0] - a.o[0]) + (b.o[2] - a.o[2]) * (b.o[2] - a.o[2])) / DT / 0.4f);
		for (int j = j0; j <= j1; j++)
			for (int i = i0; i <= i1; i++) {
				const int k = cell(i, j);
				if (k < 0) continue;
				if (b.o[1] - r > level[k] && a.o[1] - r > level[k]) return; // over the water
				const float wx = x_of(i), wz = x_of(j);
				const float s = displaced(p_shape, b, wx, wz, level[k]) - displaced(p_shape, drifted, wx, wz, level[k]);
				if (s == 0.f) continue;
				const float dx = wx - b.o[0], dz = wz - b.o[2];
				disturb(k, s, rel, std::fabs(b.o[1] - a.o[1]) / DT, rest, wx * 0.9f + wz * 1.3f, (rx * dz - rz * dx) / std::max(0.1f, rel * std::sqrt(dx * dx + dz * dz)));
				touch(i, j);
			}
	}

	// --- the waves
	void use(int bx, int bz) {
		const int s = slot(bx, bz);
		if (mark[s] || !ensure(bx, bz) || !blocks[s].water) return;
		mark[s] = 1;
		blocks[s].used = true;
		active.push_back(s);
	}
	void around(int bx, int bz) {
		for (int z = -1; z <= 1; z++)
			for (int x = -1; x <= 1; x++) use(bx + x, bz + z);
	}
	// the blocks that move, and those beside them
	void pick() {
		std::vector<int> was;
		was.swap(active);
		for (int s : was) mark[s] = 0;
		pushed.clear();
		const size_t n = blocks.size();
		for (size_t s = 0; s < n; s++)
			if (blocks[s].used && blocks[s].energy > quiet(blocks[s])) around(blocks[s].bx, blocks[s].bz);
		for (int s : was)
			if (!mark[s]) wipe(s);
	}
	void pick_pushed() {
		for (int s : pushed) around(blocks[s].bx, blocks[s].bz);
	}

	static float cr(float a, float b, float c, float d, float t) { // Catmull-Rom: keeps ripples that plain blending would wash out
		return b + 0.5f * t * (c - a + t * (2.f * a - 5.f * b + 4.f * c - d + t * (3.f * (b - c) + d - a)));
	}

	void advect() {
		const float q0 = DT / DX;
		each([&](int s) {
			const int x0 = (s % BLOCKS) * BLOCK, z0 = (s / BLOCKS) * BLOCK;
			for (int j = z0; j < z0 + BLOCK; j++)
				for (int i = x0; i < x0 + BLOCK; i++) {
					const int k = j * N + i;
					if (c2[k] <= 0.f) {
						th[k] = tv[k] = tf[k] = 0.f;
						continue;
					}
					const float gx = i - fx[k] * q0, gz = j - fz[k] * q0;
					const int x = (int)std::floor(gx), z = (int)std::floor(gz);
					const float tx = gx - x, tz = gz - z;
					int col[4], row[4];
					for (int m = 0; m < 4; m++) {
						col[m] = (x + m - 1) & MASK;
						row[m] = ((z + m - 1) & MASK) * N;
					}
					float any = 0.f;
					for (int m = 0; m < 4; m++) any += std::fabs(h[row[m] + col[1]]) + std::fabs(h[row[m] + col[2]]) + std::fabs(v[row[m] + col[1]]) + std::fabs(v[row[m] + col[2]]);
					if (any < 1e-6f) {
						th[k] = h[k] * 0.5f;
						tv[k] = v[k] * 0.5f;
					} else {
						float rh[4], rv[4];
						for (int m = 0; m < 4; m++) {
							rh[m] = cr(h[row[m] + col[0]], h[row[m] + col[1]], h[row[m] + col[2]], h[row[m] + col[3]], tx);
							rv[m] = cr(v[row[m] + col[0]], v[row[m] + col[1]], v[row[m] + col[2]], v[row[m] + col[3]], tx);
						}
						th[k] = cr(rh[0], rh[1], rh[2], rh[3], tz);
						tv[k] = cr(rv[0], rv[1], rv[2], rv[3], tz);
					}
					tf[k] = (foam[row[1] + col[1]] + (foam[row[1] + col[2]] - foam[row[1] + col[1]]) * tx) * (1.f - tz) + (foam[row[2] + col[1]] + (foam[row[2] + col[2]] - foam[row[2] + col[1]]) * tx) * tz;
				}
		});
		each([&](int s) {
			const int x0 = (s % BLOCKS) * BLOCK, z0 = (s / BLOCKS) * BLOCK;
			for (int j = z0; j < z0 + BLOCK; j++) {
				const size_t k = (size_t)j * N + x0;
				std::copy_n(th.begin() + k, BLOCK, h.begin() + k);
				std::copy_n(tv.begin() + k, BLOCK, v.begin() + k);
				std::copy_n(tf.begin() + k, BLOCK, foam.begin() + k);
			}
		});
	}

	void waves() {
		static constexpr float DAMP_H = 0.35f, DAMP_V = 0.55f, VISC = 0.012f;
		const float inv = 1.f / (DX * DX);
		const float kh = std::exp(-DAMP_H * DT), kv = std::exp(-DAMP_V * DT), kf = std::exp(-DT / 2.2f);
		each([&](int s) {
			const int x0 = (s % BLOCKS) * BLOCK, z0 = (s / BLOCKS) * BLOCK;
			for (int j = z0; j < z0 + BLOCK; j++)
				for (int i = x0; i < x0 + BLOCK; i++) {
					const int k = j * N + i;
					if (c2[k] <= 0.f) {
						tv[k] = 0.f;
						continue;
					}
					const int nb[4] = { j * N + ((i - 1) & MASK), j * N + ((i + 1) & MASK), ((j - 1) & MASK) * N + i, ((j + 1) & MASK) * N + i };
					float lh = 0.f, lv = 0.f; // banks reflect: a dry neighbour counts as level with this cell
					for (int q : nb)
						if (c2[q] > 0.f) {
							lh += h[q] - h[k];
							lv += v[q] - v[k];
						}
					tv[k] = (v[k] + DT * inv * (c2[k] * lh + VISC * lv)) * kv;
				}
		});
		energy = 0.f;
		each([&](int s) {
			Block &b = blocks[s];
			const int x0 = (s % BLOCKS) * BLOCK, z0 = (s / BLOCKS) * BLOCK;
			float e = 0.f;
			for (int j = 0; j < BLOCK; j++)
				for (int i = 0; i < BLOCK; i++) {
					const int k = (z0 + j) * N + x0 + i;
					if (c2[k] <= 0.f) continue;
					// waves leave at the window's edge: past its outermost ring of blocks nothing is worked on
					const int wi = b.bx * BLOCK + i - ox - BLOCK, wj = b.bz * BLOCK + j - oz - BLOCK, last = N - 2 * BLOCK - 1;
					const int d = std::min(std::min(wi, last - wi), std::min(wj, last - wj));
					const float edge = d < 20 ? 1.f - 0.12f * (1.f - d / 20.f) * (1.f - d / 20.f) : 1.f;
					const float keep = edge * bank[k];
					v[k] = tv[k] * keep;
					h[k] = std::min(MAX_H, std::max(-MAX_H, (h[k] + DT * v[k]) * kh * keep));
					foam[k] *= kf * edge;
					if (std::fabs(v[k]) > 1.2f) foam[k] = std::min(1.f, foam[k] + DT * 1.2f * (std::fabs(v[k]) - 1.2f)); // breaking
					e = std::max(e, std::max(std::fabs(h[k]) * 10.f, foam[k]));
				}
			b.energy = e;
		});
		for (int s : active) energy = std::max(energy, blocks[s].energy);
	}

	static uint16_t half(float f) {
		union {
			float f;
			uint32_t u;
		} q;
		q.f = f;
		const uint32_t sign = (q.u >> 16) & 0x8000u;
		const int e = (int)((q.u >> 23) & 255u) - 112;
		if (e <= 0) return (uint16_t)sign; // (too small to see)
		if (e >= 31) return (uint16_t)(sign | 0x7bffu);
		return (uint16_t)(sign | ((uint32_t)e << 10) | ((q.u >> 13) & 0x3ffu));
	}
	void output() {
		each([&](int s) {
			const int x0 = (s % BLOCKS) * BLOCK, z0 = (s / BLOCKS) * BLOCK;
			for (int j = z0; j < z0 + BLOCK; j++)
				for (int i = x0; i < x0 + BLOCK; i++) {
					const size_t k = (size_t)j * N + i;
					out[k * 2] = half(h[k]);
					out[k * 2 + 1] = half(foam[k]);
				}
		});
		out_changed = out_changed || !active.empty();
	}
};

} // namespace sc
