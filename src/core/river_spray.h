// Spray over a river: where it rises, read from the finished water mesh. Engine-free, unit-tested in tests/core_test.cpp.
// TerrainPath places the user's own effect scene there (TerrainPath.water_spray_scene, river_spray.cpp); the plugin draws
// no spray of its own.
//
// Blender's Mantaflow makes its whitewater with Ihmsen et al. 2012 ("Unified spray, foam and air bubbles for particle-based
// fluids"): each place gets potentials for trapped air (impacts, shear) and wave crests, weighted by kinetic energy, and
// the particles it emits are spray in the air, foam on the surface or bubbles under it. The water shader already draws
// the foam and the bubbles (milky, aerated water); this finds where spray belongs. The water mesh carries what it needs per vertex,
// for simulated and fixed-level water alike (CUSTOM0: flow, speed, steepness; CUSTOM1: foam, depth, agitation, age), so
// it needs no new simulation and nothing saved:
//   - energy: the speed the mesh draws (simulated water: m/s; fixed-level water stores a multiplier there, about 1), or
//     what the water gained falling down a steep face: sqrt(2 g h) from the highest steep water within a few metres
//     (free fall, as fall_speed in river_swe.h), whichever is more. Spray needs fast water;
//   - where it is torn up: a steep surface (falls, chutes: the water is thrown) or the simulation's agitation (jumps,
//     standing waves, eddy lines).
// Nearby places are gathered into emitters a couple of metres apart, each with its size (m2 of spraying water).
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <unordered_map>
#include <vector>

namespace sc {

struct SprayEmitter {
	float x = 0.f, y = 0.f, z = 0.f; // where it rises (the water's surface)
	float fx = 0.f, fz = 0.f; // the current there (unit, world X / Z; 0 when it has none)
	float speed = 0.f; // m/s
	float radius = 0.5f; // m: the area it rises from
	float weight = 0.f; // m2 of spraying water (potential x area)
	float strength = 0.f; // 0..1, from the weight
	bool fall = false; // where a Waterfall point's fall lands (river_curtain.h curtain_spray): its own scene when set
};

struct SprayParams {
	float min_speed = 1.5f, full_speed = 5.f; // m/s: the energy potential
	float min_steep = 0.35f, full_steep = 0.9f; // surface grade (1 = 45 deg)
	float threshold = 0.12f; // potentials below this emit nothing
	float spacing = 2.f; // m between emitters
	float fall_reach = 3.f; // m: how far (horizontally) the top of a drop is looked for
	int max_emitters = 64;
};

inline float spray_smooth(float a, float b, float x) {
	const float t = std::min(1.f, std::max(0.f, (x - a) / (b - a)));
	return t * t * (3.f - 2.f * t);
}

// What one vertex contributes, 0..1. p_c0, p_c1: its CUSTOM0 / CUSTOM1; p_speed: m/s (spray_speeds).
inline float spray_potential(const float *p_c0, const float *p_c1, float p_speed, const SprayParams &p = SprayParams()) {
	const float en = spray_smooth(p.min_speed, p.full_speed, p_speed);
	const float torn = std::max(spray_smooth(p.min_steep, p.full_steep, p_c0[3]), p_c1 ? std::min(1.f, std::max(0.f, p_c1[2])) : 0.f);
	return en * torn;
}

// p_vert: x, y, z per vertex; p_normal: x, y, z (may be empty); p_c0, p_c1: 4 floats per vertex (p_c1 may be empty);
// p_index: triangles (may be empty: every vertex then counts p_default_area).
inline std::vector<SprayEmitter> find_spray(const std::vector<float> &p_vert, const std::vector<float> &p_normal, const std::vector<float> &p_c0,
		const std::vector<float> &p_c1, const std::vector<int> &p_index, const SprayParams &p = SprayParams(), float p_default_area = 0.25f) {
	std::vector<SprayEmitter> out;
	const int n = (int)(p_vert.size() / 3);
	if (n == 0 || (int)p_c0.size() < n * 4) return out;
	const bool has_c1 = (int)p_c1.size() >= n * 4, has_n = (int)p_normal.size() >= n * 3;
	// each vertex's share of the surface (a third of its triangles), so a fine mesh doesn't spray more than a coarse one
	std::vector<float> area(n, p_index.empty() ? p_default_area : 0.f);
	for (size_t t = 0; t + 2 < p_index.size(); t += 3) {
		const int a = p_index[t], b = p_index[t + 1], c = p_index[t + 2];
		if (a < 0 || b < 0 || c < 0 || a >= n || b >= n || c >= n) continue;
		const float ux = p_vert[b * 3] - p_vert[a * 3], uz = p_vert[b * 3 + 2] - p_vert[a * 3 + 2];
		const float vx = p_vert[c * 3] - p_vert[a * 3], vz = p_vert[c * 3 + 2] - p_vert[a * 3 + 2];
		const float s = 0.5f * std::fabs(ux * vz - uz * vx) / 3.f;
		area[a] += s;
		area[b] += s;
		area[c] += s;
	}
	// the speed: the stored one, or what the water gained falling from the top of the steep face it is on or below
	std::vector<float> speed(n);
	{
		const float cs = std::max(0.5f, p.fall_reach);
		std::unordered_map<int64_t, std::vector<int>> steep; // the steep vertices, by 2D cell
		auto key = [&](float x, float z) { return ((int64_t)std::floor(x / cs) << 32) ^ (int64_t)(uint32_t)(int32_t)std::floor(z / cs); };
		for (int i = 0; i < n; i++)
			if (p_c0[i * 4 + 3] >= p.min_steep) steep[key(p_vert[i * 3], p_vert[i * 3 + 2])].push_back(i);
		for (int i = 0; i < n; i++) {
			speed[i] = std::fabs(p_c0[i * 4 + 2]);
			if (steep.empty() || (p_c0[i * 4 + 3] <= 0.f && !(has_c1 && p_c1[i * 4 + 2] > 0.f))) continue; // calm and flat: it can't spray
			const float x = p_vert[i * 3], y = p_vert[i * 3 + 1], z = p_vert[i * 3 + 2];
			float drop = 0.f;
			const int cx = (int)std::floor(x / cs), cz = (int)std::floor(z / cs);
			for (int dz = -1; dz <= 1; dz++)
				for (int dx = -1; dx <= 1; dx++) {
					auto it = steep.find(((int64_t)(cx + dx) << 32) ^ (int64_t)(uint32_t)(int32_t)(cz + dz));
					if (it == steep.end()) continue;
					for (int j : it->second) {
						const float ex = p_vert[j * 3] - x, ez = p_vert[j * 3 + 2] - z;
						if (ex * ex + ez * ez <= p.fall_reach * p.fall_reach) drop = std::max(drop, p_vert[j * 3 + 1] - y);
					}
				}
			speed[i] = std::max(speed[i], std::sqrt(2.f * 9.81f * std::min(drop, 20.f)));
		}
	}
	struct Cand {
		int i;
		float pot;
	};
	std::vector<Cand> cand;
	for (int i = 0; i < n; i++) {
		const float pot = spray_potential(&p_c0[i * 4], has_c1 ? &p_c1[i * 4] : nullptr, speed[i], p);
		if (pot >= p.threshold && area[i] > 0.f) cand.push_back({ i, pot });
	}
	if (cand.empty()) return out;
	std::stable_sort(cand.begin(), cand.end(), [](const Cand &a, const Cand &b) { return a.pot > b.pot; });
	// greedy: the strongest place left starts an emitter, the rest join the nearest one within the spacing
	struct Acc {
		double w = 0, x = 0, y = 0, z = 0, fx = 0, fz = 0, sp = 0, a = 0;
		float ymin = 1e30f;
	};
	std::vector<SprayEmitter> em;
	std::vector<Acc> acc;
	const float r2 = p.spacing * p.spacing;
	for (const Cand &c : cand) {
		const float x = p_vert[c.i * 3], y = p_vert[c.i * 3 + 1], z = p_vert[c.i * 3 + 2];
		int best = -1;
		float bd = r2;
		for (int e = 0; e < (int)em.size(); e++) {
			const float dx = x - em[e].x, dz = z - em[e].z, d = dx * dx + dz * dz;
			if (d < bd) {
				bd = d;
				best = e;
			}
		}
		if (best < 0) {
			SprayEmitter s;
			s.x = x;
			s.y = y;
			s.z = z;
			em.push_back(s);
			acc.push_back(Acc());
			best = (int)em.size() - 1;
		}
		const float *c0 = &p_c0[c.i * 4];
		// the current: simulated water has it in world X / Z (speed stored negative); fixed-level water in its own frame,
		// so there the way down the surface (the normal's lean) stands in: spray only rises where the water drops or runs fast
		float fx = 0.f, fz = 0.f;
		if (c0[2] < 0.f) {
			fx = c0[0];
			fz = c0[1];
		} else if (has_n) {
			fx = p_normal[c.i * 3];
			fz = p_normal[c.i * 3 + 2];
		}
		const float fl = std::sqrt(fx * fx + fz * fz);
		const float w = c.pot * area[c.i];
		Acc &A = acc[best];
		A.w += w;
		A.x += w * x;
		A.y += w * y;
		A.z += w * z;
		if (fl > 1e-4f) {
			A.fx += w * fx / fl;
			A.fz += w * fz / fl;
		}
		A.sp += w * speed[c.i];
		A.a += area[c.i];
		A.ymin = std::min(A.ymin, y);
	}
	for (int e = 0; e < (int)em.size(); e++) {
		const Acc &A = acc[e];
		if (A.w <= 0.0) continue;
		SprayEmitter s;
		s.x = (float)(A.x / A.w);
		s.z = (float)(A.z / A.w);
		s.y = std::min((float)(A.y / A.w), A.ymin + 0.5f); // it rises from the foot of a drop, not halfway up its face
		const float fl = (float)std::sqrt(A.fx * A.fx + A.fz * A.fz);
		if (fl > 1e-4f) {
			s.fx = (float)(A.fx / fl);
			s.fz = (float)(A.fz / fl);
		}
		s.speed = (float)(A.sp / A.w);
		s.radius = std::min(p.spacing, std::max(0.4f, std::sqrt((float)A.a / 3.14159265f)));
		s.weight = (float)A.w;
		s.strength = 1.f - std::exp(-s.weight / 3.f);
		out.push_back(s);
	}
	std::stable_sort(out.begin(), out.end(), [](const SprayEmitter &a, const SprayEmitter &b) { return a.weight > b.weight; });
	if ((int)out.size() > p.max_emitters) out.resize(p.max_emitters);
	return out;
}

} // namespace sc
