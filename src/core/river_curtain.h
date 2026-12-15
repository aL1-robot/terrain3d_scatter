// Waterfalls at a river's Waterfall points (TerrainPath: a curve point whose step mode is Waterfall). Engine-free,
// unit-tested in tests/core_test.cpp.
//
// The simulated water is a height field: one surface per place, so down a cliff it can only be a film on the rock. At a
// Waterfall point the water leaves the lip and flies free instead, as a mesh of its own (build_curtain_mesh, drawn with
// river_fall.gdshader), down to where it meets the water or the rock below. Nothing is carved, simulated or saved.
//
// What it is built from, in this order:
//   - the edge: the nearest place to the point, along the river, where the ground (or the simulated water, when there is
//     some) drops away. The ground is the terrain, so a Waterfall point over a cliff always has a fall, simulated or not;
//   - the water over the edge: the simulated water's level, depth and speed there; without a simulation (or where it
//     did not reach the edge) the river's discharge passing at critical depth h_c = (q^2 / g)^(1/3), which flow over a
//     free overfall passes through just upstream of the brink (Rouse 1936; Chanson, "The Hydraulics of Open Channel
//     Flow", 2004, ch. 3), at the critical speed sqrt(g h_c);
//   - the path: free fall from the lip (x = v0 t, y = -g t^2 / 2), or at the speed that lands it Throw metres out, until it
//     meets the water below (a pool) or the rock. On a steep face it runs on down the rock (a cascade) until the ground
//     levels out or it reaches water;
//   - the sheet: thickens and widens by a few per cent of the distance fallen (turbulent jets: Ervine & Falvey 1987,
//     "Behaviour of turbulent water jets in the atmosphere and in plunge pools"); a core through the jet's thickness
//     (between its top and its slower underside, which leaves from the bed), a shell just outside it and loose strands
//     further out give it depth;
//   - it tears into strands after the break-up length L_b = 6 q^0.32 (m, q in m2/s: Horeni 1956, as used by Castillo et
//     al. 2015, "Characterisation of rectangular free-falling jets"), divided by the point's Break-up;
//   - where it lands: a patch of churned white water (its own surface: river_fall_foam.gdshader) and spray (curtain_spray).
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <functional>
#include <vector>

#include "river_spray.h"

namespace sc {

// The water mesh as a grid (simulated water's vertices sit on one). has: a vertex is there; depth 0: the ring under the
// bank (not water). fu, fv: unit flow (world X / Z); speed in m/s.
struct WaterGrid {
	int nx = 0, nz = 0;
	float cell = 1.f, ox = 0.f, oz = 0.f;
	std::vector<uint8_t> has;
	std::vector<float> surf, depth, fu, fv, speed;
	int idx(int x, int z) const { return z * nx + x; }
	bool in(int x, int z) const { return x >= 0 && z >= 0 && x < nx && z < nz; }
	bool wet(int i) const { return has[i] && depth[i] > 1e-3f; }
	// the wet cell nearest to a world position (-1: none)
	int at(float p_x, float p_z) const {
		const int x = (int)std::lround((p_x - ox) / cell), z = (int)std::lround((p_z - oz) / cell);
		if (!in(x, z)) return -1;
		const int i = idx(x, z);
		return wet(i) ? i : -1;
	}
	// the bed under a world position: bilinear over the four cells around it, the wet ones only (a bank's dry cells hold
	// the water's level, not the ground's); NAN with none wet
	float bed(float p_x, float p_z) const {
		const float fx = (p_x - ox) / cell, fz = (p_z - oz) / cell;
		const int x = (int)std::floor(fx), z = (int)std::floor(fz);
		const float tx = fx - x, tz = fz - z;
		float sum = 0.f, wsum = 0.f;
		for (int k = 0; k < 4; k++) {
			const int cx = x + (k & 1), cz = z + (k >> 1);
			if (!in(cx, cz)) continue;
			const int i = idx(cx, cz);
			if (!wet(i)) continue;
			const float w = ((k & 1) ? tx : 1.f - tx) * ((k >> 1) ? tz : 1.f - tz) + 1e-4f;
			sum += w * (surf[i] - depth[i]);
			wsum += w;
		}
		return wsum > 0.f ? sum / wsum : NAN;
	}
	// the water's surface at a world position: bilinear over the wet cells around it; NAN with none wet
	float surface(float p_x, float p_z) const {
		const float fx = (p_x - ox) / cell, fz = (p_z - oz) / cell;
		const int x = (int)std::floor(fx), z = (int)std::floor(fz);
		const float tx = fx - x, tz = fz - z;
		float sum = 0.f, wsum = 0.f;
		for (int k = 0; k < 4; k++) {
			const int cx = x + (k & 1), cz = z + (k >> 1);
			if (!in(cx, cz)) continue;
			const int i = idx(cx, cz);
			if (!wet(i)) continue;
			const float w = ((k & 1) ? tx : 1.f - tx) * ((k >> 1) ? tz : 1.f - tz) + 1e-4f;
			sum += w * surf[i];
			wsum += w;
		}
		return wsum > 0.f ? sum / wsum : NAN;
	}
	float depth_at(float p_x, float p_z) const {
		const int i = at(p_x, p_z);
		return i >= 0 ? depth[i] : 0.f;
	}
};

// From the water mesh's arrays: x, y, z per vertex; CUSTOM0 (flow x, flow z, -speed, steepness) and CUSTOM1 (foam, depth,
// ...) 4 floats per vertex. Only simulated water (its speed stored negative) makes a grid. False when there is none.
inline bool water_grid_from_mesh(const std::vector<float> &p_vert, const std::vector<float> &p_c0, const std::vector<float> &p_c1, WaterGrid &G) {
	const int n = (int)(p_vert.size() / 3);
	if (n < 4 || (int)p_c0.size() < n * 4 || (int)p_c1.size() < n * 4) return false;
	bool sim = false;
	for (int i = 0; i < n && !sim; i++) sim = p_c0[i * 4 + 2] < 0.f;
	if (!sim) return false;
	std::vector<float> xs(n);
	float x0 = 1e30f, z0 = 1e30f, x1 = -1e30f, z1 = -1e30f;
	for (int i = 0; i < n; i++) {
		xs[i] = p_vert[i * 3];
		x0 = std::min(x0, p_vert[i * 3]);
		x1 = std::max(x1, p_vert[i * 3]);
		z0 = std::min(z0, p_vert[i * 3 + 2]);
		z1 = std::max(z1, p_vert[i * 3 + 2]);
	}
	std::sort(xs.begin(), xs.end());
	float cell = 1e30f;
	for (int i = 1; i < n; i++)
		if (xs[i] - xs[i - 1] > 1e-3f) cell = std::min(cell, xs[i] - xs[i - 1]);
	if (!(cell < 1e29f) || cell < 0.02f) return false;
	G.cell = cell;
	G.ox = x0;
	G.oz = z0;
	G.nx = (int)std::lround((x1 - x0) / cell) + 1;
	G.nz = (int)std::lround((z1 - z0) / cell) + 1;
	if ((double)G.nx * G.nz > 4.0e7) return false;
	const size_t N = (size_t)G.nx * G.nz;
	G.has.assign(N, 0);
	G.surf.assign(N, 0.f);
	G.depth.assign(N, 0.f);
	G.fu.assign(N, 0.f);
	G.fv.assign(N, 0.f);
	G.speed.assign(N, 0.f);
	for (int i = 0; i < n; i++) {
		const int x = (int)std::lround((p_vert[i * 3] - x0) / cell), z = (int)std::lround((p_vert[i * 3 + 2] - z0) / cell);
		if (!G.in(x, z)) continue;
		const int c = G.idx(x, z);
		G.has[c] = 1;
		G.surf[c] = p_vert[i * 3 + 1];
		G.depth[c] = std::max(0.f, p_c1[i * 4 + 1]);
		G.fu[c] = p_c0[i * 4];
		G.fv[c] = p_c0[i * 4 + 1];
		G.speed[c] = std::fabs(p_c0[i * 4 + 2]);
	}
	return true;
}

// The ground (the terrain) under a world position, NAN where unknown. Without one, only the simulated water is used.
using GroundFn = std::function<float(float, float)>;

// A Waterfall point's fall, as set on it.
struct FallSpec {
	int id = 0; // the curve point
	float x = 0.f, z = 0.f; // the point (world)
	float ux = 0.f, uz = 1.f; // downstream there (unit, horizontal)
	float width = -1.f; // m across; < 0: the water's own width over the edge (no water: the river's width)
	float throw_dist = -1.f; // m out from the lip where it lands; < 0: from the water's speed over the lip
	float break_up = 1.f; // x how soon it tears into strands
	float mist = 1.f; // x the spray and foam where it lands (0: none)
	float thickness = 1.f; // x how thick: its underside leaves from the bed at (1 - 0.35 thickness) x the speed (0: thin)
	// how many sheets of each kind (0 .. CURTAIN_MAX_SHEETS): the core's through the jet's thickness, the shell's and the
	// strands' further and further out
	int core_sheets = 1, shell_sheets = 1, strand_sheets = 1;
	float river_width = 5.f; // m: the river's width there
	float discharge = 0.f; // m3/s down the river: the water over the edge where no simulated water is (0: 1 m3/s)
};

struct CurtainParams {
	float spread = 0.03f; // the sheet thickens and widens by this per metre fallen
	float row_length = 0.3f; // m of path between the mesh's rows (at most max_rows)
	int max_rows = 96;
	float col_spacing = 0.3f; // m between the sheet's columns across
	float brink = 0.4f; // m upstream of the lip where the sheet starts, over the river's own surface (covers its edge)
	float min_drop = 0.5f; // m: falls less than this (on average) make no waterfall
	float max_fall = 150.f; // m: the most it falls where nothing below is known
	float edge_search = 4.f; // m along the river either side of the point where the edge is looked for (at least)
};

// A point of the path the water takes from the lip: where, and s since it left the lip (negative on the brink above it).
struct CurtainPt {
	float x = 0.f, y = 0.f, z = 0.f, t = 0.f;
};

struct CurtainColumn {
	float x = 0.f, y = 0.f, z = 0.f; // where the water leaves the lip (its surface)
	float ux = 0.f, uz = 1.f; // the way it leaves (unit, horizontal)
	float v0 = 0.f; // m/s, horizontal
	float depth = 0.f; // m, at the lip
	float drop = 0.f; // m: down to where it first meets water or rock (curtain_path: the most it may fall)
	CurtainPt land; // where it first meets water or rock
	std::vector<CurtainPt> path; // from the brink down to where it ends (water, or the foot of the rock it runs down)
	std::vector<CurtainPt> inner; // its underside: from the bed at the lip, slower; empty with Thickness 0
};

struct Curtain {
	int id = 0; // the Waterfall point
	std::vector<CurtainColumn> cols; // across the lip, col_spacing apart
	float cx = 0.f, cz = 0.f, ux = 0.f, uz = 1.f; // the lip's middle, downstream
	float lip_y = 0.f, pool_y = 0.f; // the water's level at the lip, and the lowest the sheet reaches below
	float drop = 0.f; // m: the tallest column, lip to where it ends
	float width = 0.f; // m across
	float q = 0.f; // m2/s, unit discharge at the lip (mean)
	float throw_used = 0.f; // m: where it first lands, out from the lip (mean)
	float break_up = 1.f, mist = 1.f, thickness = 1.f;
	int core_sheets = 1, shell_sheets = 1, strand_sheets = 1;
	bool simulated = false; // its water from the simulation (else from the river's discharge)
};
constexpr int CURTAIN_MAX_SHEETS = 8; // of each kind

// The underside's speed over the top's for a Thickness.
inline float curtain_inner_speed(float p_thickness) { return std::max(0.f, 1.f - 0.35f * std::max(0.f, p_thickness)); }
inline float curtain_breakup_length(float p_q) { return 6.f * std::pow(std::max(1e-4f, p_q), 0.32f); } // Horeni 1956
inline float curtain_time(float p_drop) { return std::sqrt(2.f * std::max(0.f, p_drop) / 9.81f); } // s to fall p_drop
// The landing point's distance out from the lip (m) for water leaving it at p_v0 and falling free.
inline float curtain_throw(float p_v0, float p_drop) { return p_v0 * curtain_time(p_drop); }
inline float curtain_critical_depth(float p_q) { return std::cbrt(std::max(0.f, p_q) * std::max(0.f, p_q) / 9.81f); }

// The path from the lip in steps of 0.01 s: free fall until it meets the water below (G) or the rock (p_ground).
//   - water: it ends there;
//   - rock below the lip's bed: where the rock is about level (a ledge, a pool's bottom with no water simulated) it ends;
//     on a steep face it runs on down it, just off the rock, and flies free again where the face falls away faster;
//   - never more than c.drop below the lip.
// p_end_y (the underside): runs down to that level instead, through water on the way, riding just off the rock.
// r_land: where it first meets water or rock below the lip.
inline std::vector<CurtainPt> curtain_path(const CurtainColumn &c, const WaterGrid *G, const GroundFn &p_ground, float p_end_y = NAN,
		CurtainPt *r_land = nullptr) {
	const bool to_end = std::isfinite(p_end_y);
	const float g = 9.81f, dt = 0.01f, off = 0.1f; // (off: how far off the rock it runs down a face)
	const float floor_y = c.y - std::max(0.f, c.drop);
	const float lip_bed = c.y - std::max(0.f, c.depth);
	std::vector<CurtainPt> out;
	float x = c.x, y = c.y, z = c.z, vx = c.ux * c.v0, vy = 0.f, vz = c.uz * c.v0, t = 0.f;
	bool landed = false;
	out.push_back({ x, y, z, 0.f });
	auto land = [&](const CurtainPt &q) {
		if (!landed && r_land) *r_land = q;
		landed = true;
	};
	for (int s = 0; s < 4000; s++) {
		const float px = x, py = y, pz = z;
		vy -= g * dt;
		x += vx * dt;
		y += vy * dt;
		z += vz * dt;
		t += dt;
		// the water below, not the river above the lip (which the jet leaves level, up to a cell before the edge)
		float wy = G && !to_end && t > 0.05f ? G->surface(x, z) : NAN;
		if (std::isfinite(wy) && wy > lip_bed - 0.05f) wy = NAN;
		const float stop = to_end ? std::max(p_end_y, floor_y) : std::isfinite(wy) ? std::max(wy, floor_y) : floor_y;
		if (y <= stop) {
			const float a = py - stop, b = stop - y;
			const float f = a > 0.f ? a / std::max(1e-6f, a + b) : 0.f;
			const CurtainPt q{ px + (x - px) * f, stop, pz + (z - pz) * f, t - dt + dt * f };
			out.push_back(q);
			land(q);
			return out;
		}
		const float gy = p_ground ? p_ground(x, z) : NAN;
		if (std::isfinite(gy) && y < gy + off) { // on the rock
			const float hx = std::hypot(x - px, z - pz);
			const float slope = hx > 1e-6f ? (py - (gy + off)) / hx : 0.f; // how steeply it runs down here
			y = gy + off;
			const bool below_lip = gy < lip_bed - 0.3f;
			if (below_lip) land({ x, y, z, t });
			if (!to_end && below_lip && slope < 0.35f) { // about level: it ends (the pool it would fill)
				out.push_back({ x, y, z, t });
				return out;
			}
			vy = std::min(0.f, (y - py) / dt); // runs on down the face, at the face's slope
			const float hs = std::hypot(vx, vz);
			if (hs < 1.f) { // (never stalls on it)
				vx = c.ux * 1.f;
				vz = c.uz * 1.f;
			}
		}
		out.push_back({ x, y, z, t });
	}
	return out;
}

inline float curtain_path_length(const std::vector<CurtainPt> &p) {
	float L = 0.f;
	for (size_t k = 1; k < p.size(); k++) L += std::sqrt((p[k].x - p[k - 1].x) * (p[k].x - p[k - 1].x) + (p[k].y - p[k - 1].y) * (p[k].y - p[k - 1].y) + (p[k].z - p[k - 1].z) * (p[k].z - p[k - 1].z));
	return L;
}

// The path at p_count + 1 points equally spaced along its length (first and last kept).
inline std::vector<CurtainPt> curtain_resample(const std::vector<CurtainPt> &p, int p_count) {
	std::vector<CurtainPt> out;
	if (p.empty()) return out;
	std::vector<float> cum(p.size(), 0.f);
	for (size_t k = 1; k < p.size(); k++) cum[k] = cum[k - 1] + std::sqrt((p[k].x - p[k - 1].x) * (p[k].x - p[k - 1].x) + (p[k].y - p[k - 1].y) * (p[k].y - p[k - 1].y) + (p[k].z - p[k - 1].z) * (p[k].z - p[k - 1].z));
	const float L = cum.back();
	size_t k = 1;
	for (int r = 0; r <= p_count; r++) {
		const float s = L * (float)r / std::max(1, p_count);
		while (k + 1 < p.size() && cum[k] < s) k++;
		if (p.size() < 2) {
			out.push_back(p[0]);
			continue;
		}
		const CurtainPt &a = p[k - 1], &b = p[k];
		const float f = cum[k] > cum[k - 1] ? std::clamp((s - cum[k - 1]) / (cum[k] - cum[k - 1]), 0.f, 1.f) : 0.f;
		out.push_back({ a.x + (b.x - a.x) * f, a.y + (b.y - a.y) * f, a.z + (b.z - a.z) * f, a.t + (b.t - a.t) * f });
	}
	return out;
}

// The waterfall at a Waterfall point. G: the simulated water (null: none); p_ground: the terrain (null: none). False
// where neither is known there, or no edge is near the point, or the water falls less than min_drop.
inline bool make_fall_curtain(const FallSpec &f, const WaterGrid *G, const GroundFn &p_ground, Curtain &C, const CurtainParams &p = CurtainParams()) {
	C = Curtain();
	const float ul = std::sqrt(f.ux * f.ux + f.uz * f.uz);
	if (ul < 1e-4f) return false;
	if (G && G->nx < 2) G = nullptr;
	if (!G && !p_ground) return false;
	const float ux = f.ux / ul, uz = f.uz / ul, ax = -uz, az = ux;
	// the top of what is there: the water's surface, or the ground where there is no water
	auto level = [&](float x, float z) {
		const float w = G ? G->surface(x, z) : NAN, gr = p_ground ? p_ground(x, z) : NAN;
		if (std::isfinite(w) && std::isfinite(gr)) return std::max(w, gr);
		return std::isfinite(w) ? w : gr;
	};
	auto lv = [&](float d) { return level(f.x + ux * d, f.z + uz * d); };
	// the edge: the nearest place to the point (either way along the river) where it drops 0.5 m or more within a metre
	const float reach = std::max(p.edge_search, 0.5f * f.river_width);
	auto drops = [&](float d) {
		const float a = lv(d), b = lv(d + 1.f);
		return std::isfinite(a) && std::isfinite(b) && a - b >= 0.5f;
	};
	float e = NAN;
	for (float d = 0.f; d <= reach && !std::isfinite(e); d += 0.25f) {
		if (drops(d)) e = d;
		else if (drops(-d)) e = -d;
	}
	if (!std::isfinite(e)) return false;
	while (e > -reach - 2.f && drops(e - 0.25f)) e -= 0.25f; // back to where the drop starts
	// then on to the brink itself: while the next quarter metre is still about level (it starts within that metre)
	for (int k = 0; k < 4; k++) {
		const float a = lv(e), b = lv(e + 0.25f);
		if (!std::isfinite(a) || !std::isfinite(b) || a - b > 0.1f) break;
		e += 0.25f;
	}
	const float lx = f.x + ux * e, lz = f.z + uz * e;
	// across: the water's own width just above the lip (simulated), else the river's
	const float bx = lx - ux * 0.5f, bz = lz - uz * 0.5f;
	auto wet_at = [&](float s) { return G ? G->at(bx + ax * s, bz + az * s) : -1; };
	float mid = 0.f, wide = std::max(1.f, f.river_width);
	if (G) {
		const float cs = G->cell, look = 0.75f * std::max(1.f, f.river_width) + 2.f;
		float c0 = NAN;
		for (float r = 0.f; r <= look && !std::isfinite(c0); r += 0.5f * cs) {
			if (wet_at(r) >= 0) c0 = r;
			else if (wet_at(-r) >= 0) c0 = -r;
		}
		if (std::isfinite(c0)) {
			float left = c0, right = c0;
			while (left - 0.5f * cs > -look && wet_at(left - 0.5f * cs) >= 0) left -= 0.5f * cs;
			while (right + 0.5f * cs < look && wet_at(right + 0.5f * cs) >= 0) right += 0.5f * cs;
			mid = 0.5f * (left + right);
			wide = std::max(cs, right - left);
		}
	}
	const float width = f.width > 0.f ? f.width : wide;
	const int ncol = std::max(2, (int)std::lround(width / p.col_spacing) + 1);
	// without simulated water there: the river's discharge over the edge at critical depth
	const float qd = std::max(0.05f, f.discharge > 0.f ? f.discharge : 1.f) / std::max(1.f, f.river_width);
	const float hc = std::max(0.05f, curtain_critical_depth(qd));
	float lowest = 1e30f; // the river's lowest water: where there is no ground, the most it can fall
	if (G && !p_ground)
		for (size_t i = 0; i < G->surf.size(); i++)
			if (G->wet((int)i)) lowest = std::min(lowest, G->surf[i]);
	C.id = f.id;
	C.ux = ux, C.uz = uz;
	C.cx = lx + ax * mid, C.cz = lz + az * mid;
	C.break_up = std::max(0.f, f.break_up), C.mist = std::max(0.f, f.mist), C.thickness = std::max(0.f, f.thickness);
	C.core_sheets = std::clamp(f.core_sheets, 0, CURTAIN_MAX_SHEETS);
	C.shell_sheets = std::clamp(f.shell_sheets, 0, CURTAIN_MAX_SHEETS);
	C.strand_sheets = std::clamp(f.strand_sheets, 0, CURTAIN_MAX_SHEETS);
	int from_sim = 0;
	for (int k = 0; k < ncol; k++) {
		const float s = mid - 0.5f * width + width * (float)k / (ncol - 1);
		CurtainColumn c;
		c.x = lx + ax * s;
		c.z = lz + az * s;
		c.ux = ux, c.uz = uz;
		int j = wet_at(s);
		for (float r = 0.25f; j < 0 && G && r <= 1.5f; r += 0.25f) j = wet_at(s + (s > mid ? -r : r)); // a set width wider than the water
		if (j >= 0) {
			c.y = G->surf[j];
			c.depth = std::max(0.02f, G->depth[j]);
			c.v0 = std::max(G->speed[j], std::sqrt(9.81f * c.depth)); // at least critical at the brink
			from_sim++;
		} else {
			const float gr = p_ground ? p_ground(bx + ax * s, bz + az * s) : NAN;
			if (!std::isfinite(gr)) continue;
			c.depth = hc;
			c.y = gr + hc;
			c.v0 = std::sqrt(9.81f * hc);
		}
		c.drop = p_ground ? p.max_fall : lowest < 1e29f ? std::max(0.f, c.y - lowest) : 10.f;
		C.cols.push_back(c);
	}
	if (C.cols.size() < 2) return false;
	C.simulated = from_sim * 2 >= (int)C.cols.size();
	double ly = 0.0, q = 0.0, fall = 0.0, land = 0.0;
	for (const CurtainColumn &c : C.cols) ly += c.y;
	C.lip_y = (float)(ly / C.cols.size());
	C.pool_y = 1e30f;
	for (CurtainColumn &c : C.cols) {
		const float most = c.drop;
		c.path = curtain_path(c, G, p_ground, NAN, &c.land);
		if (f.throw_dist >= 0.f) // lands Throw out: the speed for that (where it lands depends on the speed: a few rounds)
			for (int it = 0; it < 5; it++) {
				c.v0 = std::max(0.02f, f.throw_dist) / std::max(0.05f, curtain_time(std::max(0.05f, c.y - c.land.y)));
				c.path = curtain_path(c, G, p_ground, NAN, &c.land);
			}
		c.drop = std::max(0.f, c.y - c.land.y);
		C.drop = std::max(C.drop, c.y - c.path.back().y);
		C.pool_y = std::min(C.pool_y, c.path.back().y);
		fall += c.drop;
		q += c.v0 * c.depth;
		land += (c.land.x - c.x) * ux + (c.land.z - c.z) * uz;
		// the brink: the sheet starts a little upstream, on the river's own surface, so it grows out of it
		const CurtainPt brink{ c.x - ux * p.brink, c.y, c.z - uz * p.brink, -p.brink / std::max(0.3f, c.v0) };
		if (C.thickness > 0.f) {
			// the underside (the lower nappe): leaves from the bed, slower than the top (the bed slows the water near it),
			// so the jet has a thickness from the lip on
			CurtainColumn b = c;
			b.y = c.y - c.depth;
			b.depth = 0.f;
			b.v0 = c.v0 * curtain_inner_speed(C.thickness);
			b.drop = most;
			c.inner = curtain_path(b, G, p_ground, c.path.back().y);
			c.inner.insert(c.inner.begin(), brink);
		}
		c.path.insert(c.path.begin(), brink);
	}
	if (fall / C.cols.size() < p.min_drop) return false;
	C.q = (float)(q / C.cols.size());
	C.width = width;
	C.throw_used = (float)(land / C.cols.size());
	return true;
}

// Without a ground: the simulated water only (as a Waterfall point always had).
inline bool make_fall_curtain(const FallSpec &f, const WaterGrid &G, Curtain &C, const CurtainParams &p = CurtainParams()) {
	return make_fall_curtain(f, &G, GroundFn(), C, p);
}

// The curtains as meshes for river_fall.gdshader. Per fall, sheets of rows along each column's path (equal steps of its
// length) and columns across (plus a see-through column half a spacing out on each side: its ragged ends). Layers:
// 4 the underside, 0 the core (through the jet), 1 the shell, 2 loose strands; drawn in that order (one transparent
// mesh, by index: from the rock outward). Per vertex:
//   uv:      (metres across the lip, from its middle, where this water left it; metres along the path from the lip,
//             negative on the brink)
//   uv2:     (speed over the lip m/s, depth over the lip m)
//   custom0: (t: s since it left the lip, d: m fallen, D: m down to where this sheet ends, L_b / Break-up: m)
//   color:   (layer / 8, copy / 8, how far across 0 .. 1, 0 at the ragged ends .. 1)
//   custom1: (1 where it lies on the rock (running down a face) .. 0 in the air, 0, 0, 0)
// r_foam: the churned patches where they land (their own surface; see build_curtain_foam); null: none built.
struct CurtainMesh {
	std::vector<float> vert, normal, tangent, uv, uv2, custom0, color, custom1; // 3, 3, 4, 2, 2, 4, 4, 4 floats per vertex
	std::vector<int> index;
	int vertex_count() const { return (int)(vert.size() / 3); }
};

namespace curtain_detail {
struct CV3 {
	float x = 0.f, y = 0.f, z = 0.f;
};
inline CV3 sub(CV3 a, CV3 b) { return { a.x - b.x, a.y - b.y, a.z - b.z }; }
inline CV3 norm(CV3 a) {
	const float l = std::sqrt(a.x * a.x + a.y * a.y + a.z * a.z);
	return l > 1e-6f ? CV3{ a.x / l, a.y / l, a.z / l } : CV3{ 0.f, 1.f, 0.f };
}
inline CV3 cross(CV3 a, CV3 b) { return { a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x }; }
inline void push(CurtainMesh &M, CV3 v, CV3 n, CV3 tg, float u, float s, float v0, float h, float c0, float c1, float c2, float c3, float r, float g, float b,
		float a, float p_rock = 0.f) {
	M.vert.insert(M.vert.end(), { v.x, v.y, v.z });
	M.custom1.insert(M.custom1.end(), { p_rock, 0.f, 0.f, 0.f });
	M.normal.insert(M.normal.end(), { n.x, n.y, n.z });
	M.tangent.insert(M.tangent.end(), { tg.x, tg.y, tg.z, 1.f });
	M.uv.insert(M.uv.end(), { u, s });
	M.uv2.insert(M.uv2.end(), { v0, h });
	M.custom0.insert(M.custom0.end(), { c0, c1, c2, c3 });
	M.color.insert(M.color.end(), { r, g, b, a });
}
} // namespace curtain_detail

// The churned water where a curtain lands, on the water (or the ground) there: a grid around the line where it lands,
// following the surface, fading out over about a metre wherever it ends. Per vertex for river_fall_foam.gdshader:
//   uv (m across from the fall's middle, m out from where it lands: negative toward the face), uv2 (half the fall's
//   width m, the patch's radius m), custom0 (m beyond the fall's ends, the fall's height m, the Mist, 0), color.a: how
//   strong it is there.
inline void build_curtain_foam(const Curtain &C, const WaterGrid *G, const GroundFn &p_ground, CurtainMesh &T) {
	using namespace curtain_detail;
	if (C.cols.size() < 2) return;
	const float ax = -C.uz, az = C.ux;
	const float rad = (1.f + 0.1f * C.drop) * std::clamp(std::sqrt(C.mist), 0.3f, 1.6f);
	const float land = C.throw_used;
	const float back = std::min(1.5f * rad, std::max(0.f, land - 0.05f)), front = 2.5f * rad, side = 1.5f * rad;
	const float span_a = back + front, span_b = C.width + 2.f * side;
	const int na = std::clamp((int)std::ceil(span_a / 0.4f), 6, 80), nb = std::clamp((int)std::ceil(span_b / 0.4f), 4, 80);
	const int nv = (na + 1) * (nb + 1);
	std::vector<CV3> pos(nv);
	std::vector<float> w(nv), sv(nv), av(nv), bv(nv);
	auto level = [&](float x, float z) {
		const float wy = G ? G->surface(x, z) : NAN, gy = p_ground ? p_ground(x, z) : NAN;
		if (std::isfinite(wy) && std::isfinite(gy)) return std::max(wy, gy);
		return std::isfinite(wy) ? wy : gy;
	};
	for (int b = 0; b <= nb; b++)
		for (int a = 0; a <= na; a++) {
			const int i = b * (na + 1) + a;
			const float s = -0.5f * C.width - side + span_b * (float)b / nb;
			const float al = land - back + span_a * (float)a / na;
			const float along = std::max(0.05f, al);
			CV3 v{ C.cx + C.ux * along + ax * s, C.pool_y, C.cz + C.uz * along + az * s };
			const float y = level(v.x, v.z);
			// only where the surface is about the pool's level: not up the face or a bank, not down a drop past it
			float k = std::isfinite(y) && y < C.pool_y + 0.5f && y > C.pool_y - 1.f ? 1.f : 0.f;
			v.y = (std::isfinite(y) ? std::clamp(y, C.pool_y - 1.f, C.pool_y + 0.5f) : C.pool_y) + 0.06f;
			// an oval around where it lands: full inside, gone at its rim
			const float ea = (al - land) / (al < land ? std::max(0.3f, back) : front);
			const float eb = std::max(0.f, std::fabs(s) - 0.5f * C.width) / side;
			const float r = std::sqrt(ea * ea + eb * eb);
			k *= 1.f - std::clamp((r - 0.55f) / 0.45f, 0.f, 1.f);
			pos[i] = v, w[i] = k, sv[i] = s, av[i] = al - land, bv[i] = std::max(0.f, std::fabs(s) - 0.5f * C.width);
		}
	// smooth over the water's small bumps (never lower than it: only the dips fill)
	for (int pass = 0; pass < 3; pass++) {
		std::vector<float> y1(nv);
		for (int b = 0; b <= nb; b++)
			for (int a = 0; a <= na; a++) {
				float sum = 0.f;
				int cnt = 0;
				for (int db = -1; db <= 1; db++)
					for (int da = -1; da <= 1; da++) {
						const int bb = b + db, aa = a + da;
						if (bb < 0 || bb > nb || aa < 0 || aa > na) continue;
						sum += pos[bb * (na + 1) + aa].y, cnt++;
					}
				const int i = b * (na + 1) + a;
				y1[i] = std::max(pos[i].y, sum / cnt);
			}
		for (int i = 0; i < nv; i++) pos[i].y = y1[i];
	}
	// fade over about a metre from wherever it is cut (the face, a bank, a drop): blur the strength
	for (int pass = 0; pass < 3; pass++) {
		std::vector<float> w1(nv);
		for (int b = 0; b <= nb; b++)
			for (int a = 0; a <= na; a++) {
				const int i = b * (na + 1) + a;
				float mn = w[i];
				for (int db = -1; db <= 1; db++)
					for (int da = -1; da <= 1; da++) {
						const int bb = b + db, aa = a + da;
						if (bb >= 0 && bb <= nb && aa >= 0 && aa <= na) mn = std::min(mn, w[bb * (na + 1) + aa]);
					}
				w1[i] = 0.5f * (w[i] + mn);
			}
		w.swap(w1);
	}
	const int base = T.vertex_count();
	for (int b = 0; b <= nb; b++)
		for (int a = 0; a <= na; a++) {
			const int i = b * (na + 1) + a;
			const CV3 da = sub(pos[b * (na + 1) + std::min(na, a + 1)], pos[b * (na + 1) + std::max(0, a - 1)]);
			const CV3 db = sub(pos[std::min(nb, b + 1) * (na + 1) + a], pos[std::max(0, b - 1) * (na + 1) + a]);
			CV3 n = norm(cross(da, db));
			if (n.y < 0.f) n = { -n.x, -n.y, -n.z };
			const bool rim = a == 0 || a == na || b == 0 || b == nb;
			push(T, pos[i], n, { ax, 0.f, az }, sv[i], av[i], 0.5f * C.width, rad, bv[i], C.drop, C.mist, 0.f, 1.f, 1.f, 1.f, rim ? 0.f : w[i]);
		}
	for (int b = 0; b < nb; b++)
		for (int a = 0; a < na; a++) {
			const int i0 = base + b * (na + 1) + a, i1 = i0 + 1, i2 = i0 + na + 1, i3 = i2 + 1;
			T.index.insert(T.index.end(), { i0, i1, i2, i1, i3, i2 });
		}
}

inline CurtainMesh build_curtain_mesh(const std::vector<Curtain> &p_curtains, const WaterGrid *G, const CurtainParams &p = CurtainParams(),
		CurtainMesh *r_foam = nullptr, const GroundFn &p_ground = GroundFn()) {
	using namespace curtain_detail;
	CurtainMesh M;
	for (const Curtain &C : p_curtains) {
		const int nc = (int)C.cols.size();
		if (nc < 2) continue;
		const float lb = curtain_breakup_length(C.q) / std::max(0.05f, C.break_up);
		const float cs = C.width / (nc - 1);
		const float ax = -C.uz, az = C.ux;
		// the columns plus a see-through one half a column out on each side (the ragged ends)
		std::vector<const CurtainColumn *> cols;
		std::vector<float> shift;
		cols.push_back(&C.cols.front()), shift.push_back(-0.5f * cs);
		for (const CurtainColumn &c : C.cols) cols.push_back(&c), shift.push_back(0.f);
		cols.push_back(&C.cols.back()), shift.push_back(0.5f * cs);
		const int ncol = (int)cols.size();
		float longest = 0.f;
		for (const CurtainColumn *c : cols) longest = std::max(longest, curtain_path_length(c->path));
		const int rows = std::clamp((int)std::ceil(longest / p.row_length), 4, p.max_rows);
		const bool vol = C.thickness > 0.f;
		// each column's top (U) and underside (I) at rows + 1 points along their lengths
		std::vector<std::vector<CurtainPt>> U(ncol), I(ncol);
		for (int k = 0; k < ncol; k++) {
			U[k] = curtain_resample(cols[k]->path, rows);
			I[k] = curtain_resample(vol && cols[k]->inner.size() >= 2 ? cols[k]->inner : cols[k]->path, rows);
			for (int r = 0; r <= rows; r++) { // (the ragged ends' columns half a spacing out)
				U[k][r].x += ax * shift[k], U[k][r].z += az * shift[k];
				I[k][r].x += ax * shift[k], I[k][r].z += az * shift[k];
			}
		}
		static const int ORDER[4] = { 4, 0, 1, 2 };
		for (int o = vol ? 0 : 1; o < 4; o++) {
			const int layer = ORDER[o];
			const int copies = layer == 4 ? 1 : layer == 0 ? C.core_sheets : layer == 1 ? C.shell_sheets : C.strand_sheets;
			for (int copy = 0; copy < copies; copy++) {
				const float f = (copy + 1.f) / (copies + 1.f); // the core's: evenly through the jet
				// how far out from the top (m: per m of depth over the lip at first, per m fallen after) and how much wider
				float out_h = 0.f, out_s = 0.f, wide_k = 1.f;
				if (layer == 1) out_h = 0.35f + 0.3f * copy, out_s = 1.2f + 0.6f * copy, wide_k = 1.3f + 0.25f * copy;
				else if (layer == 2) out_h = 0.8f + 0.4f * copy, out_s = 2.4f + 0.9f * copy, wide_k = 1.8f + 0.3f * copy;
				else if (layer == 4) out_s = -0.8f, wide_k = 1.15f;
				else if (!vol) out_h = -0.3f * (copy - 0.5f * (copies - 1)), out_s = -0.8f * (copy - 0.5f * (copies - 1));
				const int base = M.vertex_count();
				const size_t N = (size_t)ncol * (rows + 1);
				std::vector<CV3> P(N), SV(N), SN(N), SA(N);
				std::vector<float> ST(N), SD(N), SS(N), SU(N), SR(N, 0.f);
				for (int k = 0; k < ncol; k++)
					for (int r = 0; r <= rows; r++) {
						const CurtainPt &a = U[k][r], &b = I[k][r];
						const float m = layer == 4 ? 0.f : layer == 0 && vol ? f : 1.f; // 0 the underside .. 1 the top
						P[(size_t)k * (rows + 1) + r] = { b.x + (a.x - b.x) * m, b.y + (a.y - b.y) * m, b.z + (a.z - b.z) * m };
						ST[(size_t)k * (rows + 1) + r] = b.t + (a.t - b.t) * m;
					}
				for (int k = 0; k < ncol; k++) {
					const CurtainColumn &c = *cols[k];
					const float frac = 2.f * (float)k / (ncol - 1) - 1.f; // -1 .. 1 across: it fans out from its middle
					float acc = 0.f;
					for (int r = 0; r <= rows; r++) {
						const size_t i = (size_t)k * (rows + 1) + r;
						const CV3 q = P[i];
						if (r > 0) acc += std::sqrt(std::max(0.f, (q.x - P[i - 1].x) * (q.x - P[i - 1].x) + (q.y - P[i - 1].y) * (q.y - P[i - 1].y) + (q.z - P[i - 1].z) * (q.z - P[i - 1].z)));
						const CV3 down = norm(sub(P[(size_t)k * (rows + 1) + std::min(rows, r + 1)], P[(size_t)k * (rows + 1) + std::max(0, r - 1)]));
						const CV3 across = norm(sub(P[(size_t)std::min(ncol - 1, k + 1) * (rows + 1) + r], P[(size_t)std::max(0, k - 1) * (rows + 1) + r]));
						CV3 n = norm(cross(down, across)); // facing out: away from the rock, the way it leaves, and up
						if (n.x * c.ux + n.y + n.z * c.uz < 0.f) n = { -n.x, -n.y, -n.z };
						const float d = std::max(0.f, c.y - q.y);
						// all the sheets leave the lip together, out of the river's surface, and part over the first 0.6 m
						const float part = std::clamp(d / 0.6f, 0.f, 1.f), ramp = part * part * (3.f - 2.f * part);
						const float o = out_h * c.depth * ramp + out_s * p.spread * d;
						const float wd = p.spread * d * frac * wide_k;
						CV3 v{ q.x + n.x * o + across.x * wd, q.y + n.y * o, q.z + n.z * o + across.z * wd };
						// spread sideways over a sloping face: on the rock, not in it
						const float gb = p_ground ? p_ground(v.x, v.z) : G ? G->bed(v.x, v.z) : NAN;
						if (std::isfinite(gb)) {
							v.y = std::max(v.y, std::min(q.y + 0.5f, gb + 0.08f));
							// on the rock (the terrain, drawn and shadowed coarser further off, may cover it there)
							const float gap = v.y - gb;
							SR[i] = 1.f - std::clamp((gap - 0.25f) / 0.75f, 0.f, 1.f);
						}
						SV[i] = v, SN[i] = n, SA[i] = across, SD[i] = d, SS[i] = acc - p.brink;
					}
				}
				// uv.x: where the water was across the lip (m from its middle): the water keeps its place across as it falls,
				// so the streaks run straight down it. (Measured across each row where it is instead, the streaks kinked
				// wherever the sheet lay over bumpy rock: each row's width jittered)
				for (int k = 0; k < ncol; k++)
					for (int r = 0; r <= rows; r++) SU[(size_t)k * (rows + 1) + r] = -0.5f * (C.width + cs) + cs * k;
				for (int k = 0; k < ncol; k++) {
					const CurtainColumn &c = *cols[k];
					const float end = std::max(0.f, c.y - P[(size_t)k * (rows + 1) + rows].y); // where this sheet ends
					const float edge = (k == 0 || k == ncol - 1) ? 0.f : 1.f;
					for (int r = 0; r <= rows; r++) {
						const size_t i = (size_t)k * (rows + 1) + r;
						push(M, SV[i], SN[i], SA[i], SU[i], SS[i], c.v0, c.depth, ST[i], SD[i], end, lb, layer / 8.f, copy / 8.f, (float)k / (ncol - 1), edge, SR[i]);
					}
				}
				for (int k = 0; k + 1 < ncol; k++)
					for (int r = 0; r < rows; r++) {
						const int a = base + k * (rows + 1) + r, b = a + 1, c = a + rows + 1, d = c + 1;
						M.index.insert(M.index.end(), { a, c, b, b, c, d });
					}
			}
		}
		if (r_foam) build_curtain_foam(C, G, p_ground, *r_foam);
	}
	return M;
}

// Spray where the curtains end: an emitter about every p_spacing metres along each one's foot (more with more Mist,
// none at 0). Strength grows with the water's energy, the flow over the lip times the height, and the Mist.
inline std::vector<SprayEmitter> curtain_spray(const std::vector<Curtain> &p_curtains, float p_spacing) {
	std::vector<SprayEmitter> out;
	const float sp = std::max(0.5f, p_spacing);
	for (const Curtain &C : p_curtains) {
		const int nc = (int)C.cols.size();
		if (nc == 0 || C.mist <= 0.f) continue;
		const int groups = std::max(1, std::min(nc, (int)std::lround(C.width * std::sqrt(C.mist) / sp)));
		for (int g = 0; g < groups; g++) {
			const int a = g * nc / groups, b = std::max(a + 1, (g + 1) * nc / groups);
			SprayEmitter e;
			e.fall = true;
			float v = 0.f, q = 0.f, drop = 0.f;
			for (int k = a; k < b; k++) {
				const CurtainColumn &c = C.cols[k];
				const CurtainPt end = c.path.size() >= 2 ? c.land : CurtainPt{ c.x, c.y - c.drop, c.z, 0.f };
				e.x += end.x;
				e.y += end.y;
				e.z += end.z;
				v += std::sqrt(c.v0 * c.v0 + 2.f * 9.81f * c.drop);
				q += c.v0 * c.depth;
				drop += c.drop;
			}
			const float m = (float)(b - a);
			const float len = C.width * m / nc;
			e.x /= m;
			e.y /= m;
			e.z /= m;
			e.fx = C.ux;
			e.fz = C.uz;
			e.speed = v / m;
			e.radius = std::max(0.4f, 0.5f * len);
			e.weight = (q / m) * (drop / m) * len * C.mist; // m4/s: about the power that lands here, over rho g
			e.strength = 1.f - std::exp(-e.weight / 1.5f);
			out.push_back(e);
		}
	}
	return out;
}

// p_found (find_spray) with the curtains' own spray: the places on a fall's face or near where it lands (within p_spacing)
// give way to the curtain's, which sit where the water really lands.
inline std::vector<SprayEmitter> merge_curtain_spray(const std::vector<SprayEmitter> &p_found, const std::vector<SprayEmitter> &p_falls,
		const std::vector<Curtain> &p_curtains, float p_spacing, int p_max = 64) {
	std::vector<SprayEmitter> out = p_falls;
	const float r = std::max(0.5f, p_spacing), r2 = r * r;
	for (const SprayEmitter &e : p_found) {
		bool near = false;
		for (const SprayEmitter &f : p_falls) near = near || ((e.x - f.x) * (e.x - f.x) + (e.z - f.z) * (e.z - f.z) < r2);
		for (size_t k = 0; k < p_curtains.size() && !near; k++) {
			const Curtain &C = p_curtains[k];
			const float dx = e.x - C.cx, dz = e.z - C.cz;
			const float along = dx * C.ux + dz * C.uz, across = -dx * C.uz + dz * C.ux;
			near = along > -r && along < C.throw_used + r && std::fabs(across) < 0.5f * C.width + r && e.y < C.lip_y + 0.5f;
		}
		if (!near) out.push_back(e);
	}
	std::stable_sort(out.begin(), out.end(), [](const SprayEmitter &a, const SprayEmitter &b) { return a.weight > b.weight; });
	if ((int)out.size() > p_max) out.resize(p_max);
	return out;
}

} // namespace sc
