// Waterfalls at a river's Waterfall points (TerrainPath: a curve point whose step mode is Waterfall). Engine-free,
// unit-tested in tests/core_test.cpp.
//
// The simulated water is a height field: one surface per place, lying on the bed, so down a cliff it can only be a film on
// the rock. At each Waterfall point the water leaves the lip and flies free instead, as a mesh of its own
// (build_curtain_mesh, for river_fall.gdshader), until it meets the simulated water below. The water mesh stays whole
// under it: not all of a real fall's water overshoots, some runs down the face. It is built from the point's settings and the finished simulation (the water's level, depth and
// speed over the lip, its surface below) on the terrain as the user shaped it: nothing is carved, simulated or saved, and
// changing how a fall looks needs no new simulation.
//   - the water leaves the lip at the speed that lands it Throw metres out (x = v0 t, y = -g t^2 / 2), or, automatic, at
//     the water's speed there and at least the critical speed sqrt(g h): flow over a free overfall passes through critical
//     depth just upstream of the brink (Rouse 1936; Chanson, "The Hydraulics of Open Channel Flow", 2004, ch. 3);
//   - it ends where its path meets the water's surface below: a pool, or the film running on down a slope;
//   - the sheet thickens and widens by a few per cent of the distance fallen (turbulent jets: Ervine & Falvey 1987,
//     "Behaviour of turbulent water jets in the atmosphere and in plunge pools"); three layers (core, shell, loose strands)
//     give it depth;
//   - it is torn into strands after its break-up length L_b = 6 q^0.32 (m, q in m2/s: Horeni 1956, as used by Castillo et
//     al. 2015, "Characterisation of rectangular free-falling jets"), divided by the fall's Break-up;
//   - where it lands: a patch of churned white water on the pool, and spray (curtain_spray).
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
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

// A Fall point's waterfall, as set on it.
struct FallSpec {
	int id = 0; // the curve point
	float x = 0.f, z = 0.f; // the lip's middle (world)
	float ux = 0.f, uz = 1.f; // downstream there (unit, horizontal)
	float width = -1.f; // m across; < 0: the water's own width over the lip
	float throw_dist = -1.f; // m out from the lip where it lands; < 0: from the water's speed over the lip
	float break_up = 1.f; // x how soon it tears into strands
	float mist = 1.f; // x the spray where it lands (0: none)
	float thickness = 1.f; // x how thick: the underside leaves from the bed at (1 - 0.35 thickness) x the speed (0: a thin sheet)
	// how many sheets of each kind (0 .. CURTAIN_MAX_SHEETS): the core's spread through the jet's thickness (between its
	// underside and top), the shell's and the strands' further and further out from its top
	int core_sheets = 1, shell_sheets = 1, strand_sheets = 1;
	float river_width = 5.f; // m: the river's width there (the most the automatic width looks across)
};

struct CurtainParams {
	float spread = 0.035f; // the sheet thickens and widens by this per metre fallen
	float row_length = 0.25f; // m of path between the mesh's rows (at most max_rows)
	int max_rows = 64;
	float col_spacing = 0.25f; // m between the sheet's columns across
	float brink = 0.35f; // m above the lip where the sheet starts (it covers the river's cut edge)
	float min_drop = 0.3f; // m: less (not simulated with the fall yet) makes no waterfall
};

// A point of the path the water takes from the lip: where, and s since it left the lip (negative on the brink above it).
struct CurtainPt {
	float x = 0.f, y = 0.f, z = 0.f, t = 0.f;
};

struct CurtainColumn {
	float x = 0.f, y = 0.f, z = 0.f; // where the water leaves the lip
	float ux = 0.f, uz = 1.f; // the way it leaves (unit, horizontal)
	float v0 = 0.f; // m/s, horizontal
	float depth = 0.f; // m, at the lip
	float drop = 0.f; // m, down to where it meets the water (curtain_path: the most it may fall)
	std::vector<CurtainPt> path; // from the brink to the water below (curtain_path)
	std::vector<CurtainPt> inner; // its underside: from the bed at the lip, slower; empty with Thickness 0
};
struct Curtain {
	int id = 0; // the Waterfall point
	std::vector<CurtainColumn> cols; // across the lip, col_spacing apart
	float cx = 0.f, cz = 0.f, ux = 0.f, uz = 1.f; // the lip's middle, downstream
	float lip_y = 0.f, pool_y = 0.f; // the water's level above, and the lowest where the sheet meets it below
	float drop = 0.f; // m, the tallest column
	float width = 0.f; // m across
	float q = 0.f; // m2/s, unit discharge at the lip (mean)
	float throw_used = 0.f; // m: where it lands, out from the lip (mean, from the paths)
	float break_up = 1.f, mist = 1.f, thickness = 1.f;
	int core_sheets = 1, shell_sheets = 1, strand_sheets = 1;
};
constexpr int CURTAIN_MAX_SHEETS = 8; // of each kind (the mesh's uv.y keeps the copy in 0.02 steps over its layer)
// The underside's speed over the top's for a Thickness.
inline float curtain_inner_speed(float p_thickness) { return std::max(0.f, 1.f - 0.35f * std::max(0.f, p_thickness)); }

inline float curtain_breakup_length(float p_q) { return 6.f * std::pow(std::max(1e-4f, p_q), 0.32f); } // Horeni 1956
inline float curtain_time(float p_drop) { return std::sqrt(2.f * std::max(0.f, p_drop) / 9.81f); } // s to fall p_drop
// The landing point's distance out from the lip (m) for water leaving it at p_v0 and falling free.
inline float curtain_throw(float p_v0, float p_drop) { return p_v0 * curtain_time(p_drop); }

// The path from the lip: free fall (x = v0 t, y = -g t^2 / 2) until it meets the water's surface below (G), at most
// c.drop down. Without G: c.drop down. Steps of 0.01 s, at most 10 s.
// p_end_y (the underside): down to that level instead, through the water on the way (the film on the face), riding
// just off the rock where it meets it, so the jet's back reaches down the face to where its top lands.
inline std::vector<CurtainPt> curtain_path(const CurtainColumn &c, const WaterGrid *G, const CurtainParams &p = CurtainParams(), float p_end_y = NAN) {
	(void)p;
	const bool to_end = std::isfinite(p_end_y);
	std::vector<CurtainPt> out;
	float x = c.x, y = c.y, z = c.z, vx = c.ux * c.v0, vy = 0.f, vz = c.uz * c.v0, t = 0.f;
	const float floor_y = c.y - c.drop, dt = 0.01f, g = 9.81f;
	out.push_back({ x, y, z, 0.f });
	for (int s = 0; s < 1000; s++) {
		const float px = x, py = y, pz = z;
		vy -= g * dt;
		x += vx * dt;
		y += vy * dt;
		z += vz * dt;
		t += dt;
		// the water below, not the lip's own, which it leaves level (the lip sits up to a cell before the edge)
		float sy = G && t > 0.05f && !to_end ? G->surface(x, z) : NAN;
		if (t < 0.25f && sy > c.y - 0.1f) sy = NAN;
		const float stop = to_end ? std::max(p_end_y, floor_y) : std::isfinite(sy) ? std::max(sy, floor_y) : floor_y;
		if (to_end && G && y > stop) { // on the rock: just off it (the face's own water), and on down it
			const float b = G->bed(x, z);
			if (std::isfinite(b) && y < b + 0.06f) y = b + 0.06f, vy = std::max(vy, -2.f);
		}
		if (y <= stop) {
			const float psy = G ? G->surface(px, pz) : NAN, pstop = std::isfinite(psy) ? std::max(psy, floor_y) : floor_y;
			const float a = py - pstop, b = stop - y; // above it then, below it now
			const float f = a > 0.f ? a / std::max(1e-6f, a + b) : 0.f;
			out.push_back({ px + (x - px) * f, py + (y - py) * f, pz + (z - pz) * f, t - dt + dt * f });
			return out;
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
// The path at time p_t (clamped to its ends).
inline CurtainPt curtain_at(const std::vector<CurtainPt> &p, float p_t) {
	if (p.empty()) return CurtainPt();
	if (p_t <= p.front().t) return p.front();
	if (p_t >= p.back().t) return p.back();
	size_t k = 1;
	{ // the points are 0.01 s apart after the first
		const float guess = (p_t - p[1].t) / 0.01f + 1.f;
		k = std::min(p.size() - 1, (size_t)std::max(1.f, std::ceil(guess)));
	}
	while (k + 1 < p.size() && p[k].t < p_t) k++;
	while (k > 1 && p[k - 1].t > p_t) k--;
	const CurtainPt &a = p[k - 1], &b = p[k];
	const float f = b.t > a.t ? (p_t - a.t) / (b.t - a.t) : 0.f;
	return { a.x + (b.x - a.x) * f, a.y + (b.y - a.y) * f, a.z + (b.z - a.z) * f, p_t };
}

// The waterfall at a Waterfall point, from the simulated water: false where there is no water over the lip, or it meets
// the water below less than min_drop down (the point not at a drop).
inline bool make_fall_curtain(const FallSpec &f, const WaterGrid &G, Curtain &C, const CurtainParams &p = CurtainParams()) {
	C = Curtain();
	const float ul = std::sqrt(f.ux * f.ux + f.uz * f.uz);
	if (ul < 1e-4f || G.nx < 2) return false;
	const float ux = f.ux / ul, uz = f.uz / ul, ax = -uz, az = ux;
	const float cs = G.cell;
	// the lip: where the water drops, within 3 m of the point along the river (a point set a little above a cliff's edge
	// still falls at the edge)
	float lx = f.x, lz = f.z;
	{
		auto surf = [&](float d) {
			const int j = G.at(f.x + ux * d, f.z + uz * d);
			return j >= 0 ? G.surf[j] : NAN;
		};
		float best = NAN, best_d = 0.f;
		for (float d = -3.f; d <= 3.f; d += 0.5f * cs) {
			const float a = surf(d), b = surf(d + cs);
			if (!std::isfinite(a) || !std::isfinite(b)) continue;
			if (a - b >= 0.3f && (!std::isfinite(best) || std::fabs(d) < std::fabs(best_d))) best = a - b, best_d = d;
		}
		if (std::isfinite(best)) lx += ux * best_d, lz += uz * best_d;
	}
	// the water just above the lip, across the river
	const float bx = lx - ux * 0.5f, bz = lz - uz * 0.5f;
	auto wet_at = [&](float s) { return G.at(bx + ax * s, bz + az * s); };
	const float look = 0.75f * std::max(1.f, f.river_width) + 2.f;
	float c0 = NAN;
	for (float r = 0.f; r <= look && !std::isfinite(c0); r += 0.5f * cs) {
		if (wet_at(r) >= 0) c0 = r;
		else if (wet_at(-r) >= 0) c0 = -r;
	}
	if (!std::isfinite(c0)) return false;
	float left = c0, right = c0;
	while (left - 0.5f * cs > -look && wet_at(left - 0.5f * cs) >= 0) left -= 0.5f * cs;
	while (right + 0.5f * cs < look && wet_at(right + 0.5f * cs) >= 0) right += 0.5f * cs;
	const float mid = 0.5f * (left + right);
	const float width = f.width > 0.f ? f.width : std::max(cs, right - left);
	const int ncol = std::max(2, (int)std::lround(width / p.col_spacing) + 1);
	// the most it can fall: to the river's lowest water (where nothing is below it, it doesn't fall for ever)
	float lowest = 1e30f;
	for (size_t i = 0; i < G.surf.size(); i++)
		if (G.wet((int)i)) lowest = std::min(lowest, G.surf[i]);
	C.id = f.id;
	C.ux = ux, C.uz = uz;
	C.cx = lx + ax * mid, C.cz = lz + az * mid;
	C.break_up = std::max(0.f, f.break_up), C.mist = std::max(0.f, f.mist), C.thickness = std::max(0.f, f.thickness);
	C.core_sheets = std::clamp(f.core_sheets, 0, CURTAIN_MAX_SHEETS);
	C.shell_sheets = std::clamp(f.shell_sheets, 0, CURTAIN_MAX_SHEETS);
	C.strand_sheets = std::clamp(f.strand_sheets, 0, CURTAIN_MAX_SHEETS);
	const int jc = G.at(C.cx - ux * 0.5f, C.cz - uz * 0.5f);
	for (int k = 0; k < ncol; k++) {
		const float s = mid - 0.5f * width + width * (float)k / (ncol - 1);
		int j = wet_at(s);
		for (float r = 0.5f * cs; j < 0 && r <= 1.f; r += 0.5f * cs) j = wet_at(s + (s > mid ? -r : r)); // a set width wider than the water
		if (j < 0) j = jc;
		if (j < 0) continue;
		CurtainColumn c;
		c.x = lx + ax * s;
		c.z = lz + az * s;
		c.y = G.surf[j];
		c.ux = ux, c.uz = uz;
		c.depth = G.depth[j];
		c.v0 = std::max(G.speed[j], std::sqrt(9.81f * c.depth)); // at least critical at the brink
		C.cols.push_back(c);
	}
	if (C.cols.size() < 2 || !(lowest < 1e29f)) return false;
	double ly = 0.0;
	for (const CurtainColumn &c : C.cols) ly += c.y;
	C.lip_y = (float)(ly / C.cols.size());
	C.pool_y = 1e30f;
	double q = 0.0, land = 0.0, fall = 0.0;
	for (CurtainColumn &c : C.cols) {
		const float most = std::max(0.f, c.y - lowest);
		c.drop = most;
		c.path = curtain_path(c, &G, p);
		if (f.throw_dist >= 0.f) // lands Throw out: the speed for that (where it lands depends on the speed: a few rounds)
			for (int it = 0; it < 4; it++) {
				c.drop = std::max(0.05f, c.y - c.path.back().y);
				c.v0 = std::max(0.02f, f.throw_dist) / std::max(0.05f, curtain_time(c.drop));
				c.drop = most;
				c.path = curtain_path(c, &G, p);
			}
		c.drop = std::max(0.f, c.y - c.path.back().y); // where it meets the water
		C.drop = std::max(C.drop, c.drop);
		C.pool_y = std::min(C.pool_y, c.path.back().y);
		fall += c.drop;
		q += c.v0 * c.depth;
		// the brink: the sheet starts a little above the lip, over the river's own surface, so it blends into it
		const CurtainPt brink{ c.x - ux * p.brink, c.y, c.z - uz * p.brink, -p.brink / std::max(0.3f, c.v0) };
		if (C.thickness > 0.f) {
			// the underside (the lower nappe): leaves from the bed at the lip, slower than the top (the water near the bed is
			// slowed by it), so it falls closer to the rock and the jet has a thickness from the lip on
			CurtainColumn b = c;
			b.y = c.y - c.depth;
			b.v0 = c.v0 * curtain_inner_speed(C.thickness);
			b.drop = std::max(0.f, b.y - lowest);
			c.inner = curtain_path(b, &G, p, c.path.back().y); // down to where the top lands
			c.inner.insert(c.inner.begin(), brink); // both start at the brink: the sheets open out of the river's surface
		}
		c.path.insert(c.path.begin(), brink);
		land += (c.path.back().x - c.x) * ux + (c.path.back().z - c.z) * uz;
	}
	if (fall / C.cols.size() < p.min_drop) return false; // meets the water straight away: not at a drop
	C.q = (float)(q / C.cols.size());
	C.width = width;
	C.throw_used = (float)(land / C.cols.size());
	return true;
}

// The curtains as one mesh: per curtain three layers (0 the sheet's core, 1 its shell a little out from it, 2 loose strands
// further out) with rows along each column's path at equal steps of time, and (layer 3) a patch of churned water on the
// pool where it lands. Per vertex for river_fall.gdshader:
//   uv (metres across the lip, layer), uv2 (sheets: speed at the lip m/s, depth at the lip m; patch: half the fall's width m, 0),
//   custom0 sheets: (t: s since leaving the lip, d: m fallen, D: m down to where this sheet ends, L_b / break-up: m);
//           patch:  (m downstream of where it lands, m beyond the sheet's ends, the fall's height, the patch's radius m),
//   color alpha: 0 at the sheet's ragged ends (the patch's rim), 1 inside; tangent: across the lip.
struct CurtainMesh {
	std::vector<float> vert, normal, tangent, uv, uv2, custom0, color; // 3, 3, 4, 2, 2, 4, 4 floats per vertex
	std::vector<int> index;
	int vertex_count() const { return (int)(vert.size() / 3); }
};

// r_foam: where the churned patches where they land go (their own surface, with their own material); null: into the
// returned mesh, after each fall's sheets.
inline CurtainMesh build_curtain_mesh(const std::vector<Curtain> &p_curtains, const WaterGrid *G, const CurtainParams &p = CurtainParams(),
		CurtainMesh *r_foam = nullptr) {
	CurtainMesh M;
	CurtainMesh *T = &M; // the mesh push() adds to
	struct V3 {
		float x = 0.f, y = 0.f, z = 0.f;
	};
	auto sub = [](V3 a, V3 b) { return V3{ a.x - b.x, a.y - b.y, a.z - b.z }; };
	auto norm = [](V3 a) {
		const float l = std::sqrt(a.x * a.x + a.y * a.y + a.z * a.z);
		return l > 1e-6f ? V3{ a.x / l, a.y / l, a.z / l } : V3{ 0.f, 1.f, 0.f };
	};
	auto push = [&](V3 v, V3 n, V3 tg, float u, float layer, float v0, float h, float c0, float c1, float c2, float c3, float alpha) {
		T->vert.insert(T->vert.end(), { v.x, v.y, v.z });
		T->normal.insert(T->normal.end(), { n.x, n.y, n.z });
		T->tangent.insert(T->tangent.end(), { tg.x, tg.y, tg.z, 1.f });
		T->uv.insert(T->uv.end(), { u, layer });
		T->uv2.insert(T->uv2.end(), { v0, h });
		T->custom0.insert(T->custom0.end(), { c0, c1, c2, c3 });
		T->color.insert(T->color.end(), { 1.f, 1.f, 1.f, alpha });
	};
	for (const Curtain &C : p_curtains) {
		const int nc = (int)C.cols.size();
		if (nc < 2) continue;
		const float lb = curtain_breakup_length(C.q) / std::max(0.05f, C.break_up);
		const float ax = -C.uz, az = C.ux;
		const float cs = C.width / (nc - 1);
		// the columns plus a ragged end on each side, half a column out (transparent)
		std::vector<CurtainColumn> cols;
		{
			CurtainColumn e0 = C.cols.front(), e1 = C.cols.back();
			const float sx = (e1.x - e0.x) * ax + (e1.z - e0.z) * az >= 0.f ? 1.f : -1.f;
			auto shift = [&](CurtainColumn &c, float d) {
				c.x += ax * d, c.z += az * d;
				for (CurtainPt &q : c.path) q.x += ax * d, q.z += az * d;
				for (CurtainPt &q : c.inner) q.x += ax * d, q.z += az * d;
			};
			shift(e0, -sx * 0.5f * cs);
			shift(e1, sx * 0.5f * cs);
			cols.push_back(e0);
			cols.insert(cols.end(), C.cols.begin(), C.cols.end());
			cols.push_back(e1);
		}
		const int ncol = (int)cols.size();
		float longest = 0.f;
		for (CurtainColumn &c : cols) {
			if (c.path.size() < 2) c.path = curtain_path(c, nullptr, p);
			longest = std::max(longest, curtain_path_length(c.path));
		}
		const int rows = std::min(p.max_rows, std::max(4, (int)std::ceil(longest / p.row_length)));
		// the top (U) and the underside (I, when it has a thickness), each at equal steps of its own time; the core's sheets lie
		// between the two
		const bool vol = C.thickness > 0.f;
		std::vector<V3> PU((size_t)ncol * (rows + 1)), PI, PM;
		std::vector<float> TU((size_t)ncol * (rows + 1)), TI, TM;
		auto sample = [&](const std::vector<CurtainPt> &path, int k, std::vector<V3> &P, std::vector<float> &T) {
			const float t0 = path.front().t, t1 = path.back().t;
			for (int r = 0; r <= rows; r++) {
				const float t = t0 + (t1 - t0) * (float)r / rows;
				const CurtainPt q = curtain_at(path, t);
				P[k * (rows + 1) + r] = { q.x, q.y, q.z };
				T[k * (rows + 1) + r] = t;
			}
		};
		if (vol) PI.resize(PU.size()), TI.resize(TU.size()), PM.resize(PU.size()), TM.resize(TU.size());
		for (int k = 0; k < ncol; k++) {
			sample(cols[k].path, k, PU, TU);
			if (vol) sample(cols[k].inner.size() >= 2 ? cols[k].inner : cols[k].path, k, PI, TI);
		}
		std::vector<float> s_along(ncol, 0.f);
		for (int k = 1; k < ncol; k++) s_along[k] = s_along[k - 1] + std::hypot(cols[k].x - cols[k - 1].x, cols[k].z - cols[k - 1].z);
		const float smid = 0.5f * s_along[ncol - 1];
		// sheets: 4 its underside, 0 the core (through the jet), 1 its shell and 2 loose strands (off its top), each kind as
		// many times as set. Drawn in this order (one transparent mesh: by index): back to front as seen from downstream,
		// its usual view; within a kind from the rock outward
		static const int SHEETS[4] = { 4, 0, 1, 2 };
		for (int sheet = vol ? 0 : 1; sheet < 4; sheet++) {
			const int layer = SHEETS[sheet];
			const int copies = layer == 4 ? 1 : layer == 0 ? C.core_sheets : layer == 1 ? C.shell_sheets : C.strand_sheets;
			for (int copy = 0; copy < copies; copy++) {
				// the core's sheets at even fractions of the way from the underside to the top (one: half way, as before)
				const float f = (copy + 1.f) / (copies + 1.f);
				if (layer == 0 && vol)
					for (size_t i = 0; i < PU.size(); i++) {
						// (as (1 - f) a + f b: one sheet, f = 0.5, gives exactly the half way point it always had)
						PM[i] = { (1.f - f) * PI[i].x + f * PU[i].x, (1.f - f) * PI[i].y + f * PU[i].y, (1.f - f) * PI[i].z + f * PU[i].z };
						TM[i] = (1.f - f) * TI[i] + f * TU[i];
					}
				const std::vector<V3> &P = layer == 4 ? PI : (layer == 0 && vol) ? PM : PU;
				const std::vector<float> &T = layer == 4 ? TI : (layer == 0 && vol) ? TM : TU;
				// each further copy of the shell and the strands a little further out and wider than the one before; the
				// core's without a thickness (Thickness 0), spread about its top and further apart as they fall
				const float out_h = layer == 1 ? 0.5f + 0.4f * copy : layer == 2 ? 1.1f + 0.5f * copy : layer == 0 && !vol ? -0.35f * (copy - 0.5f * (copies - 1)) : 0.f;
				const float out_s = layer == 1 ? 1.f + 0.6f * copy : layer == 2 ? 2.4f + 0.9f * copy : layer == 4 ? -1.f
						: layer == 0 && !vol ? -1.2f * (copy - 0.5f * (copies - 1)) : 0.f;
				const float wide_k = layer == 1 ? 1.4f + 0.2f * copy : layer == 2 ? 1.9f + 0.3f * copy : layer == 4 ? 1.2f : 1.f;
				const float out_c = layer == 2 ? 0.04f + 0.03f * copy : 0.f;
				const float tag = (float)layer + 0.02f * (float)copy; // uv.y: the layer, and which copy (its own patterns)
				const int base = M.vertex_count();
				for (int k = 0; k < ncol; k++) {
					const CurtainColumn &c = cols[k];
					const float frac = smid > 1e-4f ? (s_along[k] - smid) / smid : 0.f; // -1 .. 1: it fans out from its middle
					// where this sheet ends (m below the lip): the underside meets the water sooner, so each fades at its own end
					const float end = std::max(0.f, c.y - P[k * (rows + 1) + rows].y);
					for (int r = 0; r <= rows; r++) {
						const V3 &q = P[k * (rows + 1) + r];
						const V3 down = norm(sub(P[k * (rows + 1) + std::min(rows, r + 1)], P[k * (rows + 1) + std::max(0, r - 1)]));
						const V3 across = norm(sub(P[std::min(ncol - 1, k + 1) * (rows + 1) + r], P[std::max(0, k - 1) * (rows + 1) + r]));
						// the sheet's normal: across x down, facing out (away from the rock: the way it leaves, and up)
						V3 n = norm({ down.y * across.z - down.z * across.y, down.z * across.x - down.x * across.z, down.x * across.y - down.y * across.x });
						if (n.x * c.ux + n.y + n.z * c.uz < 0.f) n = { -n.x, -n.y, -n.z };
						const float d = std::max(0.f, c.y - q.y);
						// out from its path (the underside: in, toward the rock: the jet spreads both ways). All of them leave
						// the lip together, out of the river's own surface, and part over the first 0.6 m they fall: sheets
						// that started apart floated over the water at the brink, out of nowhere
						const float part = std::clamp(d / 0.6f, 0.f, 1.f), ramp = part * part * (3.f - 2.f * part);
						const float out = (out_h * c.depth + out_c) * ramp + out_s * p.spread * d;
						const float wide = p.spread * d * frac * wide_k;
						V3 v{ q.x + n.x * out + across.x * wide, q.y + n.y * out, q.z + n.z * out + across.z * wide };
						if (G) { // spread sideways over a sloping face: still on the rock, not in it
							const float b = G->bed(v.x, v.z);
							if (std::isfinite(b)) v.y = std::max(v.y, std::min(q.y + 0.5f, b + 0.02f));
						}
						push(v, n, across, s_along[k], tag, c.v0, c.depth, T[k * (rows + 1) + r], d, end, lb, (k == 0 || k == ncol - 1) ? 0.f : 1.f);
					}
				}
				for (int k = 0; k + 1 < ncol; k++)
					for (int r = 0; r < rows; r++) {
						const int a = base + k * (rows + 1) + r, b = a + 1, c = a + rows + 1, d = c + 1;
						M.index.insert(M.index.end(), { a, c, b, b, c, d });
					}
			}
		}
		// layer 3: the churned water where it lands, on the pool's surface
		{
			T = r_foam ? r_foam : &M;
			// grows with the drop and Mist, but a big Mist mostly adds spray: past x2.5 the churn stops spreading
			const float rad = (1.f + 0.12f * C.drop) * std::clamp(std::sqrt(std::max(0.f, C.mist)), 0.3f, 1.6f);
			const float land = C.throw_used;
			// all around where it lands: back toward the face (the water behind the sheet churns too, up to the rock),
			// out past its ends and downstream, where the foam drifts. ~0.35 m cells both ways so the soft edge below
			// follows the water smoothly instead of in triangles
			const float back = std::min(1.5f * rad, std::max(0.f, land - 0.05f)), front = 2.f * rad, side = 1.5f * rad;
			const bool to_face = back < 1.5f * rad; // reaches the face: no fade there (the rock hides the edge)
			const float span_a = back + front, span_b = C.width + 2.f * side;
			const int na = std::clamp((int)std::ceil(span_a / 0.35f), 6, 80);
			const int nb = std::clamp((int)std::ceil(span_b / 0.35f), 4, 80);
			const int base = T->vertex_count();
			const int nv = (na + 1) * (nb + 1);
			std::vector<V3> pos(nv);
			std::vector<float> wr(nv), sv(nv), bv(nv), av(nv), hk(nv, 1.f);
			for (int b = 0; b <= nb; b++) {
				const float s = -0.5f * C.width - side + span_b * (float)b / nb;
				for (int a = 0; a <= na; a++) {
					const int i = b * (na + 1) + a;
					const float al = land - back + span_a * (float)a / na;
					const float along = std::max(0.05f, al); // never behind the face
					V3 v{ C.cx + C.ux * along + ax * s, C.pool_y + 0.06f, C.cz + C.uz * along + az * s };
					float w = ((a == 0 && !to_face) || a == na || b == 0 || b == nb) ? 0.f : 1.f;
					if (G) {
						// on the highest water close by plus a little, so the river's churned surface never pokes through it;
						// only where that water is about the pool's level: gone where it has dropped away below the pool,
						// and where it is still the film running down the face above it (it lies over the foam there: the
						// line where the two crossed was a hard edge)
						float sy = -INFINITY, lo = INFINITY;
						int wet = 0;
						static const float OFF[5][2] = { { 0.f, 0.f }, { 0.2f, 0.f }, { -0.2f, 0.f }, { 0.f, 0.2f }, { 0.f, -0.2f } };
						for (const auto &o : OFF) {
							const float y = G->surface(v.x + o[0], v.z + o[1]);
							if (std::isfinite(y)) { sy = std::max(sy, y), lo = std::min(lo, y); wet++; }
						}
						if (wet < 5) w = 0.f;
						else {
							// (flat-ish on the pool: climbing the face's film it folded into tents, whose hidden far
							// sides showed through the see-through foam as doubled patches with straight edges)
							v.y = std::min(sy, C.pool_y + 0.5f) + 0.06f;
							const float k_lo = std::clamp((lo - (C.pool_y - 0.6f)) / 0.4f, 0.f, 1.f);
							const float k_hi = std::clamp((C.pool_y + 0.55f - sy) / 0.3f, 0.f, 1.f); // (> 0.5: under 0.4 m above it)
							w *= std::min(k_lo, k_hi) > 0.5f ? 1.f : 0.f;
							// and thinner the higher the water rises toward the film, so where it ends follows the
							// water's own shape (the distance fade alone left a steep strip one grid row wide there)
							const float kh = std::clamp((C.pool_y + 0.4f - sy) / 0.3f, 0.f, 1.f);
							hk[i] = kh * kh * (3.f - 2.f * kh);
						}
					}
					pos[i] = v, wr[i] = w, sv[i] = s, bv[i] = std::max(0.f, std::fabs(s) - 0.5f * C.width), av[i] = along - land;
				}
			}
			// a smooth sheet over the churn, not every small bump of the simulated water: on its far sides the foam was
			// seen from below (dropped, or doubled) in straight-edged pieces. Three passes of a 3 x 3 average of the
			// heights, never lower than where it was (just over the water)
			{
				std::vector<float> y0(nv), y1(nv);
				for (int i = 0; i < nv; i++) y0[i] = pos[i].y;
				const std::vector<float> floor_y = y0;
				for (int pass = 0; pass < 3; pass++) {
					for (int b = 0; b <= nb; b++)
						for (int a = 0; a <= na; a++) {
							float sum = 0.f;
							int cnt = 0;
							for (int db2 = -1; db2 <= 1; db2++)
								for (int da2 = -1; da2 <= 1; da2++) {
									const int bb = b + db2, aa = a + da2;
									if (bb < 0 || bb > nb || aa < 0 || aa > na) continue;
									sum += y0[bb * (na + 1) + aa], cnt++;
								}
							const int i = b * (na + 1) + a;
							y1[i] = std::max(floor_y[i], sum / cnt); // (only up: it fills the dips)
						}
					y0.swap(y1);
				}
				for (int i = 0; i < nv; i++) pos[i].y = y0[i];
			}
			// fade over about a metre from wherever it ends (the rim, dry ground, the face's film, a drop-off) instead of
			// across one cell: the distance to the nearest such vertex, two chamfer passes over the grid
			{
				const float da = span_a / na, db = span_b / nb, dd = std::hypot(da, db);
				std::vector<float> dist(nv);
				for (int i = 0; i < nv; i++) dist[i] = wr[i] > 0.5f ? 1e9f : 0.f;
				auto relax = [&](int i, int b2, int a2, float step) {
					if (a2 < 0 || a2 > na || b2 < 0 || b2 > nb) return;
					dist[i] = std::min(dist[i], dist[b2 * (na + 1) + a2] + step);
				};
				for (int b = 0; b <= nb; b++)
					for (int a = 0; a <= na; a++) {
						const int i = b * (na + 1) + a;
						relax(i, b, a - 1, da), relax(i, b - 1, a, db), relax(i, b - 1, a - 1, dd), relax(i, b - 1, a + 1, dd);
					}
				for (int b = nb; b >= 0; b--)
					for (int a = na; a >= 0; a--) {
						const int i = b * (na + 1) + a;
						relax(i, b, a + 1, da), relax(i, b + 1, a, db), relax(i, b + 1, a + 1, dd), relax(i, b + 1, a - 1, dd);
					}
				const float fade = std::max(1.f, 0.25f * rad);
				for (int i = 0; i < nv; i++) {
					const float k = std::clamp(dist[i] / fade, 0.f, 1.f);
					wr[i] = k * k * (3.f - 2.f * k) * hk[i];
				}
			}
			// smooth normals from the grid (the patch follows the water's slope): a shader can tell where it is seen
			// edge-on without the per-triangle facets screen-space derivatives give
			for (int b = 0; b <= nb; b++)
				for (int a = 0; a <= na; a++) {
					const int i = b * (na + 1) + a;
					const V3 da = sub(pos[b * (na + 1) + std::min(na, a + 1)], pos[b * (na + 1) + std::max(0, a - 1)]);
					const V3 db = sub(pos[std::min(nb, b + 1) * (na + 1) + a], pos[std::max(0, b - 1) * (na + 1) + a]);
					V3 n = norm({ da.y * db.z - da.z * db.y, da.z * db.x - da.x * db.z, da.x * db.y - da.y * db.x });
					if (n.y < 0.f) n = { -n.x, -n.y, -n.z };
					push(pos[i], n, { ax, 0.f, az }, sv[i], 3.f, 0.5f * C.width, 0.f, av[i], bv[i], C.drop, rad, wr[i]); // (uv2.x: half its width)
				}
			for (int b = 0; b < nb; b++)
				for (int a = 0; a < na; a++) {
					const int i0 = base + b * (na + 1) + a, i1 = i0 + 1, i2 = i0 + na + 1, i3 = i2 + 1;
					T->index.insert(T->index.end(), { i0, i1, i2, i1, i3, i2 });
				}
			T = &M;
		}
	}
	return M;
}

// Spray where the curtains land: an emitter about every p_spacing metres along each one's foot (more with more Mist,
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
				CurtainPt end;
				if (c.path.size() >= 2) end = c.path.back();
				else {
					const float T = curtain_time(c.drop);
					end = { c.x + c.ux * c.v0 * T, c.y - c.drop, c.z + c.uz * c.v0 * T, T };
				}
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
