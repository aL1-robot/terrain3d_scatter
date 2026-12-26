// D3: road and river paths. Engine-free, unit-tested in tests/core_test.cpp.
//
// A path is a centre line sampled about every metre: position, target height of the centre, half width of the flat
// part and shoulder width. The field answers "how far is (x, z) from each path, and what height does that path want
// there", with a bucket grid so a long river costs only its nearby segments.
//
// Cross-section, for one path, at lateral distance d from the centre:
//   |d| <= half width        the path itself: target = centre height - depth * bank(|d| / half width)
//   ... + shoulder           blends from the path's edge height back to your terrain (smooth)
//   ... + slope_reach        P5: with bank_slope the shoulder widens where the height difference is large, so the
//                            ground beside the path is never steeper than the bank angle (a cut laid back, an
//                            embankment spread out), up to slope_reach metres further
// Rivers lean in their bends (PathSample::bend): the outer side scours deeper with a steeper bank, the inner side rises
// into a point bar (PathDef::section_at). The centre line keeps its depth.
// Paths are applied in order; where they overlap, the later one wins (road over river = a ford).
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

namespace sc {

inline float lut_sample(const std::vector<float> &p_lut, float p_t); // scatter_core.h
inline float smoothstep(float a, float b, float x);
inline float value_noise(uint64_t seed, float x, float y);
inline void smooth_heights(std::vector<float> &r_y, int p_window); // below

struct PathSample {
	float x = 0.f, z = 0.f;
	float y = 0.f; // target height of the centre line
	float hw = 2.f; // half width of the flat part
	float sh = 2.f; // shoulder width
	float dd = 0.f; // P8: extra depth here (m, a pool > 0, a riffle < 0), added to PathDef::depth
	float ys = NAN; // stepped bed: the centre line's height before stepping (NaN = not stepped, as y)
	float bend = 0.f; // -1..1: how the bed leans in a bend; > 0: the outer bank is on the + side (bend_lean), 0 = symmetric
	// river wetness (PathDef::wetness > 0): the water surface here (NaN = dry), how high above it the banks stay wet (m)
	// and how far beyond the channel's edge (hw) the wet ground reaches (m)
	float wl = NAN, wh = 0.f, wr = 0.f;
};

// The ground beside the path at one sample, for a path whose points have their own (TerrainPath.point_bank_angles_left and
// the ones after it). [0] left, [1] right (PathHit::side -1, +1).
struct PathBanks {
	float sh[2] = { 2.f, 2.f }; // shoulder width (m)
	float slope[2] = { 1.f, 1.f }; // tan(bank angle); a large number = no limit
	float reach[2] = { 0.f, 0.f }; // m beyond the shoulder the laid-back bank may reach (as PathDef::slope_reach)
};

// What one path does to one scatter layer around it (TerrainPath.layer_rules); layers without one follow their own
// ScatterLayer.path_rule. Distances are from the path's edge (the flat part, a river's channel).
enum PathLayerMode {
	PATH_KEEP_AWAY = 0, // nothing within range, then back to full density over falloff (and full size)
	PATH_GROW_NEAR = 1, // full density up to range, thinning out to none over falloff; the layer then grows only near paths
	PATH_ONLY_ON = 2, // only on the path itself; the layer then grows only on paths
	PATH_IGNORE = 3, // this path doesn't affect the layer
};
struct PathLayerRule {
	std::string layer; // the layer's name (resolved for the TerrainScatter node that scatters)
	int mode = PATH_KEEP_AWAY;
	float range = 0.f, falloff = 0.f; // m
	// how far beyond the edge it reaches
	float reach() const { return mode == PATH_KEEP_AWAY || mode == PATH_GROW_NEAR ? std::max(0.f, range) + std::max(0.f, falloff) : 0.f; }
};

struct PathDef {
	std::vector<PathSample> s; // centre line, in order
	bool carve = true; // change the terrain height
	bool river = false; // rivers that overlap merge their channels (the deeper wins); anything else: the later wins
	float depth = 0.f; // m below the centre height at the middle (rivers); 0 = flat (roads)
	std::vector<float> bank; // cross profile: depth fraction from the centre (t = 0) to the edge (t = 1); empty = bowl
	float bank_slope = 0.f; // P5: tan(bank angle); 0 = off (the shoulder blend alone)
	// stepped bed: metres beyond the channel's edge that its steps reach, fading out over them; beyond, the shoulder
	// blends from the unstepped slope (PathSample::ys) instead of carrying every step out as a terrace. < 0 = all of it
	float step_reach = -1.f;
	float slope_reach = 0.f; // P5: metres beyond the shoulder the laid-back bank may reach
	bool own_banks() const { return !banks.empty() && banks.size() == s.size(); }
	std::vector<PathBanks> banks; // one per sample when points have their own (instead of sh, bank_slope and slope_reach); empty = none has
	float flat = 0.f; // m beyond the edge the ground keeps the edge's height, before the shoulder: under a road mesh's edges
	// paint
	int center_tex[4] = { -1, -1, -1, -1 }, n_center = 0;
	int shoulder_tex[4] = { -1, -1, -1, -1 }, n_shoulder = 0;
	// Phase 4: the sides: the sloped ground between the bed and the shoulder (river banks, road cuttings), found by the slope
	int side_tex[4] = { -1, -1, -1, -1 }, n_side = 0;
	float side_strength = 1.f;
	float side_slope = 30.f; // degrees: steeper than about this is a side
	float side_width = 1.f; // m beyond the channel's edge the sides may reach (0: inside the channel only)
	float side_noise = 0.5f; // 0..1: patches and ragged edges
	float side_noise_scale = 2.f; // m: size of the patches
	float side_height = 0.f; // m above the bed's bottom the sides reach up to (where the water usually is); 0 = no limit
	float paint_strength = 1.f;
	float shoulder_strength = 0.7f; // overlay blend of the shoulder textures
	float center_falloff = 1.5f; // m: the centre paint fades over this width around the path's edge
	float edge_noise = 0.3f; // m: the painted edges wobble
	float noise_scale = 4.f; // m: size of the edge wobbles
	float blend_noise = 0.f; // 0..1: the paint's strength varies by up to this much, so the ground shows through in places
	float mix_scale = 2.5f; // m: size of the patches when several textures are listed
	// scatter
	float clearance = 1.f; // m beyond the shoulder where scatter still thins out
	float edge_density = 0.f; // density multiplier at the path's edge (fades to 1 over shoulder + clearance)
	float edge_scale = 0.5f; // scale multiplier at the path's edge
	// river wetness: 0..1 (0 = off). Ground under the water and a band above it get wet (wetness_at)
	float wetness = 0.f;
	float wet_reach = 0.f; // m beyond hw it may reach (the largest PathSample::wr)
	uint64_t seed = 0;
	std::vector<PathLayerRule> layer_rules; // per layer (PathLayerRule)
	bool loop = false; // closed: the last sample is the first
	// 1.1: distance along the centre line at each sample (m) and the widest half width; filled by PathField::build
	std::vector<float> arc;
	float max_hw = 0.f;
	float length() const { return arc.empty() ? 0.f : arc.back(); }
	void update_arc() {
		arc.assign(s.size(), 0.f);
		max_hw = 0.f;
		for (size_t i = 0; i < s.size(); i++) {
			if (i > 0) arc[i] = arc[i - 1] + std::hypot(s[i].x - s[i - 1].x, s[i].z - s[i - 1].z);
			max_hw = std::max(max_hw, s[i].hw);
		}
	}
	// The centre line at distance p_s along it: position, half width and unit direction (of its segment).
	void at_arc(float p_s, float &r_x, float &r_z, float &r_hw, float &r_dx, float &r_dz) const {
		if (s.size() < 2 || arc.size() != s.size()) {
			r_x = s.empty() ? 0.f : s[0].x;
			r_z = s.empty() ? 0.f : s[0].z;
			r_hw = s.empty() ? 0.f : s[0].hw;
			r_dx = 0.f;
			r_dz = 1.f;
			return;
		}
		const int i = std::max(0, std::min((int)s.size() - 2, (int)(std::upper_bound(arc.begin(), arc.end(), p_s) - arc.begin()) - 1));
		const PathSample &a = s[i], &b = s[i + 1];
		const float len = arc[i + 1] - arc[i];
		const float u = len > 1e-6f ? std::min(1.f, std::max(0.f, (p_s - arc[i]) / len)) : 0.f;
		r_x = a.x + (b.x - a.x) * u;
		r_z = a.z + (b.z - a.z) * u;
		r_hw = a.hw + (b.hw - a.hw) * u;
		r_dx = len > 1e-6f ? (b.x - a.x) / len : 0.f;
		r_dz = len > 1e-6f ? (b.z - a.z) / len : 1.f;
	}

	float rules_reach() const {
		float m = 0.f;
		for (const PathLayerRule &r : layer_rules) m = std::max(m, r.reach());
		return m;
	}
	int rule_for(const std::string &p_layer) const {
		for (size_t k = 0; k < layer_rules.size(); k++)
			if (layer_rules[k].layer == p_layer) return (int)k;
		return -1;
	}

	float reach() const {
		float m = 0.f;
		for (const PathSample &p : s) m = std::max(m, p.hw + p.sh);
		if (own_banks()) {
			float b = 0.f; // (the reach beyond the shoulder is added below)
			for (size_t i = 0; i < s.size(); i++)
				for (int k = 0; k < 2; k++) b = std::max(b, s[i].hw + banks[i].sh[k] + banks[i].reach[k]);
			m = std::max(m, b - extra_reach());
		}
		return std::max(m + std::max(0.f, clearance) + std::max(0.f, edge_noise) + 0.5f * std::max(0.f, center_falloff) + extra_reach() + wall_reach + flat,
				wetness > 0.f ? m + wet_reach : 0.f); // (m >= hw: generous)
	}
	float full_reach = 0.f; // reach(), for paths with own_banks (PathField::build)
	// whether sample p_i has anything else than the path's own banks
	bool has_own(int p_i) const {
		const PathBanks &b = banks[p_i];
		for (int k = 0; k < 2; k++)
			if (b.sh[k] != s[p_i].sh || b.slope[k] != bank_slope || b.reach[k] != extra_reach()) return true;
		return false;
	}
	float extra_reach() const { return bank_slope > 0.f ? std::max(0.f, slope_reach) : 0.f; }
	// Laid-back channel walls (0.9.0). Inside the channel the profile climbs from the bed to the edge; on a narrow, deep
	// channel that can be a 2 m wall within half a metre (a flat bed gives its bank 30 % of the half width), which a
	// heightmap draws as a vertical face with its texture stretched down it. With bank_slope the wall is never steeper
	// than the bank angle: the profile past its flat bottom (wall_t0) is stretched outward, so the bed keeps its width
	// and depth and the channel's edge moves out by wall_ext. Gentle enough walls are left exactly as they were.
	// wall_m: the profile's steepest rise per unit of t. wall_reach: the largest wall_ext along the path.
	float wall_t0 = 0.f, wall_m = 0.f, wall_reach = 0.f;
	float wall_ext(float p_hw, float p_depth, float p_slope) const {
		if (p_slope <= 0.f || wall_m <= 0.f || p_hw <= 1e-4f) return 0.f;
		const float k = p_depth * wall_m / (p_hw * p_slope); // how much steeper than allowed
		return k > 1.f ? (k - 1.f) * (1.f - wall_t0) * p_hw : 0.f;
	}
	// the depth a wall at this side of the channel climbs: outer banks of bends scour up to SCOUR deeper
	float wall_depth(float p_dd, float p_side, float p_bend) const {
		const bool outer = p_bend != 0.f && (p_side >= 0.f) == (p_bend > 0.f);
		return std::fabs(depth + p_dd) * (outer ? 1.f + SCOUR * std::min(1.f, std::fabs(p_bend)) : 1.f);
	}
	void update_wall() {
		wall_t0 = wall_m = wall_reach = 0.f;
		if (bank_slope <= 0.f && !own_banks()) return;
		constexpr int K = 128;
		const float b0 = bank_at(0.f);
		bool flat = true;
		float prev = b0;
		for (int k = 1; k <= K; k++) {
			const float t = (float)k / (float)K, b = bank_at(t);
			wall_m = std::max(wall_m, std::fabs(b - prev) * (float)K);
			if (flat && std::fabs(b - b0) <= 0.01f) wall_t0 = t;
			else flat = false;
			prev = b;
		}
		if (wall_t0 >= 1.f) wall_m = 0.f; // no wall at all
		for (size_t i = 0; i < s.size(); i++) {
			const PathSample &p = s[i];
			const float gentlest = own_banks() ? std::min(banks[i].slope[0], banks[i].slope[1]) : bank_slope;
			wall_reach = std::max(wall_reach, wall_ext(p.hw, (std::fabs(depth) + std::fabs(p.dd)) * (1.f + SCOUR * std::min(1.f, std::fabs(p.bend))), gentlest));
		}
	}
	float bank_at(float t) const {
		t = std::min(1.f, std::max(0.f, t));
		return bank.empty() ? 1.f - t * t : lut_sample(bank, t);
	}
	// Depth fraction across the channel at p_t (-1..1, signed: the + side is PathHit::side > 0), leaning p_bend (PathSample):
	// toward the outer bank the bed scours up to SCOUR deeper and its bank gets steeper; toward the inner bank it rises
	// into a point bar, losing up to BAR of its depth at the edge. Both start from nothing at the centre, so the centre
	// line keeps its depth (the water level is taken there) and a straight reach (bend 0) is the plain profile.
	static constexpr float SCOUR = 0.5f, BAR = 0.75f;
	float section_at(float p_t, float p_bend) const {
		const float t = std::min(1.f, std::fabs(p_t));
		const float f = bank_at(t);
		const float b = std::min(1.f, std::max(-1.f, p_bend));
		if (b == 0.f) return f;
		const float a = std::fabs(b);
		if ((p_t >= 0.f) == (b > 0.f)) { // outer side
			const float u = std::min(1.f, t / 0.6f);
			return f * (1.f + SCOUR * a * u * u * (3.f - 2.f * u));
		}
		return f * (1.f - BAR * a * t * t * (3.f - 2.f * t)); // inner side: the point bar
	}
};

// Bends (rivers): per sample of a centre line (p_x, p_z, about a metre apart) with the channel's width p_w, how the bed
// leans (PathSample::bend), times p_strength. A river's bend cuts its outer bank and drops gravel on the inner one; the
// tighter the bend for the river's width, the more: full at a radius of 2.5 widths (a tight meander), a quarter at 10,
// nothing on a straight. The curvature is averaged over about a width (a wiggle of the curve isn't a bend) and the lean
// lags half a width downstream (the deepest scour lies just past the bend's apex).
inline std::vector<float> bend_lean(const std::vector<float> &p_x, const std::vector<float> &p_z, const std::vector<float> &p_w, float p_strength) {
	const int n = (int)p_x.size();
	std::vector<float> out(n, 0.f);
	if (n < 3 || p_strength <= 0.f || (int)p_z.size() != n || (int)p_w.size() != n) return out;
	std::vector<float> k(n, 0.f), seg(n - 1, 0.f);
	float total = 0.f, wsum = 0.f;
	for (int i = 0; i + 1 < n; i++) {
		seg[i] = std::sqrt((p_x[i + 1] - p_x[i]) * (p_x[i + 1] - p_x[i]) + (p_z[i + 1] - p_z[i]) * (p_z[i + 1] - p_z[i]));
		total += seg[i];
	}
	for (float w : p_w) wsum += std::max(0.f, w);
	const float ds = std::max(1e-3f, total / (float)(n - 1)), mean_w = wsum / (float)n;
	for (int i = 1; i + 1 < n; i++) { // signed curvature: > 0 turns toward the + side
		if (seg[i - 1] < 1e-5f || seg[i] < 1e-5f) continue;
		const float ax = (p_x[i] - p_x[i - 1]) / seg[i - 1], az = (p_z[i] - p_z[i - 1]) / seg[i - 1];
		const float bx = (p_x[i + 1] - p_x[i]) / seg[i], bz = (p_z[i + 1] - p_z[i]) / seg[i];
		k[i] = std::atan2(ax * bz - az * bx, ax * bx + az * bz) / (0.5f * (seg[i - 1] + seg[i]));
	}
	k[0] = k[1];
	k[n - 1] = k[n - 2];
	const int half = std::max(1, (int)std::lround(0.5f * mean_w / ds));
	smooth_heights(k, half);
	for (int i = 0; i < n; i++) {
		const float w = std::max(0.f, p_w[i]);
		const float l = -k[std::max(0, i - half)] * w / 0.4f; // turning toward + puts the outer bank on the - side
		out[i] = std::min(1.f, std::max(-1.f, l)) * std::min(1.f, p_strength);
	}
	return out;
}

// A flat-bottomed cross-section (a natural river bed): full depth to 70 % of the half width, then a smooth rise to the
// bank. On a flat bottom even thin water spreads across the whole width; in a bowl it runs down the middle.
inline std::vector<float> flat_bed_profile(int p_samples = 64) {
	std::vector<float> lut(std::max(2, p_samples));
	for (size_t k = 0; k < lut.size(); k++) {
		const float t = (float)k / (float)(lut.size() - 1);
		const float u = std::min(1.f, std::max(0.f, (t - 0.7f) / 0.3f));
		lut[k] = 1.f - u * u * (3.f - 2.f * u);
	}
	return lut;
}

// D3 "follow terrain, smoothed": moving average over p_window samples on each side, so the path does not copy every
// bump. Ends use the samples that exist.
inline void smooth_heights(std::vector<float> &r_y, int p_window) {
	if (p_window <= 0 || r_y.size() < 3) return;
	const int n = (int)r_y.size();
	std::vector<double> pre(n + 1, 0.0);
	for (int i = 0; i < n; i++) pre[i + 1] = pre[i] + r_y[i];
	std::vector<float> out(n);
	for (int i = 0; i < n; i++) {
		const int a = std::max(0, i - p_window), b = std::min(n - 1, i + p_window);
		out[i] = (float)((pre[b + 1] - pre[a]) / (b - a + 1));
	}
	r_y.swap(out);
}

// Something done to the heights along a closed line (the last sample is the first) as if it went on and on: p_do gets
// them, and p_ground with them, with p_pad more samples at both ends.
template <typename F>
inline void on_loop(std::vector<float> &r_y, const std::vector<float> &p_ground, int p_pad, F &&p_do) {
	const int m = (int)r_y.size() - 1; // once round
	if (m < 1) return;
	std::vector<float> y, g;
	for (int i = -p_pad; i <= m + p_pad; i++) {
		const int k = ((i % m) + m) % m;
		y.push_back(r_y[k]);
		g.push_back(p_ground[k]);
	}
	p_do(y, g);
	for (int i = 0; i < m; i++) r_y[i] = y[(size_t)(p_pad + i)];
	r_y[m] = r_y[0];
}

// D3 rivers: water never flows uphill. The centre height never rises along the path (from its first point).
inline void make_downhill(std::vector<float> &r_y) {
	for (size_t i = 1; i < r_y.size(); i++) r_y[i] = std::min(r_y[i], r_y[i - 1]);
}

// P5: the smoothed centre never goes more than p_max_cut below the ground it was taken from, so on steep ground the
// path follows the slope (rapids) instead of cutting a trench into it. p_ground: the unsmoothed ground per sample (NaN =
// unknown, left alone). The clamp is eased in over a few samples so it leaves no kink.
inline void limit_cut(std::vector<float> &r_y, const std::vector<float> &p_ground, float p_max_cut) {
	if (p_max_cut < 0.f || r_y.size() != p_ground.size()) return;
	auto clamp_up = [&]() {
		for (size_t i = 0; i < r_y.size(); i++)
			if (std::isfinite(p_ground[i])) r_y[i] = std::max(r_y[i], p_ground[i] - p_max_cut);
	};
	clamp_up();
	smooth_heights(r_y, 2);
	clamp_up(); // smoothing may pull a sample back under the limit
}

// Stepped river bed (pool and drop). Real rivers are almost flat in their reaches: lowland rivers fall well under 1 %,
// and where the land falls faster a stream doesn't run as one steep ramp. It gathers the drop into steps (step-pool
// streams, about 3-8 %: steps 2-4 channel widths apart) or falls, with calm pools between (Montgomery & Buffington
// 1997; Abrahams et al. 1995: steps grow until H/L is about 1-2 x the slope). A steep ramp is also what shallow-water
// simulation and a water mesh handle worst: a mm-thin, very fast sheet.
// step_bed turns a centre-line profile (the terrain or the curve, already smoothed and made downhill) into that: reaches
// no steeper than reach_slope, the rest of the drop in falls. Built from the mouth upward: each sample is at most
// reach_slope x ds above the next one and at most the profile (the bed is only ever cut, so the banks hold the water);
// where it would sit max_step below the profile, or min_step below it with the last fall at least spacing away, it
// jumps back up to the profile: going downstream, a fall.
// A marked fall (StepMark, a Fall point) is exactly its own height: its lip is on the profile and the profile below it
// is cut that much lower, running at reach_slope until it meets the ground again (on a 10 % slope a 1 m fall cuts
// about 11 m downstream; on gentle ground the same fall needs a much longer cut). Only that stretch changes; the
// automatic falls around it go on as before. Its plunge pool is its own too.
enum StepFlag : uint8_t {
	STEP_AUTO = 0,
	STEP_NONE = 2, // no fall here: the bed follows the profile's slope (a chute or rapid)
};
struct StepBedParams {
	float reach_slope = 0.01f; // rise over run: the steepest a reach runs between falls
	float max_step = 1.5f; // m: the tallest automatic fall
	float min_step = 0.3f; // m: smaller drops stay in the reach until the next fall is spacing away
	float spacing = 15.f; // m: how far apart falls are at the least, unless the drop forces one (about 3 channel widths)
	float pool_depth = 0.5f; // a plunge pool below each automatic fall, this x the fall's height deeper
	float pool_length = 6.f; // m it takes to rise back to the reach
};
struct StepMark {
	int i = 0; // the lip: the bed drops between sample i and i + 1
	float height = -1.f; // m; < 0 = max_step
	float pool_depth = -1.f; // m of extra depth below it; < 0 = pool_depth x the height
	float pool_length = -1.f; // m; < 0 = pool_length
};
struct StepFall {
	int i = 0; // the lip: the bed drops between sample i and i + 1
	float height = 0.f;
	float pool = 0.f, pool_length = 0.f; // its plunge pool: m deeper, m long
	bool marked = false; // a Fall point's
};
// r_y: the profile in, the stepped bed out (samples p_ds metres apart, spring first). p_flags: per sample (StepFlag),
// may be empty. p_marks: the marked falls. r_pool: per sample, the plunge pools' extra depth (>= 0), may be null.
// Returns the falls, spring first.
inline std::vector<StepFall> step_bed(std::vector<float> &r_y, float p_ds, const StepBedParams &p, const std::vector<uint8_t> &p_flags,
		const std::vector<StepMark> &p_marks, std::vector<float> *r_pool) {
	std::vector<StepFall> falls;
	const int n = (int)r_y.size();
	if (r_pool) r_pool->assign(std::max(0, n), 0.f);
	if (n < 2) return falls;
	const float ds = std::max(1e-3f, p_ds);
	const float s = std::max(0.f, p.reach_slope);
	std::vector<float> ref = r_y;
	auto flag = [&](int i) { return i < (int)p_flags.size() ? p_flags[i] : (uint8_t)STEP_AUTO; };
	// marked falls, spring first: the profile below each is cut to its height, so the bed below runs on that
	std::vector<StepMark> marks;
	for (const StepMark &m : p_marks)
		if (m.i >= 0 && m.i < n - 1) marks.push_back(m);
	std::sort(marks.begin(), marks.end(), [](const StepMark &a, const StepMark &b) { return a.i < b.i; });
	std::vector<int> mark_at(n, -1);
	std::vector<uint8_t> tail(n, 0); // the last sample a mark cut: the bed catches up with the cut profile there
	for (int k = 0; k < (int)marks.size(); k++) {
		const int i = marks[k].i;
		if (mark_at[i] >= 0 || !std::isfinite(ref[i])) continue;
		mark_at[i] = k;
		const float h = std::max(0.f, marks[k].height >= 0.f ? marks[k].height : p.max_step);
		int low = -1;
		for (int j = i + 1; j < n; j++) {
			if (!std::isfinite(ref[j])) continue;
			const float c = ref[i] - h - s * (float)(j - i - 1) * ds;
			if (c >= ref[j]) break;
			ref[j] = c;
			low = j;
		}
		if (low >= 0) tail[low] = 1;
	}
	int last = n - 1; // the last fall below (the mouth counts as one for the spacing)
	float chute = -1.f; // inside a No fall stretch: how far below the profile the bed is held
	for (int i = n - 2; i >= 0; i--) {
		if (!std::isfinite(ref[i])) {
			r_y[i] = r_y[i + 1];
			continue;
		}
		float b = std::min(ref[i], r_y[i + 1] + s * ds);
		const int mk = mark_at[i];
		if (mk < 0 && flag(i) == STEP_NONE) {
			if (chute < 0.f) chute = std::isfinite(ref[i + 1]) ? std::max(0.f, ref[i + 1] - r_y[i + 1]) : 0.f;
			r_y[i] = std::max(b, ref[i] - chute); // the bed keeps its depth under the profile: it runs as steep as the ground
			continue;
		}
		chute = -1.f;
		const float deficit = ref[i] - b;
		bool fall;
		if (mk >= 0) fall = deficit > 0.02f;
		else if (tail[i]) fall = deficit > 0.02f; // the end of a marked fall's cut: the bed steps back up to it, so the marked fall is exactly its height
		else fall = deficit >= std::max(0.01f, p.max_step) || (deficit >= p.min_step && (float)(last - i) * ds >= p.spacing);
		if (fall) {
			b = ref[i];
			StepFall f;
			f.i = i;
			f.height = b - r_y[i + 1];
			if (mk >= 0) {
				const StepMark &m = marks[mk];
				f.pool = m.pool_depth >= 0.f ? m.pool_depth : p.pool_depth * f.height;
				f.pool_length = m.pool_length >= 0.f ? m.pool_length : p.pool_length;
				f.marked = true;
			} else {
				f.pool = p.pool_depth * f.height;
				f.pool_length = p.pool_length;
			}
			falls.push_back(f);
			last = i;
		}
		r_y[i] = b;
	}
	std::reverse(falls.begin(), falls.end());
	if (r_pool) {
		for (const StepFall &fl : falls) {
			if (fl.pool <= 0.f || fl.pool_length <= 0.f) continue;
			for (int k = fl.i + 1; k < n; k++) {
				const float t = (float)(k - fl.i - 1) * ds / fl.pool_length;
				if (t >= 1.f) break;
				const float e = 1.f - t * t * (3.f - 2.f * t);
				(*r_pool)[k] = std::max((*r_pool)[k], fl.pool * e);
			}
		}
	}
	return falls;
}

// P5: on steep stretches a river runs narrower (rapids). Width factor per sample = 1 / (1 + p_amount x 2 x grade),
// grade = rise over run of the centre line (from its neighbours, averaged over +-p_window samples so single bumps don't
// pinch it), so p_amount 1 and a 25 % grade make it two thirds as wide.
inline std::vector<float> steep_width_factors(const std::vector<float> &p_x, const std::vector<float> &p_y, const std::vector<float> &p_z, float p_amount, int p_window = 3) {
	const int n = (int)p_x.size();
	std::vector<float> f(n, 1.f);
	if (p_amount <= 0.f || n < 3 || (int)p_y.size() != n || (int)p_z.size() != n) return f;
	std::vector<float> g(n, 0.f);
	for (int i = 0; i < n; i++) {
		const int a = std::max(0, i - 1), b = std::min(n - 1, i + 1);
		const float run = std::sqrt((p_x[b] - p_x[a]) * (p_x[b] - p_x[a]) + (p_z[b] - p_z[a]) * (p_z[b] - p_z[a]));
		g[i] = run > 1e-4f ? std::fabs(p_y[b] - p_y[a]) / run : 0.f;
	}
	smooth_heights(g, p_window);
	for (int i = 0; i < n; i++) f[i] = 1.f / (1.f + p_amount * 2.f * g[i]);
	return f;
}

struct PathHit {
	int path = -1;
	float d = 0.f; // lateral distance from the centre line (>= 0)
	float y = 0.f, hw = 0.f, sh = 0.f; // interpolated at the nearest point (sh: of this side, PathDef::banks)
	float slope = 0.f, reach = 0.f; // PathDef::bank_slope and extra_reach, or what this side has here (PathDef::banks)
	float ys = NAN; // PathSample::ys, interpolated
	float dd = 0.f; // P8: extra depth, interpolated
	float side = 1.f; // which side of the centre line (x, z) is on: +1 or -1 (PathSample::bend)
	float bend = 0.f; // PathSample::bend, interpolated
	float along = 0.f; // 0..1 along the path
	float wl = NAN, wh = 0.f, wr = 0.f; // river wetness, interpolated (PathSample)
};

// Where a point lies on one path: the nearest point of its centre line.
struct PathSpot {
	float d = 0.f, hw = 0.f; // distance from the centre line, half width there (m)
	float s = 0.f; // metres along the centre line
	float dx = 0.f, dz = 1.f; // the path's direction there (unit)
	float side = 1.f; // +1 left of that direction, -1 right
	float px = 0.f, pz = 0.f; // the nearest point
};

// One path's area, for the layers that fill it (LayerParams::path_fill): segments in buckets, as PathField, but only for
// this path and as far out as they need.
struct PathStrip {
	std::shared_ptr<const PathDef> path;
	float reach = 0.f; // m from the centre line
	float bucket = 8.f;
	std::unordered_map<uint64_t, std::vector<int>> grid; // bucket -> segments, in order

	static uint64_t key(int bx, int bz) { return ((uint64_t)(uint32_t)bx << 32) | (uint32_t)bz; }

	PathStrip(std::shared_ptr<const PathDef> p_path, float p_reach) : path(std::move(p_path)), reach(std::max(0.f, p_reach)) {
		if (!path || path->s.size() < 2 || path->arc.size() != path->s.size()) return;
		for (int i = 0; i + 1 < (int)path->s.size(); i++) {
			const PathSample &a = path->s[i], &b = path->s[i + 1];
			const int bx0 = (int)std::floor((std::min(a.x, b.x) - reach) / bucket), bx1 = (int)std::floor((std::max(a.x, b.x) + reach) / bucket);
			const int bz0 = (int)std::floor((std::min(a.z, b.z) - reach) / bucket), bz1 = (int)std::floor((std::max(a.z, b.z) + reach) / bucket);
			for (int bz = bz0; bz <= bz1; bz++)
				for (int bx = bx0; bx <= bx1; bx++) grid[key(bx, bz)].push_back(i);
		}
	}

	// False when (x, z) is further than reach from the path, or past the end of an open one (cut straight across, as its
	// mesh is).
	bool find(float x, float z, PathSpot &r) const {
		const auto it = grid.find(key((int)std::floor(x / bucket), (int)std::floor(z / bucket)));
		if (it == grid.end()) return false;
		const PathDef &P = *path;
		float best = reach * reach;
		int seg = -1;
		float su = 0.f;
		bool past = false;
		for (const int i : it->second) {
			const PathSample &a = P.s[i], &b = P.s[i + 1];
			const float vx = b.x - a.x, vz = b.z - a.z, len2 = vx * vx + vz * vz;
			if (len2 <= 1e-12f) continue;
			const float raw = ((x - a.x) * vx + (z - a.z) * vz) / len2, u = std::min(1.f, std::max(0.f, raw));
			const float qx = x - (a.x + vx * u), qz = z - (a.z + vz * u), d2 = qx * qx + qz * qz;
			if (d2 > best || (seg >= 0 && d2 == best)) continue;
			best = d2;
			seg = i;
			su = u;
			past = !P.loop && ((i == 0 && raw < 0.f) || (i + 2 == (int)P.s.size() && raw > 1.f));
		}
		if (seg < 0 || past) return false;
		const PathSample &a = P.s[seg], &b = P.s[seg + 1];
		const float vx = b.x - a.x, vz = b.z - a.z, len = std::sqrt(vx * vx + vz * vz);
		r.d = std::sqrt(best);
		r.hw = a.hw + (b.hw - a.hw) * su;
		r.s = P.arc[seg] + (P.arc[seg + 1] - P.arc[seg]) * su;
		r.dx = vx / len;
		r.dz = vz / len;
		r.px = a.x + vx * su;
		r.pz = a.z + vz * su;
		r.side = (x - r.px) * r.dz - (z - r.pz) * r.dx >= 0.f ? 1.f : -1.f;
		return true;
	}
};

struct PathField {
	std::vector<PathDef> paths;
	float bucket = 8.f;
	std::unordered_map<uint64_t, std::vector<std::pair<int, int>>> grid; // bucket -> (path, segment)

	static uint64_t key(int bx, int bz) { return ((uint64_t)(uint32_t)bx << 32) | (uint32_t)bz; }
	bool empty() const { return paths.empty(); }

	void build() {
		grid.clear();
		for (int p = 0; p < (int)paths.size(); p++) {
			paths[p].update_wall();
			paths[p].update_arc(); // 1.1
			const PathDef &P = paths[p];
			if (P.own_banks()) paths[p].full_reach = P.reach();
			float hw = 0.f;
			for (const PathSample &q : P.s) hw = std::max(hw, q.hw);
			const float r = std::max(P.reach(), hw + P.rules_reach()); // (the layer rules may reach further than the carve)
			for (int i = 0; i + 1 < (int)P.s.size(); i++) {
				const PathSample &a = P.s[i], &b = P.s[i + 1];
				const int bx0 = (int)std::floor((std::min(a.x, b.x) - r) / bucket), bx1 = (int)std::floor((std::max(a.x, b.x) + r) / bucket);
				const int bz0 = (int)std::floor((std::min(a.z, b.z) - r) / bucket), bz1 = (int)std::floor((std::max(a.z, b.z) + r) / bucket);
				for (int bz = bz0; bz <= bz1; bz++)
					for (int bx = bx0; bx <= bx1; bx++) grid[key(bx, bz)].push_back({ p, i });
			}
		}
	}

	// (x, z) seen from the point u (0..1) along a segment, d away. p_own: with the points' own banks (PathDef::banks).
	PathHit hit_on(int p_path, int p_seg, float u, float d, float x, float z, bool p_own) const {
		const PathDef &P = paths[p_path];
		const PathSample &a = P.s[p_seg], &b = P.s[p_seg + 1];
		const float vx = b.x - a.x, vz = b.z - a.z, len2 = vx * vx + vz * vz;
		const float px = a.x + vx * u, pz = a.z + vz * u;
		PathHit h;
		h.path = p_path;
		h.d = d;
		h.y = a.y + (b.y - a.y) * u;
		h.ys = a.ys + (b.ys - a.ys) * u; // NaN when not stepped
		h.hw = a.hw + (b.hw - a.hw) * u;
		h.sh = a.sh + (b.sh - a.sh) * u;
		h.slope = P.bank_slope;
		h.reach = P.extra_reach();
		if (p_own && P.own_banks()) {
			// 0 left, 1 right; round an open end, where one side turns into the other, from one to the other
			const float c = d > 1e-5f && len2 > 1e-12f ? (vx * (z - pz) - vz * (x - px)) / (std::sqrt(len2) * d) : 0.f;
			const float r = std::min(1.f, std::max(0.f, 0.5f + 0.6f * c)); // (one side alone up to 34 degrees off: the corners between samples)
			const PathBanks &ba = P.banks[p_seg], &bb = P.banks[p_seg + 1];
			auto at = [&](const float *p_a, const float *p_b) {
				const float l = p_a[0] + (p_b[0] - p_a[0]) * u, q = p_a[1] + (p_b[1] - p_a[1]) * u;
				return l + (q - l) * r;
			};
			h.sh = at(ba.sh, bb.sh);
			h.slope = at(ba.slope, bb.slope);
			h.reach = at(ba.reach, bb.reach);
		}
		h.dd = a.dd + (b.dd - a.dd) * u;
		h.side = vx * (z - pz) - vz * (x - px) >= 0.f ? 1.f : -1.f;
		h.bend = a.bend + (b.bend - a.bend) * u;
		h.along = P.s.size() > 1 ? (p_seg + u) / (float)(P.s.size() - 1) : 0.f;
		h.wl = std::isnan(a.wl) ? b.wl : std::isnan(b.wl) ? a.wl : a.wl + (b.wl - a.wl) * u;
		h.wh = a.wh + (b.wh - a.wh) * u;
		h.wr = a.wr + (b.wr - a.wr) * u;
		return h;
	}

	// The nearest point of every path within its reach of (x, z), in path order.
	// p_wet: also within the wet ground's reach (wetness_at).
	void query(float x, float z, std::vector<PathHit> &r_out, bool p_wet = false) const {
		r_out.clear();
		if (paths.empty()) return;
		auto it = grid.find(key((int)std::floor(x / bucket), (int)std::floor(z / bucket)));
		if (it == grid.end()) return;
		for (const auto &ps : it->second) {
			const PathDef &P = paths[ps.first];
			const PathSample &a = P.s[ps.second], &b = P.s[ps.second + 1];
			const float vx = b.x - a.x, vz = b.z - a.z;
			const float len2 = vx * vx + vz * vz;
			float u = len2 > 1e-12f ? ((x - a.x) * vx + (z - a.z) * vz) / len2 : 0.f;
			u = std::min(1.f, std::max(0.f, u));
			const float px = a.x + vx * u, pz = a.z + vz * u;
			const float d = std::sqrt((x - px) * (x - px) + (z - pz) * (z - pz));
			if (P.own_banks()) { // the nearest stretch counts, also where another one's bank reaches further (carve blends them)
				if (d > P.full_reach) continue;
			} else {
				const float hw = a.hw + (b.hw - a.hw) * u, sh = a.sh + (b.sh - a.sh) * u;
				if (d > hw + std::max(sh + std::max(P.clearance + P.edge_noise + P.extra_reach() + P.wall_reach + P.flat, p_wet && P.wetness > 0.f ? P.wet_reach : 0.f), P.rules_reach())) continue;
			}
			PathHit *h = nullptr;
			for (PathHit &e : r_out)
				if (e.path == ps.first) h = &e;
			if (h && h->d <= d) continue;
			if (!h) {
				r_out.push_back(PathHit());
				h = &r_out.back();
			}
			*h = hit_on(ps.first, ps.second, u, d, x, z, true);
		}
		std::sort(r_out.begin(), r_out.end(), [](const PathHit &l, const PathHit &r) { return l.path < r.path; });
	}

	// The paths query can return for a point in the rectangle, in path order.
	void paths_in(float x0, float z0, float x1, float z1, std::vector<int> &r_out) const {
		r_out.clear();
		for (int bz = (int)std::floor(z0 / bucket); bz <= (int)std::floor(z1 / bucket); bz++)
			for (int bx = (int)std::floor(x0 / bucket); bx <= (int)std::floor(x1 / bucket); bx++) {
				const auto it = grid.find(key(bx, bz));
				if (it == grid.end()) continue;
				for (const auto &ps : it->second)
					if (r_out.empty() || r_out.back() != ps.first) r_out.push_back(ps.first);
			}
		std::sort(r_out.begin(), r_out.end());
		r_out.erase(std::unique(r_out.begin(), r_out.end()), r_out.end());
	}

	// N4: metres from (x, z) to the nearest river's channel edge (negative inside it), looking up to about p_max away.
	// 1e30 when no river is that close.
	float river_edge_distance(float x, float z, float p_max) const {
		float best = 1e30f;
		if (paths.empty()) return best;
		const int r = (int)std::ceil(std::max(0.f, p_max) / bucket);
		const int bx = (int)std::floor(x / bucket), bz = (int)std::floor(z / bucket);
		for (int dz = -r; dz <= r; dz++)
			for (int dx = -r; dx <= r; dx++) {
				auto it = grid.find(key(bx + dx, bz + dz));
				if (it == grid.end()) continue;
				for (const auto &ps : it->second) {
					const PathDef &P = paths[ps.first];
					if (!P.river) continue;
					const PathSample &a = P.s[ps.second], &b = P.s[ps.second + 1];
					const float vx = b.x - a.x, vz = b.z - a.z;
					const float len2 = vx * vx + vz * vz;
					float u = len2 > 1e-12f ? ((x - a.x) * vx + (z - a.z) * vz) / len2 : 0.f;
					u = std::min(1.f, std::max(0.f, u));
					const float px = a.x + vx * u - x, pz = a.z + vz * u - z;
					best = std::min(best, std::sqrt(px * px + pz * pz) - (a.hw + (b.hw - a.hw) * u));
				}
			}
		return best;
	}

	// Height change at (x, z) over terrain height p_base. Later paths win where they overlap.
	float carve(float x, float z, float p_base, std::vector<PathHit> &r_tmp) const {
		query(x, z, r_tmp);
		float h = p_base;
		// one path's cross-section over ground p_h
		auto one = [&](const PathHit &e, const PathDef &P, float p_h) {
			// a wall too steep for the bank angle is laid back: the channel's edge moves out by ext (0: as before)
			const float ext = P.wall_reach > 0.f ? P.wall_ext(e.hw, P.wall_depth(e.dd, e.side, e.bend), e.slope) : 0.f;
			if (e.d >= e.hw + ext + P.flat + e.sh + e.reach) return p_h;
			if (e.d <= e.hw + ext) {
				float t = e.hw > 1e-6f ? e.d / e.hw : 0.f;
				if (ext > 0.f && t > P.wall_t0) t = P.wall_t0 + (e.d - P.wall_t0 * e.hw) / (e.hw + ext / (1.f - P.wall_t0)); // the wall, stretched
				return e.y - (P.depth + e.dd) * P.section_at(e.side * t, e.bend); // P8: + this point's depth
			}
			float edge = e.y - (P.depth + e.dd) * P.section_at(e.side, e.bend); // height at the path's edge
			if (e.d <= e.hw + ext + P.flat && P.flat > 0.f) return edge;
			const float d = e.d - ext - P.flat; // the shoulder starts at the (moved) edge
			if (P.step_reach >= 0.f && !std::isnan(e.ys)) {
				// the steps reach step_reach out (at least half a metre: no cliff at the bank), then the unstepped slope
				const float t = smoothstep(e.hw, e.hw + std::max(0.5f, P.step_reach), d);
				edge += (e.ys - e.y) * t;
			}
			float sh = e.sh;
			if (e.slope > 0.f) {
				// P5: the shoulder's steepest point (a smoothstep: 1.5 x height / width) no steeper than the bank angle, so
				// a deep cut is laid back and an embankment spreads its foot out, both still soft
				sh = std::min(e.sh + e.reach, std::max(e.sh, 1.5f * std::fabs(p_h - edge) / e.slope));
			}
			if (d >= e.hw + sh) return p_h;
			const float w = 1.f - smoothstep(e.hw, e.hw + sh, d);
			return p_h + (edge - p_h) * w;
		};
		// Points with their own banks: the path's own banks as ever, plus what the points change. In a bend or a hairpin a
		// spot can lie beside two stretches with different banks; taking only the nearest one would leave a cliff where
		// they meet, so every stretch that faces the spot counts, the less the further away it is than the nearest.
		auto cut = [&](const PathHit &e, const PathDef &P, float p_h) {
			if (!P.own_banks()) return one(e, P, p_h);
			const int last = (int)P.s.size() - 2;
			const bool closed = std::fabs(P.s[0].x - P.s[last + 1].x) + std::fabs(P.s[0].z - P.s[last + 1].z) < 1e-3f;
			const float m = 0.5f + 0.5f * std::max(0.f, e.d - e.hw);
			float sum = 0.f, all = 0.f, near_d = 1e30f, near_u = 0.f;
			int near_i = 0;
			const auto it = grid.find(key((int)std::floor(x / bucket), (int)std::floor(z / bucket)));
			if (it == grid.end()) return p_h;
			for (const auto &ps : it->second) {
				if (ps.first != e.path) continue;
				const int i = ps.second;
				const PathSample &a = P.s[i], &b = P.s[i + 1];
				const float vx = b.x - a.x, vz = b.z - a.z, len2 = vx * vx + vz * vz;
				const float u = len2 > 1e-12f ? std::min(1.f, std::max(0.f, ((x - a.x) * vx + (z - a.z) * vz) / len2)) : 0.f;
				const float ox = x - a.x - vx * u, oz = z - a.z - vz * u, d = std::sqrt(ox * ox + oz * oz);
				if (d < near_d) {
					near_d = d;
					near_u = u;
					near_i = i;
				}
				if (d >= e.d + m || d >= P.full_reach) continue;
				const bool end = !closed && ((i == 0 && u <= 0.f) || (i == last && u >= 1.f));
				const float along = end || d < 1e-5f || len2 < 1e-12f ? 0.f : std::fabs(ox * vx + oz * vz) / (std::sqrt(len2) * d); // 0: straight beside it
				const float f = std::max(0.f, 1.f - along * along * 25.f), g = 1.f - std::max(0.f, d - e.d) / m;
				const float w = (f * f + 1e-6f) * g * g * (1.f - d / P.full_reach);
				all += w;
				if (P.has_own(i) || P.has_own(i + 1)) sum += w * (one(hit_on(e.path, i, u, d, x, z, true), P, p_h) - one(hit_on(e.path, i, u, d, x, z, false), P, p_h));
			}
			if (near_d >= 1e30f) return p_h;
			return one(hit_on(e.path, near_i, near_u, near_d, x, z, false), P, p_h) + (all > 0.f ? sum / all : 0.f);
		};
		// rivers that meet merge: each cuts the same ground and the deepest cut wins, so a tributary joins the main channel
		// instead of filling it in; a road over a river (later in order) still wins: a ford
		bool in_rivers = false;
		float river_ground = p_base;
		for (const PathHit &e : r_tmp) {
			const PathDef &P = paths[e.path];
			if (!P.carve) continue;
			if (P.river) {
				if (!in_rivers) {
					river_ground = h;
					in_rivers = true;
					h = cut(e, P, river_ground);
				} else {
					h = std::min(h, cut(e, P, river_ground));
				}
			} else {
				h = cut(e, P, h);
				in_rivers = false;
			}
		}
		return h - p_base;
	}

	// Paint at (x, z): texture id (-1 = none) and blend. Centre textures on the path, fading out over center_falloff
	// around its edge, shoulder textures beside it; edges wobble (edge_noise / noise_scale), the strength varies
	// (blend_noise), several textures form patches (mix_scale).
	void paint(float x, float z, int &r_tex, float &r_w, std::vector<PathHit> &r_tmp) const {
		query(x, z, r_tmp);
		r_tex = -1;
		r_w = 0.f;
		for (const PathHit &e : r_tmp) {
			const PathDef &P = paths[e.path];
			if (P.n_center == 0 && P.n_shoulder == 0) continue;
			const float ns = std::max(0.1f, P.noise_scale);
			const float n = P.edge_noise > 0.f ? P.edge_noise * (2.f * value_noise(P.seed ^ 0xED6Eull, x / ns, z / ns) - 1.f) : 0.f;
			const float d = std::max(0.f, e.d + n);
			auto pick = [&](const int *ids, int count) {
				const float ms = std::max(0.1f, P.mix_scale);
				const float m = value_noise(P.seed ^ 0x9A7Cull, x / ms, z / ms);
				return ids[std::min(count - 1, (int)(std::min(0.9999f, std::max(0.f, (m - 0.5f) * 1.8f + 0.5f)) * count))];
			};
			int tex = -1;
			float w = 0.f;
			if (P.n_center > 0) {
				const float cf = std::max(0.01f, P.center_falloff);
				w = (1.f - smoothstep(e.hw - 0.5f * cf, e.hw + 0.5f * cf, d)) * std::min(1.f, std::max(0.f, P.paint_strength));
				if (w > 0.f) tex = pick(P.center_tex, P.n_center);
			}
			if (P.n_shoulder > 0 && d < e.hw + e.sh) {
				const float ws = (d < e.hw ? 1.f : 1.f - smoothstep(e.hw, e.hw + e.sh, d)) * std::min(1.f, std::max(0.f, P.shoulder_strength));
				if (tex < 0 || ws > w) {
					tex = pick(P.shoulder_tex, P.n_shoulder);
					w = ws;
				}
			}
			if (tex < 0 || w <= 0.f) continue;
			if (P.blend_noise > 0.f) w *= 1.f - std::min(1.f, P.blend_noise) * value_noise(P.seed ^ 0xB1E4Dull, x / (0.5f * ns), z / (0.5f * ns));
			if (w >= r_w * 0.999f || w > 0.5f) { // later wins where it paints with some strength
				r_tex = tex;
				r_w = w;
			}
		}
	}

	// Phase 4: what the paths paint at (x, z), as Terrain3D's two texture slots of a pixel. The layers, from the inside out:
	// bed (center_textures), sides (side_textures, where the carved ground is steeper than side_slope), shoulder, and the
	// ground as it was. Each covers the ones outside it with a soft edge (at least 2.5 pixels wide, ragged by edge_noise),
	// and a layer's textures cross-fade into each other by mix_scale. A pixel takes its two strongest textures: so
	// neighbouring pixels share their pair and Terrain3D blends between them (by the textures' heights) instead of
	// switching texture at a pixel's border, which drew every edge as a staircase of 1 m steps.
	// r_base -1: the pixel keeps its own base texture (the pair is the ground and r_over). r_cover: how much paint there is.
	struct PairPaint {
		int base = -1, over = -1;
		float blend = 0.f, cover = 0.f;
	};
	bool any_side() const {
		for (const PathDef &P : paths)
			if (P.n_side > 0) return true;
		return false;
	}
	// p_ground: the carved ground's height here (NaN: unknown; side_height then has no effect)
	void paint_pair(float x, float z, float p_slope_deg, float p_pixel, PairPaint &r, std::vector<PathHit> &r_tmp, float p_ground = NAN) const {
		query(x, z, r_tmp);
		r = PairPaint();
		for (const PathHit &e : r_tmp) {
			const PathDef &P = paths[e.path];
			if (P.n_center == 0 && P.n_shoulder == 0 && P.n_side == 0) continue;
			const float ns = std::max(0.1f, P.noise_scale);
			const float nv = value_noise(P.seed ^ 0xED6Eull, x / ns, z / ns);
			const float n = P.edge_noise > 0.f ? P.edge_noise * (2.f * nv - 1.f) : 0.f;
			const float d = std::max(0.f, e.d + n);
			const float soft = 2.5f * std::max(0.05f, p_pixel); // no edge sharper than the control map can draw
			const float cf = std::max(soft, P.center_falloff);
			const float c_bed = P.n_center > 0 ? (1.f - smoothstep(e.hw - 0.5f * cf, e.hw + 0.5f * cf, d)) * std::min(1.f, std::max(0.f, P.paint_strength)) : 0.f;
			float c_side = 0.f;
			if (P.n_side > 0) {
				const float sn = std::min(1.f, std::max(0.f, P.side_noise));
				const float sns = std::max(0.1f, P.side_noise_scale);
				const float n1 = value_noise(P.seed ^ 0x51DEull, x / sns, z / sns), n2 = value_noise(P.seed ^ 0x5EEDull, x / (0.37f * sns), z / (0.37f * sns));
				// how far out: side_width beyond the channel's edge, its line ragged by the noise. The sides lie between the bed
				// and the shoulder: steep ground further out (a cliff beside the river) is not a side.
				const float lim = e.hw + std::max(0.f, P.side_width);
				const float out = std::max(0.5f * soft, 0.25f * (lim - e.hw)); // fades across the limit (at least 2.5 pixels in all)
				const float dd = d + sn * out * 1.6f * (n2 - 0.5f);
				if (dd < lim + out) {
					const float wob = 28.f * sn * (n1 - 0.5f); // a ragged top edge (by slope)
					c_side = smoothstep(P.side_slope - 7.f, P.side_slope + 7.f, p_slope_deg + wob) * (1.f - smoothstep(lim - out, lim + out, dd));
					c_side *= 1.f - sn * smoothstep(0.35f, 0.75f, 0.6f * n1 + 0.4f * n2); // patches where it thins out
					if (P.side_height > 0.f && !std::isnan(p_ground)) { // only up to where the water usually reaches
						const float bed = e.y - (P.depth + e.dd); // the bottom of the bed here
						const float fade = std::max(0.1f, 0.15f * P.side_height);
						const float above = p_ground - bed + sn * 2.f * fade * (n2 - 0.5f); // a ragged line
						c_side *= 1.f - smoothstep(P.side_height - fade, P.side_height + fade, above);
					}
					c_side *= std::min(1.f, std::max(0.f, P.side_strength));
				}
			}
			float c_sh = 0.f;
			if (P.n_shoulder > 0 && d < e.hw + e.sh + soft)
				c_sh = (d < e.hw ? 1.f : 1.f - smoothstep(e.hw, std::max(e.hw + soft, e.hw + e.sh), d)) * std::min(1.f, std::max(0.f, P.shoulder_strength));
			// the sides (the channel's steep walls) over the bed (its flat bottom), both over the shoulder
			float w[3] = { c_sh * (1.f - c_side) * (1.f - c_bed), c_side, c_bed * (1.f - c_side) }; // shoulder, sides, bed
			if (P.blend_noise > 0.f) { // the paint's strength varies, so the ground shows through in places
				const float f = 1.f - std::min(1.f, P.blend_noise) * value_noise(P.seed ^ 0xB1E4Dull, x / (0.5f * ns), z / (0.5f * ns));
				for (float &v : w) v *= f;
			}
			const float cover = w[0] + w[1] + w[2];
			if (cover < 1.f / 255.f) continue;
			if (!(cover >= r.cover * 0.999f || cover > 0.5f)) continue; // later paths win where they paint with some strength
			// the textures with their weights; a layer's textures cross-fade by a soft noise partition (mix_scale)
			struct T {
				int id;
				float w;
				int rank;
			};
			T t[13];
			int nt = 0;
			auto add = [&](int p_id, float p_w, int p_rank) {
				if (p_w <= 0.f) return;
				for (int k = 0; k < nt; k++)
					if (t[k].id == p_id) {
						t[k].w += p_w;
						t[k].rank = std::max(t[k].rank, p_rank);
						return;
					}
				t[nt++] = { p_id, p_w, p_rank };
			};
			const float ms = std::max(0.1f, P.mix_scale);
			const float m = std::min(0.9999f, std::max(0.f, (value_noise(P.seed ^ 0x9A7Cull, x / ms, z / ms) - 0.5f) * 1.8f + 0.5f));
			// the shoulder's textures lie in order from the channel outward (gravel by the water, mud, then moss), mixed by the
			// noise along the way; the other layers' textures are mixed by the noise alone
			const float t_out = e.sh > 0.f ? std::min(1.f, std::max(0.f, (d - e.hw) / e.sh)) : 0.f;
			const float m_sh = std::min(0.9999f, std::max(0.f, t_out + (m - 0.5f) * 0.7f));
			auto layer = [&](const int *p_ids, int p_count, float p_w, int p_rank) {
				if (p_count <= 0 || p_w <= 0.f) return;
				const float pos = (p_rank == 1 ? m_sh : m) * p_count - 0.5f;
				const int i0 = std::min(p_count - 1, std::max(0, (int)std::floor(pos))), i1 = std::min(p_count - 1, i0 + 1);
				const float f = i1 == i0 ? 0.f : smoothstep(0.3f, 0.7f, pos - std::floor(pos));
				add(p_ids[i0], p_w * (1.f - f), p_rank);
				add(p_ids[i1], p_w * f, p_rank);
			};
			layer(P.shoulder_tex, P.n_shoulder, w[0], 1);
			layer(P.side_tex, P.n_side, w[1], 2);
			layer(P.center_tex, P.n_center, w[2], 3);
			float ground = std::max(0.f, 1.f - cover);
			// Two slots hold two textures. Where the bed or the sides begin inside a shoulder that lets the ground show through,
			// the ground fades into the shoulder first, so the pair can hand over from (shoulder, ground) to (shoulder, bed)
			// with next to nothing left of the ground: no step in either.
			if (w[0] > 0.f && w[1] + w[2] > 0.f) {
				const float g = ground * smoothstep(0.f, 0.3f, w[1] + w[2]);
				w[0] += g;
				ground -= g;
			}
			// the strongest texture, and its partner: the second strongest (the ground counts as one, id -1)
			int a = 0;
			for (int k = 1; k < nt; k++)
				if (t[k].w > t[a].w + 1e-6f || (std::fabs(t[k].w - t[a].w) <= 1e-6f && t[k].rank > t[a].rank)) a = k;
			int b = -1;
			float wb = ground;
			for (int k = 0; k < nt; k++)
				if (k != a && t[k].w > wb + 1e-6f) {
					b = k;
					wb = t[k].w;
				}
			if (b < 0 && wb < 1e-3f) { // all one texture: partner with the layer outside it, so a neighbour's pair matches
				for (int k = 0; k < nt; k++)
					if (k != a && t[k].rank < t[a].rank && (b < 0 || t[k].rank > t[b].rank)) b = k;
				if (b < 0) {
					const int *ids[3] = { P.shoulder_tex, P.side_tex, P.center_tex };
					const int cnt[3] = { P.n_shoulder, P.n_side, P.n_center };
					for (int rk = t[a].rank - 1; rk >= 1 && b < 0; rk--)
						if (cnt[rk - 1] > 0 && !(rk == 2 && c_side <= 0.f) && ids[rk - 1][0] != t[a].id) { // the same texture is no partner
							t[nt] = { ids[rk - 1][0], 0.f, rk };
							b = nt++;
						}
				}
			}
			const T &ta = t[a];
			if (b < 0) { // the strongest with the ground
				r.base = -1;
				r.over = ta.id;
				r.blend = ta.w / std::max(1e-6f, ta.w + ground);
			} else {
				const T &tb = t[b];
				const bool a_outer = ta.rank < tb.rank || (ta.rank == tb.rank && ta.id < tb.id);
				const T &lo = a_outer ? ta : tb, &hi = a_outer ? tb : ta;
				r.base = lo.id;
				r.over = hi.id;
				r.blend = hi.w / std::max(1e-6f, hi.w + lo.w);
			}
			r.cover = cover;
		}
	}

	// River wetness 0..1 at (x, z), ground height p_ground (after the carve). Under the water: wet. Above it, wet ground
	// fades with the height over the water (PathSample::wh: water drawn up into the soil, lapping, the spray of rapids
	// and falls) and ends a little beyond the channel's edge (wr). The line wobbles at two scales, so it reads as damp
	// patches, not a painted stripe. The wettest path wins.
	float wetness_at(float x, float z, float p_ground, std::vector<PathHit> &r_tmp) const {
		query(x, z, r_tmp, true);
		float best = 0.f;
		for (const PathHit &e : r_tmp) {
			const PathDef &P = paths[e.path];
			if (P.wetness <= 0.f || std::isnan(e.wl)) continue;
			const float n1 = value_noise(P.seed ^ 0x3E7Aull, x / 1.7f, z / 1.7f), n2 = value_noise(P.seed ^ 0x5D1Bull, x / 0.45f, z / 0.45f);
			const float wh = std::max(0.02f, e.wh * (0.55f + 0.7f * n1 + 0.3f * (n2 - 0.5f)));
			const float above = p_ground - e.wl;
			float w = above <= 0.f ? 1.f : std::exp(-above / wh);
			// beyond the channel the water doesn't reach: ground there lower than the water (a river on a raised bed) is
			// not under it, so only the band along the bank stays wet
			const float reach = std::max(0.3f, e.wr * (0.7f + 0.6f * n1));
			if (e.d > e.hw) w *= 1.f - smoothstep(0.f, reach, e.d - e.hw);
			best = std::max(best, std::min(1.f, P.wetness) * w);
		}
		return best;
	}
};

} // namespace sc
