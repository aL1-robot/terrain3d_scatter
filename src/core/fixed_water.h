// The surface of fixed-level (not simulated) river water along its centre line. Engine-free, unit-tested in
// tests/core_test.cpp. Every array is in downstream order (spring first); the caller reverses an upstream-drawn river.
//
// Water isn't the bed moved up: it ponds behind every lip (a pool's surface is flat at its outlet), never rises
// downstream, and leaves a lip as a free jet (horizontal at the brink, then a parabola, Rouse 1936 / any free-overfall
// text) or slides down a face that is steeper than that jet, as a thin sheet, into the pool below.
#pragma once

#include <algorithm>
#include <cmath>
#include <vector>

namespace sc {

// p_own: each row's own level (bed + water depth); p_cap: the level at which it would spill over its lower bank.
// Upstream of a row the water is at least as high as there (ponded), but never over the bank; a row's own level always
// stays (an over-full channel isn't lowered).
inline std::vector<float> pond_levels(const std::vector<float> &p_own, const std::vector<float> &p_cap) {
	std::vector<float> out = p_own;
	for (int i = (int)out.size() - 2; i >= 0; i--) {
		const float cap = i < (int)p_cap.size() && std::isfinite(p_cap[i]) ? p_cap[i] : 1e30f;
		out[i] = std::max(p_own[i], std::min(out[i + 1], cap));
	}
	return out;
}

// After pond_levels: no row stands higher than the one upstream of it. Where a low bank caps a pool, the water runs
// shallower over the rise that dams it (at least p_film deep) instead of climbing onto it. p_held: rows whose level is
// another water's (a lake's, the main river's backwater); they stay, and that water backs up, flat, into the rows
// upstream whose bed lies under it.
inline void downhill_levels(std::vector<float> &r_level, const std::vector<float> &p_bed, const std::vector<char> &p_held, float p_film) {
	for (size_t i = 1; i < r_level.size() && i < p_bed.size(); i++)
		if (i >= p_held.size() || !p_held[i]) r_level[i] = std::min(r_level[i], std::max(r_level[i - 1], p_bed[i] + p_film));
	for (size_t i = std::min({ r_level.size(), p_bed.size(), p_held.size() }); i-- > 1;)
		if (p_held[i])
			for (size_t k = i; k-- > 0 && !p_held[k] && r_level[k] < r_level[i] && p_bed[k] < r_level[i];) r_level[k] = r_level[i];
}

// A branch upstream of its main river's water: rows 0 (the spring) .. p_end (the last one beside the main water), whose
// level there is p_main. The main water backs up into the branch, flat, as far as the branch's bed lies under it
// (r_held: those rows). A branch that arrives higher draws down toward it over its last p_reach metres.
inline void backwater_levels(std::vector<float> &r_level, const std::vector<float> &p_bed, const std::vector<float> &p_along, int p_end, float p_main, float p_reach, float p_film, std::vector<char> &r_held) {
	r_held.assign(r_level.size(), 0);
	if (p_end < 0 || p_end >= (int)r_level.size()) return;
	const float over = std::max(0.f, r_level[p_end] - p_main);
	bool back = true;
	for (int i = p_end; i >= 0; i--) {
		const float t = std::min(1.f, (p_along[p_end] - p_along[i]) / std::max(0.01f, p_reach));
		back = back && p_bed[i] < p_main;
		if (t >= 1.f && !back) break;
		float l = std::max(r_level[i] - over * (1.f - t * t * (3.f - 2.f * t)), p_bed[i] + p_film);
		if (back && l <= p_main) {
			l = p_main;
			r_held[i] = 1;
		}
		r_level[i] = l;
	}
}

struct FixedWaterParams {
	float water_level = 1.f; // m: the depth above the bed (sets the jet's speed and the brink's drawdown)
	float min_drop = 0.3f; // m: smaller drops stay plain rows (a ripple)
	float min_grade = 0.5f; // drop over run between two rows (27 degrees): gentler water stays plain rows
	float speed = 0.f; // m/s at the lip; 0 = from the depth (critical flow, sqrt(g * depth))
	float step = 0.2f; // m between the rows of a fall
	float g = 9.81f;
};

struct FixedWaterRow {
	float u = 0.f; // where along: a fractional row index into the input rows
	float y = 0.f; // the surface
	int from = -1, to = -1; // a fall's row: its lip row and the first plain row after it (else -1)
};

// p_level: the ponded level per row (pond_levels); p_along: metres from the spring per row (increasing);
// p_bed(s): the bed height at s metres from the spring.
template <class Bed>
std::vector<FixedWaterRow> fixed_water_rows(const std::vector<float> &p_level, const std::vector<float> &p_along, Bed p_bed, const FixedWaterParams &p) {
	std::vector<FixedWaterRow> out;
	const int n = (int)std::min(p_level.size(), p_along.size());
	if (n < 2) {
		for (int i = 0; i < n; i++) out.push_back({ (float)i, p_level[i] });
		return out;
	}
	auto u_at = [&](float s) {
		if (s <= p_along[0]) return 0.f;
		if (s >= p_along[n - 1]) return (float)(n - 1);
		const int k = (int)(std::upper_bound(p_along.begin(), p_along.begin() + n, s) - p_along.begin()) - 1;
		const float run = p_along[k + 1] - p_along[k];
		return (float)k + (run > 1e-6f ? (s - p_along[k]) / run : 0.f);
	};
	auto steep = [&](int i) {
		const float drop = p_level[i] - p_level[i + 1];
		return drop > 0.01f && drop >= p.min_grade * std::max(1e-4f, p_along[i + 1] - p_along[i]);
	};
	const float depth = std::max(0.05f, p.water_level);
	const float film = std::min(0.25f, std::max(0.05f, 0.3f * depth)); // water sliding down a face: thin and fast
	const float v = std::min(6.f, std::max(0.5f, p.speed > 0.f ? p.speed : std::sqrt(p.g * 0.7f * depth)));
	const float ds = std::max(0.02f, p.step);
	int i = 0;
	while (i < n) {
		if (i + 1 < n && steep(i)) {
			const int a = i;
			int b = i + 1;
			while (b + 1 < n && steep(b)) b++;
			const float up = p_level[a], dn = p_level[b];
			if (up - dn >= p.min_drop) {
				// the brink: the last place between the lip row and the next where the bed still holds the pool
				float lip = p_along[a];
				for (float s = p_along[a]; s <= p_along[a + 1]; s += 0.5f * ds)
					if (p_bed(s) + depth >= up - 0.05f) lip = s;
				// the surface curves down toward the brink (its depth there is about 0.7 of the critical depth)
				const float draw = 0.25f * std::min(depth, up - dn);
				const float reach = std::max(1.f, 3.f * depth);
				for (FixedWaterRow &r : out) {
					const float sr = p_along[std::min(n - 1, (int)r.u)] + (r.u - std::floor(r.u)) * ((int)r.u + 1 < n ? p_along[(int)r.u + 1] - p_along[(int)r.u] : 0.f);
					const float t = (sr - (lip - reach)) / reach;
					if (r.from < 0 && t > 0.f && r.y >= up - 0.01f) r.y -= draw * std::min(1.f, t * t * (3.f - 2.f * t));
				}
				// the jet, held up by the face where the face is higher, down to the pool
				const float top = up - draw;
				const float limit = p_along[b] + v * std::sqrt(2.f * (up - dn) / p.g) + 2.f;
				int c = b; // the first plain row after the fall
				float s = lip;
				std::vector<FixedWaterRow> sheet;
				for (;; s += ds) {
					const float t = (s - lip) / v;
					const float jet = top - 0.5f * p.g * t * t;
					const float y = std::max(dn, std::max(jet, p_bed(s) + film));
					sheet.push_back({ u_at(s), y, a, -1 });
					if ((jet <= dn && p_bed(s) + film <= dn && s >= p_along[a + 1]) || s >= limit || s >= p_along[n - 1]) break;
				}
				const float land = s;
				while (c < n && p_along[c] <= land + 0.5f * ds) c++;
				for (FixedWaterRow &r : sheet) r.to = std::min(c, n - 1);
				// a fall's first row sits on the last plain row before it: don't repeat it
				if (!out.empty() && sheet.front().u - out.back().u < 1e-3f) out.pop_back();
				out.insert(out.end(), sheet.begin(), sheet.end());
				i = c;
				continue;
			}
		}
		out.push_back({ (float)i, p_level[i] });
		i++;
	}
	return out;
}

} // namespace sc
