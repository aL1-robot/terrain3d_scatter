#pragma once
// Zones of a path (TerrainPath.zones): the parts of it where something holds (a drop beside it, no view ahead, a road
// crossing), added up from rules. A set of spans is sorted, without overlaps, in metres along the centre line from 0 to
// its length; on a closed path a part across the seam is two spans, one at each end. Engine-free.

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

#include "path_mesh.h"

namespace sc {
namespace zone {

using bent::Pt;
using bent::Span;
typedef std::vector<Span> Spans;

// Any spans (overlapping, beyond the ends, in any order) as a set.
inline Spans normalized(const Spans &p, double p_total, bool p_loop) {
	Spans a;
	for (Span q : p) {
		if (!std::isfinite(q.from) || !std::isfinite(q.to) || !(q.to > q.from) || !(p_total > 0.0)) continue;
		if (p_loop) {
			if (q.to - q.from >= p_total - 1e-6) return { { 0.0, p_total } };
			const double l = q.to - q.from;
			q.from -= p_total * std::floor(q.from / p_total);
			q.to = q.from + l;
			if (q.to > p_total) {
				a.push_back({ 0.0, q.to - p_total });
				q.to = p_total;
			}
		}
		q.from = std::max(0.0, q.from);
		q.to = std::min(p_total, q.to);
		if (q.to > q.from) a.push_back(q);
	}
	std::sort(a.begin(), a.end(), [](const Span &x, const Span &y) { return x.from < y.from; });
	Spans o;
	for (const Span &q : a) {
		if (!o.empty() && q.from <= o.back().to + 1e-6) o.back().to = std::max(o.back().to, q.to);
		else o.push_back(q);
	}
	return o;
}

inline Spans united(Spans a, const Spans &b, double p_total) { // (both sets)
	a.insert(a.end(), b.begin(), b.end());
	return normalized(a, p_total, false);
}

inline Spans common(const Spans &a, const Spans &b) {
	Spans o;
	for (size_t i = 0, k = 0; i < a.size() && k < b.size();) {
		const double f = std::max(a[i].from, b[k].from), t = std::min(a[i].to, b[k].to);
		if (t > f + 1e-9) o.push_back({ f, t });
		if (a[i].to < b[k].to) i++;
		else k++;
	}
	return o;
}

inline Spans without(const Spans &a, const Spans &b) {
	Spans o;
	for (const Span &q : a) {
		double at = q.from;
		for (const Span &c : b) {
			if (c.to <= at || c.from >= q.to) continue;
			if (c.from > at + 1e-9) o.push_back({ at, c.from });
			at = std::max(at, c.to);
		}
		if (q.to > at + 1e-9) o.push_back({ at, q.to });
	}
	return o;
}

// The part across a closed path's seam as one span again (its `to` lies beyond the length).
inline Spans rejoined(Spans a, double p_total, bool p_loop) {
	if (p_loop && a.size() > 1 && a.front().from <= 1e-6 && a.back().to >= p_total - 1e-6) {
		a.back().to = p_total + a.front().to;
		a.erase(a.begin());
	}
	return a;
}

inline bool holds(const Spans &a, double p_s) {
	size_t lo = 0, hi = a.size();
	while (lo < hi) {
		const size_t m = (lo + hi) / 2;
		if (a[m].to < p_s) lo = m + 1;
		else hi = m;
	}
	return lo < a.size() && a[lo].from <= p_s;
}

enum Combine { ADD = 0, ONLY = 1, EXCEPT = 2 };
struct Rule {
	int combine = ADD;
	Spans spans;
};

// The rules one after the other. They begin with nothing, or with the whole path when the first one takes away; p_begin
// (a set) replaces that. Then gaps shorter than p_join are closed (not what an Except rule took out) and what is
// shorter than p_least is left out.
inline Spans combined(const std::vector<Rule> &p_rules, double p_total, bool p_loop, double p_join = 0.0, double p_least = 0.0, const Spans *p_begin = nullptr) {
	const Spans all = { { 0.0, p_total } };
	if (!(p_total > 0.0)) return {};
	Spans on = p_begin ? *p_begin : !p_rules.empty() && p_rules[0].combine != ADD ? all : Spans(), out;
	for (const Rule &r : p_rules) {
		const Spans s = normalized(r.spans, p_total, p_loop);
		if (r.combine == ONLY) on = common(on, s);
		else if (r.combine == EXCEPT) {
			on = without(on, s);
			out = united(out, s, p_total);
		} else {
			on = united(on, s, p_total);
			out = without(out, s);
		}
	}
	if (p_join > 0.0 && !on.empty()) {
		Spans gaps;
		for (size_t i = 0; i + 1 < on.size(); i++)
			if (on[i + 1].from - on[i].to < p_join) gaps.push_back({ on[i].to, on[i + 1].from });
		if (p_loop && on.front().from + p_total - on.back().to < p_join) {
			gaps.push_back({ 0.0, on.front().from });
			gaps.push_back({ on.back().to, p_total });
		}
		on = without(united(on, normalized(gaps, p_total, false), p_total), out);
	}
	if (p_least > 0.0) {
		on = rejoined(on, p_total, p_loop);
		on.erase(std::remove_if(on.begin(), on.end(), [&](const Span &q) { return q.to - q.from < p_least; }), on.end());
		on = normalized(on, p_total, p_loop);
	}
	return on;
}

// Position and direction at p_s metres along a line; on a bend the direction is half way between the two parts.
inline void line_at(const std::vector<Pt> &p, const std::vector<double> &p_s, double p_at, double &r_x, double &r_z, double &r_fx, double &r_fz) {
	const size_t n = p.size();
	const size_t i = std::min(n - 1, std::max<size_t>(1, std::upper_bound(p_s.begin(), p_s.end(), p_at) - p_s.begin()));
	const double l = p_s[i] - p_s[i - 1], u = l > 1e-12 ? std::min(1.0, std::max(0.0, (p_at - p_s[i - 1]) / l)) : 0.0;
	r_x = p[i - 1].x + (p[i].x - p[i - 1].x) * u;
	r_z = p[i - 1].z + (p[i].z - p[i - 1].z) * u;
	auto dir = [&](size_t a, size_t b) {
		r_fx = p[b].x - p[a].x;
		r_fz = p[b].z - p[a].z;
	};
	const double h = u < 0.5 ? u : u - 1.0; // -0.5..0.5 around the nearest point
	const size_t c = u < 0.5 ? i - 1 : i;
	double ax, az;
	dir(c > 0 ? c - 1 : c, c > 0 ? c : c + 1);
	const double la = std::max(1e-12, std::hypot(r_fx, r_fz));
	ax = r_fx / la, az = r_fz / la;
	dir(c + 1 < n ? c : c - 1, c + 1 < n ? c + 1 : c);
	const double lb = std::max(1e-12, std::hypot(r_fx, r_fz));
	r_fx = ax * (0.5 - h) + r_fx / lb * (0.5 + h);
	r_fz = az * (0.5 - h) + r_fz / lb * (0.5 + h);
	const double f = std::max(1e-12, std::hypot(r_fx, r_fz));
	r_fx /= f;
	r_fz /= f;
}

// ---- conditions, one value per point of the centre line
// The runs of points where p_on holds, p_more metres longer at both ends.
inline Spans runs(const std::vector<uint8_t> &p_on, const std::vector<double> &p_s, double p_more) {
	Spans o;
	const int n = (int)std::min(p_on.size(), p_s.size());
	for (int i = 0; i < n; i++) {
		if (!p_on[(size_t)i]) continue;
		int e = i;
		while (e + 1 < n && p_on[(size_t)e + 1]) e++;
		o.push_back({ p_s[(size_t)i] - p_more, p_s[(size_t)e] + p_more });
		i = e;
	}
	return o;
}

// Whether a value (a turn, a climb) is between p_min and p_max in size, on the wanted side: 0 either, 1 below zero, 2 above.
inline bool within(double v, double p_min, double p_max, int p_side) {
	if ((p_side == 1 && v > 0.0) || (p_side == 2 && v < 0.0)) return false;
	return std::fabs(v) >= p_min && std::fabs(v) <= p_max;
}

// How much it climbs (0.08 = 8 %; < 0: falls) at every point, measured over about 10 m. p_y: the height there.
inline std::vector<double> slopes(const std::vector<float> &p_y, const std::vector<double> &p_s, bool p_loop) {
	const int n = (int)p_y.size();
	std::vector<double> o((size_t)n, 0.0);
	if (n < 2) return o;
	const double step = p_s.back() / (n - 1), total = p_s.back();
	const int w = std::max(1, std::min((n - 1) / 2, (int)std::lround(5.0 / std::max(1e-6, step))));
	for (int i = 0; i < n; i++) {
		int a = i - w, b = i + w;
		double l;
		if (p_loop) {
			a = ((a % (n - 1)) + n - 1) % (n - 1);
			b = b % (n - 1);
			l = std::min(2.0 * w * step, total);
		} else {
			a = std::max(0, a);
			b = std::min(n - 1, b);
			l = p_s[(size_t)b] - p_s[(size_t)a];
		}
		o[(size_t)i] = l > 1e-6 ? ((double)p_y[(size_t)b] - p_y[(size_t)a]) / l : 0.0;
	}
	return o;
}

// Where a driver can't see p_need metres of the path ahead or behind: the ground is in the way (a hilltop, the inside of
// a cutting), or the line of sight leaves the path by more than p_beside metres beyond its edge (trees, walls; 0 = only
// the ground counts). Eyes and what they look for are 1.1 m above the path. p_ground(x, z): the ground's height, NaN = none.
template <typename F>
std::vector<uint8_t> short_sight(const std::vector<Pt> &p, const std::vector<float> &p_y, const std::vector<float> &p_widths, double p_need, double p_beside, bool p_loop, F &&p_ground) {
	const int n = (int)p.size(), m = p_loop ? n - 1 : n;
	std::vector<uint8_t> o((size_t)n, 0);
	if (n < 3 || !(p_need > 0.0)) return o;
	const double step = bent::arc(p).back() / (n - 1), eye = 1.1;
	const int by = std::max(1, (int)std::lround(4.0 / std::max(1e-6, step))); // looked at every 4 m
	const int c = (m + by - 1) / by; // those points
	const int far = std::min(p_loop ? c / 2 : c - 1, (int)std::floor(p_need / (by * step) + 1e-6));
	std::vector<uint8_t> cut((size_t)c, 0);
	auto at = [&](int k) { return (size_t)std::min(m - 1, (k % c) * by); };
	for (int k = 0; k < c; k++) {
		for (int d = 2; d <= far; d++) {
			if (!p_loop && k + d >= c) break;
			const size_t i = at(k), j = at(k + d);
			if (cut[(size_t)k] && cut[(size_t)((k + d) % c)]) continue; // known for both
			const double dx = p[j].x - p[i].x, dz = p[j].z - p[i].z, l = std::hypot(dx, dz);
			bool hidden = false;
			if (p_beside > 0.0 && l > 1e-6)
				for (int q = 1; q < d && !hidden; q++) {
					const size_t w = at(k + q);
					hidden = std::fabs((p[w].x - p[i].x) * dz - (p[w].z - p[i].z) * dx) / l > 0.5 * p_widths[w] + p_beside;
				}
			const int steps = (int)std::ceil(l / 3.0);
			for (int q = 1; q < steps && !hidden; q++) {
				const double u = (double)q / steps;
				const float g = p_ground(p[i].x + dx * u, p[i].z + dz * u);
				hidden = std::isfinite(g) && g > p_y[i] + (p_y[j] - p_y[i]) * u + eye;
			}
			if (hidden) cut[(size_t)k] = cut[(size_t)((k + d) % c)] = 1;
		}
	}
	for (int i = 0; i < m; i++) o[(size_t)i] = cut[(size_t)std::min(c - 1, i / by)];
	if (p_loop) o[(size_t)n - 1] = o[0];
	return o;
}

// Parts of about p_length metres, each there with the chance p_share. The same seed gives the same parts.
inline Spans random_parts(double p_total, double p_length, double p_share, uint64_t p_seed) {
	Spans o;
	if (!(p_total > 0.0)) return o;
	const int64_t n = std::max<int64_t>(1, std::min<int64_t>(100000, std::llround(p_total / std::max(0.5, p_length))));
	for (int64_t i = 0; i < n; i++) {
		uint64_t h = p_seed * 0x9E3779B97F4A7C15ull + (uint64_t)i + 1; // splitmix64
		h = (h ^ (h >> 30)) * 0xBF58476D1CE4E5B9ull;
		h = (h ^ (h >> 27)) * 0x94D049BB133111EBull;
		h ^= h >> 31;
		if ((double)(h >> 11) * (1.0 / 9007199254740992.0) < p_share) o.push_back({ p_total * i / n, p_total * (i + 1) / n });
	}
	return o;
}

} // namespace zone
} // namespace sc
