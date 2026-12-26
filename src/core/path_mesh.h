#pragma once
// Meshes bent along a path (TerrainPath.path_meshes): walls, kerbs, rails, hedges, pipes.
//
// A mesh only bends where it has vertices: a wall panel modelled as a box has them at its ends, so moving its vertices
// onto a curve leaves straight chords. Here the line is first reduced to the corners it needs (within a tolerance), and
// the triangles are cut exactly at those corners: between two of them the mapping is linear, so the result is exact
// whatever the mesh, and a straight stretch gets no extra triangles.
//
// The mesh is sheared up and down, not tilted: posts stay vertical on a slope. Lengths are measured on the ground plan.
// Engine-free.

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <functional>
#include <unordered_map>
#include <vector>

namespace sc {
namespace bent {

struct Pt {
	double x = 0, z = 0; // ground plan
	float y = 0.f; // height
	bool corner = false; // a real corner (sharpen_corners): a corner piece may stand here
	float on = 1.f; // m inside the stretches the mesh is wanted on, < 0 = outside (stretch_margin)
	double cs = 0.0; // m along the centre line it was made from (kept in step by everything done to the line; on a closed one it goes on past the seam)
};

inline Pt between(const Pt &a, const Pt &b, double u) {
	return { a.x + (b.x - a.x) * u, a.z + (b.z - a.z) * u, (float)(a.y + (b.y - a.y) * u), false, (float)(a.on + (b.on - a.on) * u), a.cs + (b.cs - a.cs) * u };
}

// Puts the real corners back into a sampled centre line: samples half a metre apart chop a sharp corner into two weaker
// turns. Where the line turns by p_turn (radians) or more within p_window metres, those points become one, where the
// lines before and after meet, marked as a corner. r_d (a value per point) is kept in step. Wider bends stay as they are.
inline void sharpen_corners(std::vector<Pt> &r_cl, std::vector<float> &r_d, double p_turn, double p_window) {
	std::vector<Pt> c;
	std::vector<float> d;
	for (size_t i = 0; i < r_cl.size(); i++) {
		if (!c.empty() && std::hypot(r_cl[i].x - c.back().x, r_cl[i].z - c.back().z) < 1e-4) continue;
		c.push_back(r_cl[i]);
		d.push_back(r_d[i]);
	}
	const int n = (int)c.size();
	std::vector<double> turn((size_t)std::max(0, n), 0.0);
	for (int i = 1; i + 1 < n; i++) {
		const double ax = c[i].x - c[i - 1].x, az = c[i].z - c[i - 1].z, bx = c[i + 1].x - c[i].x, bz = c[i + 1].z - c[i].z;
		turn[i] = std::atan2(ax * bz - az * bx, ax * bx + az * bz);
	}
	std::vector<Pt> o;
	std::vector<float> e;
	for (int i = 0; i < n; i++) {
		int last = i; // the points i..last make the turn
		double sum = turn[i], run = 0.0;
		if (std::fabs(sum) > 0.03) {
			for (int j = i + 1; j + 1 < n; j++) {
				run += std::hypot(c[j].x - c[j - 1].x, c[j].z - c[j - 1].z);
				if (run > p_window || turn[j] * sum <= 0.0 || std::fabs(turn[j]) < 0.03) break;
				sum += turn[j];
				last = j;
			}
		}
		if (std::fabs(sum) < p_turn) {
			o.push_back(c[i]);
			e.push_back(d[i]);
			continue;
		}
		Pt q = c[i];
		if (last > i) { // where the lines meet
			const Pt &a = c[i - 1], &b = c[i], &f = c[last], &g = c[last + 1];
			const double ux = b.x - a.x, uz = b.z - a.z, vx = g.x - f.x, vz = g.z - f.z, den = ux * vz - uz * vx;
			const double t = std::fabs(den) > 1e-9 ? ((f.x - b.x) * vz - (f.z - b.z) * vx) / den : 0.0;
			const double far = t * std::hypot(ux, uz);
			q = between(b, f, 0.5);
			if (far > 0.0 && far < 2.0 * p_window) q.x = b.x + ux * t, q.z = b.z + uz * t;
		}
		q.corner = true;
		o.push_back(q);
		e.push_back(0.5f * (d[i] + d[last]));
		i = last;
	}
	r_cl.swap(o);
	r_d.swap(e);
}

// A closed line (its last point is its first): moves the point where it starts to the middle of its straightest stretch
// (the least turning within p_reach metres), so everything done to it as a line with two ends meets there without a kink.
// Not on a corner, nor where an offset line has loops to cut off.
inline void seam_on_straight(std::vector<Pt> &r_cl, std::vector<float> &r_d, double p_reach) {
	const double round = r_cl.empty() ? 0.0 : r_cl.back().cs - r_cl.front().cs;
	std::vector<Pt> c;
	std::vector<float> d;
	for (size_t i = 0; i < r_cl.size(); i++) {
		if (!c.empty() && std::hypot(r_cl[i].x - c.back().x, r_cl[i].z - c.back().z) < 1e-4) continue;
		c.push_back(r_cl[i]);
		d.push_back(r_d[i]);
	}
	while (c.size() > 1 && std::hypot(c.back().x - c[0].x, c.back().z - c[0].z) < 1e-3) {
		c.pop_back();
		d.pop_back();
	}
	const int n = (int)c.size();
	if (n < 3) return;
	std::vector<double> turn(n), len(n); // at point i; from i to i + 1
	for (int i = 0; i < n; i++) {
		const Pt &a = c[(i + n - 1) % n], &b = c[i], &e = c[(i + 1) % n];
		const double ax = b.x - a.x, az = b.z - a.z, bx = e.x - b.x, bz = e.z - b.z;
		turn[i] = std::fabs(std::atan2(ax * bz - az * bx, ax * bx + az * bz));
		len[i] = std::hypot(bx, bz);
	}
	int at = 0;
	double best = 1e30;
	for (int i = 0; i < n; i++) {
		double sum = 0.0, run = 0.5 * len[i];
		for (int k = 1; k < n && run < p_reach; run += len[(i + k) % n], k++) sum += turn[(i + k) % n];
		run = 0.5 * len[i];
		for (int k = 0; k < n && run < p_reach; k++, run += len[(i + n - k) % n]) sum += turn[(i + n - k) % n];
		if (sum < best - 1e-3) {
			best = sum;
			at = i;
		}
	}
	auto on_from = [&](int i) { // point i, the ones past the old seam one round further
		Pt q = c[(size_t)(i % n)];
		if (i >= n) q.cs += round;
		return q;
	};
	Pt mid = between(on_from(at), on_from(at + 1), 0.5);
	const float md = 0.5f * (d[at] + d[(at + 1) % n]);
	r_cl.assign(1, mid);
	r_d.assign(1, md);
	for (int k = 1; k <= n; k++) {
		r_cl.push_back(on_from(at + k));
		r_d.push_back(d[(at + k) % n]);
	}
	mid.cs += round;
	r_cl.push_back(mid);
	r_d.push_back(md);
}

// The line p_d metres to the left of a centre line (one value per sample, < 0 = right), seen in its direction with Y up.
// The outside of a sharp corner is rounded (a marked one stays sharp, up to 120 degrees); the loops an offset line makes on the inside of a bend tighter than the
// offset are cut off where the line crosses itself. Heights are the centre line's.
inline std::vector<Pt> offset_line(const std::vector<Pt> &p_cl, const std::vector<float> &p_d) {
	std::vector<Pt> c;
	std::vector<float> d;
	for (size_t i = 0; i < p_cl.size(); i++) { // (samples on top of each other have no direction)
		if (!c.empty() && std::hypot(p_cl[i].x - c.back().x, p_cl[i].z - c.back().z) < 1e-4) continue;
		c.push_back(p_cl[i]);
		d.push_back(i < p_d.size() ? p_d[i] : 0.f);
	}
	const int n = (int)c.size();
	if (n < 2) return {};
	float dmax = 0.f;
	for (float v : d) dmax = std::max(dmax, std::fabs(v));
	if (dmax < 1e-5f) return c;
	std::vector<Pt> o;
	auto angle = [&](int i) { return std::atan2(c[i + 1].z - c[i].z, c[i + 1].x - c[i].x); }; // of segment i
	auto add = [&](int i, double a) { o.push_back({ c[i].x + std::sin(a) * d[i], c[i].z - std::cos(a) * d[i], c[i].y, false, c[i].on, c[i].cs }); };
	const double PI2 = 6.283185307179586;
	for (int i = 0; i < n; i++) {
		if (i == 0 || i == n - 1) {
			add(i, angle(i == 0 ? 0 : n - 2));
			continue;
		}
		const double a = angle(i - 1);
		double turn = angle(i) - a;
		turn -= PI2 * std::round(turn / PI2);
		if (c[i].corner && std::fabs(turn) < 2.1) { // both sides' lines meet here
			const double h = a + 0.5 * turn, m = d[i] / std::cos(0.5 * turn);
			o.push_back({ c[i].x + std::sin(h) * m, c[i].z - std::cos(h) * m, c[i].y, true, c[i].on, c[i].cs });
			continue;
		}
		const int steps = (int)std::ceil(std::fabs(turn) / 0.175); // about 10 degrees
		if (steps <= 1) add(i, a + 0.5 * turn);
		else
			for (int k = 0; k <= steps; k++) {
				add(i, a + turn * k / steps);
				o.back().corner = c[i].corner && k == steps / 2;
			}
	}
	// the inside of tight bends: a loop no longer than a few offsets collapses to its crossing
	const double reach = 4.0 * dmax + 2.0;
	std::vector<uint8_t> corner(o.size());
	for (size_t i = 0; i < o.size(); i++) corner[i] = o[i].corner;
	size_t hit_to = 0;
	std::vector<Pt> r;
	for (size_t i = 0; i < o.size();) {
		r.push_back(o[i]);
		if (i + 1 >= o.size()) break;
		const Pt a = o[i], b = o[i + 1];
		double run = 0.0;
		size_t hit = 0;
		Pt at;
		for (size_t j = i + 2; j + 1 < o.size(); j++) {
			run += std::hypot(o[j].x - o[j - 1].x, o[j].z - o[j - 1].z);
			if (run > reach) break;
			const Pt &p = o[j], &q = o[j + 1];
			const double rx = b.x - a.x, rz = b.z - a.z, sx = q.x - p.x, sz = q.z - p.z;
			const double den = rx * sz - rz * sx;
			if (std::fabs(den) < 1e-12) continue;
			const double t = ((p.x - a.x) * sz - (p.z - a.z) * sx) / den, u = ((p.x - a.x) * rz - (p.z - a.z) * rx) / den;
			if (t < 0.0 || t > 1.0 || u < 0.0 || u > 1.0) continue;
			if (i == 0 && j + 2 == o.size() && std::hypot(q.x - a.x, q.z - a.z) < 1e-6) continue; // a closed line meets itself there
			hit = j; // the last crossing in reach: nested loops go too
			at = between(a, b, t);
		}
		if (hit) {
			hit_to = hit;
			o[hit] = at; // go on from the crossing (it is the corner when the loop held one)
			for (size_t k = i + 1; k <= hit_to; k++) o[hit].corner = o[hit].corner || corner[k];
			i = hit;
		} else i++;
	}
	return r;
}

// Extra points so that no segment is longer than p_max (the ground is sampled at every point).
inline std::vector<Pt> densify(const std::vector<Pt> &p, double p_max) {
	std::vector<Pt> o;
	for (size_t i = 0; i < p.size(); i++) {
		if (i) {
			const Pt a = p[i - 1], &b = p[i];
			const int k = std::min(10000, (int)std::ceil(std::hypot(b.x - a.x, b.z - a.z) / p_max - 1e-6));
			for (int j = 1; j < k; j++) {
				o.push_back(between(a, b, (double)j / k));
			}
		}
		o.push_back(p[i]);
	}
	return o;
}

// Distance along the line (ground plan) of every point.
inline std::vector<double> arc(const std::vector<Pt> &p) {
	std::vector<double> s(p.size(), 0.0);
	for (size_t i = 1; i < p.size(); i++) s[i] = s[i - 1] + std::hypot(p[i].x - p[i - 1].x, p[i].z - p[i - 1].z);
	return s;
}

// A closed line started p_s metres further along (its last point stays its first).
inline void turn_line(std::vector<Pt> &r_p, double p_s) {
	const int n = (int)r_p.size();
	if (n < 3) return;
	const std::vector<double> s = arc(r_p);
	p_s -= s[n - 1] * std::floor(p_s / s[n - 1]);
	const int k = std::min(n - 2, std::max(0, (int)(std::upper_bound(s.begin(), s.end(), p_s) - s.begin()) - 1));
	const double l = s[k + 1] - s[k], u = l > 0.0 ? (p_s - s[k]) / l : 0.0;
	const Pt &a = r_p[k], &b = r_p[k + 1];
	Pt at = between(a, b, u);
	if ((p_s - s[k]) < 1e-6) at = a;
	const double round = r_p.back().cs - r_p.front().cs;
	std::vector<Pt> o;
	o.push_back(at);
	for (int i = k + 1; i < n - 1; i++) o.push_back(r_p[i]);
	for (int i = 0; i <= k; i++) {
		o.push_back(r_p[i]);
		o.back().cs += round;
	}
	at.cs += round;
	if (std::hypot(o.back().x - at.x, o.back().z - at.z) > 1e-6) o.push_back(at);
	r_p.swap(o);
}

// Heights averaged over p_window metres along the line (a straight slope stays as it is, also at the ends). p_loop: the
// line is closed, the average goes on across its seam.
inline void smooth_heights(std::vector<Pt> &r_p, double p_window, bool p_loop = false) {
	const int n = (int)r_p.size();
	if (n < 3 || p_window <= 0.0) return;
	if (p_loop) {
		const double total = arc(r_p).back(), pad = std::min(p_window, total);
		std::vector<Pt> q;
		double run = 0.0;
		int before = 0; // as many points as half the window needs, from the end of the line
		while (before < n - 1 && run < 0.5 * pad) {
			run += std::hypot(r_p[n - 1 - before].x - r_p[n - 2 - before].x, r_p[n - 1 - before].z - r_p[n - 2 - before].z);
			before++;
		}
		q.insert(q.end(), r_p.begin() + (n - 1 - before), r_p.begin() + (n - 1));
		q.insert(q.end(), r_p.begin(), r_p.end());
		run = 0.0;
		for (int i = 1; i < n && run < 0.5 * pad; i++) {
			run += std::hypot(r_p[i].x - r_p[i - 1].x, r_p[i].z - r_p[i - 1].z);
			q.push_back(r_p[i]);
		}
		smooth_heights(q, pad);
		for (int i = 0; i < n; i++) r_p[i].y = q[(size_t)(before + i)].y;
		r_p[n - 1].y = r_p[0].y;
		return;
	}
	const std::vector<double> s = arc(r_p);
	std::vector<double> sum(n, 0.0); // integral of the height
	for (int i = 1; i < n; i++) sum[i] = sum[i - 1] + 0.5 * ((double)r_p[i].y + r_p[i - 1].y) * (s[i] - s[i - 1]);
	auto integral = [&](double p_s) {
		const int k = std::min(n - 2, std::max(0, (int)(std::upper_bound(s.begin(), s.end(), p_s) - s.begin()) - 1));
		const double l = s[k + 1] - s[k], w = p_s - s[k];
		const double y = l > 0.0 ? r_p[k].y + (r_p[k + 1].y - r_p[k].y) * w / l : r_p[k].y;
		return sum[k] + 0.5 * (r_p[k].y + y) * w;
	};
	std::vector<float> y(n);
	for (int i = 0; i < n; i++) {
		const double h = std::min(0.5 * p_window, std::min(s[i], s[n - 1] - s[i])); // the same reach to both sides
		y[i] = h > 1e-6 ? (float)((integral(s[i] + h) - integral(s[i] - h)) / (2.0 * h)) : r_p[i].y;
	}
	for (int i = 0; i < n; i++) r_p[i].y = y[i];
}

// The points the line needs to stay within p_tol metres (Douglas-Peucker; heights count when p_heights).
inline std::vector<Pt> simplify(const std::vector<Pt> &p, double p_tol, bool p_heights) {
	const int n = (int)p.size();
	if (n < 3) return p;
	std::vector<uint8_t> keep(n, 0);
	keep[0] = keep[n - 1] = 1;
	std::vector<std::pair<int, int>> todo;
	for (int i = 1, from = 0; i < n; i++) { // corners stay
		if (i < n - 1 && !p[i].corner) continue;
		keep[i] = 1;
		todo.push_back({ from, i });
		from = i;
	}
	while (!todo.empty()) {
		const auto [a, b] = todo.back();
		todo.pop_back();
		const double dx = p[b].x - p[a].x, dz = p[b].z - p[a].z, dy = p_heights ? p[b].y - p[a].y : 0.0;
		const double len2 = dx * dx + dz * dz; // heights are compared straight up, at the same place on the plan
		double worst = p_tol;
		int at = -1;
		for (int i = a + 1; i < b; i++) {
			const double ex = p[i].x - p[a].x, ez = p[i].z - p[a].z;
			const double u = len2 > 0.0 ? std::min(1.0, std::max(0.0, (ex * dx + ez * dz) / len2)) : 0.0;
			double e = std::hypot(ex - dx * u, ez - dz * u);
			if (p_heights) e = std::max(e, std::fabs((double)p[i].y - p[a].y - dy * u));
			if (e > worst) {
				worst = e;
				at = i;
			}
		}
		if (at < 0) continue;
		keep[at] = 1;
		todo.push_back({ a, at });
		todo.push_back({ at, b });
	}
	std::vector<Pt> o;
	for (int i = 0; i < n; i++)
		if (keep[i]) o.push_back(p[i]);
	return o;
}

// The line pieces are bent along, with what each of its segments needs.
struct Line {
	std::vector<Pt> p;
	std::vector<double> s; // distance along
	struct Seg {
		double fx, fz; // direction
		float slope;
		double mx0, mz0, mx1, mz1; // 1 m to the right, at both ends: mitred, so parallel lines meet at a corner
		double ax, az, bx, bz; // direction for the normals at both ends: shared with the neighbour in a gentle bend
		float sa, sb; // and the slope
	};
	std::vector<Seg> seg;

	double length() const { return s.empty() ? 0.0 : s.back(); }
	int segment_at(double p_s) const { return std::min((int)seg.size() - 1, std::max(0, (int)(std::upper_bound(s.begin(), s.end(), p_s) - s.begin()) - 1)); }
};

// p_reach: how far the mesh reaches to the sides of the line (m). p_loop: its last point is its first.
inline Line make_line(const std::vector<Pt> &p_points, double p_reach, bool p_loop = false) {
	std::vector<Pt> c;
	for (const Pt &q : p_points)
		if (c.empty() || std::hypot(q.x - c.back().x, q.z - c.back().z) > 1e-4) c.push_back(q);
	if (c.size() < 2) return Line();
	// A mitre slants everything between its corner and the next point: at a real corner (over 10 degrees) extra points
	// close by keep that there, so the joints further along a straight stay square.
	Line l;
	const double near = std::max(0.25, 1.5 * p_reach);
	auto corner = [&](size_t i) {
		if (i == 0 || i + 1 >= c.size()) return false;
		const double ax = c[i].x - c[i - 1].x, az = c[i].z - c[i - 1].z, bx = c[i + 1].x - c[i].x, bz = c[i + 1].z - c[i].z;
		return ax * bx + az * bz < 0.985 * std::hypot(ax, az) * std::hypot(bx, bz);
	};
	for (size_t i = 0; i < c.size(); i++) {
		l.p.push_back(c[i]);
		if (i + 1 == c.size()) break;
		const Pt a = c[i], b = c[i + 1];
		const double len = std::hypot(b.x - a.x, b.z - a.z);
		if (len < 2.5 * near) continue;
		auto at = [&](double p_s) {
			const double u = p_s / len;
			l.p.push_back({ a.x + (b.x - a.x) * u, a.z + (b.z - a.z) * u, (float)(a.y + (b.y - a.y) * u) });
		};
		if (corner(i)) at(near);
		if (corner(i + 1)) at(len - near);
	}
	l.s = arc(l.p);
	const int n = (int)l.p.size() - 1;
	l.seg.resize(n);
	for (int i = 0; i < n; i++) {
		Line::Seg &g = l.seg[i];
		const double len = l.s[i + 1] - l.s[i];
		g.fx = (l.p[i + 1].x - l.p[i].x) / len;
		g.fz = (l.p[i + 1].z - l.p[i].z) / len;
		g.slope = (float)((l.p[i + 1].y - l.p[i].y) / len);
		g.mx0 = g.mx1 = -g.fz; // right of the direction, Y up
		g.mz0 = g.mz1 = g.fx;
		g.ax = g.bx = g.fx;
		g.az = g.bz = g.fz;
		g.sa = g.sb = g.slope;
	}
	for (int i = p_loop && n > 2 ? 0 : 1; i < n; i++) {
		Line::Seg &a = l.seg[i ? i - 1 : n - 1], &b = l.seg[i];
		double hx = a.fx + b.fx, hz = a.fz + b.fz;
		const double h = std::hypot(hx, hz);
		if (h < 1e-6) continue; // doubles back on itself
		hx /= h;
		hz /= h;
		const double cosh = 0.5 * h; // of half the turn
		const double m = 1.0 / std::max(0.5, cosh); // at most 2x as wide, at hairpins
		a.mx1 = b.mx0 = -hz * m;
		a.mz1 = b.mz0 = hx * m;
		if (cosh > 0.966) { // turns less than 30 degrees: shaded smooth
			a.bx = b.ax = hx;
			a.bz = b.az = hz;
		}
		if (std::fabs(std::atan(a.slope) - std::atan(b.slope)) < 0.5f) a.sb = b.sa = 0.5f * (a.slope + b.slope);
	}
	return l;
}

// Where the line climbs and turns at once, a flat piece as wide as p_reach to both sides is a twisted surface, and two
// triangles from one point of the line to the next fold it along a diagonal: a road rises centimetres above or below the
// lines painted on it. Such segments are divided until the fold is less than p_tol metres. The surface itself stays the
// same (what lies between two points is what was there before), so meshes of any width on the same line agree.
inline void refine_twist(Line &l, double p_reach, double p_tol) {
	Line o;
	for (size_t i = 0; i < l.seg.size(); i++) {
		const Line::Seg &g = l.seg[i];
		const double fold = 0.5 * std::fabs((double)g.slope) * p_reach * std::hypot(g.mx1 - g.mx0, g.mz1 - g.mz0);
		const int k = std::min(64, std::max(1, (int)std::ceil(fold / p_tol)));
		const Pt a = l.p[i], b = l.p[i + 1];
		for (int j = 0; j < k; j++) {
			const double u = (double)j / k, w = (double)(j + 1) / k;
			o.p.push_back(j ? between(a, b, u) : a);
			o.s.push_back(j ? l.s[i] + (l.s[i + 1] - l.s[i]) * u : l.s[i]);
			Line::Seg q = g;
			if (k > 1) {
				auto mix = [](double x, double y, double t) { return x + (y - x) * t; };
				q.mx0 = mix(g.mx0, g.mx1, u), q.mz0 = mix(g.mz0, g.mz1, u), q.mx1 = mix(g.mx0, g.mx1, w), q.mz1 = mix(g.mz0, g.mz1, w);
				q.ax = mix(g.ax, g.bx, u), q.az = mix(g.az, g.bz, u), q.bx = mix(g.ax, g.bx, w), q.bz = mix(g.az, g.bz, w);
				q.sa = (float)mix(g.sa, g.sb, u), q.sb = (float)mix(g.sa, g.sb, w);
			}
			o.seg.push_back(q);
		}
	}
	if (o.seg.size() == l.seg.size()) return;
	o.p.push_back(l.p.back());
	o.s.push_back(l.s.back());
	l = std::move(o);
}

// A closed line goes on past its end for p_by metres, round from its start: a piece may lie across its seam.
inline void wrap_line(Line &l, double p_by) {
	const double total = l.length();
	for (size_t i = 0, n = l.seg.size(); i < n && l.s.back() < total + p_by; i++) {
		l.p.push_back(Pt(l.p[i + 1]));
		l.s.push_back(total + l.s[i + 1]);
		l.seg.push_back(Line::Seg(l.seg[i]));
	}
}

// How many pieces fill the line, and how long each gets.
struct Fit {
	int count = 0;
	double length = 0.0;
};
inline Fit fit_pieces(double p_line, double p_piece, bool p_stretch) {
	Fit f;
	if (!(p_piece > 0.0) || !(p_line > 0.0)) return f;
	const double q = std::min(1e9, p_line / p_piece);
	f.count = p_stretch ? std::max(1, (int)std::llround(q)) : (int)std::floor(q + 1e-4);
	f.length = p_stretch ? p_line / f.count : p_piece;
	return f;
}

// Which mesh goes where along a line: start, end, corner and between pieces at their own length, the middles filling
// the stretches between them.
struct Item {
	int id = -1; // the caller's; < 0 = there is none
	double length = 0.0;
	bool flex = false; // may be made longer or shorter to fit (middles only)
	double over = 0.0; // m of its end the next piece in the row lies over
};
struct Set {
	std::vector<Item> middle; // in turn, again from the first after the last and in every stretch
	Item between, start, end, corner; // between: one between every two middles
	Item gate; // in the openings (layout_open); flex: as long as the opening
	// Middles with rules: wherever the rules of one hold, it stands there instead of the others (the first in the list).
	// holds(i, from, to): whether those of ruled[i] do where a piece from..to would stand, metres along the row.
	std::vector<Item> ruled;
	std::function<bool(int, double, double)> holds;
	bool fills() const { return !middle.empty() || !ruled.empty(); }
};
struct Placed {
	int id;
	double from, length;
	int role; // 0 middle, 1 between, 2 start, 3 end, 4 corner, 5 gate
};

// Overlaps a row can be laid out with: it always gets on by at least a tenth of a middle, and what lies over a start or
// corner piece doesn't reach out at its other side. A between piece may be passed altogether (a post behind the rails).
inline void limit_overlaps(Set &S) {
	double least = 1e9;
	for (std::vector<Item> *v : { &S.middle, &S.ruled })
		for (Item &m : *v) {
			m.over = std::min(0.9 * m.length, std::max(0.0, m.over));
			least = std::min(least, m.length - m.over);
		}
	S.between.over = std::min(S.between.length + (!S.fills() ? 0.0 : 0.5 * least), std::max(0.0, S.between.over));
	for (Item *e : { &S.start, &S.corner }) e->over = std::min(e->length, std::max(0.0, e->over));
}

// p_wrap: a closed line, its last piece runs on over the first. p_at: where it begins along the row Set::holds is asked about.
inline std::vector<Placed> layout(double p_line, const std::vector<double> &p_corners, const Set &S, bool p_stretch, bool p_wrap = false, double p_at = 0.0) {
	std::vector<Placed> o;
	const size_t MOST = 200000;
	Item first = S.start, last = S.end;
	if (last.id >= 0 && (first.id >= 0 ? first.length : 0.0) + last.length > p_line + 1e-6) last.id = -1; // too short for both
	if (first.id >= 0 && first.length > p_line + 1e-6) first.id = -1;
	const double stop = p_line - (last.id >= 0 ? last.length : 0.0);
	// fills a..b, returns where the next piece begins. p_room: how far the last one may reach beyond b (over it lies the
	// next piece, this long)
	auto fill = [&](double a, double b, double p_room) {
		const double len = b - a;
		if (!S.fills() || len < 0.01) return a;
		const double gap = S.between.id >= 0 ? S.between.length - S.between.over : 0.0;
		std::vector<const Item *> seq; // with rules: which one was chosen for every place
		size_t turn = 0; // of the ones without
		auto choose = [&](double p_from) -> const Item * {
			for (size_t i = 0; i < S.ruled.size(); i++)
				if (S.holds((int)i, p_at + p_from, p_at + p_from + S.ruled[i].length)) return &S.ruled[i];
			if (!S.middle.empty()) return &S.middle[turn++ % S.middle.size()];
			for (size_t i = 0; i < S.ruled.size(); i++) // (the row is only where one of them holds: this is the end of such a part)
				if (S.holds((int)i, p_at + p_from, p_at + std::min(b, p_from + S.ruled[i].length))) return &S.ruled[i];
			return seq.empty() ? &S.ruled[0] : seq.back();
		};
		auto mid = [&](size_t i) -> const Item & { return S.ruled.empty() ? S.middle[i % S.middle.size()] : *seq[i]; };
		auto step = [](const Item &m) { return m.length - m.over; };
		auto tail = [&](const Item &m) { return std::max(0.0, m.over - p_room); }; // of the last one: nothing lies over it
		bool any_flex = false, any_over = false;
		for (const std::vector<Item> *v : { &S.middle, &S.ruled })
			for (const Item &m : *v) {
				any_flex = any_flex || m.flex;
				any_over = any_over || m.over > 0.0;
			}
		const bool stretch = p_stretch && any_flex;
		size_t k = 0;
		double total = 0.0, flex = 0.0;
		while (k < MOST) { // stretched: as many as come closest to the length; else as many as fit
			if (!S.ruled.empty()) seq.push_back(choose(a + total + (k ? gap : 0.0)));
			const Item &m = mid(k);
			const double next = total + (k ? gap : 0.0) + step(m), end = next + tail(m);
			if (stretch ? k > 0 && std::fabs(end - len) > std::fabs(total + tail(mid(k - 1)) - len) + 1e-9 : end > len + 1e-4 * m.length) break;
			total = next;
			flex += m.flex ? step(m) : 0.0;
			k++;
		}
		// what can't be stretched must fit; what can, is never squeezed below a fifth because of it
		auto add_tail = [&](double p_sign) {
			const Item &m = mid(k - 1);
			total += p_sign * tail(m);
			flex += m.flex ? p_sign * tail(m) : 0.0;
		};
		if (k > 0 && any_over) add_tail(1.0);
		while (stretch && k > 1 && len - (total - flex) < 0.2 * flex) {
			if (any_over) add_tail(-1.0);
			k--;
			const Item &m = mid(k);
			total -= gap + step(m);
			flex -= m.flex ? step(m) : 0.0;
			if (any_over) add_tail(1.0);
		}
		if (k == 0) return a;
		if (stretch && k == 1 && flex <= 0.0 && total > len + 1e-6) return a; // keeps its shape and doesn't fit
		const double f = stretch && flex > 0.0 ? (len - (total - flex)) / flex : 1.0;
		double at = a;
		if (stretch && S.ruled.empty() && S.middle.size() == 1 && S.between.id < 0 && !any_over) { // one mesh all along: by its number, not added up (rounding)
			const double l = len / (double)k;
			for (size_t i = 0; i < k; i++) o.push_back({ S.middle[0].id, a + (double)i * l, l, 0 });
			return b;
		}
		for (size_t i = 0; i < k; i++) {
			if (i && S.between.id >= 0) {
				o.push_back({ S.between.id, at, S.between.length, 1 });
				at += gap;
			}
			const Item &m = mid(i);
			const double l = m.flex ? m.length * f : m.length;
			o.push_back({ m.id, at, l, 0 });
			at += m.over > 0.0 ? (m.flex ? step(m) * f : step(m)) : l; // (stretched, the overlap is too: bolts still meet)
		}
		return at;
	};
	double at = 0.0;
	if (first.id >= 0) {
		o.push_back({ first.id, 0.0, first.length, 2 });
		at = first.length - first.over;
	}
	if (S.corner.id >= 0)
		for (double s : p_corners) {
			const double a = s - 0.5 * S.corner.length, b = s + 0.5 * S.corner.length;
			if (a < at - 1e-6 || b > stop + 1e-6) continue; // no room next to the last one: the middles bend round it
			fill(at, a, S.corner.length);
			o.push_back({ S.corner.id, a, S.corner.length, 4 });
			at = b - S.corner.over;
		}
	at = fill(at, stop, last.id >= 0 ? last.length : p_wrap ? (first.id >= 0 ? first.length : 1e9) : 0.0);
	if (last.id >= 0) o.push_back({ last.id, p_stretch || !S.fills() ? stop : at, last.length, 3 }); // right after the last middle
	return o;
}

// ---- pieces that stand on their own, once per part of the path
enum SpotPlace { SPOT_START = 0, SPOT_MIDDLE = 1, SPOT_END = 2, SPOT_BOTH = 3, SPOT_EVERY = 4 };
struct SpotAt {
	double at; // m along the centre line
	bool end; // the one at the end, of SPOT_BOTH
};
// p_from..p_to: the part. SPOT_EVERY: about every p_every metres (p_even: from its start to its end, evenly; else
// exactly, from its start). p_round: the part is a whole closed path, where the end is the start again.
inline std::vector<SpotAt> spots(double p_from, double p_to, int p_place, double p_every, bool p_even, bool p_round) {
	std::vector<SpotAt> o;
	const double l = p_to - p_from;
	if (!(l >= 0.0)) return o;
	if (p_place == SPOT_MIDDLE) o.push_back({ p_from + 0.5 * l, false });
	if (p_place == SPOT_START || p_place == SPOT_BOTH) o.push_back({ p_from, false });
	if (p_place == SPOT_END || p_place == SPOT_BOTH) o.push_back({ p_to, p_place == SPOT_BOTH });
	if (p_place != SPOT_EVERY) return o;
	const double q = std::min(100000.0, l / std::max(0.1, p_every));
	const int n = p_even ? (int)std::llround(q) : (int)std::floor(q + 1e-6);
	if (n == 0) return { { p_from + (p_even ? 0.5 * l : 0.0), false } };
	const double step = p_even ? l / n : p_every;
	for (int i = 0; i <= n; i++)
		if (!p_round || i * step < l - 0.5 * step) o.push_back({ p_from + i * step, false });
	return o;
}

// Where on the line p_cs metres of its centre line are; < 0: that part was cut off, or lies beyond its ends. p_s: arc(p).
inline double find_cs(const std::vector<Pt> &p, const std::vector<double> &p_s, double p_cs) {
	const int n = (int)p.size();
	if (n < 2) return -1.0;
	const bool up = p[(size_t)n - 1].cs > p[0].cs;
	int lo = 0, hi = n - 1; // the last point before it
	if (up ? p_cs < p[0].cs - 1e-6 || p_cs > p[(size_t)hi].cs + 1e-6 : p_cs > p[0].cs + 1e-6 || p_cs < p[(size_t)hi].cs - 1e-6) return -1.0;
	while (hi - lo > 1) {
		const int m = (lo + hi) / 2;
		if (up ? p[(size_t)m].cs <= p_cs : p[(size_t)m].cs >= p_cs) lo = m;
		else hi = m;
	}
	const double d = p[(size_t)hi].cs - p[(size_t)lo].cs;
	return p_s[(size_t)lo] + (p_s[(size_t)hi] - p_s[(size_t)lo]) * (std::fabs(d) > 1e-9 ? std::min(1.0, std::max(0.0, (p_cs - p[(size_t)lo].cs) / d)) : 0.0);
}

// ---- where other paths cross the line
// Another path on the plan: its centre line and half its width.
struct Band {
	std::vector<Pt> p;
	std::vector<float> hw; // per point
	double x0 = 1e30, z0 = 1e30, x1 = -1e30, z1 = -1e30;
	void add(double x, double z, float p_hw) {
		p.push_back({ x, z, 0.f });
		hw.push_back(p_hw);
		x0 = std::min(x0, x - p_hw);
		z0 = std::min(z0, z - p_hw);
		x1 = std::max(x1, x + p_hw);
		z1 = std::max(z1, z + p_hw);
	}
};

// Metres from a point to the nearest band's edge, < 0 = on it (far away: never more than it really is).
inline double band_distance(const std::vector<Band> &p_bands, double x, double z) {
	double best = 1e30;
	for (const Band &b : p_bands) {
		const double ox = std::max(0.0, std::max(b.x0 - x, x - b.x1)), oz = std::max(0.0, std::max(b.z0 - z, z - b.z1)), box = std::hypot(ox, oz);
		if (box >= best) continue;
		if (box > 20.0) {
			best = box;
			continue;
		}
		for (size_t i = 0; i + 1 < b.p.size(); i++) {
			const double dx = b.p[i + 1].x - b.p[i].x, dz = b.p[i + 1].z - b.p[i].z, l2 = dx * dx + dz * dz;
			const double u = l2 > 0.0 ? std::min(1.0, std::max(0.0, ((x - b.p[i].x) * dx + (z - b.p[i].z) * dz) / l2)) : 0.0;
			best = std::min(best, std::hypot(x - b.p[i].x - dx * u, z - b.p[i].z - dz * u) - (b.hw[i] + (b.hw[i + 1] - b.hw[i]) * u));
		}
	}
	return best;
}

struct Gap { // an opening, metres along the line; on a closed line `to` may lie beyond its length (across the seam)
	double from, to;
	bool gate = true; // a road or river crosses here; false: the row just isn't wanted here (stretches)
};

// Openings closer together than p_least become one.
inline void merge_gaps(std::vector<Gap> &r, double p_total, bool p_loop, double p_least) {
	std::sort(r.begin(), r.end(), [](const Gap &a, const Gap &b) { return a.from < b.from; });
	std::vector<Gap> o;
	for (const Gap &g : r) {
		if (!o.empty() && g.from - o.back().to < p_least) {
			o.back().to = std::max(o.back().to, g.to);
			o.back().gate = o.back().gate && g.gate; // (a gate has the row on both sides)
		}
		else o.push_back(g);
	}
	while (p_loop && o.size() > 1 && o[0].from + p_total - o.back().to < p_least) { // across the seam
		o.back().to = std::max(o.back().to, o[0].to + p_total);
		o.back().gate = o.back().gate && o[0].gate;
		o.erase(o.begin());
	}
	if (p_loop && o.size() == 1 && o[0].to - o[0].from > p_total - p_least) o[0] = { 0.0, p_total, o[0].gate };
	r.swap(o);
}

// Where the line (points at most about 0.25 m apart) runs within p_margin metres of a band.
inline std::vector<Gap> find_gaps(const std::vector<Pt> &p, const std::vector<Band> &p_bands, double p_margin, bool p_loop) {
	std::vector<Gap> o;
	if (p.size() < 2 || p_bands.empty()) return o;
	const std::vector<double> s = arc(p);
	auto at = [&](double x, double z) { return band_distance(p_bands, x, z) - p_margin; };
	auto edge = [&](size_t i, bool p_in) { // between points i and i + 1; p_in: i + 1 is inside
		double a = 0.0, b = 1.0;
		for (int k = 0; k < 16; k++) {
			const double u = 0.5 * (a + b);
			const bool in = at(p[i].x + (p[i + 1].x - p[i].x) * u, p[i].z + (p[i + 1].z - p[i].z) * u) < 0.0;
			(in == p_in ? b : a) = u;
		}
		return s[i] + (s[i + 1] - s[i]) * 0.5 * (a + b);
	};
	double d = at(p[0].x, p[0].z), from = 0.0;
	for (size_t i = 0; i + 1 < p.size();) {
		if (d > 1.0) { // nothing that near: on to where it could be (a band may widen along its way too)
			const double far = s[i] + 0.4 * d;
			while (i + 1 < p.size() && s[i + 1] < far) i++;
			if (i + 1 >= p.size()) break;
			d = at(p[i].x, p[i].z);
			if (d > 1.0) {
				i++;
				d = at(p[i].x, p[i].z);
				continue;
			}
		}
		const double e = at(p[i + 1].x, p[i + 1].z);
		if (d >= 0.0 && e < 0.0) from = edge(i, true);
		else if (d < 0.0 && e >= 0.0) o.push_back({ from, edge(i, false) });
		d = e;
		i++;
	}
	if (d < 0.0) o.push_back({ from, s.back() });
	merge_gaps(o, s.back(), p_loop, 0.5);
	return o;
}

// ---- only on some stretches
struct Span { // metres along the centre line; on a closed one `to` may lie beyond its length
	double from, to;
};

// How far inside the nearest span every point is (p_s: its distance along the line), < 0 = outside all of them; at most
// 5 m. It crosses 0 exactly at a span's ends, also when read between the points.
inline std::vector<float> stretch_margin(const std::vector<double> &p_s, std::vector<Span> p_spans, bool p_loop) {
	std::vector<float> o(p_s.size(), -5.f);
	if (p_s.empty()) return o;
	const double total = p_s.back();
	for (Span &q : p_spans) {
		const double l = q.to - q.from;
		if (p_loop && l >= total - 1e-6) return std::vector<float>(p_s.size(), 5.f);
		if (p_loop) q = { q.from - total * std::floor(q.from / total), 0.0 }, q.to = q.from + l;
	}
	if (p_loop)
		for (size_t i = 0, n = p_spans.size(); i < n; i++) p_spans.push_back({ p_spans[i].from - total, p_spans[i].to - total });
	std::sort(p_spans.begin(), p_spans.end(), [](const Span &a, const Span &b) { return a.from < b.from; });
	std::vector<Span> u; // those that touch are one
	for (const Span &q : p_spans) {
		if (!(q.to > q.from)) continue;
		if (!u.empty() && q.from <= u.back().to + 1e-6) u.back().to = std::max(u.back().to, q.to);
		else u.push_back(q);
	}
	for (const Span &q : u) {
		const bool first = !p_loop && q.from <= 1e-6, last = !p_loop && q.to >= total - 1e-6; // (an end of the line is no edge)
		for (size_t i = 0; i < p_s.size(); i++) {
			const double a = first ? 5.0 : p_s[i] - q.from, b = last ? 5.0 : q.to - p_s[i];
			o[i] = std::max(o[i], (float)std::min(5.0, std::min(a, b)));
		}
	}
	return o;
}

// The openings between the stretches (Pt::on), along the line.
inline std::vector<Gap> off_gaps(const std::vector<Pt> &p, bool p_loop) {
	std::vector<Gap> o;
	if (p.size() < 2) return o;
	const std::vector<double> s = arc(p);
	double from = 0.0;
	for (size_t i = 0; i + 1 < p.size(); i++) {
		const float a = p[i].on, b = p[i + 1].on;
		if ((a < 0.f) == (b < 0.f)) continue;
		const double at = s[i] + (s[i + 1] - s[i]) * a / (a - b);
		if (b < 0.f) from = at;
		else o.push_back({ from, at, false });
	}
	if (p.back().on < 0.f) o.push_back({ from, s.back(), false });
	merge_gaps(o, s.back(), p_loop, 0.01);
	return o;
}

// How many degrees the line turns within p_within metres around every point, seen from above in its direction: > 0 to
// the right, < 0 to the left. A hairpin counts as 180 and a full circle as 360. At an open line's ends: what is left of it.
inline std::vector<double> turn_angles(const std::vector<Pt> &p, double p_within, bool p_loop) {
	const int n = (int)p.size(), m = p_loop ? n - 1 : n;
	std::vector<double> o((size_t)n, 0.0);
	if (n < 3) return o;
	const double step = arc(p).back() / (n - 1);
	const int w = std::min(m / 2, std::max(1, (int)std::lround(0.5 * std::max(0.0, p_within) / std::max(1e-6, step))));
	std::vector<double> sum((size_t)(p_loop ? 3 * m : m) + 1, 0.0); // the turns at the points, added up
	for (int i = 0; i + 1 < (int)sum.size(); i++) {
		double t = 0.0;
		if (p_loop || (i > 0 && i + 1 < n)) {
			const Pt &a = p[(size_t)((i + m - 1) % m)], &b = p[(size_t)(i % m)], &c = p[(size_t)((i + 1) % m)];
			const double ax = b.x - a.x, az = b.z - a.z, bx = c.x - b.x, bz = c.z - b.z;
			t = std::atan2(ax * bz - az * bx, ax * bx + az * bz);
		}
		sum[(size_t)i + 1] = sum[(size_t)i] + t;
	}
	for (int i = 0; i < m; i++) { // half of the outermost turns: they are shared with the metres beyond
		const int a = p_loop ? i + m - w : std::max(0, i - w), b = p_loop ? i + m + w : std::min(m - 1, i + w);
		const double whole = sum[(size_t)b + 1] - sum[(size_t)a], first = sum[(size_t)a + 1] - sum[(size_t)a], last = sum[(size_t)b + 1] - sum[(size_t)b];
		o[(size_t)i] = (whole - 0.5 * (first + last)) * 57.29577951308232;
	}
	if (p_loop) o[(size_t)n - 1] = o[0];
	return o;
}

// Where the line bends more tightly than p_radius metres: 1 = its left side is the outside there, -1 = its right side,
// 0 = no bend. Turns of less than 10 degrees in all don't count. Points evenly spaced.
inline std::vector<int> bend_outsides(const std::vector<Pt> &p, double p_radius, bool p_loop) {
	const int n = (int)p.size(), m = p_loop ? n - 1 : n; // (a closed line's last point is its first)
	std::vector<int> o((size_t)n, 0);
	if (n < 3 || !(p_radius > 0.0)) return o;
	const double step = arc(p).back() / (n - 1);
	const int w = std::min(m / 2, std::max(1, (int)std::lround(3.0 / std::max(1e-6, step))));
	std::vector<double> turn((size_t)n, 0.0); // over w points
	for (int i = 0; i < m; i++) {
		if (!p_loop && (i < 1 || i + 1 >= n)) continue;
		const int k = p_loop ? w : std::min(w, std::min(i, n - 1 - i));
		const Pt &a = p[(size_t)((i - k + m) % m)], &b = p[(size_t)i], &c = p[(size_t)(p_loop ? (i + k) % m : i + k)];
		const double ax = b.x - a.x, az = b.z - a.z, bx = c.x - b.x, bz = c.z - b.z;
		turn[i] = std::atan2(ax * bz - az * bx, ax * bx + az * bz) / k;
		if (std::fabs(turn[i]) * p_radius > step) o[i] = turn[i] > 0.0 ? 1 : -1;
	}
	int start = 0; // a run across a closed line's seam is one
	if (p_loop)
		while (start < m && o[start] != 0 && o[start] == o[(start + m - 1) % m]) start++;
	for (int i = 0; i < m;) {
		int e = i;
		double sum = 0.0;
		const int side = o[(start + i) % m];
		for (; e < m && o[(start + e) % m] == side; e++) sum += turn[(start + e) % m];
		if (side != 0 && std::fabs(sum) < 0.1745)
			for (int k = i; k < e; k++) o[(start + k) % m] = 0;
		i = e;
	}
	if (p_loop) o[n - 1] = o[0];
	return o;
}

// A gate with a length of its own: the row comes up to it, whatever the width of the opening. Not at an open line's ends.
inline void fit_gaps(std::vector<Gap> &r, const Item &p_gate, double p_total, bool p_loop) {
	if (p_gate.id < 0 || p_gate.flex || (p_loop && r.size() == 1 && r[0].to - r[0].from >= p_total)) return;
	for (Gap &g : r) {
		if (!g.gate) continue;
		if (!p_loop && (g.from <= 1e-6 || g.to >= p_total - 1e-6)) continue;
		const double c = 0.5 * (g.from + g.to), a = c - 0.5 * p_gate.length, b = c + 0.5 * p_gate.length;
		if (p_loop ? p_gate.length < p_total : a > 0.0 && b < p_total) g = { a, b };
	}
	merge_gaps(r, p_total, p_loop, 0.01);
}

// Where a closed line has to start for layout_open: at an opening, else with a corner's piece, else anywhere.
inline double loop_start(const std::vector<Gap> &p_gaps, const std::vector<double> &p_corners, const Set &S) {
	if (!p_gaps.empty()) return p_gaps[0].from;
	if (!p_corners.empty() && S.corner.id >= 0) return p_corners[0] - 0.5 * S.corner.length;
	return 0.0;
}

// As layout, with openings: every stretch between them is a row with its own start and end, and the gate stands in them.
// A closed line has no start and no end: it begins as loop_start says.
inline std::vector<Placed> layout_open(double p_line, const std::vector<double> &p_corners, const std::vector<Gap> &p_gaps, const Set &S, bool p_stretch, bool p_loop) {
	if (p_gaps.empty()) {
		if (!p_loop) return layout(p_line, p_corners, S, p_stretch);
		Set t = S;
		const bool corner = !p_corners.empty() && S.corner.id >= 0;
		t.start = corner ? S.corner : S.between;
		t.end.id = -1;
		std::vector<double> rest;
		for (double c : p_corners)
			if (!corner || c > S.corner.length) rest.push_back(c);
		std::vector<Placed> o = layout(p_line, rest, t, p_stretch, true);
		if (!o.empty() && o[0].role == 2) o[0].role = corner ? 4 : 1;
		return o;
	}
	std::vector<Placed> o;
	auto row = [&](double a, double b) {
		if (b - a < 0.3) return;
		std::vector<double> c;
		for (double s : p_corners)
			if (s > a && s < b) c.push_back(s - a);
		for (Placed q : layout(b - a, c, S, p_stretch, false, a)) {
			q.from += a;
			o.push_back(q);
		}
	};
	if (!p_loop) row(0.0, p_gaps[0].from);
	for (size_t i = 0; i < p_gaps.size(); i++) {
		const Gap &g = p_gaps[i];
		const bool inside = p_loop ? g.to - g.from < p_line - 1e-6 : g.from > 1e-6 && g.to < p_line - 1e-6;
		if (S.gate.id >= 0 && g.gate && inside) {
			const double l = S.gate.flex ? g.to - g.from : S.gate.length, a = 0.5 * (g.from + g.to - l);
			if (a >= -1e-6 && a + l <= p_line + 1e-6) o.push_back({ S.gate.id, a, l, 5 });
		}
		row(g.to, i + 1 < p_gaps.size() ? p_gaps[i + 1].from : p_line);
	}
	return o;
}

// One surface in the piece's own axes: x = along the line, y = up, z = to the right of the line. `extra` floats per
// vertex (colour, UVs) are carried over, interpolated at the cuts.
struct Surf {
	std::vector<float> pos, nrm, tan; // 3, 3, 4 per vertex; normals and tangents may be empty
	int stride = 0;
	std::vector<float> extra;
	std::vector<int> idx;
	int count() const { return (int)(pos.size() / 3); }
};

struct Piece {
	double from = 0.0; // distance along the line of the piece's start
	double length = 1.0;
	float x0 = 0.f, size = 1.f; // the mesh's start and length along its x axis
	float scale = 1.f; // of the cross-section
	float lift = 0.f; // m up
	bool level = false; // stands at height y instead of following the line's heights
	float y = 0.f;
	double ox = 0.0, oy = 0.0, oz = 0.0; // subtracted from the positions
};

// Bends one piece along the line and appends it to r_out (which must have the same stride and arrays).
inline void bend(const Surf &m, const Line &l, const Piece &c, Surf &r_out) {
	if (l.seg.empty() || !(c.size > 0.f) || !(c.length > 0.0)) return;
	const double k = c.length / c.size; // stretch along the line
	const double EPS = 5e-4; // m: thinner slivers are not cut off
	const bool has_n = !m.nrm.empty(), has_t = !m.tan.empty();
	std::vector<double> at(m.count());
	for (int i = 0; i < m.count(); i++) at[i] = c.from + (m.pos[(size_t)i * 3] - c.x0) * k;

	struct Cut { // a vertex on the edge a-b (a < b) where the line's point `node` is; b < 0: the vertex a itself
		int a, b, node;
	};
	struct Key {
		uint64_t ab, ns;
		bool operator==(const Key &o) const { return ab == o.ab && ns == o.ns; }
	};
	struct Hash {
		size_t operator()(const Key &q) const { return (size_t)((q.ab * 0x9E3779B97F4A7C15ull) ^ (q.ns * 0xC2B2AE3D27D4EB4Full)); }
	};
	std::unordered_map<Key, int, Hash> made;
	made.reserve((size_t)m.count() * 2);

	auto emit = [&](const Cut &v, int p_seg) -> int {
		const Key key{ ((uint64_t)(uint32_t)v.a << 32) | (uint32_t)v.b, ((uint64_t)(uint32_t)v.node << 32) | (uint32_t)p_seg };
		const auto it = made.find(key);
		if (it != made.end()) return it->second;
		const int ia = v.a, ib = v.b < 0 ? v.a : v.b;
		const float t = v.b < 0 ? 0.f : (float)((l.s[v.node] - at[ia]) / (at[ib] - at[ia]));
		auto mix = [&](const std::vector<float> &p, int p_n, int p_i) {
			const float a = p[(size_t)ia * p_n + p_i], b = p[(size_t)ib * p_n + p_i];
			return a + (b - a) * t;
		};
		const Line::Seg &g = l.seg[p_seg];
		const double s = v.b < 0 ? at[ia] : l.s[v.node];
		const double w = s - l.s[p_seg], u = w / (l.s[p_seg + 1] - l.s[p_seg]);
		const double z = (double)mix(m.pos, 3, 2) * c.scale;
		const double px = l.p[p_seg].x + g.fx * w + (g.mx0 + (g.mx1 - g.mx0) * u) * z;
		const double pz = l.p[p_seg].z + g.fz * w + (g.mz0 + (g.mz1 - g.mz0) * u) * z;
		const double py = (c.level ? (double)c.y : l.p[p_seg].y + g.slope * w) + (double)mix(m.pos, 3, 1) * c.scale + c.lift;
		r_out.pos.push_back((float)(px - c.ox));
		r_out.pos.push_back((float)(py - c.oy));
		r_out.pos.push_back((float)(pz - c.oz));
		if (has_n || has_t) {
			const float q = (float)std::min(1.0, std::max(0.0, u));
			float fx = (float)(g.ax + (g.bx - g.ax) * q), fz = (float)(g.az + (g.bz - g.az) * q);
			const float fl = std::max(1e-6f, std::hypot(fx, fz));
			fx /= fl;
			fz /= fl;
			const float slope = c.level ? 0.f : g.sa + (g.sb - g.sa) * q;
			auto put = [&](std::vector<float> &r, float a, float y, float r_) { // along, up, right
				const float x = fx * a - fz * r_, zz = fz * a + fx * r_;
				const float len = std::max(1e-12f, std::sqrt(x * x + y * y + zz * zz));
				r.push_back(x / len);
				r.push_back(y / len);
				r.push_back(zz / len);
			};
			if (has_n) { // inverse transpose of the stretch and the slope's shear
				const float ny = mix(m.nrm, 3, 1) / c.scale;
				put(r_out.nrm, mix(m.nrm, 3, 0) / (float)k - slope * ny, ny, mix(m.nrm, 3, 2) / c.scale);
			}
			if (has_t) {
				const float ta = mix(m.tan, 4, 0) * (float)k;
				put(r_out.tan, ta, mix(m.tan, 4, 1) * c.scale + slope * ta, mix(m.tan, 4, 2) * c.scale);
				r_out.tan.push_back(m.tan[(size_t)ia * 4 + 3]);
			}
		}
		for (int e = 0; e < m.stride; e++) r_out.extra.push_back(mix(m.extra, m.stride, e));
		const int id = r_out.count() - 1;
		made[key] = id;
		return id;
	};

	const double mid = c.from + 0.5 * c.length;
	std::vector<Cut> poly, next;
	for (size_t f = 0; f + 2 < m.idx.size(); f += 3) {
		const int i0 = m.idx[f], i1 = m.idx[f + 1], i2 = m.idx[f + 2];
		const double lo = std::min(at[i0], std::min(at[i1], at[i2])), hi = std::max(at[i0], std::max(at[i1], at[i2]));
		int a, b;
		if (hi - lo <= 2.0 * EPS) a = b = l.segment_at(0.5 * (lo + hi) + (lo < mid ? EPS : -EPS)); // an end face belongs to its piece's side
		else {
			a = l.segment_at(lo + EPS);
			b = l.segment_at(hi - EPS);
		}
		for (int s = a; s <= b; s++) {
			poly = { { i0, -1, 0 }, { i1, -1, 0 }, { i2, -1, 0 } };
			for (int side = 0; side < 2 && a != b; side++) { // keep what lies after this segment's start, then before its end
				if (side == 0 ? s == a : s == b) continue;
				const int node = side == 0 ? s : s + 1;
				auto pos_of = [&](const Cut &v) { return v.b < 0 ? at[v.a] : l.s[v.node]; };
				auto inside = [&](const Cut &v) { return side == 0 ? pos_of(v) >= l.s[node] - EPS : pos_of(v) <= l.s[node] + EPS; };
				next.clear();
				for (size_t i = 0; i < poly.size(); i++) {
					const Cut &p = poly[i], &q = poly[(i + 1) % poly.size()];
					const bool ip = inside(p), iq = inside(q);
					if (ip) next.push_back(p);
					if (ip == iq || std::fabs(pos_of(ip ? p : q) - l.s[node]) <= EPS) continue; // (its inner end is on the cut already)
					// the original edge both lie on: a vertex made by the first cut is on one that reaches the other
					int ea = p.a, eb = q.a;
					if (p.b >= 0) {
						ea = p.a;
						eb = p.b;
					} else if (q.b >= 0) {
						ea = q.a;
						eb = q.b;
					}
					next.push_back({ std::min(ea, eb), std::max(ea, eb), node });
				}
				poly.swap(next);
				if (poly.size() < 3) break;
			}
			if (poly.size() < 3) continue;
			const int first = emit(poly[0], s);
			int prev = emit(poly[1], s);
			for (size_t i = 2; i < poly.size(); i++) {
				const int cur = emit(poly[i], s);
				r_out.idx.push_back(first);
				r_out.idx.push_back(prev);
				r_out.idx.push_back(cur);
				prev = cur;
			}
		}
	}
}

// Places one piece as it is, without bending it: it stands upright at height c.y, with the middle of its length on
// p_x, p_z and its length along p_fx, p_fz (a unit vector).
inline void place(const Surf &m, const Piece &c, double p_x, double p_z, double p_fx, double p_fz, Surf &r_out) {
	if (!(c.size > 0.f)) return;
	const double k = c.length / c.size, half = c.x0 + 0.5 * c.size;
	const int first = r_out.count();
	auto turn = [&](std::vector<float> &r, double a, double y, double z) { // a direction
		const double l = std::max(1e-12, std::sqrt(a * a + y * y + z * z));
		r.push_back((float)((p_fx * a - p_fz * z) / l));
		r.push_back((float)(y / l));
		r.push_back((float)((p_fz * a + p_fx * z) / l));
	};
	for (size_t i = 0; i < (size_t)m.count(); i++) {
		const double a = (m.pos[i * 3] - half) * k, z = (double)m.pos[i * 3 + 2] * c.scale;
		r_out.pos.push_back((float)(p_x + p_fx * a - p_fz * z - c.ox));
		r_out.pos.push_back((float)((double)c.y + (double)m.pos[i * 3 + 1] * c.scale + c.lift - c.oy));
		r_out.pos.push_back((float)(p_z + p_fz * a + p_fx * z - c.oz));
		if (!m.nrm.empty()) turn(r_out.nrm, m.nrm[i * 3] / k, m.nrm[i * 3 + 1] / c.scale, m.nrm[i * 3 + 2] / c.scale);
		if (!m.tan.empty()) {
			turn(r_out.tan, m.tan[i * 4] * k, m.tan[i * 4 + 1] * c.scale, m.tan[i * 4 + 2] * c.scale);
			r_out.tan.push_back(m.tan[i * 4 + 3]);
		}
	}
	r_out.extra.insert(r_out.extra.end(), m.extra.begin(), m.extra.end());
	for (int i : m.idx) r_out.idx.push_back(first + i);
}

// The surface turned round the upright axis through its origin (radians, counter-clockwise seen from above).
inline Surf rotated(const Surf &m, double p_angle) {
	Surf o = m;
	const double c = std::cos(p_angle), s = std::sin(p_angle);
	auto turn = [&](std::vector<float> &v, size_t p_stride) {
		for (size_t i = 0; i + 2 < v.size(); i += p_stride) {
			const double x = v[i], z = v[i + 2];
			v[i] = (float)(x * c + z * s);
			v[i + 2] = (float)(z * c - x * s);
		}
	};
	turn(o.pos, 3);
	turn(o.nrm, 3);
	turn(o.tan, 4);
	return o;
}

// The surface seen in a mirror across its length: x runs the other way between p_lo and p_hi.
inline Surf mirrored(const Surf &m, float p_lo, float p_hi) {
	Surf o = m;
	for (size_t i = 0; i < o.pos.size(); i += 3) o.pos[i] = p_lo + p_hi - o.pos[i];
	for (size_t i = 0; i < o.nrm.size(); i += 3) o.nrm[i] = -o.nrm[i];
	for (size_t i = 0; i < o.tan.size(); i += 4) {
		o.tan[i] = -o.tan[i];
		o.tan[i + 3] = -o.tan[i + 3];
	}
	for (size_t i = 0; i + 2 < o.idx.size(); i += 3) std::swap(o.idx[i + 1], o.idx[i + 2]); // (faces still point outward)
	return o;
}

} // namespace bent
} // namespace sc
