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
#include <unordered_map>
#include <vector>

namespace sc {
namespace bent {

struct Pt {
	double x = 0, z = 0; // ground plan
	float y = 0.f; // height
};

// The line p_d metres to the left of a centre line (one value per sample, < 0 = right), seen in its direction with Y up.
// The outside of a sharp corner is rounded; the loops an offset line makes on the inside of a bend tighter than the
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
	auto add = [&](int i, double a) { o.push_back({ c[i].x + std::sin(a) * d[i], c[i].z - std::cos(a) * d[i], c[i].y }); };
	const double PI2 = 6.283185307179586;
	for (int i = 0; i < n; i++) {
		if (i == 0 || i == n - 1) {
			add(i, angle(i == 0 ? 0 : n - 2));
			continue;
		}
		const double a = angle(i - 1);
		double turn = angle(i) - a;
		turn -= PI2 * std::round(turn / PI2);
		const int steps = (int)std::ceil(std::fabs(turn) / 0.175); // about 10 degrees
		if (steps <= 1) add(i, a + 0.5 * turn);
		else
			for (int k = 0; k <= steps; k++) add(i, a + turn * k / steps);
	}
	// the inside of tight bends: a loop no longer than a few offsets collapses to its crossing
	const double reach = 4.0 * dmax + 2.0;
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
			hit = j; // the last crossing in reach: nested loops go too
			at = { a.x + rx * t, a.z + rz * t, (float)(a.y + (b.y - a.y) * t) };
		}
		if (hit) {
			o[hit] = at; // go on from the crossing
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
				const double u = (double)j / k;
				o.push_back({ a.x + (b.x - a.x) * u, a.z + (b.z - a.z) * u, (float)(a.y + (b.y - a.y) * u) });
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

// Heights averaged over p_window metres along the line (a straight slope stays as it is, also at the ends).
inline void smooth_heights(std::vector<Pt> &r_p, double p_window) {
	const int n = (int)r_p.size();
	if (n < 3 || p_window <= 0.0) return;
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
	std::vector<std::pair<int, int>> todo = { { 0, n - 1 } };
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

// p_reach: how far the mesh reaches to the sides of the line (m).
inline Line make_line(const std::vector<Pt> &p_points, double p_reach) {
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
	for (int i = 1; i < n; i++) {
		Line::Seg &a = l.seg[i - 1], &b = l.seg[i];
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

} // namespace bent
} // namespace sc
