// L1 auto LOD: the engine-independent part. Octahedral impostor views, the camera of each view, LOD switch distances
// from screen error, and which simplified index list of each surface makes up each LOD level.
// The impostor shader (addons/terrain3d_scatter/materials/impostor_v2.gdshader) repeats oct_encode, oct_decode and
// frame_basis in GLSL: keep them in step.
#pragma once

#include <algorithm>
#include <cmath>
#include <vector>

namespace sc {

struct V3 {
	float x = 0.f, y = 0.f, z = 0.f;
};
inline V3 v3(float x, float y, float z) { return { x, y, z }; }
inline float dot(const V3 &a, const V3 &b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline V3 cross(const V3 &a, const V3 &b) { return { a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x }; }
inline V3 normalized(const V3 &a) {
	const float l = std::sqrt(dot(a, a));
	return l > 1e-20f ? V3{ a.x / l, a.y / l, a.z / l } : V3{ 0.f, 1.f, 0.f };
}

// A unit direction to [-1, 1]^2 and back. Full sphere: octahedral with +Y up. Hemisphere (y >= 0 only): the upper
// half of the octahedron rotated 45 degrees, so the whole square is used (twice the views per direction).
inline void oct_encode(const V3 &p_n, bool p_hemi, float &r_u, float &r_v) {
	const float s = std::fabs(p_n.x) + std::fabs(p_n.y) + std::fabs(p_n.z);
	float px = p_n.x / s, pz = p_n.z / s;
	if (p_hemi) {
		r_u = px + pz;
		r_v = px - pz;
		return;
	}
	if (p_n.y < 0.f) {
		const float ox = px, oz = pz;
		px = (1.f - std::fabs(oz)) * (ox >= 0.f ? 1.f : -1.f);
		pz = (1.f - std::fabs(ox)) * (oz >= 0.f ? 1.f : -1.f);
	}
	r_u = px;
	r_v = pz;
}
inline V3 oct_decode(float p_u, float p_v, bool p_hemi) {
	float px = p_u, pz = p_v;
	if (p_hemi) {
		px = 0.5f * (p_u + p_v);
		pz = 0.5f * (p_u - p_v);
	}
	V3 n{ px, 1.f - std::fabs(px) - std::fabs(pz), pz };
	if (n.y < 0.f) {
		if (p_hemi) n.y = 0.f; // corners of the hemisphere square: on the horizon
		else {
			const float t = -n.y;
			n.x += n.x >= 0.f ? -t : t;
			n.z += n.z >= 0.f ? -t : t;
		}
	}
	return normalized(n);
}

// The direction of view (i, j) of an n x n grid: the direction from the object's centre toward that view's camera.
inline V3 view_direction(int p_i, int p_j, int p_n, bool p_hemi) {
	return oct_decode((p_i + 0.5f) / p_n * 2.f - 1.f, (p_j + 0.5f) / p_n * 2.f - 1.f, p_hemi);
}

// The camera basis of a view along p_dir (camera at centre + p_dir * distance, looking at the centre), the same as
// Godot's look_at: z = p_dir, x = up x z, y = z x x. Up is +Y, or -Z when looking almost straight down or up.
inline void frame_basis(const V3 &p_dir, V3 &r_x, V3 &r_y) {
	const V3 up = std::fabs(p_dir.y) > 0.999f ? V3{ 0.f, 0.f, -1.f } : V3{ 0.f, 1.f, 0.f };
	r_x = normalized(cross(up, p_dir));
	r_y = cross(p_dir, r_x);
}

// I1 depth-corrected blending. Each view stores the depth of its visible surface, z = dot(s - centre, d) / radius
// (-1..1, toward that view's camera positive). A card point p seen along v (toward the camera) is first slid along
// the line of sight onto the view's plane (frame_uv in the shader); the surface it really shows lies z * radius further
// along v, which moves its place in the view by z * parallax_step(v, d). The shader does this with the depth read at
// the plane's point, twice (parallax mapping). Returns the step in view uv units (uv = (x, -y) / (2 radius) + 0.5).
inline void parallax_step(const V3 &p_v, const V3 &p_d, float &r_du, float &r_dv) {
	V3 x, y;
	frame_basis(p_d, x, y);
	float vd = dot(p_v, p_d);
	vd = std::fabs(vd) > 1e-3f ? vd : 1e-3f;
	r_du = dot(p_v, x) / (2.f * vd);
	r_dv = -dot(p_v, y) / (2.f * vd);
}

// I1 depth bake: Godot's depth fog gives fog = smoothstep(begin, end, distance to the camera) (curve 1, density 1);
// with a black object the rendered value is the fog. Back to the distance.
inline float fog_to_distance(float p_fog, float p_begin, float p_end) {
	const float s = std::min(1.f, std::max(0.f, p_fog));
	const float t = 0.5f - std::sin(std::asin(1.f - 2.f * s) / 3.f); // inverse of 3t^2 - 2t^3
	return p_begin + t * (p_end - p_begin);
}

// I2 supersampled bake: one view rendered p_s times larger (RGBA floats, alpha 0..1) to p_f x p_f texels. Alpha is the
// covered share of each texel (soft edges and partial leaves instead of all-or-nothing pixels); colour and the other
// channels are averaged over the covered part only (so empty background doesn't darken edges). p_channels: 4 (RGBA).
inline void downsample_view(const float *p_hi, int p_f, int p_s, float *r_out) {
	const int W = p_f * p_s;
	for (int y = 0; y < p_f; y++)
		for (int x = 0; x < p_f; x++) {
			float a = 0.f, c[3] = { 0.f, 0.f, 0.f };
			for (int sy = 0; sy < p_s; sy++)
				for (int sx = 0; sx < p_s; sx++) {
					const float *q = p_hi + ((size_t)(y * p_s + sy) * W + (x * p_s + sx)) * 4;
					a += q[3];
					for (int k = 0; k < 3; k++) c[k] += q[k] * q[3];
				}
			float *o = r_out + ((size_t)y * p_f + x) * 4;
			for (int k = 0; k < 3; k++) o[k] = a > 0.f ? c[k] / a : 0.f;
			o[3] = a / (float)(p_s * p_s);
		}
}

// I1: empty texels of a view take the value of the nearest covered one (8-neighbour flood), so depth stays continuous
// across the silhouette and the edge moves with the surface next to it. Nothing covered: left as it is.
inline void fill_from_nearest(std::vector<float> &r_val, const std::vector<uint8_t> &p_covered, int p_w, int p_h) {
	std::vector<int> queue;
	std::vector<uint8_t> seen(p_covered);
	queue.reserve(r_val.size());
	for (int i = 0; i < p_w * p_h; i++)
		if (seen[i]) queue.push_back(i);
	for (size_t head = 0; head < queue.size(); head++) {
		const int i = queue[head], x = i % p_w, y = i / p_w;
		for (int dy = -1; dy <= 1; dy++)
			for (int dx = -1; dx <= 1; dx++) {
				const int nx = x + dx, ny = y + dy;
				if (nx < 0 || ny < 0 || nx >= p_w || ny >= p_h) continue;
				const int n = ny * p_w + nx;
				if (seen[n]) continue;
				seen[n] = 1;
				r_val[n] = r_val[i];
				queue.push_back(n);
			}
	}
}

// I2 alpha-tested mipmaps keep their coverage (Castaño, "Computing Alpha Mipmaps"): averaging alpha down the mip
// chain lowers it below the cut-out threshold, so distant foliage thins out and turns see-through. Each smaller level's
// alpha is scaled so the share of texels at or above p_cut matches the full-size level, per view of the atlas while a
// view is still at least a texel, then per level. p_levels[k]: level k's RGBA8 texels (square, p_sizes[k] wide).
inline float coverage(const uint8_t *p_rgba, int p_w, int p_x0, int p_y0, int p_x1, int p_y1, float p_scale, float p_cut) {
	int in = 0, n = 0;
	for (int y = p_y0; y < p_y1; y++)
		for (int x = p_x0; x < p_x1; x++, n++) in += std::min(255.f, p_rgba[((size_t)y * p_w + x) * 4 + 3] * p_scale) >= p_cut * 255.f;
	return n ? (float)in / (float)n : 0.f;
}
inline void keep_alpha_coverage(const std::vector<uint8_t *> &p_levels, const std::vector<int> &p_sizes, int p_views, float p_cut) {
	if (p_levels.empty()) return;
	const int W0 = p_sizes[0];
	auto tile = [&](int w, int t) { return (int)std::lround((double)t * w / p_views); }; // texel bounds of view t of a level
	std::vector<float> target((size_t)p_views * p_views + 1);
	for (int j = 0; j < p_views; j++)
		for (int i = 0; i < p_views; i++)
			target[(size_t)j * p_views + i] = coverage(p_levels[0], W0, tile(W0, i), tile(W0, j), tile(W0, i + 1), tile(W0, j + 1), 1.f, p_cut);
	target.back() = coverage(p_levels[0], W0, 0, 0, W0, W0, 1.f, p_cut);
	for (size_t k = 1; k < p_levels.size(); k++) {
		const int w = p_sizes[k];
		const bool per_view = w >= p_views;
		for (int t = 0; t < (per_view ? p_views * p_views : 1); t++) {
			const int i = t % p_views, j = t / p_views;
			const int x0 = per_view ? tile(w, i) : 0, y0 = per_view ? tile(w, j) : 0;
			const int x1 = per_view ? tile(w, i + 1) : w, y1 = per_view ? tile(w, j + 1) : w;
			const float want = per_view ? target[t] : target.back();
			if (x1 <= x0 || y1 <= y0 || want <= 0.f) continue;
			float lo = 0.f, hi = 16.f; // the scale that gives the wanted coverage (coverage grows with the scale)
			for (int it = 0; it < 14; it++) {
				const float mid = 0.5f * (lo + hi);
				(coverage(p_levels[k], w, x0, y0, x1, y1, mid, p_cut) < want ? lo : hi) = mid;
			}
			const float s = hi;
			for (int y = y0; y < y1; y++)
				for (int x = x0; x < x1; x++) {
					uint8_t &a = p_levels[k][((size_t)y * w + x) * 4 + 3];
					a = (uint8_t)std::min(255.f, std::round(a * s));
				}
		}
	}
}

// Distance (m) at which geometry that is p_error metres off shows at most p_pixels pixels of error, on a screen
// p_screen_height pixels high with a vertical field of view of p_fov radians.
inline float lod_switch_distance(float p_error, float p_pixels, float p_screen_height = 1080.f, float p_fov = 1.3089969f) {
	return p_error * p_screen_height / (2.f * std::tan(0.5f * p_fov) * std::max(1e-3f, p_pixels));
}

// One simplified index list of a surface: its geometric error (m) and size.
struct LodStep {
	float error = 0.f;
	int indices = 0;
};
// A LOD level: which step each surface uses (-1 = the full surface), its error and its index count.
struct LodLevel {
	std::vector<int> pick;
	float error = 0.f;
	int indices = 0;
};

// Up to p_levels levels below the full mesh, by error: for each error bound (every step's error, from the smallest),
// every surface takes its most simplified step within it; a bound whose level saves at least a fifth over the level
// before becomes the next level. So each level is the fewest triangles for its error, and the surfaces that are cheap
// to reduce go first: L3 a tree's leaves are thinned while the trunk, whose first step loses branches, stays whole.
// p_full: index count of each surface; p_steps: its simplified lists, from least to most simplified.
inline std::vector<LodLevel> pick_lod_levels(const std::vector<int> &p_full, const std::vector<std::vector<LodStep>> &p_steps, int p_levels) {
	std::vector<LodLevel> out;
	const size_t n = p_full.size();
	int prev = 0;
	for (int c : p_full) prev += c;
	std::vector<float> bounds;
	for (size_t s = 0; s < n && s < p_steps.size(); s++)
		for (const LodStep &st : p_steps[s]) bounds.push_back(st.error);
	std::sort(bounds.begin(), bounds.end());
	bounds.erase(std::unique(bounds.begin(), bounds.end()), bounds.end());
	for (float e : bounds) {
		if ((int)out.size() >= p_levels) break;
		LodLevel L;
		for (size_t s = 0; s < n; s++) { // its most simplified step whose steps up to it are all within e
			int pick = -1;
			const std::vector<LodStep> &st = s < p_steps.size() ? p_steps[s] : std::vector<LodStep>();
			while (pick + 1 < (int)st.size() && st[pick + 1].error <= e) pick++;
			if (pick >= 0 && st[pick].indices >= p_full[s]) pick = -1;
			L.pick.push_back(pick);
			L.indices += pick < 0 ? p_full[s] : st[pick].indices;
			L.error = std::max(L.error, pick < 0 ? 0.f : st[pick].error);
		}
		if (L.indices > 0.8f * prev) continue;
		prev = L.indices;
		out.push_back(L);
	}
	return out;
}

} // namespace sc
