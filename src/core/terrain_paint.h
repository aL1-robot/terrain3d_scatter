// D2 paint through F1: non-destructive ground textures. Engine-free, unit-tested in tests/core_test.cpp.
//
// Terrain3D's control map holds one packed word per pixel (base texture, overlay texture, blend, ...). A node that paints
// a pixel remembers the word it found there ("original") and the word it wrote. Later:
//   - the pixel still holds what the node wrote: the node may change or remove its paint (restoring the original);
//   - the pixel holds something else: you painted over it by hand. Your paint wins and becomes the new original.
// Only the overlay texture and the blend are changed, so your base texture stays and the paint fades into it.
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <map>
#include <string>
#include <utility>
#include <vector>

namespace sc {

namespace ctl {
constexpr uint32_t OVERLAY_MASK = 0x1Fu << 22;
constexpr uint32_t BLEND_MASK = 0xFFu << 14;
inline int overlay(uint32_t c) { return (int)((c >> 22) & 0x1F); }
inline int blend(uint32_t c) { return (int)((c >> 14) & 0xFF); }
// p_base with overlay p_tex at p_blend (0..1). Painting the overlay that is already there keeps the stronger blend.
// An overlay equal to the base gets blend 0: Terrain3D's shader draws the base only below full blend and the overlay
// only when it differs from the base, so base == overlay at 255 has no texture at all and renders black.
inline uint32_t compose(uint32_t p_base, int p_tex, float p_blend) {
	int b = (int)std::lround(std::min(1.f, std::max(0.f, p_blend)) * 255.f);
	if (overlay(p_base) == p_tex) b = std::max(b, blend(p_base));
	if ((int)((p_base >> 27) & 0x1F) == (p_tex & 0x1F)) b = 0;
	return (p_base & ~(OVERLAY_MASK | BLEND_MASK)) | ((uint32_t)(p_tex & 0x1F) << 22) | ((uint32_t)b << 14);
}
// The autoshader (bit 0) replaces a pixel's textures with its own, so paint would never show there. A painted pixel
// leaves the autoshader: its base becomes p_tex (the autoshader texture that dominates at that spot, so it looks the
// same), then the paint goes on top. The original word is kept, so removing the paint gives the autoshader back.
constexpr uint32_t AUTO_BIT = 0x1u;
constexpr uint32_t BASE_MASK = 0x1Fu << 27;
inline bool is_auto(uint32_t c) { return (c & AUTO_BIT) != 0; }
inline uint32_t deauto(uint32_t p_word, int p_tex) {
	const uint32_t t = (uint32_t)(p_tex & 0x1F);
	return (p_word & ~(AUTO_BIT | BASE_MASK | OVERLAY_MASK | BLEND_MASK)) | (t << 27) | (t << 22);
}
// What the autoshader shows: blend toward its overlay texture on flat, low ground (Terrain3D's auto_shader.glsl).
inline int auto_dominant(float p_normal_y, float p_height, float p_auto_slope, float p_height_reduction, int p_base_tex, int p_overlay_tex) {
	float b = p_auto_slope * 2.f * (p_normal_y - 1.f) + 1.f - p_height_reduction * 0.01f * p_height;
	b = std::min(1.f, std::max(0.f, b));
	return b >= 0.5f ? p_overlay_tex : p_base_tex;
}
} // namespace ctl

// River wetness on a colour map word (Terrain3D: RGB multiplies the albedo, sRGB; alpha is a roughness offset,
// 0.5 = none, roughness += 2 x (alpha - 0.5)). p_w 0..1. Wet ground is darker, since water fills the pores and less
// light comes back out (soil about 0.6 x its dry albedo, linear), and glossier: a water film brings a dry 0.9
// roughness down to about 0.35. A word already wetter or darker than that keeps its value.
inline uint32_t wet_color(uint32_t p_c, float p_w) {
	p_w = std::min(1.f, std::max(0.f, p_w));
	if (p_w <= 0.f) return p_c;
	const float dark = std::pow(1.f - 0.4f * p_w, 1.f / 2.2f); // linear darkening, applied to sRGB bytes
	uint32_t out = 0;
	for (int s = 0; s < 24; s += 8) out |= (uint32_t)std::lround((float)((p_c >> s) & 255u) * dark) << s;
	const float a = (float)(p_c >> 24), wet_a = 0.22f * 255.f;
	const float na = a > wet_a ? a + (wet_a - a) * p_w : a;
	return out | ((uint32_t)std::lround(na) << 24);
}

struct PaintCell {
	static constexpr int PIXELS = 32 * 32;
	std::vector<uint32_t> orig, written;
	std::vector<uint8_t> on;
	PaintCell() : orig(PIXELS, 0), written(PIXELS, 0), on(PIXELS, 0) {}
	bool any() const {
		for (uint8_t v : on)
			if (v) return true;
		return false;
	}
};

struct PaintStore {
	static constexpr int N = 32;
	static constexpr int PIXELS = N * N;
	std::map<std::pair<int, int>, PaintCell> cells;

	bool empty() const { return cells.empty(); }
	const PaintCell *find(int cx, int cz) const {
		auto it = cells.find({ cx, cz });
		return it == cells.end() ? nullptr : &it->second;
	}

	// The word apply_cell paints over at pixel k of cell (cx, cz) whose control word is now p_cur: the original under
	// this node's own paint (the pixel still holds what the node wrote), else p_cur itself. Callers that decide per pixel
	// from the ground underneath (is it autoshaded?) must look at this, not at p_cur: once painted, p_cur has left the
	// autoshader while the original it is repainted over has not.
	uint32_t base_word(int cx, int cz, int k, uint32_t p_cur) const {
		const PaintCell *c = find(cx, cz);
		return (c && c->on[k] && p_cur == c->written[k]) ? c->orig[k] : p_cur;
	}

	// Applies new paint to one cell. r_cur: the cell's 32 x 32 control words as they are now (changed in place).
	// p_tex: texture per pixel (-1 = no paint), p_blend 0..1. p_auto_base (may be null): per pixel, the texture an
	// autoshaded pixel gets as its base when it is painted (-1 = leave it). p_mask / p_bits (may be null, E1): per pixel,
	// fields a sculpt area sets under that paint. Returns true when a word changed.
	bool apply_cell(int cx, int cz, uint32_t *r_cur, const int *p_tex, const float *p_blend, const int *p_auto_base = nullptr,
			const uint32_t *p_mask = nullptr, const uint32_t *p_bits = nullptr) {
		auto it = cells.find({ cx, cz });
		PaintCell *c = it == cells.end() ? nullptr : &it->second;
		bool changed = false;
		for (int k = 0; k < PIXELS; k++) {
			const bool tex = p_tex && p_tex[k] >= 0;
			const bool want = tex || (p_mask && p_mask[k]);
			bool had = c && c->on[k];
			uint32_t base = r_cur[k];
			if (had) {
				if (r_cur[k] == c->written[k]) base = c->orig[k];
				else { // painted over by hand: that is the new original, and the node lets go of it
					c->on[k] = 0;
					had = false;
				}
			}
			if (want) {
				uint32_t under = p_mask ? (base & ~p_mask[k]) | (p_bits[k] & p_mask[k]) : base;
				if (tex && p_auto_base && ctl::is_auto(under) && p_auto_base[k] >= 0) under = ctl::deauto(under, p_auto_base[k]);
				const uint32_t v = tex ? ctl::compose(under, p_tex[k], p_blend[k]) : under;
				if (!c) {
					c = &cells[{ cx, cz }];
				}
				if (!had) c->orig[k] = base;
				c->written[k] = v;
				c->on[k] = 1;
				if (r_cur[k] != v) {
					r_cur[k] = v;
					changed = true;
				}
			} else if (had) {
				c->on[k] = 0;
				if (r_cur[k] != base) {
					r_cur[k] = base;
					changed = true;
				}
			}
		}
		if (c && !c->any()) cells.erase({ cx, cz });
		return changed;
	}

	// E1: whole words per pixel (the colour map of sculpt areas). p_on[k] = 0: no change here, what was written before is
	// taken back. p_touch (may be null): only pixels with a non-zero entry are looked at (live painting). p_wet (may be
	// null): river wetness per pixel (0..255), laid over the word (wet_color).
	bool apply_values(int cx, int cz, uint32_t *r_cur, const uint8_t *p_on, const uint32_t *p_val, const uint8_t *p_touch = nullptr, const uint8_t *p_wet = nullptr) {
		auto it = cells.find({ cx, cz });
		PaintCell *c = it == cells.end() ? nullptr : &it->second;
		bool changed = false;
		for (int k = 0; k < PIXELS; k++) {
			if (p_touch && !p_touch[k]) continue;
			const bool had = c && c->on[k] && r_cur[k] == c->written[k];
			const uint32_t base = had ? c->orig[k] : r_cur[k];
			uint32_t v = base;
			const bool val = p_on && p_on[k], wet = p_wet && p_wet[k];
			if (val || wet) {
				if (val) v = p_val[k];
				if (wet) v = wet_color(v, p_wet[k] / 255.f);
				if (!c) c = &cells[{ cx, cz }];
				c->orig[k] = base;
				c->written[k] = v;
				c->on[k] = 1;
			} else if (c) {
				c->on[k] = 0;
			}
			if (r_cur[k] != v) {
				r_cur[k] = v;
				changed = true;
			}
		}
		if (c && !c->any()) cells.erase({ cx, cz });
		return changed;
	}

	// The words the region would hold without this node's paint (pixels painted over by hand stay as they are).
	void restore_into_region(int p_rx, int p_rz, int p_region_size, uint32_t *r_c) const {
		if (cells.empty() || p_region_size % N != 0) return;
		const int per = p_region_size / N;
		const int c0x = p_rx * per, c0z = p_rz * per;
		for (auto it = cells.lower_bound({ c0x, -2147483647 - 1 }); it != cells.end() && it->first.first < c0x + per; ++it) {
			const int cz = it->first.second;
			if (cz < c0z || cz >= c0z + per) continue;
			const int ox = (it->first.first - c0x) * N, oz = (cz - c0z) * N;
			const PaintCell &pc = it->second;
			for (int j = 0; j < N; j++)
				for (int i = 0; i < N; i++) {
					const int k = j * N + i;
					if (!pc.on[k]) continue;
					uint32_t &w = r_c[(size_t)(oz + j) * p_region_size + ox + i];
					if (w == pc.written[k]) w = pc.orig[k];
				}
		}
	}

	// Binary sidecar: "SCTP", version, count, then per cell cx, cz and orig, written (uint32) and on (bytes).
	std::string serialize() const {
		std::string s;
		auto put32 = [&](uint32_t v) { s.append(reinterpret_cast<const char *>(&v), 4); };
		s.append("SCTP", 4);
		put32(1);
		put32((uint32_t)cells.size());
		for (const auto &kv : cells) {
			put32((uint32_t)kv.first.first);
			put32((uint32_t)kv.first.second);
			s.append(reinterpret_cast<const char *>(kv.second.orig.data()), 4 * PIXELS);
			s.append(reinterpret_cast<const char *>(kv.second.written.data()), 4 * PIXELS);
			s.append(reinterpret_cast<const char *>(kv.second.on.data()), PIXELS);
		}
		return s;
	}
	static bool parse(const std::string &p_s, PaintStore &r_out) {
		r_out.cells.clear();
		if (p_s.empty()) return true;
		if (p_s.size() < 12 || p_s.compare(0, 4, "SCTP") != 0) return false;
		uint32_t ver, count;
		std::memcpy(&ver, p_s.data() + 4, 4);
		std::memcpy(&count, p_s.data() + 8, 4);
		if (ver != 1) return false;
		const size_t per = 8 + 9 * (size_t)PIXELS;
		if (p_s.size() != 12 + per * (size_t)count) return false;
		size_t off = 12;
		for (uint32_t k = 0; k < count; k++) {
			int32_t cx, cz;
			std::memcpy(&cx, p_s.data() + off, 4);
			std::memcpy(&cz, p_s.data() + off + 4, 4);
			PaintCell c;
			std::memcpy(c.orig.data(), p_s.data() + off + 8, 4 * PIXELS);
			std::memcpy(c.written.data(), p_s.data() + off + 8 + 4 * PIXELS, 4 * PIXELS);
			std::memcpy(c.on.data(), p_s.data() + off + 8 + 8 * PIXELS, PIXELS);
			r_out.cells[{ cx, cz }] = std::move(c);
			off += per;
		}
		return true;
	}
};

} // namespace sc
