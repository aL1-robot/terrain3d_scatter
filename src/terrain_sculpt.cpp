// E1: sculpt areas. The TerrainScatter side: strokes -> fields -> per-cell changes, live painting, the colour record.
#include "terrain_area.h"
#include "terrain_scatter.h"

#include <algorithm>
#include <atomic>
#include <climits>
#include <cmath>
#include <cstring>

#include <godot_cpp/classes/dir_access.hpp>
#include <godot_cpp/classes/engine.hpp>
#include <godot_cpp/classes/file_access.hpp>
#include <godot_cpp/classes/geometry2d.hpp>
#include <godot_cpp/classes/image.hpp>
#include <godot_cpp/variant/utility_functions.hpp>

#include "terrain_path.h"
#include "sculpt_brushes.h"

using namespace godot;

std::shared_ptr<const sc::Mask> mask_from_volume(const TerrainArea *v, float p_falloff, bool p_distance = false, const sc::EdgeShape *p_shape = nullptr); // terrain_scatter.cpp

// Terrain3D's height is the sum of your terrain and every delta, so a base worked out from it again differs by rounding.
// Differences below this are not a change: the cached base and result are kept.
static constexpr float BASE_TOLERANCE = 1e-3f;
static constexpr double LIVE_WORK = 1.0e7; // strokes replayed under a new stroke while it starts: some tens of milliseconds
static constexpr int64_t MAX_FIELD_VERTICES = 64000000;

std::vector<TerrainArea *> TerrainScatter::find_sculpts() const {
	std::vector<TerrainArea *> out;
	for (TerrainArea *v : find_volumes())
		if (v->get_enabled() && v->paints() && v->get_polygon_xz().size() >= 3) out.push_back(v);
	return out;
}

static uint64_t hash_bytes(uint64_t h, const void *p, size_t n) { return sc::sculpt_hash(p, n, h); }
template <typename T>
static uint64_t hash_value(uint64_t h, const T &v) { return hash_bytes(h, &v, sizeof(T)); }

// The weight of every vertex of p_rect: 1 inside the outline, smoothly 0 at it over p_feather metres.
// Exact distances (no 8-bit mask): a tall hill would show the steps of a mask along its edge.
static void outline_weights(const PackedVector2Array &p_poly, float p_feather, const sc::SculptRect &p_rect, float vs, std::vector<float> &r_w) {
	const int w = p_rect.x1 - p_rect.x0, h = p_rect.z1 - p_rect.z0, n = (int)p_poly.size();
	r_w.assign((size_t)w * h, 0.f);
	if (n < 3) return;
	const Vector2 *pp = p_poly.ptr();
	scatter_parallel((h + 63) / 64, [&](int b) {
	std::vector<float> xs;
	std::vector<int> near_edges;
	for (int j = b * 64; j < std::min(h, (b + 1) * 64); j++) {
		const float z = (p_rect.z0 + j) * vs;
		xs.clear();
		near_edges.clear();
		for (int k = 0; k < n; k++) {
			const Vector2 &a = pp[k], &b = pp[(k + 1) % n];
			if ((a.y <= z && b.y > z) || (b.y <= z && a.y > z)) xs.push_back(a.x + (z - a.y) / (b.y - a.y) * (b.x - a.x));
			if (p_feather > 0.f && std::min(a.y, b.y) - p_feather <= z && std::max(a.y, b.y) + p_feather >= z) near_edges.push_back(k);
		}
		std::sort(xs.begin(), xs.end());
		for (size_t s = 0; s + 1 < xs.size(); s += 2) {
			const int i0 = std::max(0, (int)std::ceil(xs[s] / vs) - p_rect.x0), i1 = std::min(w - 1, (int)std::floor(xs[s + 1] / vs) - p_rect.x0);
			for (int i = i0; i <= i1; i++) {
				float v = 1.f;
				if (p_feather > 0.f) {
					const Vector2 p((p_rect.x0 + i) * vs, z);
					float d2 = p_feather * p_feather;
					for (int k : near_edges) {
						const Vector2 &a = pp[k], &b = pp[(k + 1) % n];
						if (std::min(a.x, b.x) - p_feather > p.x || std::max(a.x, b.x) + p_feather < p.x) continue;
						const Vector2 ab = b - a;
						const float l2 = ab.length_squared();
						const float t = l2 > 0.f ? std::min(1.f, std::max(0.f, (float)((p - a).dot(ab) / l2))) : 0.f;
						d2 = std::min(d2, (float)(p - (a + ab * t)).length_squared());
					}
					v = sc::smoothstep(0.f, p_feather, std::sqrt(d2));
				}
				r_w[(size_t)j * w + i] = v;
			}
		}
	}
	});
}

// The colour words of a region as they start, into r_snap.sculpt_colors (empty = it has none).
void TerrainScatter::sculpt_region_colors(Snapshot &r_snap, Object *p_data, int p_rx, int p_rz) {
	if (r_snap.sculpt_colors.count({ p_rx, p_rz })) return;
	std::vector<uint32_t> &out = r_snap.sculpt_colors[{ p_rx, p_rz }];
	Ref<Resource> region = p_data->call("get_region", Vector2i(p_rx, p_rz));
	if (region.is_null()) return;
	Ref<Image> cm = region->call("get_color_map");
	const int rs = r_snap.region_size;
	if (cm.is_null() || cm->get_format() != Image::FORMAT_RGBA8 || cm->get_width() != rs || cm->get_height() != rs) {
		if (!color_warned) UtilityFunctions::push_warning("TerrainScatter: a region's colour map is missing or compressed, so Color and Wetness strokes have no effect there.");
		color_warned = true;
		return;
	}
	const PackedByteArray bytes = cm->get_data();
	out.resize((size_t)rs * rs);
	memcpy(out.data(), bytes.ptr(), out.size() * 4); // the mipmaps after it are not needed
	// without what this node and the later ones painted (like the heights and the control map); the last one first
	const std::vector<TerrainScatter *> st = get_stack();
	if (st.empty()) terrain_color().restore_into_region(p_rx, p_rz, rs, out.data());
	for (size_t i = st.size(); i-- > 0;) {
		st[i]->terrain_color().restore_into_region(p_rx, p_rz, rs, out.data());
		if (st[i] == this) break;
	}
}

std::shared_ptr<const sc::ShownRules> TerrainScatter::shown_rules(Object *p_terrain) {
	if (!rules_active()) return nullptr;
	auto r = std::make_shared<sc::ShownRules>();
	r->set = build_rule_set(p_terrain);
	if (r->set.empty()) return nullptr;
	if (r->set.uses_paths()) r->paths = rule_paths();
	collect_protect_masks(p_terrain, nullptr, nullptr, &r->protect);
	return r;
}

// p_only: the colour map is only needed there.
TerrainScatter::SculptDesc TerrainScatter::sculpt_desc(TerrainArea *p_area, Snapshot &r_snap, Object *p_data, const sc::SculptRect *p_only) {
	SculptDesc d;
	const float vs = r_snap.vertex_spacing;
	d.area_id = p_area->get_instance_id();
	d.name = p_area->get_name();
	d.xf = p_area->get_sculpt_xform();
	d.strokes = p_area->get_effective_strokes();
	d.hashes = p_area->get_effective_hashes();
	d.poly = p_area->get_polygon_xz();
	d.shade = get_autoshade(get_terrain());
	d.feather = p_area->get_feather();
	d.amount = p_area->get_amount();
	d.clip = p_area->sculpt_clip();
	d.respect_protect = p_area->get_respect_protect();
	d.after = p_area->sculpt_order() == 1;
	d.cache = p_area->sculpt_cache;
	d.rect = p_area->sculpt_reserve;
	d.want_control = p_area->sculpt_reserve_control;
	d.want_color = p_area->sculpt_reserve_color;
	for (const auto &s : d.strokes) {
		d.rect.add(sc::sculpt_stroke_rect(*s, d.xf, vs));
		d.want_control = d.want_control || sc::sculpt_is_control(s->tool);
		d.want_color = d.want_color || sc::sculpt_is_color(s->tool);
		d.brushes.push_back(SculptBrushes::get(String::utf8(s->brush.c_str())));
	}
	if (d.want_control) {
		if (!r_snap.shown_rules_known) {
			r_snap.shown_rules = shown_rules(get_terrain());
			r_snap.shown_rules_known = true;
		}
		d.rules = r_snap.shown_rules;
		if (d.rules && !d.rect.empty()) { // the ground they look at around a sprayed vertex
			const int m = d.rules->reach(vs);
			d.rect.x0 -= m; d.rect.z0 -= m;
			d.rect.x1 += m; d.rect.z1 += m;
		}
	}
	sc::SculptRect outline;
	Vector2 mn(1e30f, 1e30f), mx(-1e30f, -1e30f);
	for (int i = 0; i < d.poly.size(); i++) {
		mn = Vector2(std::min(mn.x, d.poly[i].x), std::min(mn.y, d.poly[i].y));
		mx = Vector2(std::max(mx.x, d.poly[i].x), std::max(mx.y, d.poly[i].y));
	}
	outline.x0 = (int)std::floor(mn.x / vs) - 1;
	outline.z0 = (int)std::floor(mn.y / vs) - 1;
	outline.x1 = (int)std::ceil(mx.x / vs) + 2;
	outline.z1 = (int)std::ceil(mx.y / vs) + 2;
	if (p_area->sculpt_fill() > 0) d.rect.add(outline);
	static const int FILL_TOOLS[] = { -1, sc::SCULPT_RAISE, sc::SCULPT_HEIGHT, sc::SCULPT_SMOOTH, sc::SCULPT_SLOPE };
	d.fill.tool = FILL_TOOLS[p_area->sculpt_fill()];
	uint64_t key = hash_value(1469598103934665603ull, d.xf);
	key = hash_value(key, vs);
	if (d.fill.tool >= 0) {
		sc::SculptFill &fill = d.fill;
		fill.height = p_area->get_fill_height();
		fill.strength = p_area->get_fill_strength();
		fill.bx0 = mn.x;
		fill.bz0 = mn.y;
		fill.bx1 = mx.x;
		fill.bz1 = mx.y;
		const Vector3 a = p_area->get_fill_slope_from(), b = p_area->get_fill_slope_to();
		d.xf.to_world(a.x, a.z, fill.ax, fill.az);
		d.xf.to_world(b.x, b.z, fill.cx, fill.cz);
		fill.ah = a.y;
		fill.ch = b.y;
		const String bn = p_area->get_fill_brush();
		if (!bn.is_empty()) fill.brush = SculptBrushes::get(bn);
		key = hash_value(key, fill.tool);
		for (float v : { fill.height, fill.strength, fill.ax, fill.az, fill.ah, fill.cx, fill.cz, fill.ch }) key = hash_value(key, v);
		key = hash_value(key, bn.hash());
		key = hash_bytes(key, d.poly.ptr(), (size_t)d.poly.size() * sizeof(Vector2));
		key = hash_value(key, d.clip ? 0.f : d.feather);
	}
	d.plain_key = key;
	if (d.want_control) {
		for (float v : { (float)d.shade.on, d.shade.slope, d.shade.reduction, (float)d.shade.base, (float)d.shade.over }) key = hash_value(key, v);
		if (d.rules) key = hash_value(key, d.rules->hash());
	}
	d.fill_key = key;
	sc::Hasher all;
	all.word(key);
	all.bytes(d.poly.ptr(), (size_t)d.poly.size() * sizeof(Vector2));
	all.vec(d.hashes);
	for (int v : { d.rect.x0, d.rect.z0, d.rect.x1, d.rect.z1, (int)d.want_control, (int)d.want_color, (int)d.clip, (int)d.respect_protect, (int)d.after }) all.i(v);
	all.f(d.feather);
	all.f(d.amount);
	d.key = all.h;
	const sc::SculptRect &cr = p_only ? *p_only : d.rect;
	if (d.want_color && !cr.empty()) {
		const int rs = r_snap.region_size;
		for (int rz = sc::TerrainView::floor_div(cr.z0, rs); rz <= sc::TerrainView::floor_div(cr.z1 - 1, rs); rz++)
			for (int rx = sc::TerrainView::floor_div(cr.x0, rs); rx <= sc::TerrainView::floor_div(cr.x1 - 1, rs); rx++)
				if (r_snap.terrain.regions.count(sc::TerrainView::key(rx, rz))) sculpt_region_colors(r_snap, p_data, rx, rz);
	}
	return d;
}

// p_window: only r_desc.rect of it, as a new cache; r_desc.cache is read and left as it is. Null when that part can't be
// worked out on its own.
std::shared_ptr<SculptCache> TerrainScatter::ensure_sculpt(SculptDesc &r_desc, const Snapshot &p_snap, bool p_window) {
	if (!p_window && r_desc.cache && r_desc.cache->live) return r_desc.cache; // a stroke is in it: leave it alone
	const std::shared_ptr<const SculptCache> from = r_desc.cache; // what it can take over
	const float vs = p_snap.vertex_spacing;
	const auto &strokes = r_desc.strokes;
	const PackedVector2Array &poly = r_desc.poly;
	sc::SculptRect rect = r_desc.rect;
	const bool want_control = r_desc.want_control, want_color = r_desc.want_color;
	if (rect.empty()) {
		r_desc.cache.reset();
		return nullptr;
	}
	std::shared_ptr<SculptCache> cache = p_window ? nullptr : r_desc.cache;
	if (cache && cache->valid && cache->field.vs == vs && cache->field.rect.contains(rect)) rect = cache->field.rect; // no churn
	if ((int64_t)(rect.x1 - rect.x0) * (rect.z1 - rect.z0) > MAX_FIELD_VERTICES) {
		UtilityFunctions::push_warning("TerrainArea '", r_desc.name, "': its strokes and outline span too large an area to paint. Use several areas.");
		return nullptr;
	}
	static const sc::ParallelFor par = scatter_parallel;

	// what is under the area
	sc::SculptField f;
	f.setup(rect, vs);
	const AutoShade &as = r_desc.shade;
	f.auto_on = as.on;
	f.auto_slope = as.slope;
	f.auto_reduction = as.reduction;
	f.auto_base = as.base;
	f.auto_over = as.over;
	f.rules = r_desc.rules;
	const size_t n = (size_t)f.w * f.h;
	f.base.assign(n, NAN);
	if (want_control) f.control_base.assign(n, 0);
	if (want_color) f.color_base.assign(n, 0x80FFFFFFu);
	const int rs = p_snap.region_size;
	const int rx0 = sc::TerrainView::floor_div(rect.x0, rs), rx1 = sc::TerrainView::floor_div(rect.x1 - 1, rs);
	const int rz0 = sc::TerrainView::floor_div(rect.z0, rs), rz1 = sc::TerrainView::floor_div(rect.z1 - 1, rs);
	scatter_parallel(rz1 - rz0 + 1, [&](int row) {
		const int rz = rz0 + row;
		for (int rx = rx0; rx <= rx1; rx++) {
			auto rit = p_snap.terrain.regions.find(sc::TerrainView::key(rx, rz));
			if (rit == p_snap.terrain.regions.end() || !rit->second.height) continue;
			const auto cit = p_snap.sculpt_colors.find({ rx, rz });
			const std::vector<uint32_t> *col = want_color && cit != p_snap.sculpt_colors.end() && !cit->second.empty() ? &cit->second : nullptr;
			const int x0 = std::max(rect.x0, rx * rs), x1 = std::min(rect.x1, (rx + 1) * rs);
			const int z0 = std::max(rect.z0, rz * rs), z1 = std::min(rect.z1, (rz + 1) * rs);
			for (int z = z0; z < z1; z++) {
				const size_t src = (size_t)(z - rz * rs) * rs + (x0 - rx * rs), dst = f.index(x0, z), len = (size_t)(x1 - x0);
				memcpy(&f.base[dst], rit->second.height + src, len * 4);
				if (want_control && rit->second.control) memcpy(&f.control_base[dst], rit->second.control + src, len * 4);
				if (col) memcpy(&f.color_base[dst], col->data() + src, len * 4);
			}
		}
	});

	std::vector<uint32_t> under;
	if (want_control && r_desc.after && !p_snap.path_cells.empty()) { // on top of the paths' paint
		const int N = sc::DeltaStore::N;
		auto H = [&](int x, int z, float p_else) {
			x = std::min(f.w - 1, std::max(0, x));
			z = std::min(f.h - 1, std::max(0, z));
			const float v = f.base[(size_t)z * f.w + x];
			return std::isnan(v) ? p_else : v;
		};
		for (const auto &kv : p_snap.path_cells) {
			const Snapshot::PathCell &pc = *kv.second;
			const int ox = kv.first.first * N - rect.x0, oz = kv.first.second * N - rect.z0;
			if (!pc.painted || ox + N <= 0 || oz + N <= 0 || ox >= f.w || oz >= f.h) continue;
			const Snapshot::SculptCell *sce = p_snap.sculpt_cell(kv.first);
			const std::vector<uint8_t> *done = sce && !sce->over_path.empty() ? &sce->over_path : nullptr;
			for (int k = 0; k < N * N; k++) {
				const int x = ox + k % N, z = oz + k / N;
				if (pc.tex[k] < 0 || x < 0 || z < 0 || x >= f.w || z >= f.h || (done && (*done)[k])) continue; // an earlier area is already over it
				if (under.empty()) under = f.control_base;
				const size_t q = (size_t)z * f.w + x;
				uint32_t w = f.control_base[q];
				if (as.on && sc::ctl::is_auto(w) && !std::isnan(f.base[q])) {
					const uint32_t shown = f.rules ? f.shown_word(f.base, x, z, w, true) : w;
					const float h = f.base[q];
					const float gx = (H(x + 1, z, h) - H(x - 1, z, h)) / (2.f * vs), gz = (H(x, z + 1, h) - H(x, z - 1, h)) / (2.f * vs);
					w = !sc::ctl::is_auto(shown) ? shown : sc::ctl::deauto(w, sc::ctl::auto_dominant(1.f / std::sqrt(1.f + gx * gx + gz * gz), h, as.slope, as.reduction, as.base, as.over));
				}
				if (!pc.base.empty() && pc.base[k] >= 0) // Phase 4: the base of the path's texture pair
					w = (w & ~(sc::ctl::BASE_MASK | sc::ctl::AUTO_BIT)) | ((uint32_t)(pc.base[k] & 0x1F) << 27);
				f.control_base[q] = sc::ctl::compose(w, pc.tex[k], pc.blend[k]);
			}
		}
	}

	const uint64_t key = r_desc.fill_key;
	bool same = cache && cache->valid && cache->key == key && cache->field.vs == vs && cache->field.w == f.w && cache->field.h == f.h && cache->field.rect.x0 == rect.x0 && cache->field.rect.z0 == rect.z0 &&
			(!want_control || cache->field.control_base == f.control_base) && (!want_color || cache->field.color_base == f.color_base);
	if (same) {
		std::atomic<bool> differs(false);
		constexpr size_t CHUNK = 1 << 18;
		scatter_parallel((int)((n + CHUNK - 1) / CHUNK), [&](int c) {
			for (size_t i = c * CHUNK; i < std::min(n, (c + 1) * CHUNK) && !differs.load(std::memory_order_relaxed); i++) {
				const float a = cache->field.base[i], b = f.base[i];
				if (!((std::isnan(a) && std::isnan(b)) || std::fabs(a - b) <= BASE_TOLERANCE)) differs.store(true, std::memory_order_relaxed);
			}
		});
		same = !differs.load();
	}
	const std::vector<uint64_t> &hashes = r_desc.hashes;
	if (same) same = cache->hashes.size() <= hashes.size() && std::equal(cache->hashes.begin(), cache->hashes.end(), hashes.begin());

	uint64_t wkey = hash_bytes(hash_value(hash_value(7ull, r_desc.feather), rect), poly.ptr(), (size_t)poly.size() * sizeof(Vector2));
	wkey = hash_value(wkey, vs);
	if (!cache) {
		cache = std::make_shared<SculptCache>();
		if (!p_window) r_desc.cache = cache;
	}
	cache->under = std::move(under);
	if (cache->weight_key != wkey || cache->weight.size() != n) {
		outline_weights(poly, r_desc.feather, rect, vs, cache->weight);
		cache->weight_key = wkey;
	}
	if (!same) {
		f.reset();
		// another rect, or texture / colour strokes new to it: what its strokes made of the same ground is taken over, not replayed
		const bool carried = from && from->valid && (from->key == key || (from->plain_key == r_desc.plain_key && (!want_control || from->field.control.empty()))) &&
				from->hashes.size() <= hashes.size() && std::equal(from->hashes.begin(), from->hashes.end(), hashes.begin()) && f.carry(from->field, BASE_TOLERANCE, &par);
		const sc::SculptFill &fill = r_desc.fill;
		const bool whole = fill.tool == sc::SCULPT_SMOOTH || (fill.tool == sc::SCULPT_SLOPE && std::fabs(fill.ax - fill.cx) < 1e-4f && std::fabs(fill.az - fill.cz) < 1e-4f);
		if (p_window && !carried && whole) return nullptr; // these fills look at the whole outline
		const std::vector<uint64_t> done = carried ? from->hashes : std::vector<uint64_t>();
		cache->field = std::move(f);
		cache->hashes = done;
		cache->key = key;
		cache->plain_key = r_desc.plain_key;
		const sc::SculptField &cf = cache->field;
		const std::vector<float> &wt = cache->weight;
		const bool clip = r_desc.clip; // clipped areas get their soft edge at the end
		if (!carried) cache->field.fill(fill, [&](float x, float z) {
			const float v = wt[cf.index((int)std::lround(x / vs), (int)std::lround(z / vs))];
			return clip ? (v > 0.f ? 1.f : 0.f) : v;
		});
		cache->valid = true;
	}
	for (size_t i = cache->hashes.size(); i < strokes.size(); i++) {
		const sc::SculptStroke &s = *strokes[i];
		if (s.tool == sc::SCULPT_RASTER || !s.stamps.empty()) cache->field.apply(s, 0, r_desc.xf, *r_desc.brushes[i], &par);
		cache->hashes.push_back(hashes[i]);
	}
	return cache;
}

// 0..1: how much of the area's change a vertex gets (outline, protect areas).
float TerrainScatter::sculpt_weight(bool p_clip, bool p_respect_protect, const SculptCache &p_cache, size_t p_index, float p_x, float p_z, const std::vector<std::shared_ptr<const sc::Mask>> &p_protect) {
	float w = p_clip ? p_cache.weight[p_index] : 1.f;
	if (w > 0.f && p_respect_protect)
		for (const auto &m : p_protect) w *= 1.f - m->sample(p_x, p_z);
	return w;
}

static uint32_t mix_color(uint32_t a, uint32_t b, float t) {
	if (t >= 1.f) return b;
	uint32_t out = 0;
	for (int s = 0; s < 32; s += 8) {
		const float x = (float)((a >> s) & 255), y = (float)((b >> s) & 255);
		out |= (uint32_t)std::lround(x + (y - x) * t) << s;
	}
	return out;
}

// Adds the areas' changes to r_snap: into its maps, and per cell. Region by region on worker threads; areas in order.
void TerrainScatter::build_sculpt(Snapshot &r_snap, std::vector<SculptDesc> &r_descs, bool p_after) {
	const int N = sc::DeltaStore::N, rs = r_snap.region_size, per = rs / N;
	struct Out {
		int rx = 0, rz = 0;
		std::vector<std::pair<std::pair<int, int>, Snapshot::SculptCell>> cells;
		bool heights = false, control = false;
		float *h = nullptr;
		uint32_t *c = nullptr;
	};
	for (SculptDesc &area : r_descs) {
		if (area.after != p_after) continue;
		const std::shared_ptr<SculptCache> cache = ensure_sculpt(area, r_snap);
		if (!cache) continue;
		const sc::SculptField &f = cache->field;
		const float amount = area.amount, vs = f.vs;
		std::vector<Out> outs;
		for (int rz = sc::TerrainView::floor_div(f.rect.z0, rs); rz <= sc::TerrainView::floor_div(f.rect.z1 - 1, rs); rz++)
			for (int rx = sc::TerrainView::floor_div(f.rect.x0, rs); rx <= sc::TerrainView::floor_div(f.rect.x1 - 1, rs); rx++) {
				const auto it = r_snap.terrain.regions.find(sc::TerrainView::key(rx, rz));
				if (it == r_snap.terrain.regions.end() || !it->second.height) continue; // no region here
				outs.emplace_back();
				outs.back().rx = rx;
				outs.back().rz = rz;
			}
		scatter_parallel((int)outs.size(), [&](int o) {
			Out &out = outs[o];
			for (int cz = out.rz * per; cz < (out.rz + 1) * per; cz++)
				for (int cx = out.rx * per; cx < (out.rx + 1) * per; cx++) {
					if ((cx + 1) * N <= f.rect.x0 || cx * N >= f.rect.x1 || (cz + 1) * N <= f.rect.z0 || cz * N >= f.rect.z1) continue;
					float d[sc::DeltaStore::PIXELS] = {};
					uint32_t m[sc::DeltaStore::PIXELS] = {}, bits[sc::DeltaStore::PIXELS] = {}, col[sc::DeltaStore::PIXELS] = {};
					uint8_t on[sc::DeltaStore::PIXELS] = {}, over[sc::DeltaStore::PIXELS] = {};
					bool any_d = false, any_m = false, any_c = false, any_o = false;
					for (int j = 0; j < N; j++)
						for (int i = 0; i < N; i++) {
							const int vx = cx * N + i, vz = cz * N + j, k = j * N + i;
							if (vx < f.rect.x0 || vz < f.rect.z0 || vx >= f.rect.x1 || vz >= f.rect.z1) continue;
							const size_t q = f.index(vx, vz);
							if (std::isnan(f.base[q])) continue;
							const float w = sculpt_weight(area.clip, area.respect_protect, *cache, q, vx * vs, vz * vs, r_snap.protect);
							if (w <= 0.f) continue;
							const float v = amount * w * (f.cur[q] - f.base[q]);
							if (v != 0.f) {
								d[k] = v;
								any_d = true;
							}
							if (!f.control.empty() && w >= 0.5f && f.control[q] != f.control_base[q]) {
								m[k] = sc::sctl::changed_fields(f.control_base[q], f.control[q]);
								if (p_after && (m[k] & (sc::sctl::BASE | sc::sctl::OVER | sc::sctl::BLEND | sc::sctl::AUTO))) {
									over[k] = 1;
									any_o = true;
									if (!cache->under.empty()) m[k] = sc::sctl::changed_fields(cache->under[q], f.control[q]); // the path's paint is not under it any more
								}
								bits[k] = f.control[q] & m[k];
								any_m = true;
							}
							if (!f.color.empty() && f.color[q] != f.color_base[q]) {
								col[k] = mix_color(f.color_base[q], f.color[q], w);
								on[k] = 1;
								any_c = true;
							}
						}
					if (!any_d && !any_m && !any_c) continue;
					out.heights = out.heights || any_d;
					out.control = out.control || any_m;
					Snapshot::SculptCell sc_;
					sc_.delta.assign(d, d + sc::DeltaStore::PIXELS);
					if (any_m) {
						sc_.mask.assign(m, m + sc::DeltaStore::PIXELS);
						sc_.bits.assign(bits, bits + sc::DeltaStore::PIXELS);
					}
					if (any_o) sc_.over_path.assign(over, over + sc::DeltaStore::PIXELS);
					if (any_c) {
						sc_.color_on.assign(on, on + sc::DeltaStore::PIXELS);
						sc_.color.assign(col, col + sc::DeltaStore::PIXELS);
					}
					out.cells.push_back({ { cx, cz }, std::move(sc_) });
				}
		});
		for (Out &out : outs) {
			if (out.heights) out.h = r_snap.height_rw(out.rx, out.rz);
			if (out.control) out.c = r_snap.control_rw(out.rx, out.rz);
		}
		scatter_parallel((int)outs.size(), [&](int o) { // into the maps
			Out &out = outs[o];
			for (const auto &kv : out.cells) {
				const Snapshot::SculptCell &s = kv.second;
				const int ox = (kv.first.first - out.rx * per) * N, oz = (kv.first.second - out.rz * per) * N;
				for (int k = 0; k < sc::DeltaStore::PIXELS; k++) {
					const size_t px = (size_t)(oz + k / N) * rs + ox + k % N;
					if (out.h && s.delta[k] != 0.f) out.h[px] += s.delta[k];
					if (out.c && !s.mask.empty()) out.c[px] = (out.c[px] & ~s.mask[k]) | s.bits[k];
				}
			}
		});
		for (Out &out : outs)
			for (auto &kv : out.cells) {
				Snapshot::SculptCell &s = kv.second;
				if (!s.color_on.empty()) {
					const auto colit = r_snap.sculpt_colors.find({ out.rx, out.rz });
					if (colit != r_snap.sculpt_colors.end() && !colit->second.empty()) {
						const int ox = (kv.first.first - out.rx * per) * N, oz = (kv.first.second - out.rz * per) * N;
						for (int k = 0; k < sc::DeltaStore::PIXELS; k++)
							if (s.color_on[k]) colit->second[(size_t)(oz + k / N) * rs + ox + k % N] = s.color[k];
					}
				}
				const Snapshot::SculptCell *had = r_snap.sculpt_cell(kv.first);
				if (!had) {
					r_snap.sculpt_cells[kv.first] = std::move(s);
					continue;
				}
				Snapshot::SculptCell sum = *had; // on top of the areas before it
				for (int k = 0; k < sc::DeltaStore::PIXELS; k++) sum.delta[k] += s.delta[k];
				if (!s.mask.empty()) {
					if (sum.mask.empty()) {
						sum.mask.assign(sc::DeltaStore::PIXELS, 0);
						sum.bits.assign(sc::DeltaStore::PIXELS, 0);
					}
					for (int k = 0; k < sc::DeltaStore::PIXELS; k++) {
						sum.bits[k] = (sum.bits[k] & ~s.mask[k]) | s.bits[k];
						sum.mask[k] |= s.mask[k];
					}
				}
				if (!s.over_path.empty()) {
					if (sum.over_path.empty()) sum.over_path.assign(sc::DeltaStore::PIXELS, 0);
					for (int k = 0; k < sc::DeltaStore::PIXELS; k++) sum.over_path[k] |= s.over_path[k];
				}
				if (!s.color_on.empty()) {
					if (sum.color_on.empty()) {
						sum.color_on.assign(sc::DeltaStore::PIXELS, 0);
						sum.color.assign(sc::DeltaStore::PIXELS, 0);
					}
					for (int k = 0; k < sc::DeltaStore::PIXELS; k++)
						if (s.color_on[k]) {
							sum.color_on[k] = 1;
							sum.color[k] = s.color[k];
						}
				}
				r_snap.sculpt_cells[kv.first] = std::move(sum);
			}
	}
}

// What lies over changed ground is redone: a path that follows the terrain as a whole (its heights are smoothed along it),
// a sculpt area where its strokes meet the change. In the order a run builds them: areas, paths, areas on top of the paths.
void TerrainScatter::mark_dependents(const AABB &p_area, const TerrainArea *p_from) {
	if (p_area.size == Vector3() || !Engine::get_singleton()->is_editor_hint()) return;
	const std::vector<TerrainArea *> sculpts = find_sculpts();
	if (sculpts.empty()) return;
	Object *terrain = get_terrain();
	if (!terrain) return;
	const float vs = (float)(double)terrain->call("get_vertex_spacing"), reach = ground_change_reach(true);
	std::vector<AABB> changed{ p_area };
	std::set<std::pair<int, int>> cells;
	auto add = [&](const AABB &b) {
		const std::set<std::pair<int, int>> c = cells_of(b.grow(reach));
		cells.insert(c.begin(), c.end());
		for (const AABB &a : changed)
			if (a.position.x <= b.position.x && a.position.z <= b.position.z && a.position.x + a.size.x >= b.position.x + b.size.x && a.position.z + a.size.z >= b.position.z + b.size.z) return;
		changed.push_back(b);
	};
	auto meets = [](const AABB &a, const AABB &b) {
		return b.size != Vector3() && b.position.x <= a.position.x + a.size.x && a.position.x <= b.position.x + b.size.x && b.position.z <= a.position.z + a.size.z && a.position.z <= b.position.z + b.size.z;
	};
	auto areas = [&](bool p_after) {
		for (TerrainArea *v : sculpts) {
			if (v == p_from || (v->sculpt_order() == 1) != p_after) continue;
			const AABB b = v->get_bounds();
			const sc::SculptXform xf = v->get_sculpt_xform();
			const size_t n = changed.size(); // not what it adds itself
			for (size_t i = 0; i < n; i++) {
				const AABB a = changed[i];
				if (!meets(a, b)) continue;
				if (v->are_strokes_pending() || (v->sculpt_fill() > 0 && v->sculpt_fill() != 1 && v->sculpt_fill() != 2)) {
					add(b); // Smooth and Slope over the outline look at all of it
					break;
				}
				sc::SculptRect r;
				r.x0 = (int)std::floor(a.position.x / vs) - 1;
				r.z0 = (int)std::floor(a.position.z / vs) - 1;
				r.x1 = (int)std::ceil((a.position.x + a.size.x) / vs) + 2;
				r.z1 = (int)std::ceil((a.position.z + a.size.z) / vs) + 2;
				sc::SculptRect o = sc::sculpt_change_reach(r, v->get_effective_strokes(), xf, vs);
				if (o.empty() && v->sculpt_fill() > 0) o = r;
				if (o.empty()) continue;
				// one vertex more: painting over the autoshader looks at the slope
				add(AABB(Vector3((o.x0 - 1) * vs, 0, (o.z0 - 1) * vs), Vector3((o.x1 - o.x0 + 1) * vs, 1, (o.z1 - o.z0 + 1) * vs)));
			}
		}
	};
	if (!p_from || !p_from->is_path()) areas(false); // those under the paths don't see a path
	std::vector<TerrainPath *> open;
	for (TerrainPath *p : find_paths())
		if (p != p_from && p->get_height_mode() == 0 && p->changes_ground()) open.push_back(p);
	for (size_t k = 0; k < changed.size(); k++)
		for (size_t i = 0; i < open.size();) {
			const AABB b = open[i]->get_bounds();
			if (!meets(changed[k], b)) {
				i++;
				continue;
			}
			open.erase(open.begin() + (int64_t)i);
			add(b);
		}
	areas(true);
	if (!cells.empty()) mark_cells_dirty(cells, "the ground under a path or sculpt area changed");
}

// ------------------------------------------------------------------ live painting
bool TerrainScatter::sculpt_live_begin(TerrainArea *p_area, int p_tool) {
	if (refuse_writes()) return false;
	if (sculpt_live_id || !p_area || !p_area->paints() || !p_area->get_enabled() || !terrain_changes_active()) return false;
	Object *terrain = get_terrain();
	if (!terrain || p_area->get_polygon_xz().size() < 3) return false;
	wait_for_batch(); // a batch made before this stroke must not write over it: its cells here are redone after the stroke
	const AABB b = p_area->get_bounds();
	const std::set<std::pair<int, int>> cells = cells_of(b);
	drop_stale_batch_cells(cells);
	if (batch) dirty.insert(cells.begin(), cells.end());
	for (TerrainArea *v : find_volumes())
		if (!v->load_strokes_file()) return false; // build_snapshot says why
	p_area->sculpt_reserve_control = sc::sculpt_is_control(p_tool);
	p_area->sculpt_reserve_color = sc::sculpt_is_color(p_tool);
	sculpt_live.reset(); // made at the first stamp, around it
	sculpt_live_done = 0;
	sculpt_live_id = p_area->get_instance_id();
	sculpt_live_cells.clear();
	sculpt_live_regions.clear();
	return true;
}

// p_rect of the area as it is now, for a stroke to be painted into: from the area's field where that is up to date, else
// worked out there. Nothing else is (no other ground, no paths, no plants), so a stroke starts at once on any area.
// p_busy: the fields are being worked on in the background, so they are not read; false when it would take long without.
bool TerrainScatter::sculpt_live_window(TerrainArea *p_area, const sc::SculptRect &p_rect, bool p_busy) {
	if (p_area->sculpt_order() == 1) return false; // it starts from the paths' ground
	Object *terrain = get_terrain();
	Object *data = get_data(terrain);
	if (!data) return false;
	Snapshot snap;
	snap.region_size = snap.terrain.region_size = (int)(int64_t)terrain->call("get_region_size");
	snap.vertex_spacing = snap.terrain.vertex_spacing = (float)(double)terrain->call("get_vertex_spacing");
	snap.protect = collect_protect_masks(terrain);
	std::vector<const sc::DeltaStore *> subtract;
	std::vector<const sc::PaintStore *> unpaint;
	own_changes(subtract, unpaint);
	refresh_ground(data, snap.region_size, subtract, unpaint);
	use_ground(snap, false);
	auto apart = [&](const sc::SculptRect &o) { return o.empty() || o.x0 >= p_rect.x1 || o.x1 <= p_rect.x0 || o.z0 >= p_rect.z1 || o.z1 <= p_rect.z0; };
	double work = 0.0; // vertices the strokes go over
	for (TerrainArea *v : find_sculpts()) { // the areas before it lie under it
		if (v->sculpt_order() == 1) continue;
		std::vector<SculptDesc> d{ sculpt_desc(v, snap, data, &p_rect) };
		if (v != p_area && apart(d[0].rect)) continue;
		d[0].rect = p_rect;
		if (p_busy) {
			d[0].cache.reset();
			for (const auto &s : d[0].strokes) {
				if (s->tool == sc::SCULPT_RASTER) work += (double)(p_rect.x1 - p_rect.x0) * (p_rect.z1 - p_rect.z0);
				for (const sc::SculptStamp &st : s->stamps) {
					sc::SculptRect o = sc::sculpt_stamp_rect(*s, st, d[0].xf, snap.vertex_spacing);
					if (apart(o)) continue;
					work += (double)(std::min(o.x1, p_rect.x1) - std::max(o.x0, p_rect.x0)) * (std::min(o.z1, p_rect.z1) - std::max(o.z0, p_rect.z0));
				}
			}
			if (work > LIVE_WORK) return false;
		}
		const std::shared_ptr<SculptCache> c = ensure_sculpt(d[0], snap, true);
		if (!c) return false;
		c->live = true; // build_sculpt takes it as it is
		if (v == p_area) {
			sculpt_live = c;
			return true;
		}
		d[0].cache = c;
		build_sculpt(snap, d, false);
	}
	return false;
}

// Makes sure p_need is in the field the stroke is painted into. p_stroke: its stamps so far are kept. LIVE_WAIT: not before
// the background work is done (p_busy).
TerrainScatter::LiveState TerrainScatter::sculpt_live_ensure(TerrainArea *p_area, const sc::SculptRect &p_need, const sc::SculptStroke &p_stroke, size_t p_done, bool p_busy) {
	const float vs = (float)(double)get_terrain()->call("get_vertex_spacing");
	const AABB b = p_area->get_bounds();
	sc::SculptRect outline;
	outline.x0 = (int)std::floor(b.position.x / vs) - 32;
	outline.z0 = (int)std::floor(b.position.z / vs) - 32;
	outline.x1 = (int)std::ceil((b.position.x + b.size.x) / vs) + 32;
	outline.z1 = (int)std::ceil((b.position.z + b.size.z) / vs) + 32;
	auto clip = [&](sc::SculptRect &r) {
		if (!p_area->sculpt_clip()) return;
		r.x0 = std::max(r.x0, outline.x0); r.z0 = std::max(r.z0, outline.z0);
		r.x1 = std::min(r.x1, outline.x1); r.z1 = std::min(r.z1, outline.z1);
	};
	sc::SculptRect need = p_need;
	clip(need);
	if (need.empty()) return LIVE_OUTSIDE;
	std::shared_ptr<SculptCache> old = sculpt_live;
	if (old && old->valid && old->field.rect.contains(need)) return LIVE_READY;
	sc::SculptRect rect = need;
	if (old) rect.add(old->field.rect);
	const int pad = std::max(32, std::max(rect.x1 - rect.x0, rect.z1 - rect.z0) / 4); // in growing steps: a long stroke does so a few times
	rect.x0 -= pad; rect.z0 -= pad;
	rect.x1 += pad; rect.z1 += pad;
	clip(rect);
	if (old && old == p_area->sculpt_cache) { // the area's own field: rebuilt with the stroke in it
		old->live = old->valid = false;
		old.reset();
	}
	if (!sculpt_live_window(p_area, rect, p_busy)) { // the long way: everything, into the area's own field
		if (p_busy) return LIVE_WAIT;
		sculpt_live.reset();
		rect.add(outline);
		p_area->sculpt_reserve = rect;
		if (!build_snapshot(true) || !p_area->sculpt_cache || !p_area->sculpt_cache->valid) return LIVE_OUTSIDE;
		sculpt_live = p_area->sculpt_cache;
		sculpt_live->live = true;
	}
	static const sc::ParallelFor par = scatter_parallel;
	if (p_done > 0 && !(old && sculpt_live->field.carry(old->field, BASE_TOLERANCE, &par))) { // (new regions: other ground)
		sc::SculptStroke sofar = p_stroke;
		sofar.stamps.resize(p_done);
		sculpt_live->field.apply(sofar, 0, p_area->get_sculpt_xform(), *SculptBrushes::get(String::utf8(p_stroke.brush.c_str())), &par); // already in the terrain
	}
	return LIVE_READY;
}

// The stamps of the stroke being painted that are not in the terrain yet, as its layer will apply them (stamps repeated,
// strength scaled), so what you see while painting is what stays. While the paint areas are being worked out in the
// background and it takes long to do without their fields, the stamps follow at a later call (one comes every frame) or p_wait.
void TerrainScatter::sculpt_live_stamps(TerrainArea *p_area, const sc::SculptStroke &p_raw, bool p_wait) {
	if (!p_area || p_area->get_instance_id() != sculpt_live_id || sculpt_live_done >= p_raw.stamps.size() || !get_terrain()) return;
	const bool busy = ground_job && ground_job->group < 0 && !p_wait && !ground_job_done();
	if (ground_job && ground_job->group < 0 && !busy) finish_ground_job();
	int n = 1;
	float k = 1.f;
	if (!p_area->get_layer_effect(p_raw.layer, n, k)) return; // its layer is off: begin_stroke refuses that
	const size_t from = sculpt_live_done;
	const bool done = n == 1 && k == 1.f ? sculpt_live_layer_stamps(p_area, p_raw, from, busy) : sculpt_live_layer_stamps(p_area, sc::sculpt_effective(p_raw, n, k), from * (size_t)n, busy);
	if (done) sculpt_live_done = p_raw.stamps.size();
}

// False: later (see LIVE_WAIT).
bool TerrainScatter::sculpt_live_layer_stamps(TerrainArea *p_area, const sc::SculptStroke &p_stroke, size_t p_from, bool p_busy) {
	const float vs = (float)(double)get_terrain()->call("get_vertex_spacing");
	const sc::SculptXform xf = p_area->get_sculpt_xform();
	const std::shared_ptr<const sc::Brush> brush = SculptBrushes::get(String::utf8(p_stroke.brush.c_str()));
	sc::SculptRect need;
	for (size_t i = p_from; i < p_stroke.stamps.size(); i++) need.add(sc::sculpt_stamp_rect(p_stroke, p_stroke.stamps[i], xf, vs));
	if (p_area->get_add_regions()) {
		if (sculpt_add_regions(AABB(Vector3(need.x0 * vs, 0, need.z0 * vs), Vector3((need.x1 - need.x0) * vs, 1, (need.z1 - need.z0) * vs))) > 0) {
			if (sculpt_live) sculpt_live->valid = false; // new ground
			// sculpt_add_regions leaves the update to its caller, and add_needed_regions won't do it later (they aren't
			// missing any more): without it the new regions have no height / control / colour layer on the GPU and
			// show as flat, black, mirror-wet ground until some other full update
			if (Object *data = get_data(get_terrain())) data->call("update_maps", 3 /* TYPE_MAX */, true, false);
		}
	}
	const LiveState state = sculpt_live_ensure(p_area, need, p_stroke, p_from, p_busy);
	if (state != LIVE_READY) return state == LIVE_OUTSIDE;
	sc::SculptField &f = sculpt_live->field;
	need.x0 = std::max(need.x0, f.rect.x0); need.z0 = std::max(need.z0, f.rect.z0);
	need.x1 = std::min(need.x1, f.rect.x1); need.z1 = std::min(need.z1, f.rect.z1);
	if (need.empty()) return true;
	const int w = need.x1 - need.x0, h = need.z1 - need.z0;
	std::vector<float> before((size_t)w * h);
	std::vector<uint32_t> ctl, col;
	if (sc::sculpt_is_control(p_stroke.tool)) ctl.resize(before.size());
	if (sc::sculpt_is_color(p_stroke.tool)) col.resize(before.size());
	for (int z = 0; z < h; z++) {
		const size_t src = f.index(need.x0, need.z0 + z), dst = (size_t)z * w;
		memcpy(&before[dst], &f.cur[src], (size_t)w * 4);
		if (!ctl.empty()) memcpy(&ctl[dst], &f.control[src], (size_t)w * 4);
		if (!col.empty()) memcpy(&col[dst], &f.color[src], (size_t)w * 4);
	}
	f.apply(p_stroke, p_from, xf, *brush);
	sculpt_live_write(p_area, need, before, ctl, col);
	return true;
}

// Shows what changed in p_rect at once. Heights: the difference goes into the terrain and this node's delta alike, so the
// paths and mounds over it stay; control and colour words: only the pixels that changed. The full update follows the stroke.
void TerrainScatter::sculpt_live_write(TerrainArea *p_area, const sc::SculptRect &p_rect, const std::vector<float> &p_before, const std::vector<uint32_t> &p_control_before, const std::vector<uint32_t> &p_color_before) {
	Object *terrain = get_terrain();
	Object *data = get_data(terrain);
	if (!data) return;
	const SculptCache &cache = *sculpt_live;
	const sc::SculptField &f = cache.field;
	const int N = sc::DeltaStore::N, rs = (int)(int64_t)terrain->call("get_region_size");
	const float amount = p_area->get_amount(), vs = f.vs;
	std::vector<std::shared_ptr<const sc::Mask>> protect;
	if (p_area->get_respect_protect()) protect = collect_protect_masks(terrain);
	load_delta();
	std::map<std::pair<int, int>, LivePaint> words;
	std::map<std::pair<int, int>, std::vector<std::pair<int, uint32_t>>> colors;
	const int rw = p_rect.x1 - p_rect.x0;
	for (int cz = sc::TerrainView::floor_div(p_rect.z0, N); cz <= sc::TerrainView::floor_div(p_rect.z1 - 1, N); cz++)
		for (int cx = sc::TerrainView::floor_div(p_rect.x0, N); cx <= sc::TerrainView::floor_div(p_rect.x1 - 1, N); cx++) {
			const std::vector<float> *old = delta.find(cx, cz);
			float nd[sc::DeltaStore::PIXELS];
			for (int k = 0; k < sc::DeltaStore::PIXELS; k++) nd[k] = old ? (*old)[k] : 0.f;
			bool any = false;
			for (int vz = std::max(p_rect.z0, cz * N); vz < std::min(p_rect.z1, (cz + 1) * N); vz++)
				for (int vx = std::max(p_rect.x0, cx * N); vx < std::min(p_rect.x1, (cx + 1) * N); vx++) {
					const size_t q = f.index(vx, vz), b = (size_t)(vz - p_rect.z0) * rw + (vx - p_rect.x0);
					const int k = (vz - cz * N) * N + (vx - cx * N);
					if (std::isnan(f.base[q])) continue;
					const float w = sculpt_weight(p_area->sculpt_clip(), p_area->get_respect_protect(), cache, q, vx * vs, vz * vs, protect);
					if (w <= 0.f) continue;
					if (f.cur[q] != p_before[b]) {
						nd[k] += amount * w * (f.cur[q] - p_before[b]);
						any = true;
					}
					if (!p_control_before.empty() && w >= 0.5f && f.control[q] != p_control_before[b]) {
						LivePaint &lp = words[{ cx, cz }];
						if (lp.touch.empty()) {
							lp.touch.assign(sc::DeltaStore::PIXELS, 0);
							lp.mask.assign(sc::DeltaStore::PIXELS, 0);
							lp.bits.assign(sc::DeltaStore::PIXELS, 0);
						}
						lp.touch[k] = 1;
						lp.mask[k] = sc::sctl::changed_fields(p_control_before[b], f.control[q]);
						// out of the autoshader: the terrain may hold a texture override's word here, of which nothing stays
						if (sc::ctl::is_auto(p_control_before[b]) && !sc::ctl::is_auto(f.control[q])) lp.mask[k] |= sc::ctl::RULE_FIELDS;
						lp.bits[k] = f.control[q] & lp.mask[k];
					}
					if (!p_color_before.empty() && f.color[q] != p_color_before[b]) colors[{ cx, cz }].push_back({ k, mix_color(f.color_base[q], f.color[q], w) });
				}
			if (any) {
				write_delta_cell(cx, cz, nd, rs);
				sculpt_live_cells.insert({ cx, cz });
			}
		}
	flush_heights(terrain, true);

	if (!words.empty()) {
		load_paint();
		std::vector<std::pair<int, int>> cells;
		for (const auto &kv : words) cells.push_back(kv.first);
		std::map<std::pair<int, int>, std::vector<uint32_t>> cur;
		read_control_cells(terrain, cells, cur);
		std::map<std::pair<int, int>, const std::vector<uint32_t> *> out;
		for (const auto &kv : words) {
			auto it = cur.find(kv.first);
			if (it == cur.end()) continue;
			std::vector<uint32_t> val = it->second;
			for (int k = 0; k < sc::PaintStore::PIXELS; k++)
				if (kv.second.touch[k]) val[k] = (val[k] & ~kv.second.mask[k]) | kv.second.bits[k];
			paint.apply_values(kv.first.first, kv.first.second, it->second.data(), kv.second.touch.data(), val.data(), kv.second.touch.data());
			paint_dirty = true;
			out[kv.first] = &it->second;
			sculpt_live_cells.insert(kv.first);
		}
		write_control_cells(terrain, out);
	}
	if (!colors.empty()) {
		const int per = rs / N;
		for (const auto &kv : colors) {
			ColorJob j;
			j.cx = kv.first.first;
			j.cz = kv.first.second;
			j.on.assign(sc::PaintStore::PIXELS, 0);
			j.touch.assign(sc::PaintStore::PIXELS, 0);
			j.val.assign(sc::PaintStore::PIXELS, 0);
			for (const auto &e : kv.second) {
				j.on[e.first] = j.touch[e.first] = 1;
				j.val[e.first] = e.second;
			}
			sculpt_live_cells.insert(kv.first);
			color_jobs[{ sc::TerrainView::floor_div(j.cx, per), sc::TerrainView::floor_div(j.cz, per) }].push_back(std::move(j));
		}
		flush_colors(terrain);
	}
}

// p_stroke: all of it, when it stays.
void TerrainScatter::sculpt_live_end(TerrainArea *p_area, bool p_keep, uint64_t p_hash, const sc::SculptStroke *p_stroke) {
	if (!sculpt_live_id) return;
	if (p_keep && p_stroke) sculpt_live_stamps(p_area, *p_stroke, !auto_update || paused); // (else the update after it shows what is missing)
	if (p_area) {
		p_area->sculpt_reserve = sc::SculptRect();
		p_area->sculpt_reserve_control = p_area->sculpt_reserve_color = false;
		if (sculpt_live && sculpt_live == p_area->sculpt_cache) { // (a window of it is just dropped: the update adds the stroke)
			p_area->sculpt_cache->live = false;
			if (p_keep && p_area->sculpt_cache->valid) p_area->sculpt_cache->hashes.push_back(p_hash); // already in the field
			else p_area->sculpt_cache->valid = false;
		}
	}
	sculpt_live_id = 0;
	sculpt_live.reset();
	Object *terrain = get_terrain();
	finish_heights(terrain, sculpt_live_regions);
	sculpt_live_regions.clear();
	if (!p_keep) { // taken back whatever auto_update says: the terrain must not keep a stroke that does not exist
		for (const auto &c : sculpt_live_cells) queue_cell(c.first, c.second);
	}
	mark_cells_dirty(sculpt_live_cells, "a sculpt stroke ended"); // a dropped stroke is taken back, a kept one gets its paths and layers
	if (p_area) {
		const std::set<std::pair<int, int>> c = cells_of(p_area->get_bounds());
		mark_cells_dirty(c, "a sculpt stroke ended");
	}
	sculpt_live_cells.clear();
	dirty_timer = 0.f;
}

PackedByteArray TerrainScatter::sculpt_collapse(TerrainArea *p_area) {
	PackedByteArray out;
	if (!p_area || sculpt_live_id) return out;
	bool heights = p_area->sculpt_fill() > 0;
	for (const auto &s : p_area->get_effective_strokes()) heights = heights || sc::sculpt_is_height(s->tool);
	if (!heights || !build_snapshot(true) || !p_area->sculpt_cache || !p_area->sculpt_cache->valid) return out;
	const sc::SculptField &f = p_area->sculpt_cache->field;
	const sc::SculptXform xf = p_area->get_sculpt_xform();
	auto diff = [&](int vx, int vz) -> float {
		if (vx < f.rect.x0 || vz < f.rect.z0 || vx >= f.rect.x1 || vz >= f.rect.z1) return 0.f;
		const size_t q = f.index(vx, vz);
		return std::isnan(f.base[q]) ? 0.f : f.cur[q] - f.base[q];
	};
	sc::SculptStroke s;
	s.tool = sc::SCULPT_RASTER;
	const bool aligned = std::fabs(xf.m00 - 1.f) < 1e-5f && std::fabs(xf.m11 - 1.f) < 1e-5f && std::fabs(xf.m01) < 1e-5f && std::fabs(xf.m10) < 1e-5f;
	if (aligned) { // exact: one sample per vertex
		s.rx = f.rect.x0 * f.vs - xf.ox;
		s.rz = f.rect.z0 * f.vs - xf.oz;
		s.rstep = f.vs;
		s.rw = f.w;
		s.rh = f.h;
		s.raster.resize((size_t)s.rw * s.rh);
		for (int j = 0; j < s.rh; j++)
			for (int i = 0; i < s.rw; i++) s.raster[(size_t)j * s.rw + i] = diff(f.rect.x0 + i, f.rect.z0 + j);
	} else { // a rotated or scaled node: resampled in its local space
		float lx0 = 1e30f, lz0 = 1e30f, lx1 = -1e30f, lz1 = -1e30f;
		for (int k = 0; k < 4; k++) {
			float lx, lz;
			if (!xf.to_local(((k & 1) ? f.rect.x1 : f.rect.x0) * f.vs, ((k & 2) ? f.rect.z1 : f.rect.z0) * f.vs, lx, lz)) return out;
			lx0 = std::min(lx0, lx); lx1 = std::max(lx1, lx);
			lz0 = std::min(lz0, lz); lz1 = std::max(lz1, lz);
		}
		s.rx = lx0;
		s.rz = lz0;
		s.rstep = f.vs / std::max(1e-4f, xf.scale());
		s.rw = (int)std::ceil((lx1 - lx0) / s.rstep) + 1;
		s.rh = (int)std::ceil((lz1 - lz0) / s.rstep) + 1;
		if ((int64_t)s.rw * s.rh > MAX_FIELD_VERTICES || s.rw > 65535 || s.rh > 65535) return out;
		s.raster.resize((size_t)s.rw * s.rh);
		for (int j = 0; j < s.rh; j++)
			for (int i = 0; i < s.rw; i++) {
				float wx, wz;
				xf.to_world(s.rx + i * s.rstep, s.rz + j * s.rstep, wx, wz);
				const float gx = wx / f.vs, gz = wz / f.vs;
				const int x = (int)std::floor(gx), z = (int)std::floor(gz);
				const float fx = gx - x, fz = gz - z;
				s.raster[(size_t)j * s.rw + i] = (diff(x, z) * (1.f - fx) + diff(x + 1, z) * fx) * (1.f - fz) + (diff(x, z + 1) * (1.f - fx) + diff(x + 1, z + 1) * fx) * fz;
			}
	}
	{ // P2: keep only the part that changes anything: outside the grid counts as 0, so the result is the same
		int i0 = s.rw, i1 = -1, j0 = s.rh, j1 = -1;
		for (int j = 0; j < s.rh; j++)
			for (int i = 0; i < s.rw; i++)
				if (s.raster[(size_t)j * s.rw + i] != 0.f) {
					i0 = std::min(i0, i); i1 = std::max(i1, i);
					j0 = std::min(j0, j); j1 = std::max(j1, j);
				}
		if (i1 < 0) return out; // nothing changed
		if (i0 > 0 || j0 > 0 || i1 < s.rw - 1 || j1 < s.rh - 1) {
			const int w = i1 - i0 + 1, h = j1 - j0 + 1;
			std::vector<float> r((size_t)w * h);
			for (int j = 0; j < h; j++)
				std::copy_n(s.raster.begin() + (size_t)(j + j0) * s.rw + i0, w, r.begin() + (size_t)j * w);
			s.raster.swap(r);
			s.rx += i0 * s.rstep;
			s.rz += j0 * s.rstep;
			s.rw = w;
			s.rh = h;
		}
	}
	const std::string raw = s.serialize();
	out.resize((int64_t)raw.size());
	memcpy(out.ptrw(), raw.data(), raw.size());
	return out;
}

// ------------------------------------------------------------------ regions
// The missing regions in p_area, and with p_outline (world X/Z) only those whose square it touches: a rotated or bent
// outline doesn't fill its whole bounding box with terrain.
int TerrainScatter::sculpt_add_regions(const AABB &p_area, const PackedVector2Array &p_outline) {
	Object *terrain = get_terrain();
	Object *data = get_data(terrain);
	if (!data || p_area.size == Vector3()) return 0;
	const float size = (float)(int64_t)terrain->call("get_region_size") * (float)(double)terrain->call("get_vertex_spacing");
	// within Terrain3D's limits (-16..15 regions each way)
	const int x0 = std::max(-16, (int)std::floor(p_area.position.x / size)), x1 = std::min(15, (int)std::floor((p_area.position.x + p_area.size.x) / size));
	const int z0 = std::max(-16, (int)std::floor(p_area.position.z / size)), z1 = std::min(15, (int)std::floor((p_area.position.z + p_area.size.z) / size));
	if (x1 < x0 || z1 < z0) return 0;
	// Only the missing ones count: an area scaled up over terrain that is mostly there needs just its edge. Past
	// MAX_ADD_REGIONS (a 4 km square of 256 m regions, about 0.75 MB each in memory and on disk) it is a mistake more
	// often than a wish: say so instead of quietly doing nothing.
	std::vector<Vector2i> missing;
	for (int z = z0; z <= z1; z++)
		for (int x = x0; x <= x1; x++)
			if (!(bool)data->call("has_region", Vector2i(x, z))) {
				if (p_outline.size() >= 3) {
					PackedVector2Array sq;
					sq.push_back(Vector2(x * size, z * size));
					sq.push_back(Vector2((x + 1) * size, z * size));
					sq.push_back(Vector2((x + 1) * size, (z + 1) * size));
					sq.push_back(Vector2(x * size, (z + 1) * size));
					if (Geometry2D::get_singleton()->intersect_polygons(sq, p_outline).is_empty()) continue;
				}
				missing.push_back(Vector2i(x, z));
			}
	if ((int)missing.size() > MAX_ADD_REGIONS) {
		const int64_t key = ((int64_t)x0 * 73856093) ^ ((int64_t)z0 * 19349663) ^ ((int64_t)x1 * 83492791) ^ ((int64_t)z1 * 2654435761LL);
		if (key != add_regions_warned) { // once per size, not on every step of a drag
			add_regions_warned = key;
			UtilityFunctions::push_warning(String("TerrainScatter: an area would need ") + itos((int64_t)missing.size()) + " new Terrain3D regions (" + itos(x1 - x0 + 1) + " x " + itos(z1 - z0 + 1) + " regions of " + rtos(size) + " m); at most " + itos(MAX_ADD_REGIONS) + " are added at once. Make the area or its strokes smaller, or add the regions with Terrain3D's region tool. Outside the regions the strokes have no effect.");
		}
		return 0;
	}
	int added = 0;
	for (const Vector2i &loc : missing) {
		// Without the update: each update rebuilds the maps of every region and sends them to the GPU (20 regions with
		// an update each took 864 ms on a 97-region terrain, with one update at the end 29 ms). add_needed_regions
		// updates once; until then has_region doesn't know them.
		const Ref<Resource> r = data->call("add_region_blank", loc, false);
		if (r.is_null()) continue;
		if (!added_regions.has(loc)) added_regions.push_back(loc);
		added++;
	}
	return added;
}

// What an area or path with add_regions needs: every region its outline touches (moved, scaled or reshaped, the terrain follows),
// and where strokes reach past the outline (not clipped to it), those too.
int TerrainScatter::sculpt_add_regions_for(const TerrainArea *p_area) {
	if (p_area->is_path()) { // an open centre line: the band as wide as the path reaches (carve, shoulders, paint)
		const PackedVector2Array line = p_area->get_polygon_xz();
		if (line.size() < 2) return 0;
		const TypedArray<PackedVector2Array> band = Geometry2D::get_singleton()->offset_polyline(line, p_area->get_bounds_margin(), Geometry2D::JOIN_ROUND, Geometry2D::END_ROUND);
		int added = 0;
		for (int i = 0; i < band.size(); i++) {
			const PackedVector2Array poly = band[i];
			if (poly.size() < 3) continue;
			Vector2 mn = poly[0], mx = poly[0];
			for (int k = 1; k < poly.size(); k++) { mn = mn.min(poly[k]); mx = mx.max(poly[k]); }
			added += sculpt_add_regions(AABB(Vector3(mn.x, 0, mn.y), Vector3(mx.x - mn.x, 1, mx.y - mn.y)), poly);
		}
		return added;
	}
	int added = sculpt_add_regions(p_area->get_bounds(), p_area->get_polygon_xz());
	if (!p_area->paints() || p_area->sculpt_clip()) return added; // no strokes, or they stay inside the outline
	const sc::SculptXform xf = p_area->get_sculpt_xform();
	for (const auto &s : p_area->get_effective_strokes()) {
		const sc::SculptRect r = sc::sculpt_stroke_rect(*s, xf, 1.f);
		if (r.empty()) continue;
		added += sculpt_add_regions(AABB(Vector3(r.x0, 0, r.z0), Vector3(r.x1 - r.x0, 1, r.z1 - r.z0)));
	}
	return added;
}


int TerrainScatter::remove_empty_added_regions() {
	Object *terrain = get_terrain();
	Object *data = get_data(terrain);
	if (!data) return 0;
	int removed = 0;
	Array keep;
	const int rs = (int)(int64_t)terrain->call("get_region_size");
	for (int i = 0; i < added_regions.size(); i++) {
		const Vector2i loc = added_regions[i];
		Ref<Resource> region = data->call("get_region", loc);
		if (region.is_null()) continue; // gone already
		bool empty = true;
		const Dictionary inst = region->call("get_instances");
		const Array ids = inst.keys();
		for (int k = 0; k < ids.size() && empty; k++) {
			const Dictionary md = inst[ids[k]];
			const Array cells = md.values();
			for (int c = 0; c < cells.size() && empty; c++) {
				const Array t = cells[c];
				if (!t.is_empty()) empty = ((Array)t[0]).is_empty();
			}
		}
		const Ref<Image> hm = region->call("get_height_map"), cm = region->call("get_control_map"), km = region->call("get_color_map");
		if (hm.is_null() || cm.is_null()) empty = false;
		if (empty) {
			const PackedByteArray hb = hm->get_data(), cb = cm->get_data();
			const float *h = reinterpret_cast<const float *>(hb.ptr());
			const uint32_t *c = reinterpret_cast<const uint32_t *>(cb.ptr());
			for (size_t k = 0; k < (size_t)rs * rs && empty; k++) empty = std::fabs(h[k]) < 1e-3f && c[k] == c[0];
			if (km.is_valid() && km->get_format() == Image::FORMAT_RGBA8 && empty) {
				const PackedByteArray kb = km->get_data();
				const uint32_t *q = reinterpret_cast<const uint32_t *>(kb.ptr());
				for (size_t k = 0; k < (size_t)rs * rs && empty; k++) empty = q[k] == q[0];
			}
		}
		if (!empty) {
			keep.push_back(loc);
			continue;
		}
		data->call("remove_regionl", loc, true);
		removed++;
	}
	added_regions = keep;
	UtilityFunctions::print("TerrainScatter: removed ", removed, " empty region(s) that paint areas had added, ", (int64_t)keep.size(), " still in use.");
	return removed;
}

// ------------------------------------------------------------------ colour record
String TerrainScatter::get_color_path() const {
	return data_file(SUB_TERRAIN, terrain_file_name("color"));
}

void TerrainScatter::load_color() {
	if (color_loaded && file_checked_now(FILE_COLOR)) return;
	const String path = get_color_path();
	if (color_loaded && (path == color_loaded_path || path.is_empty())) return;
	if (color_loaded && color_dirty && color_loaded_path.is_empty() && !path.is_empty()) {
		color_loaded_path = path;
		return;
	}
	color = sc::PaintStore();
	color_loaded = true;
	color_loaded_path = path;
	color_dirty = false;
	if (path.is_empty() || !FileAccess::file_exists(path)) return;
	const PackedByteArray bytes = FileAccess::get_file_as_bytes(path);
	if (!sc::PaintStore::parse(std::string(reinterpret_cast<const char *>(bytes.ptr()), (size_t)bytes.size()), color) &&
			!note_newer_file(std::string(reinterpret_cast<const char *>(bytes.ptr()), (size_t)bytes.size()), "SCTP", path)) {
		UtilityFunctions::push_warning(String("TerrainScatter: could not read the colour record '") + path + "'. Colour and wetness painted earlier by paint areas stay in the terrain but can no longer be removed automatically.");
		color = sc::PaintStore();
	}
}

void TerrainScatter::save_color() {
	if (refuse_writes()) return;
	if (!color_dirty || !Engine::get_singleton()->is_editor_hint()) return;
	if (!file_flush) return; // N1: kept in memory until the scene (and with it the terrain) is saved: flush_data_files
	const String path = get_color_path();
	if (path.is_empty()) return; // the delta's warning covers it
	if (color.empty()) {
		if (FileAccess::file_exists(path)) DirAccess::remove_absolute(path);
		color_dirty = false;
		return;
	}
	DirAccess::make_dir_recursive_absolute(path.get_base_dir());
	Ref<FileAccess> f = FileAccess::open(path, FileAccess::WRITE);
	if (f.is_null()) {
		UtilityFunctions::push_warning(String("TerrainScatter: could not write the colour record '") + path + "'.");
		return;
	}
	f->store_buffer(_get_color_data());
	color_dirty = false;
}

const sc::PaintStore &TerrainScatter::terrain_color() {
	load_color();
	return color;
}

PackedByteArray TerrainScatter::_get_color_data() const {
	const std::string raw = color.serialize();
	PackedByteArray bytes;
	bytes.resize((int64_t)raw.size());
	memcpy(bytes.ptrw(), raw.data(), raw.size());
	return bytes;
}

void TerrainScatter::_set_color_data(const PackedByteArray &p_data) {
	load_color();
	sc::PaintStore next;
	if (!p_data.is_empty() && !sc::PaintStore::parse(std::string(reinterpret_cast<const char *>(p_data.ptr()), (size_t)p_data.size()), next)) return;
	color = std::move(next);
	color_dirty = true;
	save_color();
}

void TerrainScatter::queue_color_cell(int p_cx, int p_cz, const std::vector<uint8_t> &p_on, const std::vector<uint32_t> &p_val, int p_region_size, const std::vector<uint8_t> &p_wet) {
	load_color();
	if (p_on.empty() && p_wet.empty() && !color.find(p_cx, p_cz)) return;
	ColorJob j;
	j.cx = p_cx;
	j.cz = p_cz;
	j.on = p_on;
	j.val = p_val;
	j.wet = p_wet;
	const int per = p_region_size / sc::PaintStore::N;
	color_jobs[{ sc::TerrainView::floor_div(p_cx, per), sc::TerrainView::floor_div(p_cz, per) }].push_back(std::move(j));
}

void TerrainScatter::flush_colors(Object *p_terrain) {
	if (color_jobs.empty() || !p_terrain) return;
	Object *data = get_data(p_terrain);
	if (!data) {
		color_jobs.clear();
		return;
	}
	load_color();
	const int rs = (int)(int64_t)p_terrain->call("get_region_size"), n = sc::PaintStore::N, per = rs / n;
	std::vector<Ref<Resource>> edited;
	for (auto &kv : color_jobs) {
		Ref<Resource> region = data->call("get_region", Vector2i(kv.first.first, kv.first.second));
		if (region.is_null()) continue;
		Ref<Image> cm = region->call("get_color_map");
		if (cm.is_null() || cm->get_format() != Image::FORMAT_RGBA8 || cm->get_width() != rs || cm->get_height() != rs) continue;
		const PackedByteArray bytes = cm->get_data(); // (shared; the image gets its own only when something changes)
		const uint32_t *c = reinterpret_cast<const uint32_t *>(bytes.ptr());
		uint32_t *cw = nullptr;
		for (const ColorJob &j : kv.second) {
			const int ox = (j.cx - kv.first.first * per) * n, oz = (j.cz - kv.first.second * per) * n;
			uint32_t cur[sc::PaintStore::PIXELS];
			for (int y = 0; y < n; y++) memcpy(cur + y * n, c + (size_t)(oz + y) * rs + ox, 4 * n);
			const std::pair<int, int> cell(j.cx, j.cz);
			if (recorder.active && !recorder.overflow && recorder.color_before.find(cell) == recorder.color_before.end()) {
				PaintUndo u;
				u.pixels.assign(cur, cur + sc::PaintStore::PIXELS);
				const sc::PaintCell *pc = color.find(j.cx, j.cz);
				u.had = pc != nullptr;
				if (pc) u.cell = *pc;
				recorder.color_before[cell] = std::move(u);
			}
			const bool ch = color.apply_values(j.cx, j.cz, cur, j.on.empty() ? nullptr : j.on.data(), j.val.empty() ? nullptr : j.val.data(), j.touch.empty() ? nullptr : j.touch.data(), j.wet.empty() ? nullptr : j.wet.data());
			color_dirty = true;
			if (!ch) continue;
			if (!cw) c = cw = reinterpret_cast<uint32_t *>(cm->ptrw());
			for (int y = 0; y < n; y++) memcpy(cw + (size_t)(oz + y) * rs + ox, cur + y * n, 4 * n);
		}
		if (!cw) continue;
		if (cm->has_mipmaps()) cm->generate_mipmaps();
		region->call("set_edited", true);
		region->call("set_modified", true);
		edited.push_back(region);
	}
	color_jobs.clear();
	if (!edited.empty()) {
		ground_revision++;
		data->call("update_maps", 2 /* TYPE_COLOR */, false, false);
		for (const Ref<Resource> &r : edited) r->call("set_edited", false);
	}
}
