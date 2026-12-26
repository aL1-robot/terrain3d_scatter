#include "../src/core/terrain_sculpt.h"
#include "../src/core/scatter_core.h"
#include "../src/core/mesh_slice.h"
#include "../src/core/auto_lod.h"
#include "../src/core/voxel_shell.h"
#include "../src/core/leaf_reduce.h"
#include "../src/core/lod_compare.h"
#include "../src/core/scatter_record.h"
#include "../src/core/collision_stream.h"
#include "../src/core/outline_edit.h"
#include "../src/core/layer_order.h"
#include "../src/core/river_sim.h"
#include "../src/core/river_fall.h"
#include "../src/core/fixed_water.h"
#include "../src/core/river_swe.h"
#include "../src/core/river_obstacle.h"
#include "../src/core/river_live.h"
#include "../src/core/river_patch.h"
#include "../src/core/river_sound.h"
#include "../src/core/river_spray.h"
#include "../src/core/river_curtain.h"
#include "../src/core/terrain_displacement_math.h"
#include "../src/core/texture_rules.h"
#include "../src/core/path_mesh.h"
#include "../src/core/path_zone.h"
#include "../src/core/path_zone.h"
#include "../src/core/lake.h"
#include "../src/core/river_join.h"
#include <array>
#include <functional>
#include <map>
#include <chrono>
#include <cstdio>
#include <cstdlib>
using namespace sc;

static int fails = 0;
#define CHECK(c, msg) do { if (!(c)) { printf("FAIL: %s\n", msg); fails++; } else printf("ok:   %s\n", msg); } while (0)

int main() {
	// Synthetic terrain: 2x2 regions of 256^2, rolling hills, all texture id 1.
	const int RS = 256;
	std::vector<std::vector<float>> hs;
	std::vector<std::vector<uint32_t>> cs;
	Scene scene;
	TerrainView tv;
	scene.terrain = &tv;
	tv.region_size = RS;
	tv.vertex_spacing = 1.f;
	for (int ry = 0; ry < 2; ry++)
		for (int rx = 0; rx < 2; rx++) {
			hs.emplace_back(RS * RS);
			cs.emplace_back(RS * RS, (1u << 27)); // base=1
			auto &h = hs.back();
			for (int y = 0; y < RS; y++)
				for (int x = 0; x < RS; x++) {
					float wx = rx * RS + x, wz = ry * RS + y;
					h[y * RS + x] = 8.f * std::sin(wx * 0.05f) * std::cos(wz * 0.04f);
				}
			tv.add_region(rx, ry, h.data(), cs.back().data());
		}

	LayerParams rocks; rocks.name = "rocks"; rocks.seed = 11; rocks.density = 0.01f; rocks.min_spacing = 6.f;
	rocks.footprint = 1.5f; rocks.scale_min = 0.8f; rocks.scale_max = 2.f; rocks.mesh_ids = { 0 };
	LayerParams trees; trees.name = "trees"; trees.seed = 22; trees.density = 0.02f; trees.footprint = 2.f; trees.mesh_ids = { 1 };
	trees.avoid = { { 0, 1.0f } }; // trees avoid rocks
	trees.slope_max = 35.f;
	LayerParams grass; grass.name = "grass"; grass.seed = 33; grass.density = 4.f; grass.footprint = 0.1f; grass.mesh_ids = { 2 };
	grass.use_raster = true; grass.raster_res = 0.25f; grass.avoid = { { 0, 0.2f }, { 1, 0.3f } };
	// index 0 = highest priority
	scene.layers = { rocks, trees, grass };
	trees.avoid = { { 0, 1.0f } };
	scene.layers[1].avoid = { { 0, 1.0f } };
	scene.layers[2].avoid = { { 0, 0.2f }, { 1, 0.3f } };

	// 1) determinism
	{
		CellGenerator a(scene), b(scene);
		CellResult r1 = a.generate(3, 4), r2 = b.generate(3, 4);
		bool same = r1.per_layer.size() == r2.per_layer.size();
		for (size_t l = 0; same && l < r1.per_layer.size(); l++) {
			same = r1.per_layer[l].size() == r2.per_layer[l].size();
			for (size_t i = 0; same && i < r1.per_layer[l].size(); i++)
				same = r1.per_layer[l][i].ox == r2.per_layer[l][i].ox && r1.per_layer[l][i].oz == r2.per_layer[l][i].oz;
		}
		CHECK(same, "determinism: same cell twice gives identical output");
	}

	// 1b) handedness (flipped-normals fix): every basis must be right-handed (x cross y = z, det > 0),
	// orthogonal, and its Y axis must be the up vector. A mirrored basis flips normals and winding in Godot.
	{
		int checked = 0, mirrored = 0, nonortho = 0;
		const float aligns[] = { 0.f, 0.5f, 1.f };
		const float tilts[] = { 0.f, 0.5f };
		const float yaws[] = { 0.f, 0.37f, 1.f };
		for (float al : aligns) for (float ti : tilts) for (float yw : yaws) {
			Scene s2;
			s2.terrain = &tv;
			LayerParams L; L.name = "h"; L.seed = 5; L.density = 0.05f; L.footprint = 0.3f; L.mesh_ids = { 0 };
			L.align_to_normal = al; L.tilt_max = ti; L.yaw_random = yw; L.y_scale_variation = 0.3f;
			s2.layers = { L };
			for (int cz = 2; cz < 5; cz++) for (int cx = 2; cx < 5; cx++) {
				CellGenerator g(s2);
				CellResult r = g.generate(cx, cz);
				for (auto &lay : r.per_layer) for (auto &in : lay) {
					const float *b = in.b;
					// det of columns x,y,z
					float det = b[0] * (b[4] * b[8] - b[5] * b[7]) - b[3] * (b[1] * b[8] - b[2] * b[7]) + b[6] * (b[1] * b[5] - b[2] * b[4]);
					checked++;
					if (det <= 0.f) mirrored++;
					float dxy = b[0] * b[3] + b[1] * b[4] + b[2] * b[5];
					float dxz = b[0] * b[6] + b[1] * b[7] + b[2] * b[8];
					float dyz = b[3] * b[6] + b[4] * b[7] + b[5] * b[8];
					if (std::fabs(dxy) > 1e-3f || std::fabs(dxz) > 1e-3f || std::fabs(dyz) > 1e-3f) nonortho++;
				}
			}
		}
		printf("      %d bases checked, %d mirrored, %d non-orthogonal\n", checked, mirrored, nonortho);
		CHECK(checked > 0 && mirrored == 0, "transforms are right-handed (no mirrored basis, normals not flipped)");
		CHECK(nonortho == 0, "transform axes are mutually orthogonal");
	}

	// 2) overlap rules hold across ALL cells, including cell borders
	{
		std::vector<CellResult> all;
		for (int cz = 0; cz < 16; cz++)
			for (int cx = 0; cx < 16; cx++) { CellGenerator g(scene); all.push_back(g.generate(cx, cz)); }
		std::vector<Instance> R, T, G;
		for (auto &c : all) {
			R.insert(R.end(), c.per_layer[0].begin(), c.per_layer[0].end());
			T.insert(T.end(), c.per_layer[1].begin(), c.per_layer[1].end());
			G.insert(G.end(), c.per_layer[2].begin(), c.per_layer[2].end());
		}
		printf("      counts: rocks=%zu trees=%zu grass=%zu\n", R.size(), T.size(), G.size());
		int bad_tr = 0;
		for (auto &t : T) for (auto &r : R) {
			float dx = t.gx - r.gx, dz = t.gz - r.gz, rr = t.r + r.r + 1.0f - 0.01f;
			if (dx * dx + dz * dz < rr * rr) bad_tr++;
		}
		CHECK(bad_tr == 0, "trees never overlap rocks (incl. across cell borders)");
		int bad_gr = 0;
		for (auto &g : G) {
			for (auto &r : R) { float dx = g.gx - r.gx, dz = g.gz - r.gz, rr = r.r + 0.2f + 0.1f - 0.3f; if (rr > 0 && dx * dx + dz * dz < rr * rr) { bad_gr++; break; } }
		}
		CHECK(bad_gr == 0, "grass never inside rocks (raster path, conservative tolerance)");
		int bad_sp = 0;
		for (size_t i = 0; i < R.size(); i++) for (size_t j = i + 1; j < R.size(); j++) {
			float dx = R[i].gx - R[j].gx, dz = R[i].gz - R[j].gz;
			if (dx * dx + dz * dz < 6.f * 6.f - 0.01f) bad_sp++;
		}
		CHECK(bad_sp == 0, "rock min_spacing respected across borders");
		// no duplicates across cells
		std::vector<std::pair<float, float>> pts;
		for (auto &r : R) pts.push_back({ r.gx, r.gz });
		std::sort(pts.begin(), pts.end());
		CHECK(std::adjacent_find(pts.begin(), pts.end()) == pts.end(), "no duplicate instances across cells");
	}

	// 3) timing
	{
		auto t0 = std::chrono::high_resolution_clock::now();
		size_t n = 0;
		for (int cz = 0; cz < 16; cz++)
			for (int cx = 0; cx < 16; cx++) { CellGenerator g(scene); n += g.generate(cx, cz).per_layer[2].size(); }
		auto t1 = std::chrono::high_resolution_clock::now();
		double ms = std::chrono::duration<double, std::milli>(t1 - t0).count();
		printf("      256 cells (32x32 m each), %zu grass instances: %.1f ms total, %.2f ms/cell, single thread\n", n, ms, ms / 256);
	}
	// 4) volumes: polygon region with falloff, plus a hole
	{
		std::vector<std::pair<float, float>> circle, hole;
		for (int i = 0; i < 48; i++) {
			float a = i * 6.2831853f / 48;
			circle.push_back({ 200.f + 100.f * std::cos(a), 200.f + 100.f * std::sin(a) });
			hole.push_back({ 200.f + 20.f * std::cos(a), 200.f + 20.f * std::sin(a) });
		}
		Scene vs = scene;
		vs.region = build_mask(circle, 20.f);
		vs.holes.push_back(build_mask(hole, 0.f));
		int outside = 0, inhole = 0, total = 0, edge = 0, core = 0;
		size_t cells_with_work = 0;
		for (int cz = 0; cz < 16; cz++)
			for (int cx = 0; cx < 16; cx++) {
				CellGenerator g(vs);
				CellResult r = g.generate(cx, cz);
				size_t n = 0;
				for (auto &lay : r.per_layer) for (auto &in : lay) {
					n++; total++;
					float dx = in.gx - 200.f, dz = in.gz - 200.f, d = std::sqrt(dx * dx + dz * dz);
					if (d > 100.5f) outside++;
					if (d < 19.5f) inhole++;
					if (d > 85.f && d <= 100.f) edge++;
					if (d > 25.f && d < 70.f) core++;
				}
				if (n) cells_with_work++;
			}
		CHECK(total > 0 && outside == 0, "volume: nothing placed outside the polygon");
		CHECK(inhole == 0, "negative volume: nothing placed inside the hole");
		double dens_edge = edge / (3.14159 * (100.0 * 100.0 - 85.0 * 85.0));
		double dens_core = core / (3.14159 * (70.0 * 70.0 - 25.0 * 25.0));
		printf("      density near edge %.3f vs core %.3f per m2 (falloff thins the edge)\n", dens_edge, dens_core);
		CHECK(dens_edge < dens_core * 0.8, "edge falloff reduces density near the border");
		printf("      cells with work: %zu of 256 (rest skipped)\n", cells_with_work);
	}
	// P1: hole / protect perimeter: default shapes give the old masks; band, inside density, size, noise
	{
		std::vector<std::pair<float, float>> circle, hole;
		for (int i = 0; i < 48; i++) {
			float a = i * 6.2831853f / 48;
			circle.push_back({ 200.f + 100.f * std::cos(a), 200.f + 100.f * std::sin(a) });
			hole.push_back({ 200.f + 30.f * std::cos(a), 200.f + 30.f * std::sin(a) });
		}
		auto same_mask = [](const Mask &a, const Mask &b) {
			Hasher ha, hb;
			hash_mask(ha, &a);
			hash_mask(hb, &b);
			return a.v == b.v && a.w == b.w && a.h == b.h && a.x0 == b.x0 && a.z0 == b.z0 && ha.h == hb.h;
		};
		EdgeShape hard; // a hole as before
		EdgeShape prot;
		prot.width = 4.f; // a protect area's default feather
		CHECK(same_mask(*build_edge_mask(hole, hard), *build_mask(hole, 0.f)) && same_mask(*build_edge_mask(hole, prot), *build_mask(hole, 4.f)),
				"perimeter: default settings give the old hole and protect masks texel for texel (same cache key)");
		EdgeShape half = prot;
		half.strength = 0.5f;
		auto hm = build_edge_mask(hole, half);
		CHECK(std::abs(hm->sample(200.f, 200.f) - 0.5f) < 0.01f, "perimeter: protect strength 0.5 blocks half inside");

		// density and size per ring around the hole's centre
		auto rings = [&](const EdgeShape &e, double *dens, double *scl) {
			Scene vs = scene;
			vs.region = build_mask(circle, 0.f);
			vs.holes.push_back(build_edge_mask(hole, e));
			const int R = 10; // rings of 10 m: 0-10, 10-20, ... 90-100
			std::vector<double> n(R, 0.0), s(R, 0.0);
			for (int cz = 0; cz < 16; cz++)
				for (int cx = 0; cx < 16; cx++) {
					CellGenerator g(vs);
					CellResult r = g.generate(cx, cz);
					for (auto &in : r.per_layer[2]) { // grass: dense, no spacing between layers in the way
						float dx = in.gx - 200.f, dz = in.gz - 200.f;
						int k = (int)(std::sqrt(dx * dx + dz * dz) / 10.f);
						if (k >= R) continue;
						n[k] += 1.0;
						s[k] += std::sqrt(in.b[0] * in.b[0] + in.b[1] * in.b[1] + in.b[2] * in.b[2]);
					}
				}
			for (int k = 0; k < R; k++) {
				dens[k] = n[k] / (3.14159 * (100.0 * (k + 1) * (k + 1) - 100.0 * k * k));
				scl[k] = n[k] > 0 ? s[k] / n[k] : 0.0;
			}
		};
		double d0[10], s0[10], d1[10], s1[10], d2[10], s2[10];
		rings(hard, d0, s0);
		EdgeShape out;
		out.width = 20.f;
		out.position = 2; // the band lies at 30-50 m
		rings(out, d1, s1);
		printf("      hard hole: density 0-30 m %.3f %.3f %.3f, 30-60 m %.3f %.3f %.3f\n", d0[0], d0[1], d0[2], d0[3], d0[4], d0[5]);
		printf("      outside band 20 m: 0-30 m %.3f %.3f %.3f, 30-60 m %.3f %.3f %.3f\n", d1[0], d1[1], d1[2], d1[3], d1[4], d1[5]);
		CHECK(d1[0] + d1[1] == 0.0 && d1[2] < d0[3] * 0.05, "perimeter outside: the hole stays clear as drawn");
		CHECK(d1[3] < d1[4] && d1[4] < d1[5] * 0.9 && d1[3] < d0[3] * 0.6, "perimeter outside: density rises across the band (30-50 m)");
		CHECK(std::abs(d1[7] - d0[7]) < d0[7] * 0.05, "perimeter: no change beyond the band");
		EdgeShape thin = out;
		thin.cut = 1.f - 0.3f; // inside density 0.3
		rings(thin, d2, s2);
		printf("      inside density 0.3: density 0-20 m %.3f (outside %.3f)\n", (d2[0] + d2[1]) / 2, d2[7]);
		// thinned before the spacing test, so fewer candidates clash with neighbours: a little more than 30% stays
		const double kept = (d2[0] + d2[1]) / 2 / d2[7];
		CHECK(kept > 0.25 && kept < 0.45, "perimeter: inside density 0.3 keeps 30-45% inside the hole (spacing lets a few more through)");
		thin.scale_in = 0.5f; // (smaller grass also packs closer: spacing follows size)
		rings(thin, d2, s2);
		printf("      + size 0.5: size inside %.2f vs %.2f\n", (s2[0] + s2[1]) / 2, s2[7]);
		CHECK(std::abs((s2[0] + s2[1]) / 2 - 0.5 * s2[7]) < 0.08 * s2[7] && s2[3] < s2[6] && s2[3] > s2[1], "perimeter: instances are half size inside, growing back across the band");

		EdgeShape wob;
		wob.noise = 3.f;
		auto wm = build_edge_mask(hole, wob);
		int differ = 0, bad = 0;
		for (float a = 0.f; a < 6.283f; a += 0.01f) {
			float r = 30.f;
			if ((wm->sample(200.f + r * std::cos(a), 200.f + r * std::sin(a)) > 0.5f) != (hm->sample(200.f + r * std::cos(a), 200.f + r * std::sin(a)) > 0.f)) differ++;
			if (wm->sample(200.f + 20.f * std::cos(a), 200.f + 20.f * std::sin(a)) < 1.f || wm->sample(200.f + 40.f * std::cos(a), 200.f + 40.f * std::sin(a)) > 0.f) bad++;
		}
		CHECK(differ > 50 && bad == 0, "perimeter noise: the edge wobbles near the outline, within the noise distance");
		CHECK(std::abs(ease_curve(0.25f, 1.f) - 0.25f) < 1e-6f && ease_curve(0.25f, 2.f) < 0.25f && ease_curve(0.25f, 0.5f) > 0.25f, "perimeter curve: ease like Godot's");
	}
	// B6: write record (what the scatter wrote, hand-painted detection, leftovers, sidecar text format)
	{
		WriteRecord r;
		CellKey a; a.mid = 3; a.rx = 0; a.rz = 1; a.kx = 2; a.kz = 5;
		CellKey b = a; b.kx = 3;
		CellKey c = a; c.mid = 4;
		r.set(a, 120); r.set(b, 40); r.set(c, 7);
		CHECK(r.classify(a, 0) == CellState::Empty, "record: empty cell is never at risk");
		CHECK(r.classify(a, 120) == CellState::Ours, "record: same count as written = ours");
		CHECK(r.classify(a, 121) == CellState::Foreign, "record: one hand-painted extra instance = foreign");
		CHECK(r.classify(a, 5) == CellState::Foreign, "record: fewer instances than written (erased by hand) = foreign");
		CellKey unknown = a; unknown.kz = 9;
		CHECK(r.classify(unknown, 10) == CellState::Foreign, "record: instances with no record entry (older build / hand-painted) = foreign");
		r.set(b, 0);
		CHECK(r.get(b) == -1 && r.cells.size() == 2, "record: count 0 removes the entry");
		r.set(b, 40);

		// round trip through the sidecar text
		std::string txt = r.serialize();
		WriteRecord r2;
		CHECK(WriteRecord::parse(txt, r2) && r2.cells == r.cells, "record: sidecar text round-trips");
		WriteRecord bad;
		CHECK(!WriteRecord::parse("garbage\n1 2 3\n", bad) && bad.cells.empty(), "record: wrong header is rejected");
		CHECK(!WriteRecord::parse("TERRAIN3D_SCATTER_RECORD 1\n1 2 3 4 5 6\n1 2 x\n", bad) && bad.cells.empty(), "record: a malformed line rejects the whole file");
		CHECK(!WriteRecord::parse("TERRAIN3D_SCATTER_RECORD 1\n1 2 3 4 5 0\n", bad), "record: zero count is rejected");
		CHECK(!WriteRecord::parse("TERRAIN3D_SCATTER_RECORD 2\n", bad), "record: unknown version is rejected");
		CHECK(WriteRecord::parse("TERRAIN3D_SCATTER_RECORD 1\r\n3 0 1 2 5 120\r\n", bad) && bad.get(a) == 120, "record: Windows line endings are accepted");

		// leftovers: recorded cells of owned mesh ids that no volume covers any more
		// region (0,1) with 8 cells per region: cell (kx=2,kz=5) -> global cx=2, cz=13; (kx=3,kz=5) -> (3,13)
		std::set<int> owned = { 3 };
		auto covered = [](int cx, int cz) { return cx == 3 && cz == 13; };
		std::vector<CellKey> o = r.orphans(owned, 8, covered);
		CHECK(o.size() == 1 && o[0] == a, "record: leftover = recorded, owned, not covered (and only that)");
		auto all = [](int, int) { return true; };
		CHECK(r.orphans(owned, 8, all).empty(), "record: nothing is a leftover when everything is covered");
		r.erase_mesh(3);
		CHECK(r.cells.size() == 1 && r.get(c) == 7, "record: erase_mesh removes one mesh id only");
	}

	// B5a: overlap offset (ScatterAvoidRule.distance): gap, zero, and negative (allowed overlap), exact and raster paths
	{
		auto run = [&](float offset, bool raster, float &min_ratio, size_t &n_small, size_t &n_big) {
			Scene s2;
			s2.terrain = &tv;
			LayerParams big; big.name = "big"; big.seed = 77; big.density = 0.01f; big.footprint = 2.f; big.scale_min = 1.f; big.scale_max = 1.f; big.mesh_ids = { 0 };
			LayerParams small; small.name = "small"; small.seed = 78; small.density = 2.f; small.footprint = 0.1f; small.scale_min = 1.f; small.scale_max = 1.f; small.mesh_ids = { 1 };
			small.use_raster = raster; small.raster_res = 0.1f;
			small.avoid = { { 0, offset } };
			s2.layers = { big, small };
			std::vector<Instance> B, S;
			for (int cz = 0; cz < 8; cz++) for (int cx = 0; cx < 8; cx++) {
				CellGenerator g(s2);
				CellResult r = g.generate(cx, cz);
				B.insert(B.end(), r.per_layer[0].begin(), r.per_layer[0].end());
				S.insert(S.end(), r.per_layer[1].begin(), r.per_layer[1].end());
			}
			n_big = B.size(); n_small = S.size();
			min_ratio = 1e9f; // smallest (distance to rock centre) / (rock radius)
			for (auto &sm : S) for (auto &bg : B) {
				float d = std::sqrt((sm.gx - bg.gx) * (sm.gx - bg.gx) + (sm.gz - bg.gz) * (sm.gz - bg.gz));
				min_ratio = std::min(min_ratio, d / bg.r);
			}
		};
		float r0, rpos, rneg, rhuge; size_t s0, spos, sneg, shuge, nb;
		run(0.f, false, r0, s0, nb);
		run(1.0f, false, rpos, spos, nb);
		run(-1.0f, false, rneg, sneg, nb);
		run(-50.f, false, rhuge, shuge, nb);
		printf("      small instances: offset 0 -> %zu, +1 m -> %zu, -1 m -> %zu, -50 m -> %zu (rocks: %zu)\n", s0, spos, sneg, shuge, nb);
		CHECK(nb > 3, "offset test: the scene has rocks");
		CHECK(r0 >= (2.f + 0.1f) / 2.f - 0.01f, "offset 0: nothing inside the rock footprint");
		CHECK(rpos >= (2.f + 1.0f + 0.1f) / 2.f - 0.01f && spos < s0, "offset +1 m: a wider gap is kept (fewer instances)");
		CHECK(rneg < r0 && rneg >= (2.f - 1.0f + 0.1f) / 2.f - 0.01f && sneg > s0, "offset -1 m: instances may overlap the rock edge by up to 1 m, not further");
		CHECK(shuge >= sneg && rhuge < rneg, "offset far below zero: rule effectively off, no crash, no negative radius");
		float rr0, rrp, rrn; size_t t0n, t1n, t2n;
		run(0.f, true, rr0, t0n, nb);
		run(1.0f, true, rrp, t1n, nb);
		run(-1.0f, true, rrn, t2n, nb);
		CHECK(rr0 >= 1.0f && rrp > rr0 && rrn < rr0 && t1n < t0n && t2n > t0n, "offset also works in raster mode (gap, none, overlap)");
		float rrh; size_t t3n;
		run(-50.f, true, rrh, t3n, nb);
		CHECK(t3n >= t2n, "raster mode: offset far below zero is safe");
	}

	// ------------------------------------------------------------ C1: collision streaming helpers
	{
		const float cs = 32.f;
		std::set<std::pair<int, int>> none;
		CellPlan p = plan_cells(100.f, 100.f, cs, 80.f, 16.f, none);
		bool all_in = !p.load.empty(), sorted = true;
		float prev = -1.f;
		for (auto &c : p.load) {
			float d = cell_distance(100.f, 100.f, c.first, c.second, cs);
			if (d > 80.f) all_in = false;
			if (d < prev) sorted = false;
			prev = d;
		}
		CHECK(all_in, "collision plan: only cells within the stream radius are loaded");
		CHECK(sorted && p.load.front() == std::make_pair(3, 3), "collision plan: nearest cell first (the one the follower stands in)");
		CHECK(p.unload.empty(), "collision plan: nothing to unload when nothing is loaded");
		int expect = 0;
		for (int cz = -10; cz < 20; cz++) for (int cx = -10; cx < 20; cx++) if (cell_distance(100.f, 100.f, cx, cz, cs) <= 80.f) expect++;
		CHECK((int)p.load.size() == expect, "collision plan: no cell inside the radius is missed");

		std::set<std::pair<int, int>> loaded;
		for (auto &c : p.load) loaded.insert(c);
		CellPlan q = plan_cells(100.f + 10.f, 100.f, cs, 80.f, 16.f, loaded);
		CHECK(q.unload.empty(), "collision plan: small move inside the hysteresis margin unloads nothing");
		CellPlan far_ = plan_cells(100.f + 400.f, 100.f, cs, 80.f, 16.f, loaded);
		CHECK(far_.unload.size() == loaded.size() && !far_.load.empty(), "collision plan: teleport unloads the old area and loads the new one");

		std::set<std::pair<int, int>> cur, ever;
		int churn = 0, first_loads = 0;
		for (int step = 0; step < 400; step++) {
			float x = 500.f + 6.f * std::sin(step * 0.7f);
			CellPlan pl = plan_cells(x, 40.f, cs, 80.f, 16.f, cur);
			churn += (int)pl.unload.size();
			for (auto &c : pl.unload) cur.erase(c);
			for (auto &c : pl.load) {
				if (ever.count(c)) churn++;
				else first_loads++;
				ever.insert(c);
				cur.insert(c);
			}
		}
		CHECK(churn == 0 && first_loads > 0, "collision plan: jitter at the range edge never unloads or reloads a cell (hysteresis)");

		{
			const float yaw = 0.6f, tilt = 0.25f;
			float cy = std::cos(yaw), sy = std::sin(yaw), ct = std::cos(tilt), st = std::sin(tilt);
			float R[9] = { cy, 0.f, -sy, sy * st, ct, cy * st, sy * ct, -st, cy * ct };
			float sxs = 1.7f, sys = 2.4f, szs = 1.7f;
			float b[9];
			for (int k = 0; k < 3; k++) { b[k] = R[k] * sxs; b[3 + k] = R[3 + k] * sys; b[6 + k] = R[6 + k] * szs; }
			InstanceXform ix;
			bool ok = decompose_basis(b, ix);
			bool close = ok && std::fabs(ix.sx - sxs) < 1e-4f && std::fabs(ix.sy - sys) < 1e-4f && std::fabs(ix.sz - szs) < 1e-4f;
			for (int k = 0; k < 9 && close; k++) close = std::fabs(ix.rot[k] - R[k]) < 1e-4f;
			CHECK(close, "decompose: rotation and scale are recovered from a scaled, tilted basis");
			float bad[9] = { 0, 0, 0, 0, 1, 0, 0, 0, 1 };
			CHECK(!decompose_basis(bad, ix), "decompose: a degenerate basis is rejected");
		}
		{
			bool bounded = true, mono = true;
			int last = 0;
			for (float s = 0.05f; s < 6.f; s += 0.013f) {
				int qn = quantize_scale(s, 0.05f);
				if (qn < last) mono = false;
				last = qn;
				if (std::fabs(qn * 0.05f - s) > 0.05f * 0.5f + 1e-4f) bounded = false;
			}
			CHECK(bounded && mono && quantize_scale(0.0001f, 0.05f) >= 1, "quantize: error at most half a step, monotonic, never 0");
			std::set<int> uniq;
			for (float s = 0.7f; s <= 2.2f; s += 0.001f) uniq.insert(quantize_scale(s, 0.05f));
			CHECK(uniq.size() <= 32, "quantize: a typical scale range needs only about 30 shared shapes");
		}
		{
			const float I[9] = { 1, 0, 0, 0, 1, 0, 0, 0, 1 };
			std::vector<float> L;
			append_shape_lines(L, SK_BOX, I, 10.f, 5.f, -3.f, 1.f, 2.f, 0.5f);
			float mnx = 1e9f, mxx = -1e9f, mny = 1e9f, mxy = -1e9f;
			for (size_t i = 0; i < L.size(); i += 3) { mnx = std::min(mnx, L[i]); mxx = std::max(mxx, L[i]); mny = std::min(mny, L[i + 1]); mxy = std::max(mxy, L[i + 1]); }
			CHECK(L.size() == 12 * 6 && std::fabs(mnx - 9.f) < 1e-4f && std::fabs(mxx - 11.f) < 1e-4f && std::fabs(mny - 3.f) < 1e-4f && std::fabs(mxy - 7.f) < 1e-4f,
					"debug lines: a box is 12 edges at the right place and size");
			const float RY[9] = { 0, 0, -1, 0, 1, 0, 1, 0, 0 };
			std::vector<float> L2;
			append_shape_lines(L2, SK_BOX, RY, 0.f, 0.f, 0.f, 1.f, 1.f, 3.f);
			float mxz = -1e9f, mxx2 = -1e9f;
			for (size_t i = 0; i < L2.size(); i += 3) { mxx2 = std::max(mxx2, L2[i]); mxz = std::max(mxz, L2[i + 2]); }
			CHECK(std::fabs(mxx2 - 3.f) < 1e-4f && std::fabs(mxz - 1.f) < 1e-4f, "debug lines: rotation is applied");
			std::vector<float> L3, L4, L5;
			append_shape_lines(L3, SK_SPHERE, I, 0, 0, 0, 2.f, 0, 0);
			append_shape_lines(L4, SK_CAPSULE, I, 0, 0, 0, 0.5f, 3.f, 0);
			append_shape_lines(L5, SK_CYLINDER, I, 0, 0, 0, 0.5f, 3.f, 0);
			bool finite = true;
			for (auto *v : { &L3, &L4, &L5 }) for (float f : *v) if (!std::isfinite(f)) finite = false;
			float top = -1e9f;
			for (size_t i = 1; i < L4.size(); i += 3) top = std::max(top, L4[i]);
			CHECK(finite && !L3.empty() && !L4.empty() && !L5.empty() && std::fabs(top - 1.5f) < 1e-3f, "debug lines: sphere, capsule (top at half height) and cylinder are valid");
		}

		// 7) cell -> region/key mapping agrees with how Terrain3D itself files an instance (Terrain3DInstancer::_get_cell +
		//    Terrain3DData::world_to_vgrid), for negative coordinates and vertex spacings other than 1
		{
			bool all_ok = true;
			int checked = 0;
			for (float vs : { 1.f, 0.5f, 2.f }) {
				for (int rs : { 64, 256, 1024 }) {
					for (int i = 0; i < 4000; i++) {
						uint64_t h = splitmix64(i * 7919 + rs + (uint64_t)(vs * 100));
						float x = (u01(h, 0) - 0.5f) * 6000.f, z = (u01(h, 1) - 0.5f) * 6000.f;
						// Terrain3D: vgrid = floor(pos / vs); region = floor_div(vgrid, rs); pixel = posmod(vgrid, rs); cell = pixel / 32
						int vx = (int)std::floor(x / vs), vz = (int)std::floor(z / vs);
						int t_rx = floor_div_i(vx, rs), t_rz = floor_div_i(vz, rs);
						int t_kx = pos_mod_i(vx, rs) / 32, t_kz = pos_mod_i(vz, rs) / 32;
						// plugin: global cell from world position, then locate_cell
						int cx = (int)std::floor(x / (32.f * vs)), cz = (int)std::floor(z / (32.f * vs));
						CellLocation l = locate_cell(cx, cz, rs, vs);
						if (l.rx != t_rx || l.rz != t_rz || l.kx != t_kx || l.kz != t_kz) all_ok = false;
						// region-local position + origin reproduces the world position
						float lx = x - l.origin_x, lz = z - l.origin_z;
						if (lx < -0.001f || lz < -0.001f || lx > rs * vs + 0.001f || lz > rs * vs + 0.001f) all_ok = false;
						checked++;
					}
				}
			}
			CHECK(all_ok && checked == 36000, "cell location: matches Terrain3D's region/cell filing (negative coords, spacing 0.5/1/2, region 64/256/1024)");
		}
	}

	// "From scene": a sub-shape's basis times the instance scale, split into rotation + per-axis size
	{
		const float ident[9] = { 1, 0, 0, 0, 1, 0, 0, 0, 1 };
		float rot[9], len[3];
		bool ok = scale_sub_basis(ident, 2.f, 3.f, 4.f, rot, len);
		bool rot_ident = true;
		for (int i = 0; i < 9; i++) rot_ident = rot_ident && std::fabs(rot[i] - ident[i]) < 1e-5f;
		CHECK(ok && rot_ident && std::fabs(len[0] - 2.f) < 1e-5f && std::fabs(len[1] - 3.f) < 1e-5f && std::fabs(len[2] - 4.f) < 1e-5f, "scene shape: axis-aligned sub-shape takes the instance scale per axis");

		// sub-shape rotated 90 deg around Z (its local X points along world Y) with its own scale 0.5: non-uniform instance
		// scale (1, 3, 1) must stretch the sub-shape's local X (world Y) by 3
		const float rz[9] = { 0, 0.5f, 0, -0.5f, 0, 0, 0, 0, 0.5f };
		ok = scale_sub_basis(rz, 1.f, 3.f, 1.f, rot, len);
		CHECK(ok && std::fabs(len[0] - 1.5f) < 1e-5f && std::fabs(len[1] - 0.5f) < 1e-5f && std::fabs(len[2] - 0.5f) < 1e-5f, "scene shape: rotated sub-shape gets the instance scale along its own axes");
		CHECK(std::fabs(rot[1] - 1.f) < 1e-5f && std::fabs(rot[3] + 1.f) < 1e-5f && std::fabs(rot[8] - 1.f) < 1e-5f, "scene shape: rotation keeps the sub-shape's orientation");

		// random bases: the result is always a proper rotation (orthonormal, det +1)
		bool all_rot = true;
		for (int i = 0; i < 2000; i++) {
			uint64_t h = splitmix64(i * 31 + 5);
			float b[9];
			for (int k = 0; k < 9; k++) b[k] = (u01(h, k) - 0.5f) * 4.f;
			if (!scale_sub_basis(b, 0.5f + u01(h, 10), 0.5f + u01(h, 11), 0.5f + u01(h, 12), rot, len)) continue;
			const float *x = rot, *y = rot + 3, *z = rot + 6;
			auto dot = [](const float *a, const float *c) { return a[0] * c[0] + a[1] * c[1] + a[2] * c[2]; };
			const float det = x[0] * (y[1] * z[2] - y[2] * z[1]) - x[1] * (y[0] * z[2] - y[2] * z[0]) + x[2] * (y[0] * z[1] - y[1] * z[0]);
			if (std::fabs(dot(x, x) - 1) > 1e-3f || std::fabs(dot(y, y) - 1) > 1e-3f || std::fabs(dot(x, y)) > 1e-3f || std::fabs(det - 1) > 1e-3f) all_rot = false;
		}
		CHECK(all_rot, "scene shape: split always yields a proper rotation (2000 random bases)");
		const float zero[9] = { 0, 0, 0, 0, 1, 0, 0, 0, 1 };
		CHECK(!scale_sub_basis(zero, 1, 1, 1, rot, len), "scene shape: degenerate basis is rejected");
	}

	// B2: outline editor geometry
	{
		const std::vector<P2> sq = { P2(0, 0), P2(10, 0), P2(10, 10), P2(0, 10) };
		CHECK(std::fabs(polygon_area(sq) - 100.f) < 1e-3f, "outline: square area");
		std::vector<P2> rev(sq.rbegin(), sq.rend());
		CHECK(std::fabs(polygon_area(rev) - 100.f) < 1e-3f, "outline: area ignores winding");
		const P2 c = polygon_centroid(sq);
		CHECK(std::fabs(c.x - 5.f) < 1e-4f && std::fabs(c.z - 5.f) < 1e-4f, "outline: centroid of square");
		// L shape: centroid is the area-weighted one, not the mean of the corners
		const std::vector<P2> L = { P2(0, 0), P2(20, 0), P2(20, 10), P2(10, 10), P2(10, 20), P2(0, 20) };
		const P2 lc = polygon_centroid(L);
		CHECK(std::fabs(lc.x - 25.f / 3.f) < 1e-3f && std::fabs(lc.z - 25.f / 3.f) < 1e-3f, "outline: area centroid of an L shape");
		const std::vector<P2> flat = { P2(0, 0), P2(2, 0), P2(4, 0) };
		const P2 fc = polygon_centroid(flat);
		CHECK(std::fabs(fc.x - 2.f) < 1e-4f && std::fabs(fc.z) < 1e-4f, "outline: degenerate polygon falls back to the mean");
		CHECK(point_in_polygon(sq, P2(5, 5)) && !point_in_polygon(sq, P2(15, 5)) && !point_in_polygon(sq, P2(-1, -1)), "outline: point in polygon");
		CHECK(point_in_polygon(L, P2(5, 15)) && !point_in_polygon(L, P2(15, 15)), "outline: point in concave polygon");

		// insertion goes on the closest edge, including the closing edge (last point -> first)
		std::vector<std::vector<P2>> segs;
		for (size_t i = 0; i < sq.size(); i++) segs.push_back({ sq[i], sq[(i + 1) % sq.size()] });
		float d = 0.f;
		CHECK(nearest_segment(segs, P2(5, -1), &d) == 0 && std::fabs(d - 1.f) < 1e-4f, "outline: nearest edge (bottom)");
		CHECK(nearest_segment(segs, P2(11, 5)) == 1, "outline: nearest edge (right)");
		CHECK(nearest_segment(segs, P2(-2, 4)) == 3, "outline: nearest edge is the closing edge");
		CHECK(nearest_segment({}, P2(0, 0)) == -1, "outline: no edges");

		// resampling: about 1 m spacing, corners kept, capped count for long outlines
		const std::vector<P2> rs = resample_closed(sq, 1.f, 1000);
		CHECK(rs.size() == 40 && std::fabs(rs[10].x - 10.f) < 1e-4f && std::fabs(rs[10].z) < 1e-4f, "outline: resample every metre keeps corners");
		const std::vector<P2> big = { P2(0, 0), P2(10000, 0), P2(10000, 10000), P2(0, 10000) };
		CHECK(resample_closed(big, 1.f, 1500).size() <= 1504, "outline: resample is capped for long outlines");

		// radius drag
		const float f2 = radius_drag_factor(P2(0, 0), P2(5, 0), P2(10, 0), 5.f, 0.5f);
		CHECK(std::fabs(f2 - 2.f) < 1e-4f, "outline: radius drag doubles size");
		const float fmin = radius_drag_factor(P2(0, 0), P2(5, 0), P2(0.01f, 0), 5.f, 0.5f);
		CHECK(std::fabs(fmin - 0.1f) < 1e-4f, "outline: radius drag never shrinks below the minimum radius");
		CHECK(radius_drag_factor(P2(0, 0), P2(0, 0), P2(3, 0), 5.f, 0.5f) == 1.f, "outline: radius drag started on the centre does nothing");

		const P2 t = smooth_tangent(P2(0, 0), P2(6, 12));
		CHECK(std::fabs(t.x - 1.f) < 1e-5f && std::fabs(t.z - 2.f) < 1e-5f, "outline: smooth tangent");
	}

	// B5c: layer list and presets
	{
		const std::vector<int> ord = placement_order({ 0, 30, 10, 30 });
		CHECK(ord.size() == 4 && ord[0] == 1 && ord[1] == 3 && ord[2] == 2 && ord[3] == 0, "layers: placement order is priority high first, ties keep list order");
		const std::vector<int> pr = priorities_for_rows(3);
		CHECK(pr.size() == 3 && pr[0] == 30 && pr[1] == 20 && pr[2] == 10, "layers: row priorities descend from the top");
		CHECK(placement_order(pr) == std::vector<int>({ 0, 1, 2 }), "layers: rewritten priorities reproduce the row order");
		CHECK(priorities_for_rows(0).empty(), "layers: no rows, no priorities");

		std::vector<int> v = { 0, 1, 2, 3 };
		CHECK(move_item(v, 0, 4) && v == std::vector<int>({ 1, 2, 3, 0 }), "layers: move first to end");
		v = { 0, 1, 2, 3 };
		CHECK(move_item(v, 3, 0) && v == std::vector<int>({ 3, 0, 1, 2 }), "layers: move last to top");
		v = { 0, 1, 2, 3 };
		CHECK(move_item(v, 1, 3) && v == std::vector<int>({ 0, 2, 1, 3 }), "layers: move down by one (drop before the next-but-one)");
		v = { 0, 1, 2, 3 };
		CHECK(move_item(v, 2, 2) && v == std::vector<int>({ 0, 1, 2, 3 }), "layers: drop on itself changes nothing");
		CHECK(!move_item(v, 5, 0) && !move_item(v, 0, 9) && v == std::vector<int>({ 0, 1, 2, 3 }), "layers: out of range move is refused");

		CHECK(unique_name("Grass", { "Rocks" }) == "Grass", "layers: free name kept");
		CHECK(unique_name("Grass", { "Grass", "Grass 2" }) == "Grass 3", "layers: taken name gets a number");

		const std::vector<std::string> meshes = { "Pine_Tree_A", "BIG ROCK", "grass_tuft", "Boulder01", "rock_small", "Fern" };
		const std::vector<std::vector<int>> m = match_meshes(meshes, { { "boulder" }, { "rock", "stone" }, { "tree", "pine" }, { "grass" }, { "cactus" } });
		CHECK(m.size() == 5 && m[0] == std::vector<int>({ 3 }), "presets: boulder layer gets the boulder mesh");
		CHECK(m[1] == std::vector<int>({ 1, 4 }), "presets: rock layer gets every rock mesh, case-insensitive");
		CHECK(m[2] == std::vector<int>({ 0 }) && m[3] == std::vector<int>({ 2 }) && m[4].empty(), "presets: tree and grass matched, no cactus mesh = empty");
		const std::vector<std::vector<int>> m2 = match_meshes({ "rock_boulder" }, { { "boulder" }, { "rock" } });
		CHECK(m2[0] == std::vector<int>({ 0 }) && m2[1].empty(), "presets: a mesh goes to one layer only (the first that matches)");
		// B1 starter: unmatched layers take the next unused, non-empty mesh slot
		std::vector<std::vector<int>> f = match_meshes({ "Mesh 0", "", "pine", "Mesh 3" }, { { "tree", "pine" }, { "rock" }, { "grass" } });
		fill_unmatched(f, { true, false, true, true });
		CHECK(f[0] == std::vector<int>({ 2 }) && f[1] == std::vector<int>({ 0 }) && f[2] == std::vector<int>({ 3 }), "B1 starter: matched layers keep their mesh, the others get the next free ones (empty slots skipped)");
		std::vector<std::vector<int>> f1 = match_meshes({ "Mesh 0" }, { { "tree" }, { "rock" }, { "grass" } });
		fill_unmatched(f1, { true });
		CHECK(f1[0] == std::vector<int>({ 0 }) && f1[1].empty() && f1[2].empty(), "B1 starter: with one mesh only the first layer gets it");
	}

	// D7: layers of an earlier TerrainScatter node, rebuilt as obstacle-only layers with their own volume mask
	{
		const std::vector<std::pair<float, float>> square = { { 0.f, 0.f }, { 128.f, 0.f }, { 128.f, 128.f }, { 0.f, 128.f } };
		std::shared_ptr<const Mask> sq = build_mask(square, 0.f);
		LayerParams big; big.name = "big"; big.seed = 91; big.density = 0.01f; big.footprint = 2.f; big.scale_min = 1.f; big.scale_max = 1.f; big.mesh_ids = { 0 };
		LayerParams small; small.name = "small"; small.seed = 92; small.density = 1.f; small.footprint = 0.1f; small.scale_min = 1.f; small.scale_max = 1.f; small.mesh_ids = { 1 };
		// the earlier node: big inside its square volume
		Scene up; up.terrain = &tv; up.region = sq; up.layers = { big };
		std::vector<Instance> B;
		for (int cz = 0; cz < 8; cz++) for (int cx = 0; cx < 8; cx++) {
			CellGenerator g(up);
			CellResult r = g.generate(cx, cz);
			B.insert(B.end(), r.per_layer[0].begin(), r.per_layer[0].end());
		}
		// the later node: no volume limit of its own, big copied in as obstacle-only with the earlier node's mask
		LayerParams ghost = big; ghost.emit = false; ghost.has_own_masks = true; ghost.own_region = sq;
		small.avoid = { { 0, 0.f } };
		Scene down; down.terrain = &tv; down.layers = { ghost, small };
		size_t emitted_ghost = 0;
		std::vector<Instance> S;
		for (int cz = 0; cz < 8; cz++) for (int cx = 0; cx < 8; cx++) {
			CellGenerator g(down);
			CellResult r = g.generate(cx, cz);
			emitted_ghost += r.per_layer[0].size();
			S.insert(S.end(), r.per_layer[1].begin(), r.per_layer[1].end());
		}
		bool inside_only = !B.empty();
		for (auto &b : B) inside_only = inside_only && b.gx >= 0.f && b.gx <= 128.f && b.gz >= 0.f && b.gz <= 128.f;
		float min_ratio = 1e9f;
		size_t outside_square = 0;
		for (auto &sm : S) {
			if (sm.gx > 128.f || sm.gz > 128.f) outside_square++;
			for (auto &bg : B) {
				float d = std::sqrt((sm.gx - bg.gx) * (sm.gx - bg.gx) + (sm.gz - bg.gz) * (sm.gz - bg.gz));
				min_ratio = std::min(min_ratio, d / bg.r);
			}
		}
		printf("      earlier node: %zu big inside its volume; later node: %zu small, %zu of them outside that volume\n", B.size(), S.size(), outside_square);
		CHECK(inside_only, "stack: the earlier node's layer is placed only inside its own volume");
		CHECK(emitted_ghost == 0, "stack: an obstacle-only layer is never emitted by the later node");
		CHECK(min_ratio >= (2.f + 0.1f) / 2.f - 0.01f, "stack: the later node keeps clear of the earlier node's instances");
		CHECK(outside_square > 0, "stack: the later node still scatters where the earlier node has nothing");
	}

	// D4: slope and height curves
	{
		auto run = [&](const LayerParams &L, std::vector<Instance> &out) {
			Scene s2; s2.terrain = &tv; s2.layers = { L };
			for (int cz = 0; cz < 8; cz++) for (int cx = 0; cx < 8; cx++) {
				CellGenerator g(s2);
				CellResult r = g.generate(cx, cz);
				out.insert(out.end(), r.per_layer[0].begin(), r.per_layer[0].end());
			}
		};
		auto slope_at = [&](float x, float z) {
			TerrainSample ts; TerrainView::Cursor cur;
			sample_terrain(tv, x, z, ts, cur);
			return slope_degrees(ts);
		};
		LayerParams base; base.name = "g"; base.seed = 101; base.density = 0.5f; base.footprint = 0.1f; base.scale_min = 1.f; base.scale_max = 1.f; base.mesh_ids = { 0 };
		std::vector<Instance> plain, faded, shrunk;
		run(base, plain);
		LayerParams fade = base; fade.slope_density = { 1.f, 1.f, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f }; // full up to 10 deg, none from 20 deg
		run(fade, faded);
		LayerParams shrink = base; shrink.slope_scale = { 1.f, 0.2f }; // 1 at 0 deg down to 0.2 at 90 deg
		run(shrink, shrunk);
		auto count_steep = [&](const std::vector<Instance> &v, float above) {
			size_t n = 0;
			for (auto &in : v) n += slope_at(in.gx, in.gz) > above ? 1 : 0;
			return n;
		};
		const size_t steep_plain = count_steep(plain, 20.5f), steep_faded = count_steep(faded, 20.5f);
		size_t flat_plain = 0, flat_faded = 0;
		for (auto &in : plain) flat_plain += slope_at(in.gx, in.gz) < 9.5f ? 1 : 0;
		for (auto &in : faded) flat_faded += slope_at(in.gx, in.gz) < 9.5f ? 1 : 0;
		printf("      slope density: steep (>20 deg) %zu -> %zu, flat (<10 deg) %zu -> %zu\n", steep_plain, steep_faded, flat_plain, flat_faded);
		CHECK(steep_plain > 50 && steep_faded == 0, "D4: density curve at 0 removes instances on steep ground");
		CHECK(flat_faded == flat_plain, "D4: density curve at 1 keeps every instance on flat ground (same positions)");
		bool scale_ok = shrunk.size() == plain.size() && !shrunk.empty();
		for (auto &in : shrunk) {
			const float sc_len = std::sqrt(in.b[0] * in.b[0] + in.b[1] * in.b[1] + in.b[2] * in.b[2]);
			const float expect = 1.f + (0.2f - 1.f) * (slope_at(in.gx, in.gz) / 90.f);
			if (std::fabs(sc_len - expect) > 0.02f) scale_ok = false;
			if (std::fabs(in.r - 0.1f * sc_len) > 1e-3f) scale_ok = false;
		}
		CHECK(scale_ok, "D4: scale curve shrinks each instance by its slope, footprint shrinks with it");
		{ // sink_on_slopes: the base's downhill edge reaches the ground
			LayerParams sunk = base; sunk.sink = 0.1f; sunk.scale_min = sunk.scale_max = 1.5f;
			LayerParams off = sunk; off.sink_slope = 0.f;
			LayerParams on = sunk; on.sink_slope = 0.8f;
			LayerParams al = on; al.align_to_normal = 1.f;
			std::vector<Instance> v0, v1, v2; run(off, v0); run(on, v1); run(al, v2);
			bool right = v0.size() == v1.size() && !v0.empty(), aligned = v2.size() == v0.size();
			float flattest = 90.f, flat_extra = 9.f, steepest = 0.f;
			for (size_t i = 0; right && aligned && i < v0.size(); i++) {
				const float deg = slope_at(v0[i].gx, v0[i].gz), extra = v0[i].oy - v1[i].oy;
				if (std::fabs(extra - 0.8f * 1.5f * std::tan(deg * 0.017453293f)) > 0.01f || v1[i].ox != v0[i].ox || v1[i].oz != v0[i].oz) right = false;
				const float dx = v2[i].ox - v2[i].gx, dy = v2[i].oy - v2[i].gy, dz = v2[i].oz - v2[i].gz;
				if (std::fabs(std::sqrt(dx * dx + dy * dy + dz * dz) - 0.15f) > 0.01f) aligned = false;
				if (deg < flattest) flattest = deg, flat_extra = extra;
				steepest = std::max(steepest, deg);
			}
			printf("      sink_on_slopes: slopes %.2f to %.1f deg, extra sink on the flattest %.3f m\n", flattest, steepest, flat_extra);
			CHECK(right && steepest > 20.f, "sink_on_slopes: upright instances sink radius * scale * tan(slope) more, straight down");
			CHECK(flat_extra < 0.02f, "sink_on_slopes: next to nothing on flat ground");
			CHECK(aligned, "sink_on_slopes: an instance that follows the slope gets only its sink_depth");
			std::vector<float> cliff_h(256 * 256);
			for (int z = 0; z < 256; z++) for (int x = 0; x < 256; x++) cliff_h[z * 256 + x] = 5.f * x; // about 79 deg
			TerrainView cliff; cliff.region_size = 256; cliff.vertex_spacing = 1.f;
			std::vector<uint32_t> cliff_c(256 * 256, 1u << 27);
			cliff.add_region(0, 0, cliff_h.data(), cliff_c.data());
			Scene cs; cs.terrain = &cliff; cs.layers = { on };
			CellGenerator cg(cs);
			const CellResult cr = cg.generate(2, 2);
			bool capped = !cr.per_layer[0].empty();
			for (const Instance &in : cr.per_layer[0]) capped = capped && std::fabs((in.gy - in.oy) - (0.15f + 0.8f * 1.5f * std::tan(1.04719755f))) < 0.01f;
			CHECK(capped, "sink_on_slopes: a cliff counts as 60 degrees");
			CHECK(hash_layer(off) == hash_layer(sunk) && hash_layer(on) != hash_layer(off), "sink_on_slopes: changes the layer's cache key when used");
		}
		LayerParams hi = base; hi.height_density = { 1.f, 0.f }; hi.height_curve_from = -8.f; hi.height_curve_to = 8.f;
		std::vector<Instance> hv; run(hi, hv);
		size_t low = 0, high = 0;
		for (auto &in : hv) (in.oy < 0.f ? low : high)++;
		printf("      height density (1 at -8 m, 0 at +8 m): %zu below 0 m, %zu above\n", low, high);
		CHECK(low > high * 2, "D4: height density curve thins out high ground");
		CHECK(lut_sample({}, 0.3f) == 1.f && lut_sample({ 0.f, 2.f }, 1.f) == 1.f && std::fabs(lut_sample({ 0.f, 1.f }, 0.25f) - 0.25f) < 1e-6f, "D4: lookup: empty = 1, clamped to 0..1, linear");
	}

	// D2 / D9: soft avoid and attract
	{
		auto run = [&](const std::vector<LayerParams> &ls, std::vector<std::vector<Instance>> &out) {
			Scene s2; s2.terrain = &tv; s2.layers = ls;
			out.assign(ls.size(), {});
			CellGenerator g(s2);
			for (int cz = 0; cz < 8; cz++) for (int cx = 0; cx < 8; cx++) {
				CellResult r = g.generate(cx, cz);
				for (size_t l = 0; l < ls.size(); l++) out[l].insert(out[l].end(), r.per_layer[l].begin(), r.per_layer[l].end());
			}
		};
		auto edge_dist = [](const Instance &a, const std::vector<Instance> &targets, const Instance **r_near = nullptr) {
			float d = 1e30f;
			for (auto &t : targets) {
				const float e = std::sqrt((a.gx - t.gx) * (a.gx - t.gx) + (a.gz - t.gz) * (a.gz - t.gz)) - t.r;
				if (e < d) { d = e; if (r_near) *r_near = &t; }
			}
			return d;
		};
		auto inner = [](const Instance &a) { return a.gx > 40.f && a.gx < 216.f && a.gz > 40.f && a.gz < 216.f; };
		auto scale_of = [](const Instance &in) { return std::sqrt(in.b[0] * in.b[0] + in.b[1] * in.b[1] + in.b[2] * in.b[2]); };

		LayerParams big; big.name = "big"; big.seed = 201; big.density = 0.004f; big.min_spacing = 12.f; big.footprint = 1.f;
		big.scale_min = 1.f; big.scale_max = 2.f; big.mesh_ids = { 5, 6 };
		LayerParams g; g.name = "g"; g.seed = 202; g.density = 1.f; g.footprint = 0.1f; g.scale_min = 1.f; g.scale_max = 1.f; g.mesh_ids = { 0 };

		std::vector<std::vector<Instance>> plain, soft, ign, only;
		run({ big, g }, plain);
		LayerParams gs = g;
		AvoidRule ar; ar.layer = 0; ar.soft = true; ar.hard_core = 0.3f; ar.falloff = 3.f; ar.scale_at_edge = 0.3f; ar.density_at_edge = 0.2f;
		gs.avoid = { ar };
		run({ big, gs }, soft);
		bool core_ok = true, far_same = true, scale_ok = true;
		size_t near_plain = 0, near_soft = 0;
		for (auto &in : soft[1]) {
			if (!inner(in)) continue;
			const float d = edge_dist(in, soft[0]);
			if (d < 0.3f) core_ok = false;
			const float expect = d >= 3.f ? 1.f : 1.f - 0.7f * (1.f - std::max(0.f, d) / 3.f);
			if (std::fabs(scale_of(in) - expect) > 0.02f) scale_ok = false;
			near_soft += d < 1.f ? 1 : 0;
		}
		size_t far_plain = 0, far_soft = 0;
		for (auto &in : plain[1]) if (inner(in)) { const float d = edge_dist(in, plain[0]); near_plain += (d < 1.f && d >= 0.3f) ? 1 : 0; far_plain += d > 3.f ? 1 : 0; }
		for (auto &in : soft[1]) if (inner(in) && edge_dist(in, soft[0]) > 3.f) far_soft++;
		far_same = far_plain == far_soft && far_plain > 0;
		printf("      soft avoid: %zu big; near the edge (0.3..1 m) %zu -> %zu; beyond falloff %zu -> %zu\n", soft[0].size(), near_plain, near_soft, far_plain, far_soft);
		CHECK(core_ok, "D2: nothing inside hard_core");
		CHECK(scale_ok, "D2: scale goes linearly from scale_at_edge at the edge to 1 at falloff_distance");
		CHECK(near_soft * 2 < near_plain && near_soft > 0, "D2: density thins out toward the target");
		CHECK(far_same, "D2: beyond falloff_distance nothing changes (same instances)");

		LayerParams gi = gs; gi.ignore_soft_rules = true;
		run({ big, gi }, ign);
		bool ign_ok = true;
		for (auto &in : ign[1]) {
			if (std::fabs(scale_of(in) - 1.f) > 1e-4f) ign_ok = false;
			for (auto &b : ign[0]) {
				const float dd = std::sqrt((in.gx - b.gx) * (in.gx - b.gx) + (in.gz - b.gz) * (in.gz - b.gz));
				if (dd < b.r + in.r - 1e-4f) ign_ok = false;
			}
		}
		CHECK(ign_ok, "D2: ignore_soft_rules = full size, rule acts as a plain no-overlap rule");

		LayerParams go = gs; go.avoid[0].only_mesh_ids = { 5 };
		run({ big, go }, only);
		bool only_ok = true;
		size_t near6 = 0;
		for (auto &in : only[1]) {
			if (!inner(in)) continue;
			const Instance *nb = nullptr;
			const float d = edge_dist(in, only[0], &nb);
			if (nb && big.mesh_ids[nb->mesh_slot] == 6 && d < 0.3f) near6++; // allowed: mesh 6 does not count
			if (nb && big.mesh_ids[nb->mesh_slot] == 5 && d < 0.3f) only_ok = false;
		}
		CHECK(only_ok && near6 > 0, "D2: only_mesh_ids limits a rule to some of the target's meshes");

		// D9 attract, only near: branches under trees
		LayerParams br = g; br.name = "branch"; br.seed = 203; br.density = 0.5f; br.yaw_random = 0.f;
		AttractRule at; at.layer = 0; at.max_distance = 4.f; at.min_distance = 0.5f; at.only_near = true; at.strength = 1.f; at.softness = 1.f; at.orient = 1;
		br.attract = { at };
		std::vector<std::vector<Instance>> att;
		run({ big, br }, att);
		bool ring_ok = !att[1].empty(), orient_ok = true;
		size_t inner_ring = 0, outer_ring = 0;
		for (auto &in : att[1]) {
			if (!inner(in)) continue;
			const Instance *nb = nullptr;
			const float d = edge_dist(in, att[0], &nb);
			if (d < 0.5f - 1e-3f || d > 4.f + 1e-3f) ring_ok = false;
			(d < 2.25f ? inner_ring : outer_ring)++;
			float dx = in.gx - nb->gx, dz = in.gz - nb->gz;
			const float l = std::sqrt(dx * dx + dz * dz);
			const float zx = in.b[6], zz = in.b[8], zl = std::sqrt(zx * zx + zz * zz);
			if (l > 1e-3f && zl > 1e-3f && (zx * dx + zz * dz) / (l * zl) < 0.99f) orient_ok = false;
		}
		printf("      attract only_near: %zu branches, %zu in the inner half of the ring, %zu in the outer half\n", att[1].size(), inner_ring, outer_ring);
		CHECK(ring_ok, "D9: only_near keeps every instance between min_distance and max_distance of a target");
		CHECK(inner_ring > outer_ring, "D9: denser close to the target, fading toward max_distance");
		CHECK(orient_ok, "D9: orient away points local +Z away from the nearest target");

		// D9 attract, not only near, strength 3: normal density far away, about 3x right at the target
		LayerParams bs = g; bs.name = "boost"; bs.seed = 204; bs.density = 0.5f;
		AttractRule a3; a3.layer = 0; a3.max_distance = 3.f; a3.only_near = false; a3.strength = 3.f; a3.softness = 0.f; // hard ring
		bs.attract = { a3 };
		LayerParams bp = bs; bp.attract.clear();
		std::vector<std::vector<Instance>> boost, base_b;
		run({ big, bs }, boost);
		run({ big, bp }, base_b);
		size_t far_b = 0, far_p = 0, near_b = 0, near_p = 0;
		for (auto &in : boost[1]) if (inner(in)) (edge_dist(in, boost[0]) <= 3.f ? near_b : far_b)++;
		for (auto &in : base_b[1]) if (inner(in)) (edge_dist(in, base_b[0]) <= 3.f ? near_p : far_p)++;
		const float rf = (float)far_b / std::max<size_t>(1, far_p), rn = (float)near_b / std::max<size_t>(1, near_p);
		printf("      attract strength 3: far %zu vs %zu (x%.2f), near %zu vs %zu (x%.2f)\n", far_b, far_p, rf, near_b, near_p, rn);
		CHECK(rf > 0.85f && rf < 1.15f, "D9: away from targets the density stays as set");
		CHECK(rn > 2.5f && rn < 3.5f, "D9: strength 3 triples the density near the target");

		// seams: a cell generated alone equals the same cell in a full run
		{
			Scene s2; s2.terrain = &tv; s2.layers = { big, br };
			CellGenerator lone(s2);
			CellResult r = lone.generate(5, 3);
			size_t match = 0, total = 0;
			for (auto &in : att[1]) {
				if ((int)std::floor(in.gx / 32.f) != 5 || (int)std::floor(in.gz / 32.f) != 3) continue;
				total++;
				for (auto &q : r.per_layer[1]) if (q.ox == in.ox && q.oz == in.oz) { match++; break; }
			}
			CHECK(total == r.per_layer[1].size() && match == total, "D9: a cell alone matches the full run (no seams)");
		}
	}

	// D8: variants from one scene
	{
		CHECK(variant_is_helper("_ground") && !variant_is_helper("Pine") && !variant_is_helper(""), "D8: '_' children are helpers");
		CHECK(variant_lod_index("Pine_LOD0") == 0 && variant_lod_index("PineLOD3") == 3 && variant_lod_index("Pine") == -1 && variant_lod_index("LODx") == -1 && variant_lod_index("Pine_LOD") == -1,
				"D8: LOD suffix like Terrain3D's *LOD# (digit only)");
		const std::vector<std::string> f = variant_file_names({ "Rock A", "Rock_A", "a/b:c", "..." });
		CHECK(f[0] == "Rock_A" && f[1] == "Rock_A_2" && f[2] == "a_b_c" && f[3] == "variant", "D8: safe, unique variant file names");
		const VariantSyncPlan p = plan_variant_sync({ "Pine", "Oak", "Birch" }, { { "Pine", 7 }, { "Fir", 9 }, { "Oak", 3 }, { "Elm", 4 } });
		CHECK(p.update.size() == 2 && p.update[0].first == "Pine" && p.update[0].second == 7 && p.update[1].second == 3, "D8 sync: variants matched by name keep their mesh id");
		CHECK(p.add.size() == 1 && p.add[0] == "Birch", "D8 sync: new children become new variants");
		CHECK(p.missing.size() == 2 && p.missing[0] == 4 && p.missing[1] == 9, "D8 sync: removed children are reported (not removed yet)");
		bool uni = true;
		for (int k = 0; k < 1000; k++) {
			const float u = (float)k / 1000.f;
			if (pick_weighted({}, 3, u) != (int)(u * 3) % 3) uni = false;
		}
		CHECK(uni, "D8: no weights = the old uniform pick (instances do not change)");
		int hist[3] = { 0, 0, 0 };
		for (int k = 0; k < 10000; k++) hist[pick_weighted({ 1.f, 0.f, 3.f }, 3, (k + 0.5f) / 10000.f)]++;
		CHECK(hist[1] == 0 && std::abs(hist[0] - 2500) < 10 && std::abs(hist[2] - 7500) < 10, "D8: weights 1/0/3 give 25 % / 0 % / 75 %");
		CHECK(pick_weighted({ 2.f }, 3, 0.99f) == 2 && pick_weighted({ 0.f, 0.f }, 2, 0.7f) == 1, "D8: missing weights count as 1, all zero = uniform");
		// in the generator
		LayerParams v; v.name = "v"; v.seed = 301; v.density = 0.5f; v.footprint = 0.1f; v.mesh_ids = { 10, 11 };
		LayerParams vw = v; vw.mesh_weights = { 0.f, 1.f };
		Scene s1; s1.terrain = &tv; s1.layers = { v };
		Scene s2; s2.terrain = &tv; s2.layers = { vw };
		CellGenerator g1(s1), g2(s2);
		CellResult r1 = g1.generate(2, 2), r2 = g2.generate(2, 2);
		bool only11 = !r2.per_layer[0].empty() && r1.per_layer[0].size() == r2.per_layer[0].size();
		for (auto &in : r2.per_layer[0]) if (in.mesh_slot != 1) only11 = false;
		CHECK(only11, "D8: weight 0 removes a variant, positions stay the same");
	}

	// F1: delta store, mounds, on-the-fly heights, protect
	{
		DeltaStore ds;
		std::vector<float> c(DeltaStore::PIXELS, 0.f);
		c[5] = 0.25f; c[1023] = -1.5f;
		ds.put(-1, 2, c.data());
		std::vector<float> z(DeltaStore::PIXELS, 0.f);
		ds.put(4, 4, z.data()); // all zero: not stored
		DeltaStore back;
		const bool parsed = DeltaStore::parse(ds.serialize(), back);
		CHECK(parsed && back.cells.size() == 1 && back.find(-1, 2) && (*back.find(-1, 2))[5] == 0.25f && back.at(-32 + 31, 64 + 31) == -1.5f && back.at(-32 + 5, 64) == 0.25f,
				"F1: delta store round trip, zero cells dropped, pixel lookup");
		CHECK(!DeltaStore::parse("XXXX12345678", back), "F1: a foreign file is refused");
		std::vector<float> reg(64 * 64, 10.f);
		DeltaStore d2; std::vector<float> one(DeltaStore::PIXELS, 2.f); d2.put(3, 1, one.data()); // region (1, 0) of size 64 holds cells 2..3 x 0..1
		d2.add_into_region(1, 0, 64, reg.data(), -1.f);
		CHECK(reg[(32 + 0) * 64 + 32] == 8.f && reg[0] == 10.f && reg[63 * 64 + 63] == 8.f, "F1: a node's delta is taken out of a region's heights");

		LayerParams rk; rk.name = "rk"; rk.seed = 401; rk.density = 0.004f; rk.min_spacing = 10.f; rk.footprint = 1.f; rk.scale_min = 1.f; rk.scale_max = 1.f; rk.mesh_ids = { 0 };
		rk.influence.enabled = true; rk.influence.height = 0.5f; rk.influence.shape = 0; rk.influence.offset = 0.f; rk.influence.falloff = 2.f;
		rk.influence.height_random = 0.f; rk.influence.size_random = 0.f; rk.influence.noise_amount = 0.f; rk.influence.bumpiness = 0.f;
		LayerParams gr; gr.name = "gr"; gr.seed = 402; gr.density = 2.f; gr.footprint = 0.05f; gr.scale_min = 1.f; gr.scale_max = 1.f; gr.mesh_ids = { 1 };
		Scene sm; sm.terrain = &tv; sm.layers = { rk, gr };
		auto delta_of = [](CellGenerator &gen, const Scene &sc_, int cx, int cz, std::vector<float> &out) {
			CellGround cg;
			gen.cell_ground(cx, cz, cg);
			std::vector<int> tex(1024);
			std::vector<float> bl(1024);
			out.assign(1024, 0.f);
			finish_cell_ground(sc_, cx, cz, cg, out.data(), tex.data(), bl.data());
		};
		CellGenerator g(sm);
		std::vector<Instance> rocks_all, grass_all;
		for (int cz = 1; cz < 5; cz++) for (int cx = 1; cx < 5; cx++) {
			CellResult r = g.generate(cx, cz);
			rocks_all.insert(rocks_all.end(), r.per_layer[0].begin(), r.per_layer[0].end());
			grass_all.insert(grass_all.end(), r.per_layer[1].begin(), r.per_layer[1].end());
		}
		// delta of one cell vs a direct evaluation
		bool delta_ok = !rocks_all.empty();
		float peak = 0.f;
		for (int cz = 1; cz < 5 && delta_ok; cz++) for (int cx = 1; cx < 5; cx++) {
			std::vector<float> out;
			delta_of(g, sm, cx, cz, out);
			for (int j = 0; j < 32; j++) for (int i = 0; i < 32; i++) {
				const float x = (float)(cx * 32 + i), zz = (float)(cz * 32 + j);
				float e = 0.f;
				for (auto &o : rocks_all) e = std::max(e, influence_value(rk, o, x, zz));
				if (std::fabs(e - out[j * 32 + i]) > 1e-4f && x > 40 && x < 120 && zz > 40 && zz < 120) delta_ok = false;
				peak = std::max(peak, out[j * 32 + i]);
			}
		}
		CHECK(delta_ok && std::fabs(peak - 0.5f) < 1e-3f, "F1: cell delta = highest mound at every pixel, peak = mound height");
		// grass sits on the mounds
		bool sits = true;
		size_t on_mound = 0;
		for (auto &gi : grass_all) {
			if (gi.gx < 40.f || gi.gx > 120.f || gi.gz < 40.f || gi.gz > 120.f) continue; // rocks of uncollected cells nearby
			float e = 0.f;
			for (auto &o : rocks_all) e = std::max(e, influence_value(rk, o, gi.gx, gi.gz));
			TerrainSample ts; TerrainView::Cursor cur; sample_terrain(tv, gi.gx, gi.gz, ts, cur);
			if (std::fabs(gi.oy - (ts.y + e)) > 1e-3f) sits = false;
			on_mound += e > 0.1f ? 1 : 0;
		}
		printf("      mounds: %zu rocks, %zu of %zu grass instances stand on a mound\n", rocks_all.size(), on_mound, grass_all.size());
		CHECK(sits && on_mound > 0, "F1: a later layer stands on the mounds of earlier layers (no buried grass)");
		// dips go down, overlap takes the deepest
		LayerParams dp = rk; dp.influence.type = 1;
		Instance o1{}; o1.gx = 0; o1.gz = 0; o1.r = 2.f; // scale 2
		CHECK(std::fabs(influence_value(dp, o1, 0.f, 0.f) + 1.f) < 1e-5f && influence_value(dp, o1, 6.1f, 0.f) == 0.f && influence_value(dp, o1, 3.f, 0.f) < 0.f,
				"F1: dip lowers, size and depth scale with the instance");
		// protect: a square over half the area masks the delta inside, the other half is unchanged
		Scene sp = sm;
		sp.protect.push_back(build_mask({ { 0.f, 0.f }, { 96.f, 0.f }, { 96.f, 200.f }, { 0.f, 200.f } }, 4.f));
		CellGenerator gp(sp);
		float in_max = 0.f, out_diff = 0.f;
		for (int cz = 1; cz < 5; cz++) for (int cx = 1; cx < 5; cx++) {
			std::vector<float> a, b;
			delta_of(gp, sp, cx, cz, a);
			delta_of(g, sm, cx, cz, b);
			for (int j = 0; j < 32; j++) for (int i = 0; i < 32; i++) {
				const float x = (float)(cx * 32 + i);
				if (x > 2.f && x < 92.f) in_max = std::max(in_max, std::fabs(a[j * 32 + i]));
				if (x > 97.f) out_diff = std::max(out_diff, std::fabs(a[j * 32 + i] - b[j * 32 + i]));
			}
		}
		std::vector<Instance> gprot;
		for (int cz = 1; cz < 5; cz++) for (int cx = 1; cx < 5; cx++) { CellResult r = gp.generate(cx, cz); gprot.insert(gprot.end(), r.per_layer[1].begin(), r.per_layer[1].end()); }
		bool prot_grass = true;
		for (auto &gi : gprot) {
			if (gi.gx < 2.f || gi.gx > 92.f) continue;
			TerrainSample ts; TerrainView::Cursor cur; sample_terrain(tv, gi.gx, gi.gz, ts, cur);
			if (std::fabs(gi.oy - ts.y) > 1e-3f) prot_grass = false;
		}
		printf("      protect: max change inside %.5f m, max difference outside %.5f m\n", in_max, out_diff);
		CHECK(in_max < 1e-6f && out_diff < 1e-6f, "D5: protect masks terrain changes inside (feathered edge), nothing changes outside");
		CHECK(prot_grass, "D5: inside a protect area later layers stand on the untouched terrain");
		CHECK(gp.generate(3, 3).per_layer[1].size() == g.generate(3, 3).per_layer[1].size(), "D5: protect does not block scattering");
		// areas limited to some layers
		auto mask = build_mask({ { 0.f, 0.f }, { 96.f, 0.f }, { 96.f, 200.f }, { 0.f, 200.f } }, 4.f);
		Scene sl = sm, sg = sm, sh = sm;
		sl.layers[0].protect.push_back(mask); // the layer with the mounds
		sg.layers[1].protect.push_back(mask); // the grass: has no terrain changes
		sh.layers[1].holes.push_back(build_mask({ { 0.f, 0.f }, { 96.f, 0.f }, { 96.f, 200.f }, { 0.f, 200.f } }, 0.f)); // a hole for the grass only
		CellGenerator gl(sl), gg(sg), gh(sh);
		float own_diff = 0.f, other_diff = 0.f;
		bool cut = true, rocks_same = true, grass_outside = true;
		for (int cz = 1; cz < 5; cz++) for (int cx = 1; cx < 5; cx++) {
			std::vector<float> all, one, other, none;
			delta_of(gp, sp, cx, cz, all);
			delta_of(gl, sl, cx, cz, one);
			delta_of(gg, sg, cx, cz, other);
			delta_of(g, sm, cx, cz, none);
			for (int k = 0; k < 1024; k++) {
				own_diff = std::max(own_diff, std::fabs(all[k] - one[k]));
				other_diff = std::max(other_diff, std::fabs(other[k] - none[k]));
			}
			CellResult r = gh.generate(cx, cz), r0 = g.generate(cx, cz);
			rocks_same = rocks_same && r.per_layer[0].size() == r0.per_layer[0].size();
			size_t out = 0, out0 = 0;
			for (auto &gi : r.per_layer[1]) { if (gi.gx < 94.f) cut = false; if (gi.gx > 100.f) out++; }
			for (auto &gi : r0.per_layer[1]) if (gi.gx > 100.f) out0++;
			grass_outside = grass_outside && out == out0;
		}
		CHECK(own_diff < 1e-4f, "protect limited to a layer holds its mounds back like a full protect area");
		CHECK(other_diff == 0.f, "protect limited to another layer changes nothing");
		CHECK(cut && rocks_same && grass_outside, "a hole limited to a layer removes only that layer, only inside");
	}

	// F1: object-shaped mounds and randomness
	{
		// a 4 x 1 m box (long along local X), 2 m tall
		auto box = [](float hx, float hz, float h) {
			std::vector<float> t;
			auto quad = [&](float ax, float ay, float az, float bx, float by, float bz, float cx, float cy, float cz, float dx, float dy, float dz) {
				float q[] = { ax, ay, az, bx, by, bz, cx, cy, cz, ax, ay, az, cx, cy, cz, dx, dy, dz };
				t.insert(t.end(), q, q + 18);
			};
			quad(-hx, 0, -hz, hx, 0, -hz, hx, 0, hz, -hx, 0, hz); // bottom
			quad(-hx, h, -hz, hx, h, -hz, hx, h, hz, -hx, h, hz); // top (above the slice)
			quad(-hx, 0, -hz, hx, 0, -hz, hx, h, -hz, -hx, h, -hz);
			quad(-hx, 0, hz, hx, 0, hz, hx, h, hz, -hx, h, hz);
			return t;
		};
		auto fp = build_footprint(box(2.f, 0.5f, 2.f), 0.3f);
		CHECK(fp && fp->distance(0.f, 0.f) < -0.3f && std::fabs(fp->distance(3.f, 0.f) - 1.f) < 0.15f && std::fabs(fp->distance(0.f, 1.5f) - 1.f) < 0.15f && std::fabs(fp->extent - 2.06f) < 0.2f,
				"F1: footprint of a box: inside < 0, 1 m beyond each side ~ 1 m, extent = half diagonal");
		// a tree: thin trunk at the bottom, a wide canopy higher up: the outline is the trunk
		std::vector<float> tree = box(0.2f, 0.2f, 3.f);
		std::vector<float> canopy = box(3.f, 3.f, 1.f);
		for (size_t i = 1; i < canopy.size(); i += 3) canopy[i] += 3.f;
		tree.insert(tree.end(), canopy.begin(), canopy.end());
		auto tf = build_footprint(tree, 0.3f);
		CHECK(tf && tf->extent < 0.5f && tf->distance(1.f, 0.f) > 0.7f, "F1: only the base slice counts (a tree's outline is its trunk, not its canopy)");

		LayerParams L; L.name = "b"; L.footprint = 1.f; L.scale_min = L.scale_max = 1.f; L.mesh_ids = { 0 };
		L.influence.enabled = true; L.influence.shape = 1; L.influence.height = 1.f; L.influence.offset = 0.f; L.influence.falloff = 1.f;
		L.influence.height_random = 0.f; L.influence.size_random = 0.f; L.influence.noise_amount = 0.f; L.influence.bumpiness = 0.f;
		L.outline_extent = fp->extent;
		L.footprints = { fp };
		Instance o{}; o.gx = 10.f; o.gz = 10.f; o.r = 1.f; o.mesh_slot = 0;
		o.b[0] = 1; o.b[4] = 1; o.b[8] = 1; // identity
		const float along = influence_value(L, o, 12.5f, 10.f), across = influence_value(L, o, 10.f, 11.0f), far_ = influence_value(L, o, 10.f, 12.f);
		CHECK(along > 0.2f && across > 0.2f && far_ < 0.01f && influence_value(L, o, 13.6f, 10.f) < 0.01f, "F1: the mound follows the box (long side long, short side short)");
		Instance r = o; // yawed 90 degrees: x axis -> world -Z... long side now along world Z
		r.b[0] = 0; r.b[2] = -1; r.b[6] = 1; r.b[8] = 0;
		CHECK(influence_value(L, r, 10.f, 12.5f) > 0.2f && influence_value(L, r, 12.f, 10.f) < 0.01f, "F1: the outline turns with the instance");
		Instance big = o; for (float &v : big.b) v *= 2.f; big.r = 2.f;
		CHECK(influence_value(L, big, 15.f, 10.f) > 0.2f, "F1: the outline grows with the instance's scale");
		// randomness: same instance = same value, different instances differ, noise wobbles the edge
		LayerParams R = L; R.influence.height_random = 0.5f; R.influence.noise_amount = 0.3f; R.influence.bumpiness = 0.3f; R.influence.seed = 7; R.influence.noise_scale = 0.3f;
		Instance o2 = o; o2.gx = 40.f;
		const float a1 = influence_value(R, o, 10.f, 10.f), a2 = influence_value(R, o, 10.f, 10.f), b1 = influence_value(R, o2, 40.f, 10.f);
		float emin = 1e9f, emax = -1e9f; // where does the mound end along +x at different z rows (inside the long side)?
		for (int k = -4; k <= 4; k++) {
			float e = 0.f;
			for (float x = 12.f; x < 15.f; x += 0.02f) if (influence_value(R, o, x, 10.f + k * 0.1f) > 0.001f) e = x;
			emin = std::min(emin, e); emax = std::max(emax, e);
		}
		printf("      random: same instance %.3f / %.3f, other instance %.3f; noisy edge between x = %.2f and %.2f\n", a1, a2, b1, emin, emax);
		CHECK(a1 == a2 && std::fabs(a1 - b1) > 1e-3f, "F1: randomness is per instance and deterministic");
		CHECK(emax - emin > 0.02f, "F1: noise makes the edge irregular");
	}

	// D6 rest and D2 paint
	{
		LayerParams L; L.name = "f"; L.footprint = 1.f; L.scale_min = L.scale_max = 1.f; L.mesh_ids = { 0 };
		L.influence.enabled = true; L.influence.shape = 0; L.influence.offset = 0.f; L.influence.falloff = 2.f;
		L.influence.height_random = 0.f; L.influence.size_random = 0.f; L.influence.noise_amount = 0.f; L.influence.bumpiness = 0.f;
		Instance o{}; o.gx = 0.f; o.gz = 0.f; o.r = 1.f; o.gy = 5.f; o.b[0] = o.b[4] = o.b[8] = 1.f;
		// flatten: full inside the shape, fades out; levels toward the instance's base height
		L.influence.type = 2; L.influence.height = 1.f;
		InflAcc a; influence_add(L, o, 0.5f, 0.f, a);
		InflAcc b; influence_add(L, o, 2.f, 0.f, b);
		InflAcc c; influence_add(L, o, 3.5f, 0.f, c);
		CHECK(std::fabs(a.result(3.f) - 2.f) < 1e-5f && std::fabs(a.result(8.f) + 3.f) < 1e-5f && b.fw > 0.f && b.fw < 1.f && !c.any(),
				"D6 flatten: levels to the instance's base inside, blends out over falloff");
		// a mound next to a flatten: flatten wins where it is stronger
		InflAcc m; m.pos = 0.4f; influence_add(L, o, 0.f, 0.f, m);
		CHECK(std::fabs(m.result(4.f) - 1.f) < 1e-5f, "D6 flatten: overrides other changes where it is at full strength");
		// sink: only inside the shape
		L.influence.type = 3; L.influence.height = 0.5f; L.influence.falloff = 0.5f;
		CHECK(influence_value(L, o, 0.f, 0.f) < -0.49f && influence_value(L, o, 1.05f, 0.f) == 0.f && influence_value(L, o, 0.75f, 0.f) < 0.f && influence_value(L, o, 0.75f, 0.f) > -0.5f,
				"D6 sink: lowers only inside the shape, fading toward its edge");
		// profile curve: a flat plateau that drops at the very end
		L.influence.type = 0; L.influence.falloff = 2.f; L.influence.profile = { 1.f, 1.f, 1.f, 1.f, 0.f };
		CHECK(std::fabs(influence_value(L, o, 2.4f, 0.f) - 0.5f) < 1e-4f && influence_value(L, o, 2.99f, 0.f) < 0.05f, "D6 profile curve shapes the slope");
		L.influence.profile.clear();
		// sit on mound: instance raised by its own mound
		{
			LayerParams rk = L; rk.name = "rk"; rk.seed = 501; rk.density = 0.004f; rk.min_spacing = 10.f; rk.influence.height = 0.5f;
			Scene a1; a1.terrain = &tv; a1.layers = { rk };
			LayerParams rk2 = rk; rk2.influence.sit = 1;
			Scene a2; a2.terrain = &tv; a2.layers = { rk2 };
			CellGenerator g1(a1), g2(a2);
			auto r1 = g1.generate(3, 3).per_layer[0], r2 = g2.generate(3, 3).per_layer[0];
			bool up = !r1.empty() && r1.size() == r2.size();
			for (size_t i = 0; up && i < r1.size(); i++) up = std::fabs(r2[i].oy - r1[i].oy - 0.5f) < 1e-4f;
			CHECK(up, "D6 sit on mound: the instance stands on top of its own mound");
		}
		// slopes include the mounds: grass on a big mound's flank leans
		{
			LayerParams rk = L; rk.name = "rk"; rk.seed = 502; rk.density = 0.004f; rk.min_spacing = 10.f; rk.influence.height = 2.f; rk.influence.falloff = 3.f;
			LayerParams gr; gr.name = "gr"; gr.seed = 503; gr.density = 1.f; gr.footprint = 0.05f; gr.scale_min = gr.scale_max = 1.f; gr.mesh_ids = { 1 }; gr.align_to_normal = 1.f;
			Scene sc2; sc2.terrain = &tv; sc2.layers = { rk, gr };
			CellGenerator gg(sc2);
			auto r = gg.generate(3, 3);
			size_t leaning = 0;
			for (auto &gi : r.per_layer[1]) {
				float e = 0.f; const Instance *near_ = nullptr;
				for (auto &oo : r.per_layer[0]) { const float v = influence_value(rk, oo, gi.gx, gi.gz); if (v > e) { e = v; near_ = &oo; } }
				if (!near_ || e < 0.3f || e > 1.7f) continue; // on a flank
				TerrainSample ts; TerrainView::Cursor cur; sample_terrain(tv, gi.gx, gi.gz, ts, cur);
				const float uy = gi.b[4]; // up vector y (scale 1)
				if (uy < ts.ny - 0.05f) leaning++;
			}
			printf("      %zu grass instances on mound flanks lean more than the terrain alone\n", leaning);
			CHECK(leaning > 0, "D6: slopes and align_to_normal include the mounds");
		}
		// paint: textures, mix, strength, clear_under
		LayerParams P = L; P.influence.enabled = false; P.paint.enabled = true; P.paint.count = 2; P.paint.ids[0] = 4; P.paint.ids[1] = 6;
		P.paint.weights[0] = 1.f; P.paint.weights[1] = 1.f; P.paint.offset = 1.f; P.paint.falloff = 1.f; P.paint.strength = 0.8f; P.paint.noise_amount = 0.f; P.paint.mix_scale = 1.f;
		int c4 = 0, c6 = 0;
		for (int i = 0; i < 2000; i++) {
			PaintAcc pa; const float x = 0.5f * std::cos(i * 0.7f) * (i % 7) / 7.f, z = 0.5f * std::sin(i * 0.7f) * (i % 5) / 5.f;
			Instance q = o; q.gx = (float)(i % 40) * 10.f; q.gz = (float)(i / 40) * 10.f;
			paint_add(P, q, q.gx + x, q.gz + z, pa);
			int tex; float bl; pa.result(q.gx + x, q.gz + z, tex, bl);
			if (tex == 4) c4++;
			if (tex == 6) c6++;
			if (std::fabs(bl - 0.8f) > 1e-5f) c4 = -100000;
		}
		printf("      paint mix: texture 4 x%d, texture 6 x%d\n", c4, c6);
		CHECK(c4 > 400 && c6 > 400, "D2 paint: both textures appear, mixed by noise, at the set strength");
		PaintAcc far_; paint_add(P, o, 3.5f, 0.f, far_); int tf; float bf; far_.result(3.5f, 0.f, tf, bf);
		CHECK(tf == -1, "D2 paint: nothing beyond offset + falloff");
		LayerParams C = P; C.name = "boulder"; C.paint.clear_under = true; C.paint.strength = 0.f;
		PaintAcc pc; paint_add(P, o, 0.f, 0.f, pc); paint_add(C, o, 0.f, 0.f, pc); int tc; float bc; pc.result(0.f, 0.f, tc, bc);
		CHECK(tc == -1, "D6 clear_ground_layers: no paint of other layers under a clearing instance");
		// store: paint, hand edit wins, remove restores
		PaintStore ps;
		std::vector<uint32_t> cur(1024, (3u << 27) | (3u << 22)); // base 3, overlay 3, blend 0
		std::vector<int> tex(1024, -1); std::vector<float> bl(1024, 0.f);
		tex[0] = 4; bl[0] = 1.f; tex[1] = 4; bl[1] = 0.5f;
		ps.apply_cell(0, 0, cur.data(), tex.data(), bl.data());
		const bool painted = ctl::overlay(cur[0]) == 4 && ctl::blend(cur[0]) == 255 && ctl::blend(cur[1]) == 128 && (cur[0] >> 27) == 3 && cur[2] == ((3u << 27) | (3u << 22));
		cur[1] = (7u << 27); // you paint pixel 1 by hand
		std::vector<int> none(1024, -1);
		ps.apply_cell(0, 0, cur.data(), none.data(), bl.data());
		CHECK(painted && cur[0] == ((3u << 27) | (3u << 22)) && cur[1] == (7u << 27) && ps.empty(), "D2 paint store: only overlay + blend change, removal restores, a hand edit is kept");
		ps.apply_cell(2, -1, cur.data(), tex.data(), bl.data());
		PaintStore back; const bool okp = PaintStore::parse(ps.serialize(), back);
		std::vector<uint32_t> reg(64 * 64, 9u);
		for (int j = 0; j < 32; j++) for (int i = 0; i < 32; i++) reg[(32 + j) * 64 + i] = cur[j * 32 + i]; // region (1, -1) of size 64: cell (2, -1) at top-left
		back.restore_into_region(1, -1, 64, reg.data());
		CHECK(okp && back.cells.size() == 1 && reg[32 * 64 + 0] == ((3u << 27) | (3u << 22)) && reg[0] == 9u, "D2 paint store: round trip, a node's paint taken out of a region (start terrain)");
	}

	// D3: paths
	{
		auto line = [](float x0, float z0, float x1, float z1, float y, float hw, float sh) {
			PathDef P;
			const int n = 40;
			for (int i = 0; i <= n; i++) {
				PathSample q; q.x = x0 + (x1 - x0) * i / n; q.z = z0 + (z1 - z0) * i / n; q.y = y; q.hw = hw; q.sh = sh;
				P.s.push_back(q);
			}
			P.edge_noise = 0.f;
			return P;
		};
		PathField f;
		PathDef river = line(0.f, 50.f, 200.f, 50.f, 2.f, 3.f, 2.f); // along X at z = 50, centre height 2 m
		river.depth = 1.5f;
		f.paths.push_back(river);
		f.build();
		std::vector<PathHit> tmp;
		const float mid = f.carve(100.f, 50.f, 5.f, tmp), bank = f.carve(100.f, 52.9f, 5.f, tmp), sh1 = f.carve(100.f, 54.f, 5.f, tmp), out = f.carve(100.f, 55.5f, 5.f, tmp);
		printf("      river: centre %.2f, near the edge %.2f, shoulder %.2f, beyond %.2f (terrain at 5 m)\n", mid, bank, sh1, out);
		CHECK(std::fabs(mid - (2.f - 1.5f - 5.f)) < 1e-4f && bank > mid && bank < -2.9f && sh1 > bank && sh1 < 0.f && out == 0.f,
				"D3 carve: channel at centre height minus depth, bowl-shaped banks, shoulder blends back, untouched beyond");
		{ // a road mesh's edges: the ground stays flat 1.7 m beyond the path's edge, then the same shoulder starts
			PathField r0, r1;
			PathDef road = line(0.f, 50.f, 200.f, 50.f, 2.f, 3.f, 2.f);
			r0.paths.push_back(road);
			road.flat = 1.7f;
			r1.paths.push_back(road);
			r0.build();
			r1.build();
			bool flat = true, same = true;
			for (float d = 0.f; d <= 4.7f; d += 0.1f) flat = flat && std::fabs(r1.carve(100.f, 50.f + d, 5.f, tmp) + 3.f) < 1e-4f;
			for (float d = 3.05f; d <= 6.f; d += 0.1f) same = same && std::fabs(r1.carve(100.f, 50.f + d + 1.7f, 5.f, tmp) - r0.carve(100.f, 50.f + d, 5.f, tmp)) < 1e-3f;
			Hasher h0, h1;
			hash_path(h0, r0.paths[0]);
			hash_path(h1, r1.paths[0]);
			CHECK(flat && same && h0.h != h1.h, "road mesh: flat ground under its edges, the shoulder moved out as it is");
		}
		{
			// stepped bed with a wide shoulder: a 1 m fall at x = 100 (bed 2 m above it, 1 m below), the unstepped slope at
			// 3 m. With step_reach -1 the fall is carried out across the 20 m shoulder as a terrace (as before); with 3 m the
			// bank next to the channel still steps, but 12 m out both sides of the fall get the same height (no terrace)
			PathDef st = line(0.f, 50.f, 200.f, 50.f, 2.f, 3.f, 20.f);
			st.depth = 1.5f;
			for (PathSample &q : st.s) {
				q.y = q.x < 100.f ? 2.f : 1.f;
				q.ys = 3.f;
			}
			PathField fs;
			fs.paths.push_back(st);
			fs.build();
			PathDef plain = st;
			for (PathSample &q : plain.s) q.ys = NAN;
			PathField fp;
			fp.paths.push_back(plain);
			fp.build();
			const float ground = 6.f;
			const float far_up = fs.carve(50.f, 65.f, ground, tmp), far_down = fs.carve(150.f, 65.f, ground, tmp);
			const bool same_as_before = far_up == fp.carve(50.f, 65.f, ground, tmp) && far_down == fp.carve(150.f, 65.f, ground, tmp) &&
					fs.carve(150.f, 53.2f, ground, tmp) == fp.carve(150.f, 53.2f, ground, tmp);
			fs.paths[0].step_reach = 3.f;
			fs.build();
			const float r_up = fs.carve(50.f, 65.f, ground, tmp), r_down = fs.carve(150.f, 65.f, ground, tmp);
			const float bank_up = fs.carve(50.f, 53.1f, ground, tmp), bank_down = fs.carve(150.f, 53.1f, ground, tmp);
			const bool channel_same = fs.carve(150.f, 50.f, ground, tmp) == fp.carve(150.f, 50.f, ground, tmp);
			printf("      stepped shoulder 12 m out: terrace %.3f m (all of it) -> %.3f m (3 m); at the bank %.3f m\n", far_up - far_down, r_up - r_down, bank_up - bank_down);
			CHECK(same_as_before && far_up - far_down > 0.2f, "step width -1: the whole shoulder steps, exactly as before the setting");
			CHECK(std::fabs(r_up - r_down) < 1e-4f && bank_up - bank_down > 0.9f && channel_same,
					"step width 3 m: the channel and the bank beside it step, the shoulder beyond follows the unstepped slope");
		}
		// a road crossing later wins (ford)
		PathDef road = line(100.f, 0.f, 100.f, 200.f, 4.f, 2.f, 1.f);
		f.paths.push_back(road);
		f.build();
		CHECK(std::fabs(f.carve(100.f, 50.f, 5.f, tmp) - (4.f - 5.f)) < 1e-4f && std::fabs(f.carve(60.f, 50.f, 5.f, tmp) - mid) < 1e-4f,
				"D3 junction: the later path wins where they overlap, the river is untouched elsewhere");
		// paint: centre and shoulder textures
		f.paths[0].n_center = 1; f.paths[0].center_tex[0] = 8; f.paths[0].n_shoulder = 1; f.paths[0].shoulder_tex[0] = 9;
		int tx; float w;
		f.paint(30.f, 50.f, tx, w, tmp); const bool pc = tx == 8 && w > 0.99f;
		f.paint(30.f, 54.f, tx, w, tmp); const bool ps = tx == 9 && w > 0.f && w < 1.f;
		f.paint(30.f, 56.f, tx, w, tmp); const bool pn = tx == -1;
		CHECK(pc && ps && pn, "D3 paint: centre texture on the path, shoulder texture beside it, nothing beyond");
		{
			float lo = 1.f, hi = 0.f, edge_mid = 0.f;
			PathField fb = f; fb.paths[0].blend_noise = 0.6f; fb.paths[0].noise_scale = 2.f;
			for (int i = 0; i < 200; i++) { fb.paint(5.f + i * 0.7f, 50.f, tx, w, tmp); lo = std::min(lo, w); hi = std::max(hi, w); }
			PathField fc = f; fc.paths[0].center_falloff = 2.f; fc.paths[0].n_shoulder = 0;
			fc.paint(30.f, 53.f, tx, edge_mid, tmp); // right at the edge of the flat part: half way through the fade
			CHECK(hi - lo > 0.2f && std::fabs(edge_mid - 0.5f) < 0.05f, "D3 paint: blend_noise varies the strength, center_falloff gives a soft edge");
		}
		// scatter rules
		Scene sp; sp.terrain = &tv;
		PathField f2; f2.paths.push_back(line(0.f, 128.f, 256.f, 128.f, 0.f, 3.f, 2.f)); f2.paths[0].clearance = 2.f; f2.build();
		sp.paths = std::make_shared<PathField>(f2);
		LayerParams g; g.name = "g"; g.seed = 601; g.density = 1.f; g.footprint = 0.05f; g.scale_min = g.scale_max = 1.f; g.mesh_ids = { 0 };
		auto run = [&](int rule, std::vector<Instance> &out) {
			LayerParams L = g; L.path_rule = rule; L.path_distance = 4.f;
			Scene s2 = sp; s2.layers = { L };
			CellGenerator gen(s2);
			for (int cz = 3; cz < 5; cz++) for (int cx = 1; cx < 6; cx++) { auto r = gen.generate(cx, cz); out.insert(out.end(), r.per_layer[0].begin(), r.per_layer[0].end()); }
		};
		std::vector<Instance> av, on, nr, ig;
		run(0, av); run(2, on); run(3, nr); run(1, ig);
		bool av_ok = true, on_ok = !on.empty(), nr_ok = !nr.empty();
		size_t av_edge = 0, ig_edge = 0;
		for (auto &in : av) {
			const float e = std::fabs(in.gz - 128.f) - 3.f;
			if (e < 0.f) av_ok = false;
			if (e < 2.f) { av_edge++; if (std::sqrt(in.b[0] * in.b[0] + in.b[1] * in.b[1] + in.b[2] * in.b[2]) > 0.95f) av_ok = false; }
		}
		for (auto &in : ig) if (std::fabs(in.gz - 128.f) - 3.f >= 0.f && std::fabs(in.gz - 128.f) - 3.f < 2.f) ig_edge++;
		for (auto &in : on) if (std::fabs(in.gz - 128.f) >= 3.f) on_ok = false;
		for (auto &in : nr) { const float e = std::fabs(in.gz - 128.f) - 3.f; if (e < 0.f || e >= 4.f) nr_ok = false; }
		printf("      path rules: avoid %zu (%zu near the edge, ignoring paths %zu there), only-on %zu, near %zu\n", av.size(), av_edge, ig_edge, on.size(), nr.size());
		CHECK(av_ok && av_edge < ig_edge, "D3 avoid: nothing on the path, thinner and smaller toward it");
		CHECK(on_ok, "D3 only on paths: everything stands on the path");
		CHECK(nr_ok, "D3 near paths: everything within path_distance of the edge");
		// per-path layer rules (TerrainPath.layer_rules): this path's own rule for a layer, with its own range and falloff
		auto run_rules = [&](int layer_rule, std::vector<PathLayerRule> rules, std::vector<Instance> &out) {
			LayerParams L = g; L.path_rule = layer_rule; L.path_distance = 4.f;
			Scene s2 = sp;
			PathField fr = f2; fr.paths[0].layer_rules = rules; fr.build();
			s2.paths = std::make_shared<PathField>(fr);
			s2.layers = { L };
			CellGenerator gen(s2);
			for (int cz = 3; cz < 5; cz++) for (int cx = 1; cx < 6; cx++) { auto r = gen.generate(cx, cz); out.insert(out.end(), r.per_layer[0].begin(), r.per_layer[0].end()); }
		};
		auto rule = [](const char *n, int m, float r, float fo) { PathLayerRule x; x.layer = n; x.mode = m; x.range = r; x.falloff = fo; return x; };
		auto edge_of = [](const Instance &in) { return std::fabs(in.gz - 128.f) - 3.f; };
		auto count = [&](const std::vector<Instance> &v, float a, float b) { size_t c = 0; for (auto &in : v) if (edge_of(in) >= a && edge_of(in) < b) c++; return c; };
		std::vector<Instance> ka, ka0, gn, other, ign, far;
		run_rules(0, { rule("g", PATH_KEEP_AWAY, 6.f, 0.f) }, ka);
		run_rules(0, { rule("g", PATH_KEEP_AWAY, 0.f, 0.f) }, ka0);
		run_rules(0, { rule("g", PATH_GROW_NEAR, 2.f, 3.f) }, gn);
		run_rules(0, { rule("other", PATH_KEEP_AWAY, 6.f, 0.f) }, other);
		run_rules(0, { rule("g", PATH_IGNORE, 0.f, 0.f) }, ign);
		run_rules(1, { rule("g", PATH_GROW_NEAR, 10.f, 0.f) }, far); // beyond the path's own reach (shoulder 2 + clearance 2)
		printf("      layer rules: keep away 6 m: %zu inside, %zu at 6-8 m | 0 m: %zu at 0-2 m (ignore %zu) | grow near 2+3 m: %zu at 0-2, %zu at 2-5, %zu beyond | other layer's rule: %zu (avoid %zu) | far 10 m: %zu at 6-10, %zu beyond\n",
				count(ka, -1e9f, 6.f), count(ka, 6.f, 8.f), count(ka0, 0.f, 2.f), ig_edge, count(gn, 0.f, 2.f), count(gn, 2.f, 5.f), count(gn, 5.f, 1e9f), other.size(), av.size(), count(far, 6.f, 10.f), count(far, 10.f, 1e9f));
		CHECK(count(ka, -1e9f, 6.f) == 0 && count(ka, 6.f, 8.f) > 0, "layer rules: keep away clears its range, full density right after it");
		CHECK(count(ka0, -1e9f, 0.f) == 0 && count(ka0, 0.f, 2.f) == ig_edge, "layer rules: keep away 0 m grows right up to the edge, never on the path");
		CHECK(count(gn, -1e9f, 0.f) == 0 && count(gn, 5.f, 1e9f) == 0 && count(gn, 0.f, 2.f) > count(gn, 2.f, 4.f) && count(gn, 2.f, 5.f) > 0,
				"layer rules: grow near: full up to range, thinning over falloff, nothing beyond");
		CHECK(other.size() == av.size() && ign.size() == ig.size(), "layer rules: another layer's rule changes nothing, ignore = the layer ignoring paths");
		CHECK(count(far, 6.f, 10.f) > 0 && count(far, 10.f, 1e9f) == 0, "layer rules: a range beyond the path's own reach still applies (grow near on an ignoring layer)");
		// 1.1 a path's own profile: one instance every path_spacing metres along that path, path_offset beyond its edge
		{
			// pf: the paths the layers react to (crossings); along: the path the layer follows; region: optional strip
			auto run_along = [&](const LayerParams &L, const PathField &pf, std::vector<Instance> &out, std::shared_ptr<const Mask> region = nullptr) {
				Scene s2 = sp;
				s2.paths = std::make_shared<PathField>(pf);
				s2.region = region;
				s2.layers = { L };
				CellGenerator gen(s2);
				for (int cz = 3; cz < 5; cz++) for (int cx = 1; cx < 6; cx++) { auto r = gen.generate(cx, cz); out.insert(out.end(), r.per_layer[0].begin(), r.per_layer[0].end()); }
			};
			LayerParams A = g; A.along = std::make_shared<PathDef>(f2.paths[0]); A.path_spacing = 4.f; A.path_offset = 0.5f; A.yaw_random = 0.f; A.path_facing = 1;
			std::vector<Instance> both, left, centre, toward, strip;
			run_along(A, f2, both);
			bool spots_ok = true;
			std::set<std::pair<long, long>> uniq;
			for (auto &in : both) {
				const float k = in.gx / 4.f;
				if (std::fabs(std::fabs(in.gz - 128.f) - 3.5f) > 1e-3f || std::fabs(k - std::round(k)) > 1e-3f) spots_ok = false;
				uniq.insert({ std::lround(in.gx * 10.f), std::lround(in.gz * 10.f) });
			}
			// cells x 32..192: spots at x = 32, 36, ... 188 on both sides = 2 x 40, each once across the cell borders
			bool along_ok = !both.empty();
			for (auto &in : both) if (std::fabs(in.b[6] - 1.f) > 1e-3f || std::fabs(in.b[8]) > 1e-3f) along_ok = false; // local +Z along the path (+X)
			A.path_sides = 1;
			run_along(A, f2, left);
			bool left_ok = left.size() == 40;
			for (auto &in : left) if (in.gz > 128.f) left_ok = false; // left of +X (seen from above, Y up) is -Z
			A.path_sides = 3;
			run_along(A, f2, centre);
			bool centre_ok = centre.size() == 40;
			for (auto &in : centre) if (std::fabs(in.gz - 128.f) > 1e-3f) centre_ok = false;
			A.path_sides = 1; A.path_facing = 2;
			run_along(A, f2, toward);
			bool toward_ok = !toward.empty();
			for (auto &in : toward) if (std::fabs(in.b[8] - 1.f) > 1e-3f) toward_ok = false; // from z 124.5 toward the path: +Z
			A.path_sides = 0; A.path_facing = 1;
			run_along(A, f2, strip, build_corridor_mask(*A.along, A.along_reach() + 1.f)); // as TerrainScatter builds the path's scene
			printf("      along a path: both sides %zu (%zu unique), left %zu, centre %zu, toward %zu, in its strip %zu\n", both.size(), uniq.size(), left.size(), centre.size(),
					toward.size(), strip.size());
			CHECK(both.size() == 80 && uniq.size() == 80 && spots_ok, "1.1 along a path: every 4 m on both sides, 0.5 m beyond the edge, each spot once across cells");
			CHECK(along_ok && toward_ok, "1.1 along a path: facing along the path and toward it");
			CHECK(left_ok && centre_ok, "1.1 along a path: one side only (left of the path's direction), or on the centre line");
			CHECK(strip.size() == both.size(), "1.1 along a path: the strip around the path holds every spot");
			// a road crossing: nothing on its bed, and only the layer's own path gets spots
			std::vector<Instance> cross, kept;
			PathField fc = f2; fc.paths.push_back(line(100.f, 0.f, 100.f, 256.f, 0.f, 2.f, 1.f)); fc.paths[1].seed = 77; fc.build();
			run_along(A, fc, cross);
			bool cross_ok = true;
			for (auto &in : cross) if (std::fabs(in.gz - 128.f) < 3.f || std::fabs(in.gx - 100.f) < 2.f || std::fabs(std::fabs(in.gz - 128.f) - 3.5f) > 1e-3f) cross_ok = false;
			CHECK(cross_ok && cross.size() + 2 == both.size(), "1.1 along a path: kept off the bed of a crossing path (2 spots), nothing along the other path");
			// the crossing road keeps this layer 6 m away from its edge (its layer_rules)
			PathField fr = fc; fr.paths[1].layer_rules = { rule("g", PATH_KEEP_AWAY, 6.f, 0.f) }; fr.build();
			run_along(A, fr, kept);
			bool kept_ok = !kept.empty();
			for (auto &in : kept) if (std::fabs(in.gx - 100.f) - 2.f < 6.f) kept_ok = false;
			CHECK(kept_ok, "1.1 along a path: another path's Keep away rule for the layer applies");
			{ // path_start and path_alternate
				auto row = [](const std::vector<Instance> &v, bool leftside) {
					std::vector<float> o;
					for (auto &in : v) if ((in.gz < 128.f) == leftside) o.push_back(in.gx);
					std::sort(o.begin(), o.end());
					return o;
				};
				auto spaced = [](const std::vector<float> &v, float first, size_t n) {
					bool ok = v.size() == n;
					for (size_t i = 0; i < v.size(); i++) ok = ok && std::fabs(v[i] - (first + 4.f * i)) < 2e-3f;
					return ok;
				};
				std::vector<Instance> st, al, far_;
				LayerParams Q = A; Q.path_start = 1.5f;
				run_along(Q, f2, st); // cells x 32..192
				CHECK(spaced(row(st, true), 33.5f, 40) && spaced(row(st, false), 33.5f, 40), "path start: the whole row moves by it, each spot once across cells");
				Q.path_start = 90.f; run_along(Q, f2, far_);
				CHECK(!far_.empty() && row(far_, true)[0] == 90.f, "path start: nothing before the first one");
				Q.path_start = 0.f; Q.path_alternate = true; run_along(Q, f2, al);
				CHECK(spaced(row(al, true), 32.f, 40) && spaced(row(al, false), 34.f, 40), "path alternate: the left side as before, the right side half way between");
				LayerParams one = Q, off = A; one.path_sides = off.path_sides = 1;
				LayerParams moved_ = A; moved_.path_start = 1.f;
				CHECK(hash_layer(Q) != hash_layer(A) && hash_layer(moved_) != hash_layer(A) && hash_layer(one) == hash_layer(off), "path start / alternate: in the layer's key when they do something");
				// a closed ring round x 112, z 128
				PathDef ring = *A.along;
				PathSample proto = ring.s[0];
				ring.s.clear();
				for (int i = 0; i <= 256; i++) { PathSample q = proto; const float t_ = 6.2831853f * (i % 256) / 256.f; q.x = 112.f + 20.f * std::cos(t_); q.z = 128.f + 20.f * std::sin(t_); ring.s.push_back(q); }
				ring.loop = true; ring.update_arc();
				LayerParams R = A; R.along = std::make_shared<PathDef>(ring); R.path_start = 9.f; R.path_alternate = true;
				std::vector<Instance> rr;
				PathField none;
				run_along(R, none, rr);
				const int once = (int)std::lround(ring.length() / 4.f);
				std::vector<float> in_, out_;
				for (auto &q : rr) (std::hypot(q.gx - 112.f, q.gz - 128.f) < 20.f ? in_ : out_).push_back(std::atan2(q.gz - 128.f, q.gx - 112.f));
				std::sort(in_.begin(), in_.end()); std::sort(out_.begin(), out_.end());
				bool even = (int)in_.size() == once && (int)out_.size() == once;
				for (auto *v : { &in_, &out_ }) for (size_t i = 1; i < v->size(); i++) even = even && std::fabs((*v)[i] - (*v)[i - 1] - 6.2831853f / once) < 5e-3f;
				if (even) even = std::fabs(std::fabs(std::remainder(in_[0] - out_[0], 6.2831853f / once)) - 3.1415927f / once) < 5e-3f;
				CHECK(even, "path start / alternate: evenly all the way round a closed path, none lost or doubled at its seam");
			}
			// jitter and offset_random move the spots, but stay within their limits
			LayerParams J = A; J.path_jitter = 0.5f; J.path_offset_random = 0.4f;
			std::vector<Instance> jit;
			run_along(J, f2, jit);
			bool jit_ok = !jit.empty(), moved = false;
			for (auto &in : jit) {
				const float e = std::fabs(in.gz - 128.f) - 3.f;
				if (e < 0.1f - 1e-3f || e > 0.9f + 1e-3f) jit_ok = false;
				if (std::fabs(in.gx / 4.f - std::round(in.gx / 4.f)) > 0.01f) moved = true;
			}
			CHECK(jit_ok && moved, "1.1 along a path: jitter and offset_random vary the spots within their limits");
			// layers not along a path keep their cache key whatever the new settings say; moving the path changes the key
			LayerParams h1 = g, h2 = g; h2.path_spacing = 9.f; h2.path_offset = 2.f; h2.path_facing = 3;
			LayerParams a1 = A, a2 = A; auto moved_path = std::make_shared<PathDef>(*A.along); moved_path->s[3].z += 1.f; a2.along = moved_path;
			CHECK(hash_layer(h1) == hash_layer(h2) && hash_layer(a1) != hash_layer(a2), "1.1 along a path: other layers' cache keys unchanged; moving the path changes its layers' key");
			{ // Fill: the density grid over the path's area
				LayerParams F = g; F.along = A.along; F.path_fill = true; F.density = 4.f; F.path_facing = 1;
				auto fill = [&](LayerParams L, const PathField &pf, std::vector<Instance> &out) {
					L.make_strip();
					out.clear();
					run_along(L, pf, out, build_corridor_mask(*L.along, L.along_reach() + 1.f)); // as TerrainScatter builds the path's scene
				};
				// cells x 32..192, z 96..160: 160 m of a path 6 m wide
				std::vector<Instance> bed, verge, all_, leftv, dense;
				fill(F, f2, bed);
				LayerParams V = F; V.path_fill_area = 1; V.path_verge = 2.f;
				fill(V, f2, verge);
				LayerParams W = V; W.path_fill_area = 2;
				fill(W, f2, all_);
				LayerParams VL = V; VL.path_sides = 1;
				fill(VL, f2, leftv);
				auto lateral = [](const std::vector<Instance> &v, float a, float b) {
					bool ok = !v.empty();
					for (auto &in : v) { const float d = std::fabs(in.gz - 128.f); ok = ok && d >= a - 1e-3f && d <= b + 1e-3f; }
					return ok;
				};
				auto near_count = [](size_t n, float want) { return std::fabs((float)n - want) < 0.05f * want; };
				printf("      fill: path %zu (want 3840), verges %zu (2560), both %zu (6400), left verge %zu (1280)\n", bed.size(), verge.size(), all_.size(), leftv.size());
				CHECK(lateral(bed, 0.f, 3.f) && lateral(verge, 3.f, 5.f) && lateral(all_, 0.f, 5.f), "path fill: stays on the path, on its verges, on both");
				CHECK(near_count(bed.size(), 3840.f) && near_count(verge.size(), 2560.f) && all_.size() == bed.size() + verge.size(), "path fill: the layer's density per square metre; path and verges together = each alone");
				bool one_side = near_count(leftv.size(), 1280.f);
				for (auto &in : leftv) one_side = one_side && in.gz < 128.f;
				CHECK(one_side, "path fill: only the left half");
				// the whole width is covered evenly, across cell borders too, and nothing comes twice
				int bins[6] = {}, tens[16] = {};
				std::set<std::pair<long, long>> places;
				for (auto &in : bed) {
					bins[std::min(5, std::max(0, (int)(in.gz - 125.f)))]++;
					tens[std::min(15, std::max(0, (int)((in.gx - 32.f) / 10.f)))]++;
					places.insert({ std::lround(in.gx * 1000.f), std::lround(in.gz * 1000.f) });
				}
				CHECK(*std::min_element(bins, bins + 6) > 540 && *std::max_element(bins, bins + 6) < 740 && *std::min_element(tens, tens + 16) > 200 && *std::max_element(tens, tens + 16) < 280 &&
								places.size() == bed.size(),
						"path fill: even across and along the path, none twice");
				// the same places as an ordinary layer has there: it is the same grid
				std::vector<Instance> plain_;
				LayerParams O = F; O.along = nullptr; O.path_fill = false; O.path_rule = 1;
				run_along(O, PathField(), plain_);
				std::set<std::pair<float, float>> grid_;
				for (auto &in : plain_) if (std::fabs(in.gz - 128.f) <= 3.f) grid_.insert({ in.gx, in.gz });
				bool same = grid_.size() == bed.size();
				for (auto &in : bed) same = same && grid_.count({ in.gx, in.gz });
				CHECK(same, "path fill: the density grid's own spots, all of those on the path");
				// clumps and min_spacing
				LayerParams C = F; C.clump_amount = 1.f; C.clump_radius = 1.5f; C.clump_spacing = 6.f;
				fill(C, f2, dense);
				int cb[80] = {};
				for (auto &in : dense) cb[std::min(79, std::max(0, (int)((in.gx - 32.f) / 2.f)))]++;
				float var = 0.f;
				for (int c : cb) { const float d = c - dense.size() / 80.f; var += d * d / 80.f; }
				CHECK(!dense.empty() && lateral(dense, 0.f, 3.f) && var > 4.f * dense.size() / 80.f, "path fill: clumps make patches along the path");
				LayerParams M = F; M.min_spacing = 0.8f;
				fill(M, f2, dense);
				float closest = 1e9f;
				for (size_t i = 0; i < dense.size(); i++) for (size_t j = i + 1; j < dense.size(); j++) closest = std::min(closest, std::hypot(dense[i].gx - dense[j].gx, dense[i].gz - dense[j].gz));
				CHECK(dense.size() > 500 && closest >= 0.8f - 1e-3f, "path fill: min_spacing kept, across cells too");
				// zones: the path's own zone on it, each side's on its verge
				const float len = A.along->length(), x0_ = A.along->s[0].x;
				LayerParams Z = W; Z.along_zoned = true;
				Z.along_on[2] = { (60.f - x0_) / len, (90.f - x0_) / len };
				Z.along_on[0] = { (100.f - x0_) / len, (120.f - x0_) / len };
				fill(Z, f2, dense);
				bool zok = !dense.empty(); int nb = 0, nl = 0;
				for (auto &in : dense) {
					if (std::fabs(in.gz - 128.f) <= 3.f) { nb++; zok = zok && in.gx > 59.99f && in.gx < 90.01f; }
					else { nl++; zok = zok && in.gz < 128.f && in.gx > 99.99f && in.gx < 120.01f; }
				}
				CHECK(zok && nb > 600 && nl > 100, "path fill: only in the zone: the centre line's on the path, each side's on its verge");
				// facing
				LayerParams T = V; T.yaw_random = 0.f; T.path_facing = 2;
				fill(T, f2, dense);
				bool fok = !dense.empty();
				for (auto &in : dense) fok = fok && std::fabs(in.b[8] - (in.gz < 128.f ? 1.f : -1.f)) < 1e-3f;
				T.path_facing = 1;
				fill(T, f2, dense);
				for (auto &in : dense) fok = fok && std::fabs(in.b[6] - 1.f) < 1e-3f;
				CHECK(fok, "path fill: facing toward the path and along it");
				// edge preference measures from the filled area's edge
				LayerParams E = F; E.edge = 2; E.edge_band = 2.f;
				fill(E, f2, dense);
				int mid = 0, rim = 0;
				for (auto &in : dense) { const float d = std::fabs(in.gz - 128.f); if (d < 1.f) mid++; else if (d > 2.f) rim++; }
				CHECK(mid > 1100 && rim < mid / 2 && rim > 0, "path fill: away from the edge thins out toward the path's edges");
				// a crossing road stays clear
				fill(W, fc, dense);
				bool xok = dense.size() < all_.size();
				for (auto &in : dense) xok = xok && std::fabs(in.gx - 100.f) >= 2.f;
				CHECK(xok, "path fill: kept off the bed of a crossing path");
				// a short, widening, open path: cut straight across at its ends, as wide as it is there; and a closed ring
				PathDef sh = *A.along;
				PathSample proto = sh.s[0];
				sh.s.clear();
				for (int i = 0; i <= 40; i++) { PathSample q = proto; q.x = 80.f + i; q.z = 128.f; q.hw = 2.f + 0.1f * i; sh.s.push_back(q); }
				sh.loop = false; sh.update_arc();
				LayerParams S = F; S.along = std::make_shared<PathDef>(sh);
				PathField none;
				fill(S, none, dense);
				bool sok = near_count(dense.size(), 4.f * 320.f);
				float lo = 1e9f, hi = -1e9f;
				for (auto &in : dense) {
					lo = std::min(lo, in.gx); hi = std::max(hi, in.gx);
					sok = sok && std::fabs(in.gz - 128.f) <= 2.f + 0.1f * (in.gx - 80.f) + 1e-3f;
				}
				CHECK(sok && lo >= 80.f && hi <= 120.f && lo < 81.f && hi > 119.f, "path fill: follows a changing width, cut straight at the ends");
				PathDef ring = sh;
				ring.s.clear();
				for (int i = 0; i <= 256; i++) { PathSample q = proto; const float a_ = 6.2831853f * (i % 256) / 256.f; q.x = 112.f + 20.f * std::cos(a_); q.z = 128.f + 20.f * std::sin(a_); ring.s.push_back(q); }
				ring.loop = true; ring.update_arc();
				S.along = std::make_shared<PathDef>(ring);
				fill(S, none, dense);
				bool rok = near_count(dense.size(), 4.f * 3.1415927f * (23.f * 23.f - 17.f * 17.f));
				int seam = 0;
				for (auto &in : dense) {
					const float r_ = std::hypot(in.gx - 112.f, in.gz - 128.f);
					rok = rok && r_ > 16.98f && r_ < 23.02f;
					if (in.gx > 112.f && std::fabs(in.gz - 128.f) < 2.f) seam++; // 6 x 4 m across the seam
				}
				CHECK(rok && seam > 75 && seam < 117, "path fill: a closed path is filled all the way round, its seam too");
				// keys: only a layer that fills has the new values in its key
				LayerParams r1 = A, r2 = A; r2.path_fill_area = 2; r2.path_verge = 7.f;
				LayerParams p1 = F, p2 = F, v2 = V; p2.path_verge = 7.f; v2.path_verge = 7.f;
				LayerParams f0 = F; f0.path_fill = false;
				CHECK(hash_layer(r1) == hash_layer(r2) && hash_layer(p1) == hash_layer(p2) && hash_layer(F) != hash_layer(f0) && hash_layer(F) != hash_layer(V) &&
								hash_layer(V) != hash_layer(v2) && hash_layer(V) != hash_layer(W),
						"path fill: in the layer's key only when it fills");
			}
		}
		std::vector<float> hy = { 0, 10, 0, 10, 0, 10, 0, 10, 0 };
		smooth_heights(hy, 2);
		std::vector<float> dh = { 5, 6, 4, 4.5f, 3, 3.5f };
		make_downhill(dh);
		CHECK(std::fabs(hy[4] - 4.f) < 1e-4f && *std::max_element(hy.begin() + 2, hy.end() - 2) < 6.1f && dh[1] == 5.f && dh[3] == 4.f && dh[5] == 3.f,
				"D3 heights: smoothing removes bumps, rivers only go downhill");
	}

	// P5: believable banks on steep ground
	{
		// a river drawn uphill with downhill on would sit flat and cut ever deeper; the cut limit keeps it near the ground
		std::vector<float> ground, ys;
		for (int i = 0; i < 60; i++) ground.push_back(0.5f * i); // 50 % grade, 30 m rise
		ys = ground;
		smooth_heights(ys, 10);
		make_downhill(ys); // flat at the first sample: up to 29.5 m below the ground
		limit_cut(ys, ground, 3.f);
		float worst = 0.f;
		for (size_t i = 0; i < ys.size(); i++) worst = std::max(worst, ground[i] - ys[i]);
		CHECK(worst <= 3.f + 1e-4f, "P5 max_cut: the smoothed centre never more than max_cut below the ground");

		// a straight path at height 0 through ground at 10 m: the wall beside it is laid back at the bank angle
		auto straight = [](float y, float hw, float sh) {
			PathDef P;
			for (int i = 0; i <= 40; i++) {
				PathSample q; q.x = 5.f * i; q.z = 0.f; q.y = y; q.hw = hw; q.sh = sh;
				P.s.push_back(q);
			}
			P.edge_noise = 0.f; P.clearance = 0.f; P.center_falloff = 0.f;
			return P;
		};
		auto steepest = [](const PathField &f, float base, float from, float to) {
			std::vector<PathHit> tmp;
			float m = 0.f, prev = base + f.carve(100.f, from, base, tmp);
			for (float z = from + 0.1f; z <= to; z += 0.1f) {
				const float h = base + f.carve(100.f, z, base, tmp);
				m = std::max(m, std::fabs(h - prev) / 0.1f);
				prev = h;
			}
			return m;
		};
		const float tan40 = std::tan(40.f * 0.017453293f);
		PathField plain; plain.paths.push_back(straight(0.f, 2.f, 3.f)); plain.build();
		PathField laid = plain; laid.paths[0].bank_slope = tan40; laid.paths[0].slope_reach = 20.f; laid.build();
		const float s_plain = steepest(plain, 10.f, 2.f, 20.f), s_cut = steepest(laid, 10.f, 2.f, 20.f), s_fill = steepest(laid, -10.f, 2.f, 20.f);
		std::vector<PathHit> tmp;
		const float flat_ok = std::fabs(laid.carve(100.f, 1.f, 10.f, tmp) - (-10.f)); // the path itself is unchanged
		printf("      banks: steepest wall %.2f without, %.2f with bank_angle 40 (tan 0.84); embankment %.2f\n", s_plain, s_cut, s_fill);
		{ // P8: a depth offset deepens the channel there (a pool) and leaves the banks alone
			PathField pool = plain;
			for (PathSample &q : pool.paths[0].s) q.dd = 1.f;
			pool.paths[0].depth = 1.5f;
			pool.build();
			PathField base = plain;
			base.paths[0].depth = 1.5f;
			base.build();
			std::vector<PathHit> t2;
			const float mid_pool = pool.carve(100.f, 0.f, 0.f, t2), mid_base = base.carve(100.f, 0.f, 0.f, t2);
			const float edge_pool = pool.carve(100.f, 2.f, 0.f, t2), edge_base = base.carve(100.f, 2.f, 0.f, t2);
			CHECK(std::fabs((mid_base - mid_pool) - 1.f) < 1e-4f && std::fabs(edge_pool - edge_base) < 1e-4f, "P8 depth offset: 1 m deeper at the centre, the bank edge unchanged");
		}
		{ // a flat bed holds its full depth across most of the width; a bowl only in the middle
			const std::vector<float> fl = flat_bed_profile();
			CHECK(std::fabs(fl[0] - 1.f) < 1e-5f && std::fabs(fl[38] - 1.f) < 1e-5f && fl[63] < 1e-5f && fl[55] > 0.f && fl[55] < 1.f, "flat bed: full depth to 70 % of the half width, then a smooth rise to the bank");
		}
		{ // rivers that meet merge their channels: a shallow tributary crossing a deep river doesn't fill it in
			PathField net;
			PathDef main_r = straight(0.f, 3.f, 2.f); // along X at z = 0, 6 m wide
			main_r.depth = 2.f; main_r.river = true;
			PathDef trib;
			for (int i = 0; i <= 20; i++) { PathSample q; q.x = 100.f; q.z = -50.f + 5.f * i; q.y = 0.5f; q.hw = 1.5f; q.sh = 2.f; trib.s.push_back(q); }
			trib.depth = 1.f; trib.river = true; trib.edge_noise = 0.f; trib.clearance = 0.f; trib.center_falloff = 0.f;
			net.paths.push_back(main_r);
			net.paths.push_back(trib); // later in order: before this fix it would have won
			net.build();
			std::vector<PathHit> t3;
			const float at_junction = net.carve(100.f, 0.f, 0.f, t3), main_alone = 0.f - 2.f;
			PathField ford = net;
			ford.paths[1].river = false; // a road crossing instead: it wins (the ford)
			ford.build();
			const float ford_h = ford.carve(100.f, 0.f, 0.f, t3);
			CHECK(std::fabs(at_junction - main_alone) < 1e-4f && std::fabs(ford_h - (0.5f - 1.f)) < 1e-4f,
					"rivers merge: at a confluence the deeper channel stays; a road over a river still wins (ford)");
		}
		CHECK(s_plain > 2.f && s_cut <= tan40 * 1.05f && s_fill <= tan40 * 1.05f && flat_ok < 1e-4f,
				"P5 bank_angle: cuts and embankments beside the path no steeper than the bank angle, the path itself unchanged");
		{ // points with their own bank angle and shoulder width, per side (left of +X is -z)
			auto with = [&](std::function<PathBanks(int)> f) {
				PathField o = laid;
				for (int i = 0; i < (int)o.paths[0].s.size(); i++) o.paths[0].banks.push_back(f(i));
				o.build();
				return o;
			};
			auto tn = [](float deg) { return std::tan(deg * 0.017453293f); };
			auto side_steepest = [&](const PathField &f, float x, float sg) {
				float m = 0.f, prev = 10.f + f.carve(x, sg * 2.f, 10.f, tmp);
				for (float d = 2.1f; d <= 50.f; d += 0.1f) {
					const float h = 10.f + f.carve(x, sg * d, 10.f, tmp);
					m = std::max(m, std::fabs(h - prev) / 0.1f);
					prev = h;
				}
				return m;
			};
			PathBanks as_path; as_path.sh[0] = as_path.sh[1] = 3.f; as_path.slope[0] = as_path.slope[1] = tan40; as_path.reach[0] = as_path.reach[1] = 20.f;
			const PathField same = with([&](int) { return as_path; });
			bool equal = true;
			for (float x = -30.f; x <= 230.f; x += 3.7f)
				for (float z = -30.f; z <= 30.f; z += 1.3f)
					for (float g : { 10.f, -6.f, 0.5f }) equal = equal && std::fabs(same.carve(x, z, g, tmp) - laid.carve(x, z, g, tmp)) < 1e-4f;
			CHECK(equal, "point banks: the path's own values at every point give the path's own banks");
			PathBanks lr = as_path; lr.slope[0] = tn(20.f); lr.slope[1] = tn(70.f); lr.sh[1] = 1.f; lr.reach[0] = lr.reach[1] = 45.f;
			const PathField two = with([&](int) { return lr; });
			const float sl = side_steepest(two, 100.f, -1.f), sr = side_steepest(two, 100.f, 1.f);
			printf("      point banks: left %.1f deg (wanted 20), right %.1f deg (wanted 70)\n", std::atan(sl) * 57.29578f, std::atan(sr) * 57.29578f);
			CHECK(std::fabs(std::atan(sl) * 57.29578f - 20.f) < 1.f && std::fabs(std::atan(sr) * 57.29578f - 70.f) < 1.5f, "point banks: a gentle bank on the left, a steep one on the right");
			// only the middle point (x 100) is gentler: exactly there, back to the path's own at its neighbours (x 60 and 140)
			const PathField one = with([&](int i) {
				PathBanks b = as_path;
				const float u = std::max(0.f, 1.f - std::fabs(5.f * i - 100.f) / 40.f), e = u * u * (3.f - 2.f * u);
				b.slope[0] = tn(40.f - 20.f * e); b.reach[0] = 20.f + 25.f * e;
				return b;
			});
			const float at = side_steepest(one, 100.f, -1.f), half = side_steepest(one, 80.f, -1.f), away = side_steepest(one, 60.f, -1.f), other = side_steepest(one, 100.f, 1.f);
			CHECK(at < half && half < away && std::fabs(away - side_steepest(laid, 60.f, -1.f)) < 1e-3f && std::fabs(other - side_steepest(laid, 100.f, 1.f)) < 1e-3f,
					"point banks: strongest at the point, the path's own again at the next points, the other side untouched");
			{ // a hairpin (legs 24 m apart) with one gentle point on a leg: no cliff between the legs, no stretch skipped
				auto hairpin = [&](bool own) {
					PathField o;
					PathDef P = laid.paths[0];
					P.s.clear();
					for (int i = 0; i <= 217; i++) {
						PathSample q = laid.paths[0].s[0];
						const float d = (float)i, arc = 3.1415927f * 12.f;
						if (d < 90.f) { q.x = d; q.z = 0.f; }
						else if (d < 90.f + arc) { const float t = (d - 90.f) / 12.f; q.x = 90.f + 12.f * std::sin(t); q.z = 12.f - 12.f * std::cos(t); }
						else { q.x = 90.f - (d - 90.f - arc); q.z = 24.f; }
						P.s.push_back(q);
						PathBanks b = as_path;
						b.reach[0] = b.reach[1] = 3.f;
						const float u = std::max(0.f, 1.f - std::fabs(d - 60.f) / 25.f), e = u * u * (3.f - 2.f * u);
						b.slope[0] += (tn(20.f) - b.slope[0]) * e; b.slope[1] += (tn(20.f) - b.slope[1]) * e;
						b.reach[0] += 37.f * e; b.reach[1] += 37.f * e;
						if (own) P.banks.push_back(b);
					}
					P.slope_reach = 3.f;
					o.paths.push_back(P);
					o.build();
					return o;
				};
				const PathField pl = hairpin(false), ow = hairpin(true);
				float worst = 0.f, far = 0.f, changed = 0.f; // worst: what the point adds may not jump within a millimetre
				auto D = [&](float x, float z) { return ow.carve(x, z, 14.f, tmp) - pl.carve(x, z, 14.f, tmp); };
				for (float x = 0.f; x <= 110.f; x += 0.5f) {
					float prev = D(x, -50.f);
					for (float z = -50.f; z <= 70.f; z += 0.1f) {
						const float d1 = D(x, z);
						if (std::fabs(d1 - prev) > worst) { // a steep slope or a jump? halve the interval
							float lo = z - 0.1f, hi = z, dl = prev, dh = d1;
							for (int k = 0; k < 7; k++) {
								const float c = 0.5f * (lo + hi), dc = D(x, c);
								if (std::fabs(dc - dl) > std::fabs(dh - dc)) { hi = c; dh = dc; } else { lo = c; dl = dc; }
							}
							worst = std::max(worst, std::fabs(dh - dl));
						}
						prev = d1;
						if (z < -10.f && x > 30.f && x < 90.f) changed = std::max(changed, std::fabs(d1));
						if (x < 25.f && z < 0.f) far = std::max(far, std::fabs(d1));
					}
				}
				printf("      point banks, hairpin: largest jump the point adds %.3f m; changes up to %.2f m, beyond the next point %.3f m\n", worst, changed, far);
				CHECK(worst < 0.1f && changed > 2.f && far < 0.05f, "point banks: no cliff between two stretches of a hairpin");
			}
			// round the open end one side turns into the other without a step
			float jump = 0.f, plain_jump = 0.f;
			for (float r : { 4.f, 8.f, 15.f, 25.f })
				for (int k = 0; k < 720; k++) {
					auto h = [&](const PathField &f, int q) { const float a_ = 1.5707963f + 3.1415927f * q / 720.f; return f.carve(r * std::cos(a_), r * std::sin(a_), 10.f, tmp); };
					jump = std::max(jump, std::fabs(h(two, k + 1) - h(two, k)));
					plain_jump = std::max(plain_jump, std::fabs(h(laid, k + 1) - h(laid, k)));
				}
			printf("      point banks: largest step round the end %.3f m (same on both sides: %.3f)\n", jump, plain_jump);
			CHECK(jump < 0.15f, "point banks: no step in the ground behind an open end");
			// the shoulder paint follows its side's width
			PathField pt = two; pt.paths[0].banks.clear();
			for (size_t i = 0; i < pt.paths[0].s.size(); i++) { PathBanks b = as_path; b.sh[0] = 8.f; b.sh[1] = 1.f; pt.paths[0].banks.push_back(b); }
			pt.paths[0].n_shoulder = 1; pt.paths[0].shoulder_tex[0] = 5; pt.build();
			int tl, tr; float wl, wr;
			pt.paint(100.f, -5.f, tl, wl, tmp);
			pt.paint(100.f, 5.f, tr, wr, tmp);
			CHECK(tl == 5 && wl > 0.f && tr == -1, "point banks: the shoulder's paint is as wide as its side's shoulder");
			Hasher h0, h1, h2;
			hash_path(h0, laid.paths[0]); hash_path(h1, two.paths[0]); hash_path(h2, one.paths[0]);
			CHECK(h0.h != h1.h && h1.h != h2.h, "point banks: in the path's key");
		}

		std::vector<float> xs, yf, ys2, zs;
		for (int i = 0; i < 20; i++) { xs.push_back((float)i); zs.push_back(0.f); yf.push_back(0.f); ys2.push_back(0.25f * i); }
		const std::vector<float> f_flat = steep_width_factors(xs, yf, zs, 1.f), f_steep = steep_width_factors(xs, ys2, zs, 1.f);
		CHECK(std::fabs(f_flat[10] - 1.f) < 1e-5f && std::fabs(f_steep[10] - 2.f / 3.f) < 1e-3f, "P5 steep_narrowing: flat keeps the width, a 25 % grade at amount 1 is two thirds");
	}

	// P4: river simulation
	{
		// a 60 m channel, 6 m wide, 2 % slope, walls 3 m high; 1 m3/s in at the top, a free outfall at the bottom
		auto make = [](float p_wall, float p_inflow) {
			RiverSim sim;
			sim.cell = 1.f;
			sim.resize(60, 14);
			for (int z = 0; z < 14; z++)
				for (int x = 0; x < 60; x++) {
					const int i = sim.idx(x, z);
					const bool channel = z >= 4 && z <= 9;
					sim.b[i] = 10.f - 0.02f * x + (channel ? 0.f : p_wall);
					if (z >= 2 && z <= 11) sim.kind[i] = RiverSim::WATER; // the corridor: channel plus 2 m of bank
					if (channel && x <= 1) sim.kind[i] = RiverSim::SOURCE;
					if (channel && x >= 58) {
						sim.kind[i] = RiverSim::OUTLET;
						sim.outlet_level[i] = sim.b[i] + 0.2f;
					}
				}
			sim.inflow = p_inflow;
			sim.finish_setup();
			return sim;
		};
		RiverSim sim = make(3.f, 1.f);
		int steps = 0;
		while (sim.time < 1500.0 && !sim.steady()) {
			sim.step(sim.stable_dt());
			steps++;
		}
		float min_depth = 1e9f, mean_u = 0.f, mean_v = 0.f;
		int nch = 0;
		for (int x = 3; x < 56; x++)
			for (int z = 5; z <= 8; z++) {
				const int i = sim.idx(x, z);
				min_depth = std::min(min_depth, sim.d[i]);
				mean_u += sim.u[i];
				mean_v += sim.v[i];
				nch++;
			}
		mean_u /= nch;
		mean_v /= nch;
		const double balance = sim.added - sim.drained - sim.spilled - sim.water_volume(); // started dry: all water accounted for
		printf("      river sim: steady %d after %.0f s (%d steps), outflow %.3f m3/s, shallowest %.3f m, mean u %.2f v %.3f m/s, spill %.1f %%, mass error %.4f m3\n",
				(int)sim.steady(), sim.time, steps, sim.outflow_rate, min_depth, mean_u, mean_v, 100.f * sim.spill_share(), balance);
		CHECK(sim.steady() && std::fabs(sim.outflow_rate - 1.f) < 0.05f, "P4 sim: a channel settles, outflow matches the inflow");
		CHECK(min_depth > 0.02f && mean_u > 0.05f && std::fabs(mean_v) < 0.05f * mean_u + 1e-3f, "P4 sim: water all the way down the channel, flowing downhill, not sideways");
		CHECK(sim.spill_share() < 0.01f && std::fabs(balance) < 0.01 * sim.added, "P4 sim: nothing spills over 3 m walls; water is conserved");

		RiverSim low = make(0.05f, 4.f); // walls 5 cm high, 4 m3/s: it overflows into the banks and out of the corridor
		while (low.time < 600.0 && !low.steady()) low.step(low.stable_dt());
		printf("      river sim, low walls: spill %.0f %% of the inflow\n", 100.f * low.spill_share());
		CHECK(low.spill_share() > 0.1f, "P4 sim: water overflowing the corridor is reported as spill");

		{ // two rivers merging: a 1 m3/s tributary joins a 2 m3/s river; only the main river has an outlet
			RiverSim j;
			j.cell = 1.f;
			j.resize(60, 40);
			for (int z = 0; z < 40; z++)
				for (int x = 0; x < 60; x++) {
					const int i = j.idx(x, z);
					const bool main_ch = z >= 4 && z <= 9; // along x
					const bool trib = x >= 27 && x <= 30 && z >= 10; // comes in from +z, falling toward the main river
					j.b[i] = main_ch ? 10.f - 0.02f * x : (trib ? 10.2f - 0.02f * x + 0.03f * (z - 10) : 14.f);
					if ((z >= 2 && z <= 11) || (x >= 25 && x <= 32 && z >= 10)) j.kind[i] = RiverSim::WATER;
				}
			j.source_rate.assign(60 * 40, 0.f);
			for (int z = 4; z <= 9; z++) { j.kind[j.idx(0, z)] = RiverSim::SOURCE; j.source_rate[j.idx(0, z)] = 2.f / 6.f; }
			for (int x = 27; x <= 30; x++) { j.kind[j.idx(x, 39)] = RiverSim::SOURCE; j.source_rate[j.idx(x, 39)] = 1.f / 4.f; }
			for (int z = 4; z <= 9; z++) { j.kind[j.idx(59, z)] = RiverSim::OUTLET; j.outlet_level[j.idx(59, z)] = j.b[j.idx(59, z)] + 0.2f; }
			j.finish_setup();
			while (j.time < 1500.0 && !j.steady()) j.step(j.stable_dt());
			float up = 0.f, down = 0.f;
			for (int z = 5; z <= 8; z++) { up += j.d[j.idx(20, z)] * j.u[j.idx(20, z)]; down += j.d[j.idx(45, z)] * j.u[j.idx(45, z)]; }
			printf("      merge: steady %d, inflow %.2f out %.2f m3/s; main river flow above the confluence %.2f, below %.2f m3/s\n", (int)j.steady(), j.total_inflow(), j.outflow_rate, up, down);
			CHECK(j.steady() && std::fabs(j.outflow_rate - 3.f) < 0.15f && down > up * 1.3f, "P4 sim: a tributary's water joins the main river (more flow below the confluence)");
		}
		std::vector<int> nearest;
		std::vector<float> dist;
		{ // a plain cliff (grade 3) without side walls: the fall keeps about its lip's width
			RiverSim f;
			f.cell = 0.5f;
			f.manning = 0.05f;
			f.resize(120, 80);
			for (int z = 0; z < 80; z++)
				for (int x = 0; x < 120; x++) {
					const int i = f.idx(x, z);
					const float xm = x * 0.5f, zm = std::fabs(z * 0.5f - 20.f);
					f.b[i] = xm < 20.f ? 30.f - xm * 0.02f + (zm > 3.f ? std::min(3.f, (zm - 3.f) * 2.f) : 0.f) : xm < 28.f ? 29.6f - (xm - 20.f) * 3.f : 5.6f - (xm - 28.f) * 0.05f;
					f.kind[i] = RiverSim::WATER;
					if (x < 3 && zm <= 3.f) f.kind[i] = RiverSim::SOURCE;
					if (x > 116) {
						f.kind[i] = RiverSim::OUTLET;
						f.outlet_level[i] = -100.f;
					}
				}
			f.inflow = 4.f;
			f.finish_setup();
			for (int k = 0; k < 20000 && f.time < 120.0; k++) f.step(f.stable_dt(0.1f));
			double total = 0.0, inside = 0.0;
			for (int z = 0; z < 80; z++) { // two thirds down the face
				const double q = f.qx[f.idx(51, z)];
				total += q;
				if (std::fabs(z * 0.5f - 20.f) <= 5.f) inside += q;
			}
			printf("      river sim, plain cliff: %.1f %% of the fall within 5 m of its line\n", 100.0 * inside / total);
			CHECK(inside > 0.97 * total, "river sim: water falls down a cliff instead of spreading along it");
		}
		RiverSim m;
		m.cell = 1.f;
		m.resize(20, 20);
		mark_corridor(m, { 2.f, 17.f }, { 10.f, 10.f }, { 3.f, 3.f }, nearest, dist);
		const int marked = (int)std::count(m.kind.begin(), m.kind.end(), (uint8_t)RiverSim::WATER);
		CHECK(m.kind[m.idx(10, 10)] == RiverSim::WATER && m.kind[m.idx(10, 13)] == RiverSim::WATER && m.kind[m.idx(10, 14)] == RiverSim::INACTIVE &&
						marked > 90 && nearest[m.idx(10, 10)] >= 0,
				"P4 sim: the corridor is the cells within reach of the centre line");
	}

	// River sim physics: Manning's normal flow at any cell size; a stepped bed runs steady and continuous
	{
		// a straight channel, W wide, slope S, Q in; returns the mean depth and speed in its middle
		float rough = 0.035f;
		auto channel = [&rough](float p_cell, float p_slope, float p_q, const std::vector<float> *p_profile, float &r_d, float &r_u, float &r_min, bool &r_steady, float &r_spill) {
			const float L = 80.f, W = 6.f;
			const int nx = (int)std::lround(L / p_cell), nz = (int)std::lround((W + 4.f) / p_cell);
			RiverSim s;
			s.cell = p_cell;
			s.resize(nx, nz);
			for (int z = 0; z < nz; z++)
				for (int x = 0; x < nx; x++) {
					const int i = s.idx(x, z);
					const float zc = (z + 0.5f) * p_cell - 0.5f * (W + 4.f);
					const bool ch = std::fabs(zc) <= 0.5f * W;
					const float xm = x * p_cell;
					float bed = 20.f - p_slope * xm;
					if (p_profile) bed = (*p_profile)[std::min((int)p_profile->size() - 1, (int)std::lround(xm))];
					s.b[i] = bed + (ch ? 0.f : 3.f);
					s.kind[i] = RiverSim::WATER;
					if (ch && xm < 1.5f) s.kind[i] = RiverSim::SOURCE;
					if (ch && xm > L - 1.5f) {
						s.kind[i] = RiverSim::OUTLET;
						s.outlet_level[i] = s.b[i];
					}
				}
			s.inflow = p_q;
			s.manning = rough;
			s.finish_setup();
			while (s.time < 1500.0 && !s.steady()) s.step(s.stable_dt());
			double sd = 0.0, su = 0.0;
			int c = 0;
			r_min = 1e9f;
			for (int x = (int)(20.f / p_cell); x < (int)(60.f / p_cell); x++) {
				const int i = s.idx(x, nz / 2);
				sd += s.d[i];
				su += s.u[i];
				r_min = std::min(r_min, s.d[i]);
				c++;
			}
			r_d = (float)(sd / c);
			r_u = (float)(su / c);
			r_steady = s.steady();
			r_spill = s.spill_share();
		};
		const float S = 0.01f, Q = 1.5f, n = 0.035f;
		const float d_manning = std::pow(Q / 6.f * n / std::sqrt(S), 0.6f);
		float d1, u1, m1, d2, u2, m2, sp1, sp2;
		bool st1, st2;
		channel(1.f, S, Q, nullptr, d1, u1, m1, st1, sp1);
		channel(0.5f, S, Q, nullptr, d2, u2, m2, st2, sp2);
		printf("      sim physics: 1 %% slope, Manning depth %.3f m; simulated %.3f m (1 m cells) and %.3f m (0.5 m cells), %.2f / %.2f m/s\n", d_manning, d1, d2, u1, u2);
		CHECK(st1 && st2 && std::fabs(d1 - d_manning) < 0.15f * d_manning && std::fabs(d2 - d_manning) < 0.15f * d_manning,
				"river sim: steady water is Manning's normal depth, whatever the cell size");
		// a 15 % ramp: the Froude limit keeps the sheet at least critical depth, not mm thin
		float dr, ur, mr, spr;
		bool str;
		channel(1.f, 0.15f, Q, nullptr, dr, ur, mr, str, spr);
		const float hc = std::cbrt((Q / 6.f) * (Q / 6.f) / 9.81f);
		printf("      sim physics: 15 %% ramp: depth %.3f m (critical %.3f), %.2f m/s, steady %d\n", dr, hc, ur, (int)str);
		CHECK(str && dr > 0.8f * hc && mr > 0.05f, "river sim: on a steep ramp the water is a sheet of about critical depth, not a film");
		// the same 15 % drop as a stepped bed (1 % reaches, falls): steady, wet everywhere, nothing spills
		std::vector<float> prof(81);
		for (int i = 0; i <= 80; i++) prof[i] = 20.f - 0.15f * i;
		StepBedParams bp;
		bp.reach_slope = 0.01f;
		bp.max_step = 1.5f;
		bp.spacing = 18.f;
		const std::vector<StepFall> sf = step_bed(prof, 1.f, bp, {}, {}, nullptr);
		float ds_, us_, ms_, sps;
		bool sts;
		channel(1.f, 0.f, Q, &prof, ds_, us_, ms_, sts, sps);
		printf("      sim physics: stepped 15 %% (%zu falls): mean depth %.3f m, shallowest %.3f m, %.2f m/s, steady %d, spill %.1f %%\n", sf.size(), ds_, ms_, us_, (int)sts, 100.f * sps);
		CHECK(sts && ms_ > 0.05f && sps < 0.01f && ds_ > dr, "river sim: a stepped bed runs steady and continuous, with deeper, calmer water than the ramp");
		// sim_roughness: a rougher bed (0.05, a cobbled mountain stream) carries the same water deeper and slower
		rough = 0.05f;
		float dn, un, mn, spn;
		bool stn;
		channel(1.f, S, Q, nullptr, dn, un, mn, stn, spn);
		const float d_rough = std::pow(Q / 6.f * 0.05f / std::sqrt(S), 0.6f);
		printf("      sim physics: roughness 0.05: Manning depth %.3f m, simulated %.3f m, %.2f m/s (0.035: %.3f m, %.2f m/s)\n", d_rough, dn, un, d1, u1);
		CHECK(stn && std::fabs(dn - d_rough) < 0.15f * d_rough && dn > d1 && un < u1, "river sim: a rougher bed (sim_roughness) runs deeper and slower, as Manning says");
	}

	// Stepped bed (pool and drop)
	{
		std::vector<float> y(201);
		for (int i = 0; i <= 200; i++) y[i] = 100.f - 0.1f * i; // 10 % for 200 m
		const std::vector<float> ref = y;
		StepBedParams p;
		p.reach_slope = 0.01f;
		p.max_step = 1.5f;
		p.min_step = 0.3f;
		p.spacing = 15.f;
		std::vector<float> pool;
		const std::vector<StepFall> f = step_bed(y, 1.f, p, {}, {}, &pool);
		float reach = 0.f, tallest = 0.f, above = -1e9f, pmax = 0.f;
		for (int i = 0; i + 1 <= 200; i++) {
			bool fall = false;
			for (const StepFall &s : f) fall = fall || s.i == i;
			const float drop = y[i] - y[i + 1];
			if (fall) tallest = std::max(tallest, drop); else reach = std::max(reach, drop);
			above = std::max(above, y[i] - ref[i]);
		}
		for (float v : pool) pmax = std::max(pmax, v);
		printf("      stepped bed: 10 %% over 200 m -> %zu falls, tallest %.2f m, reaches <= %.2f %%, pools up to %.2f m\n", f.size(), tallest, 100.f * reach, pmax);
		CHECK(f.size() >= 10 && tallest <= 1.5f + 0.02f && reach <= 0.01f + 1e-4f && above <= 1e-4f && std::fabs(y[200] - ref[200]) < 1e-4f,
				"stepped bed: reaches at most reach_slope, falls at most max_step, never above the profile, same mouth");
		CHECK(pmax > 0.5f && pmax <= 0.76f, "stepped bed: a plunge pool below each fall (half its height)");
		std::vector<float> g(201);
		for (int i = 0; i <= 200; i++) g[i] = 100.f - 0.005f * i; // 0.5 %: a lowland river
		const std::vector<float> g0 = g;
		const std::vector<StepFall> fg = step_bed(g, 1.f, p, {}, {}, nullptr);
		CHECK(fg.empty() && g == g0, "stepped bed: a gentle river (under reach_slope) is left as it is");
		// medium slope: smaller steps about spacing apart (step-pool), not one tall fall every 100+ m
		std::vector<float> m(201);
		for (int i = 0; i <= 200; i++) m[i] = 100.f - 0.03f * i;
		const std::vector<StepFall> fm = step_bed(m, 1.f, p, {}, {}, nullptr);
		float hmax = 0.f;
		for (const StepFall &s : fm) hmax = std::max(hmax, s.height);
		printf("      stepped bed: 3 %% -> %zu steps up to %.2f m\n", fm.size(), hmax);
		CHECK(fm.size() >= 8 && hmax < 0.6f, "stepped bed: a 3 % stream gets small steps about spacing apart");
		// a Fall point: exactly its own height and pool, and only the short stretch below it changes
		auto marked = [&](float p_h, float p_pool, float p_len, std::vector<float> &r_y, std::vector<float> &r_pool, StepFall &r_fall) {
			r_y = ref;
			StepMark mk;
			mk.i = 100;
			mk.height = p_h;
			mk.pool_depth = p_pool;
			mk.pool_length = p_len;
			const std::vector<StepFall> ff = step_bed(r_y, 1.f, p, {}, { mk }, &r_pool);
			r_fall = StepFall();
			for (const StepFall &s : ff)
				if (s.i == 100) r_fall = s;
		};
		std::vector<float> ys, ps, yt, pt;
		StepFall small, tall;
		marked(0.8f, 0.3f, 3.f, ys, ps, small);
		marked(6.f, -1.f, -1.f, yt, pt, tall);
		int changed_below = 0, last_changed = 0; // samples below the fall whose bed differs from the all-Auto bed
		for (int i = 101; i <= 200; i++)
			if (std::fabs(ys[i] - y[i]) > 1e-4f) {
				changed_below++;
				last_changed = i;
			}
		const float pool_small = ps[101];
		printf("      stepped bed: Fall 0.8 m -> %.2f m (pool %.2f m, %d samples below changed, to %d); Fall 6 m -> %.2f m (pool %.2f m)\n", small.height,
				pool_small, changed_below, last_changed, tall.height, tall.pool);
		CHECK(small.marked && std::fabs(small.height - 0.8f) < 0.03f && std::fabs(small.pool - 0.3f) < 1e-4f && pool_small > 0.29f,
				"stepped bed: a Fall point is its own height with its own pool");
		CHECK(changed_below > 0 && last_changed <= 100 + 15, "stepped bed: a small Fall changes only the short stretch below it (on 10 %: about 9 m)");
		CHECK(std::fabs(tall.height - 6.f) < 0.03f && std::fabs(tall.pool - 3.f) < 0.05f, "stepped bed: a tall Fall too (pool from pool_depth)");
		std::vector<uint8_t> nf(201, STEP_AUTO);
		for (int i = 50; i <= 150; i++) nf[i] = STEP_NONE;
		std::vector<float> yn = ref;
		const std::vector<StepFall> fn = step_bed(yn, 1.f, p, nf, {}, nullptr);
		bool none_in = true;
		for (const StepFall &s : fn) none_in = none_in && (s.i < 50 || s.i > 150);
		CHECK(none_in, "stepped bed: No fall keeps falls out (a rapid)");
	}

	// D2: paint on autoshaded ground
	{
		PaintStore ps;
		const uint32_t autow = (0u << 27) | (1u << 22) | (200u << 14) | 1u; // autoshaded pixel
		std::vector<uint32_t> cur(1024, autow);
		std::vector<int> tex(1024, -1), ab(1024, -1); std::vector<float> bl(1024, 0.f);
		tex[0] = 5; bl[0] = 0.6f; ab[0] = 1; // flat ground: the autoshader shows texture 1 there
		tex[1] = 5; bl[1] = 0.6f; // no auto base known: pixel kept as it was underneath
		ps.apply_cell(0, 0, cur.data(), tex.data(), bl.data(), ab.data());
		const bool painted = !ctl::is_auto(cur[0]) && (cur[0] >> 27) == 1 && ctl::overlay(cur[0]) == 5 && ctl::blend(cur[0]) == 153 && cur[2] == autow;
		std::vector<int> none(1024, -1);
		ps.apply_cell(0, 0, cur.data(), none.data(), bl.data(), ab.data());
		CHECK(painted && cur[0] == autow && cur[1] == autow, "D2: painting leaves the autoshader with its dominant texture as base, removing the paint brings it back");
		CHECK(ctl::auto_dominant(1.f, 0.f, 1.f, 0.1f, 0, 1) == 1 && ctl::auto_dominant(0.5f, 0.f, 1.f, 0.1f, 0, 1) == 0, "D2: autoshader texture: overlay on flat ground, base on steep ground");
		// repainting (a path's texture changed): the caller picks the auto base from base_word(), like flush_controls.
		// Before the fix it looked at the written word (no auto bit), so every second repaint fell back under the autoshader.
		auto paint_like_flush = [&](int p_tex) {
			std::vector<int> t(1024, -1), a(1024, -1);
			t[0] = p_tex;
			if (ctl::is_auto(ps.base_word(0, 0, 0, cur[0]))) a[0] = 1;
			ps.apply_cell(0, 0, cur.data(), t.data(), bl.data(), a.data());
		};
		bool repaint_ok = true;
		const int seq[] = { 5, 7, 5, 9 };
		for (int t : seq) {
			paint_like_flush(t);
			repaint_ok = repaint_ok && !ctl::is_auto(cur[0]) && ctl::overlay(cur[0]) == t && (cur[0] >> 27) == 1;
		}
		ps.apply_cell(0, 0, cur.data(), none.data(), bl.data(), ab.data());
		CHECK(repaint_ok && cur[0] == autow, "D2/D3: changing the paint texture on autoshaded ground shows every time, removing it brings the autoshader back");
	}

	// ---------------------------------------------------------------- E1 sculpt areas
	{
		const int W = 96;
		auto make = [&](SculptField &f, float slope) {
			SculptRect r; r.x0 = 0; r.z0 = 0; r.x1 = W; r.z1 = W;
			f.setup(r, 1.f);
			f.base.resize(W * W);
			for (int z = 0; z < W; z++) for (int x = 0; x < W; x++) f.base[z * W + x] = 5.f + slope * x + 0.7f * std::sin(x * 0.9f) * std::cos(z * 0.8f);
			f.reset();
		};
		auto flat = std::make_shared<Brush>(); flat->w = flat->h = 1; flat->a = { 1.f };
		auto soft = Brush::round(32);
		SculptXform id;
		auto stroke = [](int tool, float size, float strength) { SculptStroke s; s.tool = tool; s.size = size; s.strength = strength; return s; };

		SculptStroke s = stroke(SCULPT_HEIGHT, 20.f, 1.f);
		s.height = 12.f; s.stamps.push_back({ 48.f, 48.f, 0.f }); s.brush = "circle0.exr"; s.ax = 3.f; s.texture = 7; s.color[1] = 0.25f;
		SculptStroke p;
		CHECK(SculptStroke::parse(s.serialize(), p) && p.serialize() == s.serialize() && p.brush == "circle0.exr" && p.stamps.size() == 1 && p.texture == 7, "E1: a stroke survives saving and loading");
		std::string cut = s.serialize();
		bool bad_ok = true;
		for (size_t n = 0; n < cut.size(); n++) bad_ok = bad_ok && !SculptStroke::parse(cut.substr(0, n), p);
		CHECK(bad_ok && !SculptStroke::parse(cut + "x", p), "E1: a truncated or overlong stroke is refused");

		SculptField a, b;
		make(a, 0.1f); make(b, 0.4f);
		a.apply(s, 0, id, *flat); b.apply(s, 0, id, *flat);
		CHECK(a.cur[48 * W + 48] == 12.f && b.cur[48 * W + 48] == 12.f, "E1: Height reaches its target whatever the ground under it");
		CHECK(a.cur[10 * W + 10] == a.base[10 * W + 10], "E1: nothing changes outside the brush");

		make(a, 0.f); make(b, 0.f);
		SculptStroke up = stroke(SCULPT_RAISE, 16.f, 0.5f), dn = stroke(SCULPT_LOWER, 16.f, 0.5f);
		for (int k = 0; k < 10; k++) up.stamps.push_back({ 30.f + 2 * k, 40.f, 0.1f * k });
		dn.stamps = up.stamps;
		a.apply(up, 0, id, *soft);
		CHECK(a.cur[40 * W + 40] > a.base[40 * W + 40] + 0.3f, "E1: Raise raises");
		a.apply(dn, 0, id, *soft);
		float worst = 0.f;
		for (int i = 0; i < W * W; i++) worst = std::max(worst, std::fabs(a.cur[i] - a.base[i]));
		CHECK(worst < 1e-4f, "E1: Lower undoes the same Raise");

		{ // strokes worked out in bands of rows, in any order, give the same bits as one after the other
			const ParallelFor back = [](int n, const std::function<void(int)> &fn) { for (int i = n - 1; i >= 0; i--) fn(i); };
			SculptField fa, fb;
			SculptRect r; r.x1 = r.z1 = 400;
			for (SculptField *f : { &fa, &fb }) {
				f->setup(r, 1.f);
				f->base.resize(400 * 400);
				for (int i = 0; i < 400 * 400; i++) f->base[i] = 3.f * std::sin(i * 0.013f) + (i % 400) * 0.02f;
				f->control_base.assign(400 * 400, 1u);
				f->color_base.assign(400 * 400, 0x80FFFFFFu);
				f->auto_on = true;
				f->reset();
			}
			for (int tool : { (int)SCULPT_RAISE, (int)SCULPT_SMOOTH, (int)SCULPT_HEIGHT, (int)SCULPT_SLOPE, (int)SCULPT_SPRAY, (int)SCULPT_PAINT, (int)SCULPT_COLOR }) {
				SculptStroke q = stroke(tool, 330.f, 0.6f);
				q.gamma = 1.4f; q.height = 4.f; q.bx = 300.f; q.bh = 9.f; q.texture = 3; q.color[0] = 0.2f;
				q.stamps = { { 180.f, 190.f, 0.4f }, { 230.f, 210.f, 1.f } };
				fa.apply(q, 0, id, *soft);
				fb.apply(q, 0, id, *soft, &back);
			}
			CHECK(std::memcmp(fa.cur.data(), fb.cur.data(), fa.cur.size() * 4) == 0 && fa.control == fb.control && fa.color == fb.color && fa.cur != fa.base && fa.control != fa.control_base,
					"strokes in parallel bands: the same bits as one row after the other");
		}
		{ // carry: a field taken over into a larger one, or a window of it, then painted on = all strokes replayed there
			auto field = [&](int x0, int z0, int x1, int z1, bool words) {
				SculptField f;
				SculptRect r; r.x0 = x0; r.z0 = z0; r.x1 = x1; r.z1 = z1;
				f.setup(r, 1.f);
				for (int z = z0; z < z1; z++) for (int x = x0; x < x1; x++) f.base.push_back(4.f + 0.9f * std::sin(x * 0.31f) * std::cos(z * 0.23f));
				if (words) f.control_base.assign(f.base.size(), 1u);
				f.auto_on = true;
				f.reset();
				return f;
			};
			SculptStroke q1 = stroke(SCULPT_RAISE, 16.f, 0.8f), q2 = stroke(SCULPT_SMOOTH, 18.f, 1.f), q3 = stroke(SCULPT_SPRAY, 14.f, 1.f), q4 = stroke(SCULPT_SMOOTH, 15.f, 1.f);
			q3.texture = 5;
			for (int k = 0; k < 9; k++) { q1.stamps.push_back({ 60.f + 3 * k, 60.f, 0.3f * k }); q2.stamps.push_back({ 62.f + 3 * k, 63.f, 0.2f * k }); q3.stamps.push_back({ 70.f, 55.f + 2 * k, 0.f }); q4.stamps.push_back({ 80.f + 4 * k, 66.f, 0.f }); }
			SculptRect tight = sculpt_stroke_rect(q1, id, 1.f);
			tight.add(sculpt_stroke_rect(q2, id, 1.f));
			SculptField small = field(tight.x0, tight.z0, tight.x1, tight.z1, false); // no texture strokes yet
			small.apply(q1, 0, id, *flat); small.apply(q2, 0, id, *flat);
			SculptField grown = field(0, 0, 160, 140, true), replayed = grown;
			const bool ok = grown.carry(small, 1e-3f);
			for (const SculptStroke *q : { &q1, &q2, &q3, &q4 }) replayed.apply(*q, 0, id, *flat);
			grown.apply(q3, 0, id, *flat); grown.apply(q4, 0, id, *flat);
			CHECK(ok && grown.cur == replayed.cur && grown.control == replayed.control && grown.cur != grown.base, "a paint field grown without replaying its strokes: the same bits as replaying them");
			SculptField win = field(70, 50, 100, 80, true);
			bool same = win.carry(replayed, 1e-3f);
			for (int z = 50; z < 80; z++) for (int x = 70; x < 100; x++) same = same && win.cur[win.index(x, z)] == replayed.cur[replayed.index(x, z)] && win.control[win.index(x, z)] == replayed.control[replayed.index(x, z)];
			CHECK(same, "a window of a paint field holds what the field holds there");
			SculptField other = field(70, 50, 100, 80, true);
			other.base[40] += 0.5f;
			other.reset();
			const std::vector<float> was = other.cur;
			CHECK(!other.carry(replayed, 1e-3f) && other.cur == was, "a paint field is not taken over where the ground is another");
		}
		{ // sculpt_change_reach: ground changed in a corner of the strokes -> nothing outside the rect it gives may differ
			std::vector<std::shared_ptr<const SculptStroke>> all;
			auto keep = [&](SculptStroke q) { all.push_back(std::make_shared<const SculptStroke>(std::move(q))); };
			SculptStroke h1 = stroke(SCULPT_HEIGHT, 14.f, 0.6f), sm = stroke(SCULPT_SMOOTH, 18.f, 1.f), rs = stroke(SCULPT_RAISE, 12.f, 0.5f);
			h1.height = 9.f;
			for (int k = 0; k < 8; k++) h1.stamps.push_back({ 20.f + 5 * k, 30.f, 0.2f * k });
			for (int k = 0; k < 12; k++) sm.stamps.push_back({ 24.f + 4 * k, 32.f + 2 * k, 0.1f * k });
			for (int k = 0; k < 5; k++) rs.stamps.push_back({ 50.f, 30.f + 6 * k, 0.f });
			keep(h1); keep(sm); keep(rs); keep(sm);
			SculptRect ch; ch.x0 = 26; ch.z0 = 28; ch.x1 = 34; ch.z1 = 35;
			make(a, 0.1f); make(b, 0.1f);
			for (int z = ch.z0; z < ch.z1; z++) for (int x = ch.x0; x < ch.x1; x++) b.base[z * W + x] += 30.f;
			b.reset();
			for (const auto &q : all) { a.apply(*q, 0, id, *flat); b.apply(*q, 0, id, *flat); }
			const SculptRect o = sculpt_change_reach(ch, all, id, 1.f);
			bool inside = true, grew = false;
			for (int z = 0; z < W; z++) for (int x = 0; x < W; x++) {
				if (a.cur[z * W + x] == b.cur[z * W + x]) continue;
				inside = inside && x >= o.x0 && x < o.x1 && z >= o.z0 && z < o.z1;
				grew = grew || x < ch.x0 || x >= ch.x1 || z < ch.z0 || z >= ch.z1;
			}
			CHECK(inside && grew && o.x1 - o.x0 < 60, "sculpt_change_reach holds everything a ground change alters, Smooth's spread included, and is not the whole field");
			SculptRect far_; far_.x0 = 80; far_.z0 = 4; far_.x1 = 90; far_.z1 = 10;
			CHECK(sculpt_change_reach(far_, all, id, 1.f).empty(), "sculpt_change_reach: ground no stroke touches changes nothing");
			std::vector<std::shared_ptr<const SculptStroke>> one{ all[0] };
			const SculptRect p1 = sculpt_change_reach(ch, one, id, 1.f);
			CHECK(p1.x0 == ch.x0 && p1.z0 == ch.z0 && p1.x1 == ch.x1 && p1.z1 == ch.z1, "sculpt_change_reach: without Smooth the change doesn't spread");
		}

		// paint layers
		{
			const std::string v1 = s.serialize();
			CHECK(v1.compare(0, 4, "SCS1") == 0, "layers: a stroke of layer 0 keeps the old format (same bytes, same cache hash)");
			SculptStroke l2 = s; l2.layer = 3;
			SculptStroke q;
			CHECK(l2.serialize().compare(0, 4, "SCS2") == 0 && SculptStroke::parse(l2.serialize(), q) && q.layer == 3 && q.serialize() == l2.serialize(), "layers: a stroke of another layer saves and loads its layer");
			SculptStroke q1;
			CHECK(SculptStroke::parse(v1, q1) && q1.layer == 0, "layers: an old stroke loads as layer 0");
			std::string cut2 = l2.serialize();
			bool bad2 = true;
			for (size_t n = 0; n < cut2.size(); n++) bad2 = bad2 && !SculptStroke::parse(cut2.substr(0, n), q);
			CHECK(bad2 && !SculptStroke::parse(cut2 + "x", q), "layers: a truncated or overlong SCS2 stroke is refused");

			// order: no layers = as painted; layers in list order, off and deleted ones left out
			const std::vector<int> ids = { 0, 1, 0, 2, 5 };
			auto o0 = sculpt_order(ids, {});
			bool asp = o0.size() == 5;
			for (size_t i = 0; i < o0.size(); i++) asp = asp && o0[i].index == i && o0[i].stamps == 1 && o0[i].strength == 1.f;
			CHECK(asp, "layers: without layers every stroke applies as painted, in order");
			std::vector<SculptLayer> L(3);
			L[0].id = 2; L[1].id = 0; L[1].stamps = 4; L[2].id = 1; L[2].enabled = false;
			auto o1 = sculpt_order(ids, L);
			CHECK(o1.size() == 3 && o1[0].index == 3 && o1[1].index == 0 && o1[2].index == 2 && o1[1].stamps == 4, "layers: layer by layer in list order, painting order within; off layer and deleted layer (5) left out");
			// deleting the first layer (id 0) and adding one: the new one must not take over layer 0's kept strokes
			CHECK(sculpt_next_layer_id({ 1 }, { 0, 1, 0 }) == 2 && sculpt_next_layer_id({}, { 0 }) == 1 && sculpt_next_layer_id({}, {}) == 0 && sculpt_next_layer_id({ 0, 3 }, {}) == 4,
					"layers: a new layer's id is above every layer's and stroke's (a deleted layer's strokes are never handed on)");
			const std::vector<int> legacy = { 0, 0, 0 };
			auto ul = sculpt_unlayered_ids(legacy);
			std::vector<SculptLayer> LL(ul.size());
			for (size_t i = 0; i < ul.size(); i++) LL[i].id = ul[i];
			auto o2 = sculpt_order(legacy, LL);
			bool same = o2.size() == legacy.size();
			for (size_t i = 0; i < o2.size(); i++) same = same && o2[i].index == i && o2[i].stamps == 1 && o2[i].strength == 1.f;
			CHECK(ul == std::vector<int>({ 0 }) && same, "layers: an area from before layers gets one layer (id 0) on load, and applies exactly what it did");
			CHECK(sculpt_unlayered_ids(ids) == std::vector<int>({ 0, 1, 2, 5 }), "layers: strokes left without layers get one layer per id, in id order");

			// stamps: one click with 20 = the same stamp held 20 times; strength scales
			SculptStroke click = stroke(SCULPT_RAISE, 16.f, 0.3f);
			click.stamps.push_back({ 48.f, 48.f, 0.f });
			SculptStroke held = click;
			held.stamps.assign(20, click.stamps[0]);
			SculptField c1, c2;
			make(c1, 0.1f); make(c2, 0.1f);
			c1.apply(sculpt_effective(click, 20, 1.f), 0, id, *soft);
			c2.apply(held, 0, id, *soft);
			CHECK(c1.cur == c2.cur && c1.cur[48 * W + 48] > c1.base[48 * W + 48] + 1.f, "layers: one click with stamps 20 gives exactly what holding still for 20 stamps gives");
			SculptField c3;
			make(c3, 0.1f);
			c3.apply(sculpt_effective(click, 20, 2.f), 0, id, *soft);
			const float d1 = c1.cur[48 * W + 48] - c1.base[48 * W + 48], d2 = c3.cur[48 * W + 48] - c3.base[48 * W + 48];
			CHECK(std::fabs(d2 - 2.f * d1) < 1e-3f, "layers: strength 2 raises twice as much");
			SculptStroke sm2 = stroke(SCULPT_SMOOTH, 18.f, 0.3f);
			sm2.stamps.push_back({ 40.f, 40.f, 0.f });
			SculptField s1, s5;
			make(s1, 0.f); make(s5, 0.f);
			s1.apply(sm2, 0, id, *soft);
			s5.apply(sculpt_effective(sm2, 5, 1.f), 0, id, *soft);
			auto rough = [&](const SculptField &f) { double r = 0; for (int z = 35; z < 45; z++) for (int x = 35; x < 45; x++) r += std::fabs(f.cur[z * W + x] - f.cur[z * W + x + 1]); return r; };
			CHECK(rough(s5) < rough(s1), "layers: Smooth with more stamps smooths more");
			// texture and colour tools: more stamps / strength come closer to the target; Paint texture is all or nothing
			{
				auto paint_field = [&](SculptField &f) {
					make(f, 0.f);
					f.control_base.assign((size_t)W * W, sctl::set(0u, sctl::BASE, 27, 1u));
					f.color_base.assign((size_t)W * W, 0x80FFFFFFu);
					f.reset();
				};
				auto blend = [&](const SculptField &f) { return (int)((f.control[48 * W + 48] & sctl::BLEND) >> 14); };
				SculptStroke sp = stroke(SCULPT_SPRAY, 16.f, 0.2f);
				sp.texture = 4;
				sp.stamps.push_back({ 48.f, 48.f, 0.f });
				SculptField f1, f5, f10;
				paint_field(f1); paint_field(f5); paint_field(f10);
				f1.apply(sp, 0, id, *soft);
				f5.apply(sculpt_effective(sp, 5, 1.f), 0, id, *soft);
				f10.apply(sculpt_effective(sp, 1, 2.f), 0, id, *soft);
				CHECK(blend(f1) > 0 && blend(f5) > 3 * blend(f1) && blend(f10) > blend(f1), "layers: Spray texture blends in more with more stamps or strength");
				SculptStroke pt = stroke(SCULPT_PAINT, 16.f, 1.f);
				pt.texture = 4;
				pt.stamps.push_back({ 48.f, 48.f, 0.f });
				SculptField p1, p20;
				paint_field(p1); paint_field(p20);
				p1.apply(pt, 0, id, *soft);
				p20.apply(sculpt_effective(pt, 20, 0.5f), 0, id, *soft);
				CHECK(p1.control == p20.control && (p1.control[48 * W + 48] >> 27) == 4u, "layers: Paint texture is the same with any stamps or strength (it sets the texture or not)");
				SculptStroke co = stroke(SCULPT_COLOR, 16.f, 0.1f);
				co.color[0] = 0.f;
				co.stamps.push_back({ 48.f, 48.f, 0.f });
				SculptField k1, k10;
				paint_field(k1); paint_field(k10);
				k1.apply(co, 0, id, *soft);
				k10.apply(sculpt_effective(co, 10, 1.f), 0, id, *soft);
				const int r1 = (int)(k1.color[48 * W + 48] & 255), r10 = (int)(k10.color[48 * W + 48] & 255);
				CHECK(r10 < r1 && r1 < 255, "layers: Color comes closer to its colour with more stamps");
			}
			SculptStroke ras2; ras2.tool = SCULPT_RASTER; ras2.rw = ras2.rh = 2; ras2.raster = { 1.f, 2.f, 3.f, 4.f };
			const SculptStroke re = sculpt_effective(ras2, 7, 0.5f);
			CHECK(re.raster == std::vector<float>({ 0.5f, 1.f, 1.5f, 2.f }), "layers: a collapsed layer is scaled by strength, not repeated");
			CHECK(sculpt_effective_hash(123, 1, 1.f) == 123 && sculpt_effective_hash(123, 2, 1.f) != 123 && sculpt_effective_hash(123, 1, 0.5f) != sculpt_effective_hash(123, 2, 1.f),
					"layers: a stroke left as painted keeps its cache key; stamps or strength change it");
		}

		// live painting (a few stamps at a time) equals replaying the stroke
		SculptStroke sm = stroke(SCULPT_SMOOTH, 18.f, 0.6f);
		for (int k = 0; k < 24; k++) sm.stamps.push_back({ 20.f + 2 * k, 50.f, 0.2f * k });
		make(a, 0.2f); make(b, 0.2f);
		a.apply(up, 0, id, *soft); a.apply(sm, 0, id, *soft);
		b.apply(up, 0, id, *soft);
		SculptStroke part = sm; part.stamps.clear();
		for (const SculptStamp &st : sm.stamps) { part.stamps.push_back(st); b.apply(part, part.stamps.size() - 1, id, *soft); }
		CHECK(a.cur == b.cur, "E1: stamps applied one by one give the same heights as a replay");
		float ra = 0.f, rb = 0.f;
		for (int x = 30; x < 60; x++) { ra += std::fabs(a.base[50 * W + x + 1] - 2 * a.base[50 * W + x] + a.base[50 * W + x - 1]); rb += std::fabs(a.cur[50 * W + x + 1] - 2 * a.cur[50 * W + x] + a.cur[50 * W + x - 1]); }
		CHECK(rb < 0.6f * ra, "E1: Smooth smooths");

		// a bigger field (the area grew) does not change the result
		SculptField big; { SculptRect r; r.x0 = -20; r.z0 = -20; r.x1 = W + 20; r.z1 = W + 20; big.setup(r, 1.f); }
		for (int z = -20; z < W + 20; z++) for (int x = -20; x < W + 20; x++) big.base.push_back(5.f + 0.2f * x + 0.7f * std::sin(x * 0.9f) * std::cos(z * 0.8f));
		big.reset(); big.apply(up, 0, id, *soft); big.apply(sm, 0, id, *soft);
		bool same = true;
		for (int z = 2; z < W - 2; z++) for (int x = 2; x < W - 2; x++) same = same && big.cur[big.index(x, z)] == a.cur[z * W + x];
		CHECK(same, "E1: the result does not depend on how large the evaluated field is");

		// moved area: the strokes move with it
		SculptXform mv; mv.ox = 10.f; mv.oz = 5.f;
		make(a, 0.f); for (float &v : a.base) v = 1.f; a.reset(); b = a;
		a.apply(up, 0, id, *soft); b.apply(up, 0, mv, *soft);
		CHECK(std::fabs(a.cur[40 * W + 40] - b.cur[45 * W + 50]) < 1e-4f, "E1: strokes follow the area when it moves");

		SculptStroke sl = stroke(SCULPT_SLOPE, 60.f, 1.f);
		sl.ax = 20; sl.az = 48; sl.ah = 0; sl.bx = 70; sl.bz = 48; sl.bh = 10; sl.stamps.push_back({ 45, 48, 0 });
		a.apply(sl, 0, id, *flat);
		CHECK(std::fabs(a.cur[48 * W + 45] - 5.f) < 1e-3f && std::fabs(a.cur[48 * W + 30] - 2.f) < 1e-3f, "E1: Slope makes an even ramp between its points");

		a.base[48 * W + 48] = NAN; a.reset(); a.apply(s, 0, id, *flat); a.apply(sm, 0, id, *soft);
		CHECK(std::isnan(a.cur[48 * W + 48]) && !std::isnan(a.cur[48 * W + 49]), "E1: pixels without terrain stay empty and do not spread");

		// collapsed strokes
		SculptStroke ras; ras.tool = SCULPT_RASTER; ras.rx = 10; ras.rz = 10; ras.rw = ras.rh = 4; ras.raster.assign(16, 2.f);
		make(a, 0.f); a.apply(ras, 0, id, *flat);
		CHECK(std::fabs(a.cur[11 * W + 11] - a.base[11 * W + 11] - 2.f) < 1e-5f && a.cur[30 * W + 30] == a.base[30 * W + 30], "E1: a collapsed layer adds its stored heights");

		// fill
		make(a, 0.3f);
		SculptFill f; f.tool = SCULPT_HEIGHT; f.height = 3.f;
		a.fill(f, [](float x, float z) { return x < 50.f ? 1.f : 0.f; });
		CHECK(a.cur[20 * W + 20] == 3.f && a.cur[20 * W + 60] == a.base[20 * W + 60], "E1: Fill Height levels the outline only");
		make(a, 0.3f);
		f = SculptFill(); f.tool = SCULPT_SLOPE;
		a.fill(f, [](float, float) { return 1.f; });
		CHECK(std::fabs((a.cur[50 * W + 80] - a.cur[50 * W + 10]) - 0.3f * 70) < 1.f, "E1: Fill Slope without points fits the ground");

		// paint words
		make(a, 0.f); a.control_base.assign(W * W, (2u << 27) | (3u << 22) | 1u); a.color_base.assign(W * W, 0x80FFFFFFu); a.reset();
		SculptStroke pt = stroke(SCULPT_PAINT, 10.f, 1.f); pt.texture = 9; pt.stamps.push_back({ 40, 40, 0 });
		a.apply(pt, 0, id, *flat);
		uint32_t cw = a.control[40 * W + 40];
		CHECK((cw >> 27) == 9 && !(cw & 1u) && ((cw >> 22) & 31) == 3, "E1: Paint sets the base texture and leaves the autoshader");
		CHECK(sctl::changed_fields(a.control_base[40 * W + 40], cw) == (sctl::BASE | sctl::AUTO), "E1: only the changed fields are patched");
		SculptStroke ho = stroke(SCULPT_HOLES, 10.f, 1.f); ho.stamps = pt.stamps; a.apply(ho, 0, id, *flat);
		CHECK(a.control[40 * W + 40] & sctl::HOLE, "E1: Holes cuts a hole");
		ho.subtract = true; a.apply(ho, 0, id, *flat);
		CHECK(!(a.control[40 * W + 40] & sctl::HOLE), "E1: Holes closes it again");
		{ // base 1 under overlay 2: spraying 5 goes from 2 to 5, base 1 never shows
			SculptStroke s5 = stroke(SCULPT_SPRAY, 10.f, 1.f); s5.texture = 5;
			uint32_t c = (1u << 27) | (2u << 22) | (220u << 14);
			bool ok = true;
			for (int k = 0; k < 8; k++) {
				c = SculptField::paint_control(s5, c, 1.f, 1.f);
				ok = ok && (c >> 27) == 2 && ((c >> 22) & 31) == 5;
			}
			CHECK(ok && ((c >> 14) & 255) == 255, "E1: spraying over an overlay shows no third texture");
		}
		{ // whatever two textures are there: nothing but the sprayed one jumps up, and it always arrives
			bool smooth = true, arrives = true;
			for (float st : { 0.1f, 0.33f, 1.f })
				for (uint32_t bl = 0; bl < 256; bl += 5) {
					SculptStroke s5 = stroke(SCULPT_SPRAY, 10.f, st); s5.texture = 5;
					uint32_t c = (1u << 27) | (2u << 22) | (bl << 14);
					auto share = [](uint32_t w, uint32_t t) { const int b = (w >> 14) & 255; return ((w >> 27) == t ? 255 - b : 0) + (((w >> 22) & 31) == t ? b : 0); };
					const int add = (int)std::lround(std::min(0.5f, st * 0.25f) * 255.f), limit = std::max(38, 3 * add);
					int steps = 0;
					for (; steps < 200 && share(c, 5) < 255; steps++) {
						const uint32_t n = SculptField::paint_control(s5, c, 1.f, st);
						for (uint32_t t : { 1u, 2u }) smooth = smooth && share(n, t) - share(c, t) <= limit;
						c = n;
					}
					arrives = arrives && steps <= 255 / add + 1 + (128 / (3 * add) + 1);
				}
			CHECK(smooth && arrives, "spray: over two textures the weaker one fades out before the new one takes its place");
		}
		{ // a sprayed vertex starts from what shows there: the texture overrides, else the autoshader's mix
			SculptField f;
			SculptRect r; r.x0 = 40; r.z0 = 30; r.x1 = 140; r.z1 = 130;
			auto ground = [](int x, int z) { return 52.f + 9.f * std::sin(x * 0.11f) * std::cos(z * 0.07f); };
			f.setup(r, 1.f);
			for (int z = r.z0; z < r.z1; z++) for (int x = r.x0; x < r.x1; x++) f.base.push_back(ground(x, z));
			f.control_base.assign(f.base.size(), 1u);
			f.auto_on = true; f.auto_reduction = 0.f;
			f.reset();
			const uint32_t mix = f.shown_word(f.cur, 30, 30, 1u);
			CHECK(!ctl::is_auto(mix) && (mix >> 27) == 0 && ctl::overlay(mix) == 1 && ctl::blend(mix) > 0 && ctl::blend(mix) < 255, "spray: on plain autoshaded ground it starts from both its textures");
			auto sr = std::make_shared<ShownRules>();
			TextureRule t; t.texture = 10; t.height_min = 50.f; t.height_falloff = 6.f; t.slope_max = 30.f; t.noise_amount = 0.4f; t.noise_scale = 10.f; t.seed = 7;
			TextureRule hollow; hollow.texture = 6; hollow.ground_shape = 1; hollow.shape_radius = 8.f; hollow.shape_depth = 2.f;
			sr->set.rules = { t };
			TerrainView view; view.region_size = 256; view.vertex_spacing = 1.f;
			std::vector<float> hm(256 * 256);
			for (int z = 0; z < 256; z++) for (int x = 0; x < 256; x++) hm[z * 256 + x] = ground(x, z);
			view.add_region(0, 0, hm.data(), nullptr);
			std::vector<uint16_t> want(256 * 256);
			auto compare = [&](int margin, int &r_far) {
				texture_rules_region(view, 0, 0, sr->set, nullptr, {}, want.data());
				f.rules = sr;
				int n = 0, same = 0;
				r_far = 0;
				for (int z = margin; z < f.h - margin; z++) for (int x = margin; x < f.w - margin; x++) {
					const uint32_t a = f.shown_word(f.cur, x, z, 1u), b = ctl::rule_apply(1u, want[(z + 30) * 256 + x + 40]);
					float sa[32] = {}, sb[32] = {};
					sa[a >> 27] += 255 - ctl::blend(a); sa[ctl::overlay(a)] += ctl::blend(a);
					sb[b >> 27] += 255 - ctl::blend(b); sb[ctl::overlay(b)] += ctl::blend(b);
					float d = 0.f; for (int k = 0; k < 32; k++) d = std::max(d, std::fabs(sa[k] - sb[k]));
					if (d > 26.f) r_far++;
					n++; same += d <= 5.f;
				}
				return (float)same / n;
			};
			int far = 0;
			const float plain = compare(sr->reach(1.f), far);
			CHECK(plain > 0.999f && far == 0, "spray: the overrides' textures it starts from are the ones the bake writes");
			sr->set.rules = { t, hollow };
			const float shaped = compare(sr->reach(1.f), far);
			printf("      spray start against the bake: %.2f %% the same, with a hollows rule %.2f %% (%d far off)\n", plain * 100.f, shaped * 100.f, far);
			CHECK(shaped > 0.97f, "spray: the same with hollows and ridges, to within its coarser average");
			sr->set.rules = { t };
			SculptStroke s5 = stroke(SCULPT_SPRAY, 30.f, 0.33f); s5.texture = 5; int sx = -1, sz = -1; // a spot the override covers
			for (int z = 20; z < 80 && sx < 0; z++) for (int x = 20; x < 80 && sx < 0; x++) if ((f.shown_word(f.cur, x, z, 1u) >> 27) == 10) { sx = x; sz = z; }
			s5.stamps.push_back({ (float)(sx + r.x0), (float)(sz + r.z0), 0.f });
			f.apply(s5, 0, id, *flat);
			const uint32_t now = f.control[sz * f.w + sx];
			CHECK(sx >= 0 && (now >> 27) == 10 && !ctl::is_auto(now), "spray: the first stamp on an override's texture leaves that texture under it");
		}
		SculptStroke sp = stroke(SCULPT_SPRAY, 10.f, 1.f); sp.texture = 12; for (int k = 0; k < 10; k++) sp.stamps.push_back({ 40, 40, 0 });
		a.apply(sp, 0, id, *flat);
		CHECK(((a.control[40 * W + 40] >> 22) & 31) == 12 && ((a.control[40 * W + 40] >> 14) & 255) == 255, "E1: Spray builds up its overlay texture");
		SculptStroke co = stroke(SCULPT_COLOR, 10.f, 1.f); co.color[0] = 1; co.color[1] = 0; co.color[2] = 0; co.stamps = pt.stamps; a.apply(co, 0, id, *flat);
		CHECK(a.color[40 * W + 40] == 0x800000FFu, "E1: Color keeps the wetness");
		SculptStroke we = stroke(SCULPT_WETNESS, 10.f, 1.f); we.wetness = 1.f; we.stamps = pt.stamps; a.apply(we, 0, id, *flat);
		CHECK(a.color[40 * W + 40] == 0x000000FFu, "E1: Wetness keeps the colour");

		// patches and values in the paint store
		std::vector<uint32_t> cur(1024, 5u << 27), mask(1024, 0), bits(1024, 0);
		mask[3] = sctl::HOLE; bits[3] = sctl::HOLE; mask[4] = sctl::BASE; bits[4] = 8u << 27;
		std::vector<int> tx(1024, -1); std::vector<float> bl(1024, 0.f); tx[4] = 2; bl[4] = 1.f;
		PaintStore ps;
		ps.apply_cell(0, 0, cur.data(), tx.data(), bl.data(), nullptr, mask.data(), bits.data());
		CHECK((cur[3] & sctl::HOLE) && (cur[4] >> 27) == 8 && ctl::overlay(cur[4]) == 2 && cur[5] == 5u << 27, "E1: path paint goes on top of sculpt paint");
		ps.apply_cell(0, 0, cur.data(), nullptr, nullptr);
		CHECK(cur[3] == 5u << 27 && cur[4] == 5u << 27 && ps.empty(), "E1: removing both restores the original words");
		std::vector<uint8_t> on(1024, 0); on[7] = 1; std::vector<uint32_t> val(1024, 123u);
		ps.apply_values(0, 0, cur.data(), on.data(), val.data());
		val[7] = 456u; ps.apply_values(0, 0, cur.data(), on.data(), val.data());
		const bool painted = cur[7] == 456u;
		ps.apply_values(0, 0, cur.data(), nullptr, nullptr);
		CHECK(painted && cur[7] == 5u << 27 && ps.empty(), "E1: colour values are repainted and taken back exactly");
	}

	// ---------------------------------------------------------------- river wetness
	{
		const uint32_t white = 0x80FFFFFFu; // neutral: white tint, alpha 0.5 (no roughness change)
		const uint32_t w1 = wet_color(white, 1.f), wh = wet_color(white, 0.5f);
		CHECK((w1 & 255u) < 255u && (w1 & 255u) > 150u && (w1 >> 24) < 70u, "wetness: fully wet is darker (not black) and glossier");
		CHECK((wh & 255u) > (w1 & 255u) && (wh >> 24) > (w1 >> 24) && wet_color(white, 0.f) == white, "wetness: half as wet is in between, none is unchanged");
		CHECK((wet_color(0x10FFFFFFu, 1.f) >> 24) == 0x10u, "wetness: ground already painted wetter keeps its wetness");
		// apply_values: wetness over a sculpt colour, and taken back
		std::vector<uint32_t> cur(1024, white);
		std::vector<uint8_t> on(1024, 0), wet(1024, 0); on[1] = 1; wet[1] = 255; wet[2] = 255;
		std::vector<uint32_t> val(1024, 0x80FF0000u); // a blue sculpt tint
		PaintStore ps;
		ps.apply_values(0, 0, cur.data(), on.data(), val.data(), nullptr, wet.data());
		const bool both = cur[1] == wet_color(0x80FF0000u, 1.f) && cur[2] == wet_color(white, 1.f) && cur[3] == white;
		ps.apply_values(0, 0, cur.data(), nullptr, nullptr);
		CHECK(both && cur[1] == white && cur[2] == white && ps.empty(), "wetness: laid over the colour map and taken back exactly");
		// a straight river: bed at 0, water 1 m deep; ground under the water wet, the bank fading with height
		PathDef P;
		for (int i = 0; i <= 40; i++) {
			PathSample q; q.x = 5.f * i; q.z = 0.f; q.y = 0.f; q.hw = 3.f; q.sh = 2.f; q.wl = 1.f; q.wh = 0.3f; q.wr = 1.f;
			P.s.push_back(q);
		}
		P.wetness = 1.f; P.wet_reach = 1.f;
		PathField f; f.paths.push_back(P); f.build();
		std::vector<PathHit> tmp;
		const float under = f.wetness_at(100.f, 0.f, 0.f, tmp), line = f.wetness_at(100.f, 2.5f, 1.05f, tmp);
		const float high = f.wetness_at(100.f, 4.f, 3.f, tmp), far = f.wetness_at(100.f, 9.f, 1.f, tmp);
		printf("      wetness: under %.2f, just above the water %.2f, 2 m above %.3f, beyond the reach %.2f\n", under, line, high, far);
		CHECK(under == 1.f && line > 0.5f && high < 0.01f && far == 0.f, "wetness: wet under the water, fading above it, dry beyond its reach");
		// a river on a raised bed: ground beside it lower than the water is not under it, only the bank's band is wet
		const float beside = f.wetness_at(100.f, 3.4f, 0.5f, tmp), below = f.wetness_at(100.f, 8.f, -5.f, tmp);
		CHECK(beside > 0.3f && below == 0.f, "wetness: ground beside a raised river stays dry beyond the bank's band");
		PathField off = f; off.paths[0].wetness = 0.f; off.build();
		CHECK(off.wetness_at(100.f, 0.f, 0.f, tmp) == 0.f, "wetness: off when the path's wetness is 0");
		PathField dry = f; for (PathSample &q : dry.paths[0].s) q.wl = NAN; dry.build();
		CHECK(dry.wetness_at(100.f, 0.f, 0.f, tmp) == 0.f, "wetness: none where the (simulated) river is dry");
	}

	// ---------------------------------------------------------------- river sound
	{
		// along +x, 1 m apart: calm (0.1 %) to 40, rapids (5 %) to 60, a 3 m fall at 70, calm again. Water 0.8 m deep.
		std::vector<RiverSoundSample> in;
		float bed = 20.f;
		for (int i = 0; i < 100; i++) {
			if (i > 0) bed -= i <= 40 ? 0.001f : i <= 60 ? 0.05f : (i == 70 || i == 71) ? 1.5f : 0.001f;
			RiverSoundSample q; q.x = (float)i; q.z = 0.f; q.nx = 0.f; q.nz = 1.f; q.hw = 4.f; q.edge = 5.f; q.bed = bed; q.level = bed + 0.8f;
			in.push_back(q);
		}
		RiverSoundMap m; m.build(in, 0.f);
		printf("      sound: calm v %.2f Fr %.2f, rapids v %.2f Fr %.2f, %d fall(s) of %.1f m\n", m.s[20].v, m.s[20].froude, m.s[50].v, m.s[50].froude, (int)m.falls.size(), m.falls.empty() ? 0.f : m.falls[0].height);
		CHECK(m.s[20].rapids < 0.1f && m.s[50].rapids > 0.9f, "sound: a gentle reach is calm, a steep one white water");
		CHECK(m.falls.size() == 1 && std::fabs(m.falls[0].height - 3.f) < 0.2f && m.falls[0].x >= 70.f && m.falls[0].x <= 72.f, "sound: the fall is found, at its foot, with its height");
		{ // a cascade as a staircase (a 1.5 m step every 2 m, 6 steps) is one fall of 9 m
			std::vector<RiverSoundSample> st = in;
			for (int i = 0; i < 100; i++) st[i].level = st[i].bed + 0.8f - (i < 80 ? 0.f : 1.5f * (float)std::min(6, (i - 79 + 1) / 2));
			RiverSoundMap ms; ms.build(st, 0.f);
			float big = 0.f;
			for (const RiverSoundFall &f : ms.falls) big = std::max(big, f.height);
			CHECK(big > 8.5f && big < 9.5f, "sound: a staircase cascade is one tall fall");
		}
		{ // the user's stretches: calm over the rapids, silent, a fall of their own, no automatic fall there
			std::vector<int> modes(100, SOUND_AUTO);
			for (int i = 45; i <= 55; i++) modes[i] = SOUND_CALM;
			for (int i = 0; i <= 10; i++) modes[i] = SOUND_SILENT;
			for (int i = 68; i <= 73; i++) modes[i] = SOUND_CALM; // over the automatic fall
			for (int i = 25; i <= 27; i++) modes[i] = SOUND_FALL; // a fall where the ground is gentle
			RiverSoundMap mm; mm.build(in, 0.f, {}, modes);
			float gs = 0.f;
			const bool calm = mm.s[50].rapids == 0.f && mm.s[58].rapids > 0.9f, silent = mm.s[5].calm_gain == 0.f;
			const bool fall = mm.falls.size() == 1 && mm.falls[0].x >= 24.f && mm.falls[0].x <= 28.f && std::fabs(mm.falls[0].height - 2.f) < 0.1f;
			mm.loudest(0, 5.f, 21.f, 3.f, 4.f, gs);
			CHECK(calm && silent && fall, "sound: per-point modes: calm, silent, a fall of their own (2 m), the automatic one gone");
		}
		{
			float a, b, c, d;
			river_sound_reach(KIND_FALL, 3.f, a, b);
			river_sound_reach(KIND_FALL, 30.f, c, d);
			CHECK(a == 6.5f && b == 190.f && c == 17.f && d == 400.f, "sound: automatic size and range of a fall (capped at 10 m)");
		}
		float g = 0.f;
		const int lc = m.loudest(0, 20.f, 21.f, 10.f, 4.f, g), lr = m.loudest(1, 20.f, 21.f, 10.f, 4.f, g);
		CHECK(lc >= 15 && lc <= 25 && lr >= 40 && lr <= 45, "sound: the calm sound sits beside the listener, the rapids' at their nearest end");
		float lv, dp, cx, cz;
		const bool w = m.water_at(20.f, 2.f, m.s[20].bed + 0.1f, lv, dp, cx, cz);
		CHECK(w && std::fabs(dp - 0.7f) < 1e-3f && cx > 0.f && std::fabs(cz) < 1e-4f, "sound: in the water: its depth and a current down the river");
		CHECK(!m.water_at(20.f, 8.f, m.s[20].bed, lv, dp, cx, cz) && !m.water_at(20.f, 2.f, m.s[20].level + 0.5f, lv, dp, cx, cz) && !m.water_at(-5.f, 0.f, 0.f, lv, dp, cx, cz),
				"sound: no water beyond the banks, on high ground or past the ends");
		m.water_at(20.f, 2.f, m.s[20].bed, lv, dp, cx, cz, true);
		CHECK(cx < 0.f, "sound: an upstream river's current runs the other way");
		// a body: starting in the water is quiet; falling in splashes; bobbing at the surface doesn't
		RiverContact c;
		CHECK(c.step(true, 0.f, 1.f, 0.0) == RiverContact::NONE && c.in, "sound: a body that starts in the water makes no splash");
		RiverContact d;
		d.step(true, 2.f, 1.f, 0.0);
		const bool entered = d.step(true, 0.9f, 1.f, 0.1) == RiverContact::ENTERED;
		const bool bob = d.step(true, 1.02f, 1.f, 0.2) == RiverContact::NONE && d.step(true, 0.99f, 1.f, 0.3) == RiverContact::NONE;
		const bool left = d.step(true, 1.2f, 1.f, 0.4) == RiverContact::LEFT;
		CHECK(entered && bob && left, "sound: in, bobbing at the surface without events, out");
		CHECK(splash_gain(0.2f, 0.5f, 0.8f) == 0.f && splash_gain(6.f, 0.f, 0.8f) > splash_gain(2.f, 0.f, 0.8f) && splash_gain(4.f, 0.f, 1.5f) > splash_gain(4.f, 0.f, 0.3f),
				"sound: walking in is no splash; a harder fall and a bigger body are louder");
		CHECK(splash_pitch(1.6f) < splash_pitch(0.3f) && wade_gain(0.f, 0.5f) == 0.f && wade_gain(2.f, 0.5f) > wade_gain(1.f, 0.5f), "sound: big bodies sound lower; wading follows the speed");
	}

	// ---------------------------------------------------------------- waterfalls, displacement
	{
		{ // obstacles: an open shell (a photoscan without a bottom) is a rock, a bridge isn't
			RiverSim s;
			s.resize(41, 41);
			s.cell = 0.5f;
			auto ball = [](float cy, float r, float from, float to, float squash) { // rings of a sphere, from / to: share of its height
				std::vector<float> t;
				const int N = 24, M = 12;
				for (int i = 0; i < M; i++)
					for (int j = 0; j < N; j++) {
						auto p = [&](int a, int b) {
							const float ph = 3.14159265f * (from + (to - from) * (float)a / M), th = 6.2831853f * (float)b / N;
							return std::vector<float>{ 10.f + r * std::sin(ph) * std::cos(th), cy + r * squash * std::cos(ph), 10.f + r * std::sin(ph) * std::sin(th) };
						};
						for (auto &q : { p(i, j), p(i + 1, j), p(i + 1, j + 1), p(i, j), p(i + 1, j + 1), p(i, j + 1) }) t.insert(t.end(), q.begin(), q.end());
					}
				return t;
			};
			auto run = [&](const std::vector<float> &t) {
				std::vector<float> top(41 * 41, -1e30f);
				add_obstacle(s, t, top);
				int c = 0;
				for (float v : top) c += v > 0.5f;
				return std::make_pair(c, top[s.idx(20, 20)]);
			};
			const auto closed = run(ball(0.5f, 2.f, 0.f, 1.f, 1.f)), shell = run(ball(-0.1f, 2.f, 0.f, 0.5f, 1.2f)), off = run(ball(0.4f, 2.f, 0.f, 0.5f, 1.2f)), hang = run(ball(2.5f, 2.f, 0.f, 0.5f, 1.f));
			printf("      obstacle: closed %d cells, open shell %d, rim 0.4 m off the ground %d, hanging %d\n", closed.first, shell.first, off.first, hang.first);
			CHECK(closed.first > 25 && std::fabs(closed.second - 2.5f) < 0.1f, "obstacle: a closed rock stands in the water");
			CHECK(shell.first > 25 && std::fabs(shell.second - 2.3f) < 0.1f, "obstacle: an open-bottomed rock is solid too");
			CHECK(off.first > 25, "obstacle: its rim may stand a little off uneven ground");
			CHECK(hang.first == 0, "obstacle: what hangs in the air is not");
			std::vector<float> deck; // 4 m wide, along the river 10 m: its ends stand on the banks, water runs under it
			for (int i = 0; i < 41 * 41; i++) s.b[i] = std::fabs((i % 41) * 0.5f - 10.f) > 5.f ? 2.f : 0.f;
			const float d[6][3] = { { 3, 2.2f, 8 }, { 17, 2.2f, 8 }, { 17, 2.2f, 12 }, { 3, 2.2f, 8 }, { 17, 2.2f, 12 }, { 3, 2.2f, 12 } };
			for (auto &v : d) deck.insert(deck.end(), v, v + 3);
			std::vector<float> top(41 * 41, -1e30f);
			add_obstacle(s, deck, top);
			CHECK(top[s.idx(20, 20)] < -1e29f && top[s.idx(14, 20)] < -1e29f, "obstacle: the river runs under a bridge");
		}
		{ // full momentum: still water over a rough bed, half of it dry, stays still
			RiverSim s;
			s.resize(40, 40);
			for (int i = 0; i < 1600; i++) {
				s.b[i] = 1.5f * value_noise(5, (i % 40) * 0.4f, (i / 40) * 0.4f);
				s.kind[i] = i % 40 > 0 && i % 40 < 39 && i / 40 > 0 && i / 40 < 39 ? RiverSim::WATER : RiverSim::INACTIVE;
				s.b[i] += s.kind[i] == RiverSim::INACTIVE ? 5.f : 0.f;
				s.d[i] = s.kind[i] == RiverSim::INACTIVE ? 0.f : std::max(0.f, 0.9f - s.b[i]);
			}
			s.finish_setup();
			SweCpu w;
			w.setup(s);
			const double v0 = w.volume();
			for (int k = 0; k < 400; k++) w.step();
			w.finish(s);
			printf("      swe: still water moves at most %.6f m/s, volume %.6f -> %.6f\n", s.max_speed, v0, w.volume());
			CHECK(s.max_speed < 1e-2f && std::fabs(w.volume() - v0) < 1e-3 * v0, "swe: still water stays still, over a bed and beside dry ground");
		}
		{ // a dam break on a dry flat bed: Ritter's solution
			RiverSim s;
			s.resize(403, 3);
			s.cell = 0.5f;
			for (int i = 0; i < 403 * 3; i++) {
				const int x = i % 403;
				s.kind[i] = i / 403 == 1 && x > 0 && x < 402 ? RiverSim::WATER : RiverSim::INACTIVE;
				s.b[i] = s.kind[i] == RiverSim::INACTIVE ? 50.f : 0.f;
				s.d[i] = s.kind[i] == RiverSim::WATER && x <= 201 ? 1.f : 0.f;
			}
			s.manning = 0.f;
			s.finish_setup();
			SweCpu w;
			w.setup(s);
			while (w.time < 8.0) w.step();
			w.finish(s);
			double err = 0.0;
			int c = 0;
			for (int x = 120; x < 280; x++, c++) {
				const float X = (x - 201.5f) * 0.5f, c0 = std::sqrt(9.81f), xt = X / (float)w.time;
				const float ex = xt < -c0 ? 1.f : (xt > 2 * c0 ? 0.f : (2 * c0 - xt) * (2 * c0 - xt) / (9.f * 9.81f));
				err += std::fabs(s.d[s.idx(x, 1)] - ex);
			}
			printf("      swe: dam break, mean depth error %.4f m (of 1 m)\n", err / c);
			CHECK(err / c < 0.012, "swe: a dam break matches the exact solution");
		}
		for (float slope : { 0.01f, 0.1f }) { // steady flow down a channel: Manning's depth
			RiverSim s;
			const int nx = 9, nz = 120;
			s.resize(nx, nz);
			s.manning = 0.05f;
			s.inflow = 5.f; // 1 m2/s over 5 cells
			for (int i = 0; i < nx * nz; i++) {
				const int x = i % nx, z = i / nx;
				s.b[i] = -slope * z + (x < 2 || x > 6 ? 5.f : 0.f);
				s.kind[i] = x < 1 || x > 7 || z < 1 || z > nz - 2 ? RiverSim::INACTIVE : (z < 3 && x >= 2 && x <= 6 ? RiverSim::SOURCE : (z > nz - 4 ? RiverSim::OUTLET : RiverSim::WATER));
				s.outlet_level[i] = s.b[i] + 0.1f;
				if (z == 0) s.b[i] += 5.f;
			}
			s.finish_setup();
			SweCpu w;
			w.setup(s);
			SweSettle st;
			while (w.time < 400.0 && !st.done(w.time)) {
				w.step(st.averaging());
				st.update(w.time, w.drained + w.spilled, w.volume(), 5.f);
			}
			w.finish(s);
			const float h = s.d[s.idx(4, 60)], ex = std::pow(0.05f / std::sqrt(slope), 0.6f);
			printf("      swe: %.0f %% slope: depth %.3f m, Manning %.3f m, settled after %.0f s\n", slope * 100, h, ex, st.since);
			CHECK(st.done(w.time) && std::fabs(h - ex) < 0.06f * ex, "swe: steady water runs at Manning's depth");
			CHECK(std::fabs(w.volume() + w.drained + w.spilled - 5.0 * w.time) < 0.01 * 5.0 * w.time, "swe: water is conserved");
		}
		{ // momentum: a jet entering a wide pool goes straight on; a hydraulic jump makes foam; a rock sheds a wake
			RiverSim s;
			const int nx = 41, nz = 90;
			s.resize(nx, nz);
			s.manning = 0.03f;
			s.inflow = 6.f;
			for (int i = 0; i < nx * nz; i++) {
				const int x = i % nx, z = i / nx;
				const bool ch = std::abs(x - 20) <= 2;
				s.b[i] = z < 30 ? (ch ? 2.f - 0.06f * z : 6.f) : -0.6f;
				s.kind[i] = x < 1 || x > nx - 2 || z < 1 || z > nz - 2 ? RiverSim::INACTIVE : (z < 3 && ch ? RiverSim::SOURCE : (z > nz - 4 ? RiverSim::OUTLET : RiverSim::WATER));
				s.outlet_level[i] = 0.3f;
				if (s.kind[i] == RiverSim::INACTIVE) s.b[i] = 8.f;
			}
			s.finish_setup();
			SweCpu w;
			w.setup(s);
			while (w.time < 200.0) w.step(w.time > 160.0);
			w.finish(s);
			const float mid = s.v[s.idx(20, 45)], side = s.v[s.idx(6, 45)];
			float foam = 0.f;
			for (int z = 24; z < 45; z++) foam = std::max(foam, s.foam[s.idx(20, z)]);
			printf("      swe: jet 15 m into the pool %.2f m/s, at its side %.2f m/s, foam at the jump %.2f\n", mid, side, foam);
			CHECK(mid > 0.6f && side < 0.5f * mid, "swe: a jet keeps its momentum across a pool, with a back eddy or slack beside it");
			CHECK(foam > 0.2f, "swe: foam where the flow breaks");
		}
		{ // foam from shear (Ihmsen et al. 2012's trapped air): a deep, subcritical jet enters still water. Nothing breaks
			// (no jump, Froude ~0.5, a smooth bed), but the eddy line between the jet and the pool whitens; the still pool
			// beside it and the jet's own middle upstream stay clear.
			RiverSim s;
			const int nx = 61, nz = 120;
			s.resize(nx, nz);
			s.cell = 0.25f;
			s.manning = 0.02f;
			s.inflow = 2.f * 1.2f * 2.f; // 2 m/s, 1.2 m deep, 2 m wide
			for (int i = 0; i < nx * nz; i++) {
				const int x = i % nx, z = i / nx;
				const bool ch = std::abs(x - 30) <= 4;
				s.b[i] = z < 30 && !ch ? 4.f : -1.2f;
				s.kind[i] = x < 1 || x > nx - 2 || z < 1 || z > nz - 2 ? RiverSim::INACTIVE : (z < 4 && ch ? RiverSim::SOURCE : (z > nz - 5 && ch ? RiverSim::OUTLET : RiverSim::WATER));
				s.outlet_level[i] = 0.f;
				s.d[i] = s.b[i] < 0.f ? 1.2f : 0.f;
				if (s.kind[i] == RiverSim::INACTIVE) s.b[i] = 8.f, s.d[i] = 0.f;
			}
			s.finish_setup();
			SweCpu w;
			w.setup(s);
			while (w.time < 60.0) w.step(w.time > 45.0);
			w.finish(s);
			float line = 0.f, pool = 0.f, jet = 0.f, fr = 0.f;
			for (int z = 40; z < 80; z++) {
				for (int x = 23; x <= 37; x++) line = std::max(line, s.foam[s.idx(x, z)]);
				pool = std::max(pool, s.foam[s.idx(6, z)]);
			}
			for (int z = 10; z < 28; z++) jet = std::max(jet, s.foam[s.idx(30, z)]);
			for (int z = 10; z < 80; z++) fr = std::max(fr, std::hypot(s.u[s.idx(30, z)], s.v[s.idx(30, z)]) / std::sqrt(9.81f * std::max(0.01f, s.d[s.idx(30, z)])));
			printf("      swe: deep jet (Froude %.2f) into still water: foam on the eddy line %.2f, in the still pool %.2f, in the jet upstream %.2f\n", fr, line, pool, jet);
			CHECK(fr < 0.9f && line > 0.15f, "swe: foam on the eddy line between a fast jet and still water (shear), with nothing breaking");
			CHECK(pool < 0.05f && jet < 0.05f, "swe: no shear foam in still water nor in the jet's even middle");
		}
		{ // energy weighting: a 1 cm film running 0.5 m/s down a smooth 10 % slab is above critical (Froude ~1.6) but has too
			// little energy to take in air: it stays clear. (Before: the Froude term alone whitened it to about 0.35.)
			RiverSim s;
			const int nx = 9, nz = 80;
			s.resize(nx, nz);
			s.manning = 0.03f;
			s.inflow = 5.f * 0.005f; // 0.005 m2/s over 5 cells
			for (int i = 0; i < nx * nz; i++) {
				const int x = i % nx, z = i / nx;
				s.b[i] = -0.1f * z + (x < 2 || x > 6 ? 5.f : 0.f);
				s.kind[i] = x < 1 || x > 7 || z < 1 || z > nz - 2 ? RiverSim::INACTIVE : (z < 3 && x >= 2 && x <= 6 ? RiverSim::SOURCE : (z > nz - 4 ? RiverSim::OUTLET : RiverSim::WATER));
				s.outlet_level[i] = s.b[i] + 0.005f;
				if (z == 0) s.b[i] += 5.f;
			}
			s.finish_setup();
			SweCpu w;
			w.setup(s);
			while (w.time < 300.0) w.step(w.time > 250.0);
			w.finish(s);
			const int c = s.idx(4, 40);
			const float v = std::hypot(s.u[c], s.v[c]), fr = v / std::sqrt(9.81f * std::max(1e-4f, s.d[c]));
			printf("      swe: thin film %.3f m deep, %.2f m/s, Froude %.2f: foam %.3f\n", s.d[c], v, fr, s.foam[c]);
			CHECK(fr > 1.2f && v < 0.8f && s.foam[c] < 0.05f, "swe: slow water stays clear even above critical (foam needs energy)");
		}
		{ // the open 60 degree face again, with full momentum
			RiverSim s;
			const int nx = 51, nz = 44;
			s.resize(nx, nz);
			s.manning = 0.05f;
			s.inflow = 4.f;
			for (int i = 0; i < nx * nz; i++) {
				const float X = (float)(i % nx) - 25.f, Z = (float)(i / nx), c = std::fabs(X);
				s.b[i] = Z <= 20.f ? -0.01f * Z + (c < 3.f ? 0.f : (c < 4.f ? c - 3.f : 1.f)) : -std::min(10.f, (Z - 20.f) * 1.732f) - 0.2f;
				s.kind[i] = Z < 2.f && c < 3.f ? RiverSim::SOURCE : (Z > 40.f ? RiverSim::OUTLET : RiverSim::WATER);
				s.outlet_level[i] = -9.8f;
			}
			s.finish_setup();
			SweCpu w;
			w.setup(s);
			while (w.time < 120.0) w.step(w.time > 100.0);
			w.finish(s);
			int w0 = 0, w1 = 0;
			float fast = 0.f;
			for (int x = 0; x < nx; x++) {
				w0 += s.d[s.idx(x, 19)] > 0.025f;
				w1 += s.d[s.idx(x, 25)] > 0.025f;
				fast = std::max(fast, s.v[s.idx(x, 24)]);
			}
			printf("      swe: 60 degree face: %d m wide at the lip, %d m near the foot, %.1f m/s\n", w0, w1, fast);
			CHECK(w1 <= w0 + 2 && fast > 2.5f, "swe: water falls down an open face without fanning out");
			CHECK(std::fabs(w.volume() + w.drained + w.spilled - 4.0 * w.time) < 0.01 * 4.0 * w.time, "swe: water is conserved on a face");
		}
		{ // water from a 6 m channel down an open 60 degree face: it must not fan out
			RiverSim s;
			const int nx = 51, nz = 40;
			s.resize(nx, nz);
			s.manning = 0.05f;
			s.inflow = 4.f;
			for (int i = 0; i < nx * nz; i++) {
				const float X = (float)(i % nx) - 25.f, Z = (float)(i / nx), c = std::fabs(X);
				s.b[i] = Z <= 20.f ? -0.01f * Z + (c < 3.f ? 0.f : (c < 4.f ? c - 3.f : 1.f)) : -std::min(10.f, (Z - 20.f) * 1.732f) - 0.2f;
				s.kind[i] = Z < 2.f && c < 3.f ? RiverSim::SOURCE : (Z > 37.f ? RiverSim::OUTLET : RiverSim::WATER);
				s.outlet_level[i] = -9.8f;
			}
			s.finish_setup();
			while (s.time < 120.0) s.step(s.stable_dt());
			int w0 = 0, w1 = 0;
			for (int x = 0; x < nx; x++) {
				w0 += s.d[s.idx(x, 19)] > 0.025f;
				w1 += s.d[s.idx(x, 25)] > 0.025f;
			}
			float fast = 0.f;
			for (int x = 0; x < nx; x++) fast = std::max(fast, s.v[s.idx(x, 24)]);
			printf("      fall: %d m wide at the lip, %d m near the foot, %.1f m/s\n", w0, w1, fast);
			CHECK(w1 <= w0 + 2 && fast > 2.5f, "fall: water doesn't fan out over an open face");
			CHECK(std::fabs(s.added - s.drained - s.spilled - s.water_volume()) < 0.01 * s.added, "fall: water is conserved on a face");
		}
		FallDetectParams fp;
		std::vector<float> y;
		for (int i = 0; i < 200; i++) y.push_back(i < 100 ? 10.f : 8.5f); // a 1.5 m step, 0.5 m samples
		auto f = detect_falls(y, 0.5f, fp);
		CHECK(f.size() == 1 && f[0].lip == 99 && f[0].foot == 100 && std::fabs(f[0].height - 1.5f) < 1e-4f, "fall: a 1.5 m step is found, lip to foot");
		for (int i = 0; i < 200; i++) y[i] = 10.f - 0.2f * 0.5f * i; // a 20 % slope
		CHECK(detect_falls(y, 0.5f, fp).empty(), "fall: a 20 % slope is rapids, not a fall");
		for (int i = 0; i < 200; i++) y[i] = 50.f - 0.5f * 0.5f * i + 0.05f * ((i * 5) % 3); // 50 m down at 27 degrees, bumpy
		CHECK(detect_falls(y, 0.5f, fp).empty(), "fall: a long 27 degree slope is a chute, not a waterfall");
		for (int i = 0; i < 200; i++) y[i] = 50.f - 0.35f * i + (i % 8 == 0 ? 0.15f : 0.f); // 35 degrees
		CHECK(detect_falls(y, 0.5f, fp).empty(), "fall: nor is a 35 degree one");
		for (int i = 0; i < 200; i++) y[i] = i < 100 ? 10.f : 9.6f;
		CHECK(detect_falls(y, 0.5f, fp).empty(), "fall: a 0.4 m step stays part of the surface");
		for (int i = 0; i < 200; i++) y[i] = i < 60 ? 20.f : (i < 70 ? 20.f - 0.5f * (i - 60) : (i < 72 ? 15.f : (i < 82 ? 15.f - 0.5f * (i - 71) : 10.f)));
		f = detect_falls(y, 0.5f, fp);
		CHECK(f.size() == 1 && f[0].height > 9.f, "fall: a short ledge does not split a cascade");
		for (int i = 0; i < 200; i++) y[i] = i < 60 ? 20.f : (i < 120 ? 16.f : 12.f);
		f = detect_falls(y, 0.5f, fp);
		CHECK(f.size() == 2 && f[0].foot <= f[1].lip, "fall: two steps with a pool between are two falls");

		for (int i = 0; i < 200; i++) y[i] = (i < 100 ? 20.f : 16.f) + 0.1f * ((i * 7) % 3); // a 4 m cliff on bumpy ground
		f = detect_falls(y, 1.f, fp);
		std::vector<float> ys = y;
		per_reach(ys, f, [](std::vector<float> &part, int) { smooth_heights(part, 10); });
		CHECK(f.size() == 1 && ys[f[0].lip] - ys[f[0].foot] > 3.8f && std::fabs(ys[50] - 20.1f) < 0.05f, "fall: keep_cliffs smooths the reaches and keeps the cliff");
		{ // a Fall point with bed_steps off: every sample No fall, one mark
			std::vector<float> g2(200);
			for (int i = 0; i < 200; i++) g2[i] = 20.f - 0.05f * i;
			const std::vector<float> was = g2;
			StepBedParams sb;
			StepMark mk;
			mk.i = 80; mk.height = 2.f; mk.pool_depth = 0.f;
			const auto sf = step_bed(g2, 1.f, sb, std::vector<uint8_t>(200, STEP_NONE), { mk }, nullptr);
			bool same = true;
			for (int i = 0; i < 80; i++) same = same && std::fabs(g2[i] - was[i]) < 1e-4f;
			for (int i = 140; i < 200; i++) same = same && std::fabs(g2[i] - was[i]) < 1e-4f;
			CHECK(sf.size() == 1 && std::fabs(sf[0].height - 2.f) < 0.02f && same, "fall: a Fall point alone changes only the stretch below it");
		}
		// Terrain3D's displacement: 2 x scale x 0.04 / (uv scale) x (height - 0.5 + offset)
		CHECK(std::fabs(t3d_displacement(1.f, 0.f, 1.f, 0.1f, 1.f) - 0.4f) < 1e-5f, "displacement: white at uv 0.1 rises 0.4 m");
		CHECK(std::fabs(t3d_displacement(0.5f, 0.f, 1.f, 0.1f, 1.f)) < 1e-6f, "displacement: mid grey does not move");
		CHECK(std::fabs(t3d_displacement(1.f, 0.f, 100.f, 0.1f, 1.f) - 1.f) < 1e-5f, "displacement: clamped to 1 m like the shader");
	}

	{ // live interaction
		auto water = [](float flow, float bank) { // a channel along x, level 10, |z| < bank
			WaterMap m;
			auto V = [&](float x, float z) { return WaterMap::Vert{ x, 10.f, z, flow, 0.f, 2.2f }; };
			m.add_triangle(V(-40, -bank), V(40, -bank), V(40, bank));
			m.add_triangle(V(-40, -bank), V(40, bank), V(-40, bank));
			return m;
		};
		auto body = [](float x, float y, float z) {
			LiveShape b;
			b.type = LiveShape::CAPSULE;
			b.radius = 0.4f;
			b.half[1] = 0.85f;
			b.now.o[0] = x; b.now.o[1] = y; b.now.o[2] = z;
			b.before = b.now;
			return b;
		};
		auto at = [](const RiverLive &L, const std::vector<float> &f, float x, float z) { return f[L.index((int)std::floor(x / L.DX), (int)std::floor(z / L.DX))]; };
		auto range = [&](const RiverLive &L, float x0, float x1, float z0, float z1) {
			float lo = 0.f, hi = 0.f;
			for (float x = x0; x < x1; x += L.DX)
				for (float z = z0; z < z1; z += L.DX) { lo = std::min(lo, at(L, L.h, x, z)); hi = std::max(hi, at(L, L.h, x, z)); }
			return hi - lo;
		};
		const WaterMap still = water(0.f, 11.f), stream = water(1.5f, 11.f);
		WaterMap::Sample w;
		CHECK(stream.at(3.2f, -1.7f, w) && std::fabs(w.y - 10.f) < 1e-4f && std::fabs(w.fx - 1.5f) < 1e-4f, "live: level and current looked up");
		CHECK(!stream.at(0.f, 14.f, w), "live: no water beyond the bank");
		{
			RiverLive L;
			L.follow(0.f, 0.f, still);
			for (int k = 0; k < 60; k++) L.run({ body(0.f, 10.f, 0.f) }, 1);
			CHECK(range(L, -3, 3, -3, 3) < 1e-3f, "live: standing in still water makes no waves");
			RiverLive A;
			A.follow(0.f, 0.f, still);
			LiveShape hi = body(0.f, 14.f, 0.f);
			for (int k = 0; k < 30; k++) { hi.before = hi.now; hi.now.o[0] += 0.05f; A.run({ hi }, 1); }
			CHECK(A.energy == 0.f, "live: nothing from a body above the water");
		}
		{ // a waterfall landing: hits all along its line send out rings that cross and add up, on both sides; no water made
			RiverLive L;
			L.follow(0.f, 0.f, still);
			LiveFall f;
			f.x = 0.f, f.z = 0.f, f.ax = 0.f, f.az = 1.f, f.half_w = 1.5f, f.kick = 3.5f; // a 3 m line along z
			L.falls = { f };
			for (int k = 0; k < 120; k++) L.run({}, 1);
			const float out_r = range(L, 2.f, 3.f, -1.f, 1.f), out_l = range(L, -3.f, -2.f, -1.f, 1.f), far = range(L, 9.f, 10.f, -1.f, 1.f);
			double sum = 0.0, mag = 0.0;
			for (float x = -6.f; x < 6.f; x += L.DX)
				for (float z = -6.f; z < 6.f; z += L.DX) sum += at(L, L.h, x, z), mag += std::fabs(at(L, L.h, x, z));
			printf("  waterfall into still water, 2 s: waves 2-3 m out %.3f m (other side %.3f), 9-10 m out %.4f m; water made %.4f of the waves' %.3f\n", out_r, out_l, far, sum, mag);
			CHECK(out_r > 0.01f && out_l > 0.5f * out_r && out_r > 0.5f * out_l, "live: a waterfall's hits send rings out on both sides of where it lands");
			CHECK(far < 0.3f * out_r, "live: they travel at the wave speed (2.2 m/s: not 9 m out after 2 s)");
			CHECK(std::fabs(sum) < 0.05 * mag, "live: the hits make or lose no water (a crater and its rim)");
			RiverLive Q;
			Q.follow(0.f, 0.f, still);
			f.x = 300.f;
			Q.falls = { f };
			for (int k = 0; k < 30; k++) Q.run({}, 1);
			CHECK(Q.energy == 0.f, "live: a waterfall out of reach does nothing");
		}
		{ // jump in
			RiverLive L;
			L.follow(0.f, 0.f, still);
			LiveShape b = body(0.f, 11.5f, 0.f);
			for (int k = 0; k < 20; k++) { b.before = b.now; b.now.o[1] -= 0.1f; L.run({ b }, 1); }
			b.before = b.now;
			for (int k = 0; k < 40; k++) L.run({ b }, 1);
			const float r = range(L, 1.2f, 2.8f, -0.2f, 0.2f), r2 = range(L, -0.2f, 0.2f, 1.2f, 2.8f);
			printf("  jump in: ring %.3f m after 0.7 s\n", r);
			CHECK(r > 0.01f && std::fabs(r - r2) < 0.3f * r, "live: jumping in makes a ring, the same all around");
			CHECK(range(L, 8.f, 9.f, -0.2f, 0.2f) < 0.002f, "live: it travels at the wave speed");
			for (int k = 0; k < 900; k++) L.run({ b }, 1);
			CHECK(L.energy < 0.05f, "live: calm again 15 s later");
		}
		{ // wade
			RiverLive L;
			LiveShape b = body(-6.f, 10.f, 0.f);
			for (int k = 0; k < 180; k++) {
				b.before = b.now;
				b.now.o[0] += 3.5f / 60.f;
				L.follow(b.now.o[0], 0.f, still);
				L.run({ b }, 1);
			}
			const float x = b.now.o[0];
			const float ahead = range(L, x + 2.f, x + 3.f, -1, 1), behind = range(L, x - 4.f, x - 1.f, -3, 3), bow = range(L, x, x + 0.8f, -0.3f, 0.3f);
			printf("  wading 3.5 m/s: bow %.3f m, wake %.3f m, ahead %.3f m, foam behind %.2f\n", bow, behind, ahead, at(L, L.foam, x - 1.5f, 0.1f));
			CHECK(bow > 0.02f && behind > 0.03f && ahead < 0.2f * behind, "live: a bow wave and a wake behind, nothing far ahead");
			CHECK(std::fabs(range(L, x - 4, x - 1, 0.5f, 3) - range(L, x - 4, x - 1, -3, -0.5f)) < 0.35f * behind, "live: the wake is the same on both sides");
			CHECK(at(L, L.foam, x - 1.f, 0.1f) > 0.1f, "live: foam behind");
		}
		{ // stand in a current
			RiverLive L;
			L.follow(0.f, 0.f, stream);
			const LiveShape b = body(0.f, 10.f, 0.f);
			for (int k = 0; k < 240; k++) L.run({ b }, 1);
			const float up = at(L, L.h, -0.6f, 0.f), down = at(L, L.h, 0.6f, 0.f);
			printf("  standing in 1.5 m/s: upstream %+.3f m, downstream %+.3f m\n", up, down);
			CHECK(up > 0.01f && down < -0.005f, "live: the current piles up before a standing body and dips behind it");
			float mx = 0.f;
			for (float q : L.h) mx = std::max(mx, std::fabs(q));
			CHECK(mx < 0.39f, "live: stays bounded");
		}
		{ // ripples are carried without being washed out, and scrolling keeps them in place
			RiverLive L;
			L.follow(0.f, 0.f, stream);
			for (int j = L.oz; j < L.oz + L.N; j++)
				for (int i = L.ox; i < L.ox + L.N; i++) {
					const float x = L.x_of(i), z = L.x_of(j);
					L.foam[L.index(i, j)] = std::exp(-(x * x + z * z) * 4.f);
				}
			L.wake_all();
			for (int k = 0; k < 60; k++) L.run({}, 1);
			CHECK(at(L, L.foam, 1.5f, 0.f) > 3.f * at(L, L.foam, 0.2f, 0.f), "live: foam drifts with the current");
			const float was = at(L, L.foam, 1.5f, 0.f);
			L.follow(4.f, 3.f, stream);
			CHECK(std::fabs(at(L, L.foam, 1.5f, 0.f) - was) < 1e-6f, "live: following the player keeps the water where it is");
			// a whole turn around: what stayed in reach is untouched, what left is gone, nothing shows up on the other side
			RiverLive W;
			W.follow(0.f, 0.f, stream);
			LiveShape wb = body(0.f, 10.f, 0.f);
			for (int k = 0; k < 120; k++) W.run({ wb }, 1);
			const float keep = at(W, W.h, -0.6f, 0.f);
			for (float a = 0.f; a < 6.3f; a += 0.1f) W.follow(8.f * std::cos(a), 8.f * std::sin(a), stream);
			CHECK(std::fabs(at(W, W.h, -0.6f, 0.f) - keep) < 1e-6f, "live: turning the camera doesn't touch the waves");
			W.follow(200.f, 0.f, stream);
			float left = 0.f;
			for (float q : W.h) left = std::max(left, std::fabs(q));
			for (uint16_t q : W.out) left = std::max(left, (float)q);
			CHECK(left == 0.f, "live: what leaves the reach is forgotten");
			// the cost follows what moves, not the reach
			RiverLive Big(1024, 0.125f);
			Big.follow(0.f, 0.f, stream);
			for (int k = 0; k < 120; k++) Big.run({ wb }, 1);
			const auto t0 = std::chrono::steady_clock::now();
			for (int k = 0; k < 120; k++) Big.run({ wb }, 1);
			const double ms = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count() * 1000.0 / 120.0;
			printf("  one body, 128 m reach: %.3f ms a step, %d of %d blocks\n", ms, (int)Big.active.size(), (int)Big.blocks.size());
			{ // on several threads: the same waves
				SmallPool pool(3);
				RiverLive One, Many;
				Many.pool = &pool;
				for (RiverLive *q : { &One, &Many }) {
					q->follow(0.f, 0.f, stream);
					for (int k = 0; k < 200; k++) q->run({ wb }, 1);
				}
				bool same = One.active.size() == Many.active.size();
				for (size_t k = 0; k < One.h.size(); k++) same = same && One.h[k] == Many.h[k] && One.foam[k] == Many.foam[k];
				CHECK(same, "live: threads make no difference");
			}
			CHECK((int)Big.active.size() < 400, "live: only the blocks that move are worked on");
		}
		{ // a rock: an open shell that stands out of the water, a bridge over it, a stone deep under it
			auto box = [](float x, float y0, float y1, float r, bool bottom) {
				std::vector<float> t;
				auto quad = [&](const float (&q)[4][3]) {
					for (int k : { 0, 1, 2, 0, 2, 3 }) t.insert(t.end(), { q[k][0], q[k][1], q[k][2] });
				};
				const float a = x - r, b = x + r;
				quad({ { a, y1, -r }, { b, y1, -r }, { b, y1, r }, { a, y1, r } });
				if (bottom) return t;
				quad({ { a, y0, -r }, { b, y0, -r }, { b, y1, -r }, { a, y1, -r } });
				quad({ { a, y0, r }, { b, y0, r }, { b, y1, r }, { a, y1, r } });
				quad({ { a, y0, -r }, { a, y0, r }, { a, y1, r }, { a, y1, -r } });
				quad({ { b, y0, -r }, { b, y0, r }, { b, y1, r }, { b, y1, -r } });
				return t;
			};
			LiveRock rock, bridge, deep;
			rock.build(box(0.f, 9.f, 10.6f, 0.8f, false), stream);
			bridge.build(box(0.f, 0.f, 10.8f, 1.5f, true), stream);
			deep.build(box(0.f, 6.f, 8.f, 0.8f, false), stream);
			bool none = true;
			for (float q : bridge.top) none = none && q < -1e29f;
			CHECK(!rock.top.empty() && rock.at(0.f, 0.f) > 10.5f && rock.at(1.5f, 0.f) < -1e29f, "live: a rock without a bottom is solid");
			CHECK(none, "live: water goes under a bridge");
			CHECK(deep.top.empty(), "live: a stone far under the water doesn't count");
			RiverLive L;
			const std::vector<LiveRock> rs = { rock };
			L.follow(0.f, 0.f, stream, false, &rs);
			float lo = 1e9f, hi = -1e9f;
			for (int k = 0; k < 900; k++) {
				L.run({}, 1);
				if (k > 300) {
					lo = std::min(lo, at(L, L.h, 2.5f, 0.7f));
					hi = std::max(hi, at(L, L.h, 2.5f, 0.7f));
				}
			}
			const float before = at(L, L.h, -1.15f, 0.f), behind = at(L, L.h, 1.15f, 0.f);
			printf("  rock in 1.5 m/s: before %+.3f m, behind %+.3f m, foam in its wake %.2f, before %.2f, wake moves %.3f m, energy %.1f\n", before, behind, at(L, L.foam, 2.f, 0.6f), at(L, L.foam, -3.f, 0.f), hi - lo, L.energy);
			CHECK(before > 0.015f && before > behind + 0.02f, "live: water piles up before a rock");
			CHECK(at(L, L.foam, 2.f, 0.6f) > 0.08f && at(L, L.foam, -3.f, 0.f) < 0.02f, "live: foam in its wake, none before it");
			CHECK(hi - lo > 0.004f, "live: the wake keeps moving");
			CHECK(L.energy / 10.f < 0.39f, "live: a rock's waves stay bounded");
			{ // a rock's own strength (live_obstacle_strength), apart from the bodies'
				float moved[3];
				const float gains[3] = { 0.f, 0.25f, 1.f };
				for (int g = 0; g < 3; g++) {
					LiveRock r2 = rock;
					r2.gain = gains[g];
					const std::vector<LiveRock> rs2 = { r2 };
					RiverLive L2;
					L2.strength = 1.f;
					L2.follow(0.f, 0.f, stream, false, &rs2);
					float a = 1e9f, b = -1e9f;
					for (int k = 0; k < 900; k++) {
						L2.run({}, 1);
						if (k > 300) {
							a = std::min(a, at(L2, L2.h, 2.5f, 0.7f));
							b = std::max(b, at(L2, L2.h, 2.5f, 0.7f));
						}
					}
					moved[g] = b - a;
				}
				printf("  rock strength 0 / 0.25 / 1: wake moves %.4f / %.4f / %.4f m\n", moved[0], moved[1], moved[2]);
				CHECK(moved[0] < 1e-5f, "live: a rock with strength 0 leaves the water alone");
				CHECK(moved[1] < 0.5f * moved[2] && moved[1] > 0.f, "live: a weaker rock stirs the water less");
			}
			{ // a sheet standing across the current, a tube without ends
				std::vector<float> sheet, tube;
				auto quad = [](std::vector<float> &t2, float ax, float az, float bx, float bz, float y0, float y1) {
					for (auto p : { std::array<float, 3>{ ax, y0, az }, { bx, y0, bz }, { bx, y1, bz }, { ax, y0, az }, { bx, y1, bz }, { ax, y1, az } }) t2.insert(t2.end(), p.begin(), p.end());
				};
				quad(sheet, 0.03f, -0.9f, 0.03f, 0.9f, 9.f, 10.5f);
				for (int q = 0; q < 12; q++) quad(tube, std::cos(q * 0.5236f), std::sin(q * 0.5236f), std::cos((q + 1) * 0.5236f), std::sin((q + 1) * 0.5236f), 9.f, 10.5f);
				for (int type = 0; type < 2; type++) {
					LiveRock r;
					r.build(type ? tube : sheet, stream);
					RiverLive O;
					const std::vector<LiveRock> one = { r };
					O.follow(0.f, 0.f, stream, false, &one);
					for (int k = 0; k < 400; k++) O.run({}, 1);
					const float rip = range(O, 0.5f, 4.f, -2.f, 2.f), fm = at(O, O.foam, 2.2f, 0.8f);
					printf("  %s: ripples %.3f m, foam %.2f\n", type ? "open tube" : "sheet", rip, fm);
					CHECK(rip > 0.02f && O.energy / 10.f < 0.39f, "live: open walls make ripples");
					LiveRock m2;
					m2.build_moving(type ? tube : sheet);
					std::vector<LiveMover> one_m(1);
					one_m[0].rock = &m2;
					RiverLive P2;
					for (int k = 0; k < 90; k++) {
						one_m[0].before[0] = one_m[0].now[0];
						one_m[0].now[0] += 2.f / 60.f;
						P2.follow(one_m[0].now[0], 0.f, still);
						P2.run({}, 1, &one_m);
					}
					CHECK(range(P2, one_m[0].now[0] - 4.f, one_m[0].now[0] - 0.5f, -2.f, 2.f) > 0.015f, "live: and when they move");
				}
			}
			{ // an open shell on the move
				LiveRock shell;
				shell.build_moving(box(0.f, 9.f, 10.6f, 0.8f, false));
				RiverLive M;
				M.follow(0.f, 0.f, still);
				std::vector<LiveMover> mv(1);
				mv[0].rock = &shell;
				for (int k = 0; k < 120; k++) {
					for (int q = 0; q < 3; q++) mv[0].before[q] = mv[0].now[q];
					mv[0].now[0] += 2.5f / 60.f;
					M.follow(mv[0].now[0], 0.f, still);
					M.run({}, 1, &mv);
				}
				const float x = mv[0].now[0], wake = range(M, x - 5.f, x - 1.2f, -3.f, 3.f);
				printf("  open shell pulled at 2.5 m/s: wake %.3f m\n", wake);
				CHECK(wake > 0.04f, "live: an open mesh that moves makes a wake");
				for (int q = 0; q < 3; q++) mv[0].before[q] = mv[0].now[q];
				for (int k = 0; k < 1200; k++) M.run({}, 1, &mv);
				CHECK(M.energy < 0.03f, "live: still again after it stopped");
			}
			{ // a body at rest in a current: its waves move
				RiverLive B;
				B.follow(0.f, 0.f, stream);
				float l2 = 1e9f, h2 = -1e9f;
				for (int k = 0; k < 600; k++) {
					B.run({ body(0.f, 10.f, 0.f) }, 1);
					if (k < 240) continue;
					l2 = std::min(l2, at(B, B.h, 1.5f, 0.5f));
					h2 = std::max(h2, at(B, B.h, 1.5f, 0.5f));
				}
				printf("  body at rest in 1.5 m/s: waves behind it move by %.3f m\n", h2 - l2);
				CHECK(h2 - l2 > 0.003f, "live: the waves of a body at rest keep moving");
			}
			{ // its ripples: what moves in the water a little off to the side
				float lo2[3] = { 1e9f, 1e9f, 1e9f }, hi2[3] = { -1e9f, -1e9f, -1e9f };
				RiverLive L3;
				L3.follow(0.f, 0.f, stream, false, &rs);
				const float px[3] = { 0.f, -1.6f, 3.f }, pz[3] = { 1.9f, 0.f, 1.5f };
				for (int k = 0; k < 600; k++) {
					L3.run({}, 1);
					if (k < 300) continue;
					for (int q = 0; q < 3; q++) {
						lo2[q] = std::min(lo2[q], at(L3, L3.h, px[q], pz[q]));
						hi2[q] = std::max(hi2[q], at(L3, L3.h, px[q], pz[q]));
					}
				}
				printf("  rock ripples in 1.5 m/s: beside %.3f m, before %.3f m, behind %.3f m, energy %.2f\n", hi2[0] - lo2[0], hi2[1] - lo2[1], hi2[2] - lo2[2], L3.energy);
				CHECK(hi2[0] - lo2[0] > 0.02f && hi2[2] - lo2[2] > 0.02f, "live: ripples leave a rock that stands still");
				for (int k = 0; k < 3600; k++) L3.run({}, 1);
				CHECK(L3.energy < 3.9f, "live: and stay bounded for a minute");
				L3.rocks_on = false;
				for (int k = 0; k < 1200; k++) L3.run({}, 1);
				CHECK(L3.energy < 0.03f, "live: calm when nobody is near");
			}
			RiverLive Q;
			Q.follow(0.f, 0.f, still, false, &rs);
			for (int k = 0; k < 120; k++) Q.run({}, 1);
			CHECK(Q.energy == 0.f, "live: a rock in still water does nothing");
		}
		{ // left alone, waves die out, whatever the current does at the banks (they used to feed on it and grow for ever)
			auto field = [](auto f) {
				WaterMap m;
				for (int z = -40; z < 40; z++)
					for (int x = -40; x < 40; x++) {
						auto V = [&](float X, float Z) {
							WaterMap::Vert q{ X, 10.f, Z, 0.f, 0.f, 0.f };
							f(X, Z, q.fx, q.fz, q.c);
							return q;
						};
						const float X = x * 0.5f, Z = z * 0.5f;
						m.add_triangle(V(X, Z), V(X + 0.5f, Z), V(X + 0.5f, Z + 0.5f));
						m.add_triangle(V(X, Z), V(X + 0.5f, Z + 0.5f), V(X, Z + 0.5f));
					}
				return m;
			};
			float worst = 0.f;
			for (float c : { 2.2f, 3.f })
				for (float u : { 1.5f, 2.5f })
					for (int type = 0; type < 4; type++) {
						RiverLive L;
						const WaterMap wild = field([&](float x, float z, float &fx, float &fz, float &cc) {
							const float r = std::hypot(x, z) + 0.01f;
							fx = type == 0 ? u * 0.8f : type == 1 ? -u * z / r : u;
							fz = type == 0 ? u * 0.6f : type == 1 ? u * x / r : 0.f;
							const bool rock = std::fmod(x + 40.f, 4.f) < 1.2f && std::fmod(z + 41.f, 4.f) < 1.2f;
							cc = (type == 0 ? std::fabs(z) < 5.f : type == 1 ? r < 7.f : type == 2 ? std::fabs(z) < 4.f + std::sin(x * 1.3f) : std::fabs(z) < 8.f && !rock) ? c : 0.f;
						});
						L.follow(0.f, 0.f, wild);
						LiveShape b = body(0.f, 10.f, 0.f);
						for (int k = 0; k < 240; k++) {
							b.before = b.now;
							b.now.o[0] = 2.f * std::sin(k * 0.05f);
							L.run({ b }, 1);
						}
						for (int k = 0; k < 900; k++) L.run({}, 1);
						worst = std::max(worst, L.energy);
					}
			printf("  energy 15 s later, at worst %.4f\n", worst);
			CHECK(worst < 0.02f, "live: waves die out beside banks and rocks in any current");
		}
		{ // noisy: many bodies for a long time
			RiverLive L;
			const WaterMap fast = water(2.5f, 5.f);
			L.follow(0.f, 0.f, fast);
			std::vector<LiveShape> bs;
			for (int q = 0; q < 12; q++) bs.push_back(body(-5.f + q, 10.f, -4.f + 0.7f * q));
			for (int k = 0; k < 1200; k++) {
				for (int q = 0; q < 12; q++) {
					bs[q].before = bs[q].now;
					bs[q].now.o[0] = -5.f + q + 2.f * std::sin(k * 0.07f + q);
					bs[q].now.o[1] = 10.f + std::sin(k * 0.11f * (1 + q % 3));
				}
				L.run(bs, 1);
			}
			bool ok = true;
			for (float q : L.h) ok = ok && std::isfinite(q);
			float rough = 0.f, total = 1e-6f;
			for (int j = 2; j < L.N - 2; j++)
				for (int i = 2; i < L.N - 2; i++) {
					const int k = j * L.N + i;
					rough += std::fabs(L.h[k] - 0.5f * (L.h[k - 1] + L.h[k + 1]));
					total += std::fabs(L.h[k]);
				}
			CHECK(ok && rough < 0.35f * total, "live: no blow-up, no cell-to-cell noise");
			const auto t0 = std::chrono::steady_clock::now();
			for (int k = 0; k < 100; k++) L.run({ bs[0] }, 1);
			printf("  a step with waves everywhere: %.2f ms (roughness %.2f)\n", std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count() * 10.0, rough / total);
		}
	}

	{ // finer simulation around a rock, inside a coarse one
		std::vector<PatchRect> r = { { 0, 0, 4, 4 }, { 5, 0, 8, 4 }, { 20, 20, 22, 22 }, { 7, 3, 12, 9 } };
		merge_rects(r);
		CHECK(r.size() == 2 && r[0].x1 == 12 && r[0].z1 == 9, "patch: rectangles that touch become one");
		auto ground = [](float x, float z, bool rock) {
			const float bank = std::fabs(z) > 6.f ? 3.f : 0.f;
			const float q = std::hypot(x - 25.f, z);
			return 5.f - 0.004f * x + bank + (rock && q < 1.4f ? 2.5f : 0.f);
		};
		RiverSim C;
		C.cell = 1.f;
		C.resize(61, 17);
		C.oz = -8.f;
		C.manning = 0.035f;
		for (int z = 0; z < C.nz; z++)
			for (int x = 0; x < C.nx; x++) {
				const int i = C.idx(x, z);
				C.b[i] = ground((float)x, z - 8.f, true);
				C.kind[i] = RiverSim::WATER;
				if (std::abs(z - 8) <= 6) {
					if (x < 2) C.kind[i] = RiverSim::SOURCE;
					if (x > 58) C.kind[i] = RiverSim::OUTLET;
					C.d[i] = std::max(0.f, 5.8f - 0.004f * x - C.b[i]);
				}
				C.outlet_level[i] = 5.f - 0.004f * 60.f + 0.8f;
			}
		C.inflow = 10.f;
		C.finish_setup();
		SweCpu R;
		R.setup(C);
		while (R.time < 90.0) R.step(R.time > 70.0);
		R.finish(C);
		RiverPatch P;
		P.prepare(C, { 15, 1, 42, 15 }, 4);
		for (int z = 0; z < P.S.nz; z++)
			for (int x = 0; x < P.S.nx; x++) P.S.b[P.S.idx(x, z)] = ground(P.S.ox + x * P.S.cell, P.S.oz + z * P.S.cell, true);
		P.from_coarse(C);
		const auto t0 = std::chrono::steady_clock::now();
		const bool ok = P.run(15.f, 12.f, nullptr);
		const double took = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
		auto sp = [&](const RiverSim &S, float x, float z) { const int i = S.idx((int)std::lround((x - S.ox) / S.cell), (int)std::lround((z - S.oz) / S.cell)); return std::hypot(S.u[i], S.v[i]); };
		auto lv = [&](const RiverSim &S, float x, float z) { const int i = S.idx((int)std::lround((x - S.ox) / S.cell), (int)std::lround((z - S.oz) / S.cell)); return S.b[i] + S.d[i]; };
		float diff = 0.f;
		for (float z = -5.f; z <= 5.f; z += 1.f) diff = std::max(diff, std::max(std::fabs(lv(P.S, 17.f, z) - lv(C, 17.f, z)), std::fabs(lv(P.S, 40.f, z) - lv(C, 40.f, z))));
		printf("  patch: %d cells, %.1f s; level off at its border %.3f m; speed before %.2f, behind %.2f, beside %.2f (coarse behind %.2f); level before %+.3f behind %+.3f\n", (int)P.S.cells.size(), took, diff,
				sp(P.S, 20.f, 0.f), sp(P.S, 27.5f, 0.f), sp(P.S, 25.f, 3.f), sp(C, 27.f, 0.f), lv(P.S, 23.f, 0.f) - lv(P.S, 20.f, 0.f), lv(P.S, 27.f, 0.f) - lv(P.S, 20.f, 0.f));
		CHECK(ok && diff < 0.06f, "patch: fits the coarse water at its border");
		CHECK(sp(P.S, 25.f, 3.f) > 1.15f * sp(P.S, 20.f, 0.f) && sp(P.S, 27.5f, 0.f) < 0.6f * sp(P.S, 25.f, 3.f), "patch: faster beside the rock, slow behind it");
		CHECK(lv(P.S, 23.f, 0.f) > lv(P.S, 27.f, 0.f) + 0.02f, "patch: the water stands higher before the rock than behind it");
		int n = 0;
		RiverPatch Q;
		Q.prepare(C, { 15, 1, 42, 15 }, 2);
		Q.S.b.assign(Q.S.b.size(), 5.f);
		Q.from_coarse(C);
		CHECK(!Q.run(15.f, 12.f, [&](float) { return ++n < 3; }) && n == 3, "patch: can be cancelled");
	}

	// N1-N6: natural placement (clumps, sizes, light, slope facing, moisture, edges, slope orientation)
	{
		auto run = [&](Scene &sc_, int li, int c0, int c1) {
			std::vector<Instance> out;
			CellGenerator g(sc_);
			for (int cz = c0; cz < c1; cz++)
				for (int cx = c0; cx < c1; cx++) {
					CellResult r = g.generate(cx, cz);
					out.insert(out.end(), r.per_layer[li].begin(), r.per_layer[li].end());
				}
			return out;
		};
		auto scale_of = [](const Instance &in) { return std::sqrt(in.b[0] * in.b[0] + in.b[1] * in.b[1] + in.b[2] * in.b[2]); };
		// counts in 4 m bins over [32, 224)^2: variance / mean (1 = random, > 1 = clumped)
		auto dispersion = [](const std::vector<Instance> &v) {
			std::vector<int> bins(48 * 48, 0);
			for (const Instance &in : v) {
				const int i = (int)((in.gx - 32.f) / 4.f), j = (int)((in.gz - 32.f) / 4.f);
				if (i >= 0 && j >= 0 && i < 48 && j < 48) bins[j * 48 + i]++;
			}
			double m = 0, q = 0;
			for (int b : bins) m += b;
			m /= bins.size();
			for (int b : bins) q += (b - m) * (b - m);
			return q / bins.size() / std::max(1e-9, m);
		};
		LayerParams base; base.name = "plants"; base.seed = 7; base.density = 0.5f; base.footprint = 0.2f; base.mesh_ids = { 0 };
		Scene s1; s1.terrain = &tv; s1.layers = { base };
		const std::vector<Instance> even = run(s1, 0, 1, 7);
		LayerParams cl = base; cl.clump_amount = 1.f; cl.clump_radius = 3.f; cl.clump_spacing = 12.f; cl.clump_center_scale = 0.6f;
		Scene s2; s2.terrain = &tv; s2.layers = { cl };
		const std::vector<Instance> clumped = run(s2, 0, 1, 7);
		const double de = dispersion(even), dc = dispersion(clumped);
		printf("      clumps: %zu instances evenly, %zu in clumps; dispersion %.2f -> %.2f\n", even.size(), clumped.size(), de, dc);
		CHECK(std::fabs((double)clumped.size() / even.size() - 1.0) < 0.08, "clumps: about as many plants as without clumps");
		CHECK(de < 1.4 && dc > 3.0, "clumps: plants gather in groups (bin counts far more uneven)");
		// bigger in the middle: compare with the clump field
		double in_mid = 0, n_mid = 0, at_edge = 0, n_edge = 0;
		for (const Instance &in : clumped) {
			float d, m;
			clump_at(cl, in.gx, in.gz, d, m);
			if (m > 1.4f) { in_mid += scale_of(in); n_mid++; }
			else if (m < 1.05f) { at_edge += scale_of(in); n_edge++; }
		}
		CHECK(n_mid > 0 && n_edge > 0 && in_mid / n_mid > 1.3 * at_edge / n_edge, "clumps: plants in a clump's middle are bigger");
		LayerParams half = cl; half.clump_amount = 0.5f; half.clump_center_scale = 0.f;
		Scene s3; s3.terrain = &tv; s3.layers = { half };
		const double dh = dispersion(run(s3, 0, 1, 7));
		CHECK(dh > de && dh < dc, "clumps: half the amount is in between");

		// N1 varied clumps: the field still averages 1 with irregular outlines and uneven plant counts
		for (int combo = 0; combo < 4; combo++) {
			LayerParams v = cl; v.clump_falloff = 0.5f;
			v.clump_shape_noise = (combo & 1) ? 1.f : 0.f;
			v.clump_count_random = (combo & 2) ? 1.f : 0.f;
			double sum = 0;
			int n = 0;
			for (float z = 0.25f; z < 1200.f; z += 0.5f)
				for (float x = 0.25f; x < 1200.f; x += 0.5f) {
					float d, m;
					clump_at(v, x, z, d, m);
					sum += d;
					n++;
				}
			printf("      clump field mean (shape noise %.0f, count random %.0f): %.3f\n", v.clump_shape_noise, v.clump_count_random, sum / n);
			CHECK(std::fabs(sum / n - 1.0) < 0.03, "clumps: varied clumps keep the average density");
		}
		{
			LayerParams v = cl; v.clump_size_random = 0.f; v.clump_shape_noise = 1.f;
			const uint64_t h = hash_i(v.seed ^ 0xC1A3B5D7ull, 10, 10);
			const float cx = (10.f + u01(h, 0)) * v.clump_spacing, cz = (10.f + u01(h, 1)) * v.clump_spacing;
			float lo = 1e9f, hi = 0.f; // how far the clump reaches in 72 directions
			for (int k = 0; k < 72; k++) {
				const float a = k * 6.2831853f / 72.f;
				float reach = 0.f;
				for (float r = 0.05f; r < 2.f * v.clump_radius; r += 0.05f) {
					float d, m;
					LayerParams one = v; one.clump_amount = 1.f;
					clump_at(one, cx + r * std::cos(a), cz + r * std::sin(a), d, m);
					if (m > 1.f) reach = r; // inside this clump (or a neighbour; spacing 12 m keeps them apart here)
				}
				lo = std::min(lo, reach);
				hi = std::max(hi, reach);
			}
			printf("      clump outline with shape noise 1: reaches %.2f to %.2f m (radius 3)\n", lo, hi);
			CHECK(hi > 1.5f * lo && hi > 3.5f && lo < 2.5f, "clumps: shape noise gives irregular outlines");
		}
		{
			LayerParams a0 = cl; a0.clump_center_scale = 0.f;
			LayerParams a1 = a0; a1.clump_count_random = 1.f;
			Scene sa; sa.terrain = &tv; sa.layers = { a0 };
			Scene sb; sb.terrain = &tv; sb.layers = { a1 };
			const auto va = run(sa, 0, 1, 7), vb = run(sb, 0, 1, 7);
			const double da = dispersion(va), db = dispersion(vb);
			printf("      clump count random: %zu -> %zu plants, dispersion %.1f -> %.1f\n", va.size(), vb.size(), da, db);
			CHECK(std::fabs((double)vb.size() / va.size() - 1.0) < 0.08 && db > 1.3 * da, "clumps: count random makes some clumps sparse and some packed");
		}

		// N2 sizes
		LayerParams sk = base; sk.scale_min = 0.5f; sk.scale_max = 2.f; sk.scale_skew = 1.f;
		LayerParams un = sk; un.scale_skew = 0.f;
		Scene s4; s4.terrain = &tv; s4.layers = { un };
		Scene s5; s5.terrain = &tv; s5.layers = { sk };
		double mu = 0, ms = 0;
		const auto vu = run(s4, 0, 2, 4), vs_ = run(s5, 0, 2, 4);
		for (auto &in : vu) mu += scale_of(in);
		for (auto &in : vs_) ms += scale_of(in);
		mu /= vu.size();
		ms /= vs_.size();
		printf("      scale_skew: mean scale %.2f -> %.2f\n", mu, ms);
		CHECK(vu.size() == vs_.size() && ms < mu - 0.3, "scale_skew: many small, few large (same positions)");
		LayerParams sp = base; sp.density = 0.3f; sp.min_spacing = 3.f; sp.scale_min = 0.3f; sp.scale_max = 1.5f; sp.spacing_by_size = 1.f; sp.footprint = 0.01f;
		LayerParams sp0 = sp; sp0.spacing_by_size = 0.f;
		Scene s6; s6.terrain = &tv; s6.layers = { sp };
		Scene s7; s7.terrain = &tv; s7.layers = { sp0 };
		const auto v6 = run(s6, 0, 2, 5), v7 = run(s7, 0, 2, 5);
		int bad = 0, close_small = 0;
		for (size_t i = 0; i < v6.size(); i++)
			for (size_t j = i + 1; j < v6.size(); j++) {
				const float d = std::hypot(v6[i].gx - v6[j].gx, v6[i].gz - v6[j].gz);
				const float lim = 3.f * std::max(scale_of(v6[i]), scale_of(v6[j])) / 1.5f;
				if (d < lim - 1e-3f) bad++;
				if (d < 1.5f) close_small++;
			}
		printf("      spacing_by_size: %zu -> %zu instances, %d pairs closer than 1.5 m, %d too close\n", v7.size(), v6.size(), close_small, bad);
		CHECK(bad == 0 && close_small > 0 && v6.size() > v7.size(), "spacing_by_size: small ones stand closer, never closer than the larger one's spacing");

		// N3 light: trees with canopies; sun plants thin out under them, shade plants only grow there
		LayerParams tr; tr.name = "trees"; tr.seed = 3; tr.density = 0.01f; tr.min_spacing = 8.f; tr.footprint = 0.5f; tr.mesh_ids = { 1 }; tr.canopy = 4.f;
		LayerParams sun = base; sun.name = "sun"; sun.density = 1.f; sun.light = 1;
		LayerParams shade = base; shade.name = "shade"; shade.seed = 8; shade.density = 1.f; shade.light = 2;
		Scene s8; s8.terrain = &tv; s8.layers = { tr, sun, shade };
		std::vector<Instance> trees_, suns, shades;
		{
			CellGenerator g(s8);
			for (int cz = 2; cz < 5; cz++)
				for (int cx = 2; cx < 5; cx++) {
					CellResult r = g.generate(cx, cz);
					trees_.insert(trees_.end(), r.per_layer[0].begin(), r.per_layer[0].end());
					suns.insert(suns.end(), r.per_layer[1].begin(), r.per_layer[1].end());
					shades.insert(shades.end(), r.per_layer[2].begin(), r.per_layer[2].end());
				}
		}
		// p_frac 0.6: the crown's fully shaded core, 1: the whole crown. Only the middle of the area counts: trees of the
		// cells around it are not in trees_.
		auto under = [&](const Instance &in, float p_frac) {
			for (const Instance &t : trees_)
				if (std::hypot(t.gx - in.gx, t.gz - in.gz) < p_frac * 4.f * (t.r / 0.5f)) return true;
			return false;
		};
		auto middle = [](const Instance &in) { return in.gx > 76.f && in.gx < 148.f && in.gz > 76.f && in.gz < 148.f; };
		int sun_core = 0, sun_n = 0, shade_out = 0, shade_n = 0;
		for (auto &in : suns) if (middle(in)) { sun_n++; sun_core += under(in, 0.6f); }
		for (auto &in : shades) if (middle(in)) { shade_n++; shade_out += !under(in, 1.f); }
		printf("      light: %zu trees; sun plants %d (%d in a crown's shaded core), shade plants %d (%d outside every crown)\n", trees_.size(), sun_n, sun_core, shade_n, shade_out);
		CHECK(trees_.size() > 10 && sun_n > 1000 && sun_core == 0, "light: sun plants keep out of the crowns' shade");
		CHECK(shade_n > 50 && shade_out == 0, "light: shade plants only under the crowns");

		// N3 slope facing: the sun in the south (+Z): normals with nz > 0 face it
		LayerParams fs = base; fs.density = 1.f; fs.aspect = 1;
		LayerParams fa = fs; fa.aspect = 2;
		Scene s9; s9.terrain = &tv; s9.layers = { fs };
		Scene s10; s10.terrain = &tv; s10.layers = { fa };
		auto mean_nz = [&](Scene &sc_) {
			double sum = 0;
			const auto v = run(sc_, 0, 1, 7);
			TerrainView::Cursor cur;
			for (auto &in : v) {
				TerrainSample t;
				sample_terrain(tv, in.gx, in.gz, t, cur);
				sum += t.nz;
			}
			return sum / std::max<size_t>(1, v.size());
		};
		const double nz_toward = mean_nz(s9), nz_away = mean_nz(s10);
		printf("      slope facing: mean normal z %.3f (toward the sun) / %.3f (away)\n", nz_toward, nz_away);
		CHECK(nz_toward > 0.03 && nz_away < -0.03, "slope facing: toward the sun on south slopes, away on north slopes");

		// N4 moisture: wet plants in hollows and near a river, dry ones on the crests
		LayerParams wet = base; wet.density = 1.f; wet.moisture = 1; wet.moisture_range = 20.f;
		LayerParams dry = wet; dry.moisture = 2;
		Scene s11; s11.terrain = &tv; s11.layers = { wet };
		Scene s12; s12.terrain = &tv; s12.layers = { dry };
		auto mean_h = [&](const std::vector<Instance> &v) { double h = 0; for (auto &in : v) h += in.gy; return h / std::max<size_t>(1, v.size()); };
		const auto vw = run(s11, 0, 1, 7), vd = run(s12, 0, 1, 7);
		printf("      moisture: wet %zu at mean height %.2f m, dry %zu at %.2f m\n", vw.size(), mean_h(vw), vd.size(), mean_h(vd));
		CHECK(mean_h(vw) < -2.0 && mean_h(vd) > 1.0, "moisture: wet plants in the hollows, dry ones on the crests");
		auto rf = std::make_shared<PathField>();
		PathDef river; river.river = true;
		for (int k = 0; k <= 40; k++) { PathSample ps{}; ps.x = 40.f + k * 4.f; ps.z = 120.f; ps.hw = 3.f; ps.sh = 0.f; ps.wl = NAN; river.s.push_back(ps); }
		rf->paths.push_back(river);
		rf->build();
		Scene s13; s13.terrain = &tv; s13.paths = rf; LayerParams wr = wet; wr.path_rule = 1; s13.layers = { wr };
		int near_r = 0, far_r = 0;
		for (auto &in : run(s13, 0, 1, 7))
			if (in.gx > 50.f && in.gx < 190.f) {
				const float dz = std::fabs(in.gz - 120.f);
				if (dz < 10.f) near_r++;
				else if (dz < 30.f) far_r++;
			}
		// per metre of width: the near band is 20 m wide (both banks), the far one 40 m
		printf("      moisture: river: %.0f wet plants per m of width within 10 m of the channel, %.0f at 10-30 m\n", near_r / 20.0, far_r / 40.0);
		CHECK(near_r / 20.0 > 1.5 * far_r / 40.0, "moisture: wet plants crowd along a river");

		// N5 edges and lean
		std::vector<std::pair<float, float>> sq = { { 40, 40 }, { 200, 40 }, { 200, 200 }, { 40, 200 } };
		LayerParams ne = base; ne.density = 1.f; ne.edge = 1; ne.edge_band = 10.f;
		LayerParams ae = ne; ae.edge = 2;
		LayerParams ln = base; ln.density = 0.2f; ln.edge_lean = 0.3f; ln.edge_band = 10.f;
		auto edge_d = [](const Instance &in) { return std::min({ in.gx - 40.f, 200.f - in.gx, in.gz - 40.f, 200.f - in.gz }); };
		Scene s14; s14.terrain = &tv; s14.region = build_mask(sq, 0.f, 0.5f, true); s14.layers = { ne };
		Scene s15 = s14; s15.layers = { ae };
		Scene s16 = s14; s16.layers = { ln };
		int ne_in = 0, ae_in = 0;
		const auto v14 = run(s14, 0, 1, 7), v15 = run(s15, 0, 1, 7);
		for (auto &in : v14) ne_in += edge_d(in) < 10.f;
		for (auto &in : v15) ae_in += edge_d(in) < 10.f;
		printf("      edges: near the edge %d of %zu within 10 m; away from it %d of %zu\n", ne_in, v14.size(), ae_in, v15.size());
		// without a preference 23 % of the square lies within 10 m of its outline
		CHECK(ne_in == (int)v14.size() && ae_in < 0.15 * v15.size(), "edges: a belt along the outline, or keeping away from it");
		int leaning = 0, wrong = 0, upright = 0;
		for (auto &in : run(s16, 0, 1, 7)) {
			const float ul = std::sqrt(in.b[3] * in.b[3] + in.b[4] * in.b[4] + in.b[5] * in.b[5]);
			const float ux = in.b[3] / ul, uz = in.b[5] / ul;
			const float d = edge_d(in);
			const float ox = in.gx - 40.f == d ? -1.f : 200.f - in.gx == d ? 1.f : 0.f, oz = in.gz - 40.f == d ? -1.f : 200.f - in.gz == d ? 1.f : 0.f;
			if (d < 2.f) { if (ux * ox + uz * oz > 0.15f) leaning++; else wrong++; }
			if (d > 12.f && std::hypot(ux, uz) < 1e-4f) upright++;
		}
		printf("      edge lean: %d lean outward at the outline (%d not), %d upright inside\n", leaning, wrong, upright);
		CHECK(leaning > 10 && wrong == 0 && upright > 100, "edge lean: outward at the outline, upright deeper inside");

		// N6 slope orientation: local +Z down the slope, or along it
		LayerParams so = base; so.yaw_random = 0.f; so.slope_orient = 1;
		LayerParams sa = so; sa.slope_orient = 2;
		Scene s17; s17.terrain = &tv; s17.layers = { so };
		Scene s18; s18.terrain = &tv; s18.layers = { sa };
		int down_ok = 0, down_n = 0, across_ok = 0, across_n = 0;
		TerrainView::Cursor cur;
		for (int pass = 0; pass < 2; pass++)
			for (auto &in : run(pass ? s18 : s17, 0, 2, 4)) {
				TerrainSample t;
				sample_terrain(tv, in.gx, in.gz, t, cur);
				const float hl = std::hypot(t.nx, t.nz);
				if (hl < 0.05f) continue;
				const float zl = std::hypot(in.b[6], in.b[8]);
				const float dot = (in.b[6] * t.nx + in.b[8] * t.nz) / (zl * hl);
				if (pass == 0) { down_n++; down_ok += dot > 0.99f; }
				else { across_n++; across_ok += std::fabs(dot) < 0.02f; }
			}
		printf("      slope orientation: %d of %d point downhill, %d of %d lie across\n", down_ok, down_n, across_ok, across_n);
		CHECK(down_n > 100 && down_ok == down_n && across_ok == across_n, "slope orientation: downhill / across the slope");

		// cells agree at their borders with every feature on: one cell alone = the same cell in a batch
		LayerParams all = cl; all.light = 1; all.moisture = 1; all.aspect = 1; all.edge = 1; all.min_spacing = 0.8f; all.spacing_by_size = 0.5f; all.scale_skew = 0.5f;
		Scene s19; s19.terrain = &tv; s19.region = build_mask(sq, 4.f, 0.5f, true); s19.paths = rf; s19.layers = { tr, all };
		CellGenerator ga(s19), gb(s19);
		for (int k = 0; k < 9; k++) gb.generate(k % 3, k / 3);
		const CellResult ra = ga.generate(1, 1), rb = gb.generate(1, 1); // the area's corner: on its edge
		bool same = ra.per_layer[1].size() == rb.per_layer[1].size() && !ra.per_layer[1].empty();
		printf("      order check: %zu alone, %zu among neighbours\n", ra.per_layer[1].size(), rb.per_layer[1].size());
		for (size_t i = 0; i < std::min(ra.per_layer[1].size(), rb.per_layer[1].size()); i++)
			if (std::memcmp(&ra.per_layer[1][i], &rb.per_layer[1][i], sizeof(Instance))) { printf("      first difference at %zu: (%.3f %.3f) vs (%.3f %.3f) scale %.4f vs %.4f\n", i, ra.per_layer[1][i].gx, ra.per_layer[1][i].gz, rb.per_layer[1][i].gx, rb.per_layer[1][i].gz, ra.per_layer[1][i].b[0], rb.per_layer[1][i].b[0]); break; }
		for (size_t i = 0; same && i < ra.per_layer[1].size(); i++) same = std::memcmp(&ra.per_layer[1][i], &rb.per_layer[1][i], sizeof(Instance)) == 0;
		CHECK(same, "natural placement: a cell comes out the same alone or among its neighbours");
	}

	// L1 auto LOD: impostor view mapping, view cameras, switch distances, LOD level choice
	{
		uint64_t h = 99;
		float worst_full = 0.f, worst_hemi = 0.f;
		for (int k = 0; k < 20000; k++) {
			h = splitmix64(h);
			V3 d = normalized(v3(u01(h, 0) * 2.f - 1.f, u01(h, 1) * 2.f - 1.f, u01(h, 2) * 2.f - 1.f));
			float u, v;
			oct_encode(d, false, u, v);
			const V3 b = oct_decode(u, v, false);
			worst_full = std::max(worst_full, std::acos(std::min(1.f, dot(d, b))));
			V3 dh = d;
			dh.y = std::fabs(dh.y);
			oct_encode(dh, true, u, v);
			worst_hemi = std::max(worst_hemi, std::acos(std::min(1.f, dot(dh, oct_decode(u, v, true)))));
			if (std::fabs(u) > 1.0001f || std::fabs(v) > 1.0001f) worst_hemi = 9.f;
		}
		printf("      octahedral round trip: worst %.5f deg (sphere), %.5f deg (hemisphere)\n", worst_full * 57.29578f, worst_hemi * 57.29578f);
		CHECK(worst_full < 0.01f && worst_hemi < 0.01f, "auto LOD: octahedral mapping round-trips (sphere and hemisphere)");
		bool up = true, ortho = true;
		float min_y = 1.f, max_gap = 0.f;
		const int N = 12;
		for (int j = 0; j < N; j++)
			for (int i = 0; i < N; i++) {
				const V3 d = view_direction(i, j, N, true);
				min_y = std::min(min_y, d.y);
				up = up && d.y >= -1e-6f;
				V3 x, y;
				frame_basis(d, x, y);
				const V3 z = cross(x, y);
				ortho = ortho && std::fabs(dot(x, y)) < 1e-4f && std::fabs(dot(x, d)) < 1e-4f && dot(z, d) > 0.9999f;
				if (i + 1 < N) max_gap = std::max(max_gap, std::acos(std::min(1.f, dot(d, view_direction(i + 1, j, N, true)))));
			}
		printf("      12 x 12 hemisphere views: lowest y %.3f, largest step between neighbours %.1f deg\n", min_y, max_gap * 57.29578f);
		CHECK(up && ortho && max_gap < 0.45f, "auto LOD: hemisphere views look from above and the side, cameras are right-handed");
		const float d = lod_switch_distance(0.01f, 1.f);
		printf("      1 cm of error shows as 1 px at %.2f m (1080 px, 75 deg)\n", d);
		CHECK(std::fabs(d - 7.037f) < 0.01f && std::fabs(lod_switch_distance(0.01f, 2.f) - d / 2.f) < 1e-4f, "auto LOD: switch distance from screen error");
		// two surfaces: a leafy one that halves down to 1/32, a trunk that stops at 1/4
		const std::vector<int> full = { 10000, 2000 };
		std::vector<std::vector<LodStep>> steps(2);
		for (int k = 1; k <= 5; k++) steps[0].push_back({ 0.01f * (1 << k), 10000 >> k });
		steps[1] = { { 0.02f, 1000 }, { 0.05f, 500 } };
		const std::vector<LodLevel> lv = pick_lod_levels(full, steps, 6);
		printf("      levels:");
		for (const LodLevel &l : lv) printf(" %d idx (err %.2f)", l.indices, l.error);
		printf("\n");
		CHECK(lv.size() >= 3 && lv[0].indices == 5000 + 1000 && lv[1].indices == 2500 + 1000 && lv[2].indices == 1250 + 500 && lv[1].error > lv[0].error,
				"auto LOD: each level is the fewest triangles within its error (L3: by error bound; each saves at least a fifth)");
		CHECK(pick_lod_levels({ 300 }, { {} }, 4).empty(), "auto LOD: no levels when nothing can be simplified");
		{ // L3 a tree: leaves (most triangles, a small error per step) and a trunk whose first step loses branches
			const std::vector<LodLevel> t = pick_lod_levels({ 16000, 2000 }, { { { 0.1f, 8000 }, { 0.25f, 4000 }, { 0.5f, 2000 } }, { { 1.5f, 1000 }, { 2.5f, 500 } } }, 3);
			printf("      tree:");
			for (const LodLevel &l : t) printf(" %d idx (err %.2f, trunk step %d)", l.indices, l.error, l.pick[1]);
			printf("\n");
			CHECK(t.size() >= 3 && t[0].pick[1] < 0 && t[0].indices == 10000 && t[0].error < 0.2f && t[1].pick[1] < 0 && t[1].indices == 6000 && t[2].pick[1] < 0 && t[2].indices == 4000,
					"auto LOD: the leaves are reduced first, the trunk stays whole while the leaves alone save enough");
			// a pine: bark (half the triangles, a medium error) and needles: the first level thins the needles only
			const std::vector<LodLevel> pn = pick_lod_levels({ 6873 * 3, 6096 * 3 }, { { { 0.2f, 3385 * 3 }, { 0.4f, 1594 * 3 } }, { { 0.04f, 3056 * 3 }, { 0.09f, 1530 * 3 }, { 0.17f, 770 * 3 } } }, 3);
			CHECK(!pn.empty() && pn[0].pick[0] < 0 && pn[0].pick[1] == 0 && pn[0].error < 0.05f, "auto LOD: a level of fewer needles alone comes first, even when it saves less than half");
		}
	}

	{
		// I1 depth-corrected impostor blending: a surface point seen from a direction between baked views must land
		// on the texel that shows it in each neighbouring view once the view's depth is applied; without depth it lands
		// off by up to depth x angle (the ghosting of plain blending)
		const int N = 8;
		const float R = 10.f;
		const V3 c = v3(0.f, 9.f, 0.f);
		float worst_flat = 0.f, worst_depth = 0.f;
		uint64_t h = 77;
		for (int n = 0; n < 2000; n++) {
			h = splitmix64(h);
			const V3 s = v3(c.x + (u01(h, 0) * 2.f - 1.f) * 0.7f * R, c.y + (u01(h, 1) * 2.f - 1.f) * 0.7f * R, c.z + (u01(h, 2) * 2.f - 1.f) * 0.7f * R);
			const int i = 1 + (int)(u01(h, 3) * (N - 2)), j = 1 + (int)(u01(h, 4) * (N - 2));
			const V3 d = view_direction(i, j, N, true);
			// the camera direction: up to half a view step away from the baked one
			const V3 v = normalized(v3(d.x + (u01(h, 5) - 0.5f) * 0.2f, d.y + (u01(h, 6) - 0.5f) * 0.2f, d.z + (u01(h, 7) - 0.5f) * 0.2f));
			V3 x, y;
			frame_basis(d, x, y);
			const V3 rs = v3(s.x - c.x, s.y - c.y, s.z - c.z);
			const float true_u = dot(rs, x) / (2.f * R) + 0.5f, true_v = -dot(rs, y) / (2.f * R) + 0.5f; // where the view shows s
			// the card point on the line of sight through s, then (as the shader) slid onto the view's plane
			const float t = dot(rs, d) / dot(v, d);
			const V3 hp = v3(rs.x - v.x * t, rs.y - v.y * t, rs.z - v.z * t);
			const float flat_u = dot(hp, x) / (2.f * R) + 0.5f, flat_v = -dot(hp, y) / (2.f * R) + 0.5f;
			float du, dv;
			parallax_step(v, d, du, dv);
			const float z = dot(rs, d) / R;
			worst_flat = std::max(worst_flat, std::hypot(flat_u - true_u, flat_v - true_v));
			worst_depth = std::max(worst_depth, std::hypot(flat_u + z * du - true_u, flat_v + z * dv - true_v));
		}
		printf("      impostor view offset at 256 px: %.1f px without depth, %.4f px with depth\n", worst_flat * 256.f, worst_depth * 256.f);
		CHECK(worst_flat * 256.f > 3.f && worst_depth * 256.f < 0.01f, "impostor: depth moves each view's sample onto the surface it shows (no ghosting)");

		// fog value back to distance
		float worst = 0.f;
		for (int k = 0; k <= 100; k++) {
			const float t = k / 100.f, s = t * t * (3.f - 2.f * t);
			worst = std::max(worst, std::fabs(fog_to_distance(s, 5.f, 35.f) - (5.f + 30.f * t)));
		}
		CHECK(worst < 1e-3f, "impostor: depth fog value turns back into the distance");

		// supersampling: a texel half covered by a red surface: alpha 0.5, colour red (not darkened by the background)
		std::vector<float> hi = { 1, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 1, 0, 0, 0, 0 }, lo(4);
		downsample_view(hi.data(), 1, 2, lo.data());
		CHECK(std::fabs(lo[3] - 0.5f) < 1e-6f && std::fabs(lo[0] - 1.f) < 1e-6f && lo[1] == 0.f, "impostor: 2x bake gives soft coverage, colour of the covered part");

		// empty texels take the nearest covered value
		std::vector<float> val = { 0.9f, 0, 0, 0, 0, 0, 0, 0, 0.1f };
		std::vector<uint8_t> cov = { 1, 0, 0, 0, 0, 0, 0, 0, 1 };
		fill_from_nearest(val, cov, 3, 3);
		CHECK(val[1] == 0.9f && val[3] == 0.9f && val[5] == 0.1f && val[7] == 0.1f, "impostor: depth spreads from the nearest covered texel");

		// mipmaps: a view of scattered single-texel leaves (25% at full alpha) box-filtered to half size has no texel
		// above the cut; with the coverage kept it shows about the same share
		const int W = 64, V = 2;
		std::vector<uint8_t> l0((size_t)W * W * 4, 0), l1((size_t)(W / 2) * (W / 2) * 4, 0);
		for (int y = 0; y < W; y++)
			for (int x = 0; x < W; x++)
				if (x % 2 == 0 && y % 2 == 0) l0[((size_t)y * W + x) * 4 + 3] = 255;
		for (int y = 0; y < W / 2; y++)
			for (int x = 0; x < W / 2; x++) {
				int a = 0;
				for (int k = 0; k < 4; k++) a += l0[((size_t)(2 * y + k / 2) * W + 2 * x + k % 2) * 4 + 3];
				l1[((size_t)y * (W / 2) + x) * 4 + 3] = (uint8_t)(a / 4 + ((x + y) % 3 == 0 ? 8 : 0)); // a little variation
			}
		const float before = coverage(l1.data(), W / 2, 0, 0, W / 2, W / 2, 1.f, 0.5f);
		keep_alpha_coverage({ l0.data(), l1.data() }, { W, W / 2 }, V, 0.5f);
		const float after = coverage(l1.data(), W / 2, 0, 0, W / 2, W / 2, 1.f, 0.5f);
		printf("      alpha mip coverage: full size 25%%, half size %.0f%% -> %.0f%%\n", before * 100.f, after * 100.f);
		CHECK(before < 0.05f && std::fabs(after - 0.25f) < 0.1f, "impostor: smaller mipmaps keep the leaves' coverage");
	}

	{
		// Phase 4 A3: ground paint shaped like the crown (the whole mesh from above), overlapping crowns adding up
		std::vector<float> tris;
		auto box = [&](float x0, float y0, float z0, float x1, float y1, float z1) {
			const float v[8][3] = { { x0, y0, z0 }, { x1, y0, z0 }, { x1, y0, z1 }, { x0, y0, z1 }, { x0, y1, z0 }, { x1, y1, z0 }, { x1, y1, z1 }, { x0, y1, z1 } };
			const int f[12][3] = { { 0, 1, 2 }, { 0, 2, 3 }, { 4, 6, 5 }, { 4, 7, 6 }, { 0, 4, 5 }, { 0, 5, 1 }, { 1, 5, 6 }, { 1, 6, 2 }, { 2, 6, 7 }, { 2, 7, 3 }, { 3, 7, 4 }, { 3, 4, 0 } };
			for (auto &tri : f)
				for (int k : tri)
					for (int c = 0; c < 3; c++) tris.push_back(v[k][c]);
		};
		box(-0.3f, 0.f, -0.3f, 0.3f, 3.f, 0.3f); // trunk
		box(-3.f, 3.f, -3.f, 3.f, 8.f, 3.f); // crown, 6 x 6 m
		auto tree = [](float x, float z, float s) {
			Instance o{};
			o.ox = o.gx = x;
			o.oz = o.gz = z;
			o.b[0] = o.b[4] = o.b[8] = s;
			o.r = 0.3f * s;
			return o;
		};
		LayerParams L;
		L.footprint = 0.3f;
		L.paint.enabled = true;
		L.paint.count = 1;
		L.paint.ids[0] = 5;
		L.paint.offset = 0.f;
		L.paint.falloff = 0.f;
		L.paint.noise_amount = 0.f;
		L.footprints.push_back(build_footprint(tris, 0.3f));
		L.outline_extent = L.footprints[0]->extent;
		L.crowns.push_back(build_footprint(tris, 1.0e6f));
		L.crown_extent = L.crowns[0]->extent;
		auto w_at = [&](const std::vector<Instance> &os, float x, float z) {
			PaintAcc a;
			for (const Instance &o : os) paint_add(L, o, x, z, a);
			return a.w;
		};
		const std::vector<Instance> one{ tree(0, 0, 1) }, big{ tree(0, 0, 2) }, two{ tree(-2.5f, 0, 1), tree(2.5f, 0, 1) };
		L.paint.shape = 1;
		const bool trunk = w_at(one, 2.f, 0.f) == 0.f && w_at(one, 0.1f, 0.f) == 1.f;
		L.paint.shape = 2;
		CHECK(trunk && w_at(one, 2.f, 0.f) == 1.f && w_at(one, 2.7f, 2.7f) == 1.f && w_at(one, 3.5f, 0.f) == 0.f && L.paint_reach() >= 3.f,
				"ground paint Crown: under the whole crown (object outline: only at the trunk)");
		CHECK(w_at(big, 5.f, 0.f) == 1.f && w_at(big, 6.5f, 0.f) == 0.f, "ground paint Crown: scales with the instance");
		L.paint.offset = -1.5f;
		L.paint.falloff = 2.f;
		L.paint.strength = 0.8f;
		const float strongest = w_at(two, 0.f, 0.f);
		L.paint.add_up = true;
		const float added = w_at(two, 0.f, 0.f);
		printf("      between two overlapping crowns: strongest %.2f, add up %.2f (strength 0.8)\n", strongest, added);
		CHECK(added > strongest && added <= 0.8f + 1e-6f, "ground paint Add up: overlapping crowns fuller, never above strength");
	}

	// Bend asymmetry: a river leans in its bends (deep outer bank, point bar inside), not on straights
	{
		const float R = 20.f, W = 8.f; // radius 2.5 widths: a tight meander, full lean
		auto arc = [&](float strength, bool flip) {
			PathDef P;
			std::vector<float> xs, zs, ws;
			for (int i = 0; i <= 120; i++) { // half a circle, about 1 m apart, flip: the other way round
				const float a = 3.14159265f * (float)i / 120.f * (flip ? -1.f : 1.f);
				xs.push_back(R * std::cos(a)); zs.push_back(R * std::sin(a)); ws.push_back(W);
			}
			const std::vector<float> lean = bend_lean(xs, zs, ws, strength);
			for (size_t i = 0; i < xs.size(); i++) {
				PathSample q; q.x = xs[i]; q.z = zs[i]; q.y = 0.f; q.hw = 0.5f * W; q.sh = 2.f; q.bend = lean[i];
				P.s.push_back(q);
			}
			P.river = true; P.depth = 2.f; P.bank = flat_bed_profile(); P.edge_noise = 0.f; P.clearance = 0.f; P.center_falloff = 0.f;
			PathField f; f.paths.push_back(P); f.build();
			return f;
		};
		std::vector<PathHit> tmp;
		auto at = [&](const PathField &f, float r, float flipz) { return f.carve(0.f, flipz * r, 0.f, tmp); }; // the apex: (0, +-r)
		bool ok = true;
		for (int flip = 0; flip < 2; flip++) {
			const float fz = flip ? -1.f : 1.f;
			const PathField on = arc(1.f, flip), off = arc(0.f, flip);
			const float outer = at(on, R + 0.6f * 0.5f * W, fz), inner = at(on, R - 0.6f * 0.5f * W, fz), mid = at(on, R, fz);
			const float o0 = at(off, R + 0.6f * 0.5f * W, fz), i0 = at(off, R - 0.6f * 0.5f * W, fz), m0 = at(off, R, fz);
			printf("      bend (%s): outer %.2f inner %.2f centre %.2f | off: %.2f %.2f %.2f, lean at the apex %.2f\n", flip ? "clockwise" : "anticlockwise",
					outer, inner, mid, o0, i0, m0, on.paths[0].s[60].bend);
			ok = ok && outer < o0 - 0.8f && inner > i0 + 0.5f && std::fabs(mid - m0) < 0.05f && std::fabs(o0 - i0) < 1e-3f && std::fabs(on.paths[0].s[60].bend) > 0.95f;
		}
		CHECK(ok, "bend: the outer bank deeper, the inner a point bar, the centre unchanged; off = symmetric");
		std::vector<float> xs, zs, ws;
		for (int i = 0; i < 50; i++) { xs.push_back((float)i); zs.push_back(0.f); ws.push_back(W); }
		const std::vector<float> st = bend_lean(xs, zs, ws, 1.f);
		const std::vector<float> wide = bend_lean(std::vector<float>{ 0.f }, std::vector<float>{ 0.f }, std::vector<float>{ W }, 1.f);
		CHECK(*std::max_element(st.begin(), st.end()) == 0.f && *std::min_element(st.begin(), st.end()) == 0.f && wide.size() == 1 && wide[0] == 0.f,
				"bend: a straight reach doesn't lean");
	}

	{
		// 0.10.0: laid-back channel walls. A narrow river with the default flat bed (full depth over 70 % of the half width)
		// climbed its whole depth in the last 30 %: 1.5 m within half a metre, a vertical face on a 1 m heightmap that
		// Terrain3D draws with its texture stretched. With bank_slope (40 degrees) the wall is never steeper than that; the
		// bed keeps its width and depth; a wide river whose wall is already gentle is carved exactly as before.
		auto make = [](float p_hw, float p_slope_deg) {
			PathField f;
			PathDef d;
			for (int i = 0; i <= 40; i++) {
				PathSample s;
				s.x = 0.f;
				s.z = (float)i;
				s.y = 10.f;
				s.hw = p_hw;
				s.sh = 13.5f;
				d.s.push_back(s);
			}
			d.river = true;
			d.depth = 1.5f;
			d.bank = flat_bed_profile();
			d.bank_slope = p_slope_deg > 0.f ? std::tan(p_slope_deg * 0.017453293f) : 0.f;
			f.paths.push_back(d);
			f.build();
			return f;
		};
		std::vector<PathHit> tmp;
		auto profile = [&](const PathField &f, float &r_steep, float &r_centre, float &r_bed_edge, float p_hw) {
			r_steep = 0.f;
			float prev = NAN;
			for (float x = 0.f; x <= 12.f; x += 0.05f) {
				const float h = 10.f + f.carve(x, 20.f, 10.f, tmp);
				if (!std::isnan(prev)) r_steep = std::max(r_steep, std::fabs(h - prev) / 0.05f);
				prev = h;
			}
			r_centre = 10.f + f.carve(0.f, 20.f, 10.f, tmp);
			r_bed_edge = 10.f + f.carve(0.69f * p_hw, 20.f, 10.f, tmp); // the flat bed's outer end
		};
		float s_old, c_old, b_old, s_new, c_new, b_new;
		const PathField narrow_old = make(1.7f, 0.f), narrow_new = make(1.7f, 40.f);
		profile(narrow_old, s_old, c_old, b_old, 1.7f);
		profile(narrow_new, s_new, c_new, b_new, 1.7f);
		printf("      narrow river (3.4 m, 1.5 m deep): steepest wall %.0f -> %.0f degrees, edge moved out %.2f m\n", std::atan(s_old) * 57.3f,
				std::atan(s_new) * 57.3f, narrow_new.paths[0].wall_reach);
		CHECK(std::atan(s_old) * 57.3f > 75.f && std::atan(s_new) * 57.3f < 41.f, "laid-back wall: a narrow river's wall is no steeper than bank_angle");
		CHECK(std::fabs(c_new - c_old) < 1e-5f && std::fabs(b_new - b_old) < 1e-4f && std::fabs(c_new - 8.5f) < 1e-4f,
				"laid-back wall: the bed keeps its depth and its flat width");
		const PathField wide = make(10.f, 40.f), wide_off = make(10.f, 0.f);
		CHECK(wide.paths[0].wall_reach == 0.f, "laid-back wall: a wide river's gentle wall is left alone");
		float worst_sh = 0.f; // inside the channel (the shoulder differs anyway: bank_slope also lays it back)
		for (float x = 0.f; x <= 10.f; x += 0.1f) worst_sh = std::max(worst_sh, std::fabs(wide.carve(x, 20.f, 10.f, tmp) - wide_off.carve(x, 20.f, 10.f, tmp)));
		printf("      wide river (20 m): wall reach %.2f m, largest change inside the channel %.6f m\n", wide.paths[0].wall_reach, worst_sh);
		CHECK(worst_sh == 0.f, "laid-back wall: inside a wide river's channel nothing changes");
	}

	{
		// 0.9.1: a control word with base == overlay at blend 255 draws no texture in Terrain3D (the base only below full
		// blend, the overlay only when it differs) and renders black. A path whose shoulder and bed share a texture wrote
		// exactly that wherever its paint covered the ground fully (black 1 m squares along a river). Every pixel the path
		// paints must draw a texture: over ground of another texture and over ground of the path's own texture.
		auto draws = [](uint32_t c) { return ctl::blend(c) < 255 || (int)(c >> 27) != ctl::overlay(c); };
		CHECK(draws(ctl::compose(0u << 27, 0, 1.f)) && ctl::blend(ctl::compose(2u << 27, 0, 1.f)) == 255,
				"compose: an overlay equal to the base gets blend 0, a different one keeps its blend");
		for (float bn : { 0.f, 0.25f }) {
			PathField f;
			PathDef d;
			for (int i = 0; i <= 40; i++) {
				PathSample s;
				s.x = i * 0.7f;
				s.z = i * 0.5f;
				s.hw = 3.f;
				s.sh = 5.f;
				d.s.push_back(s);
			}
			d.center_tex[0] = 0;
			d.n_center = 1;
			d.shoulder_tex[0] = 0; // the same texture as the bed
			d.n_shoulder = 1;
			d.blend_noise = bn;
			f.paths.push_back(d);
			f.build();
			std::vector<PathHit> tmp;
			int painted = 0, black = 0, same_pair = 0;
			for (int ground : { 0, 4 })
				for (int j = -8; j < 28; j++)
					for (int i = -8; i < 36; i++) {
						PathField::PairPaint pp;
						f.paint_pair(i, j, 0.f, 1.f, pp, tmp);
						if (pp.over < 0) continue;
						painted++;
						if (pp.base >= 0 && pp.base == pp.over) same_pair++;
						const uint32_t under = (uint32_t)(pp.base >= 0 ? pp.base : ground) << 27;
						if (!draws(ctl::compose(under, pp.over, pp.blend))) black++;
					}
			printf("      blend_noise %.2f: %d painted pixels, %d with the same texture twice, %d drawing nothing\n", bn, painted, same_pair, black);
			CHECK(painted > 500 && same_pair == 0 && black == 0, "path paint: shoulder = bed texture never writes a pixel that draws no texture");
		}
	}

	{
		// Phase 4: path textures as pairs: across the edge of a diagonal river the bed's share changes gradually (the old
		// paint switched texture at a pixel's border: a staircase), and neighbouring pixels share a texture
		PathField f;
		PathDef d;
		for (int i = 0; i <= 60; i++) {
			PathSample s;
			s.x = i * 0.7f;
			s.z = i * 0.7f; // 45 degrees to the pixel grid
			s.hw = 1.5f;
			s.sh = 3.f;
			d.s.push_back(s);
		}
		d.center_tex[0] = 3;
		d.n_center = 1;
		d.shoulder_tex[0] = 7;
		d.n_shoulder = 1;
		d.side_tex[0] = 5;
		d.n_side = 1;
		d.edge_noise = 0.f;
		d.blend_noise = 0.f;
		d.center_falloff = 0.5f;
		f.paths.push_back(d);
		f.build();
		std::vector<PathHit> tmp;
		auto bed_share = [&](float x, float z, float slope) {
			PathField::PairPaint pp;
			f.paint_pair(x, z, slope, 1.f, pp, tmp);
			if (pp.over < 0) return 0.f;
			return (pp.over == 3 ? pp.blend : 0.f) + (pp.base == 3 ? 1.f - pp.blend : 0.f);
		};
		auto old_bed = [&](float x, float z) {
			int tex;
			float w;
			f.paint(x, z, tex, w, tmp);
			return tex == 3 ? w : 0.f;
		};
		float worst_new = 0.f, worst_old = 0.f;
		int unshared = 0, pairs = 0;
		for (int j = 5; j < 35; j++)
			for (int i = 5; i < 35; i++) {
				const float a = bed_share(i, j, 0.f), b = bed_share(i + 1, j, 0.f);
				worst_new = std::max(worst_new, std::fabs(a - b));
				worst_old = std::max(worst_old, std::fabs(old_bed(i, j) - old_bed(i + 1, j)));
				PathField::PairPaint p, q;
				f.paint_pair(i, j, 0.f, 1.f, p, tmp);
				f.paint_pair(i + 1, j, 0.f, 1.f, q, tmp);
				if (p.over >= 0 && q.over >= 0) {
					pairs++;
					const bool share = p.over == q.over || p.over == q.base || p.base == q.over || (p.base == q.base && p.base >= 0);
					if (!share) unshared++;
				}
			}
		printf("      largest step of the bed's share between neighbouring pixels: old %.2f, pairs %.2f; neighbours sharing no texture %d of %d\n", worst_old, worst_new, unshared, pairs);
		CHECK(worst_new < 0.45f && worst_new < 0.7f * worst_old, "path paint pairs: the bed's edge is a gradient over several pixels, not a step");
		CHECK(unshared == 0, "path paint pairs: neighbouring pixels always share a texture");
		PathField::PairPaint steep, flat;
		f.paint_pair(20.f + 1.6f, 20.f - 1.6f, 45.f, 1.f, steep, tmp); // at the channel's edge, on a steep bank
		f.paint_pair(20.f + 1.6f, 20.f - 1.6f, 5.f, 1.f, flat, tmp); // the same place, flat
		CHECK((steep.over == 5 || steep.base == 5) && flat.over != 5 && flat.base != 5, "path paint: side texture on steep carved ground only");
		// side_width: the sides reach no further than that beyond the bed's edge
		f.paths[0].side_width = 1.f;
		f.paths[0].side_noise = 0.f;
		f.build();
		PathField::PairPaint near_, far_;
		f.paint_pair(20.f + 1.6f, 20.f - 1.6f, 45.f, 1.f, near_, tmp); // 2.3 m from the centre: 0.8 m beyond the bed's edge
		f.paint_pair(20.f + 3.2f, 20.f - 3.2f, 45.f, 1.f, far_, tmp); // 4.5 m from the centre: 3 m beyond it
		CHECK((near_.over == 5 || near_.base == 5) && far_.over != 5 && far_.base != 5, "path paint: side_width limits how far out the sides go");
		PathField::PairPaint wall, bottom;
		f.paint_pair(20.f + 0.9f, 20.f - 0.9f, 45.f, 1.f, wall, tmp); // inside the channel (1.3 m from the centre), steep
		f.paint_pair(20.f + 0.9f, 20.f - 0.9f, 2.f, 1.f, bottom, tmp); // the same place, flat
		const float wall_side = (wall.over == 5 ? wall.blend : 0.f) + (wall.base == 5 ? 1.f - wall.blend : 0.f);
		const float bottom_bed = (bottom.over == 3 ? bottom.blend : 0.f) + (bottom.base == 3 ? 1.f - bottom.blend : 0.f);
		CHECK(wall_side > 0.7f && bottom_bed > 0.7f, "path paint: the channel's steep walls get the sides, its flat bottom the bed");
		// side_height: only up to that height above the bed's bottom (the path's centre is at y 0, depth 1.5 by default)
		f.paths[0].side_height = 0.8f;
		f.build();
		const float bed_y = -(f.paths[0].depth);
		PathField::PairPaint low, high;
		f.paint_pair(20.f + 0.9f, 20.f - 0.9f, 45.f, 1.f, low, tmp, bed_y + 0.3f);
		f.paint_pair(20.f + 0.9f, 20.f - 0.9f, 45.f, 1.f, high, tmp, bed_y + 1.4f);
		CHECK((low.over == 5 || low.base == 5) && high.over != 5 && high.base != 5, "path paint: side_height keeps the sides below the water's usual height");
	}

	{
		// soft avoid with a negative hard core: the layer may grow that far inside the target's footprint
		TerrainView tv;
		tv.region_size = 64;
		tv.vertex_spacing = 1.f;
		std::vector<float> hh(64 * 64, 0.f);
		tv.add_region(0, 0, hh.data(), nullptr);
		auto inside_count = [&](float p_core) {
			Scene sc;
			sc.terrain = &tv;
			LayerParams rock;
			rock.name = "rock";
			rock.mesh_ids = { 1 };
			rock.seed = 3;
			rock.density = 0.01f;
			rock.footprint = 2.f;
			rock.scale_min = rock.scale_max = 1.f;
			LayerParams grass;
			grass.name = "grass";
			grass.mesh_ids = { 2 };
			grass.seed = 4;
			grass.density = 6.f;
			AvoidRule a;
			a.layer = 0;
			a.soft = true;
			a.hard_core = p_core;
			a.falloff = 1.f;
			grass.avoid.push_back(a);
			sc.layers = { rock, grass };
			CellGenerator gen(sc);
			const CellResult r = gen.generate(0, 0);
			int inside = 0;
			for (const Instance &g : r.per_layer[1])
				for (const Instance &o : r.per_layer[0])
					if (std::sqrt((g.gx - o.gx) * (g.gx - o.gx) + (g.gz - o.gz) * (g.gz - o.gz)) < o.r - 0.05f) inside++;
			return std::make_pair(inside, (int)r.per_layer[0].size());
		};
		const auto zero = inside_count(0.f), neg = inside_count(-0.8f);
		printf("      grass inside a rock's footprint: hard core 0 -> %d, -0.8 m -> %d (%d rocks)\n", zero.first, neg.first, neg.second);
		CHECK(neg.second > 0 && zero.first == 0 && neg.first > 0, "soft avoid: a negative hard core lets the layer grow into the footprint");
	}

	{ // W1: an instance carries only its wind table slots (the values are read live from the table), they survive the
		// trip through the colour exactly, and a layer without wind keeps its cache key (old scenes and caches unchanged)
		int ar = -1, ly = -1;
		const float a1 = pack_wind_slots(37, 411);
		CHECK(unpack_wind_slots(a1, ar, ly) && ar == 37 && ly == 411, "wind: area and layer slots decode from the instance colour");
		const float top = pack_wind_slots(WIND_AREA_SLOTS - 1, WIND_LAYER_SLOTS - 1);
		CHECK(unpack_wind_slots(top, ar, ly) && ar == WIND_AREA_SLOTS - 1 && ly == WIND_LAYER_SLOTS - 1 && top >= -16777216.f,
				"wind: the largest slots still fit exactly in a float");
		CHECK(!unpack_wind_slots(1.f, ar, ly), "wind: an ordinary instance colour (alpha 1) reads as no wind");
		LayerParams a, b, c;
		a.name = b.name = c.name = "grass";
		const uint64_t k0 = hash_layer(a);
		b.wind_on = c.wind_on = true;
		b.wind_a = pack_wind_slots(0, 0);
		c.wind_a = pack_wind_slots(1, 0);
		CHECK(hash_layer(a) == k0 && hash_layer(b) != k0 && hash_layer(b) != hash_layer(c),
				"wind: only layers with wind change their cache key, and their slots are part of it");
	}

	{ // W1: a grass card (one quad, vertices at its bottom and top only) cut into 4 bands: the bend gets rows to curve
		// along, no cracks (the cut vertices are shared), same area and facing, short triangles untouched
		SliceMesh q;
		q.stride = 6;
		q.normal_at = 3;
		// x, y, z, normal; quad 2 m wide, 1 m tall, facing +Z; plus a short triangle off to the side
		q.v = { -1, 0, 0, 0, 0, 1, 1, 1, 0, 0, 0, 1, 1, 0, 0, 0, 0, 1, -1, 1, 0, 0, 0, 1, 5, 0, 0, 0, 0, 1, 6, 0, 0, 0, 0, 1, 5, 0.2f, 0, 0, 0, 1 };
		q.idx = { 0, 2, 1, 0, 1, 3, 4, 5, 6 };
		const SliceMesh r = slice_by_height(q, 0.f, 0.25f);
		auto area_z = [](const SliceMesh &m, size_t t) { // signed area along +Z
			auto p = [&](int i, int c) { return m.v[(size_t)m.idx[t + i] * m.stride + c]; };
			return 0.5f * ((p(1, 0) - p(0, 0)) * (p(2, 1) - p(0, 1)) - (p(1, 1) - p(0, 1)) * (p(2, 0) - p(0, 0)));
		};
		float area_in = 0.f, area_out = 0.f, tallest = 0.f;
		bool facing = true, on_cuts = true;
		for (size_t t = 0; t < q.idx.size(); t += 3) area_in += area_z(q, t);
		for (size_t t = 0; t < r.idx.size(); t += 3) {
			const float az = area_z(r, t);
			area_out += az;
			facing = facing && az > 0.f;
			float lo = 1e9f, hi = -1e9f;
			for (int i = 0; i < 3; i++) {
				const float y = r.v[(size_t)r.idx[t + i] * r.stride + 1];
				lo = std::min(lo, y);
				hi = std::max(hi, y);
			}
			tallest = std::max(tallest, hi - lo);
		}
		for (int i = q.vertex_count(); i < r.vertex_count(); i++) {
			const float y = r.v[(size_t)i * r.stride + 1];
			on_cuts = on_cuts && std::fabs(y * 4.f - std::round(y * 4.f)) < 1e-5f;
		}
		printf("      card cut in bands: %d -> %d triangles, %d -> %d vertices, area %.4f -> %.4f, tallest %.3f m\n", (int)q.idx.size() / 3,
				(int)r.idx.size() / 3, q.vertex_count(), r.vertex_count(), area_in, area_out, tallest);
		// the quad: 4 + 3 cuts x (2 sides + its diagonal) = 13 vertices, 14 triangles; the short triangle: 3 and 1
		CHECK(r.vertex_count() == 16 && r.idx.size() / 3 == 15, "slice: shared cut vertices (no cracks), expected triangle count");
		CHECK(std::fabs(area_in - area_out) < 1e-5f && facing && tallest <= 0.25f + 1e-5f && on_cuts,
				"slice: same area, every triangle faces the same way, none taller than a band, new vertices on the cuts");
		bool kept = false;
		for (size_t t = 0; t < r.idx.size(); t += 3)
			kept = kept || (r.idx[t] == 4 && r.idx[t + 1] == 5 && r.idx[t + 2] == 6);
		CHECK(kept, "slice: a triangle no cut crosses is kept as it is");
	}

	{ // foam lifetime: foam fading as the solver fades it (its implicit step), read back as an age and faded over a lifetime
		const SweParams p;
		const float dt = 0.05f;
		float f = 1.f, worst = 0.f, after_life = 1.f, old_kept = 0.f;
		for (int k = 1; k <= 400; k++) { // 20 s
			f /= 1.f + dt * p.foam_decay;
			const float t = k * dt;
			worst = std::max(worst, std::fabs(foam_age(f) - t) / t);
			if (std::fabs(t - 5.f) < 1e-3f) after_life = f * foam_relife(foam_age(f), 5.f);
			if (std::fabs(t - 4.f) < 1e-3f) old_kept = f * foam_relife(foam_age(f), 3.f / p.foam_decay) / f;
		}
		const float fresh = 0.9f * foam_relife(foam_age(1.f), 5.f);
		printf("      foam age within %.1f%% of the time it faded; after a 5 s lifetime %.4f left; 13.6 s keeps %.2f of the solver's at 4 s\n",
				worst * 100.f, after_life, old_kept);
		CHECK(worst < 0.03f, "foam lifetime: the age read back from the faded foam is the time it faded (within 3%)");
		CHECK(after_life < 1e-3f && fresh == 0.9f, "foam lifetime: gone at the end of its lifetime, fresh foam untouched");
		CHECK(old_kept > 0.9f && old_kept < 1.f, "foam lifetime: about 13.6 s fades about as the solver did (the look before)");
		CHECK(foam_relife(0.f, 0.f) == 0.f && foam_relife(30.f, 30.f) <= 4.f, "foam lifetime: 0 s = no carried foam; the factor stays capped");
	}

	{ // spray (Ihmsen et al.'s energy x torn-up water, read from a water mesh): a 40 x 20 m river of simulated water at
		// 1 m/s, a fall across it at x 10-11 (steep, 4.5 m/s) and an agitated patch (a jump, 3.5 m/s) around x 30, z 10
		auto river = [](float p_cell, bool p_slow, bool p_fixed) {
			std::vector<float> v, nrm, c0, c1;
			std::vector<int> idx;
			const int nx = (int)std::lround(40.f / p_cell) + 1, nz = (int)std::lround(20.f / p_cell) + 1;
			for (int z = 0; z < nz; z++)
				for (int x = 0; x < nx; x++) {
					const float X = x * p_cell, Z = z * p_cell;
					const bool fall = !p_slow && X >= 10.f && X < 11.f - 1e-3f;
					const bool jump = !p_slow && std::hypot(X - 30.f, Z - 10.f) < 1.5f;
					const float sp = fall ? 4.5f : (jump ? 3.5f : 1.f);
					v.insert(v.end(), { X, fall ? 4.f - (X - 10.f) * 4.f : (X < 10.f ? 4.f : 0.f), Z });
					nrm.insert(nrm.end(), { fall ? 0.7f : 0.f, fall ? 0.7f : 1.f, 0.f }); // leans downstream (+x) on the fall
					// fixed-level water stores a speed multiplier (about 1), not m/s: its fall sprays from the height it drops
					c0.insert(c0.end(), { p_fixed ? 0.f : 1.f, p_fixed ? 1.f : 0.f, p_fixed ? 1.f : -sp, fall ? 1.f : 0.05f });
					c1.insert(c1.end(), { 0.f, 0.5f, jump ? 0.8f : 0.f, 1.f });
				}
			for (int z = 0; z + 1 < nz; z++)
				for (int x = 0; x + 1 < nx; x++) {
					const int a = z * nx + x;
					idx.insert(idx.end(), { a, a + 1, a + nx, a + 1, a + nx + 1, a + nx });
				}
			return find_spray(v, nrm, c0, c1, idx);
		};
		const std::vector<SprayEmitter> E = river(0.5f, false, false), F = river(0.25f, false, false), S = river(0.5f, true, false), X = river(0.5f, false, true);
		float wf = 0.f, wj = 0.f, wf2 = 0.f, stray = 0.f, worst_dir = 1.f, ymax = -1.f;
		for (const SprayEmitter &e : E) {
			if (e.x >= 9.f && e.x <= 12.f) wf += e.weight, ymax = std::max(ymax, e.y);
			else if (std::hypot(e.x - 30.f, e.z - 10.f) < 2.5f) wj += e.weight;
			else stray += e.weight;
			worst_dir = std::min(worst_dir, e.fx);
		}
		for (const SprayEmitter &e : F) wf2 += e.x >= 9.f && e.x <= 12.f ? e.weight : 0.f;
		float xdir = 1.f, xfall = 0.f, xjump = 0.f;
		for (const SprayEmitter &e : X) {
			xdir = std::min(xdir, e.x <= 12.f ? e.fx : 1.f);
			(e.x <= 12.f ? xfall : xjump) += e.weight;
		}
		printf("      spray: %d emitters; fall %.1f m2 (finer mesh %.1f), jump %.1f m2, elsewhere %.2f; slow river %d emitters\n",
				(int)E.size(), wf, wf2, wj, stray, (int)S.size());
		CHECK(wf > 3.f * wj && wj > 0.5f && stray == 0.f, "spray: rises at the fall and the jump only, more at the fall");
		CHECK(S.empty(), "spray: none over slow water");
		CHECK(std::fabs(wf2 - wf) < 0.15f * wf, "spray: the same amount on a finer mesh");
		printf("      spray, fixed-level water (speed multiplier 1): fall %.1f m2, slow agitated patch %.1f m2\n", xfall, xjump);
		CHECK(worst_dir > 0.99f && xdir > 0.9f, "spray: drifts with the current (simulated) or down the surface (fixed-level water)");
		CHECK(xfall > 9.f && xjump == 0.f, "spray: fixed-level water sprays below its lip from the height it drops (the 10 m2 row 2 m down; no speed stored), not where it is slow");
		CHECK(ymax <= 2.5f + 1e-4f, "spray: rises from the foot of the fall (lowest row 2 m + 0.5), not halfway up its face (3 m)");
	}

	{ // waterfalls at Waterfall points (river_curtain.h): the sheet from a fall's lip, from the terrain and, when there is
		// one, the simulated water mesh. Simulated: a 20 x 10 m grid of 1/3 m cells, water 2-8 m across (z), flowing +x;
		// p_face: how far (m) the bed takes to drop after x = 10 (0: a vertical cliff), p_v / p_h: speed and depth upstream,
		// p_drop: the fall's height
		auto grid = [](float p_face, float p_v, float p_h, float p_drop, bool p_fixed, WaterGrid &G) {
			const float cs = 1.f / 3.f;
			std::vector<float> v, c0, c1;
			for (int z = 0; z <= 30; z++)
				for (int x = 0; x <= 60; x++) {
					const float X = x * cs, Z = z * cs;
					const bool wet = Z > 1.9f && Z < 8.1f;
					float bed, h, sp = p_v;
					if (X <= 10.f + 1e-3f) bed = 5.f, h = p_h;
					else if (p_face > 0.f && X < 10.f + p_face) bed = 5.f - p_drop * (X - 10.f) / p_face, h = 0.03f, sp = 3.f;
					else bed = 5.f + p_h - p_drop - 1.f, h = 1.f, sp = 0.6f;
					v.insert(v.end(), { X, bed + (wet ? h : 0.f), Z });
					c0.insert(c0.end(), { 1.f, 0.f, p_fixed ? 1.f : -sp, 0.f });
					c1.insert(c1.end(), { 0.f, wet ? h : 0.f, 0.f, 1.f });
				}
			return water_grid_from_mesh(v, c0, c1, G);
		};
		// the terrain: flat at p_top up to x = p_edge, then down a face p_face m long (0: a cliff, 1 m across as a 1 m
		// height map draws it) to p_bottom
		auto cliff = [](float p_edge, float p_top, float p_bottom, float p_face) {
			return GroundFn([=](float x, float) {
				const float f = std::max(1.f, p_face);
				if (x <= p_edge) return p_top;
				if (x >= p_edge + f) return p_bottom;
				return p_top + (p_bottom - p_top) * (x - p_edge) / f;
			});
		};
		auto mesh_ok = [](const CurtainMesh &M) {
			bool ok = !M.index.empty() && M.index.size() % 3 == 0;
			for (int i : M.index) ok = ok && i >= 0 && i < M.vertex_count();
			for (float f : M.vert) ok = ok && std::isfinite(f);
			for (float f : M.custom0) ok = ok && std::isfinite(f);
			return ok && M.color.size() == (size_t)M.vertex_count() * 4 && M.uv.size() == (size_t)M.vertex_count() * 2;
		};
		auto layers_of = [](const CurtainMesh &M) {
			int mask = 0;
			for (int i = 0; i < M.vertex_count(); i++) mask |= 1 << (int)std::lround(M.color[i * 4] * 8.f);
			return mask;
		};
		FallSpec F; // the Waterfall point at x = 10, the middle of the river
		F.x = 10.f, F.z = 5.f, F.ux = 1.f, F.uz = 0.f, F.river_width = 6.f;
		WaterGrid G;
		Curtain C;
		const bool okg = grid(0.f, 1.5f, 0.3f, 3.3f, false, G);
		const bool ok = okg && make_fall_curtain(F, G, C);
		const float v0 = std::sqrt(9.81f * 0.3f); // above the 1.5 m/s upstream: critical at the brink
		const float throw_exact = v0 * std::sqrt(2.f * 3.3f / 9.81f);
		CurtainMesh Fm;
		const CurtainMesh M = ok ? build_curtain_mesh({ C }, &G, CurtainParams(), &Fm) : CurtainMesh();
		printf("      waterfall (simulated): drop %.2f m, width %.2f m, lands %.2f m out (free fall %.2f), %d vertices, %d triangles, foam %d\n",
				C.drop, C.width, C.throw_used, throw_exact, M.vertex_count(), (int)M.index.size() / 3, (int)Fm.index.size() / 3);
		CHECK(okg && G.cell > 0.33f && G.cell < 0.34f && G.nx == 61 && G.nz == 31, "waterfall: the water mesh's grid is read back from its vertices");
		CHECK(ok && C.simulated && std::fabs(C.drop - 3.3f) < 0.05f && std::fabs(C.width - 6.f) < 0.4f && std::fabs(C.lip_y - 5.3f) < 1e-3f && std::fabs(C.pool_y - 2.f) < 1e-3f,
				"waterfall (simulated): across the water's own width at the point, from its level above to the pool's");
		CHECK(ok && std::fabs(C.throw_used - throw_exact) < 0.05f, "waterfall: automatic throw: leaves the lip at critical speed and falls free (x = v0 t)");
		CHECK(mesh_ok(M) && layers_of(M) == ((1 << 0) | (1 << 1) | (1 << 2) | (1 << 4)), "waterfall: a valid mesh: underside, core, shell and strands");
		CHECK(mesh_ok(Fm), "waterfall: the foam where it lands is a mesh of its own");

		// --- no simulation: the terrain alone (a 20 m cliff at x = 10, the river 6 m wide, 2 m3/s)
		const GroundFn H = cliff(10.f, 20.f, 0.f, 0.f);
		FallSpec Fg = F;
		Fg.discharge = 2.f;
		Curtain Cg;
		const bool okn = make_fall_curtain(Fg, nullptr, H, Cg);
		const float hc = std::cbrt((2.f / 6.f) * (2.f / 6.f) / 9.81f), vc = std::sqrt(9.81f * hc);
		const float throw_g = vc * std::sqrt(2.f * 20.f / 9.81f);
		CurtainMesh Fg_m;
		const CurtainMesh Mg = okn ? build_curtain_mesh({ Cg }, nullptr, CurtainParams(), &Fg_m, H) : CurtainMesh();
		printf("      waterfall (terrain only): lip at x %.2f, level %.2f (critical depth %.2f), drop %.2f m, lands %.2f m out (free fall %.2f), pool %.2f\n",
				Cg.cx, Cg.lip_y, hc, Cg.drop, Cg.throw_used, throw_g, Cg.pool_y);
		CHECK(okn && !Cg.simulated && std::fabs(Cg.cx - 10.f) < 0.3f && std::fabs(Cg.lip_y - (20.f + hc)) < 0.01f && std::fabs(Cg.width - 6.f) < 1e-3f,
				"waterfall (no simulation): at the cliff's edge, the river's discharge over it at critical depth, the river's width");
		CHECK(okn && std::fabs(Cg.drop - (20.f + hc - 0.1f)) < 0.1f && std::fabs(Cg.throw_used - throw_g) < 0.25f && mesh_ok(Mg) && mesh_ok(Fg_m),
				"waterfall (no simulation): falls free to the ground at the cliff's foot");
		// the point a little off the edge (up or down the river): still falls at the edge
		bool at_edge = true;
		for (float off : { -2.5f, -1.f, 1.5f, 3.f }) {
			FallSpec Fo = Fg;
			Fo.x = 10.f + off;
			Curtain Co;
			at_edge = at_edge && make_fall_curtain(Fo, nullptr, H, Co) && std::fabs(Co.cx - 10.f) < 0.3f;
		}
		CHECK(at_edge, "waterfall: a point set up to 3 m off the edge still falls at the edge");
		// none where there is no edge near the point, none with nothing known there
		Curtain Cn;
		CHECK(!make_fall_curtain(Fg, nullptr, cliff(30.f, 20.f, 0.f, 0.f), Cn) && !make_fall_curtain(Fg, nullptr, GroundFn(), Cn),
				"waterfall: none without an edge near the point, none with neither terrain nor water");
		WaterGrid G3, G5;
		CHECK(grid(0.f, 1.5f, 0.3f, 0.1f, false, G3) && !make_fall_curtain(F, G3, Cn), "waterfall: none where the water doesn't drop");
		CHECK(!grid(0.f, 1.5f, 0.3f, 3.3f, true, G5), "waterfall: fixed-level water makes no grid");
		// Throw and Width as set
		FallSpec Ft = Fg;
		Ft.throw_dist = 4.f, Ft.width = 3.f;
		Curtain Ct;
		CHECK(make_fall_curtain(Ft, nullptr, H, Ct) && std::fabs(Ct.throw_used - 4.f) < 0.15f && std::fabs(Ct.width - 3.f) < 1e-3f, "waterfall: Throw and Width set where it lands and how wide it is");
		// a steep face (20 m over 12 m, 59 deg): it flies off the lip, meets the face and runs on down it to the foot,
		// never in the rock
		const GroundFn S = cliff(10.f, 20.f, 0.f, 12.f);
		Curtain Cs;
		const bool oks = make_fall_curtain(Fg, nullptr, S, Cs);
		float under = 0.f, end_x = 0.f;
		for (const CurtainColumn &k : Cs.cols) {
			for (const CurtainPt &q : k.path) under = std::max(under, S(q.x, q.z) - q.y);
			end_x += k.path.back().x / Cs.cols.size();
		}
		printf("      waterfall down a 59 deg face: first meets it %.2f m out, ends at x %.2f, %.2f m above the foot, at most %.3f m in the rock\n", Cs.throw_used, end_x,
				Cs.pool_y, under);
		CHECK(oks && Cs.throw_used < 2.f && end_x > 21.f && Cs.pool_y < 0.25f && under < 0.01f, "waterfall: down a steep face it runs on down the rock to the foot (a cascade), never in it");
		// the underside: with Thickness 0 none
		FallSpec F0 = Fg;
		F0.thickness = 0.f;
		Curtain C0;
		const bool ok0 = make_fall_curtain(F0, nullptr, H, C0);
		CHECK(ok0 && (layers_of(build_curtain_mesh({ C0 }, nullptr, CurtainParams(), nullptr, H)) & (1 << 4)) == 0 && (layers_of(Mg) & (1 << 4)) != 0,
				"waterfall: an underside with a thickness, none with Thickness 0");
		// uv.x: where the water left the lip (the same all the way down each column: straight streaks), uv.y: metres along it
		{
			const CurtainParams P;
			const int ncol = (int)Cg.cols.size() + 2;
			int rows = 0;
			for (const CurtainColumn &c : Cg.cols) rows = std::max(rows, std::clamp((int)std::ceil(curtain_path_length(c.path) / P.row_length), 4, P.max_rows));
			const int per = ncol * (rows + 1);
			const float cs = Cg.width / (Cg.cols.size() - 1);
			float worst = 0.f;
			for (int i = 0; i < Mg.vertex_count(); i++) {
				const int k = (i % per) / (rows + 1);
				worst = std::max(worst, std::fabs(Mg.uv[i * 2] - (-0.5f * (Cg.width + cs) + cs * k)));
			}
			float s_end = -1e9f;
			for (int i = 0; i < Mg.vertex_count(); i++) s_end = std::max(s_end, Mg.uv[i * 2 + 1]);
			const float len = curtain_path_length(Cg.cols[Cg.cols.size() / 2].path) - P.brink;
			printf("      waterfall uv: across at most %.4f m off where it left the lip, along to %.2f m (path %.2f m)\n", worst, s_end, len);
			CHECK(Mg.vertex_count() % per == 0 && worst < 1e-4f && std::fabs(s_end - len) < 0.5f,
					"waterfall: uv.x is where the water left the lip (straight down each column), uv.y metres along it from the lip");
		}
		// the foam where it lands: on the ground's level there (no water simulated), never up the face
		{
			float lo = 1e9f, hi = -1e9f;
			for (int i = 0; i < Fg_m.vertex_count(); i++)
				if (Fg_m.color[i * 4 + 3] > 0.01f) lo = std::min(lo, Fg_m.vert[i * 3 + 1]), hi = std::max(hi, Fg_m.vert[i * 3 + 1]);
			CHECK(lo > -0.1f && hi < 0.7f, "waterfall: its foam lies on the pool's level, not up the face");
		}
		const float lb = curtain_breakup_length(v0 * 0.3f);
		CHECK(std::fabs(lb - 6.f * std::pow(v0 * 0.3f, 0.32f)) < 1e-4f && lb > 3.f && lb < 6.f, "waterfall: Horeni's break-up length 6 q^0.32 (about 4.5 m for 0.5 m2/s)");
		// spray where it lands, more with Mist, none at 0; the face's own spray gives way to it
		const std::vector<SprayEmitter> S1 = curtain_spray({ C }, 2.f);
		Curtain Cm = C, Cz = C;
		Cm.mist = 2.f, Cz.mist = 0.f;
		const std::vector<SprayEmitter> S2 = curtain_spray({ Cm }, 2.f), S0 = curtain_spray({ Cz }, 2.f);
		float fxmin = 1e30f, w1 = 0.f, w2 = 0.f;
		for (const SprayEmitter &e : S1) fxmin = std::min(fxmin, e.x), w1 += e.weight;
		for (const SprayEmitter &e : S2) w2 += e.weight;
		std::vector<SprayEmitter> found(2);
		found[0].x = 10.2f, found[0].y = 2.5f, found[0].z = 5.f, found[0].weight = 9.f; // on the face
		found[1].x = 19.f, found[1].y = 0.f, found[1].z = 5.f, found[1].weight = 0.1f; // a jump downstream
		const std::vector<SprayEmitter> all = merge_curtain_spray(found, S1, { C }, 2.f);
		printf("      waterfall spray: %d emitters from %.2f m out (Mist 2: %d, %.1fx the weight; Mist 0: %d); merged with the mesh's: %d\n", (int)S1.size(), fxmin - 10.f,
				(int)S2.size(), w2 / std::max(1e-6f, w1), (int)S0.size(), (int)all.size());
		CHECK(S1.size() == 3 && fxmin > 10.f + 0.9f * throw_exact, "waterfall spray: along its foot every 2 m, where the water lands");
		CHECK(S2.size() > S1.size() && w2 > 2.f * w1 && S0.empty(), "waterfall spray: more with more Mist, none at 0");
		CHECK(all.size() == S1.size() + 1 && all.back().x == 19.f, "waterfall spray: replaces the spray found on the face; keeps the rest");
	}
	{ // fall speed (F6): a step's water is drawn at the speed it gains falling from the lip; sliding water keeps the solver's
		const float step = fall_speed(1.2f, 1.5f, 0.7f, 1.4f); // a 0.7 m drop over 0.5 m, 1.5 m/s at the lip, solver 1.2 m/s
		const float exact = std::sqrt(1.5f * 1.5f + 2.f * 9.81f * 0.7f);
		const float gentle = fall_speed(1.2f, 1.5f, 0.2f, 0.2f); // 11 deg: sliding
		const float half = fall_speed(1.2f, 1.5f, 0.8f, 0.8f); // 39 deg: part way
		printf("      fall speed: 0.7 m step %.2f m/s (free fall %.2f), 11 deg slope %.2f, 39 deg %.2f, solver 1.2\n", step, exact, gentle, half);
		CHECK(std::fabs(step - exact) < 1e-4f, "fall speed: a steep step's water moves at the free-fall speed from the lip");
		CHECK(gentle == 1.2f && half > 1.2f && half < std::sqrt(1.5f * 1.5f + 2.f * 9.81f * 0.8f), "fall speed: gentle slopes keep the solver's speed, in between it blends");
		CHECK(fall_speed(5.f, 1.f, 0.3f, 2.f) == 5.f && fall_speed(1.f, 1.f, 0.f, 2.f) == 1.f, "fall speed: never slower than the solver's, nothing without a drop");
	}

	{ // fixed-level water: ponds behind lips, never rises downstream, leaves a fall as a jet into the pool below
		const std::vector<float> own = { 3.f, 2.f, 1.f, 1.8f, 1.5f };
		const std::vector<float> pond = pond_levels(own, {});
		const std::vector<float> capped = pond_levels(own, { 1e30f, 1e30f, 1.4f, 1e30f, 1e30f });
		CHECK(pond[2] == 1.8f && pond[1] == 2.f && pond[0] == 3.f, "fixed water: a dip fills to its outlet, own levels above stay");
		CHECK(capped[2] == 1.4f, "fixed water: a pond never rises over its lower bank");
		{
			std::vector<float> lv = { 2.f, 1.4f, 1.8f, 1.5f, 0.6f, 0.9f };
			const std::vector<float> bed = { 1.5f, 1.f, 1.35f, 1.6f, 0.3f, 0.2f };
			downhill_levels(lv, bed, {}, 0.1f);
			CHECK(lv[0] == 2.f && lv[1] == 1.4f && std::fabs(lv[2] - 1.45f) < 1e-5f && lv[3] == 1.5f && lv[4] == 0.6f && lv[5] == 0.6f, "fixed water: below a pool held down by a low bank the water never stands higher, but keeps a film over a rise of its bed");
			lv = { 3.f, 2.5f, 1.4f, 1.8f, 2.f, 2.f };
			downhill_levels(lv, { 2.6f, 2.1f, 1.f, 1.f, 1.f, 1.f }, { 0, 0, 0, 0, 1, 1 }, 0.1f);
			CHECK(lv == (std::vector<float>{ 3.f, 2.5f, 2.f, 2.f, 2.f, 2.f }), "fixed water: a lake's level stays, and backs up flat past a low bank upstream of it");
			// A branch 1 m a row falling 0.2 m a row with 0.4 m of water, bumps of 0.1 m, into a main river at 1.0.
			std::vector<float> br, bb, al;
			for (int i = 0; i < 12; i++) {
				al.push_back((float)i);
				bb.push_back(2.4f - 0.2f * i + (i % 2 ? 0.1f : 0.f));
				br.push_back(bb.back() + 0.4f);
			}
			std::vector<char> held;
			const std::vector<float> was = br;
			backwater_levels(br, bb, al, 11, 1.f, 5.f, 0.1f, held);
			bool flat = true, kept = true;
			for (int i = 0; i < 12; i++) {
				if (held[i]) flat = flat && br[i] == 1.f;
				else kept = kept && br[i] == was[i];
			}
			CHECK(flat && kept && held[11] && held[10] && !held[6], "branch: the main river backs up into it flat, and above that its own level is untouched");
			br = was;
			backwater_levels(br, bb, al, 11, 0.f, 5.f, 0.1f, held);
			bool deep = true, only_down = true;
			for (int i = 0; i < 12; i++) {
				deep = deep && br[i] >= bb[i] + 0.0999f;
				only_down = only_down && br[i] <= was[i] && !held[i];
			}
			CHECK(deep && only_down && br[11] < was[11] && br[5] == was[5], "branch: one that arrives higher draws down toward the main river, never under its bed");
		}
		auto run = [&](float spacing, auto bed, std::vector<FixedWaterRow> &r_rows, std::vector<float> &r_along) {
			std::vector<float> lvl;
			r_along.clear();
			for (float s = 0.f; s <= 30.001f; s += spacing) {
				r_along.push_back(s);
				lvl.push_back(bed(s) + 1.f);
			}
			lvl = pond_levels(lvl, {});
			FixedWaterParams p;
			p.water_level = 1.f;
			r_rows = fixed_water_rows(lvl, r_along, bed, p);
		};
		auto s_of = [](const std::vector<float> &al, float u) {
			const int k = std::min((int)al.size() - 2, (int)u);
			return al[k] + (u - k) * (al[k + 1] - al[k]);
		};
		auto check_fall = [&](const char *what, auto bed, float spacing, float &r_land, float &r_lip, float &r_worst_film) {
			std::vector<FixedWaterRow> rows;
			std::vector<float> al;
			run(spacing, bed, rows, al);
			bool mono = true, order = true, above = true;
			int sheet = 0;
			r_land = r_lip = -1.f;
			r_worst_film = 0.f;
			for (size_t k = 0; k < rows.size(); k++) {
				const float s = s_of(al, rows[k].u);
				if (k > 0) {
					mono = mono && rows[k].y <= rows[k - 1].y + 1e-4f;
					order = order && rows[k].u > rows[k - 1].u;
				}
				above = above && rows[k].y >= bed(s) - 1e-4f;
				if (rows[k].from >= 0) {
					if (r_lip < 0.f) r_lip = s;
					r_land = s;
					sheet++;
					if (rows[k].y > 7.01f && bed(s) < 8.f) r_worst_film = std::max(r_worst_film, rows[k].y - bed(s));
				}
			}
			char m[160];
			snprintf(m, sizeof m, "fixed water (%s, %.1f m rows): never rises, rows in order, never under the bed, a jet of %d rows", what, spacing, sheet);
			CHECK(mono && order && above && sheet >= 5, m);
		};
		auto cliff = [](float s) { return s < 10.f ? 10.f : 6.f; };
		float land1, lip1, f1, land2, lip2, f2;
		check_fall("4 m cliff", cliff, 1.f, land1, lip1, f1);
		check_fall("4 m cliff", cliff, 0.5f, land2, lip2, f2);
		const float throw_ = std::sqrt(9.81f * 0.7f) * std::sqrt(2.f * 3.75f / 9.81f);
		printf("      cliff: lip at %.2f / %.2f m, lands at %.2f / %.2f m (a free jet: %.2f m out)\n", lip1, lip2, land1, land2, 10.f + throw_);
		CHECK(std::fabs(lip1 - 10.f) < 0.15f && std::fabs(land1 - (10.f + throw_)) < 0.3f, "fixed water: the cliff's water leaves the brink and lands a free jet's throw out");
		CHECK(std::fabs(land1 - land2) < 0.3f && std::fabs(lip1 - lip2) < 0.15f, "fixed water: the fall's shape doesn't depend on the row spacing");
		auto face = [](float s) { return s < 10.f ? 10.f : s < 14.f ? 10.f - (s - 10.f) : 6.f; }; // 45 degrees, 4 m
		float land3, lip3, f3;
		check_fall("45 degree face", face, 1.f, land3, lip3, f3);
		printf("      45 degree face: on its lower half the water at most %.2f m over it\n", f3);
		CHECK(f3 <= 0.31f, "fixed water: lower down a face the water slides on it, thin (it leaves the brink first, like a real jet)");
		std::vector<FixedWaterRow> rows;
		std::vector<float> al;
		run(1.f, [](float s) { return s < 10.f ? 6.2f : 6.f; }, rows, al);
		bool none = true;
		for (const FixedWaterRow &r : rows) none = none && r.from < 0;
		CHECK(none && rows.size() == al.size(), "fixed water: a 20 cm ripple stays plain rows");
		run(1.f, [](float s) { return 10.f - 0.2f * s; }, rows, al);
		none = true;
		for (size_t k = 0; k < rows.size(); k++) none = none && rows[k].from < 0 && std::fabs(rows[k].y - (11.f - 0.2f * al[k])) < 1e-4f;
		CHECK(none && rows.size() == al.size(), "fixed water: a 20 % slope keeps its rows and levels (as before)");
	}


	{ // L2 voxel shell: synthetic baked views of known shapes (ray-marched like the GPU bake: coverage, depth, colour)
		auto bake = [](BakedViews &b, std::vector<uint8_t> &alb, std::vector<uint8_t> &nrm, auto inside) {
			b.prepare();
			const int W = b.n * b.f;
			alb.assign((size_t)W * W * 4, 0);
			nrm.assign((size_t)W * W * 4, 0);
			for (int k = 0; k < b.n * b.n; k++)
				for (int y = 0; y < b.f; y++)
					for (int x = 0; x < b.f; x++) {
						const float ox = ((x + 0.5f) / b.f - 0.5f) * 2.f * b.radius, oy = (0.5f - (y + 0.5f) / b.f) * 2.f * b.radius;
						const V3 o = vadd(vadd(b.center, vadd(vmul(b.bx[k], ox), vmul(b.by[k], oy))), vmul(b.dir[k], b.radius));
						for (float t = 0.f; t < 2.f * b.radius; t += 0.004f) { // from the camera's side inward
							const V3 p = vsub(o, vmul(b.dir[k], t));
							if (!inside(p)) continue;
							uint8_t *a = const_cast<uint8_t *>(b.at(alb.data(), k, x, y)), *n = const_cast<uint8_t *>(b.at(nrm.data(), k, x, y));
							a[0] = p.y > 0.f ? 255 : 0; // upper half red, lower half blue
							a[2] = p.y > 0.f ? 0 : 255;
							a[3] = 255;
							n[3] = (uint8_t)std::lround((dot(vsub(p, b.center), b.dir[k]) / b.radius * 0.5f + 0.5f) * 255.f);
							break;
						}
					}
			b.albedo = alb.data();
			b.normal = nrm.data();
		};
		BakedViews b;
		b.n = 8;
		b.f = 48;
		b.hemi = false;
		b.radius = 1.f;
		std::vector<uint8_t> alb, nrm;
		const float r = 0.6f;
		bake(b, alb, nrm, [&](const V3 &p) { return dot(p, p) < r * r; });
		const int g = 32;
		const float h = 2.f / g;
		const std::vector<uint8_t> occ = carve_voxels(b, g, 0.5f);
		const ShellMesh m = surface_nets(occ, g, V3{ -1.f, -1.f, -1.f }, h, 3);
		std::map<std::pair<int, int>, int> edges; // every directed edge once, and its reverse once: closed and consistent
		for (size_t t = 0; t < m.tri.size(); t += 3)
			for (int e = 0; e < 3; e++) edges[{ m.tri[t + e], m.tri[t + (e + 1) % 3] }]++;
		bool closed = !m.tri.empty();
		for (const auto &e : edges) closed = closed && e.second == 1 && edges.count({ e.first.second, e.first.first }) == 1;
		float vol = 0.f, worst = 0.f;
		for (size_t t = 0; t < m.tri.size(); t += 3) vol += dot(m.pos[m.tri[t]], cross(m.pos[m.tri[t + 1]], m.pos[m.tri[t + 2]])) / 6.f;
		for (const V3 &p : m.pos) worst = std::max(worst, std::fabs(std::sqrt(dot(p, p)) - r));
		const float want = 4.f / 3.f * 3.1415927f * r * r * r;
		printf("      voxel shell of a ball: %d triangles, volume %.3f (ball %.3f), surface at most %.3f m off (voxel %.3f m)\n", (int)m.tri.size() / 3, vol, want, worst, h);
		CHECK(closed, "voxel shell: the surface is closed and every triangle turns the same way");
		CHECK(vol > 0.85f * want && vol < 1.25f * want, "voxel shell: it faces out and holds the ball's volume (conservative: a little more, not less)");
		CHECK(worst <= 1.2f * h, "voxel shell: no vertex further than about a voxel from the real surface");
		// a box with a square pit in its top: no silhouette shows the pit, only the depth seen from above does
		auto box = [](const V3 &p) { return std::fabs(p.x) < 0.6f && std::fabs(p.z) < 0.6f && std::fabs(p.y) < 0.4f && !(std::fabs(p.x) < 0.3f && std::fabs(p.z) < 0.3f && p.y > 0.f); };
		BakedViews bb = b;
		bake(bb, alb, nrm, box);
		auto kept = [&](const std::vector<uint8_t> &o, float x, float y, float z) {
			const int i = (int)((x + 1.f) / h), j = (int)((y + 1.f) / h), k = (int)((z + 1.f) / h);
			return o[((size_t)k * g + j) * g + i] != 0;
		};
		const std::vector<uint8_t> occ2 = carve_voxels(bb, g, 0.5f);
		bb.depth = false;
		const std::vector<uint8_t> hull = carve_voxels(bb, g, 0.5f);
		CHECK(!kept(occ2, 0.03f, 0.25f, 0.03f) && kept(occ2, 0.45f, 0.25f, 0.03f) && kept(occ2, 0.03f, -0.2f, 0.03f), "voxel shell: the baked depth carves the pit (its rim and the box under it stay)");
		CHECK(kept(hull, 0.03f, 0.25f, 0.03f), "voxel shell: (without depth the silhouettes alone fill the pit, as before I1)");
		{ // a texel half covered by a leaf in front (z 0.5) and half by one behind (z -0.1): the average depth (0.2) lies
			// behind the front leaf and carves it away; the nearest depth keeps it
			BakedViews one = b;
			one.n = 1;
			one.f = 1;
			one.hemi = true;
			one.prepare();
			const uint8_t al[4] = { 0, 0, 0, 255 }, nr[4] = { 0, 0, 0, (uint8_t)std::lround((0.2f * 0.5f + 0.5f) * 255.f) };
			const float nearest1 = 0.5f;
			one.albedo = al;
			one.normal = nr;
			const int g1 = 8;
			const float h1 = 2.f / g1;
			auto at_leaf = [&](const std::vector<uint8_t> &o) { // the voxel at 0.5 radii toward the view (straight up)
				const int i = (int)((0.f + 1.f) / h1), j = (int)((0.5f + 1.f) / h1);
				return o[((size_t)i * g1 + j) * g1 + i] != 0;
			};
			const bool avg = at_leaf(carve_voxels(one, g1, 0.5f));
			one.nearest = &nearest1;
			CHECK(!avg && at_leaf(carve_voxels(one, g1, 0.5f)), "voxel shell: carving by each texel's nearest depth keeps a sparse leaf in front (the average depth strips it)");
		}
		std::vector<uint8_t> lone((size_t)g * g * g, 0);
		lone[((size_t)10 * g + 10) * g + 10] = 1;
		CHECK(surface_nets(lone, g, V3{ -1.f, -1.f, -1.f }, h, 3).pos.empty() && !surface_nets(lone, g, V3{ -1.f, -1.f, -1.f }, h, 0).tri.empty(), "voxel shell: a lone voxel that the smoothing pulls to a point leaves no triangles (none left for the simplifier to trip on)");
		std::vector<int> half(m.tri.begin(), m.tri.begin() + (m.tri.size() / 6) * 3); // half the ball's triangles: the rest is far off
		CHECK(max_deviation(m.pos, m.pos, m.tri, h) == 0.f && max_deviation(m.pos, m.pos, half, h) > h, "voxel shell: the measured deviation is 0 against itself and finds what a simplification lost");
	}


	{ // L3 leaf card reduction: 2000 leaf quads (2 triangles, 0.2 m) scattered through a 3 m crown, plus a trunk
		std::vector<V3> pos;
		std::vector<int> idx;
		uint32_t r = 12345;
		auto rnd = [&]() { r = r * 1664525u + 1013904223u; return (r >> 8) / 16777216.f; };
		for (int k = 0; k < 2000; k++) {
			V3 c;
			do c = { rnd() * 2.f - 1.f, rnd() * 2.f - 1.f, rnd() * 2.f - 1.f };
			while (dot(c, c) > 1.f);
			c = vmul(c, 3.f);
			const int b = (int)pos.size();
			const V3 u = normalized({ rnd() - 0.5f, rnd() - 0.5f, rnd() - 0.5f }), w = normalized(cross(u, { 0.3f, 1.f, 0.2f }));
			for (int q = 0; q < 4; q++) pos.push_back(vadd(c, vadd(vmul(u, (q & 1 ? 0.1f : -0.1f)), vmul(w, (q & 2 ? 0.1f : -0.1f)))));
			idx.insert(idx.end(), { b, b + 1, b + 3, b, b + 3, b + 2 });
		}
		const LeafCards cards = find_cards(pos, idx);
		CHECK(cards.count == 2000 && is_leaf_cards(cards, (int)idx.size() / 3), "leaf reduction: each separate quad is one card, and the surface counts as leaf cards");
		std::vector<V3> tpos;
		std::vector<int> tidx; // a trunk: one connected strip of 64 quads
		for (int i = 0; i <= 64; i++) {
			tpos.push_back({ 0.f, i * 0.1f, 0.f });
			tpos.push_back({ 0.2f, i * 0.1f, 0.f });
		}
		for (int i = 0; i < 64; i++) tidx.insert(tidx.end(), { 2 * i, 2 * i + 1, 2 * i + 3, 2 * i, 2 * i + 3, 2 * i + 2 });
		CHECK(!is_leaf_cards(find_cards(tpos, tidx), (int)tidx.size() / 3), "leaf reduction: one connected mesh (a trunk) is not leaf cards");
		const std::vector<LeafLevel> lv = reduce_leaves(pos, idx, cards, { 0.5f, 0.25f, 0.125f });
		bool shares = true, areas = true, nested = true;
		float total = 0.f;
		for (size_t t = 0; t < idx.size(); t += 3) total += tri_area(pos[idx[t]], pos[idx[t + 1]], pos[idx[t + 2]]);
		std::vector<uint8_t> prev(2000, 1);
		const float want[3] = { 0.5f, 0.25f, 0.125f };
		for (int l = 0; l < 3; l++) {
			const float got = (float)lv[l].idx.size() / idx.size();
			shares = shares && std::fabs(got - want[l]) < 0.01f;
			float a = 0.f;
			std::vector<uint8_t> in(2000, 0);
			for (size_t t = 0; t < lv[l].idx.size(); t += 3) {
				a += tri_area(lv[l].pos[lv[l].idx[t]], lv[l].pos[lv[l].idx[t + 1]], lv[l].pos[lv[l].idx[t + 2]]);
				in[cards.card_of_vertex[lv[l].idx[t]]] = 1;
			}
			areas = areas && std::fabs(a / total - 1.f) < 0.02f;
			for (int k = 0; k < 2000; k++) nested = nested && (!in[k] || prev[k]);
			prev = in;
			printf("      leaves kept %.1f %%: grown %.2fx, error %.3f m\n", 100.f * got, lv[l].grow, lv[l].error);
		}
		CHECK(shares, "leaf reduction: each level keeps its share of the triangles (50, 25, 12.5 %)");
		CHECK(areas, "leaf reduction: the kept cards grow so the total leaf area stays the same (within 2 %)");
		CHECK(nested, "leaf reduction: a card kept at a coarser level is kept at every finer one (no flicker between leaves)");
		CHECK(lv[0].error < lv[1].error && lv[1].error < lv[2].error, "leaf reduction: fewer cards, larger error (later switch)");
		float all = 0.f, kept = 0.f;
		int nk = 0;
		for (int k = 0; k < 2000; k++) all += std::sqrt(dot(cards.centre[k], cards.centre[k])) / 2000.f;
		for (size_t t = 0; t < lv[2].idx.size(); t += 6) {
			kept += std::sqrt(dot(cards.centre[cards.card_of_vertex[lv[2].idx[t]]], cards.centre[cards.card_of_vertex[lv[2].idx[t]]]));
			nk++;
		}
		printf("      mean distance from the crown's centre: all cards %.2f m, kept at 12.5 %% %.2f m\n", all, kept / nk);
		CHECK(kept / nk > all * 1.05f, "leaf reduction: inner cards go first, the outline's cards stay longest");
		const int v0 = lv[2].idx[0], v1 = lv[2].idx[1];
		const float before = std::sqrt(dot(vsub(pos[v1], pos[v0]), vsub(pos[v1], pos[v0]))), after = std::sqrt(dot(vsub(lv[2].pos[v1], lv[2].pos[v0]), vsub(lv[2].pos[v1], lv[2].pos[v0])));
		CHECK(std::fabs(after / before - lv[2].grow) < 1e-3f, "leaf reduction: a kept card keeps its shape, grown about its centre");
		const std::vector<LeafLevel> again = reduce_leaves(pos, idx, cards, { 0.125f });
		CHECK(again[0].idx == lv[2].idx, "leaf reduction: generating again keeps the same leaves");
	}

	// Texture rules: Terrain3D's autoshader with any number of textures, written into the control map
	{
		// encoding
		bool enc = true;
		for (int b = 0; b < 32; b++)
			for (int o = 0; o < 32; o++)
				for (int q = 0; q <= 63; q++) {
					const uint16_t r = ctl::rule_encode(b, o, q / 63.f);
					const uint32_t f = ctl::rule_fields(r);
					enc = enc && r != ctl::RULE_NONE && (int)(f >> 27) == b && ctl::overlay(f) == o && !ctl::is_auto(f) && (b == o ? ctl::blend(f) == 0 : std::abs(ctl::blend(f) - q * 255 / 63) <= 1);
				}
		CHECK(enc, "texture rules: rule words round-trip base, overlay and blend (6 bits); never RULE_NONE; base == overlay gets blend 0");

		// the stack
		TextureRuleSet set;
		set.auto_base = 2; set.auto_over = 1; set.auto_slope = 1.f; set.auto_reduction = 0.f;
		auto at = [&](float ny, float h, float shape = 0.f) {
			RuleInput in; in.ny = ny; in.h = h; in.shape = shape;
			in.gx = std::sqrt(std::max(0.f, 1.f / (ny * ny) - 1.f)); // a slope that falls towards -X (faces west)
			return texture_rules_eval(set, in);
		};
		auto base_of = [](uint16_t r) { return (int)(ctl::rule_fields(r) >> 27); };
		auto over_of = [](uint16_t r) { return ctl::overlay(ctl::rule_fields(r)); };
		auto blend_of = [](uint16_t r) { return ctl::blend(ctl::rule_fields(r)); };
		CHECK(base_of(at(1.f, 0.f)) == 1 && blend_of(at(1.f, 0.f)) == 0 && base_of(at(0.5f, 0.f)) == 2, "texture rules: no rules = what the autoshader shows (overlay on flat ground, base on slopes)");
		TextureRule rock; rock.texture = 5; rock.slope_min = 35.f; rock.slope_falloff = 5.f;
		TextureRule snow; snow.texture = 7; snow.height_min = 800.f; snow.height_falloff = 50.f; snow.slope_max = 40.f;
		set.rules = { rock, snow };
		const float steep = std::cos(50.f * 3.14159265f / 180.f), flat = 1.f, mid = std::cos(20.f * 3.14159265f / 180.f);
		CHECK(base_of(at(steep, 0.f)) == 5 && base_of(at(flat, 0.f)) == 1, "texture rules: a slope rule puts rock on steep ground only");
		CHECK(base_of(at(flat, 1000.f)) == 7 && base_of(at(steep, 1000.f)) == 5 && base_of(at(flat, 500.f)) == 1, "texture rules: a height rule puts snow up high, but not on slopes past its slope_max (rock shows there)");
		const uint16_t edge = at(flat, 800.f - 25.f); // halfway into snow's height falloff
		CHECK((base_of(edge) == 7 || over_of(edge) == 7) && blend_of(edge) > 0, "texture rules: soft edges blend two textures");
		set.rules = { snow, rock };
		TextureRule snow_all = snow; snow_all.slope_max = 90.f;
		set.rules = { rock, snow_all };
		CHECK(base_of(at(steep, 1000.f)) == 7, "texture rules: later rules cover earlier ones (snow after rock covers the rock)");
		set.rules = { snow_all, rock };
		CHECK(base_of(at(steep, 1000.f)) == 5, "texture rules: ... and the other way round");
		TextureRule dirt; dirt.texture = 9; dirt.ground_shape = 1; dirt.shape_depth = 0.5f;
		set.rules = { dirt };
		CHECK(base_of(at(flat, 0.f, 1.f)) == 9 && base_of(at(flat, 0.f, -1.f)) == 1, "texture rules: hollows (the ground below its surroundings) get dirt, ridges don't");
		TextureRule west; west.texture = 11; west.facing_amount = 1.f; west.facing_direction = 270.f; // west = -X
		TextureRule east = west; east.facing_direction = 90.f;
		set.rules = { west };
		const bool faces_w = base_of(at(mid, 0.f)) == 11;
		set.rules = { east };
		CHECK(faces_w && base_of(at(mid, 0.f)) != 11 && base_of(at(flat, 0.f)) == 11, "texture rules: facing keeps a rule on slopes that face its direction (flat ground faces every way)");
		TextureRule patchy = rock; patchy.slope_min = 0.f; patchy.noise_amount = 0.6f; patchy.noise_scale = 10.f; patchy.seed = 3;
		set.rules = { patchy };
		int with = 0;
		for (int k = 0; k < 400; k++) {
			RuleInput in; in.x = (float)(k % 20) * 7.f; in.z = (float)(k / 20) * 7.f;
			if (base_of(texture_rules_eval(set, in)) == 5) with++;
		}
		printf("      noise: rock on %d of 400 points\n", with);
		CHECK(with > 40 && with < 360, "texture rules: noise breaks a rule up into patches");
		TextureRule noisy_road = patchy; noisy_road.near_paths = 1; noisy_road.noise_amount = 1.f; // far from any path
		TextureRule noisy_slope = patchy; noisy_slope.slope_min = 20.f; noisy_slope.slope_max = 30.f; noisy_slope.slope_falloff = 3.f; noisy_slope.noise_amount = 1.f;
		set.rules = { noisy_road, noisy_slope };
		int leaked = 0;
		for (int k = 0; k < 400; k++) {
			RuleInput in; in.x = (float)(k % 20) * 7.f; in.z = (float)(k / 20) * 7.f; // flat ground, no path near
			if (base_of(texture_rules_eval(set, in)) == 5 || over_of(texture_rules_eval(set, in)) == 5) leaked++;
		}
		CHECK(leaked == 0, "texture rules: noise never puts a rule where its conditions don't hold (no road near, flat ground for a slope rule)");

		// a whole region: a bowl with a steep rim, 64 x 64 at 1 m
		const int R = 64;
		std::vector<float> hb((size_t)R * R);
		std::vector<uint32_t> cb((size_t)R * R, 1u);
		for (int j = 0; j < R; j++)
			for (int i = 0; i < R; i++) {
				const float d = std::sqrt((float)((i - 32) * (i - 32) + (j - 32) * (j - 32)));
				hb[(size_t)j * R + i] = d < 12.f ? 0.f : std::min(40.f, (d - 12.f) * 3.f); // flat floor, 72 deg walls, flat top
			}
		hb[5] = NAN; // no ground
		TerrainView rv; rv.region_size = R; rv.vertex_spacing = 1.f; rv.add_region(0, 0, hb.data(), cb.data());
		set.rules = { dirt, rock }; // dirt in hollows, rock on steep ground covers it
		set.rules[0].shape_radius = 6.f;
		std::vector<uint16_t> out((size_t)R * R);
		texture_rules_region(rv, 0, 0, set, nullptr, {}, out.data());
		const uint16_t floor_c = out[32 * R + 32], wall = out[32 * R + 32 + 16], top = out[32 * R + 63], toe = out[32 * R + 32 + 10]; // 2 m from the wall: slopes are measured across 2 m
		printf("      bowl: floor %d/%d, toe %d/%d, wall %d/%d, top %d/%d\n", base_of(floor_c), over_of(floor_c), base_of(toe), over_of(toe), base_of(wall), over_of(wall), base_of(top), over_of(top));
		CHECK(base_of(wall) == 5 && base_of(top) == 1 && base_of(toe) == 9 && out[5] == ctl::RULE_NONE, "texture rules: a region: rock on the walls, dirt at the foot of the walls (a hollow), nothing where there is no ground");
		{ // rough rock: a 35 deg slope with +-0.35 m bumps on every vertex, a rule that ends at 35 deg. Slopes measured
			// across 1 m switch it on and off from vertex to vertex (hard-edged specks); across 2 m they don't.
			std::vector<float> hr((size_t)R * R);
			for (int j = 0; j < R; j++)
				for (int i = 0; i < R; i++) {
					uint32_t k = (uint32_t)(j * 64 + i) + 0x9E3779B9u; // integer hash (lowbias32): a random bump per vertex
					k ^= k >> 16; k *= 0x7feb352du; k ^= k >> 15; k *= 0x846ca68bu; k ^= k >> 16;
					hr[(size_t)j * R + i] = (float)i * std::tan(35.f * 3.14159265f / 180.f) + 0.35f * ((float)(k >> 8) / 16777216.f * 2.f - 1.f);
				}
			TerrainView rr; rr.region_size = R; rr.vertex_spacing = 1.f; rr.add_region(0, 0, hr.data(), cb.data());
			TextureRuleSet ss; TextureRule sn; sn.texture = 10; sn.slope_max = 35.f; sn.slope_falloff = 6.f; ss.rules = { sn };
			std::vector<uint16_t> o2((size_t)R * R);
			texture_rules_region(rr, 0, 0, ss, nullptr, {}, o2.data());
			auto snow_share = [](uint16_t w) {
				const uint32_t f = ctl::rule_fields(w);
				const float bl = (float)((f >> 14) & 255u) / 255.f;
				return ((f >> 27) == 10u ? 1.f - bl : 0.f) + (((f >> 22) & 31u) == 10u ? bl : 0.f);
			};
			int jumps_new = 0, jumps_old = 0, pairs = 0;
			for (int j = 4; j < R - 4; j++)
				for (int i = 4; i < R - 5; i++) {
					pairs++;
					if (std::fabs(snow_share(o2[(size_t)j * R + i]) - snow_share(o2[(size_t)j * R + i + 1])) > 0.5f) jumps_new++;
					auto old_w = [&](int a) { // the 1 m central difference this used before
						RuleInput in; in.x = (float)a; in.z = (float)j; in.h = hr[(size_t)j * R + a];
						in.gx = (hr[(size_t)j * R + a + 1] - hr[(size_t)j * R + a - 1]) / 2.f;
						in.gz = (hr[(size_t)(j + 1) * R + a] - hr[(size_t)(j - 1) * R + a]) / 2.f;
						in.ny = 1.f / std::sqrt(1.f + in.gx * in.gx + in.gz * in.gz);
						return snow_share(texture_rules_eval(ss, in));
					};
					if (std::fabs(old_w(i) - old_w(i + 1)) > 0.5f) jumps_old++;
				}
			printf("      rough rock: neighbours jumping by more than half a texture: %d of %d with 1 m slopes, %d with 2 m slopes\n", jumps_old, pairs, jumps_new);
			CHECK(jumps_new * 4 < jumps_old && jumps_new * 50 < pairs, "texture rules: slopes across 2 m: rough rock doesn't switch a slope rule on and off from vertex to vertex");
		}
		std::vector<std::shared_ptr<const Mask>> keep;
		{
			auto m = std::make_shared<Mask>(); m->x0 = 0.f; m->z0 = 0.f; m->res = 1.f; m->w = 16; m->h = 16; m->v.assign(256, 255);
			keep.push_back(m);
		}
		texture_rules_region(rv, 0, 0, set, nullptr, keep, out.data());
		CHECK(out[8 * R + 8] == ctl::RULE_NONE && out[32 * R + 48] != ctl::RULE_NONE, "texture rules: protect areas keep the ground as it is");
		// near paths: a road along z = 10
		PathField pf;
		{
			PathDef road;
			for (int k = 0; k <= 8; k++) { PathSample q; q.x = k * 8.f; q.z = 10.f; q.y = 0.f; q.hw = 2.f; road.s.push_back(q); }
			pf.paths.push_back(road);
			pf.build();
		}
		TextureRule gravel; gravel.texture = 13; gravel.near_paths = 1; gravel.path_distance = 3.f; gravel.path_falloff = 1.f;
		TextureRule wet = gravel; wet.texture = 14; wet.path_kind = 2; // rivers only: none here
		set.rules = { gravel, wet };
		texture_rules_region(rv, 0, 0, set, &pf, {}, out.data());
		CHECK(base_of(out[13 * R + 20]) == 13 && base_of(out[20 * R + 20]) != 13 && base_of(out[10 * R + 20]) != 14, "texture rules: near paths: gravel within 3 m of the road's edge, nothing past it; a rivers-only rule ignores roads");

		// the record in the control map
		PaintStore ps;
		std::vector<uint32_t> cur(1024, ctl::AUTO_BIT | (6u << 27)); // autoshaded (hidden fields: base 6)
		cur[1] = (4u << 27) | (4u << 22); // painted by hand before the rules
		cur[2] |= 1u << 2; // a hole flag on an autoshaded pixel
		std::vector<uint16_t> rw(1024, ctl::rule_encode(3, 8, 0.4f));
		const std::vector<uint32_t> before = cur;
		ps.apply_cell(0, 0, cur.data(), nullptr, nullptr, nullptr, nullptr, nullptr, rw.data());
		CHECK(!ctl::is_auto(cur[0]) && ctl::rule_holds(cur[0], rw[0]) && cur[1] == before[1] && (cur[2] & (1u << 2)) && ps.cells.empty() && ps.rule_cells.size() == 1,
				"texture rules: written on autoshaded pixels only (hand-painted ones and other flags stay); no paint record for them");
		std::vector<uint32_t> reg = cur;
		ps.restore_into_region(0, 0, 32, reg.data());
		CHECK(ctl::is_auto(reg[0]) && reg[1] == before[1] && (reg[2] & (1u << 2)), "texture rules: the start terrain (rules taken out) is autoshaded again");
		cur[3] = (9u << 27) | (9u << 22); // you paint a rule pixel by hand
		std::vector<uint16_t> rw2(1024, ctl::rule_encode(5, 8, 0.2f)); // the rules change
		ps.apply_cell(0, 0, cur.data(), nullptr, nullptr, nullptr, nullptr, nullptr, rw2.data());
		CHECK(ctl::rule_holds(cur[0], rw2[0]) && cur[3] == ((9u << 27) | (9u << 22)), "texture rules: changed rules rewrite their pixels; a rule pixel you painted by hand stays yours");
		cur[3] |= ctl::AUTO_BIT; // ... until you paint the autoshader back on it
		ps.apply_cell(0, 0, cur.data(), nullptr, nullptr, nullptr, nullptr, nullptr, rw2.data());
		CHECK(ctl::rule_holds(cur[3], rw2[3]), "texture rules: the autoshader brush gives a pixel back to the rules");
		// paint on top of a rule pixel, then taken away
		std::vector<int> tx(1024, -1); std::vector<float> bl(1024, 0.f); tx[0] = 12; bl[0] = 1.f;
		ps.apply_cell(0, 0, cur.data(), tx.data(), bl.data(), nullptr, nullptr, nullptr, rw2.data());
		const bool on_top = ctl::overlay(cur[0]) == 12 && (cur[0] >> 27) == 5 && ctl::is_auto(ps.find(0, 0)->orig[0]);
		ps.apply_cell(0, 0, cur.data(), nullptr, nullptr, nullptr, nullptr, nullptr, rw2.data());
		CHECK(on_top && ctl::rule_holds(cur[0], rw2[0]) && ps.cells.empty(), "texture rules: paint goes on top of the rule texture; its original is your autoshaded word; removing the paint leaves the rule");
		// the files
		PaintStore back;
		const bool okr = PaintStore::parse_rules(ps.serialize_rules(), back) && back.rule_cells.size() == 1 && back.rule_cells.begin()->second.w == ps.rule_cells.begin()->second.w;
		std::vector<uint32_t> other(1024, 0u);
		ps.apply_cell(1, 0, other.data(), tx.data(), bl.data());
		PaintStore all;
		const bool oka = PaintStore::parse_all(ps.serialize_all(), all) && all.cells.size() == 1 && all.rule_cells.size() == 1;
		CHECK(okr && oka, "texture rules: rule record and paint + rules (undo of Bake) round trip");
		// rules taken away: back to the autoshader
		std::vector<uint32_t> c0 = cur;
		ps.apply_cell(0, 0, c0.data(), nullptr, nullptr);
		bool back_auto = true;
		for (int k = 0; k < 1024; k++)
			if (k != 1) back_auto = back_auto && ctl::is_auto(c0[k]);
		CHECK(back_auto && c0[1] == before[1] && (c0[2] & (1u << 2)) && !ps.find_rule(0, 0), "texture rules: removing the rules gives every rule pixel back to the autoshader, and forgets them");
	}

	{ // layer cache keys and texture rules: the heights-and-holes hash ignores the texture fields (what rules rewrite)
		const int R = 64;
		std::vector<float> hb(R * R, 3.f);
		std::vector<uint32_t> cb(R * R, ctl::AUTO_BIT);
		TerrainView tv; tv.region_size = R; tv.vertex_spacing = 1.f; tv.add_region(0, 0, hb.data(), cb.data());
		const uint64_t g0 = hash_terrain(tv, false), f0 = hash_terrain(tv, true);
		{
			TerrainView known = tv;
			const size_t hn = (size_t)tv.region_size * tv.region_size;
			for (auto &kv : known.regions) {
				kv.second.height_hash = region_height_hash(kv.second.height, hn);
				kv.second.hole_hash = region_hole_hash(kv.second.control, hn);
				kv.second.control_hash = region_control_hash(kv.second.control, hn);
			}
			CHECK(hash_terrain(known, false) == g0 && hash_terrain(known, true) == f0, "hash_terrain: regions that carry their hashes give the same key");
		}
		for (uint32_t &w : cb) w = ctl::rule_apply(w, ctl::rule_encode(5, 9, 0.4f)) | ctl::AUTO_BIT; // a rule taken back out
		const uint64_t g1 = hash_terrain(tv, false), f1 = hash_terrain(tv, true);
		cb[100] |= 4u; // a hole
		const uint64_t g2 = hash_terrain(tv, false);
		cb[100] &= ~4u;
		hb[7] = 4.f; // a height
		const uint64_t g3 = hash_terrain(tv, false);
		CHECK(g0 == g1 && f0 != f1, "cache keys: texture fields change only the texture hash (rule edits keep layers without texture filters cached)");
		CHECK(g2 != g1 && g3 != g1 && g3 != g2, "cache keys: holes and heights still change the heights-and-holes hash");
	}

	{ // texture rule masks: where a rule shows (after the rules below it cover it) and how layers use it
		TextureRuleSet set;
		TextureRule low; low.texture = 3; low.height_max = 10.f; low.height_falloff = 0.f; low.group = 0; // below 10 m
		TextureRule cover; cover.texture = 7; cover.strength = 0.5f; cover.group = 1; // everywhere, half strength, on top
		set.rules = { low, cover };
		set.groups = 2;
		float gw[2];
		RuleInput in; in.h = 5.f;
		texture_rules_stack(set, in, [](const TextureRule &) { return 0.f; }, gw);
		RuleInput hi; hi.h = 20.f;
		float gh[2];
		texture_rules_stack(set, hi, [](const TextureRule &) { return 0.f; }, gh);
		printf("      shows: low ground %.2f / %.2f, high ground %.2f / %.2f\n", gw[0], gw[1], gh[0], gh[1]);
		CHECK(std::fabs(gw[0] - 0.5f) < 1e-4f && std::fabs(gw[1] - 0.5f) < 1e-4f && gh[0] == 0.f && std::fabs(gh[1] - 0.5f) < 1e-4f,
				"rule masks: a rule shows by its weight less what the rules after it cover (0.5 under a half-strength rule)");
		const uint16_t plain = texture_rules_stack(set, in, [](const TextureRule &) { return 0.f; });
		const uint16_t with = texture_rules_stack(set, in, [](const TextureRule &) { return 0.f; }, gw);
		CHECK(plain == with, "rule masks: working out the masks doesn't change the rule words");

		// a 64 x 64 region: left half at 0 m, right half at 20 m; mask maps from texture_rules_region
		const int R = 64;
		std::vector<float> hb((size_t)R * R);
		std::vector<uint32_t> cb((size_t)R * R, ctl::AUTO_BIT);
		for (int j = 0; j < R; j++)
			for (int i = 0; i < R; i++) hb[(size_t)j * R + i] = i < 32 ? 0.f : 20.f;
		TerrainView rv; rv.region_size = R; rv.vertex_spacing = 1.f; rv.add_region(0, 0, hb.data(), cb.data());
		set.rules = { low };
		set.rules[0].strength = 1.f;
		set.groups = 1;
		std::vector<uint16_t> words((size_t)R * R), words2((size_t)R * R);
		auto mask = std::make_shared<std::vector<uint8_t>>((size_t)R * R);
		texture_rules_region(rv, 0, 0, set, nullptr, {}, words.data(), mask->data());
		texture_rules_region(rv, 0, 0, set, nullptr, {}, words2.data());
		CHECK((*mask)[10 * R + 5] == 255 && (*mask)[10 * R + 60] == 0 && words == words2, "rule masks: region map is 255 where the rule shows, 0 where it doesn't; words unchanged");
		auto view = std::make_shared<RuleMaskView>();
		view->region_size = R; view->vertex_spacing = 1.f; view->groups = 1;
		view->regions[TerrainView::key(0, 0)] = mask;

		Scene sc; sc.terrain = &rv;
		LayerParams L; L.name = "flowers"; L.seed = 5; L.density = 0.5f; L.footprint = 0.1f; L.mesh_ids = { 0 };
		auto count = [&](const std::vector<RuleMaskRef> &p_masks, const std::shared_ptr<const RuleMaskView> &p_view, int &r_left, int &r_right) {
			Scene s2 = sc;
			s2.rule_masks = p_view;
			LayerParams l2 = L;
			l2.rule_masks = p_masks;
			s2.layers = { l2 };
			r_left = r_right = 0;
			CellGenerator g(s2);
			for (int cz = 0; cz < 2; cz++)
				for (int cx = 0; cx < 2; cx++) {
					const CellResult res = g.generate(cx, cz);
					for (const Instance &it : res.per_layer[0]) {
						if (it.gx < 31.f) r_left++;
						else if (it.gx > 33.f) r_right++;
					}
				}
		};
		int nl, nr, ol, orr, xl, xr, ml, mr, el, er;
		count({}, view, nl, nr);
		count({ { 0, false, 0.f } }, view, ol, orr);
		count({ { 0, true, 0.f } }, view, xl, xr);
		count({ { -1, false, 0.f } }, view, ml, mr);
		count({ { 0, false, 0.f } }, nullptr, el, er);
		printf("      none %d/%d, only %d/%d, never %d/%d, missing rule %d/%d, no maps %d/%d (left / right)\n", nl, nr, ol, orr, xl, xr, ml, mr, el, er);
		CHECK(nl > 100 && nr > 100 && ol == nl && orr == 0 && xl == 0 && xr == nr, "rule masks: Only here keeps exactly the instances where the rule shows, Never here exactly the others");
		CHECK(ml + mr == 0 && el + er == 0, "rule masks: an Only mask naming no rule (or with no maps) places nothing");
		// soft: half strength -> about half the density; min_weight above it -> nothing
		std::fill(mask->begin(), mask->end(), (uint8_t)128);
		int hl, hr, cl, cr;
		count({ { 0, false, 0.f } }, view, hl, hr);
		count({ { 0, false, 0.6f } }, view, cl, cr);
		const float frac = (float)(hl + hr) / (float)(nl + nr);
		printf("      at half weight: %d of %d (%.2f), min_weight 0.6: %d\n", hl + hr, nl + nr, frac, cl + cr);
		CHECK(frac > 0.4f && frac < 0.6f && cl + cr == 0, "rule masks: density follows the mask (half weight, about half), below min_weight nothing");
		// several: Only A or B, minus Never C
		view->groups = 3;
		auto m3 = std::make_shared<std::vector<uint8_t>>((size_t)R * R * 3, (uint8_t)0);
		for (int j = 0; j < R; j++)
			for (int i = 0; i < R; i++) {
				uint8_t *m = &(*m3)[((size_t)j * R + i) * 3];
				m[0] = i < 16 ? 255 : 0; // A: x < 16
				m[1] = i >= 48 ? 255 : 0; // B: x >= 48
				m[2] = j < 32 ? 255 : 0; // C: z < 32
			}
		view->regions[TerrainView::key(0, 0)] = m3;
		Scene s3 = sc; s3.rule_masks = view;
		LayerParams l3 = L; l3.rule_masks = { { 0, false, 0.f }, { 1, false, 0.f }, { 2, true, 0.f } };
		s3.layers = { l3 };
		int bad = 0, good = 0;
		CellGenerator g3(s3);
		for (int cz = 0; cz < 2; cz++)
			for (int cx = 0; cx < 2; cx++) {
				const CellResult res = g3.generate(cx, cz);
				for (const Instance &it : res.per_layer[0]) {
					const bool in_ab = it.gx < 15.f || it.gx > 49.f, in_c = it.gz < 33.f;
					const bool edge = (it.gx > 15.f && it.gx < 17.f) || (it.gx > 47.f && it.gx < 49.f) || (it.gz > 31.f && it.gz < 33.f);
					if (edge) continue;
					if (in_ab && !in_c) good++; else bad++;
				}
			}
		printf("      Only A or B, Never C: %d placed inside, %d outside\n", good, bad);
		CHECK(good > 50 && bad == 0, "rule masks: several masks: the layer goes where any Only mask shows, minus every Never mask");
	}

	{ // live texture rules: what the editor's shader gets matches what the bake uses
		// noise: 32-bit only (the shader repeats it), same seed same pattern, in 0..1, about half above 0.5
		bool same = true, in01 = true;
		int above = 0;
		for (int k = 0; k < 2000; k++) {
			const float x = (float)(k % 50) * 0.37f - 9.f, z = (float)(k / 50) * 0.53f - 11.f; // negative coordinates too
			const float a = rule_fbm(1234u, x, z), b = rule_fbm(1234u, x, z);
			same = same && a == b;
			in01 = in01 && a >= 0.f && a <= 1.f;
			above += a > 0.5f;
		}
		CHECK(same && in01 && above > 600 && above < 1400, "live rules: rule noise is repeatable, in 0..1 and balanced (32-bit hash the shader repeats)");
		CHECK(rule_hash32(0u) == 0u && rule_hash32(1u) != rule_hash32(2u) && rule_hash32((uint32_t)-1) != 0u, "live rules: lowbias32 hash basics (negative cell coordinates hash as their bit pattern)");
		// encodings
		float worst_g = 0.f, worst_d = 0.f, worst_s = 0.f;
		for (int k = 0; k <= 100; k++) {
			const float g = -3.f + 0.06f * k, d = 0.5f * k, sh = -8.f + 0.16f * k;
			worst_g = std::max(worst_g, std::fabs(live::dec_signed(live::enc_signed(g, live::GRAD_MAX), live::GRAD_MAX) - g) / std::max(0.05f, std::fabs(g)));
			worst_d = std::max(worst_d, std::fabs(live::dec_dist(live::enc_dist(d)) - d));
			worst_s = std::max(worst_s, std::fabs(live::dec_signed(live::enc_signed(sh, live::SHAPE_MAX), live::SHAPE_MAX) - sh));
		}
		printf("      encodings: gradient worst %.1f %% (or 0.05 abs), distance worst %.2f m (0..50 m), shape worst %.2f m (+-8 m)\n", worst_g * 100.f, worst_d, worst_s);
		CHECK(worst_g < 0.1f && worst_d < 0.6f && worst_s < 0.3f && live::dec_dist(255) > 1e29f, "live rules: map encodings round-trip closely; 255 = far from any path");
		// the fields' gradient is the bake's 2 m gradient (texel (i, j) = vertex (2i + 1, 2j + 1))
		const int R = 64;
		std::vector<float> hb((size_t)R * R);
		for (int j = 0; j < R; j++)
			for (int i = 0; i < R; i++) hb[(size_t)j * R + i] = 0.4f * i + 0.1f * j + 2.f * std::sin(i * 0.2f) * std::cos(j * 0.15f);
		TerrainView tv; tv.region_size = R; tv.vertex_spacing = 1.f; tv.add_region(0, 0, hb.data(), nullptr);
		std::vector<uint8_t> f((size_t)(R / 2) * (R / 2) * 4), sh((size_t)(R / 2) * (R / 2) * 4);
		rule_fields_region(tv, 0, 0, { 8.f }, nullptr, 0.f, f.data(), sh.data());
		RuleGround g; g.build(tv, 0, 0, 8.f, true);
		float err_g = 0.f, err_s = 0.f;
		for (int j = 2; j < R / 2 - 2; j++)
			for (int i = 2; i < R / 2 - 2; i++) {
				const int vi = 2 * i + 1, vj = 2 * j + 1;
				float gx, gz;
				g.gradient(vi, vj, g.H(vi, vj), gx, gz);
				const uint8_t *t = &f[((size_t)j * (R / 2) + i) * 4];
				err_g = std::max(err_g, std::fabs(live::dec_signed(t[0], live::GRAD_MAX) - gx) + std::fabs(live::dec_signed(t[1], live::GRAD_MAX) - gz));
				err_s = std::max(err_s, std::fabs(live::dec_signed(sh[((size_t)j * (R / 2) + i) * 4], live::SHAPE_MAX) - g.shape(vi, vj, g.H(vi, vj), 8.f)));
			}
		printf("      fields vs the bake's ground: gradient %.3f, shape %.3f m worst\n", err_g, err_s);
		CHECK(err_g < 0.03f && err_s < 0.1f && f[2] == 255 && f[3] == 255, "live rules: field maps hold the bake's 2 m gradient and hollow depth (no paths: far)");
		// where the live view may draw: autoshaded pixels (not in protect areas, not holes) and pixels the bake wrote
		std::vector<uint32_t> ctrl(16, ctl::AUTO_BIT);
		std::vector<uint16_t> rules(16, ctl::RULE_NONE);
		std::vector<float> hh(16, 1.f);
		const uint16_t rw = ctl::rule_encode(5, 9, 0.3f);
		ctrl[1] = ctl::rule_apply(0u, rw); rules[1] = rw; // the bake wrote it
		ctrl[2] = ctl::rule_apply(0u, ctl::rule_encode(7, 7, 0.f)); rules[2] = rw; // painted over since
		ctrl[3] = 12u << 27; // painted by hand
		ctrl[4] |= 4u; // a hole
		hh[5] = NAN; // no ground
		std::vector<uint8_t> out(16);
		rule_live_mask(ctrl.data(), rules.data(), hh.data(), 4, 0, 0, 1.f, [](float x, float) { return x >= 3.f ? 1.f : 0.f; }, out.data());
		CHECK(out[0] == 255 && out[1] == 255 && out[2] == 0 && out[3] == 0 && out[4] == 0 && out[5] == 0 && out[7] == 0 && out[6] == 255,
				"live rules: they draw on autoshaded and baked pixels, not on paint, holes, missing ground or protect areas");
	}

	// ---- meshes bent along a path (path_mesh.h)
	{
		using namespace sc::bent;
		// a closed box 4 m long (x), 1 m high, 0.2 m thick, with UV.x = x / 4 as extra
		Surf box;
		box.stride = 1;
		auto quad = [&](std::array<float, 3> a, std::array<float, 3> b, std::array<float, 3> c, std::array<float, 3> d, std::array<float, 3> n) {
			const int at = box.count();
			for (const auto &v : { a, b, c, d }) {
				box.pos.insert(box.pos.end(), v.begin(), v.end());
				box.nrm.insert(box.nrm.end(), n.begin(), n.end());
				box.extra.push_back(v[0] / 4.f);
			}
			for (int i : { 0, 1, 2, 0, 2, 3 }) box.idx.push_back(at + i);
		};
		const float X = 4.f, Y = 1.f, Z = 0.1f; // (counter-clockwise seen from outside)
		quad({ 0, 0, Z }, { X, 0, Z }, { X, Y, Z }, { 0, Y, Z }, { 0, 0, 1 });
		quad({ X, 0, -Z }, { 0, 0, -Z }, { 0, Y, -Z }, { X, Y, -Z }, { 0, 0, -1 });
		quad({ 0, Y, Z }, { X, Y, Z }, { X, Y, -Z }, { 0, Y, -Z }, { 0, 1, 0 });
		quad({ 0, 0, -Z }, { X, 0, -Z }, { X, 0, Z }, { 0, 0, Z }, { 0, -1, 0 });
		quad({ X, 0, Z }, { X, 0, -Z }, { X, Y, -Z }, { X, Y, Z }, { 1, 0, 0 });
		quad({ 0, 0, -Z }, { 0, 0, Z }, { 0, Y, Z }, { 0, Y, -Z }, { -1, 0, 0 });
		auto volume = [](const Surf &m) { // > 0 and exact only when nothing is missing, doubled or turned over
			double v = 0;
			for (size_t i = 0; i + 2 < m.idx.size(); i += 3) {
				const float *a = &m.pos[(size_t)m.idx[i] * 3], *b = &m.pos[(size_t)m.idx[i + 1] * 3], *c = &m.pos[(size_t)m.idx[i + 2] * 3];
				v += (double)a[0] * (b[1] * c[2] - b[2] * c[1]) + (double)a[1] * (b[2] * c[0] - b[0] * c[2]) + (double)a[2] * (b[0] * c[1] - b[1] * c[0]);
			}
			return v / 6.0;
		};
		auto normals_agree = [](const Surf &m) { // every normal within about 25 degrees of its triangle's face
			for (size_t i = 0; i + 2 < m.idx.size(); i += 3) {
				const float *a = &m.pos[(size_t)m.idx[i] * 3], *b = &m.pos[(size_t)m.idx[i + 1] * 3], *c = &m.pos[(size_t)m.idx[i + 2] * 3];
				const double ux = b[0] - a[0], uy = b[1] - a[1], uz = b[2] - a[2], wx = c[0] - a[0], wy = c[1] - a[1], wz = c[2] - a[2];
				const double nx = uy * wz - uz * wy, ny = uz * wx - ux * wz, nz = ux * wy - uy * wx, nl = std::sqrt(nx * nx + ny * ny + nz * nz);
				if (nl < 1e-7) continue;
				for (int k = 0; k < 3; k++) {
					const float *n = &m.nrm[(size_t)m.idx[i + k] * 3];
					if ((n[0] * nx + n[1] * ny + n[2] * nz) / nl < 0.9) return false;
				}
			}
			return true;
		};
		auto run = [&](const Line &l, double p_piece, bool p_stretch, bool p_level) {
			Surf out;
			out.stride = 1;
			const Fit f = fit_pieces(l.length(), p_piece, p_stretch);
			for (int i = 0; i < f.count; i++) {
				Piece c;
				c.from = i * f.length;
				c.length = f.length;
				c.size = 4.f;
				c.level = p_level;
				bend(box, l, c, out);
			}
			return out;
		};
		const Surf straight = run(make_line({ { 0, 0, 0 }, { 0, 9, 0 } }, 0.1), 4.0, true, false);
		float zmax = 0.f;
		for (int i = 0; i < straight.count(); i++) zmax = std::max(zmax, straight.pos[(size_t)i * 3 + 2]);
		CHECK(straight.idx.size() == 2 * box.idx.size() && std::fabs(zmax - 9.f) < 1e-4f && std::fabs(volume(straight) - 9 * 0.2) < 1e-4,
				"bent meshes: 4 m pieces on 9 m: two, stretched to end exactly at the end, with no extra triangles on a straight");
		const Fit loose = fit_pieces(10.0, 4.0, false);
		CHECK(loose.count == 2 && loose.length == 4.0 && fit_pieces(1.0, 4.0, true).count == 1 && fit_pieces(1.0, 4.0, false).count == 0 && fit_pieces(12.0, 4.0, false).count == 3,
				"bent meshes: without stretching the pieces keep their length and only whole ones are placed");
		// a quarter circle of radius 10 up a 20 % slope: the wall's middle stays on the circle although the box has no vertices there
		std::vector<Pt> q;
		for (int i = 0; i <= 200; i++) {
			const double a = 1.5707963 * i / 200;
			q.push_back({ 10 * std::cos(a), 10 * std::sin(a), (float)(10 * a * 0.2) });
		}
		const Line ql = make_line(simplify(q, 0.02, true), 0.1);
		const Surf curved = run(ql, 4.0, true, false);
		double off = 0.0, base = 0.0;
		for (int i = 0; i < curved.count(); i++) {
			const double r = std::hypot(curved.pos[(size_t)i * 3], curved.pos[(size_t)i * 3 + 2]);
			const double a = std::atan2(curved.pos[(size_t)i * 3 + 2], curved.pos[(size_t)i * 3]);
			const float *n = &curved.nrm[(size_t)i * 3];
			const double out_n = n[0] * std::cos(a) + n[2] * std::sin(a); // (cuts of a face's diagonal lie inside the face)
			if (std::fabs(out_n) > 0.9) off = std::max(off, std::fabs(r - 10.0 - (out_n > 0 ? 0.1 : -0.1)));
			const double h = curved.pos[(size_t)i * 3 + 1] - 2.0 * a;
			if (std::fabs(n[1]) > 0.9) base = std::max(base, std::fabs(h - (n[1] > 0 ? 1.0 : 0.0)));
		}
		printf("      %d line points, faces %.3f m off the circle, %.3f m off the slope\n", (int)ql.p.size(), off, base);
		CHECK(off < 0.025 && base < 0.04, "bent meshes: a box bends along a curve and a slope (cut where the line bends)");
		CHECK(std::fabs(volume(curved) - ql.length() * 0.2) < 2e-3 && normals_agree(curved), "bent meshes: nothing missing, doubled or inside out after cutting; normals follow the bend");
		bool uv_ok = true;
		for (float u : curved.extra) uv_ok = uv_ok && u >= -1e-4f && u <= 1.0001f;
		CHECK(uv_ok, "bent meshes: UVs at the cuts are interpolated");
		// a right-angled corner in the middle of a piece
		const Surf corner = run(make_line({ { 0, 0, 0 }, { 6, 0, 0 }, { 6, 6, 0 } }, 0.1), 4.0, true, false);
		CHECK(std::fabs(volume(corner) - 12 * 0.2) < 1e-3 && normals_agree(corner), "bent meshes: a sharp corner is mitred at full thickness, and joints away from it stay square");
		// level pieces ignore the line's heights
		const Surf lev = run(ql, 4.0, true, true);
		float ymin = 9.f, ymax = -9.f;
		for (int i = 0; i < lev.count(); i++) {
			ymin = std::min(ymin, lev.pos[(size_t)i * 3 + 1]);
			ymax = std::max(ymax, lev.pos[(size_t)i * 3 + 1]);
		}
		CHECK(std::fabs(ymin) < 1e-5f && std::fabs(ymax - 1.f) < 1e-5f, "bent meshes: level pieces stay level on a slope");
		// offset lines: 3 m to either side of a right-angled corner
		std::vector<Pt> cl;
		for (int i = 0; i <= 40; i++) cl.push_back({ i * 0.5, 0, 0 });
		for (int i = 1; i <= 40; i++) cl.push_back({ 20, i * 0.5, 0 });
		auto dist = [&](const std::vector<Pt> &p_l) { // the nearest the offset line comes to the centre line
			double m = 1e9;
			for (const Pt &a : p_l)
				for (const Pt &b : cl) m = std::min(m, std::hypot(a.x - b.x, a.z - b.z));
			return m;
		};
		const std::vector<Pt> in = offset_line(cl, std::vector<float>(cl.size(), -3.f)), out = offset_line(cl, std::vector<float>(cl.size(), 3.f));
		printf("      corner: inner line %.2f m long, %.2f m away; outer %.2f m long, %.2f m away\n", arc(in).back(), dist(in), arc(out).back(), dist(out));
		CHECK(std::fabs(arc(in).back() - 34.0) < 0.05 && dist(in) > 2.95, "bent meshes: the inner line of a tight bend has no loop and keeps its distance");
		CHECK(std::fabs(arc(out).back() - (40.0 + 4.712)) < 0.05 && dist(out) > 2.95, "bent meshes: the outer line goes round the corner, not across it");
		CHECK(in.front().z > 2.9 && out.front().z < -2.9, "bent meshes: + is left of the path's direction, as for layers along a path");
		// corners: a right angle between two samples, and a wide bend
		std::vector<Pt> chop;
		for (int i = 0; i <= 20; i++) chop.push_back({ i * 0.5 + 0.2, 0, 0 }); // the corner itself is at x = 10.45
		for (int i = 0; i <= 20; i++) chop.push_back({ 10.45, 0.25 + i * 0.5, 0 });
		std::vector<float> dl(chop.size(), 3.f), dr(chop.size(), -3.f);
		std::vector<Pt> sl = chop, sr = chop;
		sharpen_corners(sl, dl, 0.7, 0.75);
		sharpen_corners(sr, dr, 0.7, 0.75);
		auto corners_of = [](const std::vector<Pt> &p_l) {
			std::vector<Pt> o;
			for (const Pt &a : p_l)
				if (a.corner) o.push_back(a);
			return o;
		};
		const std::vector<Pt> c0 = corners_of(sl), cL = corners_of(simplify(densify(offset_line(sl, dl), 0.25), 0.02, true)), cR = corners_of(simplify(densify(offset_line(sr, dr), 0.25), 0.02, true));
		CHECK(c0.size() == 1 && std::fabs(c0[0].x - 10.45) < 1e-6 && std::fabs(c0[0].z) < 1e-6 && sl.size() == dl.size(), "path pieces: a corner chopped by the sampling is put back where the lines meet");
		CHECK(cL.size() == 1 && std::hypot(cL[0].x - 13.45, cL[0].z + 3.0) < 0.01 && cR.size() == 1 && std::hypot(cR[0].x - 7.45, cR[0].z - 3.0) < 0.01,
				"path pieces: beside the path, the corner is where both sides' lines meet, outside and inside");
		std::vector<Pt> wide;
		for (int i = 0; i <= 60; i++) wide.push_back({ 5 * std::sin(i * 0.05), 5 - 5 * std::cos(i * 0.05), 0 });
		std::vector<float> dw(wide.size(), 0.f);
		sharpen_corners(wide, dw, 0.7, 0.75);
		CHECK(corners_of(wide).empty() && wide.size() == 61, "path pieces: a bend of 5 m radius is no corner");
		// layout: post 0.2 between panels of 3, on 20 m with a corner at 8
		auto gapless = [](const std::vector<Placed> &p, double p_to) {
			double at = 0.0;
			for (const Placed &q : p) {
				if (std::fabs(q.from - at) > 1e-6 || !(q.length > 0.0)) return false;
				at = q.from + q.length;
			}
			return std::fabs(at - p_to) < 1e-6;
		};
		auto order = [](const std::vector<Placed> &p) {
			std::string o;
			for (const Placed &q : p) o += (char)('0' + q.id);
			return o;
		};
		const Item panel{ 1, 3.0, true }, gate{ 2, 2.0, false }, post{ 3, 0.2, false }, tower{ 4, 1.0, false };
		Set fence;
		fence.middle = { panel };
		fence.between = fence.start = fence.end = fence.corner = post;
		const std::vector<Placed> fp = layout(20.0, { 8.0 }, fence, true);
		bool posts = true;
		for (const Placed &q : fp) posts = posts && (q.id != 3 || q.length == 0.2);
		CHECK(gapless(fp, 20.0) && posts && order(fp) == "3131313131313", "path pieces: post, panel, post: no gaps, no double posts at the corner or the ends, posts keep their size");
		bool at_corner = false;
		for (const Placed &q : fp) at_corner = at_corner || (q.role == 4 && std::fabs(q.from + 0.5 * q.length - 8.0) < 1e-9);
		CHECK(at_corner, "path pieces: the corner piece is centred on the corner");
		Set wall;
		wall.middle = { panel, panel, gate };
		wall.start = wall.end = tower;
		const std::vector<Placed> wp = layout(26.0, {}, wall, true);
		bool gates = true;
		for (const Placed &q : wp) gates = gates && (q.id != 2 || q.length == 2.0);
		CHECK(gapless(wp, 26.0) && gates && order(wp) == "41121121124", "path pieces: middles come in turn, and one that keeps its shape is not stretched");
		const std::vector<Placed> np = layout(12.0, {}, wall, false);
		CHECK(order(np) == "41124" && np[1].length == 3.0 && np.back().from == 9.0, "path pieces: without stretching, the end piece follows the last middle that fits");
		CHECK(order(layout(1.5, { 0.7 }, wall, true)) == "41" && layout(0.5, {}, wall, true).size() == 1 && layout(20.0, { 5.0, 5.4 }, { {}, {}, {}, {}, tower }, true).size() == 1,
				"path pieces: on a path too short for all of them the end, then the start is left out; corners that overlap count once");
		bool as_before = true; // one mesh without pieces: the same count and lengths as fit_pieces
		for (int i = 1; i < 400; i++) {
			const double L = i * 0.173;
			for (bool st : { true, false }) {
				const Fit f = fit_pieces(L, 3.7, st);
				const std::vector<Placed> p = layout(L, {}, { { { 0, 3.7, true } }, {}, {}, {}, {} }, st);
				as_before = as_before && (int)p.size() == f.count && (p.empty() || std::fabs(p.back().from + p.back().length - f.count * f.length) < 1e-9);
			}
		}
		CHECK(as_before, "path pieces: a single mesh is laid out as before");
		// a piece placed unbent, and one mirrored
		Surf one, two;
		one.stride = two.stride = 1;
		Piece c;
		c.length = c.size = 4.f;
		c.y = 5.f;
		place(box, c, 10.0, 20.0, 0.0, 1.0, one); // its length along +z
		place(mirrored(box, 0.f, 4.f), c, 10.0, 20.0, 0.0, 1.0, two);
		float lo[3] = { 99, 99, 99 }, hi[3] = { -99, -99, -99 };
		for (int i = 0; i < one.count(); i++)
			for (int k = 0; k < 3; k++) {
				lo[k] = std::min(lo[k], one.pos[(size_t)i * 3 + k]);
				hi[k] = std::max(hi[k], one.pos[(size_t)i * 3 + k]);
			}
		CHECK(std::fabs(lo[0] - 9.9f) < 1e-4f && std::fabs(hi[0] - 10.1f) < 1e-4f && lo[1] == 5.f && hi[1] == 6.f && std::fabs(lo[2] - 18.f) < 1e-4f && std::fabs(hi[2] - 22.f) < 1e-4f && normals_agree(one) && std::fabs(volume(one) - 0.8) < 1e-4,
				"path pieces: a piece that keeps its shape stands centred on its spot, along the line");
		CHECK(normals_agree(two) && std::fabs(volume(two) - 0.8) < 1e-4, "path pieces: a mirrored piece is not inside out");
		std::vector<Pt> hill;
		for (int i = 0; i <= 40; i++) hill.push_back({ i * 0.5, 0, i * 0.1f });
		smooth_heights(hill, 4.0);
		bool same = true;
		for (int i = 0; i <= 40; i++) same = same && std::fabs(hill[i].y - i * 0.1f) < 1e-4f;
		CHECK(same && simplify(hill, 0.02, true).size() == 2, "bent meshes: smoothing leaves an even slope as it is, and it needs no cuts");
	}

	{ // closed lines and openings (path meshes)
		using namespace sc::bent;
		auto contiguous = [](const std::vector<Placed> &p) { // no holes and no overlaps
			for (size_t i = 1; i < p.size(); i++)
				if (std::fabs(p[i - 1].from + p[i - 1].length - p[i].from) > 1e-6) return false;
			return true;
		};
		// a yard, 12 x 8 m, its curve starting in a corner; the inside line 1 m from it
		std::vector<Pt> yard;
		std::vector<float> in;
		auto side = [&](double x0, double z0, double x1, double z1, int k) {
			for (int i = 0; i < k; i++) yard.push_back({ x0 + (x1 - x0) * i / k, z0 + (z1 - z0) * i / k, 0.f });
		};
		side(0, 0, 12, 0, 24);
		side(12, 0, 12, 8, 16);
		side(12, 8, 0, 8, 24);
		side(0, 8, 0, 0, 16);
		yard.push_back(yard[0]);
		in.assign(yard.size(), -1.f);
		std::vector<Pt> c = yard;
		std::vector<float> d = in;
		seam_on_straight(c, d, 2.0);
		CHECK(std::hypot(c.front().x - c.back().x, c.front().z - c.back().z) < 1e-9 && std::fabs(arc(c).back() - 40.0) < 1e-6, "closed line: moving its seam keeps its shape");
		sharpen_corners(c, d, 0.7, 0.75);
		std::vector<Pt> l = densify(offset_line(c, d), 0.25);
		int corners = 0;
		for (const Pt &q : l) corners += q.corner;
		CHECK(corners == 4 && std::hypot(l.front().x - l.back().x, l.front().z - l.back().z) < 1e-6 && std::fabs(arc(l).back() - 32.0) < 1e-3, "closed line: a yard's inner line has its four corners and closes exactly");
		// posts at every corner, also the one it begins with, none twice, panels in between all the way round
		Set S;
		S.middle = { { 0, 2.0, true } };
		S.between = { 1, 0.2, false };
		S.start = S.end = S.corner = S.between;
		auto corner_s = [](const std::vector<Pt> &p) {
			const std::vector<double> s = arc(p);
			std::vector<double> o;
			for (size_t i = 1; i + 1 < p.size(); i++)
				if (p[i].corner) o.push_back(s[i]);
			return o;
		};
		turn_line(l, loop_start({}, corner_s(l), S));
		std::vector<Placed> row = layout_open(arc(l).back(), corner_s(l), {}, S, true, true);
		CHECK(std::count_if(row.begin(), row.end(), [](const Placed &q) { return q.role == 4; }) == 4 && row[0].role == 4 && row.back().role == 0,
				"closed line: one post on each corner, a panel up to where it began");
		CHECK(contiguous(row) && row[0].from == 0.0 && std::fabs(row.back().from + row.back().length - 32.0) < 1e-3, "closed line: the row goes all the way round");
		// no corners (a round pen): a post where it begins, none at the end
		row = layout_open(20.0, {}, {}, S, true, true);
		CHECK(row[0].role == 1 && row.back().role == 0 && contiguous(row) && std::fabs(row.back().from + row.back().length - 20.0) < 1e-9, "closed line: without corners one post stands at the seam");
		// the seam of a round wall: the end faces lie on each other, heights go on across it
		std::vector<Pt> ring;
		for (int i = 0; i <= 64; i++) ring.push_back({ 10.0 * std::cos((i % 64) * 0.09817477), 10.0 * std::sin((i % 64) * 0.09817477), (float)std::sin((i % 64) * 0.09817477) });
		std::vector<Pt> other = ring;
		turn_line(other, arc(ring).back() * 0.5);
		smooth_heights(ring, 6.0, true);
		smooth_heights(other, 6.0, true);
		float worst = 0.f;
		for (int i = 0; i <= 64; i++) worst = std::max(worst, std::fabs(ring[i].y - other[(size_t)((i + 32) % 64)].y));
		CHECK(worst < 1e-4f && ring[0].y == ring[64].y && other[0].x < -9.99, "closed line: smoothed heights don't depend on where it begins");
		const Line rl = make_line(ring, 0.5, true);
		CHECK(std::fabs(rl.seg.front().mx0 - rl.seg.back().mx1) < 1e-12 && std::fabs(rl.seg.front().mz0 - rl.seg.back().mz1) < 1e-12 && rl.seg.front().ax == rl.seg.back().bx, "closed line: its ends are mitred and shaded as one");

		// a road 4 m wide across a 40 m fence at 20 m, straight and at 45 degrees
		std::vector<Pt> fence = densify({ { 0, 0, 0.f }, { 40, 0, 0.f } }, 0.25);
		Band road, slant, at_end;
		for (int i = -30; i <= 30; i++) {
			road.add(20, i, 2.f);
			slant.add(20 + i, i, 2.f);
			at_end.add(40, i, 2.f);
		}
		std::vector<Gap> g = find_gaps(fence, { road }, 0.5, false);
		CHECK(g.size() == 1 && std::fabs(g[0].from - 17.5) < 1e-3 && std::fabs(g[0].to - 22.5) < 1e-3, "crossings: the opening is the road's width and the margin on both sides");
		g = find_gaps(fence, { slant }, 0.0, false);
		CHECK(g.size() == 1 && std::fabs(g[0].to - g[0].from - 4.0 * std::sqrt(2.0)) < 1e-2, "crossings: wider where the road crosses at an angle");
		g = find_gaps(fence, { at_end }, 0.0, false);
		CHECK(g.size() == 1 && std::fabs(g[0].from - 38.0) < 1e-3 && g[0].to == 40.0 && find_gaps(fence, {}, 1.0, false).empty(), "crossings: a fence that ends on the road ends at its edge");
		bool found = true; // nothing is skipped, wherever the road is
		for (int i = 1; i < 390; i++) {
			Band b;
			b.add(i * 0.1, -5, 0.3f);
			b.add(i * 0.1, 5, 0.3f);
			const std::vector<Gap> q = find_gaps(fence, { b }, 0.0, false);
			found = found && q.size() == 1 && std::fabs(q[0].from - std::max(0.0, i * 0.1 - 0.3)) < 1e-3;
		}
		CHECK(found, "crossings: a narrow path is found anywhere along the line");
		// posts on both sides of the opening, the gate as wide as it
		S.gate = { 2, 3.0, true };
		g = find_gaps(fence, { road }, 0.5, false);
		row = layout_open(40.0, {}, g, S, true, false);
		const auto gate = std::find_if(row.begin(), row.end(), [](const Placed &q) { return q.role == 5; });
		CHECK(gate != row.end() && std::fabs(gate->from - 17.5) < 1e-3 && std::fabs(gate->length - 5.0) < 1e-3 && (gate - 1)->role == 3 && (gate + 1)->role == 2 && contiguous(row), "crossings: the gate fills the opening between two posts");
		S.gate.flex = false;
		fit_gaps(g, S.gate, 40.0, false);
		row = layout_open(40.0, {}, g, S, true, false);
		CHECK(std::fabs(g[0].from - 18.5) < 1e-3 && std::fabs(g[0].to - 21.5) < 1e-3 && contiguous(row), "crossings: a gate that keeps its length: the fence comes up to it");
		g = find_gaps(fence, { at_end }, 0.0, false);
		row = layout_open(40.0, {}, g, S, true, false);
		CHECK(row.back().role == 3 && std::fabs(row.back().from + row.back().length - 38.0) < 1e-3, "crossings: no gate at the end of the fence");
		// a road out of the yard, over its seam: one opening
		S.gate = { 2, 3.0, true };
		std::vector<Pt> pen = densify(yard, 0.25);
		Band out;
		out.add(0.5, -10, 1.f);
		out.add(0.5, 3, 1.f);
		g = find_gaps(pen, { out }, 0.0, true);
		CHECK(g.size() == 1 && g[0].to > 40.0, "crossings: an opening across a closed line's seam is one");
		turn_line(pen, loop_start(g, {}, S));
		const double w = g[0].to - g[0].from;
		row = layout_open(40.0, {}, { { 0.0, w } }, S, true, true);
		CHECK(row[0].role == 5 && row[1].role == 2 && row.back().role == 3 && contiguous(row) && std::fabs(row.back().from + row.back().length - 40.0) < 1e-6, "crossings: a closed fence starts and ends at its gate");
	}
	{ // pieces that overlap
		using namespace sc::bent;
		auto near_ = [](double a, double b) { return std::fabs(a - b) < 1e-6; };
		auto end_of = [](const Placed &p) { return p.from + p.length; };
		Set rail;
		rail.middle = { { 0, 3.4, true, 0.4 } };
		limit_overlaps(rail);
		std::vector<Placed> row = layout(30.4, {}, rail, true);
		bool ok = row.size() == 10 && near_(row[0].from, 0.0) && near_(end_of(row.back()), 30.4);
		for (size_t i = 1; i < row.size(); i++) ok = ok && near_(row[i].from, 3.0 * i) && near_(row[i].length, 3.4);
		CHECK(ok, "overlap: each starts that much before the last one's end, the row still ends at the path's end");
		row = layout(33.0, {}, rail, true);
		ok = row.size() == 11 && near_(end_of(row.back()), 33.0);
		const double f = row[0].length / 3.4;
		for (size_t i = 1; i < row.size(); i++) ok = ok && near_(end_of(row[i - 1]) - row[i].from, 0.4 * f);
		CHECK(ok && f > 0.95 && f < 1.0, "overlap: squeezed to fit, the overlap is squeezed alike");
		row = layout(33.0, {}, rail, false);
		CHECK(row.size() == 10 && near_(end_of(row.back()), 30.4), "overlap: without stretching, as many as fit");
		Set kit = rail; // an end post's stub under the first rail, the last rail over an end piece
		kit.start = { 1, 0.5, false, 0.3 };
		kit.end = { 2, 0.6, false };
		limit_overlaps(kit);
		row = layout(0.2 + 30.0 + 0.6, {}, kit, true);
		CHECK(row.size() == 12 && near_(row[1].from, 0.2) && near_(row[1].length, 3.4) && near_(row.back().from, 30.2) && near_(end_of(row[10]), 30.6), "overlap: a start piece has its own, and the last rail reaches under the end piece");
		Set posts = rail; // posts behind the overlaps
		posts.between = { 1, 0.1, false, 0.1 + 0.15 };
		posts.start = posts.end = posts.between;
		limit_overlaps(posts);
		row = layout(40.0, {}, posts, true);
		ok = row.size() > 20 && row.front().role == 2 && near_(row[1].from, 0.0) && row.back().role == 3 && near_(end_of(row.back()), 40.0) && end_of(row[row.size() - 2]) < 40.0 + 0.02;
		for (size_t i = 3; i + 1 < row.size(); i += 2) ok = ok && row[i].role == 0 && row[i - 1].role == 1 && row[i].from < row[i - 1].from && end_of(row[i - 2]) > end_of(row[i - 1]);
		CHECK(ok, "overlap: a post with an overlap of its own stands behind where two rails lap, nothing sticks out past the end posts");
		row = layout_open(60.0, {}, { { 20.0, 26.0 } }, rail, true, false);
		ok = false;
		for (size_t i = 1; i < row.size(); i++) ok = ok || (near_(end_of(row[i - 1]), 20.0) && near_(row[i].from, 26.0));
		CHECK(ok, "overlap: rows end exactly at an opening");
		row = layout_open(60.0, {}, {}, rail, true, true);
		CHECK(row.size() == 20 && near_(end_of(row.back()), 60.4), "overlap: on a closed path the last lies under the first");
		Set mad = rail;
		mad.middle[0].over = 50.0;
		mad.between = { 1, 0.1, false, 50.0 };
		limit_overlaps(mad);
		row = layout(100.0, {}, mad, true);
		CHECK(row.size() > 10 && row.size() < 2000 && near_(end_of(row.back()), 100.0), "overlap: too large a value is held back");
		// a closed line goes on round past its seam
		std::vector<Pt> ring;
		for (int i = 0; i <= 64; i++) ring.push_back({ 10.0 * std::cos(i % 64 * 0.09817477), 10.0 * std::sin(i % 64 * 0.09817477), 0.f });
		Line l = make_line(ring, 0.5, true);
		const double total = l.length();
		wrap_line(l, 2.5);
		const int g = l.segment_at(total + 2.0), g0 = l.segment_at(2.0);
		CHECK(l.length() >= total + 2.5 && near_(l.p[g].x, l.p[g0].x) && near_(l.p[g].z, l.p[g0].z) && near_(l.s[g] - total, l.s[g0]) && near_(l.seg[g].mx0, l.seg[g0].mx0), "overlap: past a closed line's seam comes its beginning");
	}
	{ // meshes only on some stretches of the path
		using namespace sc::bent;
		auto on_line = [](std::vector<Pt> l, const std::vector<Span> &sp, bool loop, float off) {
			const std::vector<float> on = stretch_margin(arc(l), sp, loop);
			for (size_t i = 0; i < l.size(); i++) l[i].on = on[i];
			return densify(offset_line(l, std::vector<float>(l.size(), off)), 0.25);
		};
		const std::vector<Pt> road = densify({ { 0, 0, 0.f }, { 40, 0, 0.f } }, 0.5);
		std::vector<Pt> l = on_line(road, { { 10.2, 20.7 }, { 18.0, 25.3 } }, false, 4.f);
		std::vector<Gap> g = off_gaps(l, false);
		CHECK(g.size() == 2 && std::fabs(g[0].from) < 1e-6 && std::fabs(g[0].to - 10.2) < 1e-3 && std::fabs(g[1].from - 25.3) < 1e-3 && std::fabs(g[1].to - 40.0) < 1e-6 && !g[0].gate && !g[1].gate, "stretches: two that overlap are one, exactly from and to where they say, also on an offset line");
		Set S;
		S.middle = { { 0, 2.0, true } };
		S.start = { 1, 0.5, false };
		S.end = { 2, 0.5, false };
		S.gate = { 3, 0.0, true };
		std::vector<Placed> row = layout_open(40.0, {}, g, S, true, false);
		CHECK(row.size() > 3 && row.front().role == 2 && std::fabs(row.front().from - 10.2) < 1e-3 && row.back().role == 3 && std::fabs(row.back().from + row.back().length - 25.3) < 1e-3, "stretches: each has its own start and end, and no gate stands between them");
		CHECK(off_gaps(on_line(road, { { -3.0, 50.0 } }, false, 4.f), false).empty() && off_gaps(on_line(road, {}, false, 4.f), false).size() == 1, "stretches: the whole path leaves no opening, none leaves nothing");
		// a road that crosses where the rail isn't wanted, and one inside the stretch
		std::vector<Gap> x = g;
		x.push_back({ 8.0, 12.0 });
		x.push_back({ 15.0, 17.0 });
		merge_gaps(x, 40.0, false, 0.3);
		CHECK(x.size() == 3 && !x[0].gate && std::fabs(x[0].to - 12.0) < 1e-6 && x[1].gate && !x[2].gate, "stretches: only a crossing inside one gets a gate");
		// closed: past the first point
		std::vector<Pt> ring;
		for (int i = 0; i <= 200; i++) ring.push_back({ 20.0 * std::cos(i * 0.031415926535), 20.0 * std::sin(i * 0.031415926535), 0.f });
		ring.back() = ring[0];
		const double len = arc(ring).back();
		l = on_line(ring, { { len - 10.0, len + 10.0 } }, true, 0.f);
		g = off_gaps(l, true);
		CHECK(g.size() == 1 && std::fabs(g[0].from - 10.0) < 0.02 && std::fabs(g[0].to - (len - 10.0)) < 0.02, "stretches: on a closed path one runs on past the first point");
		std::vector<float> d(ring.size(), 0.f);
		for (size_t i = 0; i < ring.size(); i++) ring[i].on = 1.f;
		std::vector<Pt> r2 = ring;
		{
			const std::vector<float> on = stretch_margin(arc(ring), { { len - 10.0, len + 10.0 } }, true);
			for (size_t i = 0; i < ring.size(); i++) r2[i].on = on[i];
			seam_on_straight(r2, d, 2.0);
			g = off_gaps(densify(r2, 0.25), true);
			CHECK(g.size() == 1 && std::fabs(g[0].to - g[0].from - (len - 20.0)) < 0.05, "stretches: they stay in place when a closed line starts elsewhere");
		}
		// bends: straight, a left turn of 20 m radius (toward -z), straight, a wide right one
		std::vector<Pt> way;
		double px = 0.0, pz = 0.0, a = 0.0;
		for (int i = 0; i < 400; i++) {
			way.push_back({ px, pz, 0.f });
			if (i >= 80 && i < 140) a -= 0.5 / 20.0;
			if (i >= 240 && i < 320) a += 0.5 / 200.0;
			px += 0.5 * std::cos(a);
			pz += 0.5 * std::sin(a);
		}
		std::vector<int> out = bend_outsides(way, 60.0, false);
		bool right = true;
		for (int i = 0; i < 400; i++) right = right && (i >= 88 && i < 132 ? out[i] == -1 : i < 74 || i > 146 ? out[i] == 0 : true);
		CHECK(right, "bends: the outside of a left turn is its right side; a wide turn is none");
		out = bend_outsides(way, 400.0, false);
		CHECK(out[280] == 1 && out[110] == -1, "bends: a larger radius takes the wide one too");
		out = bend_outsides(ring, 60.0, true);
		CHECK(std::all_of(out.begin(), out.end(), [](int v) { return v == 1; }), "bends: all the way round a closed ring, across its seam");
	}
	{ // a closed road (PathDef::loop)
		std::vector<float> hill;
		for (int i = 0; i <= 100; i++) hill.push_back((float)std::sin((i % 100) * 0.0628318f) + ((i % 100) == 0 ? 3.f : 0.f));
		std::vector<float> a = hill, b;
		for (int i = 0; i <= 100; i++) b.push_back(hill[(size_t)((i + 37) % 100)]);
		auto smooth = [](std::vector<float> &y, const std::vector<float> &) { smooth_heights(y, 10); };
		on_loop(a, a, 14, smooth);
		on_loop(b, b, 14, smooth);
		float worst = 0.f;
		for (int i = 0; i < 100; i++) worst = std::max(worst, std::fabs(b[i] - a[(size_t)((i + 37) % 100)]));
		CHECK(worst < 1e-5f && a[0] == a[100], "closed path: no step at its seam, wherever that is");
	}

	{ // lakes
		std::vector<float> ox, oz;
		for (int i = 0; i < 64; i++) {
			ox.push_back(30.f * std::cos(i * 0.09817477f));
			oz.push_back(30.f * std::sin(i * 0.09817477f));
		}
		auto shape = std::make_shared<LakeShape>();
		shape->build(ox, oz, 1.f, 20.f);
		float worst = 0.f;
		for (int i = 0; i < 400; i++) {
			const float x = -45.f + (i % 20) * 4.7f, z = -45.f + (i / 20) * 4.7f, r = std::sqrt(x * x + z * z);
			if (r > 2.f && r < 48.f) worst = std::max(worst, std::fabs(shape->at(x, z) - (30.f - r)));
		}
		CHECK(worst < 0.15f && shape->at(500.f, 0.f) == -20.f, "lake: distances to the shore, inside and outside");
		LakeDef L;
		L.shape = shape;
		L.level = 10.f;
		CHECK(std::fabs(L.ground(30.f, 14.f) - 7.f) < 1e-4f && std::fabs(L.ground(0.f, 14.f) - 10.15f) < 1e-4f && L.ground(-6.f, 14.f) == 14.f && L.ground(-20.f, 14.f) == 14.f, "lake: the basin's depth, the shore just over the water, the bank ends in the ground");
		CHECK(L.ground(15.f, 2.f) == 2.f && L.ground(-3.f, 9.f) == 9.f, "lake: it only digs: a deeper hollow and a river's channel stay");
		bool down = true;
		for (float s = -8.f; s < 20.f; s += 0.1f) down = down && L.ground(s + 0.1f, 14.f) <= L.ground(s, 14.f) + 1e-5f;
		CHECK(down, "lake: the ground only falls toward the middle");
		{ // the bed's texture
			LakeDef T = L;
			T.bank = 2.f;
			CHECK(T.paint(5.f, 0.f, 0.f) == 0.f && T.outer() == 2.f, "lake: no texture paints nothing");
			T.bed_texture = 3;
			T.texture_blend = 5.f;
			bool in = true, smooth = true;
			float lo = 1.f, hi = 0.f;
			for (int a = 0; a < 200; a++) {
				float before = 1.f;
				for (int i = 0; i <= 60; i++) {
					const float p = T.paint(-0.1f * i, a * 1.7f, a * 0.9f);
					in = in && p >= 0.f && p <= 1.f && (i < 50 || p == 0.f);
					smooth = smooth && p <= before + 1e-4f && before - p < 0.12f;
					before = p;
				}
				const float m = T.paint(-2.5f, a * 1.7f, a * 0.9f);
				lo = std::min(lo, m);
				hi = std::max(hi, m);
			}
			CHECK(T.outer() == 5.f && T.paint(0.f, 1.f, 1.f) == 1.f && in && smooth && hi - lo > 0.2f, "lake: its texture fades up the shore without a step, unevenly, and ends at the blend's width");
			T.texture_blend = 0.f;
			CHECK(T.paint(0.f, 0.f, 0.f) == 1.f && T.paint(-0.01f, 0.f, 0.f) == 0.f, "lake: blend 0 stops the texture at the shore");
		}
		{ // a channel 1.6 m deep, its ground 2 m over the lake's shore
			bool deep = true, smooth = true;
			for (float s = -8.f; s < 20.f; s += 0.05f) {
				const float bed = L.ground_channel(s, 12.2f, -1.6f), side = L.ground(s, 12.2f);
				if (s <= 0.f) deep = deep && side - bed > 1.55f;
				deep = deep && bed <= side + 1e-5f && bed >= 7.f - 1e-4f;
				smooth = smooth && std::fabs(L.ground_channel(s + 0.05f, 12.2f, -1.6f) - bed) < 0.06f;
			}
			CHECK(deep && smooth, "lake: a river's channel stays as deep under its banks down to the shore and ends in the basin");
			CHECK(L.ground_channel(-6.f, 30.f, -20.f) == 10.f && L.ground_channel(-3.f, 10.f, -1.f) == 9.f && L.ground_channel(-0.1f, 30.f, -20.f) >= 7.f, "lake: a cutting isn't dug under the lake, low ground stays");
		}
		L.depth = 0.f;
		CHECK(L.ground(30.f, 14.f) == 14.f, "lake: depth 0 leaves the ground alone");
		{ // a natural basin: land rising steeply east of the lake (x > 0), flat west of it
			LakeDef N;
			N.shape = shape;
			N.level = 10.f;
			N.natural = 1.f;
			N.seed = 7;
			auto land = [](float x, float z) { (void)z; return 10.2f + (x > 0.f ? 0.6f : 0.03f) * std::max(0.f, std::fabs(x) - 30.f) * (x > 0.f ? 1.f : 1.f); };
			N.prepare(land);
			const float top = N.level + LakeDef::RIM;
			// the ground 5 m in from the east and the west shore
			const float east = N.ground(5.f, 30.f, 25.f, 0.f), west = N.ground(5.f, 30.f, -25.f, 0.f);
			bool rim = true, digs = true, smooth = true, bounded = true;
			float deep = 1e9f;
			for (int a = 0; a < 64; a++) {
				const float c = std::cos(a * 0.0981748f), sn = std::sin(a * 0.0981748f);
				float before = top;
				for (int k = 0; k <= 300; k++) {
					const float r = 30.f - k * 0.1f, x = c * r, z = sn * r, g = N.ground(shape->at(x, z), 30.f, x, z);
					if (k == 0) rim = rim && std::fabs(g - top) < 0.05f;
					digs = digs && g <= 30.f && N.ground(shape->at(x, z), 9.f, x, z) <= 9.f;
					smooth = smooth && std::fabs(g - before) < 0.25f;
					bounded = bounded && g >= N.level - 1.35f * N.depth - 0.3f;
					before = g;
					deep = std::min(deep, g);
				}
			}
			printf("      natural lake: 5 m in from the steep shore %.2f, from the flat one %.2f, deepest %.2f\n", east, west, deep);
			CHECK(rim && digs && smooth && bounded, "lake (natural): the shore stays just over the water, it only digs, no steps, never far below its depth");
			CHECK(east < west - 0.4f, "lake (natural): a steep shore drops faster under the water than a flat one");
			LakeDef P = N;
			P.natural = 0.f;
			P.prepare(land);
			CHECK(std::fabs(P.ground(30.f, 14.f, 3.f, 4.f) - 7.f) < 1e-4f && !P.shore_field, "lake: Natural shape 0 is the plain bowl as before");
		}
		// a river in from the left, another out to the right
		std::vector<float> rx, rz, rw;
		for (int i = 0; i <= 80; i++) {
			rx.push_back(-80.f + i);
			rz.push_back(0.f);
			rw.push_back(6.f);
		}
		std::vector<LakeMouth> in = lake_mouths(*shape, rx, rz, rw);
		CHECK(in.size() == 1 && in[0].into && std::fabs(in[0].x + 30.f) < 0.1f && in[0].dx > 0.99f, "lake: where a river runs in");
		in = lake_mouths(*shape, rx, rz, rw, true);
		CHECK(in.size() == 1 && !in[0].into && in[0].dx < -0.99f, "lake: the same line drawn upstream runs out");
		{
			std::vector<float> lvl, sd, al, bed;
			for (int i = 0; i <= 80; i++) { // falls from 12 to 8: under the lake's 10 near the shore
				lvl.push_back(12.f - 0.05f * i);
				bed.push_back(lvl.back() - 1.f);
				sd.push_back(shape->at(rx[i], rz[i]));
				al.push_back((float)i);
			}
			std::vector<float> a = lvl;
			lake_river_levels(a, sd, al, bed, rw, 10.f);
			bool ok = true;
			for (int i = 0; i <= 80; i++) ok = ok && std::fabs(a[i] - std::max(lvl[i], 10.f)) < 1e-5f;
			CHECK(ok, "lake: it backs up into a river that lies lower, as far as the bed lets it");
			std::vector<float> b, bs, bb;
			for (int i = 0; i <= 80; i++) { // out of it
				bs.push_back(shape->at((float)i, 0.f));
				b.push_back(9.5f - 0.02f * i);
				bb.push_back(b.back() - 1.f);
			}
			const std::vector<float> own = b;
			lake_river_levels(b, bs, al, bb, rw, 10.f);
			bool falls = true;
			for (int i = 1; i <= 80; i++) falls = falls && b[i] <= b[i - 1] + 1e-5f;
			CHECK(falls && b[0] == 10.f && b[28] == 10.f && std::fabs(b[60] - own[60]) < 1e-5f, "lake: a river leaves at the lake's level and only falls from there");
		}
		// river water over the lake: a flat strip 6 m wide, 0.4 m too high, ending in the lake
		for (float off : { 0.4f, -0.3f }) {
			std::vector<float> pos;
			std::vector<int> idx;
			for (int i = 0; i <= 70; i++)
				for (int j = 0; j <= 6; j++)
					for (float v : { -80.f + i, 10.f + off, -3.f + j }) pos.push_back(v);
			for (int i = 0; i < 70; i++)
				for (int j = 0; j < 6; j++) {
					const int q = i * 7 + j;
					for (int v : { q, q + 1, q + 7, q + 1, q + 8, q + 7 }) idx.push_back(v);
				}
			const LakeBlend B = lake_blend(pos, idx, { { shape.get(), 10.f } }, 6.f);
			bool far_same = true, shown_level = true, end_gone = true, over = true;
			float step = 0.f;
			for (int i = 0; i <= 70; i++)
				for (int j = 0; j <= 6; j++) {
					const int q = i * 7 + j;
					const float x = -80.f + i, sd = shape->at(x, -3.f + j);
					if (x < -51.f) far_same = far_same && B.y[q] == pos[(size_t)q * 3 + 1] && B.fade[q] == 1.f;
					if (i < 49 && B.fade[q] < 1.f) far_same = false;
					if (B.fade[q] < 0.9f && sd > 2.f) shown_level = shown_level && B.y[q] - 10.f < 0.08f;
					if (sd > 0.f) over = over && B.y[q] > 10.005f;
					if (i == 70 || (sd > 1.f && (j == 0 || j == 6))) end_gone = end_gone && B.fade[q] < 1e-4f;
					if (i > 0) step = std::max(step, std::fabs(B.y[q] - B.y[q - 7]));
				}
			printf("      lake, river %+.1f m: far %d, level %d, over %d, step %.3f m\n", off, far_same, shown_level, over, step);
			CHECK(far_same && shown_level && over && step < 0.25f, "lake: a river's water comes to the lake's level before it fades, always just over it");
			CHECK(end_gone && B.index.size() < idx.size(), "lake: nothing is left to see at a river mesh's edges in the lake");
		}
		CHECK(!lake_blend({ 100, 0, 100, 101, 0, 100, 100, 0, 101 }, { 0, 1, 2 }, { { shape.get(), 10.f } }, 6.f).any, "lake: water elsewhere is left alone");
		in = lake_mouths(*shape, rx, rz, rw);
		in[0].speed = 1.f;
		float u0 = 0.f, v0 = 0.f, u1 = 0.f, v1 = 0.f, u2 = 0.f, v2 = 0.f;
		lake_current(in, -30.f, 0.f, u0, v0);
		lake_current(in, 20.f, 0.f, u1, v1);
		lake_current(in, -25.f, 20.f, u2, v2);
		CHECK(std::fabs(u0 - 1.f) < 0.05f && u1 > 0.f && u1 < 0.25f && std::fabs(u2) < 1e-3f, "lake: a river's current goes on into the lake and dies there");
		const LakeMesh M = lake_mesh(*shape, in, 1.f);
		bool within = true, up = true;
		double area = 0.0;
		for (size_t i = 0; i < M.x.size(); i++) within = within && (shape->at(M.x[i], M.z[i]) > -0.1f || M.x[i] < -25.f);
		for (size_t t = 0; t < M.index.size(); t += 3) {
			const int a = M.index[t], b = M.index[t + 1], c = M.index[t + 2];
			const double q = (double)(M.x[b] - M.x[a]) * (M.z[c] - M.z[a]) - (double)(M.z[b] - M.z[a]) * (M.x[c] - M.x[a]);
			up = up && q > -1e-3;
			area += 0.5 * q;
		}
		printf("      lake mesh: %zu vertices, area %.1f, within %d, up %d\n", M.x.size(), area, within, up);
		CHECK(within && up && area > 2800.0 && area < 2870.0, "lake: the surface fills the outline and only reaches past it in a river's channel");
	}

	printf("river branch over its main river\n");
	{
		// the main river: 9 m wide along z, falling 3 %, with a 0.2 m step at z = 1; the branch comes in from -x to its middle
		auto level = [](float z) { return 10.f - 0.03f * z - (z > 1.f ? 0.2f * std::min(1.f, (z - 1.f) / 0.5f) : 0.f); };
		auto strip = [](int rows, int segs, std::vector<int> &r_index) {
			for (int i = 0; i < rows; i++)
				for (int j = 0; j < segs; j++) {
					const int a = i * (segs + 1) + j, b = a + segs + 1;
					const int q[6] = { a, a + 1, b, a + 1, b + 1, b };
					r_index.insert(r_index.end(), q, q + 6);
				}
		};
		std::vector<float> mp, bp;
		std::vector<int> mi, bi;
		for (int i = 0; i <= 80; i++)
			for (int j = 0; j <= 6; j++) {
				const float z = -20.f + 0.5f * i;
				mp.insert(mp.end(), { -4.5f + 1.5f * j, level(z), z });
			}
		strip(80, 6, mi);
		const WaterSurface W(mp, mi, -40.f, -20.f, 10.f, 20.f);
		const WaterSurface::Sample s0 = W.at(-3.5f, -4.f, 10.f), s1 = W.at(-6.5f, -4.f, 10.f), s2 = W.at(-30.f, 0.f, 10.f);
		CHECK(s0.ok && std::fabs(s0.d - 1.f) < 1e-3f && std::fabs(s0.y - level(-4.f)) < 1e-3f && s1.ok && std::fabs(s1.d + 2.f) < 1e-3f && std::fabs(s1.y - level(-4.f)) < 1e-3f && !s2.ok, "branch: the main surface is found from above and beside it");
		for (const float off : { -0.1f, 1.f }) { // 10 cm too low (backed up), 1 m higher (comes down to it)
			bp.clear();
			bi.clear();
			for (int i = 0; i <= 30; i++)
				for (int j = 0; j <= 6; j++) bp.insert(bp.end(), { -30.f + i, 10.f + off, 2.f - 4.f * j / 6.f });
			strip(30, 6, bi);
			const RiverJoin J = river_join(bp, bi, W, 4.f);
			float under = 1e30f, at_mouth = 1.f, off_level = 0.f, crack = 0.f, far = 0.f, seen_mid = 1.f, turn_mid = 1.f, x_most = -1e30f;
			std::map<std::pair<int, int>, float> ys;
			std::vector<char> used(J.verts.size(), 0);
			for (int i : J.index) used[i] = 1;
			for (size_t i = 0; i < J.verts.size(); i++) {
				const RiverJoin::Vert &v = J.verts[i];
				float x = 0.f, z = 0.f;
				for (int k = 0; k < 3; k++) x += bp[v.v[k] * 3] * v.w[k], z += bp[v.v[k] * 3 + 2] * v.w[k];
				if (x < -20.f) far = std::max(far, std::max(std::fabs(v.y - 10.f - off), 1.f - v.fade));
				if (x > -4.5f && used[i]) under = std::min(under, v.y - W.at(x, z, 5.f).y);
				if (std::fabs(x + 4.5f) < 0.05f && std::fabs(z) < 1.f) at_mouth = std::min(at_mouth, v.fade);
				if (x > -4.5f && v.fade < 0.7f && v.fade > 0.f && std::fabs(z) < 1.f) off_level = std::max(off_level, std::fabs(v.y - W.at(x, z, 5.f).y));
				if (x > -0.05f && used[i]) x_most = std::max(x_most, v.fade);
				if (std::fabs(x + 0.5f) < 0.05f && std::fabs(z) < 0.5f) seen_mid = std::min(seen_mid, v.fade), turn_mid = std::min(turn_mid, v.turn);
				const auto it = ys.insert({ { (int)std::lround(x * 1000.f), (int)std::lround(z * 1000.f) }, v.y });
				crack = std::max(crack, std::fabs(it.first->second - v.y));
			}
			printf("      branch %+.1f m: gap %.3f, least over %.4f, faded part off by %.3f, fade at the main edge %.2f, mid %.2f, turned %.2f, triangles %zu -> %zu\n", off, J.gap, under, off_level, at_mouth, seen_mid, turn_mid, bi.size() / 3, J.index.size() / 3);
			CHECK(J.any && std::fabs(J.gap + off) < 0.25f && far < 1e-4f, "branch: it joins, and away from the main river nothing changes");
			CHECK(under > 0.f && off_level < 0.1f, "branch: its water lies just over the main surface, slope and step included, where it fades");
			CHECK(at_mouth > 0.95f && x_most < 0.02f && seen_mid < 0.3f && turn_mid > 0.9f, "branch: whole where it covers the main water's edge, gone at its own end, its current turned by then");
			CHECK(crack < 1e-5f, "branch: no cracks between the split triangles");
		}
		{ // a fold of the main surface (rows crossing in a bend) between the branch's vertices
			std::vector<float> fp = mp;
			std::vector<int> fi = mi;
			const int at = (int)fp.size() / 3;
			fp.insert(fp.end(), { -2.31f, 10.07f, -0.13f, -2.05f, 10.07f, -0.11f, -2.2f, 10.07f, 0.12f });
			fi.insert(fi.end(), { at, at + 1, at + 2 });
			const WaterSurface F(fp, fi, -40.f, -20.f, 10.f, 20.f);
			const RiverJoin J = river_join(bp, bi, F, 4.f);
			float least = 1e30f;
			for (size_t t = 0; t + 2 < J.index.size(); t += 3) {
				float x = 0.f, y = 0.f, z = 0.f, m;
				for (int c = 0; c < 3; c++) {
					const RiverJoin::Vert &v = J.verts[J.index[t + c]];
					y += v.y / 3.f;
					for (int k = 0; k < 3; k++) x += bp[v.v[k] * 3] * v.w[k] / 3.f, z += bp[v.v[k] * 3 + 2] * v.w[k] / 3.f;
				}
				if (x > -4.f && F.top(x, z, m)) least = std::min(least, y - m);
			}
			printf("      fold: least over the main surface %.4f m\n", least);
			CHECK(least > 0.f, "branch: a fold in the main surface doesn't show through it");
		}
		const RiverJoin none = river_join({ -30, 0, 0, -29, 0, 0, -30, 0, 1 }, { 0, 1, 2 }, W, 4.f);
		CHECK(!none.any, "branch: water that doesn't reach the main river is left alone");
	}

	{ // what lets the plugin redo only the cells an edit touched
		PathField f;
		for (int i = 0; i < 3; i++) {
			PathDef d;
			for (int k = 0; k <= 20; k++) {
				PathSample q;
				q.x = 100.f * i + 10.f * k;
				q.z = 40.f * i;
				d.s.push_back(q);
			}
			f.paths.push_back(d);
		}
		f.build();
		bool all = true;
		size_t least = 99, most = 0;
		std::vector<PathHit> hits;
		std::vector<int> in;
		for (int cz = -2; cz < 5; cz++)
			for (int cx = -2; cx < 15; cx++) {
				const float x0 = cx * 32.f, z0 = cz * 32.f;
				f.paths_in(x0, z0, x0 + 32.f, z0 + 32.f, in);
				all = all && std::is_sorted(in.begin(), in.end()) && std::adjacent_find(in.begin(), in.end()) == in.end();
				least = std::min(least, in.size());
				most = std::max(most, in.size());
				for (int z = 0; z <= 32; z++)
					for (int x = 0; x <= 32; x++) {
						f.query(x0 + x, z0 + z, hits, true);
						for (const PathHit &h : hits) all = all && std::binary_search(in.begin(), in.end(), h.path);
					}
			}
		CHECK(all && least == 0 && most >= 2, "paths_in: names every path a point of the rectangle can meet, each once, and none far away");

		auto key = [](const PathDef &d) { Hasher h; hash_path(h, d); return h.h; };
		const uint64_t was = key(f.paths[0]);
		PathDef moved = f.paths[0], wide = f.paths[0], ruled = f.paths[0], tex = f.paths[0];
		moved.s[3].y += 0.01f;
		wide.s[3].hw += 0.01f;
		tex.center_tex[0] = 2;
		PathLayerRule rule;
		rule.layer = "Trees";
		ruled.layer_rules.push_back(rule);
		CHECK(key(PathDef(f.paths[0])) == was && key(moved) != was && key(wide) != was && key(tex) != was && key(ruled) != was, "hash_path: the same path keeps its key, a changed one gets another");

		auto shape = std::make_shared<LakeShape>();
		shape->build({ 0.f, 40.f, 40.f, 0.f }, { 0.f, 0.f, 40.f, 40.f }, 1.f, 20.f);
		LakeDef L;
		L.shape = shape;
		auto lkey = [](const LakeDef &d) { Hasher h; hash_lake(h, d); return h.h; };
		const uint64_t lwas = lkey(L);
		bool differs = true;
		for (int i = 0; i < 9; i++) {
			LakeDef m = L;
			if (i == 0) m.level += 0.01f;
			if (i == 1) m.depth += 0.01f;
			if (i == 2) m.shore += 0.01f;
			if (i == 3) m.bank += 0.01f;
			if (i == 4) m.wetness = 0.5f;
			if (i == 5) m.bed_texture = 3;
			if (i == 6) m.texture_blend = 1.f;
			if (i == 7) m.natural = 0.5f;
			if (i == 8) m.seed = 7;
			differs = differs && lkey(m) != lwas;
		}
		auto other = std::make_shared<LakeShape>();
		other->build({ 0.f, 41.f, 40.f, 0.f }, { 0.f, 0.f, 40.f, 40.f }, 1.f, 20.f);
		LakeDef m = L;
		m.shape = other;
		CHECK(lkey(LakeDef(L)) == lwas && differs && lkey(m) != lwas, "hash_lake: the same lake keeps its key, every changed setting gives another");
	}

	{ // L4 lod_level_error: the error of a model's own LOD level against its full mesh
		// a 4 x 4 m grid of 0.5 m quads at y = 0 (the "full mesh")
		auto grid = [](float y, float size, int n, std::vector<V3> &pos, std::vector<int> &idx) {
			const int b = (int)pos.size();
			for (int j = 0; j <= n; j++)
				for (int i = 0; i <= n; i++) pos.push_back({ size * i / n, y, size * j / n });
			for (int j = 0; j < n; j++)
				for (int i = 0; i < n; i++) {
					const int a = b + j * (n + 1) + i;
					idx.insert(idx.end(), { a, a + 1, a + n + 2, a, a + n + 2, a + n + 1 });
				}
		};
		std::vector<V3> pa, pb, pc, pd;
		std::vector<int> ia, ib, ic, id;
		grid(0.f, 4.f, 8, pa, ia);
		grid(0.f, 4.f, 1, pb, ib); // the same plane in 2 triangles
		CHECK(lod_level_error(pa, ia, pb, ib) < 1e-4f, "lod_level_error: a coarser mesh of the same surface is off by nothing");
		grid(0.1f, 4.f, 1, pc, ic); // lifted by 10 cm
		const float e = lod_level_error(pa, ia, pc, ic);
		CHECK(std::fabs(e - 0.1f) < 1e-3f, "lod_level_error: a surface moved 10 cm is off by 10 cm");
		// the full mesh plus a small far-off piece (2 % of the area, 1 m above): the level without it
		std::vector<V3> pe = pa;
		std::vector<int> ie = ia;
		const int b = (int)pe.size();
		pe.insert(pe.end(), { { 0.f, 1.f, 0.f }, { 0.565f, 1.f, 0.f }, { 0.565f, 1.f, 0.565f }, { 0.f, 1.f, 0.565f } });
		ie.insert(ie.end(), { b, b + 1, b + 2, b, b + 2, b + 3 });
		const float q90 = lod_level_error(pe, ie, pb, ib, 0.9f), q100 = lod_level_error(pe, ie, pb, ib, 1.f);
		CHECK(q90 < 1e-3f && q100 > 0.9f, "lod_level_error: a twig-sized piece that a level drops counts only at the top quantile (90 %: 0, max: 1 m)");
		std::vector<V3> empty_p;
		std::vector<int> empty_i;
		CHECK(lod_level_error(pa, ia, empty_p, empty_i) > 3.f, "lod_level_error: a level that leaves the surface out is off by about the mesh's size");
		CHECK(lod_level_error(pa, ia, pc, ic) == e, "lod_level_error: deterministic (fixed samples)");
	}

	{ // zones of a path (path_zone.h), the pieces of a row with rules, and those on their own
		using namespace sc::zone;
		auto same = [](const Spans &a, const Spans &b) {
			bool ok = a.size() == b.size();
			for (size_t i = 0; ok && i < a.size(); i++) ok = std::fabs(a[i].from - b[i].from) < 1e-6 && std::fabs(a[i].to - b[i].to) < 1e-6;
			return ok;
		};
		CHECK(same(normalized({ { 20, 30 }, { -5, 4 }, { 28, 40 }, { 95, 120 } }, 100, false), { { 0, 4 }, { 20, 40 }, { 95, 100 } }), "zones: spans become a set, cut at the path's ends");
		CHECK(same(normalized({ { 90, 110 } }, 100, true), { { 0, 10 }, { 90, 100 } }) && same(rejoined({ { 0, 10 }, { 90, 100 } }, 100, true), { { 90, 110 } }), "zones: on a closed path one runs on across the seam");
		const Rule bends{ ADD, { { 10, 30 }, { 36, 50 } } }, road{ EXCEPT, { { 20, 24 } } }, low{ ONLY, { { 0, 40 } } };
		CHECK(same(combined({ bends, road }, 100, false, 8.0), { { 10, 20 }, { 24, 50 } }), "zones: short gaps close, but never what an Except rule took out");
		CHECK(same(combined({ road }, 100, false), { { 0, 20 }, { 24, 100 } }) && same(combined({ low }, 100, false), { { 0, 40 } }) && combined({}, 100, false).empty(), "zones: a list that begins by taking away begins with the whole path; an empty one is nowhere");
		CHECK(same(combined({ bends, low }, 100, false), { { 10, 30 }, { 36, 40 } }) && same(combined({ bends, low }, 100, false, 0, 5), { { 10, 30 } }), "zones: Only keeps what both have; what is shorter than min_length goes");
		CHECK(same(combined({ road, { ADD, { { 21, 23 } } } }, 100, false, 5.0), { { 0, 20 }, { 21, 23 }, { 24, 100 } }), "zones: a later Add takes back its part of an Except, and only that");
		CHECK(same(combined({ { ADD, { { 0, 3 }, { 96, 100 } } } }, 100, true, 0, 5), { { 0, 3 }, { 96, 100 } }) && combined({ { ADD, { { 0, 3 }, { 96, 100 } } } }, 100, false, 0, 5).empty(), "zones: across the seam it is one part, as long as both together");
		const Spans begin = { { 40, 60 } };
		CHECK(same(combined({ { EXCEPT, { { 45, 50 } } } }, 100, false, 0, 0, &begin), { { 40, 45 }, { 50, 60 } }), "zones: a mesh's own rules work on its zone");
		CHECK(holds({ { 10, 20 }, { 30, 40 } }, 35) && !holds({ { 10, 20 }, { 30, 40 } }, 25) && !holds({ { 10, 20 } }, 5) && !holds({}, 5), "zones: is a place in one");

		// a straight 400 m road, every 0.5 m
		std::vector<Pt> way;
		for (int i = 0; i <= 800; i++) way.push_back({ 0.5 * i, 0.0, 0.f });
		const std::vector<double> s = sc::bent::arc(way);
		std::vector<float> flat(way.size(), 0.f), wide(way.size(), 8.f), hill, ramp;
		auto hill_at = [](double x) { return (float)(12.0 * std::exp(-(x - 200.0) * (x - 200.0) / 800.0)); };
		for (const Pt &p : way) {
			hill.push_back(hill_at(p.x));
			ramp.push_back(p.x < 100.0 ? 0.f : p.x < 200.0 ? (float)(0.1 * (p.x - 100.0)) : 10.f);
		}
		auto climbs = [&](const std::vector<float> &y, double lo, double hi, int way) {
			const std::vector<double> g = slopes(y, s, false);
			std::vector<uint8_t> on;
			for (double v : g) on.push_back(within(v, lo, hi, way));
			return runs(on, s, 0.0);
		};
		const Spans up = climbs(ramp, 0.08, 1e9, 0);
		CHECK(up.size() == 1 && std::fabs(up[0].from - 100.0) < 5.0 && std::fabs(up[0].to - 200.0) < 5.0 && climbs(ramp, 0.12, 1e9, 0).empty(), "zones: steep where it climbs 10 %, not when 12 % is asked for");
		CHECK(runs(short_sight(way, flat, wide, 100, 10, false, [](double, double) { return 0.f; }), s, 0).empty(), "zones: on a flat straight one sees far");
		const Spans crest = runs(short_sight(way, hill, wide, 100, 10, false, [&](double x, double) { return hill_at(x); }), s, 0);
		CHECK(crest.size() == 1 && crest[0].from > 90.0 && crest[0].to < 310.0 && crest[0].from < 170.0 && crest[0].to > 230.0, "zones: no view over a hilltop, from before it to after it");
		std::vector<Pt> bend; // 100 m straight, a quarter circle of 40 m, 100 m straight
		for (int i = 0; i < 200; i++) bend.push_back({ 0.5 * i, 0.0, 0.f });
		for (int i = 0; i <= 126; i++) bend.push_back({ 100.0 + 40.0 * std::sin(i * 0.5 / 40.0), 40.0 - 40.0 * std::cos(i * 0.5 / 40.0), 0.f });
		const Pt end = bend.back();
		for (int i = 1; i <= 200; i++) bend.push_back({ end.x, end.z + 0.5 * i, 0.f });
		const std::vector<float> bf(bend.size(), 0.f), bw(bend.size(), 8.f);
		auto none = [](double, double) { return 0.f; };
		const Spans round = combined({ { ADD, runs(short_sight(bend, bf, bw, 100, 5, false, none), sc::bent::arc(bend), 0) } }, sc::bent::arc(bend).back(), false, 10.0); // (half way round one just sees out both ways)
		CHECK(round.size() == 1 && round[0].from > 20.0 && round[0].to < 243.0 && runs(short_sight(bend, bf, bw, 100, 0, false, none), sc::bent::arc(bend), 0).empty(), "zones: no view through a bend with something beside it, a free one on open ground");
		double part = 0.0;
		for (const Span &q : random_parts(20000, 20, 0.3, 7)) part += q.to - q.from;
		CHECK(std::fabs(part / 20000 - 0.3) < 0.05 && same(random_parts(500, 20, 0.5, 3), random_parts(500, 20, 0.5, 3)) && random_parts(500, 20, 0, 3).empty() && random_parts(500, 20, 1, 3).size() == 25, "zones: a random share, the same every time");

		CHECK(climbs(ramp, 0.08, 0.12, 2).size() == 1 && climbs(ramp, 0.08, 0.12, 1).empty() && climbs(ramp, 0.02, 0.05, 0).size() <= 2 && climbs(ramp, 0.02, 0.05, 0)[0].to < 106.0, "zones: a slope between two limits, uphill only or downhill only");

		// turn angles: the quarter circle of 40 m, x then z = to the right; 20 m of it are 28.6 degrees
		const std::vector<double> ta = turn_angles(bend, 20.0, false);
		CHECK(std::fabs(ta[263] - 28.65) < 0.3 && ta[40] == 0.0 && std::fabs(turn_angles(bend, 400.0, false)[263] - 90.0) < 0.5, "turn angle: within so many metres, to the right is positive, the whole bend 90 degrees");
		std::vector<Pt> back = bend, ring;
		std::reverse(back.begin(), back.end());
		CHECK(std::fabs(turn_angles(back, 20.0, false)[263] + 28.65) < 0.3, "turn angle: the same bend the other way is to the left");
		for (int i = 0; i <= 200; i++) ring.push_back({ 20.0 * std::cos(i * 0.0314159265358979), 20.0 * std::sin(i * 0.0314159265358979), 0.f });
		bool even = true;
		for (double v : turn_angles(ring, 20.0, true)) even = even && std::fabs(v - 57.3) < 1.5;
		CHECK(even && std::fabs(turn_angles(ring, 1000.0, true)[7] - 360.0) < 2.0, "turn angle: on a closed path no seam, a full circle is 360");

		// pieces with rules in a row
		using namespace sc::bent;
		auto ids = [](const std::vector<Placed> &v) {
			std::string o;
			for (const Placed &q : v) o += (char)('a' + q.id);
			return o;
		};
		auto gapless = [](const std::vector<Placed> &v, double from, double to) {
			double at = from;
			for (const Placed &q : v) {
				if (std::fabs(q.from - at) > 1e-6) return false;
				at += q.length;
			}
			return std::fabs(at - to) < 1e-6;
		};
		Set kit; // a: 10 m everywhere; b: 2 m between 40 and 60
		kit.middle = { { 0, 10.0, true } };
		kit.ruled = { { 1, 2.0, true } };
		kit.holds = [](int, double a, double b) { return 0.5 * (a + b) >= 40.0 && 0.5 * (a + b) <= 60.0; };
		std::vector<Placed> row = layout(100.0, {}, kit, true);
		CHECK(ids(row) == "aaaabbbbbbbbbbaaaa" && gapless(row, 0, 100), "pieces with rules: they stand where their rules hold, the others everywhere else, no gaps");
		kit.middle.push_back({ 2, 10.0, true });
		CHECK(ids(layout(100.0, {}, kit, true)) == "acacbbbbbbbbbbacac", "pieces with rules: the others go on taking turns");
		kit.ruled.push_back({ 3, 5.0, true });
		kit.holds = [](int i, double a, double b) { const double m = 0.5 * (a + b); return i == 0 ? m >= 40.0 && m <= 50.0 : m >= 40.0 && m <= 60.0; };
		CHECK(ids(layout(100.0, {}, kit, true)) == "acacbbbbbddacac", "pieces with rules: where several hold, the first in the list");
		row = layout_open(100.0, {}, { { 44.0, 50.0 } }, kit, true, false);
		CHECK(ids(row) == "acacbbddacac" && row[4].from >= 39.0 && row[6].from == 50.0, "pieces with rules: asked about places on the whole row, also behind an opening");
		Set only;
		only.ruled = { { 0, 3.0, true } };
		only.between = { 1, 0.2, false };
		only.holds = [](int, double a, double b) { return 0.5 * (a + b) <= 9.0; };
		row = layout(10.0, {}, only, true);
		CHECK(ids(row) == "ababa" && gapless(row, 0, 10), "pieces with rules: a row of nothing else is filled to its end, posts between them");
		kit = Set();
		kit.middle = { { 0, 10.0, true } };
		CHECK(ids(layout(100.0, {}, kit, true)) == "aaaaaaaaaa", "pieces with rules: none, and the row is as before");

		// pieces on their own
		auto ats = [](const std::vector<SpotAt> &v) {
			std::vector<double> o;
			for (const SpotAt &q : v) o.push_back(q.at);
			return o;
		};
		typedef std::vector<double> D;
		CHECK(ats(spots(10, 50, SPOT_START, 5, true, false)) == D({ 10 }) && ats(spots(10, 50, SPOT_MIDDLE, 5, true, false)) == D({ 30 }) && ats(spots(10, 50, SPOT_END, 5, true, false)) == D({ 50 }), "spots: start, middle, end of a part");
		const std::vector<SpotAt> both = spots(10, 50, SPOT_BOTH, 5, true, false);
		CHECK(ats(both) == D({ 10, 50 }) && !both[0].end && both[1].end, "spots: at both, and which is the one at the end");
		CHECK(ats(spots(0, 50, SPOT_EVERY, 12, true, false)) == D({ 0, 12.5, 25, 37.5, 50 }) && ats(spots(0, 50, SPOT_EVERY, 20, false, false)) == D({ 0, 20, 40 }), "spots: every few metres, evenly to the end or exactly");
		CHECK(ats(spots(0, 60, SPOT_EVERY, 20, true, true)) == D({ 0, 20, 40 }) && ats(spots(0, 5, SPOT_EVERY, 20, true, false)) == D({ 2.5 }), "spots: round a closed path not twice at its seam; one in a short part");

		// metres of the centre line on the line beside it, through a bend and across a closed path's seam
		std::vector<Pt> c = bend;
		const std::vector<double> bs = arc(bend);
		for (size_t i = 0; i < c.size(); i++) c[i].cs = bs[i];
		const std::vector<Pt> side = densify(offset_line(c, std::vector<float>(c.size(), 5.f)), 0.25);
		const std::vector<double> ss = arc(side);
		const double q0 = find_cs(side, ss, 100.0), q1 = find_cs(side, ss, 100.0 + 63.0);
		CHECK(std::fabs(q0 - 100.0) < 0.3 && std::fabs(q1 - q0 - 63.0 * 45.0 / 40.0) < 0.5 && find_cs(side, ss, 500.0) < 0.0, "spots: found on a line 5 m beside the path, longer on the outside of the bend");
		std::vector<Pt> flip = side;
		std::reverse(flip.begin(), flip.end());
		CHECK(std::fabs(find_cs(flip, arc(flip), 100.0) - (ss.back() - q0)) < 1e-6, "spots: also on a line that runs the other way");
		std::vector<Pt> rc = ring;
		const std::vector<double> rs = arc(ring);
		for (size_t i = 0; i < rc.size(); i++) rc[i].cs = rs[i];
		std::vector<float> rd(rc.size(), 2.f);
		seam_on_straight(rc, rd, 2.0);
		std::vector<Pt> rl = densify(offset_line(rc, rd), 0.25);
		turn_line(rl, 33.0);
		bool grows = std::fabs(rl.back().cs - rl.front().cs - rs.back()) < 1e-6;
		for (size_t i = 1; i < rl.size(); i++) grows = grows && rl[i].cs >= rl[i - 1].cs - 1e-9 && rl[i].cs - rl[i - 1].cs < 0.6;
		CHECK(grows, "spots: on a closed path the metres go on evenly past the seam, however often it is moved");

		// a slab 7 m wide and a thin line on it, down a steep hairpin (radius 10 m, 25 %): the line must not sink in
		std::vector<Pt> pin;
		for (int i = 0; i <= 120; i++) pin.push_back({ 10.0 * std::sin(i * 0.025), 10.0 - 10.0 * std::cos(i * 0.025), (float)(-0.25 * 10.0 * i * 0.025) });
		pin = simplify(densify(pin, 0.25), 0.02, true);
		auto sheet = [](float z0, float z1, float y) {
			Surf o;
			o.pos = { 0, y, z0, 7, y, z0, 7, y, z1, 0, y, z1 };
			o.nrm = { 0, 1, 0, 0, 1, 0, 0, 1, 0, 0, 1, 0 };
			o.idx = { 0, 1, 2, 0, 2, 3 };
			return o;
		};
		auto laid = [&](const Surf &m, double reach, double tol) {
			Line l = make_line(pin, reach);
			if (tol > 0.0) refine_twist(l, reach, tol);
			Surf o;
			Piece c;
			c.size = 7.f;
			const int n = (int)std::lround(l.length() / 7.0);
			for (int i = 0; i < n; i++) {
				c.length = l.length() / n;
				c.from = i * c.length;
				sc::bent::bend(m, l, c, o);
			}
			return o;
		};
		auto under = [](const Surf &road, const Surf &paint) { // how far the road is above the paint, at the middle of the paint's triangles and edges
			double worst = -1.0;
			for (size_t i = 0; i < paint.idx.size(); i += 3)
				for (int e = 0; e < 4; e++) {
					double p[3] = { 0, 0, 0 };
					for (int k = 0; k < 3; k++)
						for (int c = 0; c < 3; c++) p[c] += paint.pos[(size_t)paint.idx[i + k] * 3 + c] * (e == 3 ? 1.0 / 3.0 : k == e ? 0.0 : 0.5);
					for (size_t q = 0; q < road.idx.size(); q += 3) {
						const float *a = &road.pos[(size_t)road.idx[q] * 3], *b = &road.pos[(size_t)road.idx[q + 1] * 3], *c = &road.pos[(size_t)road.idx[q + 2] * 3];
						const double d = (b[0] - a[0]) * (c[2] - a[2]) - (c[0] - a[0]) * (b[2] - a[2]);
						if (std::fabs(d) < 1e-9) continue;
						const double u = ((p[0] - a[0]) * (c[2] - a[2]) - (c[0] - a[0]) * (p[2] - a[2])) / d, v = ((b[0] - a[0]) * (p[2] - a[2]) - (p[0] - a[0]) * (b[2] - a[2])) / d;
						if (u < 0.0 || v < 0.0 || u + v > 1.0) continue;
						const double y = a[1] + u * (b[1] - a[1]) + v * (c[1] - a[1]) - p[1];
						if (std::fabs(y) < 1.0) worst = std::max(worst, y);
					}
				}
			return worst;
		};
		double sunk = -1.0, was = -1.0;
		size_t many = 0, few = 0;
		for (int way = 0; way < 2; way++) { // round to the right and to the left: the fold goes down in one, up in the other
			if (way) for (Pt &q : pin) q.z = -q.z;
			const Surf slab = laid(sheet(-3.5f, 3.5f, 0.05f), 3.5, 0.003), folded = laid(sheet(-3.5f, 3.5f, 0.05f), 3.5, 0.0);
			many += slab.idx.size();
			few += folded.idx.size();
			for (float z : { -3.25f, 0.f, 1.7f }) {
				const Surf line = laid(sheet(z - 0.06f, z + 0.06f, 0.055f), 3.31, 0.003);
				sunk = std::max(sunk, under(slab, line));
				was = std::max(was, under(folded, line));
			}
		}
		printf("      (the road above the line: %.4f m, undivided %.4f m)\n", sunk, was);
		CHECK(was > 0.02 && sunk < 0.0, "twist: a line 5 mm above a wide road stays above it down a steep hairpin (without the division it sinks in)");
		Line gentle = make_line(pin, 0.2), same_line = gentle;
		refine_twist(gentle, 0.2, 0.003);
		std::vector<Pt> level = pin;
		for (Pt &q : level) q.y = 0.f;
		Line even_line = make_line(level, 3.5);
		const size_t count = even_line.seg.size();
		refine_twist(even_line, 3.5, 0.003);
		CHECK(gentle.seg.size() == same_line.seg.size() && even_line.seg.size() == count && many < few * 25, "twist: narrow meshes and level roads stay as they were");
		Surf arrow; // points along +X, its right side is +Z
		arrow.pos = { 1, 0, 0, 0, 0, 1 };
		const Surf quarter = rotated(arrow, 1.5707963267948966), half = rotated(arrow, 3.141592653589793);
		CHECK(std::fabs(quarter.pos[2] + 1.f) < 1e-6f && std::fabs(quarter.pos[3] - 1.f) < 1e-6f && std::fabs(half.pos[0] + 1.f) < 1e-6f && std::fabs(half.pos[5] + 1.f) < 1e-6f, "spots: turned counter-clockwise seen from above");
	}

	printf(fails ? "\n%d FAILED\n" : "\nALL PASSED\n", fails);
	return fails;
}
