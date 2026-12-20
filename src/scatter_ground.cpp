// The ground a snapshot starts from, kept between snapshots. On a big terrain a path edit changes a handful of regions: the
// others are recognised (their map buffers are the ones seen last time) and neither copied, compared nor hashed again. What
// is expensive and missing (the first edit after opening a scene) is worked out on worker threads while the run waits.
#include "terrain_scatter.h"

#include <algorithm>
#include <cmath>
#include <cstring>

#include <godot_cpp/classes/engine.hpp>
#include <godot_cpp/classes/os.hpp>
#include <godot_cpp/classes/time.hpp>
#include <godot_cpp/classes/worker_thread_pool.hpp>
#include <godot_cpp/variant/utility_functions.hpp>

using namespace godot;

// Terrain3D's height is the sum of your terrain and every delta, so a start worked out from it again differs by rounding.
// Differences below this are not a change.
static constexpr float START_TOLERANCE = 1e-3f;

void scatter_parallel(int p_n, const std::function<void(int)> &p_fn) {
	static const int cores = OS::get_singleton()->get_processor_count();
	if (p_n <= 1 || cores <= 2) { // (a task that waits for others must not be the pool's only thread)
		for (int i = 0; i < p_n; i++) p_fn(i);
		return;
	}
	WorkerThreadPool *pool = WorkerThreadPool::get_singleton();
	const int64_t id = pool->add_native_group_task([](void *p_f, uint32_t i) { (*static_cast<const std::function<void(int)> *>(p_f))((int)i); }, const_cast<std::function<void(int)> *>(&p_fn), p_n, -1, true, "TerrainScatter ground");
	pool->wait_for_group_task_completion(id);
}

// ------------------------------------------------------------------ the snapshot's maps
float *TerrainScatter::Snapshot::height_rw(int p_rx, int p_rz) {
	auto it = terrain.regions.find(sc::TerrainView::key(p_rx, p_rz));
	if (it == terrain.regions.end() || !it->second.height) return nullptr;
	it->second.height_hash = 0;
	std::shared_ptr<float> &o = own_heights[{ p_rx, p_rz }];
	if (!o) {
		const size_t n = (size_t)region_size * region_size;
		o = std::shared_ptr<float>(new float[n], std::default_delete<float[]>());
		std::memcpy(o.get(), it->second.height, n * sizeof(float));
		it->second.height = o.get();
	}
	return o.get();
}

uint32_t *TerrainScatter::Snapshot::control_rw(int p_rx, int p_rz) {
	auto it = terrain.regions.find(sc::TerrainView::key(p_rx, p_rz));
	if (it == terrain.regions.end() || !it->second.control) return nullptr;
	it->second.control_hash = it->second.hole_hash = 0;
	std::shared_ptr<uint32_t> &o = own_controls[{ p_rx, p_rz }];
	if (!o) {
		const size_t n = (size_t)region_size * region_size;
		o = std::shared_ptr<uint32_t>(new uint32_t[n], std::default_delete<uint32_t[]>());
		std::memcpy(o.get(), it->second.control, n * sizeof(uint32_t));
		it->second.control = o.get();
	}
	return o.get();
}

void TerrainScatter::Snapshot::hash_regions() {
	std::vector<sc::RegionView *> todo;
	for (auto &kv : terrain.regions)
		if ((kv.second.height && !kv.second.height_hash) || (kv.second.control && !kv.second.hole_hash)) todo.push_back(&kv.second);
	const size_t n = (size_t)region_size * region_size;
	scatter_parallel((int)todo.size(), [&](int i) {
		sc::RegionView &v = *todo[i];
		if (v.height && !v.height_hash) v.height_hash = sc::region_height_hash(v.height, n);
		if (v.control && !v.hole_hash) v.hole_hash = sc::region_hole_hash(v.control, n);
	});
}

// ------------------------------------------------------------------ regions as they start
// What the stores hold in one region (0 = nothing).
template <typename Cells, typename Add>
static void hash_region_cells(sc::Hasher &r_h, bool &r_any, const Cells &p_cells, int p_rx, int p_rz, int p_per, const Add &p_add) {
	const int cx0 = p_rx * p_per, cz0 = p_rz * p_per;
	for (int cx = cx0; cx < cx0 + p_per; cx++)
		for (auto it = p_cells.lower_bound({ cx, cz0 }); it != p_cells.end() && it->first.first == cx && it->first.second < cz0 + p_per; ++it) {
			r_any = true;
			r_h.i(cx);
			r_h.i(it->first.second);
			p_add(it->second);
		}
}

// Brings ground_regions up to date with Terrain3D's maps and this node's record of its changes. A map's buffer is shared
// with the image (copy on write): as long as it is the same buffer, nothing was written to it.
void TerrainScatter::refresh_ground(Object *p_data, int p_region_size, const std::vector<const sc::DeltaStore *> &p_subtract, const std::vector<const sc::PaintStore *> &p_unpaint) {
	struct Job {
		std::pair<int, int> key;
		PackedByteArray h, c;
		const uint8_t *hp = nullptr, *cp = nullptr;
		GroundRegion *g = nullptr;
	};
	std::vector<Job> jobs;
	std::set<std::pair<int, int>> have;
	const Array regions = p_data->call("get_regions_active");
	for (int i = 0; i < regions.size(); i++) {
		Object *ro = regions[i];
		if (!ro) continue;
		const Vector2i loc = ro->call("get_location");
		const Ref<Image> hm = ro->call("get_height_map"), cm = ro->call("get_control_map");
		if (hm.is_null() || hm->get_format() != Image::FORMAT_RF || hm->get_width() != p_region_size) continue;
		Job j;
		j.key = { loc.x, loc.y };
		j.h = hm->get_data();
		j.hp = j.h.ptr();
		if (cm.is_valid() && cm->get_format() == Image::FORMAT_RF && cm->get_width() == p_region_size) {
			j.c = cm->get_data();
			j.cp = j.c.ptr();
		}
		have.insert(j.key);
		jobs.push_back(j);
	}
	for (auto it = ground_regions.begin(); it != ground_regions.end();) it = have.count(it->first) ? std::next(it) : ground_regions.erase(it);
	for (Job &j : jobs) j.g = &ground_regions[j.key];
	const size_t n = (size_t)p_region_size * p_region_size;
	const int per = p_region_size / sc::DeltaStore::N;
	scatter_parallel((int)jobs.size(), [&](int i) {
		Job &j = jobs[i];
		GroundRegion &g = *j.g;
		const int rx = j.key.first, rz = j.key.second;
		sc::Hasher dh, ph;
		bool any_d = false, any_p = false;
		for (const sc::DeltaStore *d : p_subtract) hash_region_cells(dh, any_d, d->cells, rx, rz, per, [&](const std::vector<float> &v) { dh.vec(v); });
		for (const sc::PaintStore *p : p_unpaint) {
			hash_region_cells(ph, any_p, p->cells, rx, rz, per, [&](const sc::PaintCell &v) {
				ph.vec(v.orig);
				ph.vec(v.written);
				ph.vec(v.on);
			});
			hash_region_cells(ph, any_p, p->rule_cells, rx, rz, per, [&](const sc::RuleCell &v) { ph.vec(v.w); });
		}
		const uint64_t fd = any_d ? dh.h | 1 : 0, fp = any_p ? ph.h | 1 : 0;
		if (j.hp != g.raw_hp || fd != g.delta_print || !g.h) {
			if (j.hp != g.raw_hp || !g.raw_h_hash) g.raw_h_hash = sc::region_height_hash(reinterpret_cast<const float *>(j.hp), n);
			std::shared_ptr<const float> h;
			if (any_d) {
				std::shared_ptr<float> o(new float[n], std::default_delete<float[]>());
				std::memcpy(o.get(), j.hp, n * sizeof(float));
				for (const sc::DeltaStore *d : p_subtract) d->add_into_region(rx, rz, p_region_size, o.get(), -1.f);
				h = o;
			} else {
				h = std::shared_ptr<const float>(std::make_shared<PackedByteArray>(j.h), reinterpret_cast<const float *>(j.hp));
			}
			bool same = g.h && (any_d || g.delta_print != 0);
			for (size_t k = 0; same && k < n; k++) {
				const float a = g.h.get()[k], b = h.get()[k];
				same = std::fabs(a - b) <= START_TOLERANCE || (std::isnan(a) && std::isnan(b));
			}
			if (!same) {
				g.h = h;
				g.h_hash = any_d ? sc::region_height_hash(h.get(), n) : g.raw_h_hash;
			}
			g.raw_h = j.h;
			g.raw_hp = j.hp;
			g.delta_print = fd;
		}
		if (j.cp != g.raw_cp || fp != g.paint_print || (j.cp && !g.c)) {
			std::shared_ptr<const uint32_t> c;
			if (j.cp && any_p) {
				std::shared_ptr<uint32_t> o(new uint32_t[n], std::default_delete<uint32_t[]>());
				std::memcpy(o.get(), j.cp, n * sizeof(uint32_t));
				for (const sc::PaintStore *p : p_unpaint) p->restore_into_region(rx, rz, p_region_size, o.get());
				c = o;
			} else if (j.cp) {
				c = std::shared_ptr<const uint32_t>(std::make_shared<PackedByteArray>(j.c), reinterpret_cast<const uint32_t *>(j.cp));
			}
			if (!(g.c && c && std::memcmp(g.c.get(), c.get(), n * sizeof(uint32_t)) == 0)) {
				g.c = c;
				g.c_hash = c ? sc::region_control_hash(c.get(), n) : 0;
				g.hole_hash = c ? sc::region_hole_hash(c.get(), n) : 0;
			}
			g.raw_c = j.c;
			g.raw_cp = j.cp;
			g.paint_print = fp;
		}
	});
}

// Puts the regions into a snapshot. p_finished: Terrain3D's heights as they are (a stream snapshot), else without this
// node's changes.
void TerrainScatter::use_ground(Snapshot &r_snap, bool p_finished) {
	for (const auto &kv : ground_regions) {
		const GroundRegion &g = kv.second;
		sc::RegionView v;
		if (p_finished) {
			v.height = reinterpret_cast<const float *>(g.raw_hp);
			v.height_hash = g.raw_h_hash;
			r_snap.keep_alive.push_back(g.raw_h);
		} else {
			v.height = g.h.get();
			v.height_hash = g.h_hash;
			r_snap.keep.push_back(g.h);
		}
		v.control = g.c.get();
		v.control_hash = g.c_hash;
		v.hole_hash = g.hole_hash;
		if (g.c) r_snap.keep.push_back(g.c);
		r_snap.terrain.regions[sc::TerrainView::key(kv.first.first, kv.first.second)] = v;
	}
}

// ------------------------------------------------------------------ what the areas under the paths make of it
// Everything the result of p_descs on r_snap's ground depends on.
uint64_t TerrainScatter::sculpt_stage_key(const Snapshot &p_snap, const std::vector<SculptDesc> &p_descs) {
	sc::Hasher k;
	k.f(p_snap.vertex_spacing);
	k.i(p_snap.region_size);
	bool protect = false;
	std::map<uint64_t, bool> regs; // the regions they can look at, and whether at the textures too
	for (const SculptDesc &d : p_descs) {
		k.word(d.key);
		protect = protect || d.respect_protect;
		for (int rz = sc::TerrainView::floor_div(d.rect.z0, p_snap.region_size); !d.rect.empty() && rz <= sc::TerrainView::floor_div(d.rect.z1 - 1, p_snap.region_size); rz++)
			for (int rx = sc::TerrainView::floor_div(d.rect.x0, p_snap.region_size); rx <= sc::TerrainView::floor_div(d.rect.x1 - 1, p_snap.region_size); rx++) {
				bool &control = regs[sc::TerrainView::key(rx, rz)];
				control = control || d.want_control;
			}
	}
	for (const auto &r : regs) {
		const auto it = p_snap.terrain.regions.find(r.first);
		if (it == p_snap.terrain.regions.end()) continue;
		k.word(r.first);
		k.word(it->second.height_hash);
		k.word(r.second ? it->second.control_hash : it->second.hole_hash);
	}
	if (protect)
		for (const auto &m : p_snap.protect) sc::hash_mask(k, m.get());
	for (const auto &kv : p_snap.sculpt_colors) {
		k.i(kv.first.first);
		k.i(kv.first.second);
		k.vec(kv.second);
	}
	return k.h;
}

// Takes what build_sculpt made of r_snap (its own maps and cells) as the result to reuse.
std::shared_ptr<TerrainScatter::SculptStage> TerrainScatter::take_sculpt_stage(Snapshot &r_snap, const std::vector<SculptDesc> &p_descs, uint64_t p_key) {
	r_snap.hash_regions();
	auto st = std::make_shared<SculptStage>();
	st->key = p_key;
	for (const auto &kv : r_snap.own_heights) {
		const sc::RegionView &v = r_snap.terrain.regions.at(sc::TerrainView::key(kv.first.first, kv.first.second));
		st->heights[kv.first] = { kv.second, v.height_hash };
	}
	for (const auto &kv : r_snap.own_controls) st->controls[kv.first] = { kv.second, r_snap.terrain.regions.at(sc::TerrainView::key(kv.first.first, kv.first.second)).hole_hash };
	st->cells = std::make_shared<const std::map<std::pair<int, int>, Snapshot::SculptCell>>(std::move(r_snap.sculpt_cells));
	st->colors = r_snap.sculpt_colors;
	for (const SculptDesc &d : p_descs) st->caches.push_back(d.cache);
	return st;
}

void TerrainScatter::use_sculpt_stage(Snapshot &r_snap, const std::shared_ptr<const SculptStage> &p_stage) {
	for (const auto &kv : p_stage->heights) {
		sc::RegionView &v = r_snap.terrain.regions.at(sc::TerrainView::key(kv.first.first, kv.first.second));
		v.height = kv.second.first.get();
		v.height_hash = kv.second.second;
	}
	for (const auto &kv : p_stage->controls) {
		sc::RegionView &v = r_snap.terrain.regions.at(sc::TerrainView::key(kv.first.first, kv.first.second));
		v.control = kv.second.first.get();
		v.hole_hash = kv.second.second;
		v.control_hash = 0;
	}
	// from here on they are shared: a path that changes a region gets its own copy of it
	r_snap.own_heights.clear();
	r_snap.own_controls.clear();
	r_snap.sculpt_cells.clear();
	r_snap.sculpt_base = p_stage->cells;
	r_snap.sculpt_colors = p_stage->colors;
	r_snap.keep.push_back(p_stage);
}

// The areas under the paths, on r_snap's ground. False: it takes a while and was started in the background (p_async);
// build the snapshot again once ground_job is done.
bool TerrainScatter::apply_sculpts_before(const std::shared_ptr<Snapshot> &p_snap, std::vector<SculptDesc> &p_descs, bool p_async) {
	if (p_descs.empty()) {
		sculpt_stage.reset();
		sculpt_before = sc::DeltaStore();
		sculpt_before_valid = true;
		return true;
	}
	bool live = false, kept = sculpt_stage != nullptr && sculpt_stage->caches.size() == p_descs.size();
	double work = 0.0; // vertices to go over
	for (size_t i = 0; i < p_descs.size(); i++) {
		const SculptDesc &d = p_descs[i];
		live = live || (d.cache && d.cache->live);
		const bool good = !d.cache ? d.rect.empty() : d.cache->valid;
		kept = kept && good && sculpt_stage->caches[i] == d.cache;
		work += (double)(d.rect.x1 - d.rect.x0) * (d.rect.z1 - d.rect.z0);
		const size_t from = d.cache && d.cache->valid ? std::min(d.cache->hashes.size(), d.strokes.size()) : 0;
		for (size_t k = from; k < d.strokes.size(); k++)
			work += (double)d.strokes[k]->size * d.strokes[k]->size * std::max((size_t)1, d.strokes[k]->stamps.size());
	}
	const uint64_t key = sculpt_stage_key(*p_snap, p_descs);
	if (!live && kept && sculpt_stage->key == key) {
		use_sculpt_stage(*p_snap, sculpt_stage);
		return true;
	}
	if (p_async && !live && work > ASYNC_WORK && ground_retries < 4) { // (changes that keep coming: not forever)
		ground_retries++;
		auto job = std::make_unique<GroundJob>();
		job->snap = p_snap;
		job->descs = std::move(p_descs);
		job->key = key;
		ground_job = std::move(job);
		ground_job->task = WorkerThreadPool::get_singleton()->add_native_task([](void *p_job) {
			GroundJob &j = *static_cast<GroundJob *>(p_job);
			build_sculpt(*j.snap, j.descs, false);
			j.stage = take_sculpt_stage(*j.snap, j.descs, j.key);
		}, ground_job.get(), false, "TerrainScatter paint areas");
		return false;
	}
	build_sculpt(*p_snap, p_descs, false);
	std::shared_ptr<SculptStage> st = take_sculpt_stage(*p_snap, p_descs, key);
	use_sculpt_stage(*p_snap, st);
	if (live) st->key = 0; // the stroke being painted is not in the key
	finish_sculpt_stage(p_descs, st);
	return true;
}

void TerrainScatter::finish_sculpt_stage(const std::vector<SculptDesc> &p_descs, const std::shared_ptr<SculptStage> &p_stage) {
	for (const SculptDesc &d : p_descs)
		if (TerrainArea *a = Object::cast_to<TerrainArea>(UtilityFunctions::instance_from_id((int64_t)d.area_id))) a->sculpt_cache = d.cache;
	sculpt_stage = p_stage;
	sculpt_before = sc::DeltaStore();
	for (const auto &kv : *p_stage->cells) sculpt_before.put(kv.first.first, kv.first.second, kv.second.delta.data());
	sculpt_before_valid = true;
}

// ------------------------------------------------------------------ the background job
bool TerrainScatter::ground_job_done() const {
	if (!ground_job) return true;
	WorkerThreadPool *pool = WorkerThreadPool::get_singleton();
	return ground_job->group >= 0 ? pool->is_group_task_completed(ground_job->group) : pool->is_task_completed(ground_job->task);
}

// Takes its result over, waiting for it when it still runs.
void TerrainScatter::finish_ground_job() {
	if (!ground_job) return;
	std::unique_ptr<GroundJob> j = std::move(ground_job);
	WorkerThreadPool *pool = WorkerThreadPool::get_singleton();
	if (j->group >= 0) {
		pool->wait_for_group_task_completion(j->group);
		for (size_t i = 0; i < j->regions.size(); i++) rule_regions[j->regions[i]] = { j->keys[i], j->words[i], j->masks[i] };
	} else {
		pool->wait_for_task_completion(j->task);
		finish_sculpt_stage(j->descs, j->stage);
	}
	if (debug_log) UtilityFunctions::print("TerrainScatter '", get_name(), "': ", j->group >= 0 ? "texture overrides" : "paint areas", " worked out in the background in ", (Time::get_singleton()->get_ticks_usec() - j->started) / 1000.0, " ms.");
}
