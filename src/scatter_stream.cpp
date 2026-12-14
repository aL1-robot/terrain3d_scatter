// S1: layers drawn only near the camera (ScatterLayer.stream_near_camera).
//
// Terrain3D keeps every stored instance in video memory, however far away, so a dense layer over a large area (grass:
// millions of instances) can fill the graphics card. A streamed layer is never stored. Its cells around the camera are
// generated on worker threads with the same generator as the normal scatter (same rules, same positions) and drawn straight
// through the RenderingServer, one MultiMesh per cell, mesh and LOD, set up like Terrain3D's instancer does it (LOD ranges,
// fade margin, shadows per LOD, materials, visibility layers). Cells beyond the mesh's last LOD range are freed.
//
// The generator reads a snapshot of the terrain as it is now (paths, carves and mounds already in it), rebuilt whenever the
// normal scatter has been busy (settings, areas or terrain changed) and then idle for a moment.

#include "terrain_scatter.h"

#include <algorithm>
#include <cmath>
#include <cstring>

#include <godot_cpp/classes/camera3d.hpp>
#include <godot_cpp/classes/engine.hpp>
#include <godot_cpp/classes/image.hpp>
#include <godot_cpp/classes/material.hpp>
#include <godot_cpp/classes/mesh.hpp>
#include <godot_cpp/classes/rendering_server.hpp>
#include <godot_cpp/classes/time.hpp>
#include <godot_cpp/classes/world3d.hpp>
#include <godot_cpp/classes/worker_thread_pool.hpp>
#include <godot_cpp/variant/callable_method_pointer.hpp>
#include <godot_cpp/core/object.hpp>
#include <godot_cpp/variant/utility_functions.hpp>

using namespace godot;

bool build_path_def(const TerrainPath *p_path, const sc::TerrainView *p_terrain, sc::PathDef &r_def, const sc::PathDef *p_parent);
void path_layer_rules(const TerrainPath *p_path, const TerrainScatter *p_for, sc::PathDef &r_def);

namespace {
constexpr int CELL = 32; // Terrain3DInstancer::CELL_SIZE (pixels)
constexpr int JOB_CELLS = 16; // cells per worker batch: small, so the nearest cells show up first
constexpr float MAX_RADIUS = 512.f; // more would mean thousands of cells; a dense layer that far is the problem S1 solves
constexpr float IDLE_BEFORE_REBUILD = 0.25f; // s the normal scatter must be idle before the snapshot is rebuilt
constexpr int FLOATS = 16; // per instance: 3x4 transform (rows) + colour

uint64_t mix(uint64_t h, uint64_t v) { return sc::splitmix64(h ^ (v + 0x9E3779B97F4A7C15ull + (h << 6) + (h >> 2))); }
uint64_t mixf(uint64_t h, float f) {
	uint32_t u;
	std::memcpy(&u, &f, 4);
	return mix(h, u);
}

// Distance in XZ from p to the cell's square.
float cell_distance(int cx, int cz, float cs, const Vector3 &p) {
	const float x0 = cx * cs, z0 = cz * cs;
	const float dx = std::max({ x0 - p.x, 0.f, p.x - (x0 + cs) });
	const float dz = std::max({ z0 - p.z, 0.f, p.z - (z0 + cs) });
	return std::sqrt(dx * dx + dz * dz);
}
} // namespace

float TerrainScatter::StreamMeshInfo::reach() const {
	return ranges[std::min(std::max(last_lod, 0), 9)] + fade_margin;
}

bool TerrainScatter::has_stream_layers() const {
	auto check = [](const Ref<ScatterProfile> &p_prof) {
		if (p_prof.is_null()) return false;
		const Array layers = p_prof->get_layers();
		for (int i = 0; i < layers.size(); i++) {
			Ref<ScatterLayer> l = layers[i];
			if (l.is_valid() && l->get_stream_near_camera() && p_prof->layer_is_active(l.ptr())) return true;
		}
		return false;
	};
	if (check(profile)) return true;
	for (TerrainArea *v : find_shapes()) // 1.1: paths have profiles too
		if (v->get_enabled() && check(v->get_profile())) return true;
	return false;
}

// The terrain as Terrain3D holds it now (every node's changes included), with the ground paint of this node and the
// later ones taken back out like the normal scatter does, so texture filters see the same ground. The paths of the
// earlier nodes and this node's own, for the layers' path rules.
void TerrainScatter::build_stream_terrain(Snapshot &r_snap, Object *p_data) {
	std::vector<const sc::PaintStore *> unpaint;
	const std::vector<TerrainScatter *> st = get_stack();
	{
		bool mine = st.empty();
		for (TerrainScatter *ts : st) {
			if (ts == this) mine = true;
			if (!mine) continue;
			const sc::PaintStore &pp = ts->terrain_paint();
			if (!pp.empty()) unpaint.push_back(&pp);
		}
		if (st.empty() && !terrain_paint().empty()) unpaint.push_back(&paint);
	}
	Array regions = p_data->call("get_regions_active");
	for (int i = 0; i < regions.size(); i++) {
		Object *ro = regions[i];
		if (!ro) continue;
		Vector2i loc = ro->call("get_location");
		Ref<Image> hm = ro->call("get_height_map");
		Ref<Image> cm = ro->call("get_control_map");
		if (hm.is_null() || hm->get_format() != Image::FORMAT_RF || hm->get_width() != r_snap.region_size) continue;
		PackedByteArray hb = hm->get_data();
		r_snap.keep_alive.push_back(hb);
		const float *hp = reinterpret_cast<const float *>(hb.ptr());
		const uint32_t *cp = nullptr;
		if (cm.is_valid() && cm->get_format() == Image::FORMAT_RF && cm->get_width() == r_snap.region_size) {
			PackedByteArray cb = cm->get_data();
			if (!unpaint.empty()) {
				uint32_t *cw = reinterpret_cast<uint32_t *>(cb.ptrw());
				for (const sc::PaintStore *pp : unpaint) pp->restore_into_region(loc.x, loc.y, r_snap.region_size, cw);
			}
			r_snap.keep_alive.push_back(cb);
			cp = reinterpret_cast<const uint32_t *>(r_snap.keep_alive.back().ptr());
		}
		r_snap.terrain.add_region(loc.x, loc.y, hp, cp);
	}
	auto field = std::make_shared<sc::PathField>();
	auto add_paths = [&](TerrainScatter *p_node) {
		for (TerrainPath *pth : p_node->find_paths()) {
			sc::PathDef d;
			if (pth->get_enabled() && build_path_def(pth, nullptr, d, nullptr)) {
				path_layer_rules(pth, this, d);
				field->paths.push_back(std::move(d));
			}
		}
	};
	bool own_done = false;
	for (TerrainScatter *ts : st) {
		add_paths(ts);
		if (ts == this) {
			own_done = true;
			break;
		}
	}
	if (!own_done) add_paths(this);
	if (!field->paths.empty()) {
		field->build();
		r_snap.scatter_paths = field;
		for (auto &vs : r_snap.volumes) vs->scene.paths = field;
	}
}

// What the streamed mesh ids look like in the Terrain3D asset dock. r_hash changes when anything that is drawn changes.
bool TerrainScatter::stream_read_meshes(std::map<int, StreamMeshInfo> &r_out, uint64_t &r_hash) const {
	r_out.clear();
	r_hash = 0x5157ull;
	if (!stream_snap) return false;
	Object *terrain = get_terrain();
	if (!terrain) return false;
	Object *assets = terrain->call("get_assets");
	if (!assets) return false;
	std::set<int> ids;
	for (const auto &vs : stream_snap->volumes)
		for (size_t l = 0; l < vs->scene.layers.size() && l < vs->layer_mesh_ids.size(); l++)
			if (vs->scene.layers[l].emit)
				for (int id : vs->layer_mesh_ids[l]) ids.insert(id);
	for (int id : ids) {
		Ref<Resource> ma = assets->call("get_mesh_asset", id);
		if (ma.is_null()) continue;
		StreamMeshInfo m;
		m.id = id;
		m.enabled = ma->has_method("is_enabled") ? (bool)ma->call("is_enabled") : true;
		m.last_lod = std::min(9, std::max(0, (int)ma->call("get_last_lod")));
		m.last_shadow_lod = (int)ma->call("get_last_shadow_lod");
		m.cast_shadows = (int)ma->call("get_cast_shadows");
		m.fade_margin = (float)(double)ma->call("get_fade_margin");
		m.layers = (uint32_t)(int64_t)ma->call("get_visibility_layers");
		m.height_offset = (float)(double)ma->call("get_height_offset");
		m.material_override = ma->call("get_material_override");
		if (ma->has_method("get_material_overlay")) m.material_overlay = ma->call("get_material_overlay");
		for (int lod = 0; lod <= m.last_lod; lod++) {
			m.ranges[lod] = (float)(double)ma->call("get_lod_range", lod);
			Ref<Resource> mesh = ma->call("get_mesh", lod);
			m.meshes.push_back(mesh);
		}
		uint64_t h = mix(r_hash, (uint64_t)id);
		h = mix(h, m.enabled);
		h = mix(h, (uint64_t)m.last_lod);
		h = mix(h, (uint64_t)(m.last_shadow_lod + 16));
		h = mix(h, (uint64_t)m.cast_shadows);
		h = mix(h, m.layers);
		h = mixf(h, m.fade_margin);
		h = mixf(h, m.height_offset);
		for (int lod = 0; lod <= m.last_lod; lod++) {
			h = mixf(h, m.ranges[lod]);
			h = mix(h, m.meshes[lod].is_valid() ? m.meshes[lod]->get_rid().get_id() : 0);
		}
		h = mix(h, m.material_override.is_valid() ? m.material_override->get_rid().get_id() : 0);
		h = mix(h, m.material_overlay.is_valid() ? m.material_overlay->get_rid().get_id() : 0);
		r_hash = h;
		r_out[id] = std::move(m);
	}
	return !r_out.empty();
}

void TerrainScatter::stream_rebuild() {
	stream_dirty = false;
	if (!is_inside_tree() || !has_stream_layers()) {
		stream_clear();
		stream_snap.reset();
		stream_meshes.clear();
		return;
	}
	const uint64_t t0 = Time::get_singleton()->get_ticks_usec();
	stream_build = true;
	const bool was_quiet = quiet_build;
	quiet_build = true; // the normal scatter already warns about the same settings
	std::shared_ptr<Snapshot> snap = build_snapshot(true);
	quiet_build = was_quiet;
	stream_build = false;
	if (!snap || snap->volumes.empty()) {
		stream_clear();
		stream_snap.reset();
		stream_meshes.clear();
		return;
	}
	stream_snap = snap;
	stream_generation++; // drawn cells stay until their replacement is ready
	std::map<int, StreamMeshInfo> meshes;
	uint64_t hash = 0;
	stream_read_meshes(meshes, hash);
	if (hash != stream_mesh_hash) { // what a cell looks like changed: draw every cell anew
		stream_clear();
		stream_mesh_hash = hash;
	}
	stream_meshes = std::move(meshes);
	stream_radius = 0.f;
	for (const auto &kv : stream_meshes)
		if (kv.second.enabled) stream_radius = std::max(stream_radius, kv.second.reach());
	if (stream_radius > MAX_RADIUS) {
		if (!stream_radius_warned) {
			stream_radius_warned = true;
			UtilityFunctions::push_warning("TerrainScatter: a stream_near_camera layer's mesh is visible to ", stream_radius, " m (its last LOD range in the Terrain3D asset dock). Streaming is limited to ", MAX_RADIUS, " m; lower the range for dense layers.");
		}
		stream_radius = MAX_RADIUS;
	}
	if (debug_log) UtilityFunctions::print("TerrainScatter: stream snapshot rebuilt in ", (Time::get_singleton()->get_ticks_usec() - t0) / 1000.0, " ms, ", (int64_t)stream_meshes.size(), " streamed mesh(es), radius ", stream_radius, " m.");
}

void TerrainScatter::stream_free_cell(StreamCell &r_cell) {
	RenderingServer *rs = RenderingServer::get_singleton();
	for (StreamDraw &d : r_cell.draws) {
		if (d.inst.is_valid()) rs->free_rid(d.inst);
		if (d.mm.is_valid()) rs->free_rid(d.mm);
	}
	stream_instances -= r_cell.instances;
	r_cell.draws.clear();
	r_cell.instances = 0;
}

void TerrainScatter::stream_clear() {
	if (stream_job) {
		if (stream_job->group_id >= 0) WorkerThreadPool::get_singleton()->wait_for_group_task_completion(stream_job->group_id);
		stream_job.reset();
	}
	for (auto &kv : stream_cells) stream_free_cell(kv.second);
	stream_cells.clear();
	stream_instances = 0;
}

void TerrainScatter::run_stream_job(int p_index) {
	StreamJob *j = stream_job.get();
	const Snapshot &snap = *j->snap;
	StreamCellOut &out = j->out[p_index];
	out.cx = j->cells[p_index].x;
	out.cz = j->cells[p_index].y;
	std::vector<int> ids;
	std::vector<std::vector<float>> bufs;
	for (const auto &vs : snap.volumes) {
		sc::CellGenerator gen(vs->scene);
		const sc::CellResult r = gen.generate(out.cx, out.cz);
		for (size_t l = 0; l < r.per_layer.size(); l++) {
			if (r.per_layer[l].empty()) continue;
			for (const sc::Instance &in : r.per_layer[l]) {
				const int mid = vs->layer_mesh_ids[l][in.mesh_slot];
				size_t k = std::find(ids.begin(), ids.end(), mid) - ids.begin();
				if (k == ids.size()) {
					ids.push_back(mid);
					bufs.emplace_back();
				}
				const size_t mi = std::find(snap.mesh_ids.begin(), snap.mesh_ids.end(), mid) - snap.mesh_ids.begin();
				const float off = mi < snap.mesh_height_offset.size() ? snap.mesh_height_offset[mi] : 0.f;
				const float *b = in.b; // basis columns x, y, z; the buffer wants rows
				const float ox = in.ox + b[3] * off, oy = in.oy + b[4] * off, oz = in.oz + b[5] * off; // as apply_cell
				const sc::LayerParams &L = vs->scene.layers[l];
				const float v[FLOATS] = { b[0], b[3], b[6], ox, b[1], b[4], b[7], oy, b[2], b[5], b[8], oz, in.color,
					in.color, in.color, L.wind_on ? L.wind_a : 1.f }; // W1: A = wind table slots
				bufs[k].insert(bufs[k].end(), v, v + FLOATS);
			}
		}
	}
	for (size_t k = 0; k < ids.size(); k++) out.meshes.push_back({ ids[k], std::move(bufs[k]) });
}

void TerrainScatter::stream_apply(const StreamCellOut &p_out, uint64_t p_generation) {
	StreamCell &cell = stream_cells[{ p_out.cx, p_out.cz }];
	StreamCell old = std::move(cell); // freed after the new draws exist: no gap
	cell = StreamCell();
	cell.generation = p_generation;
	RenderingServer *rs = RenderingServer::get_singleton();
	Ref<World3D> world = get_world_3d();
	const RID scenario = world.is_valid() ? world->get_scenario() : RID();
	for (const auto &mb : p_out.meshes) {
		auto it = stream_meshes.find(mb.first);
		if (it == stream_meshes.end() || !it->second.enabled || mb.second.empty() || !scenario.is_valid()) continue;
		const StreamMeshInfo &m = it->second;
		const int n = (int)(mb.second.size() / FLOATS);
		PackedFloat32Array buf;
		buf.resize((int64_t)mb.second.size());
		std::memcpy(buf.ptrw(), mb.second.data(), mb.second.size() * sizeof(float));
		AABB master;
		bool have_master = false;
		for (int lod = 0; lod <= m.last_lod; lod++) {
			// as Terrain3DInstancer: shadows-only assets skip LODs past their last shadow LOD
			if (m.cast_shadows == RenderingServer::SHADOW_CASTING_SETTING_SHADOWS_ONLY && lod > m.last_shadow_lod) continue;
			Ref<Mesh> mesh = lod < (int)m.meshes.size() ? Ref<Mesh>(m.meshes[lod]) : Ref<Mesh>();
			if (mesh.is_null()) continue;
			StreamDraw d;
			d.mm = rs->multimesh_create();
			rs->multimesh_allocate_data(d.mm, n, RenderingServer::MULTIMESH_TRANSFORM_3D, true, false, false);
			rs->multimesh_set_mesh(d.mm, mesh->get_rid());
			rs->multimesh_set_buffer(d.mm, buf);
			d.inst = rs->instance_create();
			rs->instance_set_scenario(d.inst, scenario);
			rs->instance_set_base(d.inst, d.mm);
			rs->instance_set_layer_mask(d.inst, m.layers);
			int shadows = m.cast_shadows;
			if (shadows != RenderingServer::SHADOW_CASTING_SETTING_OFF && shadows != RenderingServer::SHADOW_CASTING_SETTING_SHADOWS_ONLY && lod > m.last_shadow_lod)
				shadows = RenderingServer::SHADOW_CASTING_SETTING_OFF;
			rs->instance_geometry_set_cast_shadows_setting(d.inst, (RenderingServer::ShadowCastingSetting)shadows);
			rs->instance_geometry_set_material_override(d.inst, m.material_override.is_valid() ? m.material_override->get_rid() : RID());
			rs->instance_geometry_set_material_overlay(d.inst, m.material_overlay.is_valid() ? m.material_overlay->get_rid() : RID());
			// LOD ranges and fade like Terrain3DInstancer::_set_mmi_lod_ranges
			float begin = lod == 0 ? 0.f : m.ranges[lod - 1];
			float end = m.ranges[lod];
			const float margin = m.fade_margin;
			if (margin > 0.f) {
				begin = std::max(begin < 0.001f ? 0.f : begin - margin, 0.f);
				end = std::max(end < 0.001f ? 0.f : end + margin, 0.f);
				rs->instance_geometry_set_visibility_range(d.inst, begin, end, begin < 0.001f ? 0.f : margin, end < 0.001f ? 0.f : margin, RenderingServer::VISIBILITY_RANGE_FADE_SELF);
			} else {
				rs->instance_geometry_set_visibility_range(d.inst, begin, end, 0.f, 0.f, RenderingServer::VISIBILITY_RANGE_FADE_DISABLED);
			}
			// every LOD gets the first one's bounds, so transitions never leave a gap (as Terrain3D)
			if (!have_master) {
				master = rs->multimesh_get_aabb(d.mm);
				have_master = true;
			} else {
				rs->multimesh_set_custom_aabb(d.mm, master);
			}
			rs->instance_set_custom_aabb(d.inst, master);
			cell.draws.push_back(d);
		}
		if (have_master) cell.instances += n;
	}
	stream_instances += cell.instances;
	stream_free_cell(old);
}

void TerrainScatter::stream_start_job(const Vector3 &p_camera) {
	const float cs = CELL * stream_snap->vertex_spacing;
	const int span = (int)std::ceil(stream_radius / cs) + 1;
	const int ccx = (int)std::floor(p_camera.x / cs), ccz = (int)std::floor(p_camera.z / cs);
	std::vector<std::pair<float, Vector2i>> want;
	for (int cz = ccz - span; cz <= ccz + span; cz++)
		for (int cx = ccx - span; cx <= ccx + span; cx++) {
			const float d = cell_distance(cx, cz, cs, p_camera);
			if (d > stream_radius) continue;
			auto it = stream_cells.find({ cx, cz });
			if (it != stream_cells.end() && it->second.generation == stream_generation) continue;
			// a missing cell before an outdated one at the same distance: something is better than nothing
			want.push_back({ d + (it == stream_cells.end() ? 0.f : 0.5f * cs), Vector2i(cx, cz) });
		}
	if (want.empty()) return;
	std::sort(want.begin(), want.end(), [](const auto &a, const auto &b) { return a.first < b.first; });
	auto j = std::make_unique<StreamJob>();
	j->snap = stream_snap;
	j->generation = stream_generation;
	for (size_t i = 0; i < want.size() && (int)i < JOB_CELLS; i++) j->cells.push_back(want[i].second);
	j->out.resize(j->cells.size());
	stream_job = std::move(j);
	stream_job->group_id = WorkerThreadPool::get_singleton()->add_group_task(callable_mp(this, &TerrainScatter::run_stream_job), (int)stream_job->cells.size(), -1, false, "TerrainScatter stream");
}

void TerrainScatter::stream_process(double p_delta) {
	if (stream_cleared) { // S1: after Clear all, nothing streams until the next scatter run
		if (stream_job || !stream_cells.empty()) stream_clear();
		return;
	}
	// the snapshot is stale while the normal scatter works (settings, areas or the terrain changed)
	if (!dirty.empty() || batch || !pending.empty()) {
		stream_dirty = true;
		stream_idle = 0.f;
	} else {
		stream_idle += (float)p_delta;
	}
	stream_poll -= (float)p_delta;
	if (stream_poll <= 0.f) { // asset dock edits (ranges, shadows, materials) and layers switched on or off
		stream_poll = 0.5f;
		if (stream_snap) {
			std::map<int, StreamMeshInfo> meshes;
			uint64_t hash = 0;
			stream_read_meshes(meshes, hash);
			if (hash != stream_mesh_hash) stream_dirty = true;
		} else if (!stream_dirty && has_stream_layers()) {
			stream_dirty = true;
		}
	}

	if (stream_job) {
		WorkerThreadPool *pool = WorkerThreadPool::get_singleton();
		if (!pool->is_group_task_completed(stream_job->group_id)) return;
		pool->wait_for_group_task_completion(stream_job->group_id);
		std::unique_ptr<StreamJob> j = std::move(stream_job);
		for (const StreamCellOut &o : j->out) stream_apply(o, j->generation);
	}

	if (stream_kick >= 0.f) { // a change the stream can show now; debounced so a drag rebuilds once it pauses
		stream_kick += (float)p_delta;
		if (stream_kick >= IDLE_BEFORE_REBUILD) {
			stream_kick = -1.f;
			stream_rebuild();
		}
	}
	if (stream_dirty && stream_idle >= IDLE_BEFORE_REBUILD) stream_rebuild();
	if (!stream_snap || stream_meshes.empty()) return;

	Object *terrain = get_terrain();
	Camera3D *cam = terrain ? Object::cast_to<Camera3D>((Object *)terrain->call("get_camera")) : nullptr;
	if (!cam || !cam->is_inside_tree()) return;
	const Vector3 p = cam->get_global_position();

	// cells well out of range go (one cell of slack, so walking along a cell border doesn't churn)
	const float cs = CELL * stream_snap->vertex_spacing;
	for (auto it = stream_cells.begin(); it != stream_cells.end();) {
		if (cell_distance(it->first.first, it->first.second, cs, p) > stream_radius + cs) {
			stream_free_cell(it->second);
			it = stream_cells.erase(it);
		} else {
			++it;
		}
	}
	stream_start_job(p);
}

Dictionary TerrainScatter::get_stream_stats() const {
	Dictionary d;
	int64_t cells = 0;
	for (const auto &kv : stream_cells)
		if (kv.second.instances > 0) cells++;
	d["cells"] = cells;
	d["instances"] = stream_instances;
	d["radius"] = stream_radius;
	d["busy"] = !stream_cleared && (stream_job != nullptr || stream_dirty); // paused after Clear all: nothing to wait for
	d["cleared"] = stream_cleared;
	return d;
}
