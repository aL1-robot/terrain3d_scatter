#include "terrain_path.h"

#include <algorithm>
#include <cmath>

#include <godot_cpp/classes/engine.hpp>
#include <godot_cpp/classes/rendering_server.hpp>
#include <godot_cpp/classes/scene_tree.hpp>
#include <godot_cpp/classes/scene_tree_timer.hpp>
#include <godot_cpp/classes/world3d.hpp>
#include <godot_cpp/classes/resource_loader.hpp>
#include <godot_cpp/classes/resource_saver.hpp>
#include <godot_cpp/classes/dir_access.hpp>
#include <godot_cpp/classes/file_access.hpp>
#include <godot_cpp/classes/shader.hpp>
#include <godot_cpp/classes/shader_material.hpp>
#include <godot_cpp/classes/standard_material3d.hpp>
#include <godot_cpp/classes/surface_tool.hpp>
#include <godot_cpp/core/class_db.hpp>
#include <godot_cpp/variant/callable_method_pointer.hpp>

#include "core/outline_edit.h"
#include "core/path_field.h"
#include "core/river_sim.h"
#include "core/river_fall.h"
#include "core/fixed_water.h"
#include "core/river_swe.h"
#include "core/river_obstacle.h"
#include "core/river_patch.h"
#include "river_gpu.h"
#include "core/river_join.h"
#include "river_live.h"
#include "river_sound.h"
#include "river_curtain.h"
#include "river_spray.h"
#include "terrain_displacement.h"
#include "scatter_editor_plugin.h"
#include <godot_cpp/classes/editor_undo_redo_manager.hpp>

#include <godot_cpp/classes/editor_interface.hpp>
#include <godot_cpp/classes/editor_selection.hpp>
#include <atomic>
#include <chrono>
#include <mutex>
#include <map>
#include <set>
#include <unordered_map>
#include <thread>
#include <godot_cpp/classes/multi_mesh.hpp>
#include <godot_cpp/classes/multi_mesh_instance3d.hpp>
#include <godot_cpp/classes/time.hpp>
#include <godot_cpp/classes/worker_thread_pool.hpp>
#include <godot_cpp/variant/utility_functions.hpp>
#include "terrain_scatter.h"
#include "river_sound_marker.h"
#include "core/river_sound.h"

static void point_span(const Ref<Curve3D> &p_c, int p_index, int p_samples, int &r_a, int &r_b);

using namespace godot;

// P4: a running river simulation (worker thread) and what the main thread reads from it
struct TerrainPath::SimJob {
	sc::RiverSim sim;
	std::atomic<bool> cancel{ false };
	std::atomic<bool> done{ false };
	std::atomic<float> progress{ 0.f };
	std::atomic<float> time{ 0.f };
	float max_time = 900.f;
	int cells = 0;
	// confluences: the rivers simulated together (the first started it and finishes it), and per cell the nearest one
	std::vector<uint64_t> members;
	std::vector<String> signatures;
	std::vector<float> inflow;
	std::vector<int> owner; // nearest river per cell (spill, overflow)
	std::vector<int> mesh_owner; // the river whose mesh the cell goes to (a network's main river for all of it)
	std::vector<int> merged; // per member: the member whose mesh carries its water (-1 = its own)
	std::vector<float> path_level; // per cell: the path's fixed water level there
	std::vector<int> sample; // per cell: the nearest sample of its river's centre line
	std::vector<float> along; // per cell: where it lies along that line, in samples (fractional: levels are interpolated)
	std::vector<int> samples; // per river: how many
	std::vector<float> outside; // per cell: metres beyond the channel's edge (< 0 inside)
	// the live view: the worker copies the water when it is asked to
	bool live = false;
	float live_speed = 0.f; // simulated seconds per second (0 = no limit)
	std::atomic<bool> want{ false }, fresh{ false };
	std::mutex snap_mutex;
	std::vector<float> snap_d, snap_u, snap_v, snap_f;
	int solver = 0; // sim_solver; what it ends up with (1 when the GPU can't)
	String note; // why not the GPU
	std::chrono::steady_clock::time_point t0;
	void pace(double p_time);
	void report(const sc::SweSettle &p_settle, double p_time, float p_inflow);
	void snapshot(const sc::SweGrid &G, const std::vector<float> &h, const std::vector<float> &hu, const std::vector<float> &hv, const std::vector<float> &hf);
	std::vector<int> vi; // scratch for the live mesh (main thread)
	std::vector<std::unique_ptr<sc::RiverPatch>> patches; // finer simulations around obstacles, after the main one
	std::atomic<bool> refining{ false };
	void run_patches();
};

void TerrainPath::set_curve_slot(Ref<Curve> &r_slot, const Ref<Curve> &p_value) {
	const Callable cb = callable_mp(this, &TerrainPath::on_sub_changed);
	if (r_slot.is_valid() && r_slot->is_connected("changed", cb)) r_slot->disconnect("changed", cb);
	r_slot = p_value;
	if (r_slot.is_valid() && !r_slot->is_connected("changed", cb)) r_slot->connect("changed", cb);
	notify_changed();
	update_gizmos();
}

// Road and River are starting points: picking one sets the depth and the downhill rule; everything stays editable.
void TerrainPath::set_path_mode(int v) {
	v = std::min(2, std::max(0, v));
	if (v == path_mode) return;
	path_mode = v;
	if (v == 0) {
		depth = 0.f;
		downhill = false;
	} else if (v == 1) {
		if (depth <= 0.f) depth = 1.5f;
		downhill = true;
		height_mode = 0;
		if (steep_narrowing <= 0.f) steep_narrowing = 0.5f; // P5: rapids on steep stretches
		// bed_steps stays as it is (off by default): a stepped bed is opt-in
		// a new river's water is clear (Clear stream), not the material's tint. Only when made a river while editing (the
		// node is ready): a scene loading sets path_mode before that, so saved rivers keep the colour they had
		if (is_node_ready() && water_preset == 0) set_water_preset(1);
	}
	notify_property_list_changed();
	if (closed_loop && is_node_ready() && get_curve().is_valid()) set_curve_data(get_curve_data()); // a river opens the loop (notifies)
	else notify_changed();
	update_gizmos();
}

void TerrainPath::set_height_mode(int v) {
	height_mode = std::min(1, std::max(0, v));
	notify_property_list_changed();
	if (height_mode == 0) drape_on_terrain();
	if (is_inside_tree() && get_curve().is_valid()) set_curve_data(get_curve_data()); // P2: Auto handles flat or 3D (notifies)
	else notify_changed();
}

float TerrainPath::width_at(float p_t) const {
	if (width_curve.is_null() || width_curve->get_point_count() == 0) return 1.f;
	const float a = width_curve->get_min_domain(), b = width_curve->get_max_domain();
	return std::min(10.f, std::max(0.f, (float)width_curve->sample_baked(a + (b - a) * std::min(1.f, std::max(0.f, p_t)))));
}

float TerrainPath::get_bounds_margin() const {
	float m = 1.f;
	if (width_curve.is_valid() && width_curve->get_point_count() > 0) {
		for (int i = 0; i <= 16; i++) m = std::max(m, width_at(i / 16.f));
	}
	float po = 0.f;
	for (int i = 0; i < point_width_offsets.size(); i++) po = std::max(po, (float)point_width_offsets[i]);
	float along = 0.f; // 1.1: how far this path's own profile places objects beyond its edge
	const Ref<ScatterProfile> prof = get_profile();
	if (prof.is_valid()) {
		const Array ls = prof->get_layers();
		for (int i = 0; i < ls.size(); i++) {
			Ref<ScatterLayer> l = ls[i];
			if (l.is_null()) continue;
			if (l->fills_path()) along = std::max(along, (l->get_path_fill_area() != 0 ? l->get_path_verge_width() : 0.f) + 2.f);
			else along = std::max(along, std::fabs(l->get_path_offset()) + l->get_path_offset_random() + 0.5f * l->get_path_jitter() * l->get_path_spacing() + 2.f);
		}
	}
	return 0.5f * (width * m + po) + curl_reach() + std::max({ road_flat_reach() + widest_shoulder() + clearance + edge_noise + 0.5f * center_falloff + get_slope_reach(), rules_reach(), along }) + 1.f;
}

// The mesh is mesh_extra_width wider than the path, and the terrain is drawn in triangles between its vertices: one under the
// mesh's edge can have a corner a square's diagonal further out, which must not be on the shoulder yet.
float TerrainPath::road_flat_reach() const {
	if (mesh_type != 1 || path_mode == 1 || !carve) return 0.f;
	TerrainScatter *ts = is_inside_tree() ? get_scatter() : nullptr;
	Object *t = ts ? ts->get_terrain_object() : nullptr;
	return std::max(0.f, mesh_extra_width) + 1.42f * (t ? std::max(0.01f, (float)(double)t->call("get_vertex_spacing")) : 1.f);
}

void TerrainPath::set_mesh_extra_width(float v) {
	if (v == mesh_extra_width) return;
	mesh_extra_width = v;
	if (road_flat_reach() > 0.f) notify_changed();
	on_mesh_setting_changed();
}

float TerrainPath::get_slope_reach() const {
	const float own = path_slope_reach();
	for (int w = BANK_ANGLE_LEFT; w <= BANK_ANGLE_RIGHT; w++)
		for (int i = 0; i < point_banks[w].size(); i++)
			if (point_banks[w][i] > 0.f) return std::max(own, POINT_BANK_REACH);
	return own;
}

float TerrainPath::get_point_bank(int p_index, int p_which) const {
	if (p_which < 0 || p_which >= BANK_COUNT || p_index < 0 || p_index >= point_banks[p_which].size()) return -1.f;
	const float v = point_banks[p_which][p_index];
	return v >= 0.f ? v : -1.f;
}

float TerrainPath::get_point_bank_used(int p_index, int p_which) const {
	const float v = get_point_bank(p_index, p_which);
	return v >= 0.f ? v : std::max(0.f, p_which <= BANK_ANGLE_RIGHT ? use_bank_angle() : shoulder_width);
}

// No point has its own: nothing to save.
static PackedFloat32Array banks_or_none(const PackedFloat32Array &p_v) {
	for (int i = 0; i < p_v.size(); i++)
		if (p_v[i] >= 0.f) return p_v;
	return PackedFloat32Array();
}

void TerrainPath::set_point_bank(int p_index, int p_which, float p_value) {
	if (p_index < 0 || p_which < 0 || p_which >= BANK_COUNT || !std::isfinite(p_value)) return;
	PackedFloat32Array &a = point_banks[p_which];
	while (a.size() <= p_index) a.push_back(-1.f);
	a.set(p_index, p_value < 0.f ? -1.f : p_which <= BANK_ANGLE_RIGHT ? std::min(89.f, p_value) : p_value);
	a = banks_or_none(a);
	notify_changed();
	update_gizmos();
}

void TerrainPath::set_point_banks_array(int p_which, const PackedFloat32Array &v) {
	point_banks[p_which] = banks_or_none(v);
	notify_changed();
	update_gizmos();
}

bool TerrainPath::has_point_banks(int p_from) const {
	for (int w = p_from; w < BANK_COUNT; w++)
		for (int i = 0; i < point_banks[w].size(); i++)
			if (point_banks[w][i] >= 0.f) return true;
	return false;
}

float TerrainPath::widest_shoulder() const {
	float m = shoulder_width;
	for (int w = BANK_SHOULDER_LEFT; w < BANK_COUNT; w++)
		for (int i = 0; i < point_banks[w].size(); i++) m = std::max(m, (float)point_banks[w][i]);
	return m;
}

bool TerrainPath::banks_along(int p_count, std::vector<sc::PathBanks> &r_out) const {
	r_out.clear();
	const Ref<Curve3D> c = get_curve();
	if (!has_point_banks() || c.is_null() || p_count < 2) return false;
	const int n = (int)c->get_point_count();
	const float reach = path_slope_reach();
	r_out.resize((size_t)p_count);
	for (int side = 0; side < 2; side++) {
		PackedFloat32Array angle, far, shoulder; // what each point has, blended to the next like the widths
		for (int i = 0; i < n; i++) {
			const float a = get_point_bank_used(i, BANK_ANGLE_LEFT + side);
			angle.push_back(a > 0.f ? std::min(89.f, a) : 89.9f); // (0: no limit)
			far.push_back(get_point_bank(i, BANK_ANGLE_LEFT + side) > 0.f ? POINT_BANK_REACH : reach);
			shoulder.push_back(get_point_bank_used(i, BANK_SHOULDER_LEFT + side));
		}
		const std::vector<float> a = blend_point_values(angle, p_count), f = blend_point_values(far, p_count), s = blend_point_values(shoulder, p_count);
		for (int i = 0; i < p_count; i++) {
			r_out[i].slope[side] = std::tan(a[i] * 0.017453293f);
			r_out[i].reach[side] = std::max(0.f, f[i]);
			r_out[i].sh[side] = std::max(0.f, s[i]);
		}
	}
	return true;
}

float TerrainPath::path_slope_reach() const {
	if (use_bank_angle() <= 0.f) return 0.f;
	// enough for the deepest cut the path allows (max_cut + depth) plus a margin, at the bank angle; at most 40 m
	const float t = std::tan(std::min(89.f, use_bank_angle()) * 0.017453293f);
	float deepest = 0.f; // P8
	for (int i = 0; i < point_depth_offsets.size(); i++) deepest = std::max(deepest, (float)point_depth_offsets[i]);
	float steps = 0.f; // a stepped reach cuts up to a fall's height, and its pool deeper
	if (uses_bed_steps()) {
		if (bed_steps) steps = std::max(0.f, step_max_height) * (1.f + std::max(0.f, step_pool_depth));
		const Ref<Curve3D> c = get_curve();
		for (int i = 0; c.is_valid() && i < c->get_point_count(); i++)
			if (get_point_step(i) == STEP_MODE_FALL) steps = std::max(steps, get_point_step_value_used(i, STEP_VALUE_HEIGHT) + get_point_step_value_used(i, STEP_VALUE_POOL_DEPTH));
	}
	return std::min(40.f, (std::max(0.f, use_max_cut()) + std::fabs(depth) + deepest + steps + 2.f) / std::max(0.02f, t));
}

void TerrainPath::set_point_width_offsets(const PackedFloat32Array &v) {
	point_width_offsets = v;
	notify_changed();
	update_gizmos();
}

float TerrainPath::get_point_width_offset(int p_index) const {
	return p_index >= 0 && p_index < point_width_offsets.size() ? (float)point_width_offsets[p_index] : 0.f;
}

void TerrainPath::set_point_width_offset(int p_index, float p_offset) {
	if (p_index < 0) return;
	if (point_width_offsets.size() <= p_index) {
		const int old = point_width_offsets.size();
		point_width_offsets.resize(p_index + 1);
		for (int i = old; i <= p_index; i++) point_width_offsets.set(i, 0.f);
	}
	point_width_offsets.set(p_index, p_offset);
	notify_changed();
	update_gizmos();
}

Array TerrainPath::get_curve_data() const {
	Array a = TerrainArea::get_curve_data();
	PackedFloat32Array w;
	PackedInt32Array m;
	const Ref<Curve3D> c = get_curve();
	const int n = c.is_valid() ? (int)c->get_point_count() : 0;
	w.resize(n);
	m.resize(n);
	for (int i = 0; i < n; i++) {
		w.set(i, get_point_width_offset(i));
		m.set(i, get_point_handle_mode(i));
	}
	a.push_back(w);
	a.push_back(m); // P2
	PackedFloat32Array dep; // P8
	dep.resize(n);
	for (int i = 0; i < n; i++) dep.set(i, get_point_depth_offset(i));
	a.push_back(dep);
	PackedInt32Array stp; // stepped bed: Auto / Fall / No fall per point, and a Fall's height and pool
	stp.resize(n);
	for (int i = 0; i < n; i++) stp.set(i, get_point_step(i));
	a.push_back(stp);
	for (int w = STEP_VALUE_HEIGHT; w <= STEP_VALUE_POOL_LENGTH; w++) { // 7, 8, 9
		PackedFloat32Array v;
		v.resize(n);
		for (int i = 0; i < n; i++) v.set(i, get_point_step_value(i, w));
		a.push_back(v);
	}
	PackedFloat32Array sp; // the current's speed
	sp.resize(n);
	for (int i = 0; i < n; i++) sp.set(i, i < point_flow_speeds.size() ? (float)point_flow_speeds[i] : -1.f);
	a.push_back(sp);
	PackedFloat32Array snd; // the sound mode
	snd.resize(n);
	for (int i = 0; i < n; i++) snd.set(i, i < point_sound_modes.size() ? (float)point_sound_modes[i] : -1.f);
	a.push_back(snd);
	for (int w = STEP_VALUE_THROW; w < STEP_VALUE_COUNT; w++) { // 12-20: a Waterfall point's sheet
		PackedFloat32Array v;
		v.resize(n);
		for (int i = 0; i < n; i++) v.set(i, get_point_step_value(i, w));
		a.push_back(v);
	}
	a.push_back(get_stretch_points()); // 21: not one per point
	for (int w = 0; w < BANK_COUNT; w++) { // 22-25: the banks of each side
		PackedFloat32Array v;
		for (int i = 0; i < n; i++) v.push_back(get_point_bank(i, w));
		a.push_back(v);
	}
	return a;
}

float TerrainPath::get_point_depth_offset(int p_index) const {
	return p_index >= 0 && p_index < point_depth_offsets.size() ? (float)point_depth_offsets[p_index] : 0.f;
}

void TerrainPath::set_point_depth_offset(int p_index, float p_offset) {
	if (p_index < 0) return;
	if (point_depth_offsets.size() <= p_index) {
		const int old = point_depth_offsets.size();
		point_depth_offsets.resize(p_index + 1);
		for (int i = old; i <= p_index; i++) point_depth_offsets.set(i, 0.f);
	}
	point_depth_offsets.set(p_index, p_offset);
	notify_changed();
	update_gizmos();
}

void TerrainPath::set_point_depth_offsets(const PackedFloat32Array &v) {
	point_depth_offsets = v;
	notify_changed();
	update_gizmos();
}

std::vector<float> TerrainPath::point_distances() const {
	Ref<Curve3D> c = get_curve();
	const int pc = c.is_valid() ? (int)c->get_point_count() : 0;
	const float len = pc >= 2 ? (float)c->get_baked_length() : 0.f;
	const bool loop = is_loop();
	std::vector<float> offs((size_t)pc, 0.f);
	for (int i = 1; i < pc; i++) {
		offs[i] = i == pc - 1 && !loop ? len : (float)c->get_closest_offset(c->get_point_position(i));
		offs[i] = std::max(offs[i], offs[i - 1]);
	}
	if (loop) offs.push_back(len);
	return offs;
}

// The curve closes when asked to and it can (a river can't, nor can two points); switching back opens it again.
bool TerrainPath::wants_closed() const {
	const Ref<Curve3D> c = get_curve();
	return closed_loop && can_loop() && c.is_valid() && c->get_point_count() >= 3;
}

void TerrainPath::set_closed_loop(bool v) {
	if (v == closed_loop) return;
	closed_loop = v;
	if (!is_node_ready() || get_curve().is_null()) return; // (loading: at ready)
	if (v && can_loop() && get_curve()->get_point_count() < 3) UtilityFunctions::push_warning(String("TerrainPath '") + String(get_name()) + "': closed_loop needs at least 3 points.");
	set_curve_data(get_curve_data()); // closes the curve, its Auto handles bend round the new corner, and notifies
}

std::vector<float> TerrainPath::blend_point_values(const PackedFloat32Array &p_values, int p_count) const {
	std::vector<float> out(std::max(0, p_count), 0.f);
	Ref<Curve3D> c = get_curve();
	if (p_count <= 0 || c.is_null() || c->get_point_count() < 2) return out;
	const int pc = (int)c->get_point_count();
	bool any = false;
	for (int i = 0; i < pc && i < p_values.size(); i++) any = any || p_values[i] != 0.f;
	if (!any) return out;
	auto val = [&](int i) { return i % pc < p_values.size() ? (float)p_values[i % pc] : 0.f; }; // (a loop: the first again)
	const float len = (float)c->get_baked_length();
	const std::vector<float> offs = point_distances();
	const int last = (int)offs.size() - 1;
	int seg = 0;
	for (int k = 0; k < p_count; k++) {
		const float d = p_count > 1 ? len * (float)k / (float)(p_count - 1) : 0.f;
		while (seg < last - 1 && d > offs[seg + 1]) seg++;
		const float span = offs[seg + 1] - offs[seg];
		float u = span > 1e-5f ? std::min(1.f, std::max(0.f, (d - offs[seg]) / span)) : 0.f;
		u = u * u * (3.f - 2.f * u);
		out[k] = val(seg) + (val(seg + 1) - val(seg)) * u;
	}
	return out;
}

std::vector<float> TerrainPath::depth_offsets_along(int p_count) const {
	return blend_point_values(point_depth_offsets, p_count);
}

std::vector<float> TerrainPath::bed_offsets_along(int p_count) const {
	std::vector<float> out = depth_offsets_along(p_count);
	const int m = (int)step_pools.size();
	if (!uses_bed_steps() || m < 2 || p_count < 1) return out;
	for (int k = 0; k < p_count; k++) { // the pools were made on the 1 m centre line: the same length, other spacing
		const float f = p_count > 1 ? (float)k / (float)(p_count - 1) * (float)(m - 1) : 0.f;
		const int a = std::min(m - 2, (int)f);
		const float u = f - (float)a;
		out[k] += step_pools[a] + (step_pools[a + 1] - step_pools[a]) * u;
	}
	return out;
}

int TerrainPath::get_point_step(int p_index) const {
	return p_index >= 0 && p_index < point_steps.size() ? std::min(3, std::max(0, (int)point_steps[p_index])) : STEP_MODE_AUTO;
}

void TerrainPath::set_point_step(int p_index, int p_mode) {
	if (p_index < 0) return;
	if (point_steps.size() <= p_index) {
		const int old = point_steps.size();
		point_steps.resize(p_index + 1);
		for (int i = old; i <= p_index; i++) point_steps.set(i, 0);
	}
	// Auto and Waterfall carve the same bed: between them only the waterfall changes, nothing to re-carve or re-scatter
	auto carve = [](int m) { return m == STEP_MODE_WATERFALL ? (int)STEP_MODE_AUTO : m; };
	const int mode = std::min(3, std::max(0, p_mode)), was = get_point_step(p_index);
	point_steps.set(p_index, mode);
	if (carve(mode) == carve(was)) {
		if (is_inside_tree()) show_mesh();
		update_gizmos();
		return;
	}
	notify_changed();
	update_gizmos();
}

void TerrainPath::set_point_steps(const PackedInt32Array &v) {
	point_steps = v;
	notify_changed();
	update_gizmos();
}

PackedFloat32Array &TerrainPath::step_values(int p_which) {
	switch (p_which) {
		case STEP_VALUE_POOL_DEPTH: return point_pool_depths;
		case STEP_VALUE_POOL_LENGTH: return point_pool_lengths;
		case STEP_VALUE_THROW: return point_fall_throws;
		case STEP_VALUE_WIDTH: return point_fall_widths;
		case STEP_VALUE_BREAK_UP: return point_fall_breakups;
		case STEP_VALUE_MIST: return point_fall_mists;
		case STEP_VALUE_ROCKS: return point_fall_rocks;
		case STEP_VALUE_THICKNESS: return point_fall_thicknesses;
		case STEP_VALUE_CORE_SHEETS: return point_fall_core_sheets;
		case STEP_VALUE_SHELL_SHEETS: return point_fall_shell_sheets;
		case STEP_VALUE_STRAND_SHEETS: return point_fall_strand_sheets;
		default: return point_fall_heights;
	}
}

float TerrainPath::get_point_step_value(int p_index, int p_which) const {
	const PackedFloat32Array &v = const_cast<TerrainPath *>(this)->step_values(p_which);
	return p_index >= 0 && p_index < v.size() ? (float)v[p_index] : -1.f;
}

void TerrainPath::set_point_step_value(int p_index, int p_which, float p_value) {
	if (p_index < 0 || !std::isfinite(p_value)) return;
	PackedFloat32Array &v = step_values(p_which);
	if (v.size() <= p_index) {
		const int old = v.size();
		v.resize(p_index + 1);
		for (int i = old; i <= p_index; i++) v.set(i, -1.f);
	}
	v.set(p_index, p_value < 0.f ? -1.f : p_value);
	if (p_which >= STEP_VALUE_THROW) { // the waterfall's look: no new carve or simulation
		show_mesh();
		return;
	}
	notify_changed();
	update_gizmos();
}

float TerrainPath::get_point_step_value_used(int p_index, int p_which) const {
	const float v = get_point_step_value(p_index, p_which);
	if (v >= 0.f) return v;
	if (p_which == STEP_VALUE_HEIGHT) return std::max(0.05f, step_max_height);
	if (p_which == STEP_VALUE_POOL_DEPTH) return std::max(0.f, step_pool_depth) * get_point_step_value_used(p_index, STEP_VALUE_HEIGHT);
	if (p_which == STEP_VALUE_THROW || p_which == STEP_VALUE_WIDTH) { // what the waterfall there has (built from the water)
		if (curtain)
			for (const sc::Curtain &c : curtain->get_curtains())
				if (c.id == p_index) return p_which == STEP_VALUE_THROW ? c.throw_used : c.width;
		return p_which == STEP_VALUE_THROW ? 0.f : std::max(1.f, width + get_point_width_offset(p_index));
	}
	if (p_which >= STEP_VALUE_BREAK_UP) return 1.f;
	return std::max(2.f, 0.75f * std::max(1.f, width + get_point_width_offset(p_index))); // the pool: about the river's width
}

#define SP_STEP_ARRAY(N)                                       \
	void TerrainPath::set_##N(const PackedFloat32Array &v) { \
		N = v;                                               \
		notify_changed();                                    \
		update_gizmos();                                     \
	}
SP_STEP_ARRAY(point_fall_heights)
SP_STEP_ARRAY(point_pool_depths)
SP_STEP_ARRAY(point_pool_lengths)
#undef SP_STEP_ARRAY

// The centre-line sample nearest each curve point (p_count samples, as get_centerline).
std::vector<int> TerrainPath::point_samples(int p_count) const {
	Ref<Curve3D> c = get_curve();
	if (p_count < 2 || c.is_null() || c->get_point_count() < 2) return {};
	const int pc = (int)c->get_point_count();
	const float len = (float)c->get_baked_length();
	std::vector<int> at(pc, 0);
	for (int i = 0; i < pc; i++) {
		const float o = i == 0 ? 0.f : (i == pc - 1 && !is_loop() ? len : (float)c->get_closest_offset(c->get_point_position(i)));
		at[i] = std::min(p_count - 1, std::max(0, (int)std::lround(len > 1e-4f ? o / len * (float)(p_count - 1) : 0.f)));
		if (i > 0) at[i] = std::max(at[i], at[i - 1]);
	}
	return at;
}

std::vector<uint8_t> TerrainPath::step_flags_along(int p_count) const {
	std::vector<uint8_t> f(std::max(0, p_count), bed_steps ? sc::STEP_AUTO : sc::STEP_NONE); // bed_steps off: the Fall points only
	if (!bed_steps) return f;
	const std::vector<int> at = point_samples(p_count);
	const int pc = (int)at.size();
	for (int i = 0; i < pc; i++) { // No fall: half way to each neighbour
		if (get_point_step(i) != STEP_MODE_NONE) continue;
		const int a = i > 0 ? (at[i - 1] + at[i]) / 2 : 0, b = i + 1 < pc ? (at[i] + at[i + 1]) / 2 : p_count - 1;
		for (int k = a; k <= b; k++) f[k] = sc::STEP_NONE;
	}
	return f;
}

std::vector<sc::StepMark> TerrainPath::step_marks_along(int p_count) const {
	std::vector<sc::StepMark> marks;
	const std::vector<int> at = point_samples(p_count);
	for (int i = 0; i + 1 < (int)at.size(); i++) { // the last point is the mouth: nothing below it to fall to
		if (get_point_step(i) != STEP_MODE_FALL) continue;
		sc::StepMark m;
		m.i = std::min(p_count - 2, at[i]);
		m.height = get_point_step_value_used(i, STEP_VALUE_HEIGHT);
		m.pool_depth = get_point_step_value_used(i, STEP_VALUE_POOL_DEPTH);
		m.pool_length = get_point_step_value_used(i, STEP_VALUE_POOL_LENGTH);
		marks.push_back(m);
	}
	return marks;
}

void TerrainPath::step_params(float p_mean_width, float &r_slope, float &r_max, float &r_min, float &r_spacing, float &r_pool, float &r_pool_len) const {
	r_slope = std::max(0.f, step_reach_slope) * 0.01f;
	r_max = std::max(0.05f, step_max_height);
	r_min = std::min(r_max, std::max(0.f, step_min_height));
	r_spacing = step_spacing > 0.f ? step_spacing : 3.f * std::max(1.f, p_mean_width); // step-pool streams: 2-4 widths
	r_pool = std::max(0.f, step_pool_depth);
	r_pool_len = std::max(2.f, 0.75f * std::max(1.f, p_mean_width));
}

void TerrainPath::store_step_result(const std::vector<float> &p_pools, const PackedVector3Array &p_marks, const PackedFloat32Array &p_heights) const {
	step_pools = p_pools;
	if (p_marks != step_fall_marks) {
		step_fall_marks = p_marks;
		step_fall_heights = p_heights;
		const_cast<TerrainPath *>(this)->update_gizmos();
	} else {
		step_fall_heights = p_heights;
	}
}

int TerrainPath::get_point_handle_mode(int p_index) const {
	if (p_index >= 0 && p_index < point_handle_modes.size()) return std::min(3, std::max(0, (int)point_handle_modes[p_index]));
	const Ref<Curve3D> c = get_curve();
	if (c.is_null() || p_index < 0 || p_index >= c->get_point_count()) return HANDLE_SHARP;
	const bool smooth = c->get_point_in(p_index).length_squared() > 1e-8f || c->get_point_out(p_index).length_squared() > 1e-8f;
	return smooth ? HANDLE_ALIGNED : HANDLE_SHARP;
}

void TerrainPath::set_point_handle_modes(const PackedInt32Array &v) {
	point_handle_modes = v;
	update_gizmos();
}

void TerrainPath::auto_tangent(const PackedVector3Array &p_pos, int p_index, bool p_flat, bool p_loop, Vector3 &r_in, Vector3 &r_out) {
	r_in = r_out = Vector3();
	const int n = p_pos.size();
	if (n < 2 || p_index < 0 || p_index >= n) return;
	p_loop = p_loop && n > 2;
	const Vector3 prev = p_pos[p_loop ? (p_index + n - 1) % n : std::max(0, p_index - 1)], next = p_pos[p_loop ? (p_index + 1) % n : std::min(n - 1, p_index + 1)], p = p_pos[p_index];
	auto flat = [&](Vector3 v) {
		if (p_flat) v.y = 0.f;
		return v;
	};
	Vector3 dir = flat(next - prev);
	if (dir.length() < 1e-6f) return;
	dir = dir.normalized();
	float lo = flat(next - p).length() / 3.f, li = flat(p - prev).length() / 3.f;
	if (p_index == 0 && !p_loop) li = lo; // the end points: one neighbour, same length both sides (only one side shapes the curve)
	if (p_index == n - 1 && !p_loop) lo = li;
	r_out = dir * lo;
	r_in = -dir * li;
}

void TerrainPath::set_curve_data(const Array &p_data) {
	if (p_data.size() > 3) point_width_offsets = p_data[3]; // set first: the base re-scatters once at its end
	if (p_data.size() > 4) point_handle_modes = p_data[4];
	if (p_data.size() > 5) point_depth_offsets = p_data[5]; // P8
	if (p_data.size() > 6) point_steps = p_data[6];
	if (p_data.size() > 7) point_fall_heights = p_data[7];
	if (p_data.size() > 8) point_pool_depths = p_data[8];
	if (p_data.size() > 9) point_pool_lengths = p_data[9];
	if (p_data.size() > 10) point_flow_speeds = p_data[10];
	if (p_data.size() > 11) {
		point_sound_modes = p_data[11];
		sound_version++;
	}
	for (int w = STEP_VALUE_THROW; w < STEP_VALUE_COUNT; w++) // 12-20: a Waterfall point's sheet (older data: fewer)
		if (p_data.size() > 12 + w - STEP_VALUE_THROW) step_values(w) = p_data[12 + w - STEP_VALUE_THROW];
	if (p_data.size() > CURVE_DATA_STRETCHES) set_stretch_points(p_data[CURVE_DATA_STRETCHES]);
	for (int w = 0; w < BANK_COUNT; w++)
		if (p_data.size() > CURVE_DATA_BANKS + w) point_banks[w] = banks_or_none(p_data[CURVE_DATA_BANKS + w]);
	Array d = p_data;
	if (p_data.size() >= 3) {
		// P2: Auto points follow their neighbours, so dragging one point bends the curve smoothly around it
		const PackedVector3Array pos = p_data[0];
		PackedVector3Array in = p_data[1], out = p_data[2];
		bool any = false;
		for (int i = 0; i < pos.size() && i < in.size() && i < out.size(); i++) {
			const int mode = i < point_handle_modes.size() ? (int)point_handle_modes[i] : -1;
			if (mode == HANDLE_SHARP) {
				in.set(i, Vector3());
				out.set(i, Vector3());
				any = true;
			} else if (mode == HANDLE_AUTO) {
				Vector3 ti, to;
				auto_tangent(pos, i, flat_tangents(), closed_loop && can_loop(), ti, to);
				in.set(i, ti);
				out.set(i, to);
				any = true;
			}
		}
		if (any) {
			d = p_data.duplicate();
			d[1] = in;
			d[2] = out;
		}
	}
	TerrainArea::set_curve_data(d);
	update_gizmos();
	show_mesh(); // the Fall points' waterfalls (an undone Throw, a moved Fall point)
}

void TerrainPath::on_shape_reset() {
	// P2: a new path is a smooth curve with handles you can grab
	Ref<Curve3D> c = get_curve();
	if (c.is_null()) return;
	closed_loop = false; // a straight line again
	const int n = (int)c->get_point_count();
	PackedVector3Array pos;
	for (int i = 0; i < n; i++) pos.push_back(c->get_point_position(i));
	point_handle_modes.resize(n);
	for (int i = 0; i < n; i++) {
		point_handle_modes.set(i, HANDLE_AUTO);
		Vector3 ti, to;
		auto_tangent(pos, i, flat_tangents(), false, ti, to);
		c->set_point_in(i, ti);
		c->set_point_out(i, to);
	}
}

static inline uint64_t sp_mix(uint64_t x) {
	x += 0x9E3779B97F4A7C15ull;
	x = (x ^ (x >> 30)) * 0xBF58476D1CE4E5B9ull;
	x = (x ^ (x >> 27)) * 0x94D049BB133111EBull;
	return x ^ (x >> 31);
}

std::vector<float> TerrainPath::base_widths_along(int p_count) const {
	std::vector<float> out;
	if (p_count <= 0) return out;
	out.assign(p_count, std::max(0.1f, width));
	Ref<Curve3D> c = get_curve();
	if (c.is_null() || c->get_point_count() < 2) return out;
	const float len = (float)c->get_baked_length();
	const int pc = (int)c->get_point_count();
	// where each point sits along the line (metres), never going backwards
	std::vector<float> offs;
	bool any_offset = false;
	for (int i = 0; i < pc; i++) any_offset = any_offset || get_point_width_offset(i) != 0.f;
	if (any_offset) offs = point_distances();
	const int last = (int)offs.size() - 1;
	int seg = 0;
	for (int k = 0; k < p_count; k++) {
		const float t = p_count > 1 ? (float)k / (float)(p_count - 1) : 0.f;
		const float d = len * t;
		float w = width * width_at(t);
		if (any_offset) {
			while (seg < last - 1 && d > offs[seg + 1]) seg++;
			const float span = offs[seg + 1] - offs[seg];
			float u = span > 1e-5f ? std::min(1.f, std::max(0.f, (d - offs[seg]) / span)) : 0.f;
			u = u * u * (3.f - 2.f * u); // eases into each point, so the point's width is reached exactly there
			const float a = get_point_width_offset(seg), b = get_point_width_offset((seg + 1) % pc); // (a loop: the first again)
			w += a + (b - a) * u;
		}
		out[k] = std::max(0.1f, w);
	}
	if (use_steep_narrowing() > 0.f && p_count >= 3) { // P5: narrower where the line is steep (the curve's own height: draped or set)
		std::vector<float> xs(p_count), ys(p_count), zs(p_count);
		for (int k = 0; k < p_count; k++) {
			const Vector3 q = c->sample_baked(len * (float)k / (float)(p_count - 1), true);
			xs[k] = q.x;
			ys[k] = q.y;
			zs[k] = q.z;
		}
		const int win = std::max(1, (int)std::lround(3.f * (float)(p_count - 1) / std::max(1.f, len))); // about +-3 m
		const std::vector<float> f = sc::steep_width_factors(xs, ys, zs, use_steep_narrowing(), win);
		for (int k = 0; k < p_count; k++) out[k] = std::max(0.1f, out[k] * f[k]);
	}
	return out;
}

// ---- curling: 2D gradient noise in world space; its curl (a swirling,
// divergence-free flow) pushes each bank sideways, so narrow paths meander and wide ones get swirling banks.
static float sp_grad2(uint64_t p_seed, int64_t p_ix, int64_t p_iz, float p_fx, float p_fz) {
	const uint64_t h = sp_mix(p_seed ^ sp_mix((uint64_t)p_ix * 0x9E3779B97F4A7C15ull ^ (uint64_t)p_iz * 0xC2B2AE3D27D4EB4Full));
	const float a = (float)(h >> 40) * (6.2831853f / 16777216.f);
	return std::cos(a) * p_fx + std::sin(a) * p_fz;
}

static float sp_noise2(uint64_t p_seed, float p_x, float p_z) {
	const float fx = std::floor(p_x), fz = std::floor(p_z);
	const int64_t ix = (int64_t)fx, iz = (int64_t)fz;
	const float u = p_x - fx, v = p_z - fz;
	auto q = [](float t) { return t * t * t * (t * (t * 6.f - 15.f) + 10.f); };
	const float a = sp_grad2(p_seed, ix, iz, u, v), b = sp_grad2(p_seed, ix + 1, iz, u - 1.f, v);
	const float c = sp_grad2(p_seed, ix, iz + 1, u, v - 1.f), d = sp_grad2(p_seed, ix + 1, iz + 1, u - 1.f, v - 1.f);
	const float qu = q(u), qv = q(v);
	return a + (b - a) * qu + (c - a) * qv + (a - b - c + d) * qu * qv;
}

// the flow at world (x, z): swirls about p_tiling m across, at most 1 long (95 % of it under 1 before the clamp)
static Vector2 sp_curl2(uint64_t p_seed, float p_x, float p_z, float p_tiling) {
	const float u = p_x / p_tiling, v = p_z / p_tiling, h = 0.05f;
	const float dx = sp_noise2(p_seed, u + h, v) - sp_noise2(p_seed, u - h, v);
	const float dz = sp_noise2(p_seed, u, v + h) - sp_noise2(p_seed, u, v - h);
	Vector2 f = Vector2(dz, -dx) * (1.f / (2.f * h * 1.33f));
	const float l = f.length();
	return l > 1.f ? f / l : f;
}

// an octave's amount, at most a quarter of its tiling: more would fold the banks back on themselves
static float sp_curl_amount(float p_amount, float p_tiling) { return std::min(std::max(0.f, p_amount), 0.25f * p_tiling); }

void TerrainPath::set_curl_1_amount(float v) {
	curl_1_amount = std::max(0.f, v);
	notify_changed();
	update_gizmos();
}

void TerrainPath::set_curl_1_tiling(float v) {
	curl_1_tiling = std::max(1.f, v);
	notify_changed();
	update_gizmos();
}

void TerrainPath::set_curl_2_amount(float v) {
	curl_2_amount = std::max(0.f, v);
	notify_changed();
	update_gizmos();
}

void TerrainPath::set_curl_2_tiling(float v) {
	curl_2_tiling = std::max(1.f, v);
	notify_changed();
	update_gizmos();
}

float TerrainPath::curl_reach() const {
	return sp_curl_amount(curl_1_amount, curl_1_tiling) + sp_curl_amount(curl_2_amount, curl_2_tiling);
}

void TerrainPath::apply_curl(PackedVector3Array &r_cl, std::vector<float> &r_w, std::vector<float> *r_shift) const {
	const int n = (int)r_cl.size();
	if (r_shift) r_shift->assign(n, 0.f);
	if (!has_curl() || n < 2 || (int)r_w.size() != n) return;
	const float a1 = sp_curl_amount(curl_1_amount, curl_1_tiling), a2 = sp_curl_amount(curl_2_amount, curl_2_tiling);
	auto flow = [&](float x, float z) {
		Vector2 f;
		if (a1 > 0.f) f += sp_curl2(0x5C0FFEE1ull, x, z, curl_1_tiling) * a1;
		if (a2 > 0.f) f += sp_curl2(0x7A11C0DEull, x, z, curl_2_tiling) * a2;
		return f;
	};
	std::vector<float> along(n, 0.f);
	for (int i = 1; i < n; i++) along[i] = along[i - 1] + Vector2(r_cl[i].x - r_cl[i - 1].x, r_cl[i].z - r_cl[i - 1].z).length();
	const float len = along[n - 1];
	float tiling = 0.f; // the fade at the ends: about half the largest swirl, at most 30 % of the path from each end
	if (a1 > 0.f) tiling = std::max(tiling, curl_1_tiling);
	if (a2 > 0.f) tiling = std::max(tiling, curl_2_tiling);
	const float fade_len = std::max(1e-3f, std::min(0.3f * len, std::max(1.5f * width, 0.5f * tiling)));
	auto ease = [](float t) { t = std::min(1.f, std::max(0.f, t)); return t * t * (3.f - 2.f * t); };
	const PackedVector3Array src = r_cl;
	const bool loop = is_loop() && n > 3; // (its last sample is its first)
	for (int i = 0; i < n; i++) {
		const Vector3 a = src[loop && i == 0 ? n - 2 : std::max(0, i - 1)], b = src[loop && i == n - 1 ? 1 : std::min(n - 1, i + 1)];
		Vector2 dir(b.x - a.x, b.z - a.z);
		if (dir.length() < 1e-6f) continue;
		dir = dir.normalized();
		const Vector2 nrm(-dir.y, dir.x); // to the left edge, as get_draped_edges
		const float hw = 0.5f * r_w[i];
		const Vector2 c(src[i].x, src[i].z);
		// each bank moves with the flow where it lies (across the path only: along it would just bunch the samples)
		const float sl = flow(c.x + nrm.x * hw, c.y + nrm.y * hw).dot(nrm);
		const float sr = flow(c.x - nrm.x * hw, c.y - nrm.y * hw).dot(nrm);
		const float f = loop ? 1.f : ease(along[i] / fade_len) * ease((len - along[i]) / fade_len);
		const float shift = 0.5f * (sl + sr) * f;
		r_cl.set(i, Vector3(src[i].x + nrm.x * shift, src[i].y, src[i].z + nrm.y * shift));
		r_w[i] = std::max(0.1f, r_w[i] + (sl - sr) * f);
		if (r_shift) (*r_shift)[i] = shift;
	}
}

PackedVector3Array TerrainPath::raw_centerline(int p_count) const {
	PackedVector3Array out;
	Ref<Curve3D> c = get_curve();
	if (c.is_null() || c->get_point_count() < 2 || p_count < 2) return out;
	const Transform3D xf = is_inside_tree() ? get_global_transform() : get_transform();
	const float len = (float)c->get_baked_length();
	if (len <= 1e-4f) return out;
	for (int i = 0; i < p_count; i++) out.push_back(xf.xform(c->sample_baked(len * (float)i / (float)(p_count - 1), true)));
	return out;
}

std::vector<float> TerrainPath::widths_along(int p_count) const {
	std::vector<float> w = base_widths_along(p_count);
	if (!has_curl() || p_count < 2) return w;
	PackedVector3Array cl = raw_centerline(p_count);
	if (cl.size() == p_count) apply_curl(cl, w);
	return w;
}

bool TerrainPath::point_frame(int p_index, Vector3 &r_world, Vector2 &r_normal, float &r_width) const {
	Ref<Curve3D> c = get_curve();
	if (c.is_null() || p_index < 0 || p_index >= c->get_point_count() || c->get_point_count() < 2) return false;
	const Transform3D xf = is_inside_tree() ? get_global_transform() : get_transform();
	const float len = (float)c->get_baked_length();
	if (len <= 1e-4f) return false;
	const int pc = (int)c->get_point_count();
	const bool loop = is_loop();
	const float d = p_index == 0 ? 0.f : (p_index == pc - 1 && !loop ? len : (float)c->get_closest_offset(c->get_point_position(p_index)));
	const float before = loop && d < 0.5f ? std::max(0.f, len + d - 0.5f) : std::max(0.f, d - 0.5f), after = loop && d > len - 0.5f ? std::min(len, d + 0.5f - len) : std::min(len, d + 0.5f);
	const Vector3 a = xf.xform(c->sample_baked(before, true)), b = xf.xform(c->sample_baked(after, true));
	Vector2 dir(b.x - a.x, b.z - a.z);
	if (dir.length() < 1e-6f) return false;
	dir = dir.normalized();
	r_normal = Vector2(-dir.y, dir.x);
	r_world = xf.xform(c->get_point_position(p_index));
	// the same sampling as the carve, so the knob sits exactly on the drawn edge
	const int n = std::max(2, std::min(20000, (int)std::ceil(len) + 1));
	std::vector<float> w = base_widths_along(n);
	std::vector<float> sh;
	PackedVector3Array cl;
	if (has_curl()) {
		cl = raw_centerline(n);
		if (cl.size() == n) apply_curl(cl, w, &sh);
	}
	const float f = d / len * (float)(n - 1);
	const int i0 = std::min(n - 2, (int)f);
	r_width = w[i0] + (w[i0 + 1] - w[i0]) * (f - (float)i0);
	if (!sh.empty()) { // curled: the knob sits on the moved edge
		const float s = sh[i0] + (sh[i0 + 1] - sh[i0]) * (f - (float)i0);
		r_world += Vector3(r_normal.x * s, 0.f, r_normal.y * s);
	}
	return true;
}

// Item label in the path's list (see scatter_label_set): the layer's name.
ScatterPathRule::ScatterPathRule() {
	scatter_label_watch(this, callable_mp(this, &ScatterPathRule::update_label));
	update_label();
}

void ScatterPathRule::update_label() { scatter_label_set(this, auto_label, layer_name.is_empty() ? String("(no layer)") : layer_name); }

void ScatterPathRule::_bind_methods() {
	ClassDB::bind_method(D_METHOD("set_layer_name", "value"), &ScatterPathRule::set_layer_name);
	ClassDB::bind_method(D_METHOD("get_layer_name"), &ScatterPathRule::get_layer_name);
	ADD_PROPERTY(PropertyInfo(Variant::STRING, "layer_name"), "set_layer_name", "get_layer_name");
	ClassDB::bind_method(D_METHOD("set_rule", "value"), &ScatterPathRule::set_rule);
	ClassDB::bind_method(D_METHOD("get_rule"), &ScatterPathRule::get_rule);
	ADD_PROPERTY(PropertyInfo(Variant::INT, "rule", PROPERTY_HINT_ENUM, "Keep away,Grow near,Only on path,Ignore"), "set_rule", "get_rule");
	ClassDB::bind_method(D_METHOD("set_range", "value"), &ScatterPathRule::set_range);
	ClassDB::bind_method(D_METHOD("get_range"), &ScatterPathRule::get_range);
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "range", PROPERTY_HINT_RANGE, "0,50,0.1,or_greater,suffix:m"), "set_range", "get_range");
	ClassDB::bind_method(D_METHOD("set_falloff", "value"), &ScatterPathRule::set_falloff);
	ClassDB::bind_method(D_METHOD("get_falloff"), &ScatterPathRule::get_falloff);
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "falloff", PROPERTY_HINT_RANGE, "0,50,0.1,or_greater,suffix:m"), "set_falloff", "get_falloff");
}

// layer_name as a dropdown of the layers the path reaches (another name can still be typed); range and falloff only for
// the rules that use them (hidden values stay in the file)
void ScatterPathRule::_validate_property(PropertyInfo &p_property) const {
	scatter_label_validate(this, auto_label, p_property);
	const StringName n = p_property.name;
	if (n == StringName("layer_name") && owner_path_id != 0) {
		if (const TerrainPath *p = Object::cast_to<TerrainPath>(UtilityFunctions::instance_from_id(owner_path_id))) {
			p_property.hint = PROPERTY_HINT_ENUM_SUGGESTION;
			p_property.hint_string = String(",").join(p->get_path_layer_choices());
		}
	}
	if ((n == StringName("range") || n == StringName("falloff")) && rule != 0 && rule != 1) p_property.usage = PROPERTY_USAGE_STORAGE;
}

void TerrainPath::set_layer_rules(const Array &v) {
	const Callable cb = callable_mp(this, &TerrainPath::on_rule_changed);
	for (int i = 0; i < layer_rules.size(); i++) {
		Ref<ScatterPathRule> r = layer_rules[i];
		if (r.is_valid() && r->is_connected("changed", cb)) r->disconnect("changed", cb);
	}
	layer_rules = v;
	for (int i = 0; i < layer_rules.size(); i++) {
		Ref<ScatterPathRule> r = layer_rules[i];
		if (r.is_null()) continue;
		r->owner_path_id = (int64_t)get_instance_id();
		if (!r->is_connected("changed", cb)) r->connect("changed", cb);
	}
	rules_updated();
}

// Notes what changed for the scatter (rules_change): a layer that starts or stops growing only near / on paths changes
// everywhere, a rule for another node's layer changes that node.
void TerrainPath::rules_updated() {
	std::set<String> restricting;
	bool other = false;
	for (int i = 0; i < layer_rules.size(); i++) {
		Ref<ScatterPathRule> r = layer_rules[i];
		if (r.is_null() || r->get_layer_name().is_empty()) continue;
		if (r->get_rule() == 1 || r->get_rule() == 2) restricting.insert(r->get_layer_name());
		if (r->get_layer_name().contains("/")) other = true;
	}
	if (is_inside_tree()) {
		int f = 1;
		if (restricting != rules_restricting) f |= 2;
		if (other || rules_other_nodes) f |= 4;
		rules_change |= f;
	}
	rules_restricting = restricting;
	rules_other_nodes = other;
	notify_changed();
}

float TerrainPath::rules_reach() const {
	float m = 0.f;
	for (int i = 0; i < layer_rules.size(); i++) {
		Ref<ScatterPathRule> r = layer_rules[i];
		if (r.is_valid() && (r->get_rule() == 0 || r->get_rule() == 1)) m = std::max(m, std::max(0.f, r->get_range()) + std::max(0.f, r->get_falloff()));
	}
	return m;
}

PackedStringArray TerrainPath::get_path_layer_choices() const {
	PackedStringArray out;
	TerrainScatter *own = get_scatter();
	if (!own) return out;
	out = own->get_layer_choices(false);
	bool after = false; // the path reaches the layers of its own node and the nodes after it in the stack
	for (TerrainScatter *ts : own->get_stack()) {
		if (ts == own) {
			after = true;
			continue;
		}
		if (!after) continue;
		const PackedStringArray names = ts->get_layer_choices(false);
		for (int i = 0; i < names.size(); i++) out.push_back(String(ts->get_name()) + "/" + names[i]);
	}
	return out;
}

PackedVector3Array TerrainPath::get_centerline(float p_spacing) const {
	PackedVector3Array out;
	Ref<Curve3D> c = get_curve();
	if (c.is_null() || c->get_point_count() < 2) return out;
	const Transform3D xf = is_inside_tree() ? get_global_transform() : get_transform();
	const float len = (float)c->get_baked_length();
	if (len <= 1e-4f) return out;
	const int n = std::max(2, std::min(20000, (int)std::ceil(len / std::max(0.1f, p_spacing)) + 1));
	for (int i = 0; i < n; i++) out.push_back(xf.xform(c->sample_baked(len * (float)i / (float)(n - 1), true)));
	if (has_curl()) {
		std::vector<float> w = base_widths_along(n);
		apply_curl(out, w);
	}
	return out;
}

float TerrainPath::get_length() const {
	const PackedVector3Array cl = get_centerline(1.f);
	float l = 0.f;
	for (int i = 1; i < cl.size(); i++) l += Vector2(cl[i].x - cl[i - 1].x, cl[i].z - cl[i - 1].z).length();
	return l;
}

Dictionary TerrainPath::get_cross_section_at(float p_offset) const {
	Dictionary d;
	const PackedVector3Array cl = get_centerline(0.5f);
	if (cl.size() < 2) return d;
	float acc = 0.f;
	int i = 1;
	for (; i < cl.size(); i++) {
		const float seg = Vector2(cl[i].x - cl[i - 1].x, cl[i].z - cl[i - 1].z).length();
		if (acc + seg >= p_offset || i == cl.size() - 1) {
			const float u = seg > 1e-6f ? std::min(1.f, std::max(0.f, (p_offset - acc) / seg)) : 0.f;
			Vector3 p = cl[i - 1].lerp(cl[i], u);
			Vector3 tan = cl[i] - cl[i - 1];
			tan.y = 0.f;
			TerrainScatter *ts = get_scatter();
			const float h = ts ? ts->get_terrain_height(p) : NAN;
			if (std::isfinite(h)) p.y = h;
			const std::vector<float> ws = widths_along((int)cl.size());
			d["position"] = p;
			d["tangent"] = tan.normalized();
			d["half_width"] = 0.5f * (ws[i - 1] + (ws[i] - ws[i - 1]) * u);
			d["shoulder_width"] = shoulder_width;
			d["depth"] = depth;
			return d;
		}
		acc += seg;
	}
	return d;
}

void TerrainPath::get_draped_edges(float p_spacing, PackedVector3Array &r_left, PackedVector3Array &r_right) const {
	r_left.clear();
	r_right.clear();
	const PackedVector3Array cl = get_centerline(p_spacing);
	const float fallback = is_inside_tree() ? get_global_position().y : get_position().y;
	const std::vector<float> ws = widths_along((int)cl.size());
	const int last = (int)cl.size() - 1;
	const bool loop = is_loop() && last > 2;
	for (int i = 0; i < cl.size(); i++) {
		const Vector3 a = cl[loop && i == 0 ? last - 1 : std::max(0, i - 1)], b = cl[loop && i == last ? 1 : std::min(last, i + 1)];
		Vector2 dir(b.x - a.x, b.z - a.z);
		if (dir.length() < 1e-6f) continue;
		dir = dir.normalized();
		const Vector2 nrm(-dir.y, dir.x);
		const float hw = 0.5f * ws[i];
		const Vector2 l(cl[i].x + nrm.x * hw, cl[i].z + nrm.y * hw), r(cl[i].x - nrm.x * hw, cl[i].z - nrm.y * hw);
		const bool own = height_mode == 1; // the path's own heights: the edges are level with the centre line
		r_left.push_back(Vector3(l.x, own ? cl[i].y : draped_height(l.x, l.y, fallback), l.y));
		r_right.push_back(Vector3(r.x, own ? cl[i].y : draped_height(r.x, r.y, fallback), r.y));
	}
}

// ------------------------------------------------------------------ E1: road / water surface mesh
void TerrainPath::_notification(int p_what) {
	if (p_what == NOTIFICATION_PROCESS) { // P4: a simulation is running; pick its result up on the main thread
		if (sim_job && sim_job->done.load()) finish_simulation();
		else if (sim_job) update_live_mesh();
		return;
	}
	if (p_what == NOTIFICATION_INTERNAL_PROCESS) {
		river_live::tick(this, get_process_delta_time());
		tick_path_meshes();
		// sound: water meshes, in a running game (and in the editor when asked), while shown
		const bool audible = mesh_type == 2 && get_enabled() && is_visible_in_tree() && (!Engine::get_singleton()->is_editor_hint() || sound_in_editor);
		if (audible || sound) ensure_sound()->tick(get_process_delta_time(), audible);
		return;
	}
	if (p_what == NOTIFICATION_EXIT_TREE) {
		river_live::remove(this);
		sound.reset(); // (its players leave with the path)
		spray.reset(); // (its copies of the spray scene go)
		curtain.reset(); // (its render instance goes)
		free_mesh_instance(); // out of the world (it is made again on entering)
		free_path_meshes();
		if (sim_job) { // removed while simulating: stop it (the river that runs it waits and frees the others)
			std::shared_ptr<SimJob> job = sim_job;
			job->cancel.store(true);
			if (sim_task >= 0) {
				WorkerThreadPool::get_singleton()->wait_for_task_completion(sim_task);
				for (uint64_t id : job->members)
					if (TerrainPath *p = Object::cast_to<TerrainPath>(UtilityFunctions::instance_from_id((int64_t)id))) p->sim_job.reset();
			}
			sim_job.reset();
			sim_task = -1;
			set_process(false);
		}
		live_mesh.unref();
		last_job.reset();
		return;
	}
	if (p_what == NOTIFICATION_EDITOR_PRE_SAVE) {
		write_mesh_file();
		write_path_mesh_file();
		return;
	}
	if (p_what == NOTIFICATION_ENTER_TREE && is_node_ready()) { // moved in the tree, or the scene came back
		ensure_mesh_node();
		river_live::add(this);
		show_mesh();
		show_path_meshes();
		return;
	}
	if (p_what == NOTIFICATION_VISIBILITY_CHANGED) { // hiding the path hides its mesh
		show_mesh();
		update_path_mesh_visibility();
		return;
	}
	if (p_what == NOTIFICATION_READY) {
		fill_default_materials();
		restore_mesh_material(); // a mesh loaded from its file comes without one
		if (surface_mesh.is_valid() && !surface_mesh->get_path().is_empty() && surface_mesh->get_path() == get_mesh_file_path()) mesh_written = surface_mesh; // as in its file
		ensure_mesh_node();
		river_live::add(this);
		set_process_internal(true);
		show_mesh();
		if (path_mesh_data.is_valid() && path_mesh_data->get_path().get_file() == String("scatter_mesh_bent_") + get_area_uid() + ".res") path_mesh_written = path_mesh_data;
		show_path_meshes();
		if (const Callable cb = callable_mp(this, &TerrainPath::refresh_zones); !is_connected("volume_changed", cb)) connect("volume_changed", cb);
		if (!path_meshes.is_empty()) queue_path_meshes(); // nothing is built when the saved ones are still right
		// nothing saved yet (older scene or a new path): build it once the terrain is loaded
		if (mesh_type != 0 && surface_mesh.is_null() && Engine::get_singleton()->is_editor_hint()) call_deferred("rebuild_surface_mesh");
		else if (mesh_type == 2 && Engine::get_singleton()->is_editor_hint()) call_deferred("compute_bank_report"); // P6, once the terrain is loaded
	}
}

void TerrainPath::ensure_mesh_node() {
	if (mesh_instance.is_valid() || !is_inside_tree()) return;
	RenderingServer *rs = RenderingServer::get_singleton();
	Ref<World3D> world = get_world_3d();
	if (!rs || world.is_null()) return;
	mesh_instance = rs->instance_create();
	rs->instance_set_scenario(mesh_instance, world->get_scenario());
	rs->instance_set_transform(mesh_instance, Transform3D()); // the vertices are in world space
	rs->instance_attach_object_instance_id(mesh_instance, get_instance_id()); // clicking the water or road selects this path
}

void TerrainPath::free_mesh_instance() {
	if (!mesh_instance.is_valid()) return;
	if (RenderingServer *rs = RenderingServer::get_singleton()) rs->free_rid(mesh_instance);
	mesh_instance = RID();
}

void TerrainPath::show_mesh() {
	if (!mesh_instance.is_valid()) return;
	RenderingServer *rs = RenderingServer::get_singleton();
	// while rivers simulate with the live view, the one that runs them shows the water of all of them
	const bool live = sim_job && is_live_previewing();
	Ref<ArrayMesh> shown = live ? (sim_task >= 0 ? live_mesh : Ref<ArrayMesh>()) : mesh_over_main(mesh_over_lakes(surface_mesh));
	update_waterfalls(); // the falling sheets over the river's water (which stays whole)
	const bool on = mesh_type != 0 && get_enabled() && shown.is_valid();
	rs->instance_set_base(mesh_instance, on ? shown->get_rid() : RID());
	rs->instance_geometry_set_cast_shadows_setting(mesh_instance, mesh_cast_shadows ? RenderingServer::SHADOW_CASTING_SETTING_ON : RenderingServer::SHADOW_CASTING_SETTING_OFF);
	rs->instance_set_visible(mesh_instance, on && is_visible_in_tree());
	if (mesh_type == 2 || water_drawn.is_valid()) {
		// a branch that fades out over its main river is drawn after it: water is sorted by the middle of its mesh
		float later = 0.f;
		TerrainPath *main = on && !live && join_shown.is_valid() && shown == join_shown ? get_parent_river() : nullptr;
		const Vector3 c = shown.is_valid() ? shown->get_aabb().get_center() : Vector3();
		for (Vector3 at = c; main && main->water_drawn.is_valid(); main = main->get_parent_river()) {
			const Vector3 m = main->water_drawn->get_aabb().get_center();
			later += at.distance_to(m) + 5.f;
			at = m;
		}
		rs->instance_set_pivot_data(mesh_instance, later, true);
		water_drawn = on && !live && mesh_type == 2 && is_visible_in_tree() ? shown : Ref<ArrayMesh>();
		const uint64_t id = water_drawn.is_valid() ? (uint64_t)water_drawn->get_instance_id() : 0;
		if (id != water_drawn_told && !preview_build) { // (while it is dragged the branches wait for the finished water)
			water_drawn_told = id;
			water_geometry.reset();
			for (int i = 0; i < get_child_count(); i++)
				if (TerrainPath *b = Object::cast_to<TerrainPath>(get_child(i))) callable_mp(b, &TerrainPath::main_water_changed).call_deferred();
		}
	}
	push_water_params();
	river_live::changed(this);
	update_spray();
}

// The spray effect where the water sprays (river_spray.h), read from the water mesh, and where the Fall points'
// waterfalls land; hidden while a simulation's live view runs.
void TerrainPath::update_spray() {
	const bool live = sim_job && is_live_previewing();
	const bool on = mesh_type == 2 && get_enabled() && is_visible_in_tree() && !live;
	const Ref<ArrayMesh> water = mesh_type == 2 ? surface_mesh : Ref<ArrayMesh>();
	const Ref<PackedScene> scene = spray_scene_used();
	if (scene.is_null() && !spray) return;
	if (!spray) spray = std::make_unique<RiverSpray>();
	static const std::vector<sc::Curtain> none;
	// (with spray off nothing at all, the falls' own mist too, as before)
	spray->update(this, water, scene, water_spray_spacing, on, curtain ? curtain->get_curtains() : none, scene.is_valid() ? water_fall_mist_scene : Ref<PackedScene>());
}

Ref<PackedScene> TerrainPath::spray_scene_used() const {
	if (!water_spray) return Ref<PackedScene>();
	if (water_spray_scene.is_valid()) return water_spray_scene;
	if (!default_spray_tried) { // the addon's own: mist and droplets where falls land
		default_spray_tried = true;
		static const char *PATH = "res://addons/terrain3d_scatter/effects/waterfall_mist.tscn";
		if (ResourceLoader::get_singleton()->exists(PATH)) default_spray = ResourceLoader::get_singleton()->load(PATH);
	}
	return default_spray;
}

void TerrainPath::set_water_spray(bool v) {
	water_spray = v;
	if (is_inside_tree()) update_spray();
}

void TerrainPath::set_water_spray_scene(const Ref<PackedScene> &v) {
	water_spray_scene = v;
	if (is_inside_tree()) update_spray();
}

void TerrainPath::set_water_spray_spacing(float v) {
	water_spray_spacing = std::max(0.5f, v);
	if (is_inside_tree()) update_spray();
}

Dictionary TerrainPath::get_spray_stats() const {
	Dictionary d;
	const bool on = spray && spray_scene_used().is_valid();
	d["instances"] = on ? spray->get_instance_count() : 0;
	PackedVector3Array pts;
	PackedFloat32Array str;
	if (on)
		for (const sc::SprayEmitter &e : spray->get_emitters()) {
			pts.push_back(Vector3(e.x, e.y, e.z));
			str.push_back(e.strength);
		}
	d["points"] = pts;
	d["strengths"] = str;
	return d;
}

void TerrainPath::set_water_fall_material(const Ref<Material> &v) {
	water_fall_material = v;
	show_mesh();
}

void TerrainPath::set_water_fall_foam_material(const Ref<Material> &v) {
	water_fall_foam_material = v;
	show_mesh();
}

void TerrainPath::set_water_fall_mist_scene(const Ref<PackedScene> &v) {
	water_fall_mist_scene = v;
	if (is_inside_tree()) update_spray();
}

// Removed (unreleased): rocks placed around waterfalls. Kept bound, not shown, so scenes that saved them load quietly.
void TerrainPath::set_water_fall_rocks(const Array &v) {}
void TerrainPath::set_water_fall_rock_size(float v) {}

// The Fall points' waterfalls as set: the lip at the point, downstream along the curve there.
std::vector<sc::FallSpec> TerrainPath::fall_specs() const {
	std::vector<sc::FallSpec> out;
	const Ref<Curve3D> c = get_curve();
	if (path_mode != 1 || mesh_type != 2 || c.is_null() || c->get_point_count() < 2 || !is_inside_tree()) return out;
	const Transform3D xf = get_global_transform();
	const float len = (float)c->get_baked_length();
	const int pc = (int)c->get_point_count();
	for (int i = 0; i + 1 < pc; i++) { // the last point is the mouth: nothing below it to fall to
		if (get_point_step(i) != STEP_MODE_WATERFALL) continue;
		const Vector3 p = xf.xform(c->get_point_position(i));
		const float off = i == 0 ? 0.f : (float)c->get_closest_offset(c->get_point_position(i));
		Vector3 d = xf.xform(c->sample_baked(std::min(len, off + 1.f))) - xf.xform(c->sample_baked(std::max(0.f, off - 1.f)));
		d.y = 0.f;
		if (d.length() < 1e-4f) continue;
		d = d.normalized();
		if (water_flow_direction == 1) d = -d; // drawn from the mouth up
		sc::FallSpec f;
		f.id = i;
		f.x = p.x;
		f.z = p.z;
		f.ux = d.x;
		f.uz = d.z;
		f.width = get_point_step_value(i, STEP_VALUE_WIDTH);
		f.throw_dist = get_point_step_value(i, STEP_VALUE_THROW);
		f.break_up = get_point_step_value_used(i, STEP_VALUE_BREAK_UP);
		f.mist = get_point_step_value_used(i, STEP_VALUE_MIST);
		f.thickness = get_point_step_value_used(i, STEP_VALUE_THICKNESS);
		f.core_sheets = (int)std::lround(get_point_step_value_used(i, STEP_VALUE_CORE_SHEETS));
		f.shell_sheets = (int)std::lround(get_point_step_value_used(i, STEP_VALUE_SHELL_SHEETS));
		f.strand_sheets = (int)std::lround(get_point_step_value_used(i, STEP_VALUE_STRAND_SHEETS));
		f.river_width = std::max(1.f, width + get_point_width_offset(i));
		f.discharge = sim_discharge > 0.f ? sim_discharge : std::max(1.f, width) * std::max(0.05f, water_level) * 0.8f; // (as the simulation's own)
		out.push_back(f);
	}
	return out;
}

void TerrainPath::update_waterfalls() {
	const bool live = sim_job && is_live_previewing();
	const bool on = mesh_type == 2 && get_enabled() && is_visible_in_tree() && !live;
	const std::vector<sc::FallSpec> specs = fall_specs();
	if (specs.empty() && !curtain) return;
	if (!curtain) curtain = std::make_unique<RiverCurtain>();
	// the terrain's height: where the edge is and where the water lands, so a Waterfall point over a cliff has its fall
	// with or without simulated water there. Read at the terrain's vertices once each (a call into Terrain3D per sample
	// is slow) and interpolated between them
	sc::GroundFn ground;
	uint64_t ground_key = 1469598103934665603ull;
	TerrainScatter *ts = get_scatter();
	Object *t3d = ts ? ts->get_terrain_object() : nullptr;
	if (ts && t3d && !specs.empty()) {
		const float vs = std::max(0.01f, (float)(double)t3d->call("get_vertex_spacing"));
		auto cache = std::make_shared<std::unordered_map<int64_t, float>>();
		const String sig = water_displacement > 0.f ? GroundDisplacement::signature(t3d, water_displacement) : String();
		const String sig_now = sig.is_empty() ? sig : sig + String("#") + String::num_uint64(GroundDisplacement::textures_epoch());
		if (sig_now != fall_disp_sig) { // (the ground as drawn: as the water mesh)
			fall_disp_sig = sig_now;
			fall_disp.reset(sig.is_empty() ? nullptr : make_displacement().release());
		}
		std::shared_ptr<GroundDisplacement> disp = fall_disp;
		const CharString sig8 = sig.utf8();
		for (int i = 0; i < sig8.length(); i++) ground_key = (ground_key ^ (uint8_t)sig8.get_data()[i]) * 1099511628211ull;
		ground = [ts, vs, cache, disp](float p_x, float p_z) -> float {
			const float fx = p_x / vs, fz = p_z / vs;
			const int x0 = (int)std::floor(fx), z0 = (int)std::floor(fz);
			const float u = fx - x0, v = fz - z0;
			auto at = [&](int x, int z) {
				const int64_t k = ((int64_t)x << 32) ^ (int64_t)(uint32_t)z;
				auto it = cache->find(k);
				if (it != cache->end()) return it->second;
				const float h = ts->get_terrain_height(Vector3(x * vs, 0.f, z * vs));
				(*cache)[k] = h;
				return h;
			};
			const float a = at(x0, z0), b = at(x0 + 1, z0), c = at(x0, z0 + 1), d = at(x0 + 1, z0 + 1);
			if (!std::isfinite(a) || !std::isfinite(b) || !std::isfinite(c) || !std::isfinite(d)) return NAN;
			// the terrain is drawn as two triangles per cell, split one way or the other: the higher of the two splits
			// (and of the smooth surface), so water running down a steep face stays on the rock, not inside it
			const float h1 = u > v ? a + (b - a) * u + (d - b) * v : a + (c - a) * v + (d - c) * u;
			const float h2 = u + v < 1.f ? a + (b - a) * u + (c - a) * v : d + (c - d) * (1.f - u) + (b - d) * (1.f - v);
			const float hb = (a * (1.f - u) + b * u) * (1.f - v) + (c * (1.f - u) + d * u) * v;
			return std::max(hb, std::max(h1, h2)) + (disp ? disp->at(p_x, p_z) : 0.f);
		};
		// (the ground where each fall is, from 4 m above the point to 40 m below it, at its middle and both sides: a
		// re-shaped edge or face rebuilds it. A carve often changes the face below and not the edge, and comes after the
		// water mesh it was simulated on: only the terrain tells)
		for (const sc::FallSpec &f : specs) {
			const float half = 0.5f * (f.width > 0.f ? f.width : f.river_width);
			for (int k = -4; k <= 40; k++)
				for (float a : { -half, 0.f, half }) {
					const float h = ground(f.x + f.ux * k - f.uz * a, f.z + f.uz * k + f.ux * a);
					uint32_t b;
					memcpy(&b, &h, 4);
					ground_key = (ground_key ^ b) * 1099511628211ull;
				}
		}
	}
	curtain->update(this, mesh_type == 2 ? surface_mesh : Ref<ArrayMesh>(), ground, ground_key, specs, water_fall_material, water_fall_foam_material, on);
	push_fall_params();
}

Dictionary TerrainPath::get_waterfall_stats() const {
	Dictionary d;
	PackedInt32Array points;
	PackedFloat32Array drops, widths, throws;
	PackedVector3Array lips;
	if (curtain)
		for (const sc::Curtain &c : curtain->get_curtains()) {
			points.push_back(c.id);
			drops.push_back(c.drop);
			widths.push_back(c.width);
			throws.push_back(c.throw_used);
			lips.push_back(Vector3(c.cx, c.lip_y, c.cz));
		}
	d["points"] = points;
	d["lips"] = lips;
	d["drops"] = drops;
	d["widths"] = widths;
	d["throws"] = throws;
	d["triangles"] = curtain ? curtain->get_triangle_count() : 0;
	return d;
}

// P3: colour presets for the water shader: absorption per metre (r, g, b), scattered colour (sRGB), turbidity
namespace {
struct WaterPreset {
	Vector3 absorption;
	Color scatter;
	float turbidity;
};
const WaterPreset WATER_PRESETS[] = {
	{ Vector3(0.42f, 0.11f, 0.075f), Color(0.035f, 0.11f, 0.095f), 0.8f }, // 0 (material: not used)
	{ Vector3(0.08f, 0.08f, 0.08f), Color(0.02f, 0.02f, 0.02f), 0.15f }, // 1 Clear stream: no tint, a little darker with depth
	{ Vector3(0.6f, 0.12f, 0.08f), Color(0.07f, 0.28f, 0.3f), 1.3f }, // 2 Turquoise: glacial rock flour scatters blue-green
	{ Vector3(0.45f, 0.14f, 0.2f), Color(0.04f, 0.13f, 0.06f), 0.9f }, // 3 Green river: algae take some blue
	{ Vector3(0.35f, 0.65f, 1.3f), Color(0.06f, 0.035f, 0.012f), 0.5f }, // 4 Dark forest creek: tannins take the blue (tea-brown)
	{ Vector3(0.5f, 0.7f, 1.0f), Color(0.3f, 0.22f, 0.12f), 3.f }, // 5 Muddy: silt scatters brown, you see little
};
} // namespace

void TerrainPath::preset_look(int p_preset, Vector3 &r_absorption, Vector3 &r_scatter, float &r_turbidity) {
	const auto &w = WATER_PRESETS[std::min(5, std::max(0, p_preset))];
	const Color lin = w.scatter.srgb_to_linear(); // the shader's instance value is linear
	r_absorption = w.absorption;
	r_scatter = Vector3(lin.r, lin.g, lin.b);
	r_turbidity = w.turbidity;
}

void TerrainPath::water_look(Vector3 &r_absorption, Vector3 &r_scatter, float &r_turbidity) const {
	if (water_preset == 0) { // the material's colour
		r_absorption = r_scatter = Vector3(-1.f, -1.f, -1.f);
		r_turbidity = -1.f;
		return;
	}
	const Color lin = water_scatter_color.srgb_to_linear();
	r_absorption = Vector3(std::max(0.f, water_absorption.x), std::max(0.f, water_absorption.y), std::max(0.f, water_absorption.z));
	r_scatter = Vector3(lin.r, lin.g, lin.b);
	r_turbidity = std::max(0.f, water_turbidity);
}

// ------------------------------------------------------------------ lakes
std::vector<TerrainArea *> TerrainPath::lakes_near() const {
	std::vector<TerrainArea *> out;
	if (TerrainArea::lakes().empty() || !is_inside_tree()) return out;
	const TerrainScatter *ts = get_scatter();
	const AABB r = get_bounds().grow(30.f);
	for (TerrainArea *l : TerrainArea::lakes()) {
		if (!l->shows_lake() || l->get_scatter() != ts) continue;
		const AABB b = l->get_bounds();
		if (b.size == Vector3() || r.position.x > b.position.x + b.size.x || r.position.x + r.size.x < b.position.x || r.position.z > b.position.z + b.size.z || r.position.z + r.size.z < b.position.z) continue;
		out.push_back(l);
	}
	return out;
}

std::vector<sc::LakeMouth> TerrainPath::mouths_in(const sc::LakeShape &p_shape) const {
	const PackedVector3Array cl = get_centerline(1.f);
	std::vector<float> x, z;
	for (int i = 0; i < cl.size(); i++) {
		x.push_back(cl[i].x);
		z.push_back(cl[i].z);
	}
	std::vector<sc::LakeMouth> out = sc::lake_mouths(p_shape, x, z, widths_along(cl.size()), water_flow_direction == 1);
	for (sc::LakeMouth &m : out) { // its speed there, as its water shows it
		float v = 0.9f;
		if (sim_active) v = sim_discharge > 0.f ? sim_discharge / std::max(0.1f, 2.f * m.hw * std::max(0.1f, water_level)) : 0.8f;
		m.speed = std::min(2.5f, std::max(0.1f, v)) * water_flow_speed;
	}
	return out;
}

void TerrainPath::lakes_changed() {
	if (!is_inside_tree() || !is_node_ready() || mesh_type != 2) return;
	// fixed-level water: its levels follow the lake's (in a game the saved mesh has them); simulated water stays
	if (Engine::get_singleton()->is_editor_hint() && !sim_active && surface_mesh.is_valid()) rebuild_surface_mesh();
	else show_mesh();
}

// The water mesh as it is drawn: where it meets a lake it comes to the lake's level and fades out over the lake's surface,
// which goes on under it. The mesh itself (saved, simulated) stays as it is. Without a lake near: the mesh itself.
Ref<ArrayMesh> TerrainPath::mesh_over_lakes(const Ref<ArrayMesh> &p_mesh) {
	const std::vector<TerrainArea *> near = mesh_type == 2 && p_mesh.is_valid() && p_mesh->get_surface_count() > 0 ? lakes_near() : std::vector<TerrainArea *>();
	std::vector<std::shared_ptr<const sc::LakeShape>> keep;
	std::vector<sc::LakeWater> water;
	for (TerrainArea *l : near)
		if (auto s = l->get_lake_shape()) {
			keep.push_back(s);
			water.push_back({ s.get(), l->get_lake_water_level() });
		}
	if (water.empty()) {
		lake_shown.unref();
		lake_shown_key = 0;
		return p_mesh;
	}
	sc::Hasher h;
	h.word(p_mesh->get_instance_id());
	h.f(width);
	for (const sc::LakeWater &w : water) {
		h.f(w.level);
		h.vec(w.shape->px);
		h.vec(w.shape->pz);
	}
	const Ref<Material> mat = p_mesh->surface_get_material(0);
	if (lake_shown_key == h.h) {
		if (lake_shown.is_null()) return p_mesh; // looked at before: it doesn't reach them
		lake_shown->surface_set_material(0, mat);
		return lake_shown;
	}
	lake_shown_key = h.h;
	lake_shown.unref();
	Array a = p_mesh->surface_get_arrays(0);
	if (a.size() < Mesh::ARRAY_MAX) return p_mesh;
	PackedVector3Array pos = a[Mesh::ARRAY_VERTEX], nrm = a[Mesh::ARRAY_NORMAL];
	PackedColorArray col = a[Mesh::ARRAY_COLOR];
	PackedFloat32Array c0 = a[Mesh::ARRAY_CUSTOM0];
	const PackedInt32Array idx = a[Mesh::ARRAY_INDEX];
	const int n = pos.size();
	if (n < 3 || idx.size() < 3) return p_mesh;
	std::vector<float> p((size_t)n * 3);
	for (int i = 0; i < n; i++)
		for (int k = 0; k < 3; k++) p[(size_t)i * 3 + k] = pos[i][k];
	const sc::LakeBlend B = sc::lake_blend(p, std::vector<int>(idx.ptr(), idx.ptr() + idx.size()), water, width);
	if (!B.any || B.index.empty()) return p_mesh;
	if (col.size() != n) {
		col.resize(n);
		col.fill(Color(1, 1, 1, 1));
	}
	for (int i = 0; i < n; i++) {
		pos.set(i, Vector3(p[(size_t)i * 3], B.y[i], p[(size_t)i * 3 + 2]));
		if (B.fade[i] < 1.f) col.set(i, Color(B.fade[i], col[i].g, col[i].b, col[i].a));
		if (B.calm[i] <= 0.f) continue;
		if (nrm.size() == n) nrm.set(i, (nrm[i] + (Vector3(0, 1, 0) - nrm[i]) * B.calm[i]).normalized());
		if (c0.size() == n * 4) c0.set(i * 4 + 3, c0[i * 4 + 3] * (1.f - B.calm[i])); // steepness
	}
	a[Mesh::ARRAY_VERTEX] = pos;
	a[Mesh::ARRAY_NORMAL] = nrm;
	a[Mesh::ARRAY_COLOR] = col;
	a[Mesh::ARRAY_CUSTOM0] = c0;
	PackedInt32Array seen;
	seen.resize((int64_t)B.index.size());
	for (size_t i = 0; i < B.index.size(); i++) seen.set((int64_t)i, B.index[i]);
	a[Mesh::ARRAY_INDEX] = seen;
	lake_shown.instantiate();
	lake_shown->add_surface_from_arrays(Mesh::PRIMITIVE_TRIANGLES, a, TypedArray<Array>(), Dictionary(), (int64_t)p_mesh->surface_get_format(0) & ((int64_t)0xFFF << Mesh::ARRAY_FORMAT_CUSTOM_BASE));
	if (lake_shown->get_surface_count() == 0) {
		lake_shown.unref();
		return p_mesh;
	}
	lake_shown->surface_set_material(0, mat);
	return lake_shown;
}

// ------------------------------------------------------------------ branches over their main river
std::shared_ptr<const TerrainPath::WaterGeometry> TerrainPath::get_water_geometry() {
	if (water_geometry || water_drawn.is_null() || water_drawn->get_surface_count() == 0) return water_geometry;
	const Array a = water_drawn->surface_get_arrays(0);
	if (a.size() < Mesh::ARRAY_MAX) return nullptr;
	auto g = std::make_shared<WaterGeometry>();
	const PackedVector3Array v = a[Mesh::ARRAY_VERTEX];
	const PackedInt32Array ix = a[Mesh::ARRAY_INDEX];
	const int n = v.size();
	g->normal = a[Mesh::ARRAY_NORMAL];
	g->tangent = a[Mesh::ARRAY_TANGENT];
	g->custom0 = a[Mesh::ARRAY_CUSTOM0];
	g->custom1 = a[Mesh::ARRAY_CUSTOM1];
	g->color = a[Mesh::ARRAY_COLOR];
	if (n < 3 || ix.size() < 3 || g->normal.size() != n || g->tangent.size() != n * 4 || g->custom0.size() != n * 4) return nullptr;
	g->pos.resize((size_t)n * 3);
	for (int i = 0; i < n; i++)
		for (int k = 0; k < 3; k++) g->pos[(size_t)i * 3 + k] = v[i][k];
	g->index.assign(ix.ptr(), ix.ptr() + ix.size());
	water_geometry = g;
	return water_geometry;
}

// The main river's water came, went or changed: this branch's meets it anew.
void TerrainPath::main_water_changed() {
	if (!is_inside_tree() || !is_node_ready() || mesh_type != 2) return;
	show_mesh();
	// Its own levels follow too, so its width fits its banks: once the main water is left alone (a slider being dragged
	// changes it many times a second, and a rebuild reads the ground anew).
	if (!Engine::get_singleton()->is_editor_hint()) return;
	join_wait++;
	get_tree()->create_timer(0.4)->connect("timeout", callable_mp(this, &TerrainPath::follow_main_water));
}

void TerrainPath::follow_main_water() {
	if (--join_wait > 0 || !is_inside_tree() || sim_active || sim_job || surface_mesh.is_null() || mesh_type != 2) return;
	const TerrainPath *main = get_parent_river();
	if (!main || main->water_drawn.is_null() || built_beside == (uint64_t)main->water_drawn->get_instance_id()) return;
	// opened with the scene: only when they don't meet (saved by an older version)
	const bool moved = built_beside != 0 ? std::fabs(join_gap - built_gap) > 0.02f : join_gap > 0.04f;
	if (moved) rebuild_surface_mesh();
}

// The water mesh of a branch as it is drawn (core/river_join.h). Simulated together, both are one mesh already.
Ref<ArrayMesh> TerrainPath::mesh_over_main(const Ref<ArrayMesh> &p_mesh) {
	TerrainPath *main = mesh_type == 2 && !sim_active && p_mesh.is_valid() && p_mesh->get_surface_count() > 0 ? get_parent_river() : nullptr;
	if (!main || main->water_drawn.is_null()) {
		join_shown.unref();
		join_over = join_of = 0;
		return p_mesh;
	}
	const Ref<Material> mat = p_mesh->surface_get_material(0);
	const uint64_t over = main->water_drawn->get_instance_id(), of = p_mesh->get_instance_id();
	if (join_over == over && join_of == of) {
		if (join_shown.is_null()) return p_mesh; // looked at before: it doesn't reach the main water
		join_shown->surface_set_material(0, mat);
		return join_shown;
	}
	join_over = over;
	join_of = of;
	join_shown.unref();
	join_gap = 0.f;
	const std::shared_ptr<const WaterGeometry> M = main->get_water_geometry();
	const Array a = p_mesh->surface_get_arrays(0);
	if (!M || a.size() < Mesh::ARRAY_MAX) return p_mesh;
	const PackedVector3Array pos = a[Mesh::ARRAY_VERTEX], nrm = a[Mesh::ARRAY_NORMAL];
	const PackedFloat32Array tan = a[Mesh::ARRAY_TANGENT], c0 = a[Mesh::ARRAY_CUSTOM0], c1 = a[Mesh::ARRAY_CUSTOM1];
	const PackedVector2Array uv = a[Mesh::ARRAY_TEX_UV], uv2 = a[Mesh::ARRAY_TEX_UV2];
	const PackedColorArray col = a[Mesh::ARRAY_COLOR];
	const PackedInt32Array idx = a[Mesh::ARRAY_INDEX];
	const int n = pos.size();
	if (n < 3 || idx.size() < 3 || nrm.size() != n || tan.size() != n * 4 || c0.size() != n * 4 || c1.size() != n * 4 || uv.size() != n || uv2.size() != n || col.size() != n) return p_mesh;
	std::vector<float> p((size_t)n * 3);
	for (int i = 0; i < n; i++)
		for (int k = 0; k < 3; k++) p[(size_t)i * 3 + k] = pos[i][k];
	const AABB box = p_mesh->get_aabb().grow(20.f);
	const sc::WaterSurface surface(M->pos, M->index, box.position.x, box.position.z, box.position.x + box.size.x, box.position.z + box.size.z);
	if (surface.empty()) return p_mesh;
	const std::vector<float> ws = widths_along(8); // at its mouth
	const sc::RiverJoin J = sc::river_join(p, std::vector<int>(idx.ptr(), idx.ptr() + idx.size()), surface, ws.empty() ? width : (water_flow_direction == 1 ? ws.front() : ws.back()));
	if (!J.any || J.index.empty()) return p_mesh;
	join_gap = J.gap;
	const int m = (int)J.verts.size();
	PackedVector3Array pos2, nrm2;
	PackedFloat32Array tan2, c02, c12;
	PackedVector2Array uvb, uv2b;
	PackedColorArray col2;
	pos2.resize(m);
	nrm2.resize(m);
	uvb.resize(m);
	uv2b.resize(m);
	col2.resize(m);
	tan2.resize(m * 4);
	c02.resize(m * 4);
	c12.resize(m * 4);
	// the direction of a flow (x across, y along the river, as in UV2) in the world, and back
	auto across = [](const float *p_tan) {
		const Vector2 r(p_tan[0], p_tan[2]);
		return r.length_squared() > 1e-8f ? r.normalized() : Vector2(1, 0);
	};
	const bool main_c1 = M->custom1.size() == M->custom0.size(), main_col = M->color.size() == M->normal.size();
	for (int i = 0; i < m; i++) {
		const sc::RiverJoin::Vert &v = J.verts[i];
		Vector3 q, nn;
		Vector2 t0, t1;
		Color c(0, 0, 0, 0);
		float t[4] = { 0, 0, 0, tan[v.v[0] * 4 + 3] }, f[4] = { 0, 0, 0, 0 }, g[4] = { 0, 0, 0, 0 };
		for (int k = 0; k < 3; k++) {
			const float w = v.w[k];
			if (w == 0.f) continue;
			const int o = v.v[k];
			q += pos[o] * w;
			nn += nrm[o] * w;
			t0 += uv[o] * w;
			t1 += uv2[o] * w;
			c += col[o] * w;
			for (int j = 0; j < 4; j++) {
				if (j < 3) t[j] += tan[o * 4 + j] * w;
				f[j] += c0[o * 4 + j] * w;
				g[j] += c1[o * 4 + j] * w;
			}
		}
		if (v.main.ok && (v.flat > 0.f || v.turn > 0.f)) {
			Vector3 mn;
			float mt[4] = { 0, 0, 0, 0 }, mf[4] = { 0, 0, 0, 0 }, mfoam = 0.f, ma = 0.f;
			for (int k = 0; k < 3; k++) {
				const int o = v.main.v[k];
				const float w = v.main.w[k];
				mn += M->normal[o] * w;
				for (int j = 0; j < 4; j++) {
					mt[j] += M->tangent[o * 4 + j] * w;
					mf[j] += M->custom0[o * 4 + j] * w;
				}
				if (main_c1) mfoam += M->custom1[o * 4] * w;
				if (main_col) ma += M->color[o].a * w;
			}
			nn += (mn - nn) * v.flat;
			f[3] += (mf[3] - f[3]) * v.flat; // steepness
			if (main_c1) g[0] += (mfoam - g[0]) * v.flat;
			if (main_col) c.a += (ma - c.a) * v.flat;
			// its current bends into the main river's
			const Vector2 R = across(t), RM = across(mt), D(-R.y, R.x), DM(-RM.y, RM.x);
			const Vector2 mine = Vector2(f[0], f[1]).normalized(), world = (RM * mf[0] + DM * mf[1]).normalized();
			const Vector2 to(world.dot(R), world.dot(D));
			Vector2 dir = mine + (to - mine) * v.turn;
			if (dir.length() < 0.05f) dir = v.turn < 0.5f ? mine : to;
			dir = dir.normalized();
			f[0] = dir.x;
			f[1] = dir.y;
			if ((f[2] < 0.f) == (mf[2] < 0.f)) f[2] += (mf[2] - f[2]) * v.turn; // (m/s of a simulated river and a factor of the material's speed don't mix)
		}
		q.y = v.y;
		c.r *= v.fade;
		pos2.set(i, q);
		nrm2.set(i, nn.length_squared() > 1e-8f ? nn.normalized() : Vector3(0, 1, 0));
		uvb.set(i, t0);
		uv2b.set(i, t1);
		col2.set(i, c);
		const Vector3 tn = Vector3(t[0], t[1], t[2]).normalized();
		for (int j = 0; j < 4; j++) {
			tan2.set(i * 4 + j, j < 3 ? tn[j] : t[3]);
			c02.set(i * 4 + j, f[j]);
			c12.set(i * 4 + j, g[j]);
		}
	}
	PackedInt32Array ix;
	ix.resize((int64_t)J.index.size());
	for (size_t i = 0; i < J.index.size(); i++) ix.set((int64_t)i, J.index[i]);
	Array b;
	b.resize(Mesh::ARRAY_MAX);
	b[Mesh::ARRAY_VERTEX] = pos2;
	b[Mesh::ARRAY_NORMAL] = nrm2;
	b[Mesh::ARRAY_TANGENT] = tan2;
	b[Mesh::ARRAY_COLOR] = col2;
	b[Mesh::ARRAY_TEX_UV] = uvb;
	b[Mesh::ARRAY_TEX_UV2] = uv2b;
	b[Mesh::ARRAY_CUSTOM0] = c02;
	b[Mesh::ARRAY_CUSTOM1] = c12;
	b[Mesh::ARRAY_INDEX] = ix;
	join_shown.instantiate();
	join_shown->add_surface_from_arrays(Mesh::PRIMITIVE_TRIANGLES, b, TypedArray<Array>(), Dictionary(),
			(int64_t)Mesh::ARRAY_CUSTOM_RGBA_FLOAT << Mesh::ARRAY_FORMAT_CUSTOM0_SHIFT | (int64_t)Mesh::ARRAY_CUSTOM_RGBA_FLOAT << Mesh::ARRAY_FORMAT_CUSTOM1_SHIFT);
	if (join_shown->get_surface_count() == 0) {
		join_shown.unref();
		return p_mesh;
	}
	join_shown->surface_set_material(0, mat);
	return join_shown;
}

void TerrainPath::push_water_params() {
	if (water_preset >= 1 && water_preset <= 5) { // a preset is its values: ones saved with the scene don't override it
		water_absorption = WATER_PRESETS[water_preset].absorption;
		water_scatter_color = WATER_PRESETS[water_preset].scatter;
		water_turbidity = WATER_PRESETS[water_preset].turbidity;
	}
	push_fall_params();
	if (!mesh_instance.is_valid() || mesh_type != 2) return;
	// only for a material that uses this addon's water shader (its instance uniforms); other materials are left alone
	const Ref<ArrayMesh> shown = live_mesh.is_valid() ? live_mesh : surface_mesh;
	Ref<Material> mat = shown.is_valid() && shown->get_surface_count() > 0 ? shown->surface_get_material(0) : Ref<Material>();
	Ref<ShaderMaterial> sm = mat;
	if (sm.is_null() || sm->get_shader().is_null() || !sm->get_shader()->get_code().contains("flow_speed_mult")) return;
	RenderingServer *rs = RenderingServer::get_singleton();
	auto set = [&](const char *p_name, const Variant &p_value) { rs->instance_geometry_set_shader_parameter(mesh_instance, p_name, p_value); };
	set("flow_speed_mult", water_flow_speed);
	set("flow_turn", water_flow_turn);
	set("wave_strength_mult", water_wave_strength);
	set("wave_size_mult", water_wave_size);
	set("foam_mult", water_foam);
	set("rapids_mult", water_rapids);
	if (sm->get_shader()->get_code().contains("foam_lifetime")) set("foam_lifetime", water_foam_lifetime); // F1
	if (sm->get_shader()->get_code().contains("fall_speed_mult")) set("fall_speed_mult", water_fall_speed); // F7
	// W1: the index of refraction itself; a material made from an older copy of the shader has the multiplier instead
	if (sm->get_shader()->get_code().contains("river_ior")) set("river_ior", water_refraction);
	else set("refraction_mult", 1.f);
	set("reflectivity_mult", water_reflectivity);
	set("caustics_mult", water_caustics);
	set("shore_mult", water_shore_softness);
	set("debug_view", (float)water_debug_view);
	if (water_preset == 0) { // the material's colour
		set("river_absorption", Vector3(-1.f, -1.f, -1.f));
		set("river_scatter", Vector3(-1.f, -1.f, -1.f));
		set("river_turbidity", -1.f);
	} else {
		const Color lin = water_scatter_color.srgb_to_linear(); // the shader's instance value is linear
		set("river_absorption", Vector3(std::max(0.f, water_absorption.x), std::max(0.f, water_absorption.y), std::max(0.f, water_absorption.z)));
		set("river_scatter", Vector3(lin.r, lin.g, lin.b));
		set("river_turbidity", std::max(0.f, water_turbidity));
	}
}

// The sheet's clear water refracts and absorbs like the river's (river_fall.gdshader's instance uniforms), so the two
// blend at the lip: the preset's colour, or the river material's own, and the river's index of refraction.
void TerrainPath::push_fall_params() {
	if (!curtain || !curtain->get_instance().is_valid()) return;
	const Ref<ShaderMaterial> fm = curtain->get_material();
	if (fm.is_null() || fm->get_shader().is_null() || !fm->get_shader()->get_code().contains("fall_absorption")) return;
	Vector3 absorption = WATER_PRESETS[0].absorption;
	Color scatter = WATER_PRESETS[0].scatter;
	if (water_preset >= 1) absorption = water_absorption, scatter = water_scatter_color;
	else { // the river material's own
		const Ref<ShaderMaterial> wm = surface_mesh.is_valid() && surface_mesh->get_surface_count() > 0 ? surface_mesh->surface_get_material(0) : Ref<Material>();
		if (wm.is_valid()) {
			const Variant a = wm->get_shader_parameter("absorption"), c = wm->get_shader_parameter("scatter_color");
			if (a.get_type() == Variant::VECTOR3) absorption = a;
			if (c.get_type() == Variant::COLOR) scatter = c;
		}
	}
	const Color lin = scatter.srgb_to_linear();
	RenderingServer *rs = RenderingServer::get_singleton();
	const RID inst = curtain->get_instance();
	rs->instance_geometry_set_shader_parameter(inst, "fall_absorption", Vector3(std::max(0.f, absorption.x), std::max(0.f, absorption.y), std::max(0.f, absorption.z)));
	rs->instance_geometry_set_shader_parameter(inst, "fall_scatter", Vector3(lin.r, lin.g, lin.b));
	rs->instance_geometry_set_shader_parameter(inst, "fall_ior", water_refraction);
}

void TerrainPath::set_water_preset(int v) {
	v = std::min(6, std::max(0, v));
	water_preset = v;
	if (v >= 1 && v <= 5) { // fill the custom values from the preset, so switching to Custom starts from it
		water_absorption = WATER_PRESETS[v].absorption;
		water_scatter_color = WATER_PRESETS[v].scatter;
		water_turbidity = WATER_PRESETS[v].turbidity;
	}
	notify_property_list_changed();
	push_water_params();
}

void TerrainPath::set_water_flow_direction(int v) {
	water_flow_direction = std::min(1, std::max(0, v));
	on_mesh_setting_changed(); // the direction is in the mesh
}

void TerrainPath::set_water_level(float v) {
	if (v == water_level) return;
	water_level = v;
	on_mesh_setting_changed();
	if (uses_wetness() && !uses_simulated_levels()) notify_changed(); // the wet bank line follows the water
}

RiverSound *TerrainPath::ensure_sound() {
	if (!sound) sound.reset(new RiverSound(this));
	return sound.get();
}

void TerrainPath::sound_changed() {
	if (sound) sound->streams_changed();
	for (int i = 0; i < get_child_count(); i++) // their "no sound" warning
		if (RiverSoundMarker *m = Object::cast_to<RiverSoundMarker>(get_child(i))) m->update_configuration_warnings();
}

void TerrainPath::sound_reach(int p_kind, float p_scale, float &r_size, float &r_range) const {
	sc::river_sound_reach(p_kind, p_scale, r_size, r_range);
	const float size = p_kind == sc::KIND_CALM ? sound_calm_size : p_kind == sc::KIND_RAPIDS ? sound_rapids_size : sound_fall_size;
	const float range = p_kind == sc::KIND_CALM ? sound_calm_range : p_kind == sc::KIND_RAPIDS ? sound_rapids_range : sound_fall_range;
	if (size > 0.f) r_size = size;
	if (range > 0.f) r_range = range;
}

float TerrainPath::sound_kind_volume_db(int p_kind) const {
	return p_kind == sc::KIND_CALM ? sound_calm_volume_db : p_kind == sc::KIND_RAPIDS ? sound_rapids_volume_db : sound_fall_volume_db;
}

void TerrainPath::update_sound_gizmos() {
	for (int i = 0; i < get_child_count(); i++)
		if (RiverSoundMarker *m = Object::cast_to<RiverSoundMarker>(get_child(i))) m->update_gizmos();
}

int TerrainPath::get_point_sound_mode(int p_index) const {
	const float v = p_index >= 0 && p_index < point_sound_modes.size() ? (float)point_sound_modes[p_index] : -1.f;
	return v < 0.f ? (int)sc::SOUND_AUTO : std::min((int)sc::SOUND_SILENT, (int)std::lround(v));
}

void TerrainPath::set_point_sound_mode(int p_index, int p_mode) {
	if (p_index < 0) return;
	if (point_sound_modes.size() <= p_index) {
		const int old = point_sound_modes.size();
		point_sound_modes.resize(p_index + 1);
		for (int i = old; i <= p_index; i++) point_sound_modes.set(i, -1.f);
	}
	point_sound_modes.set(p_index, (float)std::min((int)sc::SOUND_SILENT, std::max(0, p_mode)));
	sound_version++;
}

// Per centre line sample (p_count, about 1 m apart): the mode of the curve point it belongs to (half way to each
// neighbour), and the fall height a Fall stretch gets at least (that point's Fall height when set).
void TerrainPath::sound_modes_along(int p_count, std::vector<int> &r_modes, std::vector<float> &r_fall_heights) const {
	r_modes.assign(std::max(0, p_count), (int)sc::SOUND_AUTO);
	r_fall_heights.assign(std::max(0, p_count), 0.f);
	const Ref<Curve3D> c = get_curve();
	if (c.is_null() || p_count < 2) return;
	for (int i = 0; i < c->get_point_count(); i++) {
		const int m = get_point_sound_mode(i);
		if (m == sc::SOUND_AUTO) continue;
		int a, b;
		point_span(c, i, p_count, a, b);
		const float h = i < point_fall_heights.size() ? (float)point_fall_heights[i] : 0.f;
		for (int k = a; k <= b; k++) {
			r_modes[k] = m;
			r_fall_heights[k] = std::max(r_fall_heights[k], h);
		}
	}
}

RiverSoundMarker *TerrainPath::add_sound_marker(const Vector3 &p_world) {
	if (!is_inside_tree() || mesh_type != 2) return nullptr;
	float level = NAN;
	const int kind = ensure_sound()->kind_at(p_world, level);
	RiverSoundMarker *m = memnew(RiverSoundMarker);
	static const char *names[] = { "CalmSound", "RapidsSound", "FallSound" };
	m->set_name(names[kind]);
	m->set_kind(kind);
	const Vector3 at(p_world.x, std::isfinite(level) ? level + 0.3f : p_world.y, p_world.z);
	m->set_transform(Transform3D(Basis(), get_global_transform().affine_inverse().xform(at)));
	Node *owner = get_owner() ? get_owner() : get_tree()->get_edited_scene_root();
	ScatterEditorPlugin *pl = ScatterEditorPlugin::get_singleton();
	EditorUndoRedoManager *ur = pl ? pl->get_undo_redo_manager() : nullptr;
	if (!ur) {
		add_child(m, true);
		m->set_owner(owner);
		return m;
	}
	ur->create_action("Add river sound marker", UndoRedo::MERGE_DISABLE, this);
	ur->add_do_method(this, "add_child", m, true);
	ur->add_do_method(m, "set_owner", owner);
	ur->add_do_reference(m);
	EditorInterface *ei = EditorInterface::get_singleton();
	if (EditorSelection *sel = ei ? ei->get_selection() : nullptr) { // selected: drag it with the move gizmo
		ur->add_do_method(sel, "clear");
		ur->add_do_method(sel, "add_node", m);
		ur->add_do_method(ei, "edit_node", m);
		ur->add_undo_method(sel, "clear");
		ur->add_undo_method(sel, "add_node", this);
		ur->add_undo_method(ei, "edit_node", this);
	}
	ur->add_undo_method(this, "remove_child", m);
	ur->commit_action();
	return m;
}

Dictionary TerrainPath::get_water_at(const Vector3 &p_position) {
	Dictionary d;
	float level = 0.f, depth = 0.f;
	Vector3 current;
	const bool in = mesh_type == 2 && is_inside_tree() && ensure_sound()->water_at(p_position, level, depth, current);
	d["in_water"] = in;
	d["level"] = in ? level : 0.f;
	d["depth"] = in ? depth : 0.f;
	d["current"] = in ? current : Vector3();
	return d;
}

void TerrainPath::on_mesh_setting_changed() {
	if (is_inside_tree() && Engine::get_singleton()->is_editor_hint()) rebuild_surface_mesh(); // the terrain is unchanged: no re-scatter
	else show_mesh();
}

void TerrainPath::set_mesh_type(int v) {
	v = std::min(2, std::max(0, v));
	if (v == mesh_type) return;
	const float flat = road_flat_reach();
	mesh_type = v;
	if ((bank_wetness > 0.f && path_mode != 1) || road_flat_reach() != flat) notify_changed(); // wet banks, the flat ground under a road mesh's edges
	// starting points, like path_mode (a saved mesh_cast_shadows loads after this and wins)
	if (v == 2) mesh_cast_shadows = false; // water usually casts no shadow
	if (v == 1) mesh_cast_shadows = true;
	if (is_node_ready()) fill_default_materials(); // (while loading: at ready, after the saved slots are set)
	notify_property_list_changed();
	if (closed_loop && is_node_ready() && get_curve().is_valid()) set_curve_data(get_curve_data()); // water opens the loop
	on_mesh_setting_changed();
	if (TerrainScatter *ts = is_inside_tree() && is_node_ready() ? get_scatter() : nullptr) ts->queue_crossed_meshes(this, get_bounds(), true);
}

// In the editor, a river's empty material slots (the water surface, its waterfalls and the foam where they land) get
// their own copies of the addon's materials, so they can be edited right there, for this river only: no dragging the
// addon's file in (editing that changed every river, and an update of the addon overwrote it). A copy looks exactly
// like the empty slot did (same shader, same values); it is saved with the scene. Roads keep their plain default.
void TerrainPath::fill_default_materials() {
	if (mesh_type != 2 || !Engine::get_singleton()->is_editor_hint()) return;
	auto copy_of = [](const char *p_path) -> Ref<Material> {
		ResourceLoader *rl = ResourceLoader::get_singleton();
		if (!rl->exists(p_path)) return Ref<Material>();
		const Ref<Material> m = rl->load(p_path);
		return m.is_valid() ? Ref<Material>(m->duplicate()) : Ref<Material>(); // (the shader stays shared: its updates apply)
	};
	if (mesh_material.is_null()) {
		mesh_material = copy_of("res://addons/terrain3d_scatter/materials/river_water.tres");
		// (onto the mesh as it is: no rebuild for a material that looks the same)
		if (mesh_material.is_valid() && surface_mesh.is_valid() && surface_mesh->get_surface_count() > 0) surface_mesh->surface_set_material(0, mesh_material);
	}
	if (water_fall_material.is_null()) water_fall_material = copy_of("res://addons/terrain3d_scatter/materials/river_fall.tres");
	if (water_fall_foam_material.is_null()) water_fall_foam_material = copy_of("res://addons/terrain3d_scatter/materials/river_fall_foam.tres");
}

void TerrainPath::set_mesh_material(const Ref<Material> &v) {
	mesh_material = v;
	if (surface_mesh.is_valid() && surface_mesh->get_surface_count() > 0) {
		surface_mesh->surface_set_material(0, surface_material());
		show_mesh();
	} else {
		on_mesh_setting_changed();
	}
}

void TerrainPath::set_live_in_editor(bool v) {
	live_in_editor = v;
	river_live::changed(this);
}

void TerrainPath::set_live_strength(float v) {
	live_strength = std::max(0.f, v);
	river_live::changed(this);
}

void TerrainPath::set_surface_mesh(const Ref<ArrayMesh> &v) {
	surface_mesh = v;
	if (is_node_ready()) restore_mesh_material();
	show_mesh();
}

// ------------------------------------------------------------------ 0.9.0: the surface mesh in a file
String TerrainPath::get_mesh_file_path() const {
	TerrainScatter *ts = is_inside_tree() ? get_scatter() : nullptr;
	return ts ? ts->get_path_mesh_path(get_area_uid()) : String();
}

void TerrainPath::restore_mesh_material() {
	if (surface_mesh.is_null() || surface_mesh->get_surface_count() == 0 || surface_mesh->surface_get_material(0).is_valid()) return;
	surface_mesh->surface_set_material(0, surface_material());
}

void TerrainPath::ensure_area_uid() {
	if (!get_area_uid().is_empty()) return;
	const uint64_t a = Time::get_singleton()->get_ticks_usec() ^ ((uint64_t)UtilityFunctions::randi() << 20) ^ (uint64_t)get_instance_id();
	set_area_uid(String::num_uint64(sc::splitmix64(a), 16).lpad(16, "0"));
}

// Before the scene is saved: the mesh goes to its file and takes that file's path, so the scene stores a reference to
// it instead of the mesh. Without a data folder, or read only (saved by a newer plugin), it stays as it is.
void TerrainPath::write_mesh_file() {
	TerrainScatter *ts = is_inside_tree() ? get_scatter() : nullptr;
	if (!ts || ts->is_read_only() || ts->get_data_dir().is_empty()) return;
	const String own = get_mesh_file_path(); // (with this id; a copy's id was cleared: check_uid_clash)
	if (surface_mesh.is_null()) { // no mesh any more: its file goes too
		if (!own.is_empty() && FileAccess::file_exists(own)) DirAccess::remove_absolute(own);
		mesh_written.unref();
		return;
	}
	ensure_area_uid();
	const String path = get_mesh_file_path();
	const String had = surface_mesh->get_path();
	if (had == path && mesh_written == surface_mesh && FileAccess::file_exists(path)) return; // unchanged
	if (!had.is_empty() && had != path) {
		// another path's file (a duplicated node shares the original's mesh) or this one's in an old folder: write a copy
		// of our own, so the other keeps its file and its mesh
		surface_mesh = surface_mesh->duplicate();
		show_mesh();
	}
	DirAccess::make_dir_recursive_absolute(path.get_base_dir());
	const Ref<Material> mat = surface_mesh->get_surface_count() > 0 ? surface_mesh->surface_get_material(0) : Ref<Material>();
	if (mat.is_valid()) surface_mesh->surface_set_material(0, Ref<Material>()); // the file without it
	const Error e = ResourceSaver::get_singleton()->save(surface_mesh, path, ResourceSaver::FLAG_COMPRESS);
	if (mat.is_valid()) surface_mesh->surface_set_material(0, mat);
	if (e != OK) {
		UtilityFunctions::push_warning(String("TerrainPath '") + String(get_name()) + "': could not write '" + path + "'; the mesh is saved in the scene.");
		return;
	}
	surface_mesh->take_over_path(path); // the scene now refers to the file
	mesh_written = surface_mesh;
	// this path's file in the folder it used before (data_directory changed): nobody else uses it
	if (!had.is_empty() && had != path && had.get_file() == path.get_file() && FileAccess::file_exists(had)) DirAccess::remove_absolute(had);
}

// The material for the surface mesh: yours, or the default (the addon's river shader for water, plain grey for roads).
Ref<Material> TerrainPath::surface_material() {
	if (mesh_material.is_valid()) return mesh_material;
	if (mesh_type <= 0 || mesh_type > 2) return Ref<Material>();
	const bool water = mesh_type == 2;
	if (default_material[mesh_type].is_null()) {
		static const char *WATER_PATH = "res://addons/terrain3d_scatter/materials/river_water.tres";
		if (water && ResourceLoader::get_singleton()->exists(WATER_PATH)) {
			// the river shader that ships with the addon (absorption, refraction, flowing waves, foam, caustics)
			Ref<Material> wm = ResourceLoader::get_singleton()->load(WATER_PATH);
			if (wm.is_valid()) default_material[mesh_type] = wm;
		}
	}
	if (default_material[mesh_type].is_null()) { // plain fallbacks (road; water when the addon's material is missing)
		Ref<StandardMaterial3D> dm;
		dm.instantiate();
		if (water) {
			dm->set_albedo(Color(0.16f, 0.36f, 0.45f, 0.72f));
			dm->set_transparency(BaseMaterial3D::TRANSPARENCY_ALPHA);
			dm->set_roughness(0.05f);
			dm->set_metallic(0.1f);
			dm->set_specular(0.6f);
			dm->set_cull_mode(BaseMaterial3D::CULL_DISABLED);
		} else {
			dm->set_albedo(Color(0.42f, 0.4f, 0.37f));
			dm->set_roughness(0.95f);
		}
		default_material[mesh_type] = dm;
	}
	return default_material[mesh_type];
}

uint64_t TerrainPath::mesh_inputs() const {
	sc::Hasher h;
	TerrainScatter *ts = is_inside_tree() ? get_scatter() : nullptr;
	// its own settings; not what is made from them, and what only the scatter, the sounds or the walls read
	h.word(settings_fingerprint(this, 0, [](const String &n) {
		static const std::set<String> skip = { "script", "surface_mesh", "path_mesh_data", "path_meshes", "zones", "profile", "strokes", "baked_bounds" };
		return skip.count(n) || n.ends_with("material") || n.begins_with("sound_") || n.begins_with("metadata/");
	}));
	h.word((uint64_t)Variant(get_global_transform()).hash());
	h.word(is_visible_in_tree());
	h.word(sim_job != nullptr);
	Object *t = ts ? ts->get_terrain_object() : nullptr;
	if (!t) return h.h | 1u;
	const String disp = mesh_type == 2 ? GroundDisplacement::signature(t, water_displacement) : String();
	if (!disp.is_empty()) {
		h.word((uint64_t)disp.hash());
		h.word(GroundDisplacement::textures_epoch());
	}
	// the ground along it, as far as the mesh, the bank report and the waterfalls look
	const PackedVector3Array cl = get_centerline(4.f);
	float reach = 0.f;
	for (float w : widths_along(std::max((int64_t)2, cl.size()))) reach = std::max(reach, 0.5f * w);
	reach += widest_shoulder() + std::max(0.f, get_slope_reach()) + mesh_extra_width + road_flat_reach() + 10.f;
	h.word(ts->ground_print(cl, reach));
	for (TerrainArea *l : lakes_near()) {
		h.word(l->get_instance_id());
		h.f(l->get_lake_water_level());
		if (const auto s = l->get_lake_shape()) {
			h.vec(s->px);
			h.vec(s->pz);
			h.f(s->margin);
		}
	}
	if (TerrainPath *main = get_parent_river()) { // (built before its branches)
		h.word(main->mesh_built_from);
		h.word(main->water_drawn.is_valid() ? (uint64_t)main->water_drawn->get_instance_id() : 0);
	}
	return h.h | 1u;
}

void TerrainPath::update_surface_mesh() {
	if (!is_inside_tree() || (mesh_type == 0 && surface_mesh.is_null())) return;
	if (!sim_stale && mesh_built_from != 0 && mesh_built == surface_mesh.is_valid() && mesh_built_from == mesh_inputs()) return;
	rebuild_surface_mesh();
}

void TerrainPath::rebuild_surface_mesh() {
	if (!is_inside_tree()) return;
	build_surface_mesh();
	mesh_built_from = preview_build ? 0 : mesh_inputs();
	mesh_built = surface_mesh.is_valid();
}

void TerrainPath::build_surface_mesh() {
	ensure_mesh_node();
	if (sim_active && mesh_type == 2 && get_enabled() && surface_mesh.is_valid()) {
		// P4: the simulated water stays; if what it was made for changed, it is flagged (and re-run if asked)
		const bool was = sim_stale;
		sim_stale = compute_sim_signature() != sim_signature;
		if (sim_stale != was) refresh_warnings();
		if (sim_stale && sim_resimulate_on_change && !sim_job && Engine::get_singleton()->is_editor_hint()) call_deferred("start_simulation");
		show_mesh();
		compute_bank_report();
		return;
	}
	if (sim_active && sim_in_master && mesh_type == 2 && get_enabled()) { // a branch shown by its main river's mesh
		const bool was = sim_stale;
		sim_stale = compute_sim_signature() != sim_signature;
		if (sim_stale != was) refresh_warnings();
		show_mesh();
		compute_bank_report();
		return;
	}
	if (sim_active && (mesh_type != 2 || surface_mesh.is_null())) { // the simulated mesh is gone: back to fixed level
		sim_active = false;
		sim_in_master = false;
		sim_stale = false;
		refresh_warnings();
	}
	if (mesh_type == 0 || !get_enabled()) {
		surface_mesh.unref();
		bank.clear();
		show_mesh();
		return;
	}
	TerrainScatter *ts = get_scatter();
	PackedVector3Array cl = get_centerline(std::max(0.25f, mesh_spacing)); // water: falls add rows (further down)
	int n = cl.size();
	if (n < 2) {
		surface_mesh.unref();
		show_mesh();
		return;
	}
	const std::vector<float> ws = widths_along(n);
	const int segs = std::max(1, std::min(64, mesh_cross_segments));
	const bool water = mesh_type == 2;
	std::unordered_map<uint64_t, float> ground; // the terrain's vertices read so far
	Object *terrain_object = ts ? ts->get_terrain_object() : nullptr;
	const float ground_step = terrain_object ? std::max(0.01f, (float)(double)terrain_object->call("get_vertex_spacing")) : 1.f;
	auto H = [&](float x, float z, float fb) {
		if (!ts) return fb;
		// The ground as it is drawn, blended between its vertices. Terrain3D's get_height gives the height of the vertex at
		// one corner of the square: a slope read that way is a staircase, up to half a metre off to one side; water followed
		// its steps, and roads sank into the ground. (Each vertex is asked for once.)
		const float gx = std::floor(x / ground_step), gz = std::floor(z / ground_step), fx = x / ground_step - gx, fz = z / ground_step - gz;
		float c[4];
		for (int k = 0; k < 4; k++) {
			const int vx = (int)gx + (k & 1), vz = (int)gz + (k >> 1);
			const auto it = ground.try_emplace(((uint64_t)(uint32_t)vx << 32) | (uint32_t)vz, 0.f);
			if (it.second) it.first->second = ts->get_terrain_height(Vector3((float)vx * ground_step, 0.f, (float)vz * ground_step));
			c[k] = it.first->second;
		}
		float h = (c[0] + (c[1] - c[0]) * fx) + ((c[2] + (c[3] - c[2]) * fx) - (c[0] + (c[1] - c[0]) * fx)) * fz;
		if (!std::isfinite(h)) h = ts->get_terrain_height(Vector3(x, 0.f, z)); // at a hole or the terrain's edge
		return std::isfinite(h) ? h : fb;
	};
	std::unique_ptr<GroundDisplacement> disp;
	if (water && !preview_build) disp = make_displacement();
	auto HD = [&](float x, float z, float fb) { return H(x, z, fb) + (disp ? disp->at(x, z) : 0.f); }; // the ground as drawn
	// frame per row: unit normal to the left, distance along. The rows' direction is averaged over about half a channel
	// width: at a sharp corner of the line (a fall's lip and foot are corners) rows square to the line would swing
	// abruptly and cross each other on the inside, folding the surface into steps.
	std::vector<Vector2> nrm(n, Vector2(1.f, 0.f)), dirs(n, Vector2(0.f, 1.f));
	std::vector<float> along(n, 0.f);
	const bool loop = is_loop() && !water && n > 3; // the last row is the first
	if (loop) cl.set(n - 1, cl[0]);
	for (int i = 0; i < n; i++) {
		const Vector3 a = cl[loop && i == 0 ? n - 2 : std::max(0, i - 1)], b = cl[loop && i == n - 1 ? 1 : std::min(n - 1, i + 1)];
		Vector2 dir(b.x - a.x, b.z - a.z);
		if (dir.length() > 1e-6f) dirs[i] = dir.normalized();
		else if (i > 0) dirs[i] = dirs[i - 1];
		if (i > 0) along[i] = along[i - 1] + Vector2(cl[i].x - cl[i - 1].x, cl[i].z - cl[i - 1].z).length();
	}
	{
		float wmax = 0.f;
		for (float w : ws) wmax = std::max(wmax, w);
		const float spacing = n > 1 ? std::max(0.05f, along[n - 1] / (float)(n - 1)) : 1.f;
		const int k = std::max(1, (int)std::lround(0.5f * wmax / spacing));
		for (int i = 0; i < n; i++) {
			Vector2 sum;
			if (loop)
				for (int j = i - k; j <= i + k; j++) sum += dirs[((j % (n - 1)) + n - 1) % (n - 1)];
			else
				for (int j = std::max(0, i - k); j <= std::min(n - 1, i + k); j++) sum += dirs[j];
			const Vector2 d = sum.length() > 1e-6f ? sum.normalized() : dirs[i];
			nrm[i] = Vector2(-d.y, d.x);
		}
	}
	// extent to each side (left, right) and, for water, the level
	std::vector<float> el(n), er(n), lvl(n, 0.f);
	const std::vector<float> dd_mesh = bed_offsets_along(n); // P8 + plunge pools
	std::vector<float> bed(n, 0.f);
	if (water) {
		for (int i = 0; i < n; i++) {
			const float fb = cl[i].y - get_surface_offset();
			if (preview_build) { // P6: dragging: the channel isn't carved here yet; the bed it will get
				const float base = ts ? ts->get_base_height(Vector3(cl[i].x, 0.f, cl[i].z)) : NAN;
				bed[i] = (std::isfinite(base) ? base : fb) - depth;
				lvl[i] = bed[i] + water_level;
			} else {
				bed[i] = H(cl[i].x, cl[i].z, fb);
				lvl[i] = bed[i] + dd_mesh[i] + water_level; // the carved bed at the centre (a pool's extra depth added back: same level), plus the water depth
			}
		}
	}
	if (disp) { // a bed whose texture is raised or sunk as a whole takes the water with it; its bumps don't move the surface
		std::vector<float> dm(n);
		for (int i = 0; i < n; i++) dm[i] = disp->at(cl[i].x, cl[i].z);
		sc::smooth_heights(dm, std::max(1, (int)std::lround(4.f / std::max(0.05f, mesh_spacing))));
		for (int i = 0; i < n; i++) lvl[i] += dm[i];
	}
	std::vector<char> in_lake(n, 0); // rows at the level of the water they meet, whatever their banks
	const float film = std::min(0.25f, std::max(0.05f, 0.3f * water_level)); // the least depth over a rise of the bed
	if (water) { // lakes: never under their level in them, backed up before them, easing out of them
		std::vector<int> order(n);
		for (int i = 0; i < n; i++) order[i] = water_flow_direction == 1 ? n - 1 - i : i; // downstream
		for (TerrainArea *lake : lakes_near()) {
			const std::shared_ptr<const sc::LakeShape> shape = lake->get_lake_shape();
			if (!shape) continue;
			std::vector<float> l(n), sd(n), al(n), b(n), w(n);
			for (int k = 0; k < n; k++) {
				const int i = order[k];
				l[k] = lvl[i];
				sd[k] = shape->at(cl[i].x, cl[i].z);
				al[k] = water_flow_direction == 1 ? along[n - 1] - along[i] : along[i];
				b[k] = bed[i];
				w[k] = ws[i];
				if (sd[k] > -2.f) in_lake[i] = 1;
			}
			sc::lake_river_levels(l, sd, al, b, w, lake->get_lake_water_level());
			for (int k = 0; k < n; k++) lvl[order[k]] = l[k];
		}
	}
	if (water && is_branch()) {
		// A branch joins its main river without a simulation: the main river's level backs up into it, flat, as far as its
		// bed lies under that level; a branch that arrives higher draws down to it. Inside the main river's water it runs
		// a few cm under the main surface (the main water, drawn over it and opaque where deep, hides it), so there is no
		// edge, gap or step where they meet. As it is drawn it then comes up to the main surface and fades out over it
		// (mesh_over_main).
		PackedVector3Array pcl;
		std::vector<float> phw;
		parent_channel(pcl, phw);
		TerrainPath *par = get_parent_river();
		built_beside = par && par->water_drawn.is_valid() ? (uint64_t)par->water_drawn->get_instance_id() : 0;
		if (par && pcl.size() >= 2) {
			// the main water as it is (it ponds behind the rises of its bed: often higher than its bed says)
			const std::shared_ptr<const WaterGeometry> mw = par->get_water_geometry();
			std::unique_ptr<sc::WaterSurface> surface;
			std::vector<sc::WaterSurface::Sample> on_main(n);
			if (mw) {
				const Vector3 mouth = cl[n - 1];
				surface = std::make_unique<sc::WaterSurface>(mw->pos, mw->index, mouth.x - 60.f, mouth.z - 60.f, mouth.x + 60.f, mouth.z + 60.f);
				for (int i = n - 1; i >= 0 && !surface->empty(); i--) {
					on_main[i] = surface->at(cl[i].x, cl[i].z, 2.f);
					if (!on_main[i].ok || on_main[i].d <= 0.f) break; // up to where it leaves the main water
				}
			}
			const std::vector<float> pdd = par->bed_offsets_along(pcl.size());
			auto nearest = [&](float x, float z, float &r_d) {
				int k = 0;
				r_d = 1e30f;
				for (int j = 0; j < pcl.size(); j++) {
					const float d = Vector2(pcl[j].x - x, pcl[j].z - z).length();
					if (d < r_d) {
						r_d = d;
						k = j;
					}
				}
				return k;
			};
			float dj;
			const int kj = nearest(cl[n - 1].x, cl[n - 1].z, dj); // the junction: the main centre nearest the mouth
			float main_lvl;
			if (par->uses_simulated_levels()) {
				const PackedFloat32Array &sl = par->sim_levels;
				main_lvl = sl[std::min(sl.size() - 1, (int64_t)std::lround((float)kj / (float)std::max(1, (int)pcl.size() - 1) * (float)(sl.size() - 1)))];
			} else {
				const float pfb = pcl[kj].y - par->get_surface_offset();
				const float pb = preview_build ? (ts ? ts->get_base_height(Vector3(pcl[kj].x, 0.f, pcl[kj].z)) : NAN) - par->get_depth() : H(pcl[kj].x, pcl[kj].z, pfb);
				main_lvl = (std::isfinite(pb) ? pb : pfb) + (preview_build ? 0.f : pdd[kj]) + par->get_water_level();
			}
			const float reach = phw[kj] + std::max(0.f, par->widest_shoulder()) + 1.f; // as far as the main water can spread
			const float tuck = 0.015f; // under the main surface at its edge (no visible step), deeper toward its middle
			// the first row (from the mouth up) outside the main river's water
			int e = n - 1;
			while (e > 0) {
				float d;
				nearest(cl[e].x, cl[e].z, d);
				if (on_main[n - 1].ok ? on_main[e].d <= 0.f : d >= reach) break;
				e--;
			}
			if (on_main[e].ok) main_lvl = on_main[e].y;
			else if (e + 1 < n && on_main[e + 1].ok) main_lvl = on_main[e + 1].y;
			const float blend = std::max(6.f, 3.f * ws[e]);
			std::vector<char> held;
			sc::backwater_levels(lvl, bed, along, e, main_lvl - tuck, blend, film, held);
			for (int i = 0; i < n; i++) {
				if (held[i]) in_lake[i] = 1;
				if (i > e) { // inside the main water: just under it, a little deeper toward the middle
					in_lake[i] = 1;
					float d;
					nearest(cl[i].x, cl[i].z, d);
					lvl[i] = (on_main[i].ok ? on_main[i].y : main_lvl) - tuck - 0.045f * std::min(1.f, std::max(0.f, (reach - d) / 1.5f));
				}
			}
		}
	}
	// Fixed-level water along the centre, worked out on samples of its own (at most 0.5 m apart, whatever mesh_spacing
	// is: a step between two rows 9 m apart was a 9 m ramp, and a row on a rock face took a height halfway down). It
	// ponds behind every rise of its bed (a pool is flat up to its outlet), never runs uphill nor over the lower of its
	// banks, and leaves a fall as a jet, or slides down a face steeper than that, into the pool below, on rows of its
	// own (sc::fixed_water_rows). The rows' levels are read from it.
	const bool rev = water_flow_direction == 1; // drawn from the mouth up: downstream is toward the first point
	auto sd_of = [&](float s) { return rev ? along[n - 1] - s : s; }; // drawing distance <-> distance downstream
	auto u_of = [&](float s) { // drawing distance -> a fractional row index
		if (s <= along[0]) return 0.f;
		if (s >= along[n - 1]) return (float)(n - 1);
		const int k = (int)(std::upper_bound(along.begin(), along.begin() + n, s) - along.begin()) - 1;
		const float run = along[k + 1] - along[k];
		return (float)k + (run > 1e-6f ? (s - along[k]) / run : 0.f);
	};
	auto point = [&](float u) {
		const int k = std::min(n - 2, std::max(0, (int)u));
		return cl[k].lerp(cl[k + 1], u - (float)k);
	};
	std::vector<sc::FixedWaterRow> wrows;
	std::vector<char> in_fall(n, 0);
	float fds = 1.f;
	if (water && !preview_build && along[n - 1] > 1e-3f) {
		std::vector<float> cap(n); // the level at which a row spills: the lower of the highest ground on each side
		for (int i = 0; i < n; i++) {
			const float reach = 0.5f * ws[i] + widest_shoulder() + 1.f;
			float top[2] = { -1e30f, -1e30f };
			for (int side = 0; side < 2; side++) {
				const float sg = side == 0 ? 1.f : -1.f;
				for (float d = 0.25f; d <= reach; d += 0.25f) top[side] = std::max(top[side], HD(cl[i].x + sg * nrm[i].x * d, cl[i].z + sg * nrm[i].y * d, -1e30f));
			}
			cap[i] = in_lake[i] ? 1e30f : std::min(top[0], top[1]) - 0.05f; // (in a lake its banks are the lake's)
		}
		const float total = along[n - 1];
		const int fn = std::max(2, (int)std::ceil(total / std::min(0.5f, total / (float)(n - 1))) + 1);
		fds = total / (float)(fn - 1);
		auto bed_at = [&](float sd) {
			const Vector3 c = point(u_of(sd_of(sd)));
			return H(c.x, c.z, c.y - get_surface_offset());
		};
		std::vector<float> own(fn), fcap(fn), fal(fn), fbed(fn);
		std::vector<char> fheld(fn, 0);
		for (int k = 0; k < fn; k++) {
			fal[k] = (float)k * fds;
			const float u = u_of(sd_of(fal[k]));
			const int i = std::min(n - 2, (int)u);
			const float f = u - (float)i;
			// over the bed, as much as the rows are (water depth, pools, displacement, a branch's join)
			fbed[k] = bed_at(fal[k]);
			fheld[k] = in_lake[i] && in_lake[i + 1];
			own[k] = fheld[k] ? lvl[i] + (lvl[i + 1] - lvl[i]) * f : fbed[k] + (lvl[i] - bed[i]) + ((lvl[i + 1] - bed[i + 1]) - (lvl[i] - bed[i])) * f;
			fcap[k] = cap[i] + (cap[i + 1] - cap[i]) * f;
		}
		sc::FixedWaterParams fp;
		fp.water_level = water_level;
		std::vector<float> flv = sc::pond_levels(own, fcap);
		sc::downhill_levels(flv, fbed, fheld, film);
		wrows = sc::fixed_water_rows(flv, fal, bed_at, fp);
		auto y_at = [&](float sd) { // the surface between its rows
			const float uf = sd / fds;
			const int m = (int)wrows.size();
			int j = (int)(std::upper_bound(wrows.begin(), wrows.end(), uf, [](float v, const sc::FixedWaterRow &r) { return v < r.u; }) - wrows.begin()) - 1;
			if (j < 0) return wrows[0].y;
			if (j >= m - 1) return wrows[m - 1].y;
			const float run = wrows[j + 1].u - wrows[j].u;
			return wrows[j].y + (wrows[j + 1].y - wrows[j].y) * (run > 1e-6f ? (uf - wrows[j].u) / run : 0.f);
		};
		for (int i = 0; i < n; i++) lvl[i] = y_at(sd_of(along[i]));
		for (size_t j = 0; j < wrows.size();) { // rows on a fall make way for the fall's own rows
			if (wrows[j].from < 0) {
				j++;
				continue;
			}
			size_t e = j;
			while (e + 1 < wrows.size() && wrows[e + 1].from == wrows[j].from) e++;
			const float a = wrows[j].u * fds - 0.05f, b = wrows[e].u * fds + 0.05f;
			for (int i = 0; i < n; i++) {
				const float sd = sd_of(along[i]);
				if (sd >= a && sd <= b) in_fall[i] = 1;
			}
			j = e + 1;
		}
	}
	for (int i = 0; i < n; i++) {
		const float hw = 0.5f * ws[i];
		if (!water || preview_build) { // P6 preview: the channel isn't carved here yet, a fixed width
			el[i] = er[i] = hw + mesh_extra_width;
			continue;
		}
		const float reach = hw + widest_shoulder() + 1.f;
		for (int side = 0; side < 2; side++) {
			const float sg = side == 0 ? 1.f : -1.f;
			float e = reach;
			for (float d = 0.25f; d <= reach; d += 0.25f) { // out from the centre until the bank rises above the water
				if (HD(cl[i].x + sg * nrm[i].x * d, cl[i].z + sg * nrm[i].y * d, -1e30f) >= lvl[i] && (!disp || d >= 0.6f * hw)) { // (a displaced stone in the middle isn't the bank)
					e = d;
					break;
				}
			}
			(side == 0 ? el : er)[i] = e + mesh_extra_width; // a little under the bank, so no gap shows
		}
	}
	if (water) { // calm the edges a little along the path
		auto smooth = [&](std::vector<float> &v) {
			std::vector<float> o(v.size());
			for (int i = 0; i < n; i++) {
				float s = 0.f;
				int c = 0;
				for (int k = std::max(0, i - 2); k <= std::min(n - 1, i + 2); k++, c++) s += v[k];
				o[i] = std::max(v[i], s / (float)c); // never narrower than measured: no gaps at the banks
			}
			v.swap(o);
		};
		smooth(el);
		smooth(er);
	}
	// on the inside of a bend, a row may not reach past where it would cross its neighbours (the bend's radius there)
	for (int i = loop ? 0 : 1; i + (loop ? 0 : 1) < n; i++) {
		const int p = i ? i - 1 : n - 2, q = i + 1 < n ? i + 1 : 1; // (across a loop's seam)
		const float turn = std::atan2(nrm[p].x * nrm[q].y - nrm[p].y * nrm[q].x, nrm[p].dot(nrm[q])); // > 0: turning left
		const float seg = 0.5f * (i == 0 ? along[1] + along[n - 1] - along[n - 2] : i == n - 1 ? along[1] + along[n - 1] - along[n - 2] : along[i + 1] - along[i - 1]);
		if (std::fabs(turn) < 1e-4f || seg <= 0.f) continue;
		const float radius = 2.f * seg / std::fabs(turn) * 0.9f;
		if (turn > 0.f) el[i] = std::min(el[i], radius);
		else er[i] = std::min(er[i], radius);
	}
	std::vector<float> speeds = flow_speeds_along(n);
	bool falls = false;
	for (const sc::FixedWaterRow &r : wrows) falls = falls || r.from >= 0;
	if (falls) {
		struct PlanRow {
			float s; // drawing distance
			int row; // a row of the path, or -1: a fall's
			float y;
		};
		std::vector<PlanRow> plan;
		for (int i = 0; i < n; i++)
			if (!in_fall[i]) plan.push_back({ along[i], i, lvl[i] });
		for (const sc::FixedWaterRow &r : wrows)
			if (r.from >= 0) plan.push_back({ sd_of(r.u * fds), -1, r.y });
		std::stable_sort(plan.begin(), plan.end(), [](const PlanRow &a, const PlanRow &b) { return a.s < b.s; });
		const int m = (int)plan.size();
		std::vector<int> before(m, -1), after(m, -1); // the nearest path rows on each side of a fall's row
		for (int q = 0, last = -1; q < m; q++) {
			if (plan[q].row >= 0) last = plan[q].row;
			before[q] = last;
		}
		for (int q = m - 1, next = -1; q >= 0; q--) {
			if (plan[q].row >= 0) next = plan[q].row;
			after[q] = next;
		}
		PackedVector3Array cl2;
		std::vector<Vector2> nrm2;
		std::vector<float> along2, el2, er2, lvl2, sp2;
		for (int q = 0; q < m; q++) {
			const PlanRow &r = plan[q];
			if (r.row >= 0) {
				const int i = r.row;
				cl2.push_back(cl[i]);
				nrm2.push_back(nrm[i]);
				along2.push_back(along[i]);
				el2.push_back(el[i]);
				er2.push_back(er[i]);
				lvl2.push_back(lvl[i]);
				sp2.push_back(speeds[i]);
				continue;
			}
			const float u = u_of(r.s);
			const int k = std::min(n - 2, std::max(0, (int)u));
			const float f = u - (float)k;
			const Vector3 c = point(u);
			Vector2 nr = nrm[k] + (nrm[k + 1] - nrm[k]) * f;
			nr = nr.length() > 1e-6f ? nr.normalized() : nrm[k];
			// across: eased from the water's width just above the fall to its width just below (measured against the
			// face, rows were pinched on it and flared in the pool, and the edge went saw-toothed down a cascade)
			const int a = before[q] >= 0 ? before[q] : after[q], b = after[q] >= 0 ? after[q] : before[q];
			const float span = along[b] - along[a];
			float t = std::fabs(span) > 1e-4f ? std::min(1.f, std::max(0.f, (r.s - along[a]) / span)) : 0.f;
			t = t * t * (3.f - 2.f * t);
			const float ext[2] = { el[a] + (el[b] - el[a]) * t, er[a] + (er[b] - er[a]) * t };
			cl2.push_back(c);
			nrm2.push_back(nr);
			along2.push_back(r.s);
			el2.push_back(ext[0]);
			er2.push_back(ext[1]);
			lvl2.push_back(r.y);
			sp2.push_back(speeds[k] + (speeds[k + 1] - speeds[k]) * f);
		}
		cl = cl2;
		n = cl.size();
		nrm.swap(nrm2);
		along.swap(along2);
		el.swap(el2);
		er.swap(er2);
		lvl.swap(lvl2);
		speeds.swap(sp2);
	}
	// P3: how steep the water is along the path (rapids, waterfalls): grade of the level, 1 at 45 degrees
	std::vector<float> steep(n, 0.f);
	if (water) {
		std::vector<float> g(n, 0.f);
		for (int i = 0; i < n; i++) {
			const int a = std::max(0, i - 1), b = std::min(n - 1, i + 1);
			const float run = along[b] - along[a];
			g[i] = run > 1e-4f ? std::fabs(lvl[b] - lvl[a]) / run : 0.f;
		}
		const float win = 2.f + 0.5f * std::max(0.25f, mesh_spacing); // about +-2 m (in metres: a fall's rows are closer)
		for (int i = 0; i < n; i++) {
			float s = 0.f;
			int c = 0;
			for (int k = i; k >= 0 && along[i] - along[k] <= win; k--, c++) s += g[k];
			for (int k = i + 1; k < n && along[k] - along[i] <= win; k++, c++) s += g[k];
			steep[i] = std::min(1.f, s / (float)c); // a 100 % grade (45 degrees) = 1
		}
	}
	const float flow_sign = water_flow_direction == 1 ? -1.f : 1.f; // UV2.y runs downstream (the drawing direction)
	Ref<SurfaceTool> st;
	st.instantiate();
	st->begin(Mesh::PRIMITIVE_TRIANGLES);
	if (water) st->set_custom_format(0, SurfaceTool::CUSTOM_RGBA_FLOAT); // flow x, flow y (UV2 space), speed, steepness
	float uvs = std::max(0.01f, uv_scale);
	if (loop) uvs = along[n - 1] / std::max(1.f, std::round(along[n - 1] / uvs)); // a whole number of repeats: the texture goes on at the seam
	// whitewater of fixed-level water: made on steep stretches, carried on with the flow and fading (about 8 m), so it
	// trails into the pool below a rapid instead of stopping where the slope does
	std::vector<float> white(n, 0.f);
	if (water) {
		st->set_custom_format(1, SurfaceTool::CUSTOM_RGBA_FLOAT); // x foam
		float f = 0.f;
		for (int k = 0; k < n; k++) {
			const int i = flow_sign < 0.f ? n - 1 - k : k;
			const int b = std::max(0, std::min(n - 1, flow_sign < 0.f ? i + 1 : i - 1));
			const float ds = std::fabs(along[i] - along[b]);
			const float s = std::min(1.f, std::max(0.f, (steep[i] - 0.05f) / 0.3f));
			const float make = s * s * (3.f - 2.f * s) / 5.f; // per metre
			f = (f + ds * make) / (1.f + ds * (make + 1.f / 8.f));
			white[i] = f;
		}
	}
	const int row = segs + 1;
	std::vector<float> road_y; // a road's vertices
	if (!water) {
		std::vector<Vector2> at((size_t)n * row);
		road_y.resize(at.size());
		for (int i = 0; i < n; i++)
			for (int j = 0; j <= segs; j++) {
				const float lat = el[i] + (-er[i] - el[i]) * (float)j / (float)segs;
				const Vector2 p(cl[i].x + nrm[i].x * lat, cl[i].z + nrm[i].y * lat);
				at[(size_t)i * row + j] = p;
				road_y[(size_t)i * row + j] = H(p.x, p.y, cl[i].y - get_surface_offset()) + mesh_offset;
			}
		// over a bump between its vertices the road is raised, so no ground shows through it
		std::vector<float> raise(at.size(), 0.f);
		const float least = 0.5f * std::max(0.f, mesh_offset);
		for (int i = 0; i + 1 < n && !preview_build; i++) // (while dragging, the ground isn't carved here yet)
			for (int j = 0; j < segs; j++) {
				const size_t v[4] = { (size_t)i * row + j, (size_t)i * row + j + 1, (size_t)(i + 1) * row + j, (size_t)(i + 1) * row + j + 1 };
				const float len = std::max(at[v[0]].distance_to(at[v[2]]), at[v[0]].distance_to(at[v[1]]));
				const int m = std::min(16, std::max(3, (int)std::ceil(3.f * len / ground_step)));
				float need = 0.f;
				for (int a = 0; a <= m; a++)
					for (int b = 0; b <= m; b++) {
						const float s = (float)a / (float)m, t = (float)b / (float)m; // across, along
						// in the quad's two triangles (0 1 2 and 1 3 2, as indexed below)
						const float w[4] = { std::max(0.f, 1.f - s - t), s + t <= 1.f ? s : 1.f - t, s + t <= 1.f ? t : 1.f - s, std::max(0.f, s + t - 1.f) };
						Vector2 p;
						float y = 0.f;
						for (int k = 0; k < 4; k++) p += at[v[k]] * w[k], y += road_y[v[k]] * w[k];
						need = std::max(need, H(p.x, p.y, -1e30f) + least - y);
					}
				for (size_t k : v) raise[k] = std::max(raise[k], need);
			}
		for (size_t k = 0; k < raise.size(); k++) road_y[k] += raise[k];
		if (loop) // the seam's two rows are one
			for (int j = 0; j <= segs; j++) road_y[j] = road_y[(size_t)(n - 1) * row + j] = std::max(road_y[j], road_y[(size_t)(n - 1) * row + j]);
	}
	for (int i = 0; i < n; i++) {
		for (int j = 0; j <= segs; j++) {
			const float q = (float)j / (float)segs;
			const float lat = el[i] + (-er[i] - el[i]) * q; // +left ... -right
			const float x = cl[i].x + nrm[i].x * lat, z = cl[i].z + nrm[i].y * lat;
			const float y = water ? lvl[i] : road_y[(size_t)i * row + j];
			st->set_uv(Vector2(q, along[i] / uvs));
			st->set_uv2(Vector2(-lat, along[i])); // metres: across (+ right, the same way as UV.x) and along, for flow shaders
			st->set_color(Color(1.f, 1.f, 1.f, 1.f - std::fabs(2.f * q - 1.f))); // alpha 1 at the centre, 0 at the edges
			if (water) {
				st->set_custom(0, Color(0.f, flow_sign, std::max(0.01f, speeds[i]), steep[i]));
				st->set_custom(1, Color(white[i], 0.f, 0.f, 0.f));
			}
			st->add_vertex(Vector3(x, y, z));
		}
	}
	for (int i = 0; i + 1 < n; i++) {
		for (int j = 0; j < segs; j++) {
			const int a = i * row + j, b = (i + 1) * row + j, c = i * row + j + 1, d = (i + 1) * row + j + 1;
			st->add_index(a); // clockwise seen from above = front face in Godot
			st->add_index(c);
			st->add_index(b);
			st->add_index(c);
			st->add_index(d);
			st->add_index(b);
		}
	}
	st->generate_normals();
	st->generate_tangents();
	Ref<ArrayMesh> m = st->commit();
	if (m.is_null() || m->get_surface_count() == 0) return;
	m->surface_set_material(0, surface_material());
	surface_mesh = m;
	show_mesh();
	built_gap = join_gap;
	if (!preview_build) compute_bank_report(); // P6
}

void TerrainPath::preview_surface_mesh() {
	if (!is_inside_tree() || mesh_type == 0 || sim_active || !get_enabled()) return;
	preview_build = true;
	rebuild_surface_mesh();
	preview_build = false;
}

Dictionary TerrainPath::sim_snapshot() const {
	Dictionary d;
	d["surface_mesh"] = surface_mesh;
	d["sim_active"] = sim_active;
	d["sim_signature"] = sim_signature;
	d["sim_spill"] = sim_spill;
	d["sim_overflow_points"] = sim_overflow_points;
	d["sim_levels"] = sim_levels;
	d["sim_in_master"] = sim_in_master;
	return d;
}

void TerrainPath::commit_sim_change(const String &p_action, const Dictionary &p_before) {
	ScatterEditorPlugin *pl = ScatterEditorPlugin::get_singleton();
	EditorUndoRedoManager *ur = pl ? pl->get_undo_redo_manager() : nullptr;
	if (!ur) return;
	const Dictionary after = sim_snapshot();
	ur->create_action(p_action, UndoRedo::MERGE_DISABLE, this);
	const Array keys = after.keys();
	for (int i = 0; i < keys.size(); i++) {
		ur->add_do_property(this, keys[i], after[keys[i]]);
		ur->add_undo_property(this, keys[i], p_before[keys[i]]);
	}
	ur->add_do_method(this, "_on_sim_result_changed");
	ur->add_undo_method(this, "_on_sim_result_changed");
	ur->commit_action(false); // already applied
}

void TerrainPath::_on_sim_result_changed() {
	last_job.reset(); // undone or redone: another result
	sim_stale = sim_active && compute_sim_signature() != sim_signature;
	if (!sim_active && mesh_type != 0 && surface_mesh.is_null()) rebuild_surface_mesh();
	show_mesh();
	compute_bank_report();
	refresh_warnings();
	update_gizmos();
}

// ------------------------------------------------------------------ per-point settings, the drawn ground
bool TerrainPath::has_fall_point() const {
	const Ref<Curve3D> c = get_curve();
	const int n = c.is_valid() ? (int)c->get_point_count() : 0;
	for (int i = 0; i + 1 < n; i++)
		if (get_point_step(i) == STEP_MODE_FALL) return true;
	return false;
}

float TerrainPath::get_point_flow_speed(int p_index) const {
	const float v = p_index >= 0 && p_index < point_flow_speeds.size() ? (float)point_flow_speeds[p_index] : -1.f;
	return v >= 0.f ? v : 1.f;
}

void TerrainPath::set_point_flow_speed(int p_index, float p_speed) {
	if (p_index < 0) return;
	if (point_flow_speeds.size() <= p_index) {
		const int old = point_flow_speeds.size();
		point_flow_speeds.resize(p_index + 1);
		for (int i = old; i <= p_index; i++) point_flow_speeds.set(i, -1.f);
	}
	point_flow_speeds.set(p_index, std::max(0.f, p_speed));
	on_mesh_setting_changed(); // only the water's look
}

void TerrainPath::set_point_flow_speeds(const PackedFloat32Array &v) {
	point_flow_speeds = v;
	on_mesh_setting_changed();
}

std::vector<float> TerrainPath::flow_speeds_along(int p_count) const {
	PackedFloat32Array off;
	for (int i = 0; i < point_flow_speeds.size(); i++) off.push_back(get_point_flow_speed(i) - 1.f);
	std::vector<float> out = blend_point_values(off, p_count);
	for (float &v : out) v = std::max(0.f, 1.f + v);
	return out;
}

std::unique_ptr<GroundDisplacement> TerrainPath::make_displacement() const {
	TerrainScatter *ts = is_inside_tree() ? get_scatter() : nullptr;
	Object *t = ts ? ts->get_terrain_object() : nullptr;
	if (!t || water_displacement <= 0.f) return nullptr;
	Object *d = t->call("get_data");
	auto g = std::make_unique<GroundDisplacement>(t, d, water_displacement);
	return g->active() ? std::move(g) : nullptr;
}

void TerrainPath::on_sim_look_changed() {
	if (!is_inside_tree()) return;
	if (!sim_active) {
		on_mesh_setting_changed();
		return;
	}
	if (last_job && !sim_stale && !sim_in_master) build_sim_mesh(*last_job, last_index);
}

// ------------------------------------------------------------------ P4: river simulation

TerrainPath::TerrainPath() { path_node = true; }

TerrainPath::~TerrainPath() {
	sound.reset();
	free_mesh_instance();
	free_path_meshes();
	if (sim_job) {
		sim_job->cancel.store(true);
		if (sim_task >= 0) WorkerThreadPool::get_singleton()->wait_for_task_completion(sim_task);
	}
}

String TerrainPath::compute_sim_signature() const {
	// the path, its settings and the ground along it: if any of these change, the result no longer fits
	Array cd = get_curve_data();
	bool steps_set = false; // all-Auto step modes: their entries (and a Fall's settings) don't count
	if (cd.size() > 6) {
		const PackedInt32Array stp = cd[6];
		for (int i = 0; i < stp.size(); i++) steps_set = steps_set || stp[i] != 0;
		if (!steps_set || !uses_bed_steps()) cd.resize(6);
		else if (cd.size() > 10) cd.resize(10); // the current's speed per point is for fixed-level water
	}
	String s = UtilityFunctions::var_to_str(cd);
	s += UtilityFunctions::var_to_str(is_inside_tree() ? get_global_transform() : get_transform());
	const float vals[] = { width, shoulder_width, depth, water_level, sim_discharge, (float)sim_quality,
		(float)height_mode, (float)carve, curl_1_amount, curl_1_tiling, curl_2_amount, curl_2_tiling, 3.f /* the simulation's version */ };
	for (float v : vals) s += String::num(v, 4) + ",";
	if (uses_bed_steps()) {
		const float sv[] = { step_reach_slope, step_max_height, step_min_height, step_spacing, step_pool_depth };
		s += "steps:";
		for (float v : sv) s += String::num(v, 4) + ",";
		if (step_width >= 0.f) s += "sw:" + String::num(step_width, 3); // (only when set: simulations made before stay valid)
	}
	TerrainScatter *ts = is_inside_tree() ? get_scatter() : nullptr;
	// (only when they differ from the defaults, so simulations made before these settings stay valid)
	s += String::num(use_max_cut(), 3) + String::num(use_bank_angle(), 3) + String::num(use_smoothing_length(), 3) + String::num(use_steep_narrowing(), 3) + String::num((int)use_downhill() + 2 * (int)keep_cliffs + 4 * (int)seat_low + 8 * use_bed_shape());
	if (has_point_banks()) // points with their own banks
		for (int w = 0; w < BANK_COUNT; w++) s += "banks:" + UtilityFunctions::var_to_str(point_banks[w]);
	if (path_mode == 1 && bend_asymmetry > 0.f) s += "bend:" + String::num(bend_asymmetry, 3); // the bed leans in bends
	if (sim_resolution != 0.f || sim_corridor != 6.f || sim_roughness != 0.f || sim_source_width != 1.f || sim_solver != 0)
		s += "sim:" + String::num(sim_resolution, 3) + "," + String::num(sim_corridor, 3) + "," + String::num(sim_roughness, 4) + "," + String::num(sim_source_width, 3) + "," + String::num(sim_solver);
	if (!String(sim_obstacle_group).is_empty()) s += "obs:" + String(sim_obstacle_group) + String::num(sim_obstacle_dilation, 3);
	for (TerrainArea *l : lakes_near()) // the ones it meets hold its water at their level
		if (const auto shape = l->get_lake_shape())
			if (!mouths_in(*shape).empty()) s += "lake:" + String::num(l->get_lake_water_level(), 2);
	if (ts) s += GroundDisplacement::signature(ts->get_terrain_object(), water_displacement);
	const PackedVector3Array cl = get_centerline(5.f);
	if (ts) {
		for (int i = 0; i < cl.size(); i++) {
			const float h = ts->get_terrain_height(cl[i]);
			s += std::isfinite(h) ? String::num(std::round(h * 50.f) / 50.f, 2) : String("n"); // 2 cm
			s += ";";
		}
	}
	return String::num_int64((int64_t)s.hash());
}

// ------------------------------------------------------------------ river networks
TerrainPath *TerrainPath::get_parent_river() const {
	TerrainPath *p = Object::cast_to<TerrainPath>(get_parent());
	return p && p->get_path_mode() == 1 && get_path_mode() == 1 ? p : nullptr;
}

TerrainPath *TerrainPath::get_network_root() {
	TerrainPath *r = this;
	for (int guard = 0; guard < 64; guard++) {
		TerrainPath *p = r->get_parent_river();
		if (!p) break;
		r = p;
	}
	return r;
}

bool TerrainPath::has_branches() const {
	for (int i = 0; i < get_child_count(); i++) {
		const TerrainPath *c = Object::cast_to<TerrainPath>(get_child(i));
		if (c && c->get_parent_river() == this) return true;
	}
	return false;
}

void TerrainPath::collect_network(std::vector<TerrainPath *> &r_out) {
	if (std::find(r_out.begin(), r_out.end(), this) == r_out.end()) r_out.push_back(this);
	for (int i = 0; i < get_child_count(); i++) {
		TerrainPath *c = Object::cast_to<TerrainPath>(get_child(i));
		if (c && c->get_parent_river() == this && c->get_enabled()) c->collect_network(r_out);
	}
}

void TerrainPath::parent_channel(PackedVector3Array &r_cl, std::vector<float> &r_hw) const {
	r_cl.clear();
	r_hw.clear();
	const TerrainPath *p = get_parent_river();
	if (!p) return;
	r_cl = p->get_centerline(2.f);
	const std::vector<float> w = p->widths_along(r_cl.size());
	for (float v : w) r_hw.push_back(0.5f * v);
}

bool TerrainPath::nearest_on_parent(const Vector3 &p_world, Vector3 &r_point, float &r_half_width) const {
	PackedVector3Array cl;
	std::vector<float> hw;
	parent_channel(cl, hw);
	if (cl.size() < 2) return false;
	float best = 1e30f;
	for (int i = 0; i + 1 < cl.size(); i++) {
		const Vector2 a(cl[i].x, cl[i].z), b(cl[i + 1].x, cl[i + 1].z), q(p_world.x, p_world.z);
		const Vector2 ab = b - a;
		const float l2 = ab.length_squared();
		const float t = l2 > 1e-9f ? std::min(1.f, std::max(0.f, (q - a).dot(ab) / l2)) : 0.f;
		const Vector2 c = a + ab * t;
		const float d = c.distance_to(q);
		if (d < best) {
			best = d;
			r_point = Vector3(c.x, cl[i].y + (cl[i + 1].y - cl[i].y) * t, c.y);
			r_half_width = hw[i] + (hw[i + 1] - hw[i]) * t;
		}
	}
	return best < 1e29f;
}

float TerrainPath::branch_width() const {
	return path_mode == 1 ? std::max(1.f, std::round(width * 0.6f * 10.f) / 10.f) : width;
}

TerrainPath *TerrainPath::make_branch(const PackedVector3Array &p_points) const {
	TerrainPath *b = memnew(TerrainPath);
	b->set_name("Branch");
	if (path_mode == 1) {
		b->set_path_mode(1);
		b->set_depth(depth);
		b->set_water_level(water_level);
		b->set_mesh_type(mesh_type);
		b->water_preset = water_preset; // the same water as the main river (its colour values too, for Custom)
		b->water_absorption = water_absorption;
		b->water_scatter_color = water_scatter_color;
		b->water_turbidity = water_turbidity;
		// ... on the same bed and banks (the Paint section)
		static const char *paint[] = { "center_textures", "side_textures", "shoulder_textures", "paint_strength", "shoulder_strength", "side_strength", "side_slope", "side_width", "side_noise",
			"side_noise_scale", "side_height", "center_falloff", "edge_noise", "edge_noise_scale", "blend_noise", "mix_scale", "bank_wetness", "wet_band_height" };
		for (const char *k : paint) b->set(k, get(k));
		if (sim_discharge > 0.f) b->set_sim_discharge(std::max(0.05f, std::round(sim_discharge * 0.4f * 100.f) / 100.f));
	} else { // a road's side road looks like it: every saved setting but its shape and what is made from it
		static const char *own[] = { "script", "curve", "surface_mesh", "path_mesh_data", "width_curve", "stroke_offset", "strokes", "baked_bounds", "scatter_node" };
		std::set<String> skip;
		for (const char *k : own) skip.insert(k);
		const TypedArray<Dictionary> base = ClassDB::class_get_property_list("Node3D"); // transform, visibility, processing
		for (int i = 0; i < base.size(); i++) skip.insert(String(Dictionary(base[i])["name"]));
		const TypedArray<Dictionary> props = const_cast<TerrainPath *>(this)->get_property_list();
		for (int i = 0; i < props.size(); i++) {
			const Dictionary d = props[i];
			const String name = d["name"];
			if (!((int64_t)d["usage"] & PROPERTY_USAGE_STORAGE) || skip.count(name) || name.begins_with("point_") || name.begins_with("sim_") || name.begins_with("metadata/")) continue;
			b->set(name, get(name));
		}
	}
	b->set_width(branch_width());
	const NodePath sn = get_scatter_node();
	if (!sn.is_empty()) b->set_scatter_node(sn.is_absolute() ? sn : NodePath("../" + String(sn)));
	const Transform3D inv = get_global_transform().affine_inverse(); // the branch sits at this path's transform
	const int n = p_points.size();
	PackedVector3Array pos, zero;
	for (int i = 0; i < n; i++) pos.push_back(inv.xform(p_points[i]));
	zero.resize(n);
	PackedFloat32Array w, dep;
	w.resize(n);
	dep.resize(n);
	PackedInt32Array modes;
	for (int i = 0; i < n; i++) modes.push_back(HANDLE_AUTO);
	Array data;
	data.push_back(pos);
	data.push_back(zero);
	data.push_back(zero);
	data.push_back(w);
	data.push_back(modes);
	data.push_back(dep);
	b->set_curve_data(data);
	return b;
}

void TerrainPath::add_branch_node(TerrainPath *p_branch, bool p_select) {
	Node *owner = get_owner() ? get_owner() : get_tree()->get_edited_scene_root();
	ScatterEditorPlugin *pl = ScatterEditorPlugin::get_singleton();
	EditorUndoRedoManager *ur = pl ? pl->get_undo_redo_manager() : nullptr;
	if (!ur) {
		add_child(p_branch, true);
		p_branch->set_owner(owner);
		return;
	}
	ur->create_action(path_mode == 1 ? "Add river branch" : "Add path branch", UndoRedo::MERGE_DISABLE, this);
	ur->add_do_method(this, "add_child", p_branch, true);
	ur->add_do_method(p_branch, "set_owner", owner);
	ur->add_do_reference(p_branch);
	EditorInterface *ei = EditorInterface::get_singleton();
	EditorSelection *sel = p_select && ei ? ei->get_selection() : nullptr;
	if (sel) { // the new one is edited; undo goes back to this path: the branch leaves the tree
		ur->add_do_method(sel, "clear");
		ur->add_do_method(sel, "add_node", p_branch);
		ur->add_do_method(ei, "edit_node", p_branch);
		ur->add_undo_method(sel, "clear");
		ur->add_undo_method(sel, "add_node", this);
		ur->add_undo_method(ei, "edit_node", this);
	}
	ur->add_undo_method(this, "remove_child", p_branch);
	ur->commit_action();
}

TerrainPath *TerrainPath::extrude_branch(const Vector3 &p_from, const Vector3 &p_to, int &r_pulled) {
	if (!is_inside_tree() || Vector2(p_to.x - p_from.x, p_to.z - p_from.z).length() < 0.1f) return nullptr;
	PackedVector3Array pts;
	if (path_mode == 1) { // water comes down it: spring first, mouth on this river
		pts.push_back(p_to);
		pts.push_back(p_from);
		r_pulled = 0;
	} else {
		pts.push_back(p_from);
		pts.push_back(p_to);
		r_pulled = 1;
	}
	TerrainPath *b = make_branch(pts);
	add_branch_node(b, true);
	return b;
}

TerrainPath *TerrainPath::add_branch(const Vector3 &p_world) {
	if (!is_inside_tree() || get_path_mode() != 1) return nullptr;
	// the mouth on this river's centre line near p_world; the spring 30 m off to the side it was picked on
	const PackedVector3Array cl = get_centerline(2.f);
	if (cl.size() < 2) return nullptr;
	float best = 1e30f;
	int bi = 0;
	for (int i = 0; i < cl.size(); i++) {
		const float d = Vector2(cl[i].x - p_world.x, cl[i].z - p_world.z).length();
		if (d < best) {
			best = d;
			bi = i;
		}
	}
	const Vector3 mouth = cl[bi];
	const Vector3 a = cl[std::max(0, bi - 1)], c = cl[std::min((int)cl.size() - 1, bi + 1)];
	Vector2 dir(c.x - a.x, c.z - a.z);
	dir = dir.length() > 1e-6f ? dir.normalized() : Vector2(1.f, 0.f);
	Vector2 side(-dir.y, dir.x);
	if (Vector2(p_world.x - mouth.x, p_world.z - mouth.z).dot(side) < 0.f) side = -side; // toward where it was picked
	// it joins the main river at a slant, coming from upstream like real tributaries
	const Vector2 out = (side * 0.85f - dir * 0.5f).normalized();
	PackedVector3Array pts;
	pts.push_back(mouth + Vector3(out.x, 0.f, out.y) * 30.f);
	pts.push_back(mouth + Vector3(out.x, 0.f, out.y) * 15.f);
	pts.push_back(mouth);
	TerrainPath *b = make_branch(pts);
	add_branch_node(b, false);
	return b;
}

// P4 + confluences: the rivers this one simulates with. Every enabled river (path_mode River, or a water mesh) of the same
// TerrainScatter whose corridor touches this one's, and so on (a tributary of a tributary too), so they share one grid
// and their water meets.
std::vector<TerrainPath *> TerrainPath::river_group() {
	std::vector<TerrainPath *> out;
	get_network_root()->collect_network(out); // a river network is always simulated as one
	if (std::find(out.begin(), out.end(), this) == out.end()) out.insert(out.begin(), this);
	TerrainScatter *ts = get_scatter();
	if (!ts) return out;
	std::vector<TerrainPath *> cand;
	for (TerrainPath *p : ts->find_paths())
		if (std::find(out.begin(), out.end(), p) == out.end() && p->is_inside_tree() && p->get_enabled() && (p->get_path_mode() == 1 || p->get_mesh_type() == 2) && !p->sim_job)
			cand.push_back(p);
	auto rect = [](TerrainPath *p) {
		AABB b = p->get_bounds();
		const float g = std::max(0.f, p->sim_corridor) + 2.f;
		return Rect2(b.position.x - g, b.position.z - g, b.size.x + 2.f * g, b.size.z + 2.f * g);
	};
	// Two rivers share a simulation only where their water can meet: their channels (half width) plus sim_corridor of
	// spill each. Neither their bounding boxes overlapping (two winding or diagonal rivers far apart often do) nor the
	// ground each simulates overlapping (shoulders and banks reach far beyond the water) is a reason: each river can
	// simulate its own ground, the other's dry channel in it is not drawn. Branches (rivers under a river) always join.
	struct Area {
		PackedVector3Array cl;
		std::vector<float> rad;
	};
	std::map<TerrainPath *, Area> areas;
	auto area = [&](TerrainPath *p) -> const Area & {
		auto it = areas.find(p);
		if (it != areas.end()) return it->second;
		Area &a = areas[p];
		a.cl = p->get_centerline(2.f);
		const std::vector<float> ws = p->widths_along(a.cl.size());
		const float extra = std::max(0.f, p->sim_corridor);
		a.rad.resize(a.cl.size());
		for (int i = 0; i < a.cl.size(); i++) a.rad[i] = 0.5f * ws[i] + extra;
		return a;
	};
	auto touch = [&](TerrainPath *p_a, TerrainPath *p_b) {
		const Area &a = area(p_a), &b = area(p_b);
		for (int i = 0; i < a.cl.size(); i++)
			for (int j = 0; j < b.cl.size(); j++) {
				const float r = a.rad[i] + b.rad[j] + 2.f; // (+ the 2 m between samples)
				const float dx = a.cl[i].x - b.cl[j].x, dz = a.cl[i].z - b.cl[j].z;
				if (dx * dx + dz * dz < r * r) return true;
			}
		return false;
	};
	for (size_t k = 0; k < out.size(); k++) { // grow: whatever touches a member joins
		const Rect2 rk = rect(out[k]);
		for (auto it = cand.begin(); it != cand.end();) {
			if (rect(*it).intersects(rk) && touch(out[k], *it)) {
				out.push_back(*it);
				it = cand.erase(it);
			} else ++it;
		}
	}
	return out;
}

bool TerrainPath::start_simulation() {
	if (sim_job) {
		UtilityFunctions::push_warning("TerrainPath '", get_name(), "': a simulation is already running.");
		return false;
	}
	if (!is_inside_tree()) return false;
	TerrainScatter *ts = get_scatter();
	Object *terrain = ts ? ts->get_terrain_object() : nullptr;
	if (!terrain) {
		UtilityFunctions::push_warning("TerrainPath '", get_name(), "': no Terrain3D, so there is nothing to simulate on.");
		return false;
	}
	const std::vector<TerrainPath *> group = river_group();
	struct Member {
		TerrainPath *p;
		PackedVector3Array cl;
		std::vector<float> ws, dd, xs, zs, rad, bed;
		std::vector<int> nearest;
		std::vector<float> dist;
		float q = 1.f;
		bool tributary = false;
	};
	std::vector<Member> mem;
	for (TerrainPath *p : group) {
		if (p->mesh_type != 2) p->set_mesh_type(2); // the workflow: rivers with a water mesh, then Simulate
		Member m;
		m.p = p;
		m.cl = p->get_centerline(1.f);
		if (m.cl.size() < 2) {
			if (p == this) {
				UtilityFunctions::push_warning("TerrainPath '", get_name(), "': the path needs at least 2 points to simulate.");
				return false;
			}
			continue;
		}
		mem.push_back(std::move(m));
	}
	const float vs = (float)(double)terrain->call("get_vertex_spacing");
	// enough cells across the narrowest river of the group, on the terrain's vertex grid (a whole share of its spacing)
	float narrow = 1e30f;
	for (Member &m : mem) narrow = std::min(narrow, m.p->width);
	static const float ACROSS[] = { 6.f, 12.f, 20.f };
	const float want = std::max(0.25f, narrow / ACROSS[std::min(2, std::max(0, sim_quality))]);
	float cell = sim_resolution > 0.f ? std::max(0.25f, sim_resolution) : std::max(0.25f, vs / std::min(8.f, std::max(1.f, std::ceil(vs / want - 0.01f))));
	float x0 = 1e30f, x1 = -1e30f, z0 = 1e30f, z1 = -1e30f;
	for (Member &m : mem) {
		const int n = m.cl.size();
		m.ws = m.p->widths_along(n);
		m.dd = m.p->bed_offsets_along(n);
		m.xs.resize(n);
		m.zs.resize(n);
		m.rad.resize(n);
		m.bed.resize(n);
		for (int i = 0; i < n; i++) {
			m.xs[i] = m.cl[i].x;
			m.zs[i] = m.cl[i].z;
			m.rad[i] = 0.5f * m.ws[i] + m.p->widest_shoulder() + std::min(10.f, m.p->get_slope_reach()) + std::max(0.f, m.p->sim_corridor);
			x0 = std::min(x0, m.xs[i] - m.rad[i]);
			x1 = std::max(x1, m.xs[i] + m.rad[i]);
			z0 = std::min(z0, m.zs[i] - m.rad[i]);
			z1 = std::max(z1, m.zs[i] + m.rad[i]);
			const float h = ts->get_terrain_height(m.cl[i]);
			m.bed[i] = (std::isfinite(h) ? h : m.cl[i].y - m.p->get_surface_offset()) + m.dd[i]; // the water ignores a pool's extra depth
		}
		float mean_w = 0.f;
		for (float w : m.ws) mean_w += w;
		mean_w /= (float)n;
		m.q = m.p->sim_discharge > 0.f ? m.p->sim_discharge : std::max(0.05f, mean_w * std::max(0.1f, m.p->water_level) * 0.8f);
	}
	// a river whose mouth lies in another river flows into it: no outlet of its own (a branch always does)
	for (Member &m : mem) {
		if (m.p->get_parent_river()) {
			for (const Member &o : mem)
				if (o.p == m.p->get_parent_river()) m.tributary = true;
		}
		const Vector3 mouth = m.cl[m.cl.size() - 1];
		for (const Member &o : mem) {
			if (&o == &m) continue;
			float best = 1e30f, wmax = 0.f;
			for (int i = 0; i < o.cl.size(); i++) {
				best = std::min(best, Vector2(o.cl[i].x - mouth.x, o.cl[i].z - mouth.z).length());
				wmax = std::max(wmax, o.ws[i]);
			}
			if (best <= 0.5f * wmax + o.p->shoulder_width + 1.f) m.tributary = true;
		}
	}
	x0 -= 2.f * cell;
	z0 -= 2.f * cell;
	x1 += 2.f * cell;
	z1 += 2.f * cell;
	// on the terrain's own vertex grid: the water mesh's vertices then sit over the terrain's, so a thin sheet of water
	// and the ground don't cross each other between vertices (that showed as triangles of ground poking through)
	x0 = std::floor(x0 / vs) * vs;
	z0 = std::floor(z0 / vs) * vs;
	int nx = (int)std::ceil((x1 - x0) / cell) + 1, nz = (int)std::ceil((z1 - z0) / cell) + 1;
	const double limit = 6.0e6;
	if ((double)nx * nz > limit) { // very long or wide rivers: coarser cells, so memory stays bounded
		cell *= (float)std::sqrt((double)nx * nz / limit);
		nx = (int)std::ceil((x1 - x0) / cell) + 1;
		nz = (int)std::ceil((z1 - z0) / cell) + 1;
		UtilityFunctions::push_warning("TerrainPath '", get_name(), "': the rivers are large, so they are simulated with ", String::num(cell, 2), " m cells.");
	}
	auto job = std::make_shared<SimJob>();
	sc::RiverSim &S = job->sim;
	S.cell = cell;
	S.resize(nx, nz);
	S.ox = x0;
	S.oz = z0;
	for (Member &m : mem) sc::mark_corridor(S, m.xs, m.zs, m.rad, m.nearest, m.dist);
	// each cell belongs to the nearest river (its starting water, spring, mouth and, later, its mesh)
	job->owner.assign((size_t)nx * nz, -1);
	for (int i = 0; i < nx * nz; i++) {
		float best = 1e30f;
		for (int k = 0; k < (int)mem.size(); k++)
			if (mem[k].nearest[i] >= 0 && mem[k].dist[i] < best) {
				best = mem[k].dist[i];
				job->owner[i] = k;
			}
	}
	// how rough the bed is: from its slope, along each river (over +-10 m, so a fall doesn't count as a slope by itself)
	S.manning = std::min(0.5f, std::max(0.01f, sim_roughness > 0.f ? sim_roughness : 0.05f));
	S.manning_at.assign((size_t)nx * nz, S.manning);
	std::vector<std::vector<float>> rough(mem.size());
	for (size_t k = 0; k < mem.size(); k++) {
		const Member &m = mem[k];
		const int n = m.cl.size();
		rough[k].resize(n);
		for (int i = 0; i < n; i++) {
			const int a = std::max(0, i - 10), b = std::min(n - 1, i + 10);
			const float run = Vector2(m.cl[b].x - m.cl[a].x, m.cl[b].z - m.cl[a].z).length();
			rough[k][i] = m.p->sim_roughness > 0.f ? m.p->sim_roughness : sc::RiverSim::natural_roughness(run > 1e-3f ? std::fabs(m.bed[a] - m.bed[b]) / run : 0.f, 0.5f * m.p->water_level);
		}
		sc::smooth_heights(rough[k], 8);
	}
	job->sample.assign((size_t)nx * nz, -1);
	job->along.assign((size_t)nx * nz, -1.f);
	job->path_level.assign((size_t)nx * nz, NAN);
	job->samples.clear();
	for (Member &m : mem) job->samples.push_back(m.cl.size());
	job->outside.assign((size_t)nx * nz, 0.f);
	for (int i = 0; i < nx * nz; i++) {
		const int k = job->owner[i];
		if (k < 0) continue;
		const int s = mem[k].nearest[i];
		job->sample[i] = s;
		// the cell projected on the centre line next to its nearest sample: a level read there changes smoothly along the
		// river, not in 1 m steps (on cells finer than that, Normal / High, steps showed as a staircase of water)
		const Member &m = mem[k];
		const float wx = S.ox + (i % nx) * cell, wz = S.oz + (i / nx) * cell;
		float al = (float)s, best = 1e30f;
		for (int a = std::max(0, s - 1); a <= std::min((int)m.cl.size() - 2, s); a++) {
			const float ax = m.cl[a].x, az = m.cl[a].z, dx = m.cl[a + 1].x - ax, dz = m.cl[a + 1].z - az;
			const float l2 = dx * dx + dz * dz;
			const float u = l2 > 1e-8f ? std::min(1.f, std::max(0.f, ((wx - ax) * dx + (wz - az) * dz) / l2)) : 0.f;
			const float d = (wx - ax - dx * u) * (wx - ax - dx * u) + (wz - az - dz * u) * (wz - az - dz * u);
			if (d < best) {
				best = d;
				al = (float)a + u;
			}
		}
		job->along[i] = al;
		const int a0 = std::min((int)m.bed.size() - 1, (int)std::floor(al)), a1 = std::min((int)m.bed.size() - 1, a0 + 1);
		job->path_level[i] = m.bed[a0] + (m.bed[a1] - m.bed[a0]) * (al - (float)a0) + m.p->water_level;
		S.manning_at[i] = rough[k][s];
		job->outside[i] = mem[k].dist[i] - 0.5f * mem[k].ws[s];
	}
	// ground: the carved terrain under the corridors and one ring around them
	std::vector<uint8_t> need((size_t)nx * nz, 0);
	for (int z = 0; z < nz; z++)
		for (int x = 0; x < nx; x++) {
			if (S.kind[S.idx(x, z)] == sc::RiverSim::INACTIVE) continue;
			for (int dz = -1; dz <= 1; dz++)
				for (int dx = -1; dx <= 1; dx++) {
					const int xx = x + dx, zz = z + dz;
					if (xx >= 0 && zz >= 0 && xx < nx && zz < nz) need[S.idx(xx, zz)] = 1;
				}
		}
	const std::unique_ptr<GroundDisplacement> disp = make_displacement();
	// The ground between the terrain's vertices, as it is drawn (interpolated): Terrain3D gives the nearest vertex's height,
	// so cells finer than its spacing (Normal, High) would get a bed of flat treads and steps, and the shallow water on it
	// a staircase. Each vertex is read once.
	std::unordered_map<int64_t, float> vtx;
	auto vertex = [&](int p_x, int p_z) {
		const int64_t key = ((int64_t)p_x << 32) ^ (uint32_t)p_z;
		auto it = vtx.find(key);
		if (it != vtx.end()) return it->second;
		const float h = ts->get_terrain_height(Vector3(p_x * vs, 0.f, p_z * vs));
		vtx[key] = h;
		return h;
	};
	auto ground = [&](float p_wx, float p_wz) {
		const float gx = p_wx / vs, gz = p_wz / vs;
		const int x = (int)std::floor(gx + 1e-4f), z = (int)std::floor(gz + 1e-4f);
		const float u = std::min(1.f, std::max(0.f, gx - x)), v = std::min(1.f, std::max(0.f, gz - z));
		const float a = vertex(x, z);
		if (u < 1e-3f && v < 1e-3f) return a; // on a vertex (Draft, or cells as large as the spacing)
		const float b = vertex(x + 1, z), c = vertex(x, z + 1), d = vertex(x + 1, z + 1);
		if (!std::isfinite(a) || !std::isfinite(b) || !std::isfinite(c) || !std::isfinite(d)) return ts->get_terrain_height(Vector3(p_wx, 0.f, p_wz)); // at a hole or the edge
		return (a * (1.f - u) + b * u) * (1.f - v) + (c * (1.f - u) + d * u) * v;
	};
	for (int i = 0; i < nx * nz; i++) {
		if (!need[i]) continue;
		const float wx = S.ox + (i % nx) * cell, wz = S.oz + (i / nx) * cell;
		const float h = ground(wx, wz);
		if (std::isfinite(h)) S.b[i] = h + (disp ? disp->at(wx, wz) : 0.f); // the ground as it is drawn
		else { // off the terrain: water that gets there is gone
			S.b[i] = -1.0e4f;
			S.kind[i] = sc::RiverSim::INACTIVE;
		}
	}
	add_obstacles(S, need);
	// starting water (the fixed-level estimate), springs (each with its river's discharge) and mouths
	S.source_rate.assign((size_t)nx * nz, 0.f);
	std::vector<int> nsrc(mem.size(), 0);
	for (int i = 0; i < nx * nz; i++) {
		const int k = job->owner[i];
		if (k < 0 || S.kind[i] == sc::RiverSim::INACTIVE) continue;
		const Member &m = mem[k];
		const int s = m.nearest[i], n = m.cl.size();
		const int src_samples = std::max(2, (int)std::ceil(2.f * cell));
		const float hw = 0.5f * m.ws[s];
		if (m.dist[i] <= hw && !sim_start_dry) S.d[i] = std::max(0.f, m.bed[s] + m.p->water_level - S.b[i]);
		if (s <= src_samples && m.dist[i] <= std::max(hw * std::min(2.f, std::max(0.05f, m.p->sim_source_width)), cell)) {
			S.kind[i] = sc::RiverSim::SOURCE;
			nsrc[k]++;
		} else if (!m.tributary && s >= n - 1 - src_samples && m.dist[i] <= hw + m.p->shoulder_width) {
			S.kind[i] = sc::RiverSim::OUTLET;
			S.outlet_level[i] = m.bed[n - 1] + m.p->water_level;
		}
	}
	for (int k = 0; k < (int)mem.size(); k++) {
		if (nsrc[k] == 0) { // the spring fell between cells: the active cell nearest the first point
			float best = 1e30f;
			int bi = -1;
			for (int i = 0; i < nx * nz; i++) {
				if (S.kind[i] == sc::RiverSim::INACTIVE) continue;
				const float dx = S.ox + (i % nx) * cell - mem[k].cl[0].x, dz = S.oz + (i / nx) * cell - mem[k].cl[0].z;
				if (dx * dx + dz * dz < best) {
					best = dx * dx + dz * dz;
					bi = i;
				}
			}
			if (bi < 0) continue;
			S.kind[bi] = sc::RiverSim::SOURCE;
			job->owner[bi] = k;
			nsrc[k] = 1;
		}
	}
	for (int i = 0; i < nx * nz; i++) {
		const int k = job->owner[i];
		if (k >= 0 && S.kind[i] == sc::RiverSim::SOURCE) S.source_rate[i] = mem[k].q / (float)std::max(1, nsrc[k]);
	}
	// Lakes hold their water at their level whatever runs in or out: full from the start, and a few metres off the shore what
	// comes in over it is gone (an outlet at the lake's level), so the river runs into still water and backs up behind it.
	for (TerrainArea *lake : TerrainArea::lakes()) {
		if (!lake->shows_lake() || lake->get_scatter() != ts) continue;
		const std::shared_ptr<const sc::LakeShape> shape = lake->get_lake_shape();
		if (!shape) continue;
		const float level = lake->get_lake_water_level(), off = std::min(std::max(2.f, 3.f * cell), 0.5f * shape->deepest);
		for (int i = 0; i < nx * nz; i++) {
			if (!need[i] || S.b[i] >= level) continue;
			const float sd = shape->at(S.ox + (i % nx) * cell, S.oz + (i / nx) * cell);
			if (sd <= 0.f) continue;
			if (S.kind[i] == sc::RiverSim::INACTIVE) { // the simulated part ends in open water: a wall, or the lake would run out there
				if (S.b[i] > -1.0e3f) S.b[i] = level + 1.f;
				continue;
			}
			S.d[i] = std::max(S.d[i], level - S.b[i]);
			job->path_level[i] = level;
			if (S.kind[i] == sc::RiverSim::OUTLET || (sd >= off && S.kind[i] != sc::RiverSim::SOURCE)) {
				S.kind[i] = sc::RiverSim::OUTLET;
				S.outlet_level[i] = level;
			}
		}
	}
	S.finish_setup();
	if (S.source_count() == 0) {
		UtilityFunctions::push_warning("TerrainPath '", get_name(), "': the river is not over the terrain, so there is nothing to simulate.");
		return false;
	}
	{ // the water around obstacles is simulated again, finer: where, and the ground there
		std::vector<sc::PatchRect> rects;
		const int k = sim_quality == 0 ? 0 : std::min(8, (int)std::lround(cell / 0.25f));
		if (k >= 2)
			for_each_obstacle([&](const Ref<Mesh> &p_mesh, const Transform3D &p_xf) {
				const AABB bb = p_xf.xform(p_mesh->get_aabb());
				auto cx = [&](float x) { return std::min(nx - 1, std::max(0, (int)std::lround((x - S.ox) / cell))); };
				auto cz = [&](float z) { return std::min(nz - 1, std::max(0, (int)std::lround((z - S.oz) / cell))); };
				const float x0 = bb.position.x, z0 = bb.position.z, x1 = x0 + bb.size.x, z1 = z0 + bb.size.z;
				if (x1 < S.ox || z1 < S.oz || x0 > S.ox + nx * cell || z0 > S.oz + nz * cell || std::max(bb.size.x, bb.size.z) < 0.5f) return;
				bool touches = false;
				for (int z = cz(z0); z <= cz(z1) && !touches; z++)
					for (int x = cx(x0); x <= cx(x1) && !touches; x++) {
						const int i = S.idx(x, z), q = job->owner[i];
						touches = S.kind[i] != sc::RiverSim::INACTIVE && q >= 0 && job->outside[i] < 1.f && bb.position.y < job->path_level[i] + 2.f && bb.position.y + bb.size.y > S.b[i] - 3.f;
					}
				if (!touches) return;
				const float m = std::min(12.f, std::max(4.f, 1.2f * std::max(bb.size.x, bb.size.z))); // room for its wake
				const sc::PatchRect r = { cx(x0 - m), cz(z0 - m), cx(x1 + m), cz(z1 + m) };
				if (r.x1 - r.x0 >= 4 && r.z1 - r.z0 >= 4) rects.push_back(r);
			});
		sc::merge_rects(rects);
		auto cost = [&](const sc::PatchRect &r, int kk) {
			double c = 0.0;
			for (int z = r.z0; z <= r.z1; z++)
				for (int x = r.x0; x <= r.x1; x++) c += S.kind[S.idx(x, z)] != sc::RiverSim::INACTIVE ? 1.0 : 0.0;
			return c * kk * kk;
		};
		const std::unique_ptr<GroundDisplacement> disp2 = make_displacement();
		double budget = 250000.0; // cells in all: what several rocks need, and at most about a minute
		std::sort(rects.begin(), rects.end(), [&](const sc::PatchRect &a, const sc::PatchRect &b) { return cost(a, 1) < cost(b, 1); });
		int left_out = 0;
		for (const sc::PatchRect &r : rects) {
			int kk = k;
			while (kk >= 2 && cost(r, kk) > std::min(budget, 80000.0)) kk--;
			if (kk < 2) {
				left_out++;
				continue;
			}
			budget -= cost(r, kk);
			auto pt = std::make_unique<sc::RiverPatch>();
			pt->prepare(S, r, kk);
			sc::RiverSim &F = pt->S;
			// the ground between the terrain's vertices (a height is the nearest vertex's: steps, on this finer grid)
			const int tw = (int)std::ceil((F.nx - 1) * F.cell / vs) + 2, td = (int)std::ceil((F.nz - 1) * F.cell / vs) + 2;
			const float tx0 = std::floor(F.ox / vs + 1e-3f) * vs, tz0 = std::floor(F.oz / vs + 1e-3f) * vs;
			std::vector<float> th((size_t)tw * td);
			for (int i = 0; i < tw * td; i++) {
				const float wx = tx0 + (i % tw) * vs, wz = tz0 + (i / tw) * vs;
				const float h = ts->get_terrain_height(Vector3(wx, 0.f, wz));
				th[i] = std::isfinite(h) ? h + (disp2 ? disp2->at(wx, wz) : 0.f) : NAN;
			}
			for (int i = 0; i < F.nx * F.nz; i++) {
				const float gx = (F.ox + (i % F.nx) * F.cell - tx0) / vs, gz = (F.oz + (i / F.nx) * F.cell - tz0) / vs;
				const int x = std::min(tw - 2, std::max(0, (int)std::floor(gx + 1e-3f))), z = std::min(td - 2, std::max(0, (int)std::floor(gz + 1e-3f)));
				const float u = std::min(1.f, std::max(0.f, gx - x)), v = std::min(1.f, std::max(0.f, gz - z));
				float h = 0.f;
				for (int q = 0; q < 4; q++) {
					const float w = ((q & 1) ? u : 1.f - u) * ((q >> 1) ? v : 1.f - v);
					if (w > 1e-4f) h += w * th[(size_t)(z + (q >> 1)) * tw + x + (q & 1)];
				}
				if (std::isfinite(h)) F.b[i] = h;
				else {
					F.b[i] = -1.0e4f;
					F.kind[i] = sc::RiverSim::INACTIVE;
				}
			}
			add_obstacles(F, std::vector<uint8_t>((size_t)F.nx * F.nz, 1));
			job->patches.push_back(std::move(pt));
		}
		if (left_out > 0) UtilityFunctions::print("TerrainPath '", get_name(), "': ", (int64_t)left_out, " area(s) with obstacles are too large to simulate finer.");
	}
	job->max_time = std::max(10.f, sim_max_time);
	job->cells = (int)S.cells.size();
	for (Member &m : mem) {
		job->members.push_back(m.p->get_instance_id());
		job->signatures.push_back(m.p->compute_sim_signature());
		job->inflow.push_back(m.q);
	}
	// a river network is one water mesh: its main river builds it from all the network's cells
	job->mesh_owner = job->owner;
	job->merged.assign(mem.size(), -1);
	for (int k = 0; k < (int)mem.size(); k++) {
		TerrainPath *root = mem[k].p->get_network_root();
		for (int j = 0; j < (int)mem.size(); j++)
			if (j != k && mem[j].p == root) job->merged[k] = j;
	}
	for (int i = 0; i < nx * nz; i++)
		if (job->mesh_owner[i] >= 0 && job->merged[job->mesh_owner[i]] >= 0) job->mesh_owner[i] = job->merged[job->mesh_owner[i]];
	for (Member &m : mem) {
		m.p->sim_job = job; // all of them show the progress; this one runs and finishes it
		m.p->sim_message = String();
	}
	job->solver = sim_solver == 1 ? 1 : 0;
	job->live = sim_live_preview && Engine::get_singleton()->is_editor_hint();
	job->live_speed = job->live ? std::max(0.f, sim_live_speed) : 0.f;
	job->want.store(job->live);
	live_next_usec = 0;
	sim_task = WorkerThreadPool::get_singleton()->add_task(callable_mp(this, &TerrainPath::sim_task_run), true, "River simulation");
	set_process(true);
	String names;
	for (Member &m : mem) names += (names.is_empty() ? String() : String(", ")) + String(m.p->get_name());
	UtilityFunctions::print("TerrainPath '", get_name(), "': simulating ", mem.size() > 1 ? String("rivers ") + names + String(" together") : String("the river"), " (",
			(int64_t)job->cells, " cells of ", String::num(cell, 2), " m, ", String::num(S.total_inflow(), 2), " m3/s)...");
	return true;
}

void TerrainPath::sim_task_run() {
	std::shared_ptr<SimJob> job = sim_job; // set before the task was added, cleared only after it finished
	if (!job) return;
	const std::vector<float> start = job->sim.d; // a GPU run that fails starts over on the CPU
	if (job->solver == 0 && !run_gpu(*job) && !job->cancel.load()) {
		job->sim.d = start;
		std::fill(job->sim.spill_at.begin(), job->sim.spill_at.end(), 0.f);
		job->solver = 1;
	}
	if (job->solver == 1) run_cpu(*job);
	if (!job->cancel.load()) job->run_patches();
	job->done.store(true);
}

// The finer simulations around obstacles, a few at a time. One that fails is left out (the main result stands there).
void TerrainPath::SimJob::run_patches() {
	if (patches.empty()) return;
	refining.store(true);
	progress.store(0.f);
	std::atomic<int> next{ 0 };
	std::vector<std::atomic<float>> part(patches.size());
	std::vector<uint8_t> ok(patches.size(), 0);
	double total = 0.0;
	for (const auto &p : patches) total += (double)p->S.nx * p->S.nz;
	auto work = [&]() {
		for (int i = next++; i < (int)patches.size(); i = next++) {
			patches[i]->from_coarse(sim);
			ok[i] = patches[i]->run(15.f, 12.f, [&, i](float f) {
				part[i].store(f);
				double s = 0.0;
				for (size_t q = 0; q < patches.size(); q++) s += part[q].load() * patches[q]->S.nx * patches[q]->S.nz;
				progress.store((float)(s / std::max(1.0, total)));
				return !cancel.load();
			});
			part[i].store(1.f);
		}
	};
	std::vector<std::thread> threads;
	const int count = std::min((int)patches.size(), std::max(1, (int)std::thread::hardware_concurrency() - 2));
	for (int i = 1; i < count; i++) threads.emplace_back(work);
	work();
	for (std::thread &t : threads) t.join();
	for (size_t i = patches.size(); i-- > 0;)
		if (!ok[i]) patches.erase(patches.begin() + i);
}

// Slow enough to watch (the live view): waits until the simulated time is due.
void TerrainPath::SimJob::pace(double p_time) {
	if (live_speed <= 0.f) return;
	while (!cancel.load() && p_time > live_speed * std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count())
		std::this_thread::sleep_for(std::chrono::milliseconds(3));
}

void TerrainPath::SimJob::report(const sc::SweSettle &p_settle, double p_time, float p_inflow) {
	float f;
	if (p_settle.averaging()) f = 0.8f + 0.2f * (float)std::min(1.0, (p_time - p_settle.since) / p_settle.window);
	else f = std::min(0.8f, std::max((float)(p_time / max_time), 0.75f * std::min(1.f, p_settle.out / std::max(1e-3f, p_inflow))));
	progress.store(std::max(progress.load(), f));
	time.store((float)p_time);
}

// The water for the live view, from a full-momentum solver's cells.
void TerrainPath::SimJob::snapshot(const sc::SweGrid &G, const std::vector<float> &h, const std::vector<float> &hu, const std::vector<float> &hv, const std::vector<float> &hf) {
	std::lock_guard<std::mutex> lock(snap_mutex);
	const size_t n = sim.d.size();
	snap_d.assign(n, 0.f);
	snap_u.assign(n, 0.f);
	snap_v.assign(n, 0.f);
	snap_f.assign(n, 0.f);
	for (int i = 0; i < G.active; i++) {
		if (h[i] <= 1e-3f) continue;
		const int c = G.cell[i];
		snap_d[c] = h[i];
		snap_u[c] = hu[i] / h[i];
		snap_v[c] = hv[i] / h[i];
		snap_f[c] = hf[i] / sc::foam_layer(h[i]);
	}
	want.store(false);
	fresh.store(true);
}

bool TerrainPath::run_gpu(SimJob &J) {
	sc::RiverSim &S = J.sim;
	RiverGpu R;
	if (!R.setup(S, J.note)) return false;
	sc::SweSettle settle;
	const float q = S.total_inflow();
	int steps = 8;
	J.t0 = std::chrono::steady_clock::now();
	auto last_read = J.t0;
	while (!J.cancel.load() && R.time < J.max_time && !settle.done(R.time)) {
		const auto a = std::chrono::steady_clock::now();
		const double t_before = R.time;
		if (!R.run(steps, settle.averaging())) {
			J.note = "the GPU run failed";
			return false;
		}
		const auto b = std::chrono::steady_clock::now();
		const double took = std::chrono::duration<double>(b - a).count();
		// short runs, so the editor stays smooth and the live view has something new to show
		double next = steps * std::min(2.0, std::max(0.5, 0.02 / std::max(1e-5, took)));
		if (J.live_speed > 0.f) next = std::min(next, std::max(1.0, 0.06 * J.live_speed / std::max(1e-5, (R.time - t_before) / steps)));
		steps = std::min(200, std::max(1, (int)next));
		if (std::chrono::duration<double>(b - last_read).count() > 0.1 || (J.live && J.want.load()) || R.time - settle.last_t > 5.0) {
			last_read = b;
			if (!R.read()) {
				J.note = "the GPU run became unstable";
				return false;
			}
			settle.update(R.time, R.drained + R.spilled, R.volume(), q);
			if (J.live && J.want.load()) J.snapshot(R.G, R.h, R.hu, R.hv, R.hf);
		}
		J.report(settle, R.time, q);
		J.pace(R.time);
	}
	if (J.cancel.load()) return true;
	S.settled = settle.done(R.time) ? 1 : 0;
	if (!R.finish(S)) {
		S.settled = -1;
		J.note = "the GPU run became unstable";
		return false;
	}
	return true;
}

void TerrainPath::run_cpu(SimJob &J) {
	sc::RiverSim &S = J.sim;
	sc::SweCpu R;
	R.setup(S);
	sc::SweSettle settle;
	const float q = S.total_inflow();
	J.progress.store(0.f);
	J.t0 = std::chrono::steady_clock::now();
	while (!J.cancel.load() && R.time < J.max_time && !settle.done(R.time)) {
		R.step(settle.averaging());
		if (R.time - settle.last_t >= 0.5) settle.update(R.time, R.drained + R.spilled, R.volume(), q);
		if (J.live && J.want.load()) J.snapshot(R.G, R.h, R.hu, R.hv, R.hf);
		J.report(settle, R.time, q);
		J.pace(R.time);
	}
	S.settled = settle.done(R.time) ? 1 : 0;
	R.finish(S);
}

void TerrainPath::cancel_simulation() {
	if (sim_job) sim_job->cancel.store(true); // picked up in NOTIFICATION_PROCESS
}

float TerrainPath::get_sim_progress() const {
	return sim_job ? sim_job->progress.load() : 0.f;
}

String TerrainPath::get_work_label() const {
	if (sim_job) {
		const String pct = String::num_int64((int64_t)std::lround(100.f * sim_job->progress.load())) + " %";
		return String("simulating ") + pct;
	}
	return String();
}

float TerrainPath::get_work_progress() const {
	if (sim_job) return std::min(1.f, std::max(0.f, sim_job->progress.load()));
	return 0.f;
}

String TerrainPath::get_sim_progress_text() const {
	if (!sim_job) return String();
	const int n = (int)sim_job->members.size();
	const String what = n > 1 ? String::num_int64(n) + " rivers" : String("'") + String(get_name()) + "'";
	if (sim_job->cancel.load()) return String("Cancelling simulation of ") + what;
	if (sim_job->refining.load()) return String("Refining around obstacles  ") + String::num_int64((int64_t)std::lround(100.f * sim_job->progress.load())) + " %";
	return String("Simulating ") + what + "  " + String::num_int64((int64_t)std::lround(100.f * sim_job->progress.load())) + " %  (" +
			String::num_int64((int64_t)std::lround(sim_job->time.load())) + " s simulated)";
}

String TerrainPath::get_sim_status() const {
	if (sim_job) {
		return String("Simulating river ") + String::num_int64((int64_t)std::lround(100.f * sim_job->progress.load())) + " %  (" +
				String::num_int64((int64_t)std::lround(sim_job->time.load())) + " s simulated)";
	}
	if (sim_active && sim_stale) return "Simulation out of date";
	return sim_message;
}

void TerrainPath::finish_simulation() {
	std::shared_ptr<SimJob> job = sim_job;
	if (!job) return;
	WorkerThreadPool::get_singleton()->wait_for_task_completion(sim_task);
	sim_task = -1;
	set_process(false);
	std::vector<TerrainPath *> members;
	for (uint64_t id : job->members) {
		TerrainPath *p = Object::cast_to<TerrainPath>(UtilityFunctions::instance_from_id((int64_t)id));
		members.push_back(p);
		if (p) p->sim_job.reset();
	}
	sim_job.reset();
	live_mesh.unref();
	for (TerrainPath *p : members)
		if (p && p->is_inside_tree()) p->show_mesh(); // the live view is over
	if (job->cancel.load()) {
		for (TerrainPath *p : members) {
			if (p) p->sim_message = "Simulation cancelled";
		}
		UtilityFunctions::print("TerrainPath '", get_name(), "': simulation cancelled; the water is unchanged.");
		return;
	}
	// one undo step for all the rivers simulated together
	std::vector<Dictionary> before(members.size());
	for (size_t k = 0; k < members.size(); k++)
		if (members[k] && members[k]->is_inside_tree()) before[k] = members[k]->sim_snapshot();
	for (size_t k = 0; k < members.size(); k++)
		if (members[k] && members[k]->is_inside_tree()) {
			members[k]->apply_sim_result(*job, (int)k);
			members[k]->last_job = job->sim.nx * job->sim.nz <= 1000000 ? job : nullptr; // to rebuild the mesh without simulating
			members[k]->last_index = (int)k;
		}
	ScatterEditorPlugin *pl = ScatterEditorPlugin::get_singleton();
	EditorUndoRedoManager *ur = pl ? pl->get_undo_redo_manager() : nullptr;
	if (ur) {
		ur->create_action(members.size() > 1 ? "Simulate rivers" : "Simulate river", UndoRedo::MERGE_DISABLE, this);
		for (size_t k = 0; k < members.size(); k++) {
			TerrainPath *p = members[k];
			if (!p || !p->is_inside_tree()) continue;
			const Dictionary after = p->sim_snapshot();
			const Array keys = after.keys();
			for (int i = 0; i < keys.size(); i++) {
				ur->add_do_property(p, keys[i], after[keys[i]]);
				ur->add_undo_property(p, keys[i], before[k][keys[i]]);
			}
			ur->add_do_method(p, "_on_sim_result_changed");
			ur->add_undo_method(p, "_on_sim_result_changed");
		}
		ur->commit_action(false); // already applied
	}
}

// This river's part of a (possibly shared) simulation: its mesh (the cells nearest to it), spill, levels, status.
void TerrainPath::apply_sim_result(const SimJob &p_job, int p_index) {
	const sc::RiverSim &S = p_job.sim;
	sim_in_master = p_job.merged[p_index] >= 0;
	if (sim_in_master) { // a branch: its water is in its main river's mesh
		surface_mesh.unref();
		show_mesh();
	} else {
		build_sim_mesh(p_job, p_index);
	}
	// spill: what overflowed from this river's cells, against its share of the water
	double mine = 0.0;
	for (int i : S.cells)
		if (p_job.owner[i] == p_index) mine += S.spill_at[i];
	double total_q = 0.0;
	for (float q : p_job.inflow) total_q += q;
	const double share = total_q > 0.0 ? (double)p_job.inflow[p_index] / total_q : 1.0;
	sim_spill = S.added > 0.0 ? (float)std::min(1.0, mine / std::max(1e-9, S.added * share)) : 0.f;
	// where it overflows: this river's cells that spilled most, at least 3 m apart
	sim_overflow_points.clear();
	if (sim_spill > 0.005f) {
		std::vector<std::pair<float, int>> spill;
		for (int i : S.cells)
			if (S.spill_at[i] > 0.f && p_job.owner[i] == p_index) spill.push_back({ S.spill_at[i], i });
		std::sort(spill.begin(), spill.end(), [](const std::pair<float, int> &a, const std::pair<float, int> &b) { return a.first > b.first; });
		const float floor_m3 = 0.02f * (float)mine / std::max(1.f, (float)spill.size());
		for (const auto &e : spill) {
			if (sim_overflow_points.size() >= 48 || e.first < floor_m3) break;
			const Vector3 p(S.ox + (e.second % S.nx) * S.cell, S.b[e.second] + S.d[e.second], S.oz + (e.second / S.nx) * S.cell);
			bool near = false;
			for (int k = 0; k < sim_overflow_points.size() && !near; k++) near = Vector2(sim_overflow_points[k].x - p.x, sim_overflow_points[k].z - p.z).length() < 3.f;
			if (!near) sim_overflow_points.push_back(p);
		}
	}
	// P6: the simulated water level along the centre line (for the bank check); NaN where the centre is dry
	{
		const PackedVector3Array cl = get_centerline(1.f);
		sim_levels.resize(cl.size());
		for (int i = 0; i < cl.size(); i++) {
			const int cx = (int)std::lround((cl[i].x - S.ox) / S.cell), cz = (int)std::lround((cl[i].z - S.oz) / S.cell);
			float lv = NAN;
			if (cx >= 0 && cz >= 0 && cx < S.nx && cz < S.nz) {
				const int ci = S.idx(cx, cz);
				if (S.kind[ci] != sc::RiverSim::INACTIVE && S.d[ci] > 0.01f) lv = S.b[ci] + S.d[ci];
			}
			sim_levels.set(i, lv);
		}
	}
	sim_active = true;
	sim_signature = p_job.signatures[p_index];
	sim_stale = compute_sim_signature() != sim_signature; // the path may have been edited while it ran
	const int others = (int)p_job.members.size() - 1;
	static const char *SOLVERS[] = { " on the GPU", " on the CPU", " (simple)" };
	sim_message = String("Simulated ") + String::num_int64((int64_t)std::lround(S.time)) + " s" + SOLVERS[p_job.solver] + (S.steady() ? ", steady" : ", not yet steady (raise sim_max_time)") +
			(others > 0 ? String(", with ") + String::num_int64(others) + (others == 1 ? " other river" : " other rivers") : String()) +
			(sim_spill > 0.02f ? String(", ") + String::num_int64((int64_t)std::lround(100.f * sim_spill)) + " % overflows" : String());
	UtilityFunctions::print("TerrainPath '", get_name(), "': ", sim_message, ".");
	if (p_index == 0 && !p_job.note.is_empty()) UtilityFunctions::push_warning("TerrainPath '", get_name(), "': simulated on the CPU instead of the GPU: ", p_job.note, ".");
	compute_bank_report();
	refresh_warnings();
	update_gizmos();
	if (uses_wetness()) notify_changed(); // the wet bank line follows the simulated water
	for (TerrainArea *l : lakes_near()) l->rebuild_lake_mesh(); // its current in them
}

// ------------------------------------------------------------------ P6: reverse
void TerrainPath::reverse_path() {
	const Array before = get_curve_data();
	if (before.size() < 3) return;
	const PackedVector3Array pos = before[0], in = before[1], out = before[2];
	const int n = pos.size();
	PackedVector3Array rp, ri, ro;
	for (int i = n - 1; i >= 0; i--) {
		rp.push_back(pos[i]);
		ri.push_back(i < out.size() ? out[i] : Vector3()); // the handles swap sides
		ro.push_back(i < in.size() ? in[i] : Vector3());
	}
	Array after;
	after.push_back(rp);
	after.push_back(ri);
	after.push_back(ro);
	for (int e = 3; e < before.size(); e++) { // widths, handle types, depths, pins: reversed with their points
		const Variant v = before[e];
		if (v.get_type() == Variant::PACKED_FLOAT32_ARRAY) {
			const PackedFloat32Array a = v;
			PackedFloat32Array b;
			for (int i = a.size() - 1; i >= 0; i--) b.push_back(a[i]);
			after.push_back(b);
		} else if (v.get_type() == Variant::PACKED_INT32_ARRAY) {
			const PackedInt32Array a = v;
			PackedInt32Array b;
			for (int i = a.size() - 1; i >= 0; i--) b.push_back(a[i]);
			after.push_back(b);
		} else {
			after.push_back(v);
		}
	}
	for (int w = CURVE_DATA_BANKS; w + 1 < after.size() && w < CURVE_DATA_BANKS + BANK_COUNT; w += 2) { // seen the other way, left is right
		const Variant left = after[w];
		after[w] = after[w + 1];
		after[w + 1] = left;
	}
	set_curve_data(after);
	ScatterEditorPlugin *pl = ScatterEditorPlugin::get_singleton();
	EditorUndoRedoManager *ur = pl ? pl->get_undo_redo_manager() : nullptr;
	if (ur) {
		ur->create_action("Reverse path", UndoRedo::MERGE_DISABLE, this);
		ur->add_do_method(this, "set_curve_data", get_curve_data());
		ur->add_undo_method(this, "set_curve_data", before);
		ur->commit_action(false);
	}
}

// ------------------------------------------------------------------ P6: bank check
void TerrainPath::compute_bank_report() {
	bank.clear();
	bank_len = 0.f;
	bank_version++;
	if (mesh_type != 2 || !is_inside_tree() || !get_enabled()) return;
	TerrainScatter *ts = get_scatter();
	if (!ts) return;
	const PackedVector3Array cl = get_centerline(1.f);
	const int n = cl.size();
	if (n < 2) return;
	const std::vector<float> ws = widths_along(n);
	const bool simulated = uses_simulated_levels() && sim_levels.size() == n;
	auto H = [&](float x, float z) { return ts->get_terrain_height(Vector3(x, 0.f, z)); };
	const float reach_extra = widest_shoulder() + std::min(10.f, get_slope_reach()) + 2.f;
	const std::vector<float> dd_bank = bed_offsets_along(n); // P8 + plunge pools
	bank.resize(n);
	for (int i = 0; i < n; i++) {
		BankSample &b = bank[i];
		const Vector3 a = cl[std::max(0, i - 1)], c = cl[std::min(n - 1, i + 1)];
		Vector2 dir(c.x - a.x, c.z - a.z);
		dir = dir.length() > 1e-6f ? dir.normalized() : Vector2(0.f, 1.f);
		b.x = cl[i].x;
		b.z = cl[i].z;
		b.nx = -dir.y;
		b.nz = dir.x;
		b.hw = 0.5f * ws[i];
		const float hb = H(b.x, b.z);
		b.bed = std::isfinite(hb) ? hb : cl[i].y - get_surface_offset();
		const float sl = simulated ? (float)sim_levels[i] : NAN;
		b.level = std::isfinite(sl) ? sl : b.bed + dd_bank[i] + water_level; // a pool's extra depth doesn't lower the water
		for (int side = 0; side < 2; side++) { // the crest: the highest ground on this side, from the edge out to the reach
			const float sg = side == 0 ? 1.f : -1.f;
			float crest = -1e30f, at = b.hw;
			for (float d = std::max(0.25f, b.hw * 0.5f); d <= b.hw + reach_extra; d += 0.5f) {
				const float h = H(b.x + sg * b.nx * d, b.z + sg * b.nz * d);
				if (!std::isfinite(h)) break; // off the terrain: nothing holds the water beyond
				if (h > crest) {
					crest = h;
					at = d;
				}
			}
			b.crest[side] = crest;
			b.edge[side] = at;
		}
		if (i > 0) bank_len += Vector2(cl[i].x - cl[i - 1].x, cl[i].z - cl[i - 1].z).length();
	}
}

// The samples belonging to curve point p_index: half way to each neighbour.
static void point_span(const Ref<Curve3D> &p_c, int p_index, int p_samples, int &r_a, int &r_b) {
	const int pc = (int)p_c->get_point_count();
	const float len = (float)p_c->get_baked_length();
	auto off = [&](int i) { return i <= 0 ? 0.f : (i >= pc - 1 ? len : (float)p_c->get_closest_offset(p_c->get_point_position(i))); };
	const float here = off(p_index);
	const float lo = p_index > 0 ? 0.5f * (off(p_index - 1) + here) : 0.f;
	const float hi = p_index < pc - 1 ? 0.5f * (here + off(p_index + 1)) : len;
	const float k = len > 1e-4f ? (float)(p_samples - 1) / len : 0.f;
	r_a = std::max(0, std::min(p_samples - 1, (int)std::floor(lo * k)));
	r_b = std::max(r_a, std::min(p_samples - 1, (int)std::ceil(hi * k)));
}

bool TerrainPath::get_point_freeboard(int p_index, float &r_freeboard, int &r_side) const {
	const Ref<Curve3D> c = get_curve();
	if (bank.empty() || c.is_null() || p_index < 0 || p_index >= c->get_point_count()) return false;
	int a, b;
	point_span(c, p_index, (int)bank.size(), a, b);
	r_freeboard = 1e30f;
	r_side = 0;
	for (int i = a; i <= b; i++)
		for (int s = 0; s < 2; s++) {
			const float f = bank[i].crest[s] - bank[i].level;
			if (f < r_freeboard) {
				r_freeboard = f;
				r_side = s;
			}
		}
	return r_freeboard < 1e29f;
}

void TerrainPath::get_bank_marks(PackedVector3Array &r_red, PackedVector3Array &r_yellow) const {
	r_red.clear();
	r_yellow.clear();
	for (int i = 0; i < (int)bank.size(); i += 2) {
		const BankSample &b = bank[i];
		for (int s = 0; s < 2; s++) {
			const float f = b.crest[s] - b.level;
			if (f >= 0.15f) continue;
			const float sg = s == 0 ? 1.f : -1.f;
			const Vector3 p(b.x + sg * b.nx * b.edge[s], std::max(b.level, b.crest[s]), b.z + sg * b.nz * b.edge[s]);
			(f < 0.f ? r_red : r_yellow).push_back(p);
		}
	}
}

float TerrainPath::suggest_widen(int p_index) const {
	if (!uses_simulated_levels()) return 0.f; // fixed-level water sits water_level above the bed however wide it is
	const Ref<Curve3D> c = get_curve();
	if (bank.empty() || c.is_null() || p_index < 0 || p_index >= c->get_point_count()) return 0.f;
	int a, b;
	point_span(c, p_index, (int)bank.size(), a, b);
	float widen = 0.f;
	for (int i = a; i <= b; i++) {
		const BankSample &s = bank[i];
		const float f = std::min(s.crest[0], s.crest[1]) - s.level;
		if (f >= 0.15f) continue;
		// Manning: discharge ~ width x depth^(5/3), so for the same water a channel W wide and d deep needs
		// W x (d / d')^(5/3) to run d' deep. Lower the water by what it lacks to sit 15 cm under the banks.
		const float d = std::max(0.05f, s.level - s.bed);
		const float target = std::max(0.35f * d, d - (0.15f - f));
		const float w = 2.f * s.hw;
		widen = std::max(widen, std::min(4.f * w, w * (std::pow(d / target, 5.f / 3.f) - 1.f)));
	}
	return std::ceil(widen * 10.f) / 10.f; // 10 cm steps
}

float TerrainPath::suggest_water_level() const {
	if (bank.empty()) return NAN;
	float lowest = 1e30f; // the smallest bank height over the bed
	for (const BankSample &s : bank) lowest = std::min(lowest, std::min(s.crest[0], s.crest[1]) - s.bed);
	return lowest < 1e29f ? std::max(0.f, lowest - 0.1f) : NAN;
}

void TerrainPath::clear_simulation() {
	cancel_simulation();
	last_job.reset();
	if (!sim_active) return;
	const Dictionary before = sim_snapshot(); // P6: undoable
	sim_active = false;
	sim_in_master = false;
	sim_stale = false;
	sim_overflow_points.clear();
	sim_levels.clear();
	sim_message = String();
	refresh_warnings();
	rebuild_surface_mesh(); // back to the fixed-level water
	commit_sim_change("Clear river simulation", before);
	if (uses_wetness()) notify_changed(); // the wet bank line follows the fixed-level water again
}

// The water surface from a simulation: a grid over the wet cells and one ring around them (at the neighbours' level,
// so the edge tucks under the bank), with the simulated flow, speed, steepness and foam per vertex for the shader.
// A simulated grid with what the river network says about its cells, and the surface made from it.
struct TerrainPath::SimGrid {
	const sc::RiverSim &S;
	const std::vector<int> &owner, &mesh_owner, &sample;
	const std::vector<float> &outside, &path_level, &along;
};
struct TerrainPath::SimField {
	std::vector<uint8_t> wet, inset; // inset: 1 water, 2 the ring around it (under the bank), 3 inside an obstacle
	std::vector<float> surf, fu, fv, foam;
	std::vector<float> agit; // how agitated the water is right here, 0..1 (shear, converging flow, above critical, drops)
	std::vector<float> age; // s since the carried foam was made (sc::foam_age; 0 without the solver's foam): the shader's lifetime
};

// r_level: the rivers' own level along their lines; worked out from this grid when empty.
void TerrainPath::sim_field(const SimGrid &A, const std::vector<int> &p_samples, std::vector<std::vector<float>> &r_level, SimField &F) const {
	const sc::RiverSim &S = A.S;
	const int nx = S.nx, nz = S.nz, n = nx * nz;
	std::vector<uint8_t> &wet = F.wet, &inset = F.inset;
	wet.assign(n, 0);
	inset.assign(n, 0);
	auto in = [&](int x, int z) { return x >= 0 && z >= 0 && x < nx && z < nz; };
	// How steeply the bed drops in the direction the water flows (rise over run, >= 0): a fall's lip and face, a chute.
	// Along the flow, not to any neighbour: the bank walls beside the water are steep too, and counting them raised a
	// rim of "fall" water all along the banks (a toothed edge on every diagonal stretch).
	auto bed_at = [&](float fx, float fz, float fallback) { // bilinear, cell units
		const int x0 = (int)std::floor(fx), z0 = (int)std::floor(fz);
		const float tx = fx - (float)x0, tz = fz - (float)z0;
		float s = 0.f, w = 0.f;
		for (int k = 0; k < 4; k++) {
			const int xx = x0 + (k & 1), zz = z0 + (k >> 1);
			if (!in(xx, zz)) continue;
			const float b = S.b[S.idx(xx, zz)];
			if (b < -1.0e3f) continue;
			const float wk = ((k & 1) ? tx : 1.f - tx) * ((k >> 1) ? tz : 1.f - tz);
			s += b * wk;
			w += wk;
		}
		return w > 1e-4f ? s / w : fallback;
	};
	std::vector<float> drop(n, 0.f);
	for (int i : S.cells) {
		const float sp = std::sqrt(S.u[i] * S.u[i] + S.v[i] * S.v[i]);
		if (S.d[i] <= 0.004f || sp < 0.05f || S.b[i] < -1.0e3f) continue;
		const int x = i % nx, z = i / nx;
		const float down = bed_at((float)x + S.u[i] / sp, (float)z + S.v[i] / sp, S.b[i]);
		drop[i] = std::max(0.f, (S.b[i] - down) / S.cell);
	}
	// a fall's sheet can be thin (it's shown at least MIN_SHOWN deep), but the film beside it is not drawn as a fall;
	// thin water anywhere else is creeping up a bank, which would draw the bank's stair-stepped grid outline
	for (int i : S.cells)
		if (S.d[i] > 0.025f || (S.d[i] > 0.012f && drop[i] > 0.25f)) wet[i] = 1;
	// Each river's own level along its line: the mean over the deep part of its channel, weighted by depth, a little
	// smoothed (not over a drop). Water that stands above it at the side is a film on the bank (splashes, what laps up and
	// runs back): it isn't drawn, and nothing is drawn higher than it, so the shore is where that level meets the ground.
	std::vector<std::vector<float>> &level = r_level;
	const bool have_level = !level.empty();
	level.resize(p_samples.size());
	for (size_t k = 0; k < level.size() && !have_level; k++) {
		const int ns = p_samples[k];
		std::vector<double> sum(ns, 0.0), w(ns, 0.0);
		for (int i : S.cells) {
			const int q = A.owner[i] == (int)k ? A.sample[i] : -1;
			if (q < 0 || q >= ns || A.outside[i] > 0.f || S.d[i] < 0.03f) continue;
			const double wt = (double)S.d[i] * S.d[i];
			sum[q] += wt * (S.b[i] + S.d[i]);
			w[q] += wt;
		}
		level[k].assign(ns, NAN);
		for (int q = 0; q < ns; q++)
			if (w[q] > 0.0) level[k][q] = (float)(sum[q] / w[q]);
		for (int q = 1; q < ns; q++) // a dry stretch takes the level before it
			if (!std::isfinite(level[k][q])) level[k][q] = level[k][q - 1];
		const std::vector<float> raw = level[k];
		for (int q = 0; q < ns; q++) {
			float s = 0.f;
			int c = 0;
			for (int j = std::max(0, q - 2); j <= std::min(ns - 1, q + 2); j++)
				if (std::isfinite(raw[j]) && std::fabs(raw[j] - raw[q]) < 0.5f) {
					s += raw[j];
					c++;
				}
			if (c > 0) level[k][q] = s / (float)c;
		}
	}
	if (sim_remove_outside > 0.f) { // only the water within this far of the channel
		const float keep = (1.f - std::min(1.f, sim_remove_outside)) * (shoulder_width + std::max(0.f, sim_corridor)) + 0.5f * S.cell;
		for (int i : S.cells)
			if (A.outside[i] > keep) wet[i] = 0;
	}
	auto level_at = [&](int i) { // between the samples on either side of the cell (A.along): no 1 m steps
		if (!sim_limit_climb) return 1e30f;
		const int k = A.owner[i], q = A.sample[i];
		if (k < 0 || q < 0 || q >= (int)level[k].size() || !std::isfinite(level[k][q])) return 1e30f;
		const std::vector<float> &l = level[k];
		const float al = i < (int)A.along.size() && A.along[i] >= 0.f ? A.along[i] : (float)q;
		const int a0 = std::min((int)l.size() - 1, std::max(0, (int)std::floor(al))), a1 = std::min((int)l.size() - 1, a0 + 1);
		if (!std::isfinite(l[a0]) || !std::isfinite(l[a1])) return l[q];
		return l[a0] + (l[a1] - l[a0]) * std::min(1.f, std::max(0.f, al - (float)a0));
	};
	// what a bend or a rock may raise the water over the level beside it: a hand's breadth, plus the river's own fall within
	// the 1 m between samples
	auto lap_at = [&](int i) {
		const int k = A.owner[i], q = A.sample[i];
		if (k < 0 || q < 0) return 0.15f;
		const std::vector<float> &l = level[k];
		const float a = l[std::max(0, q - 1)], b = l[std::min((int)l.size() - 1, q + 1)];
		return 0.15f + (std::isfinite(a) && std::isfinite(b) ? 0.3f * std::fabs(a - b) : 0.f);
	};
	for (int i : S.cells) {
		if (!wet[i]) continue;
		const float out = A.outside[i], lv = level_at(i);
		if (S.b[i] > lv + lap_at(i) - 0.13f) wet[i] = 0; // up the bank
		else if (out > 0.f && S.d[i] < 0.12f) wet[i] = 0; // a film beside the channel
		else if (out > -0.25f * S.cell && S.b[i] + S.d[i] > lv + 0.5f) wet[i] = 0;
	}
	// surface: thin sheets (rapids) lifted to at least MIN_SHOWN above the ground, so the water and the terrain don't
	// flicker through each other; then smoothed twice over the wet 3x3 (the grid's steps would show), never below that
	const float MIN_SHOWN = 0.06f;
	std::vector<float> &surf = F.surf, &fu = F.fu, &fv = F.fv;
	std::vector<float> tmp(n, 0.f);
	for (auto *q : { &surf, &fu, &fv }) q->assign(n, 0.f);
	for (int i : S.cells)
		if (wet[i]) {
			surf[i] = std::min(S.b[i] + std::max(S.d[i], MIN_SHOWN), level_at(i) + lap_at(i));
			if (sim_match_path_height > 0.f && A.sample[i] >= 0 && drop[i] < 0.5f) { // toward the path's own level
				const float to = A.path_level[i];
				if (std::isfinite(to)) surf[i] = std::max(S.b[i] + 0.5f * MIN_SHOWN, surf[i] + (to - surf[i]) * std::min(1.f, sim_match_path_height));
			}
			fu[i] = S.u[i];
			fv[i] = S.v[i];
			inset[i] = 1;
		}
	{ // the flow once over the wet 3x3: the shader moves its waves and foam along it, so cell-to-cell jitter would show
		std::vector<float> su(n, 0.f), sv(n, 0.f);
		for (int i : S.cells) {
			if (!wet[i]) continue;
			const int x = i % nx, z = i / nx;
			float a = 0.f, b = 0.f;
			int c = 0;
			for (int dz = -1; dz <= 1; dz++)
				for (int dx = -1; dx <= 1; dx++) {
					if (!in(x + dx, z + dz) || !wet[S.idx(x + dx, z + dz)]) continue;
					a += S.u[S.idx(x + dx, z + dz)];
					b += S.v[S.idx(x + dx, z + dz)];
					c++;
				}
			su[i] = a / (float)c;
			sv[i] = b / (float)c;
		}
		fu.swap(su);
		fv.swap(sv);
	}
	const float cutoff = sim_smoothing_cutoff > 0.f ? sim_smoothing_cutoff : 1e30f; // (set: a lip isn't smoothed into its pool)
	// The same smoothing in metres at every quality: sim_smoothing_width passes on 1 m cells. A pass of the 3x3 blurs about
	// a cell, so finer cells (Normal, High) take (1 m / cell)^2 times as many, or the surface would stay rougher there than
	// on Draft.
	const float per = 1.f / std::max(0.05f, S.cell);
	const int passes = std::min(400, (int)std::lround((float)std::max(0, std::min(20, sim_smoothing_width)) * per * per));
	for (int pass = 0; pass < passes; pass++) {
		for (int z = 0; z < nz; z++)
			for (int x = 0; x < nx; x++) {
				const int i = S.idx(x, z);
				if (!wet[i]) continue;
				float s = 0.f;
				int c = 0;
				for (int dz = -1; dz <= 1; dz++)
					for (int dx = -1; dx <= 1; dx++) {
						if (!in(x + dx, z + dz)) continue;
						const int j = S.idx(x + dx, z + dz);
						if (!wet[j] || std::fabs(surf[j] - surf[i]) > cutoff) continue;
						s += surf[j];
						c++;
					}
				// never below the ground (a smoothed fall would sink into its steps), and a fall never thinner than before
				tmp[i] = std::max(s / (float)c, S.b[i] + (S.d[i] < 0.1f ? 0.01f : 0.5f * MIN_SHOWN));
			}
		for (int i : S.cells)
			if (wet[i]) surf[i] = std::min(tmp[i], level_at(i) + lap_at(i));
	}
	for (int z = 0; z < nz; z++) // the ring: dry neighbours take the mean flow of their wet neighbours, and a level just
		// under their own ground, so the water surface dips into the bank and the shoreline is where it meets the terrain
		for (int x = 0; x < nx; x++) {
			const int i = S.idx(x, z);
			if (wet[i]) continue;
			float s = 0.f, su = 0.f, sv = 0.f;
			int c = 0;
			for (int dz = -1; dz <= 1; dz++)
				for (int dx = -1; dx <= 1; dx++) {
					if (!in(x + dx, z + dz)) continue;
					const int j = S.idx(x + dx, z + dz);
					if (!wet[j]) continue;
					s += surf[j];
					su += fu[j];
					sv += fv[j];
					c++;
				}
			if (c == 0) continue;
			const float level = s / (float)c;
			surf[i] = S.b[i] > -1.0e3f ? std::min(level, S.b[i] - 0.15f) : level - 0.3f; // (off the terrain: just below the water)
			fu[i] = su / (float)c;
			fv[i] = sv / (float)c;
			inset[i] = 2;
		}
	// The water goes on through obstacles (bridge legs, rocks), which hide it. An obstacle covers whole cells, up to half a
	// cell beyond its surface, and the water used to stop one cell into it: a visible gap all around a thin leg. Now every
	// obstacle cell that isn't under water is part of the surface (inset 3), at the level of the water around it, filled in
	// ring by ring from the water's edge. The flow itself still goes around the obstacle.
	if (S.obstacle.size() == (size_t)n) {
		std::vector<int> wave;
		for (int i = 0; i < n; i++)
			if (S.obstacle[i] && !wet[i] && inset[i] == 2) {
				float s = 0.f;
				int c = 0;
				const int x = i % nx, z = i / nx;
				for (int dz = -1; dz <= 1; dz++)
					for (int dx = -1; dx <= 1; dx++)
						if (in(x + dx, z + dz) && wet[S.idx(x + dx, z + dz)]) {
							s += surf[S.idx(x + dx, z + dz)];
							c++;
						}
				if (c > 0) surf[i] = s / (float)c; // level with the water, not dipped under "the bank"
				inset[i] = 3;
				wave.push_back(i);
			}
		while (!wave.empty()) {
			std::vector<int> next;
			for (int i : wave) {
				const int x = i % nx, z = i / nx;
				const int nb[4][2] = { { 1, 0 }, { -1, 0 }, { 0, 1 }, { 0, -1 } };
				for (const auto &o : nb) {
					if (!in(x + o[0], z + o[1])) continue;
					const int j = S.idx(x + o[0], z + o[1]);
					if (!S.obstacle[j] || wet[j] || inset[j]) continue;
					float s = 0.f, su = 0.f, sv = 0.f;
					int c = 0;
					for (int dz = -1; dz <= 1; dz++)
						for (int dx = -1; dx <= 1; dx++) {
							const int xx = x + o[0] + dx, zz = z + o[1] + dz;
							if (!in(xx, zz)) continue;
							const int k = S.idx(xx, zz);
							if (inset[k] != 1 && inset[k] != 3) continue;
							s += surf[k];
							su += fu[k];
							sv += fv[k];
							c++;
						}
					surf[j] = s / (float)c;
					fu[j] = su / (float)c;
					fv[j] = sv / (float)c;
					inset[j] = 3;
					next.push_back(j);
				}
			}
			wave.swap(next);
		}
	}
	// foam per cell: whitewater where the flow nears critical (Froude number about 1: over lips, down chutes and falls),
	// not wherever it's fast (a deep river runs fast and smooth); eddies add a little where the water moves. Faded out
	// in water only a few cm deep (the edges: there the shader's shoreline foam takes over), then smoothed over the
	// 3x3, so it comes in patches rather than cell by cell.
	std::vector<float> &foam_c = F.foam;
	foam_c.assign(n, 0.f);
	{
		auto vel = [&](int i, int xx, int zz, bool p_u) {
			if (!in(xx, zz)) return p_u ? fu[i] : fv[i];
			const int j = S.idx(xx, zz);
			return inset[j] ? (p_u ? fu[j] : fv[j]) : (p_u ? fu[i] : fv[i]);
		};
		std::vector<float> raw(n, 0.f);
		std::vector<float> &agit = F.agit, &age = F.age;
		agit.assign(n, 0.f);
		age.assign(n, 0.f);
		for (int i : S.cells) {
			if (!wet[i]) continue;
			const int x = i % nx, z = i / nx;
			const float sp = std::sqrt(fu[i] * fu[i] + fv[i] * fv[i]);
			const float dudx = (vel(i, x + 1, z, true) - vel(i, x - 1, z, true)) / (2.f * S.cell), dvdz = (vel(i, x, z + 1, false) - vel(i, x, z - 1, false)) / (2.f * S.cell);
			const float curl = (vel(i, x + 1, z, false) - vel(i, x - 1, z, false)) / (2.f * S.cell) - (vel(i, x, z + 1, true) - vel(i, x, z - 1, true)) / (2.f * S.cell);
			const float div = dudx + dvdz; // < 0: the flow converges (it piles up and breaks: hydraulic jumps, seams)
			const float fr = sp / std::sqrt(9.81f * std::max(0.02f, S.d[i]));
			const float moving = std::min(1.f, std::max(0.f, sp - 0.3f));
			const float deep = std::min(1.f, std::max(0.f, (S.d[i] - 0.03f) / 0.12f)) + std::min(1.f, drop[i]); // a fall's sheet is thin but white
			// Foam whitens where the water itself is torn up, at this very place: flow above critical (standing waves,
			// chutes), converging flow (a jump, where two currents meet), strong shear (eddy lines beside fast water) and
			// drops. Not the overall stretch of a rapid: the shader puts this whitewater on the faces of its waves.
			const float a = 0.9f * sc::smoothstep(0.85f, 1.6f, fr) + 0.8f * sc::smoothstep(0.15f, 1.2f, -div) * moving + 0.45f * sc::smoothstep(0.6f, 3.f, std::fabs(curl)) * moving + 0.8f * std::min(1.f, drop[i]);
			agit[i] = std::min(1.f, deep) * std::min(1.f, a);
			if (!S.foam.empty()) { // carried by the flow: whitewater where it broke and downstream of it
				raw[i] = std::min(1.f, deep) * std::min(1.f, 1.2f * S.foam[i]);
				age[i] = sc::foam_age(S.foam[i]);
				continue;
			}
			raw[i] = std::min(1.f, deep) * std::min(1.f, std::max(0.f, (fr - 0.8f) / 0.5f) + std::min(0.35f, std::fabs(curl) * 0.15f) * moving);
		}
		// as it is per vertex (no 3x3 blur: the mesh interpolates between vertices anyway, and the blur spread every patch of
		// whitewater a cell wider than where the water broke); the ring under the banks takes its wet neighbours' mean
		for (int i = 0; i < n; i++) {
			if (!inset[i]) continue;
			if (wet[i]) {
				foam_c[i] = raw[i];
				continue;
			}
			const int x = i % nx, z = i / nx;
			float s = 0.f, sa = 0.f, sg = 0.f;
			int c = 0;
			for (int dz = -1; dz <= 1; dz++)
				for (int dx = -1; dx <= 1; dx++) {
					if (!in(x + dx, z + dz) || !wet[S.idx(x + dx, z + dz)]) continue;
					s += raw[S.idx(x + dx, z + dz)];
					sa += agit[S.idx(x + dx, z + dz)];
					sg += age[S.idx(x + dx, z + dz)];
					c++;
				}
			foam_c[i] = c > 0 ? s / (float)c : 0.f;
			agit[i] = c > 0 ? sa / (float)c : 0.f;
			age[i] = c > 0 ? sg / (float)c : 0.f;
		}
	}
	{ // where falling water lands it churns the pool: whitewater spreads about 5 m over the flat water from the foot of a fall
		std::vector<float> churn(n, 0.f), next;
		for (int i : S.cells)
			if (wet[i] && drop[i] > 0.6f && !S.foam.empty()) churn[i] = std::min(1.f, 1.3f * S.foam[i] * std::min(1.f, (drop[i] - 0.4f) / 0.6f));
		const int reach = std::max(1, (int)std::lround(5.f / S.cell));
		for (int k = 0; k < reach; k++) {
			next = churn;
			for (int i : S.cells) {
				if (!wet[i]) continue;
				const int x = i % nx, z = i / nx;
				for (int q = 0; q < 8; q++) {
					static const int DX[] = { -1, 1, 0, 0, -1, 1, -1, 1 }, DZ[] = { 0, 0, -1, 1, -1, -1, 1, 1 };
					if (!in(x + DX[q], z + DZ[q])) continue;
					const int j = S.idx(x + DX[q], z + DZ[q]);
					if (wet[j]) next[i] = std::max(next[i], churn[j] - (q < 4 ? 1.f : 1.414f) / (float)reach);
				}
			}
			churn.swap(next);
		}
		for (int i : S.cells)
			if (wet[i] && churn[i] * 1.15f > foam_c[i]) {
				foam_c[i] = std::min(1.f, churn[i] * 1.15f);
				F.age[i] = 0.f; // the pool under a fall is churned up right now (its own 5 m reach): not faded by the lifetime
			}
	}
}

void TerrainPath::build_sim_mesh(const SimJob &p_job, int p_me) {
	ensure_mesh_node();
	const sc::RiverSim &C = p_job.sim;
	const SimGrid main_grid = { C, p_job.owner, p_job.mesh_owner, p_job.sample, p_job.outside, p_job.path_level, p_job.along };
	std::vector<std::vector<float>> level;
	SimField main_field;
	sim_field(main_grid, p_job.samples, level, main_field);
	Ref<SurfaceTool> st;
	st.instantiate();
	st->begin(Mesh::PRIMITIVE_TRIANGLES);
	st->set_custom_format(0, SurfaceTool::CUSTOM_RGBA_FLOAT); // flow x, flow z, -speed (absolute), steepness
	st->set_custom_format(1, SurfaceTool::CUSTOM_RGBA_FLOAT); // foam, depth
	const float uvs = std::max(0.01f, uv_scale);
	int count = 0;
	// one grid into the mesh. p_skip: coarse quads that a finer grid replaces
	auto build = [&](const SimGrid &A, const SimField &F, const std::function<bool(int, int)> &p_skip) {
		const sc::RiverSim &S = A.S;
		const int nx = S.nx, nz = S.nz, n = nx * nz;
		const std::vector<uint8_t> &wet = F.wet, &inset = F.inset;
		const std::vector<float> &surf = F.surf, &fu = F.fu, &fv = F.fv, &foam_c = F.foam;
		auto in = [&](int x, int z) { return x >= 0 && z >= 0 && x < nx && z < nz; };
		// the quads to build: at least one wet corner, and (in a shared simulation) this river owns its first wet corner,
		// so where two rivers meet every quad is built exactly once and both meshes use the same heights: no seam
		std::vector<int> quads; // index of the quad's (x, z) corner
		std::vector<uint8_t> used(n, 0);
		for (int z = 0; z + 1 < nz; z++)
			for (int x = 0; x + 1 < nx; x++) {
				const int c4[4] = { S.idx(x, z), S.idx(x + 1, z), S.idx(x, z + 1), S.idx(x + 1, z + 1) };
				if (!inset[c4[0]] || !inset[c4[1]] || !inset[c4[2]] || !inset[c4[3]]) continue;
				int first_wet = -1;
				bool in_obstacle = true; // every corner inside an obstacle (inset 3): the surface goes on under it
				for (int k = 0; k < 4; k++) {
					if (inset[c4[k]] == 1 && first_wet < 0) first_wet = c4[k];
					in_obstacle = in_obstacle && inset[c4[k]] == 3;
				}
				if (first_wet < 0 && !in_obstacle) continue; // ring cells only: it would float over dry ground
				if (A.mesh_owner[first_wet >= 0 ? first_wet : c4[0]] != p_me || (p_skip && p_skip(x, z))) continue;
				quads.push_back(c4[0]);
				for (int k = 0; k < 4; k++) used[c4[k]] = 1;
			}
		std::vector<int> vi(n, -1);
		for (int z = 0; z < nz; z++)
			for (int x = 0; x < nx; x++) {
				const int i = S.idx(x, z);
				if (!used[i]) continue;
				const float wx = S.ox + x * S.cell, wz = S.oz + z * S.cell;
				// the surface's slope from the wet vertices only: the ring dips under the bank, and counting it made every
				// edge vertex look steep (rapids foam and tilted normals all along the shore); the ring itself lies flat
				auto sat = [&](int xx, int zz, float fb) { return in(xx, zz) && wet[S.idx(xx, zz)] ? surf[S.idx(xx, zz)] : fb; };
				float gx = 0.f, gz = 0.f;
				if (wet[i]) {
					gx = (sat(x + 1, z, surf[i]) - sat(x - 1, z, surf[i])) / (2.f * S.cell);
					gz = (sat(x, z + 1, surf[i]) - sat(x, z - 1, surf[i])) / (2.f * S.cell);
				}
				const float steep = std::min(1.f, std::sqrt(gx * gx + gz * gz));
				float sp = std::sqrt(fu[i] * fu[i] + fv[i] * fv[i]);
				// F6: on a steep drop the water falls (the solver's water only slides): up the current to the lip of the
				// step this vertex is on (surface steeper than 27 deg, at most 1.5 m back: a longer steep run is a chute,
				// where the water slides and the bed holds it back), and the speed it gains falling from there
				if (wet[i] && sp > 0.05f) {
					float px = (float)x, pz = (float)z, ux = fu[i] / sp, uz = fv[i] / sp;
					int lip = i, run = 0;
					const int reach = std::max(1, (int)std::lround(1.5f / S.cell));
					for (int k = 0; k < reach; k++) {
						px -= ux;
						pz -= uz;
						const int xx = (int)std::lround(px), zz = (int)std::lround(pz);
						if (!in(xx, zz)) break;
						const int j = S.idx(xx, zz);
						if (j == lip) continue;
						if (!wet[j] || (surf[j] - surf[lip]) < 0.5f * S.cell) break; // not steep any more: lip is the top
						lip = j;
						run = k + 1;
						const float sj = std::sqrt(fu[j] * fu[j] + fv[j] * fv[j]);
						if (sj > 0.05f) {
							ux = fu[j] / sj;
							uz = fv[j] / sj;
						}
					}
					if (run > 0) {
						const float drop = surf[lip] - surf[i];
						sp = sc::fall_speed(sp, std::sqrt(fu[lip] * fu[lip] + fv[lip] * fv[lip]), drop, drop / (run * S.cell));
					}
				}
				const float foam = foam_c[i];
				const float agitated = i < (int)F.agit.size() ? F.agit[i] : 0.f;
				const float age = i < (int)F.age.size() ? F.age[i] : 0.f;
				st->set_uv(Vector2(wx, wz) / uvs);
				st->set_uv2(Vector2(wx, wz)); // metres, world X / Z: the flow below is in the same frame
				st->set_color(Color(1.f, 1.f, 1.f, 1.f)); // the simulation already slows the banks
				const float sp_sim = std::sqrt(fu[i] * fu[i] + fv[i] * fv[i]);
				st->set_custom(0, sp_sim > 1e-4f ? Color(fu[i] / sp_sim, fv[i] / sp_sim, -(sp + 0.001f), steep) : Color(1.f, 0.f, -0.001f, steep));
				st->set_custom(1, Color(foam, wet[i] ? S.d[i] : 0.f, agitated, age + 1.f)); // z: agitation (the shader's whitewater), w: foam age + 1 (s; 0 = before 0.10)
				// the normal from the shared surface's slope, so two rivers meeting get the same normals at the join (no seam)
				st->set_normal(Vector3(-gx, 1.f, -gz).normalized());
				st->add_vertex(Vector3(wx, surf[i], wz));
				vi[i] = count++;
			}
		for (int q : quads) {
			const int x = q % nx, z = q / nx;
			const int a = vi[S.idx(x, z)], b = vi[S.idx(x + 1, z)], c = vi[S.idx(x, z + 1)], d = vi[S.idx(x + 1, z + 1)];
			st->add_index(a); // clockwise seen from above = front face in Godot
			st->add_index(b);
			st->add_index(c);
			st->add_index(b);
			st->add_index(d);
			st->add_index(c);
		}
	};
	build(main_grid, main_field, [&](int x, int z) {
		for (const auto &p : p_job.patches)
			if (x >= p->rect.x0 && x < p->rect.x1 && z >= p->rect.z0 && z < p->rect.z1) return true;
		return false;
	});
	for (const auto &p : p_job.patches) { // the finer water around obstacles
		const sc::RiverSim &S = p->S;
		const int n = S.nx * S.nz, k = p->k;
		std::vector<int> owner(n), mesh_owner(n), sample(n);
		std::vector<float> outside(n), path_level(n), along(n);
		// the coarse grid at a fine cell, blended; NaN where a corner it needs isn't p_ok
		auto blend = [&](int x, int z, const std::function<float(int)> &p_value, const std::function<bool(int)> &p_ok) {
			const int x0 = p->rect.x0 + x / k, z0 = p->rect.z0 + z / k;
			const float tx = (float)(x % k) / k, tz = (float)(z % k) / k;
			float v = 0.f;
			for (int q = 0; q < 4; q++) {
				const float w = ((q & 1) ? tx : 1.f - tx) * ((q >> 1) ? tz : 1.f - tz);
				if (w <= 0.f) continue;
				const int c = C.idx(x0 + (q & 1), z0 + (q >> 1));
				if (!p_ok(c)) return NAN;
				v += w * p_value(c);
			}
			return v;
		};
		for (int z = 0; z < S.nz; z++)
			for (int x = 0; x < S.nx; x++) {
				const int i = S.idx(x, z), c = p->coarse[i];
				owner[i] = p_job.owner[c];
				mesh_owner[i] = p_job.mesh_owner[c];
				sample[i] = p_job.sample[c];
				const float o = blend(x, z, [&](int q) { return p_job.outside[q]; }, [&](int q) { return p_job.owner[q] >= 0; });
				outside[i] = std::isfinite(o) ? o : p_job.outside[c];
				const float l = blend(x, z, [&](int q) { return p_job.path_level[q]; }, [&](int q) { return std::isfinite(p_job.path_level[q]); });
				path_level[i] = std::isfinite(l) ? l : p_job.path_level[c];
				const bool has_along = p_job.along.size() == p_job.sample.size();
				const float al = has_along ? blend(x, z, [&](int q) { return p_job.along[q]; }, [&](int q) { return p_job.owner[q] == owner[i] && p_job.along[q] >= 0.f; }) : NAN;
				along[i] = std::isfinite(al) ? al : (has_along ? p_job.along[c] : -1.f);
			}
		const SimGrid A = { S, owner, mesh_owner, sample, outside, path_level, along };
		SimField F;
		sim_field(A, p_job.samples, level, F);
		// toward its border it turns into the coarse surface, and on the border it is that exactly: no seam
		const float reach = std::max(1.5f, 3.f * S.cell);
		for (int z = 0; z < S.nz; z++)
			for (int x = 0; x < S.nx; x++) {
				const float e = (float)std::min(std::min(x, S.nx - 1 - x), std::min(z, S.nz - 1 - z)) * S.cell;
				if (e >= reach) continue;
				const int i = S.idx(x, z);
				const bool border = e < 1e-4f;
				const SimField &M = main_field;
				const auto water = [&](int q) { return border ? M.inset[q] != 0 : M.inset[q] == 1; };
				const float h = blend(x, z, [&](int q) { return M.surf[q]; }, water);
				if (!std::isfinite(h)) continue;
				if (!border && F.inset[i] != 1) continue;
				const float w = border ? 1.f : 1.f - e / reach;
				auto mix = [&](std::vector<float> &r, const std::vector<float> &from) { r[i] += (blend(x, z, [&](int q) { return from[q]; }, water) - r[i]) * w; };
				mix(F.surf, M.surf);
				mix(F.fu, M.fu);
				mix(F.fv, M.fv);
				mix(F.foam, M.foam);
				mix(F.agit, M.agit);
				mix(F.age, M.age);
				if (border) {
					const bool deep = std::isfinite(blend(x, z, [](int) { return 0.f; }, [&](int q) { return M.inset[q] == 1; }));
					F.inset[i] = deep ? 1 : 2;
					F.wet[i] = deep ? 1 : 0;
				}
			}
		build(A, F, nullptr);
	}
	if (count == 0) {
		UtilityFunctions::push_warning("TerrainPath '", get_name(), "': the simulation left no water (is the river over the terrain, with a channel?). The water is unchanged.");
		return;
	}
	st->generate_tangents();
	Ref<ArrayMesh> m = st->commit();
	if (m.is_null() || m->get_surface_count() == 0) return;
	m->surface_set_material(0, surface_material());
	surface_mesh = m;
	show_mesh();
}

// ------------------------------------------------------------------ the live view of a running simulation
bool TerrainPath::is_live_previewing() const { return sim_job && sim_job->live; }

// The water as the simulation has it now, as a plain grid (no smoothing: it is rebuilt many times a
// second). Asks the worker for the next state once the mesh of this one is shown.
void TerrainPath::update_live_mesh() {
	if (!sim_job || !sim_job->live || sim_task < 0) return;
	const uint64_t now = Time::get_singleton()->get_ticks_usec();
	if (!sim_job->fresh.load()) {
		if (now >= live_next_usec && !sim_job->want.load()) sim_job->want.store(true);
		return;
	}
	SimJob &J = *sim_job;
	std::vector<float> d, u, v, fm;
	{
		std::lock_guard<std::mutex> lock(J.snap_mutex);
		d.swap(J.snap_d);
		u.swap(J.snap_u);
		v.swap(J.snap_v);
		fm.swap(J.snap_f);
	}
	J.fresh.store(false);
	const sc::RiverSim &S = J.sim; // (b, cells, the grid: never changed while it runs)
	const int nx = S.nx, nz = S.nz;
	if (d.size() != (size_t)nx * nz) return;
	J.vi.assign(d.size(), -1);
	auto wet = [&](int i) { return d[i] > 0.015f; };
	std::vector<int> order;
	for (int i : S.cells) { // the wet cells and one ring around them
		if (!wet(i)) continue;
		const int x = i % nx, z = i / nx;
		for (int dz = -1; dz <= 1; dz++)
			for (int dx = -1; dx <= 1; dx++) {
				if (x + dx < 0 || z + dz < 0 || x + dx >= nx || z + dz >= nz) continue;
				int &k = J.vi[S.idx(x + dx, z + dz)];
				if (k >= 0) continue;
				k = (int)order.size();
				order.push_back(S.idx(x + dx, z + dz));
			}
	}
	const int nv = (int)order.size();
	if (nv > 0) {
		PackedVector3Array vert, norm;
		PackedVector2Array uv, uv2;
		PackedColorArray col;
		PackedFloat32Array tang, c0, c1;
		PackedInt32Array index;
		vert.resize(nv);
		norm.resize(nv);
		uv.resize(nv);
		uv2.resize(nv);
		col.resize(nv);
		tang.resize(nv * 4);
		c0.resize(nv * 4);
		c1.resize(nv * 4);
		Vector3 *pv = vert.ptrw(), *pn = norm.ptrw();
		Vector2 *pu = uv.ptrw(), *pu2 = uv2.ptrw();
		Color *pc = col.ptrw();
		float *pt = tang.ptrw(), *p0 = c0.ptrw(), *p1 = c1.ptrw();
		const float uvs = std::max(0.01f, uv_scale);
		auto top = [&](int i) { return S.b[i] + std::max(d[i], 0.05f); };
		for (int k = 0; k < nv; k++) {
			const int i = order[k], x = i % nx, z = i / nx;
			const float wx = S.ox + x * S.cell, wz = S.oz + z * S.cell;
			float y, gx = 0.f, gz = 0.f, fx = u[i], fz = v[i], foam = 0.f;
			if (wet(i)) {
				y = top(i);
				auto at = [&](int xx, int zz) { return xx >= 0 && zz >= 0 && xx < nx && zz < nz && wet(S.idx(xx, zz)) ? top(S.idx(xx, zz)) : y; };
				gx = (at(x + 1, z) - at(x - 1, z)) / (2.f * S.cell);
				gz = (at(x, z + 1) - at(x, z - 1)) / (2.f * S.cell);
				const float fr = std::sqrt(fx * fx + fz * fz) / std::sqrt(9.81f * std::max(0.02f, d[i]));
				foam = fm.size() == d.size() ? std::min(1.f, fm[i]) : std::min(1.f, std::max(0.f, (fr - 0.7f) / 0.5f));
			} else { // under the bank
				float s = 0.f;
				int c = 0;
				for (int q = 0; q < 9; q++) {
					const int xx = x + q % 3 - 1, zz = z + q / 3 - 1;
					if (xx < 0 || zz < 0 || xx >= nx || zz >= nz || !wet(S.idx(xx, zz))) continue;
					s += top(S.idx(xx, zz));
					c++;
				}
				y = c > 0 ? s / (float)c : S.b[i];
				y = S.b[i] > -1.0e3f ? std::min(y, S.b[i] - 0.15f) : y - 0.3f;
			}
			const float sp = std::sqrt(fx * fx + fz * fz);
			pv[k] = Vector3(wx, y, wz);
			pn[k] = Vector3(-gx, 1.f, -gz).normalized();
			pu[k] = Vector2(wx, wz) / uvs;
			pu2[k] = Vector2(wx, wz);
			pc[k] = Color(1, 1, 1, 1);
			const float tv[4] = { 1.f, 0.f, 0.f, 1.f };
			const float v0[4] = { sp > 1e-4f ? fx / sp : 1.f, sp > 1e-4f ? fz / sp : 0.f, -(sp + 0.001f), std::min(1.f, std::sqrt(gx * gx + gz * gz)) };
			const float v1[4] = { foam, d[i], 0.f, 0.f };
			for (int q = 0; q < 4; q++) {
				pt[k * 4 + q] = tv[q];
				p0[k * 4 + q] = v0[q];
				p1[k * 4 + q] = v1[q];
			}
		}
		for (int i : order) {
			const int x = i % nx, z = i / nx;
			if (x + 1 >= nx || z + 1 >= nz) continue;
			const int c4[4] = { i, i + 1, i + nx, i + nx + 1 };
			if (J.vi[c4[1]] < 0 || J.vi[c4[2]] < 0 || J.vi[c4[3]] < 0 || !(wet(c4[0]) || wet(c4[1]) || wet(c4[2]) || wet(c4[3]))) continue;
			for (int q : { 0, 1, 2, 1, 3, 2 }) index.push_back(J.vi[c4[q]]);
		}
		if (index.size() > 0) {
			Array a;
			a.resize(Mesh::ARRAY_MAX);
			a[Mesh::ARRAY_VERTEX] = vert;
			a[Mesh::ARRAY_NORMAL] = norm;
			a[Mesh::ARRAY_TANGENT] = tang;
			a[Mesh::ARRAY_COLOR] = col;
			a[Mesh::ARRAY_TEX_UV] = uv;
			a[Mesh::ARRAY_TEX_UV2] = uv2;
			a[Mesh::ARRAY_CUSTOM0] = c0;
			a[Mesh::ARRAY_CUSTOM1] = c1;
			a[Mesh::ARRAY_INDEX] = index;
			Ref<ArrayMesh> m;
			m.instantiate();
			const uint64_t fmt = ((uint64_t)Mesh::ARRAY_CUSTOM_RGBA_FLOAT << Mesh::ARRAY_FORMAT_CUSTOM0_SHIFT) | ((uint64_t)Mesh::ARRAY_CUSTOM_RGBA_FLOAT << Mesh::ARRAY_FORMAT_CUSTOM1_SHIFT);
			m->add_surface_from_arrays(Mesh::PRIMITIVE_TRIANGLES, a, TypedArray<Array>(), Dictionary(), (BitField<Mesh::ArrayFormat>)fmt);
			m->surface_set_material(0, surface_material());
			live_mesh = m;
			for (uint64_t id : J.members)
				if (TerrainPath *p = Object::cast_to<TerrainPath>(UtilityFunctions::instance_from_id((int64_t)id)))
					if (p->is_inside_tree()) p->show_mesh();
		}
	}
	// at most 20 a second, and never more than a third of the time
	const uint64_t took = Time::get_singleton()->get_ticks_usec() - now;
	live_next_usec = now + std::max<uint64_t>(50000, 3 * took);
}

// Meshes in sim_obstacle_group (with everything under them) stand in the water: their top counts as ground, also when
// they are open shells. What the water can get under (a bridge) is left out: see core/river_obstacle.h.
void TerrainPath::for_each_obstacle(const std::function<void(const Ref<Mesh> &, const Transform3D &)> &p_do) const {
	if (String(sim_obstacle_group).is_empty() || !is_inside_tree()) return;
	std::function<void(Node *)> walk = [&](Node *p_node) {
		if (MeshInstance3D *mi = Object::cast_to<MeshInstance3D>(p_node)) {
			if (mi->is_visible_in_tree() && mi->get_mesh().is_valid()) p_do(mi->get_mesh(), mi->get_global_transform());
		} else if (MultiMeshInstance3D *mm = Object::cast_to<MultiMeshInstance3D>(p_node)) {
			const Ref<MultiMesh> m = mm->get_multimesh();
			if (m.is_valid() && m->get_mesh().is_valid() && mm->is_visible_in_tree())
				for (int k = 0; k < m->get_instance_count(); k++) p_do(m->get_mesh(), mm->get_global_transform() * m->get_instance_transform(k));
		}
		for (int k = 0; k < p_node->get_child_count(); k++) walk(p_node->get_child(k));
	};
	const TypedArray<Node> nodes = get_tree()->get_nodes_in_group(sim_obstacle_group);
	for (int k = 0; k < nodes.size(); k++)
		if (Node *nd = Object::cast_to<Node>((Object *)nodes[k])) walk(nd);
}

void TerrainPath::add_obstacles(sc::RiverSim &S, const std::vector<uint8_t> &p_need) const {
	if (String(sim_obstacle_group).is_empty() || !is_inside_tree()) return;
	const int n = S.nx * S.nz;
	std::vector<float> top(n, -1e30f);
	for_each_obstacle([&](const Ref<Mesh> &p_mesh, const Transform3D &p_xf) {
		const AABB bb = p_xf.xform(p_mesh->get_aabb());
		if (bb.position.x > S.ox + S.nx * S.cell || bb.position.z > S.oz + S.nz * S.cell || bb.position.x + bb.size.x < S.ox || bb.position.z + bb.size.z < S.oz) return;
		const PackedVector3Array f = p_mesh->get_faces();
		std::vector<float> tris;
		tris.reserve((size_t)f.size() * 3);
		for (int k = 0; k < f.size() / 3 * 3; k++) {
			const Vector3 v = p_xf.xform(f[k]);
			for (float q : { (float)v.x, (float)v.y, (float)v.z }) tris.push_back(q);
		}
		sc::add_obstacle(S, tris, top);
	});
	const int r = std::max(0, (int)std::ceil(sim_obstacle_dilation / S.cell));
	std::vector<float> raised(n, -1e30f);
	for (int i = 0; i < n; i++) {
		if (!p_need[i] || S.b[i] < -1.0e3f) continue;
		const int x = i % S.nx, z = i / S.nx;
		for (int dz = -r; dz <= r; dz++)
			for (int dx = -r; dx <= r; dx++) {
				if (x + dx < 0 || z + dz < 0 || x + dx >= S.nx || z + dz >= S.nz) continue;
				if (r > 0 && std::sqrt((float)(dx * dx + dz * dz)) * S.cell > sim_obstacle_dilation + 1e-4f) continue;
				raised[i] = std::max(raised[i], top[S.idx(x + dx, z + dz)]);
			}
	}
	S.obstacle.assign(n, 0);
	for (int i = 0; i < n; i++) {
		if (raised[i] > S.b[i]) S.obstacle[i] = 1;
		S.b[i] = std::max(S.b[i], raised[i]);
	}
}

PackedStringArray TerrainPath::_get_configuration_warnings() const {
	PackedStringArray w = TerrainArea::_get_configuration_warnings();
	if (sim_active && sim_stale) {
		w.push_back("The river simulation is out of date: the path, its settings or the terrain under it changed. Press Simulate river to update it (the old water stays until then).");
	}
	if (sim_active && sim_spill > 0.02f) {
		w.push_back(String("The simulated river overflows its channel: ") + String::num_int64((int64_t)std::lround(100.f * sim_spill)) +
				" % of the water spills out (red marks in the viewport). Deepen or widen the river, or lower sim_discharge.");
	}
	const PackedStringArray missing = missing_zones();
	if (!missing.is_empty()) w.push_back(String("No zone of this path is called '") + String("', '").join(missing) + "': what is set to it is not placed. Pick another zone, or add one with that name in Zones.");
	return w;
}

// Volume settings that mean nothing for a path are hidden (and not saved).
void TerrainPath::_validate_property(PropertyInfo &p_property) const {
	const StringName n = p_property.name;
	if (n == StringName("mode") || n == StringName("edge_falloff") || n == StringName("feather") || // 1.1: profile is shown (layers along the path)
			n == StringName("also_block_scatter") || n == StringName("affect_all_layers") || n == StringName("affected_layers") || n == StringName("shape_radius") || n == StringName("reset_shape_now")) {
		p_property.usage = PROPERTY_USAGE_NONE;
		return;
	}
	if (n == StringName("amount") || n == StringName("apply_order") || n == StringName("clip_to_outline") || n == StringName("respect_protect") ||
			n == StringName("strokes") || n == StringName("stroke_offset") || n == StringName("Fill") || String(n).begins_with("fill_")) { // E1: areas only
		p_property.usage = PROPERTY_USAGE_NONE;
		return;
	}
	if (n == StringName("closed_loop") && !can_loop()) p_property.usage = PROPERTY_USAGE_STORAGE;
	if (n == StringName("smoothing_length") || n == StringName("downhill")) {
		if (height_mode != 0) p_property.usage = PROPERTY_USAGE_STORAGE;
	}
	if (n == StringName("surface_offset") && height_mode == 1) p_property.usage = PROPERTY_USAGE_STORAGE;
	if ((n == StringName("keep_cliffs") || n == StringName("seat_low")) && (height_mode != 0 || path_mode != 1)) p_property.usage = PROPERTY_USAGE_STORAGE;
	if (String(n).begins_with("step_") && !uses_bed_steps()) p_property.usage = PROPERTY_USAGE_STORAGE; // stepped bed: its settings when on
	if (n == StringName("bed_steps") && path_mode != 1) p_property.usage = PROPERTY_USAGE_STORAGE;
	if (n == StringName("bend_asymmetry") && path_mode != 1) p_property.usage = PROPERTY_USAGE_STORAGE;
	// E1: the mesh settings that apply to the chosen mesh type only
	if (n == StringName("surface_mesh")) p_property.usage = PROPERTY_USAGE_STORAGE;
	const bool none = mesh_type == 0;
	if (none && (n == StringName("mesh_material") || n == StringName("mesh_extra_width") || n == StringName("mesh_spacing") || n == StringName("mesh_cross_segments") ||
				n == StringName("uv_scale") || n == StringName("mesh_cast_shadows") || n == StringName("rebuild_mesh_now"))) {
		p_property.usage = PROPERTY_USAGE_STORAGE;
	}
	if (n == StringName("rebuild_mesh_now") && none) p_property.usage = PROPERTY_USAGE_NONE;
	if (n == StringName("mesh_offset") && mesh_type != 1) p_property.usage = PROPERTY_USAGE_STORAGE;
	if (n == StringName("water_level") && mesh_type != 2) p_property.usage = PROPERTY_USAGE_STORAGE;
	if ((n == StringName("bank_wetness") || n == StringName("wet_band_height")) && path_mode != 1 && mesh_type != 2) p_property.usage = PROPERTY_USAGE_STORAGE;
	if (String(n).begins_with("sound_") && mesh_type != 2) p_property.usage = PROPERTY_USAGE_STORAGE; // the Sound group only for water
	// P4: the stored result is not edited by hand; the Simulation group only for water
	if (n == StringName("sim_active") || n == StringName("sim_signature") || n == StringName("sim_spill") || n == StringName("sim_overflow_points") ||
			n == StringName("sim_levels") || n == StringName("sim_in_master")) {
		p_property.usage = PROPERTY_USAGE_STORAGE;
		return;
	}
	if (String(n).begins_with("sim_") && mesh_type != 2) p_property.usage = n == StringName("sim_simulate_now") ? PROPERTY_USAGE_EDITOR : PROPERTY_USAGE_STORAGE;
	if (n == StringName("sim_cancel_now") || n == StringName("sim_clear_now") || n == StringName("sim_simulate_now")) {
		if (mesh_type != 2 && n != StringName("sim_simulate_now")) p_property.usage = PROPERTY_USAGE_NONE;
	}
	// P3: the Water group only for water; its colour values only with the Custom preset (the presets fill them)
	const String ns = String(n);
	if (ns.begins_with("water_") && ns != "water_level" && mesh_type != 2) p_property.usage = PROPERTY_USAGE_STORAGE;
	if (n == StringName("water_debug_view")) p_property.usage = mesh_type == 2 ? PROPERTY_USAGE_EDITOR : PROPERTY_USAGE_NONE; // not saved
	if ((ns.begins_with("water_absorption_") || n == StringName("water_scatter_color") || n == StringName("water_turbidity")) && water_preset != 6) {
		p_property.usage = PROPERTY_USAGE_STORAGE;
	}
	if (n == StringName("water_absorption")) p_property.usage = PROPERTY_USAGE_NONE; // replaced by the three sliders
}

#define SP_BIND(NAME, VT) \
	ClassDB::bind_method(D_METHOD("set_" #NAME, "value"), &TerrainPath::set_##NAME); \
	ClassDB::bind_method(D_METHOD("get_" #NAME), &TerrainPath::get_##NAME); \
	ADD_PROPERTY(PropertyInfo(VT, #NAME), "set_" #NAME, "get_" #NAME);
#define SP_BIND_RES(NAME) \
	ClassDB::bind_method(D_METHOD("set_" #NAME, "value"), &TerrainPath::set_##NAME); \
	ClassDB::bind_method(D_METHOD("get_" #NAME), &TerrainPath::get_##NAME); \
	ADD_PROPERTY(PropertyInfo(Variant::OBJECT, #NAME, PROPERTY_HINT_RESOURCE_TYPE, "AudioStream"), "set_" #NAME, "get_" #NAME);
#define SP_BIND_RANGE(NAME, VT, HINT) \
	ClassDB::bind_method(D_METHOD("set_" #NAME, "value"), &TerrainPath::set_##NAME); \
	ClassDB::bind_method(D_METHOD("get_" #NAME), &TerrainPath::get_##NAME); \
	ADD_PROPERTY(PropertyInfo(VT, #NAME, PROPERTY_HINT_RANGE, HINT), "set_" #NAME, "get_" #NAME);

void TerrainPath::_bind_methods() {
	ClassDB::bind_method(D_METHOD("set_path_mode", "value"), &TerrainPath::set_path_mode);
	ClassDB::bind_method(D_METHOD("get_path_mode"), &TerrainPath::get_path_mode);
	ADD_PROPERTY(PropertyInfo(Variant::INT, "path_mode", PROPERTY_HINT_ENUM, "Road,River,Custom"), "set_path_mode", "get_path_mode");
	SP_BIND(closed_loop, Variant::BOOL)
	ADD_GROUP("Cross-section", "");
	SP_BIND_RANGE(width, Variant::FLOAT, "0.1,200,0.1,or_greater,suffix:m")
	SP_BIND_RANGE(shoulder_width, Variant::FLOAT, "0,100,0.1,or_greater,suffix:m")
	SP_BIND_RANGE(depth, Variant::FLOAT, "-20,50,0.01,or_less,or_greater,suffix:m")
	ClassDB::bind_method(D_METHOD("set_bank_curve", "curve"), &TerrainPath::set_bank_curve);
	ClassDB::bind_method(D_METHOD("get_bank_curve"), &TerrainPath::get_bank_curve);
	ADD_PROPERTY(PropertyInfo(Variant::OBJECT, "bank_curve", PROPERTY_HINT_RESOURCE_TYPE, "Curve"), "set_bank_curve", "get_bank_curve");
	ClassDB::bind_method(D_METHOD("set_width_curve", "curve"), &TerrainPath::set_width_curve);
	ClassDB::bind_method(D_METHOD("get_width_curve"), &TerrainPath::get_width_curve);
	ADD_PROPERTY(PropertyInfo(Variant::OBJECT, "width_curve", PROPERTY_HINT_RESOURCE_TYPE, "Curve"), "set_width_curve", "get_width_curve");
	SP_BIND(carve, Variant::BOOL)
	ADD_GROUP("Height", "");
	ClassDB::bind_method(D_METHOD("set_height_mode", "value"), &TerrainPath::set_height_mode);
	ClassDB::bind_method(D_METHOD("get_height_mode"), &TerrainPath::get_height_mode);
	ADD_PROPERTY(PropertyInfo(Variant::INT, "height_mode", PROPERTY_HINT_ENUM, "Follow terrain smoothed,Follow curve"), "set_height_mode", "get_height_mode");
	SP_BIND_RANGE(smoothing_length, Variant::FLOAT, "0,500,0.5,or_greater,suffix:m")
	SP_BIND(downhill, Variant::BOOL)
	SP_BIND(keep_cliffs, Variant::BOOL)
	SP_BIND(seat_low, Variant::BOOL)
	ADD_GROUP("Banks", "");
	ClassDB::bind_method(D_METHOD("set_bed_shape", "value"), &TerrainPath::set_bed_shape);
	ClassDB::bind_method(D_METHOD("get_bed_shape"), &TerrainPath::get_bed_shape);
	ADD_PROPERTY(PropertyInfo(Variant::INT, "bed_shape", PROPERTY_HINT_ENUM, "Bowl,Flat"), "set_bed_shape", "get_bed_shape");
	SP_BIND_RANGE(bend_asymmetry, Variant::FLOAT, "0,1,0.01")
	SP_BIND_RANGE(max_cut, Variant::FLOAT, "0,50,0.1,or_greater,suffix:m")
	SP_BIND_RANGE(bank_angle, Variant::FLOAT, "0,89,0.5,degrees")
	SP_BIND_RANGE(steep_narrowing, Variant::FLOAT, "0,2,0.01")
	ADD_GROUP("Stepped bed", "");
	SP_BIND(bed_steps, Variant::BOOL)
	SP_BIND_RANGE(step_reach_slope, Variant::FLOAT, "0,10,0.05,or_greater,suffix:%")
	SP_BIND_RANGE(step_max_height, Variant::FLOAT, "0.05,20,0.05,or_greater,suffix:m")
	SP_BIND_RANGE(step_min_height, Variant::FLOAT, "0,5,0.01,or_greater,suffix:m")
	SP_BIND_RANGE(step_spacing, Variant::FLOAT, "0,200,0.5,or_greater,suffix:m")
	SP_BIND_RANGE(step_pool_depth, Variant::FLOAT, "0,2,0.01,or_greater")
	SP_BIND_RANGE(step_width, Variant::FLOAT, "-1,100,0.5,or_greater,suffix:m")
	ADD_GROUP("Paint", "");
	SP_BIND(center_textures, Variant::PACKED_INT32_ARRAY)
	SP_BIND(side_textures, Variant::PACKED_INT32_ARRAY)
	SP_BIND(shoulder_textures, Variant::PACKED_INT32_ARRAY)
	SP_BIND_RANGE(paint_strength, Variant::FLOAT, "0,1,0.01")
	SP_BIND_RANGE(shoulder_strength, Variant::FLOAT, "0,1,0.01")
	SP_BIND_RANGE(side_strength, Variant::FLOAT, "0,1,0.01")
	SP_BIND_RANGE(side_slope, Variant::FLOAT, "5,80,0.5,suffix:deg")
	SP_BIND_RANGE(side_width, Variant::FLOAT, "0,30,0.05,or_greater,suffix:m")
	SP_BIND_RANGE(side_noise, Variant::FLOAT, "0,1,0.01")
	SP_BIND_RANGE(side_noise_scale, Variant::FLOAT, "0.1,50,0.1,or_greater,suffix:m")
	SP_BIND_RANGE(side_height, Variant::FLOAT, "0,10,0.05,or_greater,suffix:m")
	SP_BIND_RANGE(center_falloff, Variant::FLOAT, "0,20,0.05,or_greater,suffix:m")
	SP_BIND_RANGE(edge_noise, Variant::FLOAT, "0,5,0.01,or_greater,suffix:m")
	SP_BIND_RANGE(edge_noise_scale, Variant::FLOAT, "0.1,50,0.1,or_greater,suffix:m")
	SP_BIND_RANGE(blend_noise, Variant::FLOAT, "0,1,0.01")
	SP_BIND_RANGE(mix_scale, Variant::FLOAT, "0.1,50,0.1,or_greater,suffix:m")
	SP_BIND_RANGE(bank_wetness, Variant::FLOAT, "0,1,0.01")
	SP_BIND_RANGE(wet_band_height, Variant::FLOAT, "0,5,0.01,or_greater,suffix:m")
	ADD_GROUP("Scatter", "");
	SP_BIND_RANGE(clearance, Variant::FLOAT, "0,50,0.1,or_greater,suffix:m")
	SP_BIND_RANGE(edge_density, Variant::FLOAT, "0,1,0.01")
	SP_BIND_RANGE(edge_scale, Variant::FLOAT, "0,1,0.01")
	ClassDB::bind_method(D_METHOD("set_layer_rules", "rules"), &TerrainPath::set_layer_rules);
	ClassDB::bind_method(D_METHOD("get_layer_rules"), &TerrainPath::get_layer_rules);
	ADD_PROPERTY(PropertyInfo(Variant::ARRAY, "layer_rules", PROPERTY_HINT_TYPE_STRING, String::num_int64(Variant::OBJECT) + "/" + String::num_int64(PROPERTY_HINT_RESOURCE_TYPE) + ":ScatterPathRule"), "set_layer_rules", "get_layer_rules");
	ClassDB::bind_method(D_METHOD("get_path_layer_choices"), &TerrainPath::get_path_layer_choices);
	ADD_GROUP("Zones", "");
	ClassDB::bind_method(D_METHOD("set_zones", "zones"), &TerrainPath::set_zones);
	ClassDB::bind_method(D_METHOD("get_zones"), &TerrainPath::get_zones);
	ADD_PROPERTY(PropertyInfo(Variant::ARRAY, "zones", PROPERTY_HINT_TYPE_STRING, String::num_int64(Variant::OBJECT) + "/" + String::num_int64(PROPERTY_HINT_RESOURCE_TYPE) + ":ScatterPathZone"), "set_zones", "get_zones");
	ClassDB::bind_method(D_METHOD("get_zone_names"), &TerrainPath::get_zone_names);
	ClassDB::bind_method(D_METHOD("get_zone_spans", "zone", "side"), &TerrainPath::get_zone_spans, DEFVAL(3));
	ClassDB::bind_method(D_METHOD("is_in_zone", "zone", "global_position"), &TerrainPath::is_in_zone);
	ClassDB::bind_method(D_METHOD("get_zones_at", "global_position"), &TerrainPath::get_zones_at);
	ClassDB::bind_method(D_METHOD("refresh_zones"), &TerrainPath::refresh_zones);
	ADD_GROUP("Meshes along the path", "");
	ClassDB::bind_method(D_METHOD("set_path_meshes", "meshes"), &TerrainPath::set_path_meshes);
	ClassDB::bind_method(D_METHOD("get_path_meshes"), &TerrainPath::get_path_meshes);
	ADD_PROPERTY(PropertyInfo(Variant::ARRAY, "path_meshes", PROPERTY_HINT_TYPE_STRING, String::num_int64(Variant::OBJECT) + "/" + String::num_int64(PROPERTY_HINT_RESOURCE_TYPE) + ":ScatterPathMesh"), "set_path_meshes", "get_path_meshes");
	ClassDB::bind_method(D_METHOD("set_path_mesh_data", "data"), &TerrainPath::set_path_mesh_data);
	ClassDB::bind_method(D_METHOD("get_path_mesh_data"), &TerrainPath::get_path_mesh_data);
	ADD_PROPERTY(PropertyInfo(Variant::OBJECT, "path_mesh_data", PROPERTY_HINT_RESOURCE_TYPE, "ScatterPathMeshData", PROPERTY_USAGE_STORAGE), "set_path_mesh_data", "get_path_mesh_data");
	ClassDB::bind_method(D_METHOD("preview_path_meshes"), &TerrainPath::preview_path_meshes);
	ClassDB::bind_method(D_METHOD("rebuild_path_meshes"), &TerrainPath::rebuild_path_meshes);
	ClassDB::bind_method(D_METHOD("get_path_mesh_stats"), &TerrainPath::get_path_mesh_stats);
	ADD_GROUP("Curling", "");
	SP_BIND_RANGE(curl_1_amount, Variant::FLOAT, "0,30,0.1,or_greater,suffix:m")
	SP_BIND_RANGE(curl_1_tiling, Variant::FLOAT, "1,500,0.5,or_greater,suffix:m")
	SP_BIND_RANGE(curl_2_amount, Variant::FLOAT, "0,30,0.1,or_greater,suffix:m")
	SP_BIND_RANGE(curl_2_tiling, Variant::FLOAT, "1,500,0.5,or_greater,suffix:m")
	ADD_GROUP("", "");
	// One value per curve point: edited in Path tools and the viewport, saved but not listed in the inspector.
	ClassDB::bind_method(D_METHOD("set_point_width_offsets", "value"), &TerrainPath::set_point_width_offsets);
	ClassDB::bind_method(D_METHOD("get_point_width_offsets"), &TerrainPath::get_point_width_offsets);
	ADD_PROPERTY(PropertyInfo(Variant::PACKED_FLOAT32_ARRAY, "point_width_offsets", PROPERTY_HINT_NONE, "", PROPERTY_USAGE_STORAGE), "set_point_width_offsets", "get_point_width_offsets");
	ClassDB::bind_method(D_METHOD("set_point_depth_offsets", "value"), &TerrainPath::set_point_depth_offsets);
	ClassDB::bind_method(D_METHOD("get_point_depth_offsets"), &TerrainPath::get_point_depth_offsets);
	ADD_PROPERTY(PropertyInfo(Variant::PACKED_FLOAT32_ARRAY, "point_depth_offsets", PROPERTY_HINT_NONE, "", PROPERTY_USAGE_STORAGE), "set_point_depth_offsets", "get_point_depth_offsets");
	ClassDB::bind_method(D_METHOD("get_point_depth_offset", "index"), &TerrainPath::get_point_depth_offset);
	ClassDB::bind_method(D_METHOD("set_point_depth_offset", "index", "offset"), &TerrainPath::set_point_depth_offset);
#define SP_BIND_POINT_BANKS(NAME) \
	ClassDB::bind_method(D_METHOD("set_" #NAME, "value"), &TerrainPath::set_##NAME); \
	ClassDB::bind_method(D_METHOD("get_" #NAME), &TerrainPath::get_##NAME); \
	ADD_PROPERTY(PropertyInfo(Variant::PACKED_FLOAT32_ARRAY, #NAME, PROPERTY_HINT_NONE, "", PROPERTY_USAGE_STORAGE), "set_" #NAME, "get_" #NAME);
	SP_BIND_POINT_BANKS(point_bank_angles_left)
	SP_BIND_POINT_BANKS(point_bank_angles_right)
	SP_BIND_POINT_BANKS(point_shoulder_widths_left)
	SP_BIND_POINT_BANKS(point_shoulder_widths_right)
	ClassDB::bind_method(D_METHOD("get_point_bank_angle", "index", "side"), &TerrainPath::get_point_bank_angle);
	ClassDB::bind_method(D_METHOD("set_point_bank_angle", "index", "side", "degrees"), &TerrainPath::set_point_bank_angle);
	ClassDB::bind_method(D_METHOD("get_point_shoulder_width", "index", "side"), &TerrainPath::get_point_shoulder_width);
	ClassDB::bind_method(D_METHOD("set_point_shoulder_width", "index", "side", "width"), &TerrainPath::set_point_shoulder_width);
	ClassDB::bind_method(D_METHOD("set_point_steps", "value"), &TerrainPath::set_point_steps);
	ClassDB::bind_method(D_METHOD("get_point_steps"), &TerrainPath::get_point_steps);
	ADD_PROPERTY(PropertyInfo(Variant::PACKED_INT32_ARRAY, "point_steps", PROPERTY_HINT_NONE, "", PROPERTY_USAGE_STORAGE), "set_point_steps", "get_point_steps");
	ClassDB::bind_method(D_METHOD("get_point_step", "index"), &TerrainPath::get_point_step);
	ClassDB::bind_method(D_METHOD("set_point_step", "index", "mode"), &TerrainPath::set_point_step);
	ClassDB::bind_method(D_METHOD("set_point_fall_heights", "value"), &TerrainPath::set_point_fall_heights);
	ClassDB::bind_method(D_METHOD("get_point_fall_heights"), &TerrainPath::get_point_fall_heights);
	ADD_PROPERTY(PropertyInfo(Variant::PACKED_FLOAT32_ARRAY, "point_fall_heights", PROPERTY_HINT_NONE, "", PROPERTY_USAGE_STORAGE), "set_point_fall_heights", "get_point_fall_heights");
	ClassDB::bind_method(D_METHOD("set_point_pool_depths", "value"), &TerrainPath::set_point_pool_depths);
	ClassDB::bind_method(D_METHOD("get_point_pool_depths"), &TerrainPath::get_point_pool_depths);
	ADD_PROPERTY(PropertyInfo(Variant::PACKED_FLOAT32_ARRAY, "point_pool_depths", PROPERTY_HINT_NONE, "", PROPERTY_USAGE_STORAGE), "set_point_pool_depths", "get_point_pool_depths");
	ClassDB::bind_method(D_METHOD("set_point_pool_lengths", "value"), &TerrainPath::set_point_pool_lengths);
	ClassDB::bind_method(D_METHOD("get_point_pool_lengths"), &TerrainPath::get_point_pool_lengths);
	ADD_PROPERTY(PropertyInfo(Variant::PACKED_FLOAT32_ARRAY, "point_pool_lengths", PROPERTY_HINT_NONE, "", PROPERTY_USAGE_STORAGE), "set_point_pool_lengths", "get_point_pool_lengths");
#define SP_BIND_FALL_LOOK(N) \
	ClassDB::bind_method(D_METHOD("set_" #N, "value"), &TerrainPath::set_##N); \
	ClassDB::bind_method(D_METHOD("get_" #N), &TerrainPath::get_##N); \
	ADD_PROPERTY(PropertyInfo(Variant::PACKED_FLOAT32_ARRAY, #N, PROPERTY_HINT_NONE, "", PROPERTY_USAGE_STORAGE), "set_" #N, "get_" #N);
	SP_BIND_FALL_LOOK(point_fall_throws)
	SP_BIND_FALL_LOOK(point_fall_widths)
	SP_BIND_FALL_LOOK(point_fall_breakups)
	SP_BIND_FALL_LOOK(point_fall_mists)
	ClassDB::bind_method(D_METHOD("set_point_fall_rocks", "value"), &TerrainPath::set_point_fall_rocks); // removed: kept so saved scenes load
	ClassDB::bind_method(D_METHOD("get_point_fall_rocks"), &TerrainPath::get_point_fall_rocks);
	ADD_PROPERTY(PropertyInfo(Variant::PACKED_FLOAT32_ARRAY, "point_fall_rocks", PROPERTY_HINT_NONE, "", PROPERTY_USAGE_NONE), "set_point_fall_rocks", "get_point_fall_rocks");
	SP_BIND_FALL_LOOK(point_fall_thicknesses)
	ClassDB::bind_method(D_METHOD("set_point_fall_volumes", "value"), &TerrainPath::set_point_fall_volumes); // renamed: kept so saved scenes load
	ClassDB::bind_method(D_METHOD("get_point_fall_volumes"), &TerrainPath::get_point_fall_volumes);
	ADD_PROPERTY(PropertyInfo(Variant::PACKED_FLOAT32_ARRAY, "point_fall_volumes", PROPERTY_HINT_NONE, "", PROPERTY_USAGE_NONE), "set_point_fall_volumes", "get_point_fall_volumes");
	SP_BIND_FALL_LOOK(point_fall_core_sheets)
	SP_BIND_FALL_LOOK(point_fall_shell_sheets)
	SP_BIND_FALL_LOOK(point_fall_strand_sheets)
#undef SP_BIND_FALL_LOOK
	ClassDB::bind_method(D_METHOD("get_point_step_value", "index", "which"), &TerrainPath::get_point_step_value);
	ClassDB::bind_method(D_METHOD("set_point_step_value", "index", "which", "value"), &TerrainPath::set_point_step_value);
	ClassDB::bind_method(D_METHOD("get_point_step_value_used", "index", "which"), &TerrainPath::get_point_step_value_used);
	BIND_CONSTANT(STEP_VALUE_HEIGHT);
	BIND_CONSTANT(STEP_VALUE_POOL_DEPTH);
	BIND_CONSTANT(STEP_VALUE_POOL_LENGTH);
	BIND_CONSTANT(STEP_VALUE_THROW);
	BIND_CONSTANT(STEP_VALUE_WIDTH);
	BIND_CONSTANT(STEP_VALUE_BREAK_UP);
	BIND_CONSTANT(STEP_VALUE_MIST);
	BIND_CONSTANT(STEP_VALUE_THICKNESS);
	BIND_CONSTANT(STEP_VALUE_VOLUME); // (the old name of STEP_VALUE_THICKNESS)
	BIND_CONSTANT(STEP_VALUE_CORE_SHEETS);
	BIND_CONSTANT(STEP_VALUE_SHELL_SHEETS);
	BIND_CONSTANT(STEP_VALUE_STRAND_SHEETS);
	ClassDB::bind_method(D_METHOD("get_step_fall_marks"), &TerrainPath::get_step_fall_marks);
	ClassDB::bind_method(D_METHOD("get_step_fall_heights"), &TerrainPath::get_step_fall_heights);
	ClassDB::bind_method(D_METHOD("set_point_handle_modes", "value"), &TerrainPath::set_point_handle_modes);
	ClassDB::bind_method(D_METHOD("get_point_handle_modes"), &TerrainPath::get_point_handle_modes);
	ADD_PROPERTY(PropertyInfo(Variant::PACKED_INT32_ARRAY, "point_handle_modes", PROPERTY_HINT_NONE, "", PROPERTY_USAGE_STORAGE), "set_point_handle_modes", "get_point_handle_modes");
	ClassDB::bind_method(D_METHOD("get_point_handle_mode", "index"), &TerrainPath::get_point_handle_mode);
	ADD_GROUP("Mesh", "");
	ClassDB::bind_method(D_METHOD("set_mesh_type", "value"), &TerrainPath::set_mesh_type);
	ClassDB::bind_method(D_METHOD("get_mesh_type"), &TerrainPath::get_mesh_type);
	ADD_PROPERTY(PropertyInfo(Variant::INT, "mesh_type", PROPERTY_HINT_ENUM, "None,Road surface,Water surface"), "set_mesh_type", "get_mesh_type");
	ClassDB::bind_method(D_METHOD("set_mesh_material", "material"), &TerrainPath::set_mesh_material);
	ClassDB::bind_method(D_METHOD("get_mesh_material"), &TerrainPath::get_mesh_material);
	ADD_PROPERTY(PropertyInfo(Variant::OBJECT, "mesh_material", PROPERTY_HINT_RESOURCE_TYPE, "BaseMaterial3D,ShaderMaterial"), "set_mesh_material", "get_mesh_material");
	SP_BIND_RANGE(mesh_offset, Variant::FLOAT, "0,1,0.005,or_greater,suffix:m")
	SP_BIND_RANGE(water_level, Variant::FLOAT, "-5,20,0.01,or_less,or_greater,suffix:m")
	SP_BIND_RANGE(mesh_extra_width, Variant::FLOAT, "0,5,0.05,or_greater,suffix:m")
	SP_BIND_RANGE(mesh_spacing, Variant::FLOAT, "0.25,10,0.05,or_greater,suffix:m")
	SP_BIND_RANGE(mesh_cross_segments, Variant::INT, "1,64,1")
	SP_BIND_RANGE(uv_scale, Variant::FLOAT, "0.05,100,0.05,or_greater,suffix:m")
	SP_BIND(mesh_cast_shadows, Variant::BOOL)
	ADD_GROUP("Water", "water_");
	ClassDB::bind_method(D_METHOD("set_water_preset", "value"), &TerrainPath::set_water_preset);
	ClassDB::bind_method(D_METHOD("get_water_preset"), &TerrainPath::get_water_preset);
	ADD_PROPERTY(PropertyInfo(Variant::INT, "water_preset", PROPERTY_HINT_ENUM, "Material,Clear stream,Turquoise (glacial),Green river,Dark forest creek,Muddy,Custom"), "set_water_preset", "get_water_preset");
	SP_BIND_RANGE(water_absorption_red, Variant::FLOAT, "0,2,0.005,or_greater")
	SP_BIND_RANGE(water_absorption_green, Variant::FLOAT, "0,2,0.005,or_greater")
	SP_BIND_RANGE(water_absorption_blue, Variant::FLOAT, "0,2,0.005,or_greater")
	SP_BIND(water_absorption, Variant::VECTOR3) // before 0.9 (_validate_property: not shown, not saved; loads into the three above)
	ClassDB::bind_method(D_METHOD("set_water_scatter_color", "value"), &TerrainPath::set_water_scatter_color);
	ClassDB::bind_method(D_METHOD("get_water_scatter_color"), &TerrainPath::get_water_scatter_color);
	ADD_PROPERTY(PropertyInfo(Variant::COLOR, "water_scatter_color", PROPERTY_HINT_COLOR_NO_ALPHA), "set_water_scatter_color", "get_water_scatter_color");
	SP_BIND_RANGE(water_turbidity, Variant::FLOAT, "0,4,0.01")
	ClassDB::bind_method(D_METHOD("set_water_flow_direction", "value"), &TerrainPath::set_water_flow_direction);
	ClassDB::bind_method(D_METHOD("get_water_flow_direction"), &TerrainPath::get_water_flow_direction);
	ADD_PROPERTY(PropertyInfo(Variant::INT, "water_flow_direction", PROPERTY_HINT_ENUM, "Downstream (drawing direction),Upstream"), "set_water_flow_direction", "get_water_flow_direction");
	SP_BIND_RANGE(water_flow_speed, Variant::FLOAT, "0,5,0.01,or_greater")
	SP_BIND_RANGE(water_flow_turn, Variant::FLOAT, "-90,90,0.5,degrees")
	SP_BIND_RANGE(water_wave_strength, Variant::FLOAT, "0,3,0.01,or_greater")
	SP_BIND_RANGE(water_wave_size, Variant::FLOAT, "0.1,5,0.01,or_greater")
	SP_BIND_RANGE(water_foam, Variant::FLOAT, "0,3,0.01,or_greater")
	SP_BIND_RANGE(water_rapids, Variant::FLOAT, "0,3,0.01,or_greater")
	SP_BIND_RANGE(water_foam_lifetime, Variant::FLOAT, "0,30,0.1,or_greater,suffix:s")
	SP_BIND_RANGE(water_fall_speed, Variant::FLOAT, "0,4,0.01,or_greater")
	ClassDB::bind_method(D_METHOD("set_water_spray_scene", "value"), &TerrainPath::set_water_spray_scene);
	ClassDB::bind_method(D_METHOD("get_water_spray_scene"), &TerrainPath::get_water_spray_scene);
	ADD_PROPERTY(PropertyInfo(Variant::OBJECT, "water_spray_scene", PROPERTY_HINT_RESOURCE_TYPE, "PackedScene"), "set_water_spray_scene", "get_water_spray_scene");
	SP_BIND_RANGE(water_spray_spacing, Variant::FLOAT, "0.5,20,0.1,or_greater,suffix:m")
	SP_BIND(water_spray, Variant::BOOL)
	ADD_SUBGROUP("Waterfall", "water_fall_");
	ClassDB::bind_method(D_METHOD("set_water_fall_material", "value"), &TerrainPath::set_water_fall_material);
	ClassDB::bind_method(D_METHOD("get_water_fall_material"), &TerrainPath::get_water_fall_material);
	ADD_PROPERTY(PropertyInfo(Variant::OBJECT, "water_fall_material", PROPERTY_HINT_RESOURCE_TYPE, "ShaderMaterial,StandardMaterial3D"), "set_water_fall_material", "get_water_fall_material");
	ClassDB::bind_method(D_METHOD("set_water_fall_foam_material", "value"), &TerrainPath::set_water_fall_foam_material);
	ClassDB::bind_method(D_METHOD("get_water_fall_foam_material"), &TerrainPath::get_water_fall_foam_material);
	ADD_PROPERTY(PropertyInfo(Variant::OBJECT, "water_fall_foam_material", PROPERTY_HINT_RESOURCE_TYPE, "ShaderMaterial,StandardMaterial3D"), "set_water_fall_foam_material", "get_water_fall_foam_material");
	ClassDB::bind_method(D_METHOD("set_water_fall_mist_scene", "value"), &TerrainPath::set_water_fall_mist_scene);
	ClassDB::bind_method(D_METHOD("get_water_fall_mist_scene"), &TerrainPath::get_water_fall_mist_scene);
	ADD_PROPERTY(PropertyInfo(Variant::OBJECT, "water_fall_mist_scene", PROPERTY_HINT_RESOURCE_TYPE, "PackedScene"), "set_water_fall_mist_scene", "get_water_fall_mist_scene");
	ClassDB::bind_method(D_METHOD("set_water_fall_rocks", "value"), &TerrainPath::set_water_fall_rocks);
	ClassDB::bind_method(D_METHOD("get_water_fall_rocks"), &TerrainPath::get_water_fall_rocks);
	ADD_PROPERTY(PropertyInfo(Variant::ARRAY, "water_fall_rocks", PROPERTY_HINT_NONE, "", PROPERTY_USAGE_NONE), "set_water_fall_rocks", "get_water_fall_rocks"); // removed
	ClassDB::bind_method(D_METHOD("set_water_fall_rock_size", "value"), &TerrainPath::set_water_fall_rock_size);
	ClassDB::bind_method(D_METHOD("get_water_fall_rock_size"), &TerrainPath::get_water_fall_rock_size);
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "water_fall_rock_size", PROPERTY_HINT_NONE, "", PROPERTY_USAGE_NONE), "set_water_fall_rock_size", "get_water_fall_rock_size"); // removed
	ClassDB::bind_method(D_METHOD("get_waterfall_stats"), &TerrainPath::get_waterfall_stats);
	SP_BIND_RANGE(water_refraction, Variant::FLOAT, "1,2,0.001")
	SP_BIND_RANGE(water_reflectivity, Variant::FLOAT, "0,3,0.01,or_greater")
	SP_BIND_RANGE(water_caustics, Variant::FLOAT, "0,3,0.01,or_greater")
	SP_BIND_RANGE(water_shore_softness, Variant::FLOAT, "0,5,0.01,or_greater")
	SP_BIND_RANGE(water_displacement, Variant::FLOAT, "0,1,0.01")
	ClassDB::bind_method(D_METHOD("set_water_debug_view", "value"), &TerrainPath::set_water_debug_view);
	ClassDB::bind_method(D_METHOD("get_water_debug_view"), &TerrainPath::get_water_debug_view);
	ADD_PROPERTY(PropertyInfo(Variant::INT, "water_debug_view", PROPERTY_HINT_ENUM, "Off,Flow direction,Speed,Depth,Foam,Steepness"), "set_water_debug_view", "get_water_debug_view");
	ClassDB::bind_method(D_METHOD("set_point_flow_speeds", "value"), &TerrainPath::set_point_flow_speeds);
	ClassDB::bind_method(D_METHOD("get_point_flow_speeds"), &TerrainPath::get_point_flow_speeds);
	ADD_PROPERTY(PropertyInfo(Variant::PACKED_FLOAT32_ARRAY, "point_flow_speeds", PROPERTY_HINT_NONE, "", PROPERTY_USAGE_STORAGE), "set_point_flow_speeds", "get_point_flow_speeds");
	ClassDB::bind_method(D_METHOD("get_point_flow_speed", "index"), &TerrainPath::get_point_flow_speed);
	ClassDB::bind_method(D_METHOD("set_point_flow_speed", "index", "speed"), &TerrainPath::set_point_flow_speed);
	ClassDB::bind_method(D_METHOD("get_live_mesh"), &TerrainPath::get_live_mesh);
	ClassDB::bind_method(D_METHOD("reverse_path"), &TerrainPath::reverse_path);
	ADD_GROUP("Live interaction", "live_");
	SP_BIND(live_in_editor, Variant::BOOL)
	SP_BIND(live_group, Variant::STRING_NAME)
	SP_BIND_RANGE(live_strength, Variant::FLOAT, "0,3,0.01,or_greater")
	SP_BIND_RANGE(live_obstacle_strength, Variant::FLOAT, "0,3,0.01,or_greater")
	SP_BIND_RANGE(live_fall_strength, Variant::FLOAT, "0,4,0.01,or_greater")
	SP_BIND_RANGE(live_radius, Variant::FLOAT, "5,200,1,or_greater,suffix:m")
	SP_BIND_RANGE(live_distance, Variant::FLOAT, "5,300,1,or_greater,suffix:m")
	ADD_GROUP("Sound", "sound_");
	SP_BIND_RANGE(sound_volume_db, Variant::FLOAT, "-60,24,0.1,suffix:dB")
	SP_BIND(sound_bus, Variant::STRING_NAME)
	SP_BIND(sound_in_editor, Variant::BOOL)
	ADD_SUBGROUP("Calm", "sound_");
	SP_BIND_RES(sound_calm)
	SP_BIND_RANGE(sound_calm_volume_db, Variant::FLOAT, "-60,24,0.1,suffix:dB")
	SP_BIND_RANGE(sound_calm_range, Variant::FLOAT, "0,500,1,or_greater,suffix:m")
	SP_BIND_RANGE(sound_calm_size, Variant::FLOAT, "0,50,0.1,or_greater,suffix:m")
	ADD_SUBGROUP("Rapids", "sound_");
	SP_BIND_RES(sound_rapids)
	SP_BIND_RANGE(sound_rapids_volume_db, Variant::FLOAT, "-60,24,0.1,suffix:dB")
	SP_BIND_RANGE(sound_rapids_range, Variant::FLOAT, "0,500,1,or_greater,suffix:m")
	SP_BIND_RANGE(sound_rapids_size, Variant::FLOAT, "0,50,0.1,or_greater,suffix:m")
	ADD_SUBGROUP("Falls", "sound_");
	SP_BIND_RES(sound_fall)
	SP_BIND_RANGE(sound_fall_volume_db, Variant::FLOAT, "-60,24,0.1,suffix:dB")
	SP_BIND_RANGE(sound_fall_range, Variant::FLOAT, "0,1000,1,or_greater,suffix:m")
	SP_BIND_RANGE(sound_fall_size, Variant::FLOAT, "0,50,0.1,or_greater,suffix:m")
	ADD_SUBGROUP("Placement", "sound_");
	SP_BIND_RANGE(sound_height, Variant::FLOAT, "-5,20,0.05,or_greater,or_less,suffix:m")
	SP_BIND_RANGE(sound_bank_offset, Variant::FLOAT, "-50,50,0.1,or_greater,or_less,suffix:m")
	SP_BIND_RANGE(sound_follow_speed, Variant::FLOAT, "0,20,0.1,or_greater,suffix:/s")
	ADD_SUBGROUP("Interaction", "sound_");
	SP_BIND_RES(sound_splash)
	SP_BIND_RANGE(sound_splash_volume_db, Variant::FLOAT, "-60,24,0.1,suffix:dB")
	SP_BIND_RES(sound_wade)
	SP_BIND_RANGE(sound_wade_volume_db, Variant::FLOAT, "-60,24,0.1,suffix:dB")
	SP_BIND_RES(sound_exit)
	SP_BIND_RANGE(sound_exit_volume_db, Variant::FLOAT, "-60,24,0.1,suffix:dB")
	SP_BIND_RANGE(sound_interact_range, Variant::FLOAT, "0,500,1,or_greater,suffix:m")
	SP_BIND_RANGE(sound_interact_size, Variant::FLOAT, "0,50,0.1,or_greater,suffix:m")
	ClassDB::bind_method(D_METHOD("set_point_sound_modes", "value"), &TerrainPath::set_point_sound_modes);
	ClassDB::bind_method(D_METHOD("get_point_sound_modes"), &TerrainPath::get_point_sound_modes);
	ADD_PROPERTY(PropertyInfo(Variant::PACKED_FLOAT32_ARRAY, "point_sound_modes", PROPERTY_HINT_NONE, "", PROPERTY_USAGE_STORAGE), "set_point_sound_modes", "get_point_sound_modes");
	ClassDB::bind_method(D_METHOD("get_point_sound_mode", "index"), &TerrainPath::get_point_sound_mode);
	ClassDB::bind_method(D_METHOD("add_sound_marker", "world_position"), &TerrainPath::add_sound_marker);
	ClassDB::bind_method(D_METHOD("set_point_sound_mode", "index", "mode"), &TerrainPath::set_point_sound_mode);
	ClassDB::bind_method(D_METHOD("get_water_at", "position"), &TerrainPath::get_water_at);
	ClassDB::bind_method(D_METHOD("get_spray_stats"), &TerrainPath::get_spray_stats);
	ADD_SIGNAL(MethodInfo("water_entered", PropertyInfo(Variant::OBJECT, "body", PROPERTY_HINT_NODE_TYPE, "Node3D"), PropertyInfo(Variant::VECTOR3, "position"), PropertyInfo(Variant::FLOAT, "speed")));
	ADD_SIGNAL(MethodInfo("water_exited", PropertyInfo(Variant::OBJECT, "body", PROPERTY_HINT_NODE_TYPE, "Node3D"), PropertyInfo(Variant::VECTOR3, "position"), PropertyInfo(Variant::FLOAT, "speed")));
	ADD_GROUP("Simulation", "sim_");
	SP_BIND_RANGE(sim_discharge, Variant::FLOAT, "0,500,0.01,or_greater,suffix:m³/s")
	ClassDB::bind_method(D_METHOD("set_sim_quality", "value"), &TerrainPath::set_sim_quality);
	ClassDB::bind_method(D_METHOD("get_sim_quality"), &TerrainPath::get_sim_quality);
	ADD_PROPERTY(PropertyInfo(Variant::INT, "sim_quality", PROPERTY_HINT_ENUM, "Draft,Normal,High"), "set_sim_quality", "get_sim_quality");
	SP_BIND_RANGE(sim_resolution, Variant::FLOAT, "0,8,0.05,or_greater,suffix:m")
	SP_BIND_RANGE(sim_corridor, Variant::FLOAT, "0,50,0.5,or_greater,suffix:m")
	SP_BIND_RANGE(sim_max_time, Variant::FLOAT, "10,7200,10,or_greater,suffix:s")
	SP_BIND_RANGE(sim_roughness, Variant::FLOAT, "0,0.3,0.005,or_greater")
	ClassDB::bind_method(D_METHOD("set_sim_solver", "value"), &TerrainPath::set_sim_solver);
	ClassDB::bind_method(D_METHOD("get_sim_solver"), &TerrainPath::get_sim_solver);
	ADD_PROPERTY(PropertyInfo(Variant::INT, "sim_solver", PROPERTY_HINT_ENUM, "GPU,CPU"), "set_sim_solver", "get_sim_solver");
	SP_BIND_RANGE(sim_source_width, Variant::FLOAT, "0.05,2,0.01")
	SP_BIND_RANGE(sim_smoothing_width, Variant::INT, "0,20,1")
	SP_BIND_RANGE(sim_smoothing_cutoff, Variant::FLOAT, "0,5,0.01,or_greater,suffix:m")
	SP_BIND_RANGE(sim_match_path_height, Variant::FLOAT, "0,1,0.01")
	SP_BIND_RANGE(sim_remove_outside, Variant::FLOAT, "0,1,0.01")
	SP_BIND(sim_limit_climb, Variant::BOOL)
	SP_BIND(sim_resimulate_on_change, Variant::BOOL)
	SP_BIND(sim_obstacle_group, Variant::STRING_NAME)
	SP_BIND_RANGE(sim_obstacle_dilation, Variant::FLOAT, "0,5,0.05,or_greater,suffix:m")
	SP_BIND(sim_live_preview, Variant::BOOL)
	SP_BIND_RANGE(sim_live_speed, Variant::FLOAT, "0,500,1,or_greater,suffix:x")
	SP_BIND(sim_start_dry, Variant::BOOL)
	ClassDB::bind_method(D_METHOD("get_btn_simulate"), &TerrainPath::get_btn_simulate);
	ClassDB::bind_method(D_METHOD("get_btn_cancel_sim"), &TerrainPath::get_btn_cancel_sim);
	ClassDB::bind_method(D_METHOD("get_btn_clear_sim"), &TerrainPath::get_btn_clear_sim);
	ADD_PROPERTY(PropertyInfo(Variant::CALLABLE, "sim_simulate_now", PROPERTY_HINT_TOOL_BUTTON, "Simulate river,Play", PROPERTY_USAGE_EDITOR), "", "get_btn_simulate");
	ADD_PROPERTY(PropertyInfo(Variant::CALLABLE, "sim_cancel_now", PROPERTY_HINT_TOOL_BUTTON, "Cancel simulation,Stop", PROPERTY_USAGE_EDITOR), "", "get_btn_cancel_sim");
	ADD_PROPERTY(PropertyInfo(Variant::CALLABLE, "sim_clear_now", PROPERTY_HINT_TOOL_BUTTON, "Clear simulation,Clear", PROPERTY_USAGE_EDITOR), "", "get_btn_clear_sim");
	// the result, saved with the scene (the mesh is in surface_mesh)
	SP_BIND(sim_active, Variant::BOOL)
	SP_BIND(sim_signature, Variant::STRING)
	SP_BIND(sim_spill, Variant::FLOAT)
	SP_BIND(sim_overflow_points, Variant::PACKED_VECTOR3_ARRAY)
	SP_BIND(sim_levels, Variant::PACKED_FLOAT32_ARRAY)
	SP_BIND(sim_in_master, Variant::BOOL)
	ClassDB::bind_method(D_METHOD("add_branch", "near"), &TerrainPath::add_branch);
	ClassDB::bind_method(D_METHOD("compute_bank_report"), &TerrainPath::compute_bank_report);
	ClassDB::bind_method(D_METHOD("_on_sim_result_changed"), &TerrainPath::_on_sim_result_changed);
	ClassDB::bind_method(D_METHOD("preview_surface_mesh"), &TerrainPath::preview_surface_mesh);
	ClassDB::bind_method(D_METHOD("start_simulation"), &TerrainPath::start_simulation);
	ClassDB::bind_method(D_METHOD("cancel_simulation"), &TerrainPath::cancel_simulation);
	ClassDB::bind_method(D_METHOD("clear_simulation"), &TerrainPath::clear_simulation);
	ClassDB::bind_method(D_METHOD("is_simulating"), &TerrainPath::is_simulating);
	ClassDB::bind_method(D_METHOD("get_sim_status"), &TerrainPath::get_sim_status);
	ADD_GROUP("Mesh", "");
	ClassDB::bind_method(D_METHOD("get_btn_rebuild_mesh"), &TerrainPath::get_btn_rebuild_mesh);
	ADD_PROPERTY(PropertyInfo(Variant::CALLABLE, "rebuild_mesh_now", PROPERTY_HINT_TOOL_BUTTON, "Rebuild mesh,Reload", PROPERTY_USAGE_EDITOR), "", "get_btn_rebuild_mesh");
	ClassDB::bind_method(D_METHOD("set_surface_mesh", "mesh"), &TerrainPath::set_surface_mesh);
	ClassDB::bind_method(D_METHOD("get_surface_mesh"), &TerrainPath::get_surface_mesh);
	ADD_PROPERTY(PropertyInfo(Variant::OBJECT, "surface_mesh", PROPERTY_HINT_RESOURCE_TYPE, "ArrayMesh", PROPERTY_USAGE_STORAGE), "set_surface_mesh", "get_surface_mesh");
	ClassDB::bind_method(D_METHOD("rebuild_surface_mesh"), &TerrainPath::rebuild_surface_mesh);
	ClassDB::bind_method(D_METHOD("get_point_width_offset", "index"), &TerrainPath::get_point_width_offset);
	ClassDB::bind_method(D_METHOD("set_point_width_offset", "index", "offset"), &TerrainPath::set_point_width_offset);
	ClassDB::bind_method(D_METHOD("get_centerline", "spacing"), &TerrainPath::get_centerline, DEFVAL(1.f));
	ClassDB::bind_method(D_METHOD("get_length"), &TerrainPath::get_length);
	ClassDB::bind_method(D_METHOD("get_cross_section_at", "offset"), &TerrainPath::get_cross_section_at);
}
