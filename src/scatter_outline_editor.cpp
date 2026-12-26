#include "scatter_outline_editor.h"

#include <godot_cpp/classes/os.hpp>
#include "terrain_path.h"

#include <cmath>

#include <godot_cpp/classes/curve3d.hpp>
#include <godot_cpp/classes/editor_plugin.hpp>
#include <godot_cpp/classes/editor_undo_redo_manager.hpp>
#include <godot_cpp/classes/font.hpp>
#include <godot_cpp/classes/geometry2d.hpp>
#include <godot_cpp/classes/input.hpp>
#include <godot_cpp/classes/input_event_key.hpp>
#include <godot_cpp/classes/input_event_mouse_button.hpp>
#include <godot_cpp/classes/input_event_mouse_motion.hpp>
#include <godot_cpp/classes/viewport.hpp>
#include <godot_cpp/classes/time.hpp>
#include <godot_cpp/variant/packed_vector2_array.hpp>
#include <godot_cpp/variant/packed_vector3_array.hpp>
#include <godot_cpp/variant/transform3d.hpp>
#include <godot_cpp/variant/typed_array.hpp>
#include <godot_cpp/variant/utility_functions.hpp>

#include "core/outline_edit.h"
#include "scatter_editor_plugin.h"
#include "terrain_area.h"
#include "terrain_scatter.h"

using namespace godot;

static constexpr float PICK_PX = 12.f; // handle pick radius in screen pixels
static constexpr float DRAG_DEAD_PX = 4.f; // a click moves nothing until the mouse has moved this far
static constexpr float HANDLE_PX = 7.f; // drawn handle radius (constant on screen, so it "scales with camera distance")
static constexpr float WHEEL_STEP = 1.08f;
static constexpr float MIN_RADIUS = 0.5f;
static constexpr float HEIGHT_KNOB_PX = 46.f; // D3: the height knob sits this far above the selected path point
static constexpr float AXIS_PX = 42.f; // the X / Z arrows of the selected path point
static constexpr float AXIS_HANDLE_PX = 30.f; // the X / Y / Z arrows of its handles
static const Vector3 AXIS_DIR[3] = { Vector3(1, 0, 0), Vector3(0, 1, 0), Vector3(0, 0, 1) };
static const Color AXIS_COL[3] = { Color(0.96f, 0.33f, 0.33f), Color(0.5f, 0.92f, 0.35f), Color(0.35f, 0.6f, 1.f) };
static constexpr int STOP = EditorPlugin::AFTER_GUI_INPUT_STOP;
static constexpr int PASS = EditorPlugin::AFTER_GUI_INPUT_PASS;

static String with_commas(int64_t p_value) {
	String digits = String::num_int64(p_value < 0 ? -p_value : p_value);
	String out;
	const int n = digits.length();
	for (int i = 0; i < n; i++) {
		if (i > 0 && (n - i) % 3 == 0) out += ",";
		out += digits.substr(i, 1);
	}
	return (p_value < 0 ? String("-") : String()) + out;
}

static bool to_screen(Camera3D *p_cam, const Vector3 &p_world, Vector2 &r_out) {
	if (p_cam->is_position_behind(p_world)) return false;
	r_out = p_cam->unproject_position(p_world);
	return true;
}

static Vector3 bezier(const Vector3 &p0, const Vector3 &p1, const Vector3 &p2, const Vector3 &p3, float t) {
	const float u = 1.f - t;
	return p0 * (u * u * u) + p1 * (3.f * u * u * t) + p2 * (3.f * u * t * t) + p3 * (t * t * t);
}

// ------------------------------------------------------------------ state
void ScatterOutlineEditor::set_volume(TerrainArea *p_volume) {
	const uint64_t id = p_volume ? p_volume->get_instance_id() : 0;
	if (id == volume_id) return;
	if (dragging) end_drag(true);
	cancel_extrude();
	volume_id = id;
	hover_kind = HIT_NONE;
	hover_index = -1;
	selected = -1;
	if (id != 0 && id == select_point_of) selected = select_point; // a branch that was just pulled out
	select_point_of = 0;
	{ // testing only (with the editor test hook, T3D_SCATTER_EDITOR_TEST): T3D_SCATTER_TEST_SELECT=n selects point n
		OS *os = OS::get_singleton();
		if (os && id != 0 && !os->get_environment("T3D_SCATTER_EDITOR_TEST").is_empty() && !os->get_environment("T3D_SCATTER_TEST_SELECT").is_empty())
			selected = os->get_environment("T3D_SCATTER_TEST_SELECT").to_int();
	}
	redraw();
}

TerrainArea *ScatterOutlineEditor::get_volume() const {
	if (volume_id == 0) return nullptr;
	TerrainArea *v = Object::cast_to<TerrainArea>(UtilityFunctions::instance_from_id((int64_t)volume_id));
	return v && v->is_inside_tree() ? v : nullptr; // undoing a new branch takes the edited node out of the tree
}

void ScatterOutlineEditor::set_enabled(bool p_enabled) {
	if (enabled == p_enabled) return;
	if (dragging) end_drag(true);
	cancel_extrude();
	enabled = p_enabled;
	hover_kind = HIT_NONE;
	redraw();
}

void ScatterOutlineEditor::redraw() const {
	if (plugin) plugin->update_overlays();
}

void ScatterOutlineEditor::set_message(const String &p_text) {
	message = p_text;
	message_timer = 4.f;
	redraw();
}

void ScatterOutlineEditor::tick(double p_delta) {
	if (message_timer <= 0.f) return;
	message_timer -= (float)p_delta;
	if (message_timer <= 0.f) {
		message = String();
		redraw();
	}
}

// ------------------------------------------------------------------ geometry
float ScatterOutlineEditor::draped_y(float p_x, float p_z, float p_fallback) const {
	TerrainArea *v = get_volume();
	return v ? v->draped_height(p_x, p_z, p_fallback) : p_fallback; // D1: the volume's surface_offset, same as its points
}

bool ScatterOutlineEditor::tangent_world(int p_index, bool p_out, Vector3 &r_world) const {
	TerrainArea *v = get_volume();
	Ref<Curve3D> c = v ? v->get_curve() : Ref<Curve3D>();
	if (c.is_null() || p_index < 0 || p_index >= c->get_point_count()) return false;
	const Transform3D xf = v->get_global_transform();
	const Vector3 t = xf.basis.xform(p_out ? c->get_point_out(p_index) : c->get_point_in(p_index));
	if (t.length_squared() < 1e-8f) return false;
	const Vector3 p = xf.xform(c->get_point_position(p_index));
	if (v->is_path()) { // P2: a path's handles are free in 3D (they set the slope of the curve too)
		r_world = p + t;
		return true;
	}
	r_world = Vector3(p.x + t.x, 0.f, p.z + t.z);
	r_world.y = draped_y(r_world.x, r_world.z, p.y); // never under the terrain either
	return true;
}

bool ScatterOutlineEditor::ray_plane_y(Camera3D *p_camera, const Vector2 &p_mouse, float p_y, Vector3 &r_hit) const {
	if (!p_camera) return false;
	const Vector3 o = p_camera->project_ray_origin(p_mouse);
	const Vector3 d = p_camera->project_ray_normal(p_mouse);
	if (std::fabs(d.y) < 1e-5f) return false;
	const float t = (p_y - o.y) / d.y;
	if (t < 0.f || t > 1e5f) return false; // the plane is behind the camera or at the horizon
	r_hit = o + d * t;
	return true;
}

float ScatterOutlineEditor::metres_per_px(Camera3D *p_camera, const Vector3 &p_world) const {
	if (!p_camera) return 0.05f;
	Viewport *vp = p_camera->get_viewport();
	const float h = vp ? std::max(1.f, (float)vp->get_visible_rect().size.y) : 600.f;
	if (p_camera->get_projection() == Camera3D::PROJECTION_ORTHOGONAL) return (float)p_camera->get_size() / h;
	const float dist = std::max(0.1f, p_camera->get_global_position().distance_to(p_world));
	return dist * 2.f * std::tan(0.5f * (float)Math::deg_to_rad(p_camera->get_fov())) / h;
}

void ScatterOutlineEditor::preview_path_mesh() {
	TerrainPath *p = Object::cast_to<TerrainPath>(get_volume());
	if (!p || (p->get_mesh_type() == 0 && !p->has_path_meshes())) return;
	const TerrainScatter *ts = p->get_scatter();
	if (ts && ts->paths_update_live()) return; // they follow with the ground
	const uint64_t now = Time::get_singleton()->get_ticks_usec();
	if (now - last_preview_usec < 120000) return; // about 8 times a second at most
	last_preview_usec = now;
	p->preview_surface_mesh();
	p->preview_path_meshes();
}

bool ScatterOutlineEditor::is_path() const {
	TerrainArea *v = get_volume();
	return v && v->is_path();
}

bool ScatterOutlineEditor::keeps_heights() const {
	const TerrainPath *p = Object::cast_to<TerrainPath>(get_volume());
	return p && p->get_height_mode() == 1;
}

bool ScatterOutlineEditor::height_knob_screen(Camera3D *p_camera, Vector2 &r_screen) const {
	TerrainArea *v = get_volume();
	if (!v || !v->is_path() || !p_camera) return false;
	Ref<Curve3D> c = v->get_curve();
	if (c.is_null() || selected < 0 || selected >= c->get_point_count()) return false;
	Vector2 s;
	if (!to_screen(p_camera, v->get_global_transform().xform(c->get_point_position(selected)), s)) return false;
	r_screen = s - Vector2(0.f, HEIGHT_KNOB_PX);
	return true;
}

bool ScatterOutlineEditor::axis_arrow(Camera3D *p_camera, int p_code, Vector2 &r_base, Vector2 &r_tip, Vector3 *r_origin, float *r_px_per_m) const {
	TerrainArea *v = get_volume();
	if (!v || !v->is_path() || !p_camera || p_code < 0 || p_code > 8) return false;
	Ref<Curve3D> c = v->get_curve();
	if (c.is_null() || selected < 0 || selected >= c->get_point_count()) return false;
	const int target = p_code / 3, axis = p_code % 3;
	if (target == 0 && axis == 1) return false; // the point's Y: the height knob
	Vector3 o;
	if (target == 0) o = v->get_global_transform().xform(c->get_point_position(selected));
	else if (!tangent_world(selected, target == 2, o)) return false;
	const float len_px = target == 0 ? AXIS_PX : AXIS_HANDLE_PX;
	const float metres = len_px * metres_per_px(p_camera, o);
	Vector2 s0, s1;
	if (metres <= 0.f || !to_screen(p_camera, o, s0) || !to_screen(p_camera, o + AXIS_DIR[axis] * metres, s1)) return false;
	const Vector2 d = s1 - s0;
	if (d.length() < 0.3f * len_px) return false; // the axis points (almost) at the camera: it can't be dragged well
	r_base = s0;
	r_tip = s0 + d.normalized() * len_px;
	if (r_origin) *r_origin = o;
	if (r_px_per_m) *r_px_per_m = d.length() / metres;
	return true;
}

bool ScatterOutlineEditor::plane_quad(Camera3D *p_camera, int p_code, PackedVector2Array &r_quad, Vector3 *r_origin) const {
	TerrainArea *v = get_volume();
	if (!v || !v->is_path() || !p_camera || p_code < 0 || p_code > 8) return false;
	Ref<Curve3D> c = v->get_curve();
	if (c.is_null() || selected < 0 || selected >= c->get_point_count()) return false;
	const int target = p_code / 3, normal = p_code % 3;
	if (target == 0 && normal != 1) return false; // the point: X-Z only
	Vector3 o;
	if (target == 0) o = v->get_global_transform().xform(c->get_point_position(selected));
	else if (!tangent_world(selected, target == 2, o)) return false;
	const float len_px = target == 0 ? AXIS_PX : AXIS_HANDLE_PX;
	const float m = len_px * metres_per_px(p_camera, o);
	if (m <= 0.f) return false;
	const Vector3 a = AXIS_DIR[(normal + 1) % 3], b = AXIS_DIR[(normal + 2) % 3];
	// a square between the two arrows, a quarter to a half of their length out (as in Godot), seen in perspective
	static const float f[4][2] = { { 0.25f, 0.25f }, { 0.5f, 0.25f }, { 0.5f, 0.5f }, { 0.25f, 0.5f } };
	r_quad.resize(4);
	for (int k = 0; k < 4; k++) {
		Vector2 s;
		if (!to_screen(p_camera, o + (a * f[k][0] + b * f[k][1]) * m, s)) return false;
		r_quad.set(k, s);
	}
	const Vector2 d1 = r_quad[2] - r_quad[0], d2 = r_quad[3] - r_quad[1];
	if (std::fabs(d1.cross(d2)) < 0.15f * (0.25f * len_px) * (0.25f * len_px) * 2.f) return false; // edge-on: can't be dragged well
	if (r_origin) *r_origin = o;
	return true;
}

// The mouse ray against the plane through the dragged point or handle; the point or handle moves by how far that hit
// moved (Shift: a tenth), so grabbing the square anywhere doesn't jump it.
void ScatterOutlineEditor::update_plane_drag(Camera3D *p_camera, const Vector2 &p_mouse, bool p_fine) {
	if (!dragging || drag_plane < 0 || !p_camera) return;
	const Vector3 n = AXIS_DIR[drag_plane % 3];
	const Vector3 o = p_camera->project_ray_origin(p_mouse), d = p_camera->project_ray_normal(p_mouse);
	const float dn = d.dot(n);
	if (std::fabs(dn) < 1e-4f) return;
	const float t = (drag_axis_origin + drag_plane_move - o).dot(n) / dn;
	if (t < 0.f || t > 1e5f) return; // behind the camera or at the horizon
	Vector3 hit = o + d * t;
	Vector3 step = hit - drag_plane_last;
	step -= n * step.dot(n);
	drag_plane_last = hit;
	drag_plane_move += step * (p_fine ? 0.1f : 1.f);
	const Vector3 w = drag_axis_origin + drag_plane_move;
	if (drag_plane / 3 == 0) {
		update_drag(w); // the point: X and Z (Follow terrain: it stays on the ground; Follow curve: at its height)
	} else {
		drag_knob = w;
		apply_tangent_knob();
	}
}

bool ScatterOutlineEditor::width_knob_world(Vector3 &r_world) const {
	const TerrainPath *p = Object::cast_to<TerrainPath>(get_volume());
	Vector3 w;
	Vector2 nrm;
	float width = 0.f;
	if (!p || !p->shows_edges() || !p->point_frame(selected, w, nrm, width)) return false;
	r_world = Vector3(w.x - nrm.x * 0.5f * width, 0.f, w.z - nrm.y * 0.5f * width); // the right edge, as drawn
	r_world.y = keeps_heights() ? w.y : draped_y(r_world.x, r_world.z, w.y);
	return true;
}

// Where the mouse ray meets the terrain. Off the terrain (or without one) it meets the horizontal plane at the
// volume's average point height instead, so editing still works over holes and outside regions.
bool ScatterOutlineEditor::ray_hit(Camera3D *p_camera, const Vector2 &p_mouse, Vector3 &r_hit) const {
	TerrainArea *v = get_volume();
	if (!v || !p_camera) return false;
	const Vector3 o = p_camera->project_ray_origin(p_mouse);
	const Vector3 d = p_camera->project_ray_normal(p_mouse);
	TerrainScatter *ts = v->get_scatter();
	Object *terrain = ts ? ts->get_terrain_object() : nullptr;
	if (terrain && terrain->has_method("get_intersection")) {
		Variant hv = terrain->call("get_intersection", o, d, false);
		if (hv.get_type() == Variant::VECTOR3) {
			const Vector3 h = hv;
			if (std::isfinite(h.x) && std::isfinite(h.y) && std::isfinite(h.z) && h.x < 3.0e38f) {
				r_hit = h;
				return true;
			}
		}
	}
	float plane_y = v->get_global_position().y;
	Ref<Curve3D> c = v->get_curve();
	if (c.is_valid() && c->get_point_count() > 0) {
		const Transform3D xf = v->get_global_transform();
		float sum = 0.f;
		for (int i = 0; i < c->get_point_count(); i++) sum += xf.xform(c->get_point_position(i)).y;
		plane_y = sum / c->get_point_count();
	}
	if (std::fabs(d.y) < 1e-6f) return false;
	const float t = (plane_y - o.y) / d.y;
	if (t < 0.f) return false;
	r_hit = o + d * t;
	return true;
}

void ScatterOutlineEditor::centre_and_radius(Vector2 &r_centre, float &r_radius) const {
	r_centre = Vector2();
	r_radius = 0.f;
	TerrainArea *v = get_volume();
	if (!v) return;
	const PackedVector2Array poly = v->get_polygon_xz();
	std::vector<sc::P2> pts;
	pts.reserve(poly.size());
	for (int i = 0; i < poly.size(); i++) pts.emplace_back(poly[i].x, poly[i].y);
	if (pts.empty()) return;
	const sc::P2 c = sc::polygon_centroid(pts);
	r_centre = Vector2(c.x, c.z);
	for (const sc::P2 &p : pts) r_radius = Math::max(r_radius, std::hypot(p.x - c.x, p.z - c.z));
}

Vector3 ScatterOutlineEditor::centre_world() const {
	Vector2 c;
	float r;
	centre_and_radius(c, r);
	TerrainArea *v = get_volume();
	const float fallback = v ? v->get_global_position().y : 0.f;
	return Vector3(c.x, draped_y(c.x, c.y, fallback), c.y);
}

Vector3 ScatterOutlineEditor::radius_world() const {
	Vector2 c;
	float r;
	centre_and_radius(c, r);
	TerrainArea *v = get_volume();
	const float fallback = v ? v->get_global_position().y : 0.f;
	// half-way between two points of the default 8-point circle (they sit at multiples of 45 degrees), toward +X/+Z
	static const float dx = 0.92387953f, dz = 0.38268343f; // cos, sin 22.5 degrees
	// r is the farthest point from the centre, so this lies on or outside the outline in any direction
	const float x = c.x + dx * r, z = c.y + dz * r;
	return Vector3(x, draped_y(x, z, fallback), z);
}

bool ScatterOutlineEditor::radius_knob_screen(Camera3D *p_camera, Vector2 &r_screen) const {
	static constexpr float GAP_PX = 28.f; // beyond the shape's edge, so it stays clear of points at any zoom
	Vector2 cs, es;
	if (!to_screen(p_camera, centre_world(), cs) || !to_screen(p_camera, radius_world(), es)) return false;
	Vector2 d = es - cs;
	d = d.length() > 1.f ? d.normalized() : Vector2(1.f, 0.f);
	r_screen = es + d * GAP_PX;
	return true;
}

ScatterOutlineEditor::HitKind ScatterOutlineEditor::pick(Camera3D *p_camera, const Vector2 &p_mouse, int &r_index) const {
	r_index = -1;
	TerrainArea *v = get_volume();
	if (!v || !p_camera) return HIT_NONE;
	Ref<Curve3D> c = v->get_curve();
	if (c.is_null()) return HIT_NONE;
	const Transform3D xf = v->get_global_transform();
	{ // D3: the height knob of the selected path point comes first (it is drawn on top)
		Vector2 ks;
		if (height_knob_screen(p_camera, ks) && ks.distance_to(p_mouse) < PICK_PX) {
			r_index = selected;
			return HIT_HEIGHT;
		}
		Vector3 kw;
		if (width_knob_world(kw) && to_screen(p_camera, kw, ks) && ks.distance_to(p_mouse) < PICK_PX) {
			r_index = selected;
			return HIT_WIDTH;
		}
		for (int code = 0; code < 9; code++) { // the axis arrows of the point and its handles (drawn on top)
			Vector2 b, t;
			if (axis_arrow(p_camera, code, b, t) && t.distance_to(p_mouse) < PICK_PX) {
				r_index = selected;
				picked_axis = code;
				return HIT_AXIS;
			}
		}
		for (int code = 0; code < 9; code++) { // the plane squares (Godot's two-axis handles)
			PackedVector2Array q;
			if (plane_quad(p_camera, code, q) && Geometry2D::get_singleton()->is_point_in_polygon(p_mouse, q)) {
				r_index = selected;
				picked_axis = code;
				return HIT_PLANE;
			}
		}
	}
	float best = PICK_PX;
	for (int i = 0; i < c->get_point_count(); i++) {
		Vector2 s;
		if (!to_screen(p_camera, xf.xform(c->get_point_position(i)), s)) continue;
		const float d = s.distance_to(p_mouse);
		if (d < best) {
			best = d;
			r_index = i;
		}
	}
	if (r_index >= 0) return HIT_POINT;
	// D1: tangent knobs of the selected point
	for (int side = 0; side < 2 && selected >= 0; side++) {
		Vector3 tw;
		Vector2 ts;
		if (tangent_world(selected, side == 1, tw) && to_screen(p_camera, tw, ts) && ts.distance_to(p_mouse) < PICK_PX) {
			r_index = selected;
			return side == 1 ? HIT_TANGENT_OUT : HIT_TANGENT_IN;
		}
	}
	if (c->get_point_count() < (v->is_path() ? 2 : 3)) return HIT_NONE;
	Vector2 s;
	if (to_screen(p_camera, centre_world(), s) && s.distance_to(p_mouse) < PICK_PX) return HIT_CENTER;
	if (radius_knob_screen(p_camera, s) && s.distance_to(p_mouse) < PICK_PX) return HIT_RADIUS;
	return HIT_NONE;
}

bool ScatterOutlineEditor::mouse_inside_shape(Camera3D *p_camera, const Vector2 &p_mouse) const {
	TerrainArea *v = get_volume();
	Vector3 hit;
	if (!v || !ray_hit(p_camera, p_mouse, hit)) return false;
	const PackedVector2Array poly = v->get_polygon_xz();
	std::vector<sc::P2> pts;
	for (int i = 0; i < poly.size(); i++) pts.emplace_back(poly[i].x, poly[i].y);
	if (v->is_path()) { // D3: "inside" = on the path's band
		if (pts.size() < 2) return false;
		std::vector<std::vector<sc::P2>> segs;
		for (size_t i = 0; i + 1 < pts.size(); i++) segs.push_back({ pts[i], pts[i + 1] });
		float d = 1e30f;
		sc::nearest_segment(segs, sc::P2(hit.x, hit.z), &d);
		const TerrainPath *pth = Object::cast_to<TerrainPath>(v);
		return d <= std::max(1.f, pth ? 0.5f * pth->get_width() : 1.f);
	}
	return sc::point_in_polygon(pts, sc::P2(hit.x, hit.z));
}

bool ScatterOutlineEditor::point_is_smooth(int p_index) const {
	TerrainArea *v = get_volume();
	Ref<Curve3D> c = v ? v->get_curve() : Ref<Curve3D>();
	if (c.is_null() || p_index < 0 || p_index >= c->get_point_count()) return false;
	return c->get_point_in(p_index).length_squared() > 1e-8f || c->get_point_out(p_index).length_squared() > 1e-8f;
}

bool ScatterOutlineEditor::selected_is_smooth() const {
	return point_is_smooth(selected);
}

// ------------------------------------------------------------------ undo
void ScatterOutlineEditor::commit(const String &p_name, const Array &p_before, const Array &p_after, UndoRedo::MergeMode p_merge) {
	TerrainArea *v = get_volume();
	if (!v || p_before == p_after) return;
	EditorUndoRedoManager *ur = plugin ? plugin->get_undo_redo_manager() : nullptr;
	if (!ur) return; // the edit stays, it just cannot be undone
	ur->create_action(p_name, p_merge, v);
	ur->add_do_method(v, "set_curve_data", p_after);
	ur->add_undo_method(v, "set_curve_data", p_before);
	ur->commit_action(false); // already applied
}

void ScatterOutlineEditor::commit_heights(const String &p_name, const Array &p_before, const Array &p_after, int p_old_mode, UndoRedo::MergeMode p_merge) {
	TerrainPath *p = Object::cast_to<TerrainPath>(get_volume());
	if (!p) {
		commit(p_name, p_before, p_after, p_merge);
		return;
	}
	if (p_before == p_after && p_old_mode == 1) return;
	EditorUndoRedoManager *ur = plugin ? plugin->get_undo_redo_manager() : nullptr;
	if (!ur) return;
	ur->create_action(p_name, p_merge, p);
	ur->add_do_method(p, "set_height_mode", 1);
	ur->add_do_method(p, "set_curve_data", p_after);
	ur->add_undo_method(p, "set_curve_data", p_before);
	ur->add_undo_method(p, "set_height_mode", p_old_mode); // after the points: Follow terrain drapes them again
	ur->commit_action(false);
}

// ------------------------------------------------------------------ edits
void ScatterOutlineEditor::begin_drag(HitKind p_kind, int p_index, const Vector3 &p_hit) {
	TerrainArea *v = get_volume();
	if (!v) return;
	Ref<Curve3D> c = v->get_curve();
	if (c.is_null()) return;
	dragging = true;
	drag_axis = -1;
	drag_plane = -1;
	drag_name = String();
	drag_selected = selected;
	drag_kind = p_kind;
	drag_moves_node = p_kind == HIT_CENTER && !v->is_path();
	const Array original = v->get_curve_data();
	drag_before_xform = v->get_transform();
	if (drag_moves_node) recentre_origin(v);
	drag_origin = v->get_global_position();
	drag_index = p_index;
	drag_before = v->get_curve_data();
	drag_start_hit = p_hit;
	drag_height = 0.f;
	drag_old_height_mode = -1;
	drag_snap_ground = false;
	drag_waiting = false;
	const Transform3D xf = v->get_global_transform();
	drag_start_world.clear();
	drag_start_in.clear();
	drag_start_out.clear();
	for (int i = 0; i < c->get_point_count(); i++) {
		drag_start_world.push_back(xf.xform(c->get_point_position(i)));
		drag_start_in.push_back(c->get_point_in(i));
		drag_start_out.push_back(c->get_point_out(i));
	}
	drag_start_offset = v->get_stroke_offset();
	centre_and_radius(drag_centre, drag_start_radius);
	if (drag_moves_node) drag_before = original; // undo and cancel go back to before the re-centring too
}

// Puts the node's origin at the outline's centre (X/Z; its height stays) without moving anything in the world: the
// outline points and the strokes shift the other way inside it.
void ScatterOutlineEditor::recentre_origin(TerrainArea *p_area) {
	Vector2 c;
	float r;
	centre_and_radius(c, r);
	if (r <= 0.f) return;
	const Transform3D xf = p_area->get_global_transform();
	const Vector3 shift(c.x - xf.origin.x, 0.f, c.y - xf.origin.z);
	if (shift.length() < 0.01f) return;
	const Vector3 d = xf.basis.inverse().xform(shift); // the same shift in the node's own frame
	Array data = p_area->get_curve_data();
	PackedVector3Array pos = data[0];
	for (int i = 0; i < pos.size(); i++) pos.set(i, pos[i] - d);
	data[0] = pos;
	if (data.size() > 3 && data[3].get_type() == Variant::VECTOR2) data[3] = (Vector2)data[3] - Vector2(d.x, d.z); // the strokes
	p_area->set_global_position(xf.origin + shift);
	p_area->set_curve_data(data);
}

void ScatterOutlineEditor::update_drag(const Vector3 &p_hit) {
	TerrainArea *v = get_volume();
	if (!v || !dragging) return;
	if (drag_kind == HIT_CENTER && drag_moves_node)
		v->set_global_position(drag_origin + Vector3(p_hit.x - drag_start_hit.x, 0.f, p_hit.z - drag_start_hit.z));
	const Transform3D inv = v->get_global_transform().affine_inverse();
	const int n = (int)drag_start_world.size();
	PackedVector3Array pos, in, out;
	pos.resize(n);
	in.resize(n);
	out.resize(n);
	if (drag_kind == HIT_WIDTH) { // D3: the knob's distance from the centre line is the new half width
		TerrainPath *p = Object::cast_to<TerrainPath>(v);
		Vector3 w;
		Vector2 nrm;
		float width = 0.f;
		if (!p || !p->point_frame(drag_index, w, nrm, width)) return;
		const float half = std::max(0.05f, -((p_hit.x - w.x) * nrm.x + (p_hit.z - w.z) * nrm.y));
		const float base = width - p->get_point_width_offset(drag_index); // everything but this point's own offset
		p->set_point_width_offset(drag_index, std::round((2.f * half - base) * 100.f) / 100.f);
		preview_path_mesh();
		redraw();
		return;
	}
	float f = 1.f;
	if (drag_kind == HIT_RADIUS) {
		f = sc::radius_drag_factor(sc::P2(drag_centre.x, drag_centre.y), sc::P2(drag_start_hit.x, drag_start_hit.z), sc::P2(p_hit.x, p_hit.z), drag_start_radius, MIN_RADIUS);
	}
	for (int i = 0; i < n; i++) {
		Vector3 w = drag_start_world[i];
		Vector3 hi = drag_start_in[i], ho = drag_start_out[i];
		if (drag_kind == HIT_POINT && i == drag_index) {
			// moved by how far the mouse moved from where it grabbed the point (anywhere on its marker), not put under
			// the cursor: that made a mere click jump it by the grab's offset (metres, above ground at an angle)
			w = Vector3(w.x + p_hit.x - drag_start_hit.x, 0.f, w.z + p_hit.z - drag_start_hit.z);
			// a branch's mouth (its last point) snaps onto its main river's centre line when dragged near it
			if (const TerrainPath *bp = Object::cast_to<TerrainPath>(v)) {
				Vector3 on;
				float hw = 0.f;
				if (i == n - 1 && bp->is_branch() && bp->nearest_on_parent(w, on, hw) && Vector2(on.x - w.x, on.z - w.z).length() < hw + 2.f) {
					w.x = on.x;
					w.z = on.z;
				}
			}
		} else if (drag_kind == HIT_CENTER) {
			w.x += p_hit.x - drag_start_hit.x;
			w.z += p_hit.z - drag_start_hit.z;
		} else if (drag_kind == HIT_RADIUS) {
			w.x = drag_centre.x + (w.x - drag_centre.x) * f;
			w.z = drag_centre.y + (w.z - drag_centre.y) * f;
			hi *= f;
			ho *= f;
		} else if ((drag_kind == HIT_TANGENT_IN || drag_kind == HIT_TANGENT_OUT) && i == drag_index) {
			// D1: the knob follows the mouse in X/Z; the other side mirrors it so the curve stays smooth
			Vector3 local = inv.basis.xform(Vector3(p_hit.x - w.x, 0.f, p_hit.z - w.z));
			local.y = 0.f;
			if (drag_kind == HIT_TANGENT_OUT) {
				ho = local;
				hi = -local;
			} else {
				hi = local;
				ho = -local;
			}
		}
		const bool moved = (drag_kind == HIT_POINT && i == drag_index) || drag_kind == HIT_CENTER || drag_kind == HIT_RADIUS;
		// D3: a path with its own heights keeps them while it moves; everything else follows the terrain
		if (moved) {
			const bool snap = drag_snap_ground && drag_kind == HIT_POINT && i == drag_index; // P2: Ctrl puts it on the ground
			w.y = keeps_heights() && !snap ? drag_start_world[i].y : draped_y(w.x, w.z, drag_kind == HIT_POINT ? p_hit.y + v->get_surface_offset() : drag_start_world[i].y);
		}
		pos.set(i, inv.xform(w));
		in.set(i, hi);
		out.set(i, ho);
	}
	Array data;
	data.push_back(pos);
	data.push_back(in);
	data.push_back(out);
	if (drag_kind == HIT_CENTER && v->paints() && !drag_moves_node) { // E1: the strokes go with the shape (a moved node carries them)
		const Vector3 d = inv.basis.xform(Vector3(p_hit.x - drag_start_hit.x, 0.f, p_hit.z - drag_start_hit.z));
		data.push_back(drag_start_offset + Vector2(d.x, d.z));
	}
	v->set_curve_data(data);
	preview_path_mesh();
	redraw();
}

// D3: the height knob moves the point straight up or down, by the mouse's vertical movement at the point's distance.
void ScatterOutlineEditor::update_height_drag(const Vector2 &p_mouse, bool p_fine) {
	TerrainArea *v = get_volume();
	if (!v || !dragging || drag_index < 0 || drag_index >= (int)drag_start_world.size()) return;
	drag_height += (drag_start_mouse.y - p_mouse.y) * drag_metres_per_px * (p_fine ? 0.1f : 1.f);
	drag_start_mouse = p_mouse; // accumulated, so pressing or releasing Shift mid-drag does not jump
	Array data = v->get_curve_data();
	PackedVector3Array pos = data[0];
	if (drag_index >= pos.size()) return;
	Vector3 w = drag_start_world[drag_index];
	w.y += drag_height;
	pos.set(drag_index, v->get_global_transform().affine_inverse().xform(w));
	data[0] = pos;
	v->set_curve_data(data);
	preview_path_mesh();
	redraw();
}

void ScatterOutlineEditor::end_drag(bool p_commit) {
	if (!dragging) return;
	dragging = false;
	drag_axis = -1;
	drag_plane = -1;
	TerrainArea *v = get_volume();
	if (!v) return;
	TerrainPath *pth = Object::cast_to<TerrainPath>(v);
	const bool height = drag_kind == HIT_HEIGHT && pth && drag_old_height_mode >= 0;
	if (!p_commit || (height && v->get_curve_data() == drag_before)) {
		if (drag_moves_node) v->set_transform(drag_before_xform);
		v->set_curve_data(drag_before);
		if (!p_commit) selected = drag_selected;
		if (height && drag_old_height_mode != 1) pth->set_height_mode(drag_old_height_mode); // a click without a move changes nothing
		redraw();
		return;
	}
	if (height) {
		commit_heights("Change path point height", drag_before, v->get_curve_data(), drag_old_height_mode, UndoRedo::MERGE_DISABLE);
		redraw();
		return;
	}
	static const char *names[] = { "", "Move scatter volume point", "Move scatter volume", "Resize scatter volume", "Bend scatter volume curve", "Bend scatter volume curve", "Change path point height", "Change path width" };
	if (drag_moves_node) { // the node moved (and may have been re-centred): one undo step for its transform and outline
		EditorUndoRedoManager *ur = plugin ? plugin->get_undo_redo_manager() : nullptr;
		const Transform3D after_xform = v->get_transform();
		const Array after = v->get_curve_data();
		if (ur && (after_xform != drag_before_xform || after != drag_before)) {
			ur->create_action("Move scatter volume", UndoRedo::MERGE_DISABLE, v);
			ur->add_do_method(v, "set_transform", after_xform);
			ur->add_do_method(v, "set_curve_data", after);
			ur->add_undo_method(v, "set_transform", drag_before_xform);
			ur->add_undo_method(v, "set_curve_data", drag_before);
			ur->commit_action(false); // already applied
		}
		redraw();
		return;
	}
	commit(drag_name.is_empty() ? String(names[drag_kind]) : drag_name, drag_before, v->get_curve_data());
	redraw();
}

void ScatterOutlineEditor::set_point_height(int p_index, float p_world_y, const String &p_name, UndoRedo::MergeMode p_merge) {
	TerrainPath *p = Object::cast_to<TerrainPath>(get_volume());
	if (!p || !std::isfinite(p_world_y)) return;
	const Array before = p->get_curve_data();
	PackedVector3Array pos = before[0];
	if (p_index < 0 || p_index >= pos.size()) return;
	const Transform3D xf = p->get_global_transform();
	Vector3 w = xf.xform(pos[p_index]);
	w.y = p_world_y;
	pos.set(p_index, xf.affine_inverse().xform(w));
	Array after = before.duplicate();
	after[0] = pos;
	const int old = p->get_height_mode();
	if (old != 1) {
		p->set_height_mode(1);
		set_message("height_mode is now Follow curve: the path uses its points' own heights (Ctrl+Z undoes both).");
	}
	p->set_curve_data(after);
	commit_heights(p_name, before, after, old, p_merge);
	redraw();
}

// P2: a path's tangent knob moves in the horizontal plane at its own height (no jumps on slopes); Shift moves it up or
// down (the curve's slope there), Ctrl puts it on the ground. The point's handle type decides the other side.
void ScatterOutlineEditor::update_path_tangent_drag(Camera3D *p_camera, const Vector2 &p_mouse, bool p_vertical, bool p_ground) {
	TerrainPath *p = Object::cast_to<TerrainPath>(get_volume());
	if (!p || !dragging || drag_index < 0 || drag_index >= (int)drag_start_world.size() || drag_before.size() < 5) return;
	if (p_vertical) {
		drag_knob.y += (drag_start_mouse.y - p_mouse.y) * drag_metres_per_px;
	} else if (p_ground) {
		Vector3 h;
		if (ray_hit(p_camera, p_mouse, h)) drag_knob = Vector3(h.x, h.y + p->get_surface_offset(), h.z);
	} else {
		Vector3 h;
		if (ray_plane_y(p_camera, p_mouse, drag_knob.y, h)) drag_knob = h;
	}
	drag_start_mouse = p_mouse;
	apply_tangent_knob();
}

// Moves the dragged point or handle along its arrow's axis by the mouse's movement along the arrow on screen.
void ScatterOutlineEditor::update_axis_drag(const Vector2 &p_mouse, bool p_fine) {
	if (!dragging || drag_axis < 0) return;
	drag_axis_metres += (p_mouse - drag_start_mouse).dot(drag_axis_dir) / std::max(1e-4f, drag_axis_px_per_m) * (p_fine ? 0.1f : 1.f);
	drag_start_mouse = p_mouse; // accumulated, so Shift mid-drag does not jump
	const Vector3 w = drag_axis_origin + AXIS_DIR[drag_axis % 3] * drag_axis_metres;
	if (drag_axis / 3 == 0) {
		update_drag(w); // the point (Follow terrain: it stays on the ground; Follow curve: at its height)
	} else {
		drag_knob = w;
		apply_tangent_knob();
	}
}

void ScatterOutlineEditor::apply_tangent_knob() {
	TerrainPath *p = Object::cast_to<TerrainPath>(get_volume());
	if (!p || !dragging || drag_index < 0 || drag_index >= (int)drag_start_world.size() || drag_before.size() < 5) return;
	const int i = drag_index;
	const Transform3D inv = p->get_global_transform().affine_inverse();
	const Vector3 local = inv.basis.xform(drag_knob - drag_start_world[i]);
	Array data = drag_before.duplicate();
	PackedVector3Array in = data[1], out = data[2];
	PackedInt32Array modes = data[4];
	if (i >= in.size() || i >= out.size() || i >= modes.size()) return;
	int mode = modes[i];
	if (mode == TerrainPath::HANDLE_AUTO || mode == TerrainPath::HANDLE_SHARP) mode = TerrainPath::HANDLE_ALIGNED; // dragged by hand now
	const bool is_out = drag_kind == HIT_TANGENT_OUT;
	Vector3 other = is_out ? in[i] : out[i];
	if (mode == TerrainPath::HANDLE_ALIGNED && local.length() > 1e-5f) {
		float ol = other.length();
		if (ol < 1e-4f) ol = local.length();
		other = -local.normalized() * ol; // in line, own length
	}
	if (is_out) {
		out.set(i, local);
		in.set(i, other);
	} else {
		in.set(i, local);
		out.set(i, other);
	}
	modes.set(i, mode);
	data[1] = in;
	data[2] = out;
	data[4] = modes;
	p->set_curve_data(data);
	preview_path_mesh();
	redraw();
}

void ScatterOutlineEditor::set_point_handle_mode(int p_index, int p_mode) {
	TerrainPath *p = Object::cast_to<TerrainPath>(get_volume());
	if (!p) return;
	const Array before = p->get_curve_data();
	if (before.size() < 5) return;
	PackedVector3Array pos = before[0], in = before[1], out = before[2];
	PackedInt32Array modes = before[4];
	if (p_index < 0 || p_index >= modes.size()) return;
	p_mode = std::min(3, std::max(0, p_mode));
	const int old = modes[p_index];
	if (old == p_mode) return;
	if ((p_mode == TerrainPath::HANDLE_ALIGNED || p_mode == TerrainPath::HANDLE_FREE) && old == TerrainPath::HANDLE_SHARP) {
		Vector3 ti, to; // from a corner to handles you can grab: start where Auto would put them
		TerrainPath::auto_tangent(pos, p_index, p->flat_tangents(), p->is_loop(), ti, to);
		in.set(p_index, ti);
		out.set(p_index, to);
	}
	modes.set(p_index, p_mode);
	Array after = before.duplicate();
	after[1] = in;
	after[2] = out;
	after[4] = modes;
	p->set_curve_data(after);
	static const char *names[] = { "Auto", "Aligned", "Free", "Sharp" };
	commit(String("Path point handles: ") + names[p_mode], before, p->get_curve_data());
	redraw();
}

bool ScatterOutlineEditor::get_selected_depth_offset(float &r_offset) const {
	const TerrainPath *p = Object::cast_to<TerrainPath>(get_volume());
	if (!p || p->get_curve().is_null() || selected < 0 || selected >= p->get_curve()->get_point_count()) return false;
	r_offset = p->get_point_depth_offset(selected);
	return true;
}

void ScatterOutlineEditor::set_selected_depth_offset(float p_offset) {
	TerrainPath *p = Object::cast_to<TerrainPath>(get_volume());
	if (!p || !std::isfinite(p_offset) || p->get_curve().is_null() || selected < 0 || selected >= p->get_curve()->get_point_count()) return;
	const Array before = p->get_curve_data();
	p->set_point_depth_offset(selected, p_offset);
	commit("Change path point depth", before, p->get_curve_data(), UndoRedo::MERGE_ENDS);
	redraw();
}

bool ScatterOutlineEditor::get_selected_bank_value(int p_which, float &r_value, bool &r_own) const {
	const TerrainPath *p = Object::cast_to<TerrainPath>(get_volume());
	if (!p || p->get_curve().is_null() || selected < 0 || selected >= p->get_curve()->get_point_count()) return false;
	r_value = p->get_point_bank_used(selected, p_which);
	r_own = p->get_point_bank(selected, p_which) >= 0.f;
	return true;
}

void ScatterOutlineEditor::set_selected_bank_value(int p_which, float p_value) {
	TerrainPath *p = Object::cast_to<TerrainPath>(get_volume());
	if (!p || !std::isfinite(p_value) || p->get_curve().is_null() || selected < 0 || selected >= p->get_curve()->get_point_count()) return;
	const Array before = p->get_curve_data();
	p->set_point_bank(selected, p_which, std::max(0.f, p_value));
	static const char *names[] = { "Path point bank angle left", "Path point bank angle right", "Path point shoulder width left", "Path point shoulder width right" };
	commit(names[std::min(3, std::max(0, p_which))], before, p->get_curve_data(), UndoRedo::MERGE_ENDS);
	redraw();
}

void ScatterOutlineEditor::reset_selected_banks() {
	TerrainPath *p = Object::cast_to<TerrainPath>(get_volume());
	if (!p || p->get_curve().is_null() || selected < 0 || selected >= p->get_curve()->get_point_count()) return;
	const Array before = p->get_curve_data();
	for (int w = 0; w < TerrainPath::BANK_COUNT; w++)
		if (p->get_point_bank(selected, w) >= 0.f) p->set_point_bank(selected, w, -1.f);
	commit("Reset path point banks", before, p->get_curve_data());
	redraw();
}

bool ScatterOutlineEditor::get_selected_flow_speed(float &r_speed) const {
	const TerrainPath *p = Object::cast_to<TerrainPath>(get_volume());
	if (!p || p->get_curve().is_null() || selected < 0 || selected >= p->get_curve()->get_point_count()) return false;
	r_speed = p->get_point_flow_speed(selected);
	return true;
}

void ScatterOutlineEditor::set_selected_flow_speed(float p_speed) {
	TerrainPath *p = Object::cast_to<TerrainPath>(get_volume());
	if (!p || !std::isfinite(p_speed) || p->get_curve().is_null() || selected < 0 || selected >= p->get_curve()->get_point_count()) return;
	const Array before = p->get_curve_data();
	p->set_point_flow_speed(selected, p_speed);
	commit("Change path point speed", before, p->get_curve_data(), UndoRedo::MERGE_ENDS);
	redraw();
}

int ScatterOutlineEditor::get_selected_step() const {
	const TerrainPath *p = Object::cast_to<TerrainPath>(get_volume());
	if (!p || p->get_curve().is_null() || selected < 0 || selected >= p->get_curve()->get_point_count()) return -1;
	return p->get_point_step(selected);
}

void ScatterOutlineEditor::set_selected_step(int p_mode) {
	TerrainPath *p = Object::cast_to<TerrainPath>(get_volume());
	if (!p || p->get_curve().is_null() || selected < 0 || selected >= p->get_curve()->get_point_count()) return;
	const Array before = p->get_curve_data();
	if (before.size() < 7) return;
	PackedInt32Array stp = before[6];
	if (selected >= stp.size() || stp[selected] == p_mode) return;
	p->set_point_step(selected, std::min(3, std::max(0, p_mode))); // (Auto <-> Waterfall: no re-carve, no re-scatter)
	static const char *names[] = { "Auto", "Fall", "No fall", "Waterfall" };
	commit(String("Path point step: ") + names[std::min(3, std::max(0, p_mode))], before, p->get_curve_data());
	redraw();
}

float ScatterOutlineEditor::get_selected_step_value(int p_which) const {
	const TerrainPath *p = Object::cast_to<TerrainPath>(get_volume());
	if (!p || p->get_curve().is_null() || selected < 0 || selected >= p->get_curve()->get_point_count()) return -1.f;
	return p->get_point_step_value_used(selected, p_which);
}

void ScatterOutlineEditor::set_selected_step_value(int p_which, float p_value) {
	TerrainPath *p = Object::cast_to<TerrainPath>(get_volume());
	if (!p || !std::isfinite(p_value) || p->get_curve().is_null() || selected < 0 || selected >= p->get_curve()->get_point_count()) return;
	if (std::fabs(p->get_point_step_value_used(selected, p_which) - p_value) < 1e-4f) return;
	const Array before = p->get_curve_data();
	p->set_point_step_value(selected, p_which, std::max(0.f, p_value));
	static const char *names[] = { "Path point fall height", "Path point pool depth", "Path point pool length", "Path point fall throw", "Path point fall width",
		"Path point fall break-up", "Path point fall mist", "Path point fall rocks", "Path point fall thickness",
		"Path point fall core sheets", "Path point fall shell sheets", "Path point fall strand sheets" };
	commit(names[std::min(11, std::max(0, p_which))], before, p->get_curve_data(), UndoRedo::MERGE_ENDS);
	redraw();
}

int ScatterOutlineEditor::get_selected_sound_mode() const {
	const TerrainPath *p = Object::cast_to<TerrainPath>(get_volume());
	if (!p || p->get_curve().is_null() || selected < 0 || selected >= p->get_curve()->get_point_count()) return -1;
	return p->get_point_sound_mode(selected);
}

void ScatterOutlineEditor::set_selected_sound_mode(int p_mode) {
	TerrainPath *p = Object::cast_to<TerrainPath>(get_volume());
	if (!p || p->get_curve().is_null() || selected < 0 || selected >= p->get_curve()->get_point_count()) return;
	if (p->get_point_sound_mode(selected) == p_mode) return;
	const Array before = p->get_curve_data();
	p->set_point_sound_mode(selected, p_mode);
	static const char *names[] = { "Auto", "Calm", "Rapids", "Fall", "Silent" };
	commit(String("Path point sound: ") + names[std::min(4, std::max(0, p_mode))], before, p->get_curve_data());
	redraw();
}

void ScatterOutlineEditor::add_sound_marker_here() {
	TerrainPath *p = Object::cast_to<TerrainPath>(get_volume());
	if (!p || p->get_mesh_type() != 2) return;
	Ref<Curve3D> c = p->get_curve();
	if (c.is_null() || c->get_point_count() < 2) return;
	Vector3 at;
	if (selected >= 0 && selected < c->get_point_count()) at = p->get_global_transform().xform(c->get_point_position(selected));
	else {
		const PackedVector3Array cl = p->get_centerline(2.f);
		at = cl.size() > 0 ? cl[cl.size() / 2] : p->get_global_position();
	}
	p->add_sound_marker(at);
}

void ScatterOutlineEditor::add_branch_here() {
	TerrainPath *p = Object::cast_to<TerrainPath>(get_volume());
	if (!p || p->get_path_mode() != 1) return;
	Ref<Curve3D> c = p->get_curve();
	if (c.is_null() || c->get_point_count() < 2) return;
	Vector3 at;
	if (selected >= 0 && selected < c->get_point_count()) at = p->get_global_transform().xform(c->get_point_position(selected));
	else {
		const PackedVector3Array cl = p->get_centerline(2.f);
		at = cl.size() > 0 ? cl[cl.size() / 2] : p->get_global_position();
	}
	if (TerrainPath *b = p->add_branch(at)) set_message(String("Added '") + String(b->get_name()) + "': drag its points; its last point ends on the river. Select it in the Scene dock to edit it.");
}

bool ScatterOutlineEditor::get_selected_bank(float &r_freeboard, int &r_side, float &r_widen) const {
	const TerrainPath *p = Object::cast_to<TerrainPath>(get_volume());
	if (!p || selected < 0 || !p->get_point_freeboard(selected, r_freeboard, r_side)) return false;
	r_widen = p->suggest_widen(selected);
	return true;
}

void ScatterOutlineEditor::widen_selected() {
	TerrainPath *p = Object::cast_to<TerrainPath>(get_volume());
	if (!p || selected < 0) return;
	const float w = p->suggest_widen(selected);
	if (w <= 0.f) return;
	set_point_width_offset(selected, p->get_point_width_offset(selected) + w, UndoRedo::MERGE_DISABLE);
	set_message(String("Widened this point by ") + String::num(w, 1) + " m. Simulate again to see the new water.");
}

String ScatterOutlineEditor::fix_all_spills() {
	TerrainPath *p = Object::cast_to<TerrainPath>(get_volume());
	if (!p || !p->has_bank_report()) return String();
	EditorUndoRedoManager *ur = plugin ? plugin->get_undo_redo_manager() : nullptr;
	if (p->uses_simulated_levels()) {
		const Array before = p->get_curve_data();
		if (before.size() < 4) return String();
		PackedFloat32Array w = before[3];
		int changed = 0;
		for (int i = 0; i < w.size(); i++) {
			const float add = p->suggest_widen(i);
			if (add <= 0.f) continue;
			w.set(i, w[i] + add);
			changed++;
		}
		if (changed == 0) return "Nothing spills.";
		Array after = before.duplicate();
		after[3] = w;
		p->set_curve_data(after);
		commit("Widen river to hold the water", before, p->get_curve_data());
		redraw();
		return String("Widened ") + String::num_int64(changed) + (changed == 1 ? " point" : " points") + ". Simulate again to check.";
	}
	// fixed-level water: widening doesn't lower it, the level itself must come down
	const float lv = p->suggest_water_level();
	if (!std::isfinite(lv) || lv >= p->get_water_level() - 0.005f) return "Nothing spills.";
	if (ur) {
		ur->create_action("Lower river water level", UndoRedo::MERGE_DISABLE, p);
		ur->add_do_property(p, "water_level", lv);
		ur->add_undo_property(p, "water_level", p->get_water_level());
		ur->commit_action();
	} else {
		p->set_water_level(lv);
	}
	redraw();
	return String("water_level lowered to ") + String::num(lv, 2) + " m to stay under the banks.";
}

int ScatterOutlineEditor::get_selected_handle_mode() const {
	const TerrainPath *p = Object::cast_to<TerrainPath>(get_volume());
	if (!p || p->get_curve().is_null() || selected < 0 || selected >= p->get_curve()->get_point_count()) return -1;
	return p->get_point_handle_mode(selected);
}

void ScatterOutlineEditor::set_selected_handle_mode(int p_mode) {
	if (selected >= 0) set_point_handle_mode(selected, p_mode);
}

void ScatterOutlineEditor::smooth_all() {
	TerrainPath *p = Object::cast_to<TerrainPath>(get_volume());
	if (!p) return;
	const Array before = p->get_curve_data();
	if (before.size() < 5) return;
	PackedInt32Array modes = before[4];
	for (int i = 0; i < modes.size(); i++) modes.set(i, TerrainPath::HANDLE_AUTO);
	Array after = before.duplicate();
	after[4] = modes;
	p->set_curve_data(after);
	commit("Smooth path", before, p->get_curve_data());
	redraw();
}

void ScatterOutlineEditor::set_point_width_offset(int p_index, float p_offset, UndoRedo::MergeMode p_merge) {
	TerrainPath *p = Object::cast_to<TerrainPath>(get_volume());
	if (!p || !std::isfinite(p_offset)) return;
	Ref<Curve3D> c = p->get_curve();
	if (c.is_null() || p_index < 0 || p_index >= c->get_point_count()) return;
	const Array before = p->get_curve_data();
	p->set_point_width_offset(p_index, p_offset);
	commit("Change path width", before, p->get_curve_data(), p_merge);
	redraw();
}

bool ScatterOutlineEditor::get_selected_width(float &r_offset, float &r_width) const {
	const TerrainPath *p = Object::cast_to<TerrainPath>(get_volume());
	Vector3 w;
	Vector2 nrm;
	if (!p || !p->point_frame(selected, w, nrm, r_width)) return false;
	r_offset = p->get_point_width_offset(selected);
	return true;
}

void ScatterOutlineEditor::set_selected_width_offset(float p_offset) {
	set_point_width_offset(selected, p_offset, UndoRedo::MERGE_ENDS);
}

bool ScatterOutlineEditor::get_selected_height(float &r_height, float &r_ground) const {
	TerrainArea *v = get_volume();
	if (!v || !v->is_path()) return false;
	Ref<Curve3D> c = v->get_curve();
	if (c.is_null() || selected < 0 || selected >= c->get_point_count()) return false;
	const Vector3 w = v->get_global_transform().xform(c->get_point_position(selected));
	r_height = w.y - v->get_surface_offset();
	TerrainScatter *ts = v->get_scatter();
	r_ground = ts ? ts->get_terrain_height(w) : NAN;
	return true;
}

void ScatterOutlineEditor::set_selected_height(float p_height) {
	TerrainArea *v = get_volume();
	if (!v || !v->is_path()) return;
	set_point_height(selected, p_height + v->get_surface_offset(), "Set path point height", UndoRedo::MERGE_ENDS);
}

void ScatterOutlineEditor::selected_to_ground() {
	float h, g;
	if (!get_selected_height(h, g)) return;
	if (!std::isfinite(g)) {
		set_message("No terrain under this point.");
		return;
	}
	set_selected_height(g);
}

Array ScatterOutlineEditor::with_point(const Array &p_before, int p_at, const Vector3 &p_local, const Vector3 &p_in, const Vector3 &p_out) const {
	PackedVector3Array pos = p_before[0], in = p_before[1], out = p_before[2];
	const int n = pos.size();
	const TerrainArea *line = get_volume();
	const bool wrap = line && !line->is_open_line(); // a closed line: the first point comes after the last
	pos.insert(p_at, p_local);
	in.insert(p_at, p_in);
	out.insert(p_at, p_out);
	Array after;
	after.push_back(pos);
	after.push_back(in);
	after.push_back(out);
	if (p_before.size() > 3) { // D3: a new path point gets the width offset of its neighbours (their average)
		PackedFloat32Array w = p_before[3];
		w.resize(n);
		float o = 0.f;
		if (n > 0) {
			const int a = std::max(0, std::min(n - 1, p_at - 1)), b = wrap ? p_at % n : std::max(0, std::min(n - 1, p_at));
			o = 0.5f * (w[a] + w[b]);
		}
		w.insert(p_at, o);
		after.push_back(w);
	}
	if (p_before.size() > 4) { // P2: a new path point is smooth (Auto) and its tangents come from its neighbours
		PackedInt32Array m = p_before[4];
		m.resize(n);
		m.insert(p_at, TerrainPath::HANDLE_AUTO);
		after.push_back(m);
	}
	if (p_before.size() > 5) { // P8: the neighbours' average depth offset
		PackedFloat32Array dep = p_before[5];
		dep.resize(n);
		float o = 0.f;
		if (n > 0) {
			const int a = std::max(0, std::min(n - 1, p_at - 1)), b = wrap ? p_at % n : std::max(0, std::min(n - 1, p_at));
			o = 0.5f * (dep[a] + dep[b]);
		}
		dep.insert(p_at, o);
		after.push_back(dep);
	}
	if (p_before.size() > 6) { // stepped bed: a new point is Auto
		PackedInt32Array stp = p_before[6];
		stp.resize(n);
		stp.insert(p_at, 0);
		after.push_back(stp);
	}
	for (int e = 7; e < p_before.size(); e++) { // a Fall's height and pool: automatic
		if (e == TerrainPath::CURVE_DATA_STRETCHES) {
			after.push_back(TerrainPath::moved_stretch_points(p_before[e], p_at, true));
			continue;
		}
		PackedFloat32Array a = p_before[e];
		const int old = a.size();
		a.resize(n);
		for (int i = old; i < n; i++) a.set(i, -1.f);
		float o = -1.f;
		const TerrainPath *pth = Object::cast_to<TerrainPath>(line);
		const int bank = e - TerrainPath::CURVE_DATA_BANKS;
		if (pth && n > 0 && bank >= 0 && bank < TerrainPath::BANK_COUNT) { // between points with banks of their own: their average
			const int i0 = std::max(0, std::min(n - 1, p_at - 1)), i1 = wrap ? p_at % n : std::max(0, std::min(n - 1, p_at));
			if (a[i0] >= 0.f || a[i1] >= 0.f) {
				auto used = [&](int i) {
					const float v = a[i] >= 0.f ? (float)a[i] : pth->get_point_bank_used(-1, bank); // (-1: the path's own)
					return bank <= TerrainPath::BANK_ANGLE_RIGHT && v <= 0.f ? 89.f : v; // (an angle of 0 is no limit)
				};
				o = 0.5f * (used(i0) + used(i1));
			}
		}
		a.insert(p_at, o);
		after.push_back(a);
	}
	return after;
}

void ScatterOutlineEditor::insert_point(const Vector3 &p_hit) {
	TerrainArea *v = get_volume();
	if (!v) return;
	Ref<Curve3D> c = v->get_curve();
	if (c.is_null()) return;
	const Array before = v->get_curve_data();
	const PackedVector3Array pos0 = before[0], in0 = before[1], out0 = before[2];
	const int n = pos0.size();
	const Transform3D xf = v->get_global_transform();
	const Transform3D inv = xf.affine_inverse();
	int insert_at = n; // fewer than 2 points: just append
	float curve_y = NAN;
	if (n >= 2) {
		const bool open = v->is_open_line(); // D3: no segment from the last point back to the first
		std::vector<std::vector<sc::P2>> segs(open ? n - 1 : n);
		std::vector<std::vector<float>> seg_y(segs.size()); // D3: the curve's own height along each segment
		for (int i = 0; i < (int)segs.size(); i++) {
			const int j = (i + 1) % n;
			const Vector3 p0 = pos0[i], p3 = pos0[j];
			const Vector3 p1 = p0 + out0[i], p2 = p3 + in0[j];
			for (int s = 0; s <= 12; s++) {
				const Vector3 w = xf.xform(bezier(p0, p1, p2, p3, s / 12.f));
				segs[i].emplace_back(w.x, w.z);
				seg_y[i].push_back(w.y);
			}
		}
		insert_at = sc::nearest_segment(segs, sc::P2(p_hit.x, p_hit.z)) + 1;
		{ // the height where the new point lands on the curve (closest sample of its segment)
			const std::vector<sc::P2> &sg = segs[insert_at - 1];
			float best = 1e30f;
			for (size_t s = 0; s < sg.size(); s++) {
				const float d = std::hypot(sg[s].x - p_hit.x, sg[s].z - p_hit.z);
				if (d < best) {
					best = d;
					curve_y = seg_y[insert_at - 1][s];
				}
			}
		}
		if (open) { // a click beyond either end extends the path there
			const Vector3 first = xf.xform(pos0[0]), last = xf.xform(pos0[n - 1]);
			const Vector3 second = xf.xform(pos0[1]), before_last = xf.xform(pos0[n - 2]);
			const Vector2 h(p_hit.x, p_hit.z);
			if (insert_at == 1 && Vector2(first.x - second.x, first.z - second.z).dot(h - Vector2(first.x, first.z)) > 0.f) {
				insert_at = 0;
				curve_y = first.y; // extending: the end's height
			}
			if (insert_at == n - 1 && Vector2(last.x - before_last.x, last.z - before_last.z).dot(h - Vector2(last.x, last.z)) > 0.f) {
				insert_at = n;
				curve_y = last.y;
			}
		}
	}
	const float y = keeps_heights() && std::isfinite(curve_y) ? curve_y : draped_y(p_hit.x, p_hit.z, p_hit.y + v->get_surface_offset());
	const Vector3 w(p_hit.x, y, p_hit.z);
	const Vector3 local = inv.xform(w);
	Vector3 tin, tout;
	if (n >= 2) {
		const int prev = v->is_open_line() ? std::max(0, insert_at - 1) : (insert_at - 1 + n) % n;
		const int next = v->is_open_line() ? std::min(n - 1, insert_at) : insert_at % n;
		const bool smooth = out0[prev].length_squared() > 1e-8f || in0[next].length_squared() > 1e-8f;
		if (smooth) {
			const Vector3 a = pos0[prev], b = pos0[next];
			const sc::P2 t = sc::smooth_tangent(sc::P2(a.x, a.z), sc::P2(b.x, b.z));
			tout = Vector3(t.x, 0.f, t.z);
			tin = -tout;
		}
	}
	const Array after = with_point(before, insert_at, local, tin, tout);
	v->set_curve_data(after);
	selected = insert_at;
	commit("Add scatter volume point", before, after);
	redraw();
}

void ScatterOutlineEditor::delete_point(int p_index) {
	TerrainArea *v = get_volume();
	if (!v) return;
	const Array before = v->get_curve_data();
	PackedVector3Array pos = before[0], in = before[1], out = before[2];
	if (p_index < 0 || p_index >= pos.size()) return;
	if (pos.size() <= (v->is_open_line() ? 2 : 3)) {
		set_message(v->is_path() && !v->is_open_line() ? "A closed path needs at least 3 points, so this point cannot be deleted." : v->is_path() ? "A path needs at least 2 points, so this point cannot be deleted." : "A volume needs at least 3 points, so this point cannot be deleted.");
		return;
	}
	pos.remove_at(p_index);
	in.remove_at(p_index);
	out.remove_at(p_index);
	Array after;
	after.push_back(pos);
	after.push_back(in);
	after.push_back(out);
	if (before.size() > 3) { // D3: the point's width offset goes with it
		PackedFloat32Array w = before[3];
		if (p_index < w.size()) w.remove_at(p_index);
		after.push_back(w);
	}
	if (before.size() > 4) { // P2: and its handle type
		PackedInt32Array m = before[4];
		if (p_index < m.size()) m.remove_at(p_index);
		after.push_back(m);
	}
	if (before.size() > 5) { // P8: its depth offset
		PackedFloat32Array dep = before[5];
		if (p_index < dep.size()) dep.remove_at(p_index);
		after.push_back(dep);
	}
	if (before.size() > 6) { // and its step mode
		PackedInt32Array stp = before[6];
		if (p_index < stp.size()) stp.remove_at(p_index);
		after.push_back(stp);
	}
	for (int e = 7; e < before.size(); e++) { // and a Fall's height and pool
		if (e == TerrainPath::CURVE_DATA_STRETCHES) {
			after.push_back(TerrainPath::moved_stretch_points(before[e], p_index, false));
			continue;
		}
		PackedFloat32Array a = before[e];
		if (p_index < a.size()) a.remove_at(p_index);
		after.push_back(a);
	}
	v->set_curve_data(after);
	selected = std::min(p_index, (int)pos.size() - 1); // the next point: Delete again goes on with it, not with the node
	hover_kind = HIT_NONE;
	commit("Delete scatter volume point", before, after);
	redraw();
}

void ScatterOutlineEditor::toggle_smooth(int p_index) {
	TerrainArea *v = get_volume();
	if (!v) return;
	const Array before = v->get_curve_data();
	const PackedVector3Array pos = before[0];
	PackedVector3Array in = before[1], out = before[2];
	const int n = pos.size();
	if (p_index < 0 || p_index >= n) return;
	if (point_is_smooth(p_index)) {
		in.set(p_index, Vector3());
		out.set(p_index, Vector3());
	} else {
		const bool open = v->is_open_line(); // D3: an end point uses its one neighbour
		const Vector3 a = open ? pos[std::max(0, p_index - 1)] : pos[(p_index - 1 + n) % n];
		const Vector3 b = open ? pos[std::min(n - 1, p_index + 1)] : pos[(p_index + 1) % n];
		const sc::P2 t = sc::smooth_tangent(sc::P2(a.x, a.z), sc::P2(b.x, b.z));
		out.set(p_index, Vector3(t.x, 0.f, t.z));
		in.set(p_index, Vector3(-t.x, 0.f, -t.z));
	}
	Array after;
	after.push_back(pos);
	after.push_back(in);
	after.push_back(out);
	v->set_curve_data(after);
	commit(point_is_smooth(p_index) ? "Make scatter volume point smooth" : "Make scatter volume point sharp", before, after);
	redraw();
}

void ScatterOutlineEditor::scale_about_centre(float p_factor) {
	TerrainArea *v = get_volume();
	if (!v) return;
	Vector2 ctr;
	float r;
	centre_and_radius(ctr, r);
	if (r * p_factor < MIN_RADIUS) return;
	const Array before = v->get_curve_data();
	PackedVector3Array pos = before[0], in = before[1], out = before[2];
	const Transform3D xf = v->get_global_transform();
	const Transform3D inv = xf.affine_inverse();
	for (int i = 0; i < pos.size(); i++) {
		Vector3 w = xf.xform(pos[i]);
		w.x = ctr.x + (w.x - ctr.x) * p_factor;
		w.z = ctr.y + (w.z - ctr.y) * p_factor;
		if (!keeps_heights()) w.y = draped_y(w.x, w.z, w.y);
		pos.set(i, inv.xform(w));
		in.set(i, in[i] * p_factor);
		out.set(i, out[i] * p_factor);
	}
	Array after;
	after.push_back(pos);
	after.push_back(in);
	after.push_back(out);
	v->set_curve_data(after);
	commit("Resize scatter volume", before, after, UndoRedo::MERGE_ENDS); // one undo step per wheel gesture
	redraw();
}

void ScatterOutlineEditor::toggle_smooth_selected() {
	if (selected < 0) return;
	if (const TerrainPath *p = Object::cast_to<TerrainPath>(get_volume())) { // P2: sharp <-> auto
		set_point_handle_mode(selected, p->get_point_handle_mode(selected) == TerrainPath::HANDLE_SHARP ? TerrainPath::HANDLE_AUTO : TerrainPath::HANDLE_SHARP);
		return;
	}
	toggle_smooth(selected);
}

void ScatterOutlineEditor::delete_selected() {
	if (selected >= 0) delete_point(selected);
}

void ScatterOutlineEditor::reset_to_circle(float p_radius) {
	TerrainArea *v = get_volume();
	if (!v) return;
	const Array before = v->get_curve_data();
	const float old_radius = v->get_shape_radius();
	v->set_shape_radius(p_radius);
	v->reset_to_circle(v->get_shape_radius());
	const Array after = v->get_curve_data();
	selected = -1;
	EditorUndoRedoManager *ur = plugin ? plugin->get_undo_redo_manager() : nullptr;
	if (ur) {
		ur->create_action("Reset scatter volume to circle", UndoRedo::MERGE_DISABLE, v);
		ur->add_do_method(v, "set_shape_radius", v->get_shape_radius());
		ur->add_do_method(v, "set_curve_data", after);
		ur->add_undo_method(v, "set_shape_radius", old_radius);
		ur->add_undo_method(v, "set_curve_data", before);
		ur->commit_action(false);
	}
	redraw();
}

// ------------------------------------------------------------------ extrude (Alt+drag, paths)
// Alt+drag on a point pulls a new point out of it. From an end the path grows; from any other point a branch starts
// there. Alt can be let go once the drag runs. A click without a drag only selects the point.
static constexpr float EXTRUDE_DRAG_PX = 6.f;

// Keeps a key from reaching Godot's own shortcut as well (Delete deletes the node): returning STOP alone doesn't.
static void swallow_key(Camera3D *p_camera) {
	Viewport *sub = p_camera ? p_camera->get_viewport() : nullptr; // the 3D view's SubViewport
	Node *holder = sub ? sub->get_parent() : nullptr;
	Viewport *window = holder ? holder->get_viewport() : nullptr; // the editor window it is in
	if (window) window->set_input_as_handled();
}

int ScatterOutlineEditor::pick_point(Camera3D *p_camera, const Vector2 &p_mouse) const {
	TerrainArea *v = get_volume();
	Ref<Curve3D> c = v ? v->get_curve() : Ref<Curve3D>();
	if (c.is_null() || !p_camera) return -1;
	const Transform3D xf = v->get_global_transform();
	int found = -1;
	float best = PICK_PX;
	for (int i = 0; i < c->get_point_count(); i++) {
		Vector2 s;
		if (!to_screen(p_camera, xf.xform(c->get_point_position(i)), s)) continue;
		const float d = s.distance_to(p_mouse);
		if (d < best) {
			best = d;
			found = i;
		}
	}
	return found;
}

bool ScatterOutlineEditor::is_end_point(int p_index) const {
	TerrainArea *v = get_volume();
	Ref<Curve3D> c = v ? v->get_curve() : Ref<Curve3D>();
	return c.is_valid() && v->is_open_line() && (p_index == 0 || p_index == c->get_point_count() - 1);
}

bool ScatterOutlineEditor::drag_target(Camera3D *p_camera, const Vector2 &p_mouse, float p_level, bool p_ground, Vector3 &r_hit) const {
	if (is_path() && keeps_heights() && !p_ground) return ray_plane_y(p_camera, p_mouse, p_level, r_hit);
	return ray_hit(p_camera, p_mouse, r_hit);
}

void ScatterOutlineEditor::cancel_extrude() {
	if (!extrude_armed && extrude_index < 0) return;
	extrude_armed = false;
	extrude_index = -1;
	extrude_branch = false;
	hover_kind = HIT_NONE;
	hover_index = -1;
	redraw();
}

void ScatterOutlineEditor::arm_extrude(bool p_on) {
	if (extrude_armed == p_on || extrude_index >= 0) return;
	extrude_armed = p_on;
	hover_kind = HIT_NONE;
	hover_index = -1;
	redraw();
}

// The mouse moved while a point is pressed. Returns PASS once an end's pull became an ordinary point drag.
int32_t ScatterOutlineEditor::extrude_motion(Camera3D *p_camera, const Ref<InputEventMouseMotion> &p_event) {
	TerrainArea *v = get_volume();
	Ref<Curve3D> c = v ? v->get_curve() : Ref<Curve3D>();
	if (c.is_null() || extrude_index >= c->get_point_count()) {
		cancel_extrude();
		return STOP;
	}
	if (!p_event->get_button_mask().has_flag(MOUSE_BUTTON_MASK_LEFT)) { // released outside the viewport
		if (extrude_branch) finish_extrude_branch();
		else extrude_index = -1;
		return STOP;
	}
	const Vector2 mp = p_event->get_position();
	if (!extrude_branch && mp.distance_to(extrude_press) < EXTRUDE_DRAG_PX) return STOP;
	const Vector3 from = v->get_global_transform().xform(c->get_point_position(extrude_index));
	const bool ground = p_event->is_command_or_control_pressed();
	const TerrainPath *path = Object::cast_to<TerrainPath>(v);
	Vector3 hit;
	if (!is_end_point(extrude_index)) { // a branch: only its line is shown until the release
		// a river's branch follows the terrain whatever this river does; other paths keep this one's height mode
		const bool ok = path && path->get_path_mode() == 1 ? ray_hit(p_camera, mp, hit) : drag_target(p_camera, mp, from.y, ground, hit);
		if (ok) {
			extrude_branch = true;
			extrude_to = hit;
			redraw();
		}
		return STOP;
	}
	if (!drag_target(p_camera, mp, from.y, ground, hit)) return STOP;
	const Array before = v->get_curve_data();
	const int n = c->get_point_count();
	const int old = extrude_index;
	const int at = old == 0 ? 0 : n;
	const float y = keeps_heights() ? from.y : draped_y(hit.x, hit.z, hit.y + v->get_surface_offset());
	const Vector3 local = v->get_global_transform().affine_inverse().xform(Vector3(hit.x, y, hit.z));
	cancel_extrude();
	v->set_curve_data(with_point(before, at, local, Vector3(), Vector3()));
	selected = at;
	begin_drag(HIT_POINT, at, hit); // from here it is the new end being dragged: one undo step, Esc takes it back
	drag_before = before;
	drag_selected = old;
	drag_name = "Extrude path";
	return PASS;
}

int32_t ScatterOutlineEditor::extrude_button(Camera3D *p_camera, const Ref<InputEventMouseButton> &p_event) {
	const MouseButton button = p_event->get_button_index();
	if (extrude_index >= 0) { // a point is pressed
		if (button == MOUSE_BUTTON_LEFT && !p_event->is_pressed()) {
			if (extrude_branch) finish_extrude_branch();
			else extrude_index = -1; // a click
			redraw();
		} else if (button == MOUSE_BUTTON_RIGHT && p_event->is_pressed()) {
			cancel_extrude();
		}
		return STOP;
	}
	if (button != MOUSE_BUTTON_LEFT || !p_event->is_pressed()) return PASS;
	if (!p_event->is_alt_pressed() || p_event->is_shift_pressed() || p_event->is_command_or_control_pressed()) return PASS;
	const int idx = pick_point(p_camera, p_event->get_position());
	if (idx < 0) return PASS; // a normal viewport click
	selected = idx;
	extrude_index = idx;
	extrude_armed = true;
	extrude_branch = false;
	extrude_press = p_event->get_position();
	redraw();
	return STOP;
}

void ScatterOutlineEditor::finish_extrude_branch() {
	TerrainPath *p = Object::cast_to<TerrainPath>(get_volume());
	const int index = extrude_index;
	const Vector3 to = extrude_to;
	cancel_extrude();
	Ref<Curve3D> c = p ? p->get_curve() : Ref<Curve3D>();
	if (c.is_null() || index < 0 || index >= c->get_point_count()) return;
	const Vector3 from = p->get_global_transform().xform(c->get_point_position(index));
	int pulled = 0;
	TerrainPath *b = p->extrude_branch(from, to, pulled);
	if (!b) return;
	if (volume_id == b->get_instance_id()) { // already switched to it
		selected = pulled;
	} else {
		select_point_of = b->get_instance_id();
		select_point = pulled;
	}
	set_message(String("Added '") + String(b->get_name()) + "'. Alt+drag its end to continue it.");
}

// ------------------------------------------------------------------ input
int32_t ScatterOutlineEditor::gui_input(Camera3D *p_camera, const Ref<InputEvent> &p_event) {
	TerrainArea *v = get_volume();
	if (!enabled || !v || !p_camera || p_event.is_null()) return PASS;

	Ref<InputEventKey> key = p_event;
	if (key.is_valid()) {
		if (dragging && key->is_pressed() && key->get_keycode() == KEY_ESCAPE) {
			end_drag(false);
			return STOP;
		}
		if (extrude_index >= 0 && key->is_pressed() && key->get_keycode() == KEY_ESCAPE) {
			swallow_key(p_camera);
			cancel_extrude();
			return STOP;
		}
		if (key->get_keycode() == KEY_ALT && v->is_path() && !dragging) { // show at once what Alt+drag does
			arm_extrude(key->is_pressed() && (int64_t)Input::get_singleton()->get_mouse_button_mask() == 0);
			return PASS;
		}
		// Delete / Backspace: the selected point. Never let it through to Godot then: it would delete the whole node.
		if ((key->get_keycode() == KEY_DELETE || key->get_keycode() == KEY_BACKSPACE) && (int64_t)key->get_modifiers_mask() == 0) {
			Ref<Curve3D> c = v->get_curve();
			const bool has_point = c.is_valid() && selected >= 0 && selected < c->get_point_count();
			if (!has_point && !dragging && extrude_index < 0) return PASS;
			swallow_key(p_camera);
			if (key->is_pressed() && !key->is_echo() && has_point && !dragging && extrude_index < 0) delete_point(selected);
			return STOP;
		}
		return PASS;
	}

	Ref<InputEventMouseMotion> mm = p_event;
	if (mm.is_valid()) {
		if (extrude_index >= 0 && extrude_motion(p_camera, mm) == STOP) return STOP;
		if (dragging) {
			if (!(mm->get_button_mask().has_flag(MOUSE_BUTTON_MASK_LEFT))) { // the release happened outside the viewport
				end_drag(true);
				return PASS;
			}
			if (drag_axis >= 0) { // an X / Y / Z arrow
				update_axis_drag(mm->get_position(), mm->is_shift_pressed());
				return STOP;
			}
			if (drag_plane >= 0) { // a two-axis square
				update_plane_drag(p_camera, mm->get_position(), mm->is_shift_pressed());
				return STOP;
			}
			if (drag_kind == HIT_HEIGHT) {
				update_height_drag(mm->get_position(), mm->is_shift_pressed());
				return STOP;
			}
			if (v->is_path() && (drag_kind == HIT_TANGENT_IN || drag_kind == HIT_TANGENT_OUT)) {
				update_path_tangent_drag(p_camera, mm->get_position(), mm->is_shift_pressed(), mm->is_command_or_control_pressed());
				return STOP;
			}
			if (drag_waiting) {
				if (mm->get_position().distance_to(drag_press_mouse) < DRAG_DEAD_PX) return STOP;
				drag_waiting = false;
			}
			if (v->is_path() && drag_kind == HIT_POINT && keeps_heights()) {
				// P2: Follow curve: the point slides on the plane at its own height (no jump onto a slope), the same
				// plane its grab was measured on; Ctrl: it sits on the ground there
				drag_snap_ground = mm->is_command_or_control_pressed();
				Vector3 hit;
				if (drag_index >= 0 && drag_index < (int)drag_start_world.size() && ray_plane_y(p_camera, mm->get_position(), drag_start_world[drag_index].y, hit)) update_drag(hit);
				return STOP;
			}
			Vector3 hit;
			if (ray_hit(p_camera, mm->get_position(), hit)) update_drag(hit);
			return STOP;
		}
		arm_extrude(v->is_path() && mm->is_alt_pressed() && (int64_t)mm->get_button_mask() == 0); // Alt may have changed elsewhere
		int idx = -1;
		HitKind k = HIT_NONE;
		if (extrude_armed) { // only points count
			idx = pick_point(p_camera, mm->get_position());
			if (idx >= 0) k = HIT_POINT;
		} else {
			k = pick(p_camera, mm->get_position(), idx);
		}
		const int ax = k == HIT_AXIS || k == HIT_PLANE ? picked_axis : -1;
		if (k != hover_kind || idx != hover_index || ax != hover_axis) {
			hover_kind = k;
			hover_index = idx;
			hover_axis = ax;
			redraw();
		}
		return PASS;
	}

	Ref<InputEventMouseButton> mb = p_event;
	if (mb.is_null()) return PASS;
	const MouseButton button = mb->get_button_index();
	const Vector2 mp = mb->get_position();

	if (v->is_path() && !dragging && extrude_button(p_camera, mb) == STOP) return STOP;
	if (dragging) {
		if (button == MOUSE_BUTTON_LEFT && !mb->is_pressed()) {
			end_drag(true);
			return STOP;
		}
		if (button == MOUSE_BUTTON_RIGHT && mb->is_pressed()) {
			end_drag(false);
			return STOP;
		}
		return STOP;
	}

	// D3: Alt+wheel over a path point (or its height knob): raise / lower it, 0.1 m a step (Shift: 1 m)
	if ((button == MOUSE_BUTTON_WHEEL_UP || button == MOUSE_BUTTON_WHEEL_DOWN) && mb->is_alt_pressed() && v->is_path()) {
		int idx = -1;
		const HitKind k = pick(p_camera, mp, idx);
		if (k != HIT_POINT && k != HIT_HEIGHT) return PASS;
		if (!mb->is_pressed()) return STOP;
		Ref<Curve3D> c = v->get_curve();
		if (c.is_null() || idx < 0 || idx >= c->get_point_count()) return STOP;
		selected = idx;
		const float step = (mb->is_shift_pressed() ? 1.f : 0.1f) * (button == MOUSE_BUTTON_WHEEL_UP ? 1.f : -1.f);
		const float y = v->get_global_transform().xform(c->get_point_position(idx)).y;
		set_point_height(idx, y + step, "Change path point height", UndoRedo::MERGE_ENDS); // one undo step per wheel gesture
		return STOP;
	}

	// D3: Ctrl+wheel over a path point (or its width knob): its width offset, 0.1 m a step (Shift: 1 m)
	if ((button == MOUSE_BUTTON_WHEEL_UP || button == MOUSE_BUTTON_WHEEL_DOWN) && mb->is_command_or_control_pressed() && v->is_path()) {
		int idx = -1;
		const HitKind k = pick(p_camera, mp, idx);
		if (k == HIT_POINT || k == HIT_WIDTH) {
			if (!mb->is_pressed()) return STOP;
			const TerrainPath *pth = Object::cast_to<TerrainPath>(v);
			selected = idx;
			const float step = (mb->is_shift_pressed() ? 1.f : 0.1f) * (button == MOUSE_BUTTON_WHEEL_UP ? 1.f : -1.f);
			set_point_width_offset(idx, std::round((pth->get_point_width_offset(idx) + step) * 100.f) / 100.f, UndoRedo::MERGE_ENDS);
			return STOP;
		}
	}

	// Ctrl+wheel over the shape: resize in steps
	if ((button == MOUSE_BUTTON_WHEEL_UP || button == MOUSE_BUTTON_WHEEL_DOWN) && mb->is_command_or_control_pressed()) {
		if (!mb->is_pressed() || !mouse_inside_shape(p_camera, mp)) return PASS;
		scale_about_centre(button == MOUSE_BUTTON_WHEEL_UP ? WHEEL_STEP : 1.f / WHEEL_STEP);
		return STOP;
	}

	if (button != MOUSE_BUTTON_LEFT || !mb->is_pressed()) return PASS;
	if (mb->is_command_or_control_pressed()) return PASS; // Ctrl+click stays a normal viewport click (Ctrl+wheel resizes)

	int idx = -1;
	const HitKind k = pick(p_camera, mp, idx);

	if (mb->is_alt_pressed()) return PASS; // Alt+drag on a path's point: extrude_button
	if (mb->is_shift_pressed()) {
		Vector3 hit;
		if (!ray_hit(p_camera, mp, hit)) return PASS;
		insert_point(hit);
		return STOP;
	}
	if (k == HIT_POINT && mb->is_double_click()) {
		selected = idx;
		toggle_smooth_selected();
		return STOP;
	}
	if (v->is_path() && (k == HIT_TANGENT_IN || k == HIT_TANGENT_OUT)) { // P2: 3D handle drag
		begin_drag(k, idx, Vector3());
		if (!dragging || !tangent_world(idx, k == HIT_TANGENT_OUT, drag_knob)) {
			end_drag(false);
			return STOP;
		}
		drag_start_mouse = mp;
		drag_metres_per_px = metres_per_px(p_camera, drag_knob);
		redraw();
		return STOP;
	}
	if (k == HIT_AXIS) { // drag along one world axis: the point (X, Z) or one of its handles (X, Y, Z)
		const int code = picked_axis;
		Vector2 b, t;
		Vector3 o;
		float ppm = 1.f;
		if (!axis_arrow(p_camera, code, b, t, &o, &ppm)) return STOP;
		const int target = code / 3;
		begin_drag(target == 0 ? HIT_POINT : (target == 2 ? HIT_TANGENT_OUT : HIT_TANGENT_IN), idx, o);
		if (!dragging) return STOP;
		drag_axis = code;
		drag_axis_dir = (t - b).normalized();
		drag_axis_px_per_m = ppm;
		drag_axis_metres = 0.f;
		drag_axis_origin = o;
		drag_knob = o;
		drag_start_mouse = mp;
		redraw();
		return STOP;
	}
	if (k == HIT_PLANE) { // drag on two world axes: the point (X-Z) or one of its handles
		const int code = picked_axis;
		PackedVector2Array q;
		Vector3 o;
		if (!plane_quad(p_camera, code, q, &o)) return STOP;
		const int target = code / 3;
		begin_drag(target == 0 ? HIT_POINT : (target == 2 ? HIT_TANGENT_OUT : HIT_TANGENT_IN), idx, o);
		if (!dragging) return STOP;
		const Vector3 n = AXIS_DIR[code % 3];
		const Vector3 ro = p_camera->project_ray_origin(mp), rd = p_camera->project_ray_normal(mp);
		const float dn = rd.dot(n);
		if (std::fabs(dn) < 1e-4f) {
			end_drag(false);
			return STOP;
		}
		drag_plane = code;
		drag_plane_last = ro + rd * ((o - ro).dot(n) / dn); // where the square was grabbed
		drag_plane_move = Vector3();
		drag_axis_origin = o;
		drag_knob = o;
		redraw();
		return STOP;
	}
	if (k == HIT_NONE) return PASS; // normal viewport click (selection, ...)
	if (k == HIT_HEIGHT) { // D3: vertical drag of the selected path point
		TerrainPath *pth = Object::cast_to<TerrainPath>(v);
		if (!pth) return PASS;
		begin_drag(k, idx, Vector3());
		if (!dragging || idx < 0 || idx >= (int)drag_start_world.size()) return STOP;
		drag_start_mouse = mp;
		drag_metres_per_px = metres_per_px(p_camera, drag_start_world[idx]);
		drag_old_height_mode = pth->get_height_mode();
		if (drag_old_height_mode != 1) {
			pth->set_height_mode(1); // the points' own heights from now on (undone with the drag)
			set_message("height_mode is now Follow curve: the path uses its points' own heights (Ctrl+Z undoes both).");
		}
		redraw();
		return STOP;
	}
	Vector3 hit;
	if (!ray_hit(p_camera, mp, hit)) return PASS;
	if (k == HIT_POINT) {
		selected = idx;
		// Follow curve: the grab is measured on the point's height plane, as the drag's motion is (else on the ground)
		Vector3 on_plane;
		const PackedVector3Array pts = v->get_curve_data().size() > 0 ? PackedVector3Array(v->get_curve_data()[0]) : PackedVector3Array();
		if (v->is_path() && keeps_heights() && idx >= 0 && idx < pts.size() && ray_plane_y(p_camera, mp, v->get_global_transform().xform(pts[idx]).y, on_plane)) hit = on_plane;
	}
	begin_drag(k, idx, hit);
	drag_waiting = dragging;
	drag_press_mouse = mp;
	redraw();
	return STOP;
}

// ------------------------------------------------------------------ drawing
namespace {
struct Pen {
	Control *ov;
	Camera3D *cam;
	// Draws a world-space closed polyline, split where it goes behind the camera.
	void closed_line(const std::vector<Vector3> &p_world, const Color &p_color, float p_width, bool p_shadow) const {
		if (p_world.size() < 2) return;
		PackedVector2Array run;
		auto flush = [&]() {
			if (run.size() >= 2) {
				if (p_shadow) ov->draw_polyline(run, Color(0, 0, 0, 0.55f), p_width + 2.5f, true);
				ov->draw_polyline(run, p_color, p_width, true);
			}
			run.clear();
		};
		for (size_t i = 0; i <= p_world.size(); i++) {
			Vector2 s;
			if (to_screen(cam, p_world[i % p_world.size()], s)) run.push_back(s);
			else flush();
		}
		flush();
	}
	// D3: the same for an open polyline
	void open_line(const std::vector<Vector3> &p_world, const Color &p_color, float p_width, bool p_shadow) const {
		if (p_world.size() < 2) return;
		PackedVector2Array run;
		auto flush = [&]() {
			if (run.size() >= 2) {
				if (p_shadow) ov->draw_polyline(run, Color(0, 0, 0, 0.55f), p_width + 2.5f, true);
				ov->draw_polyline(run, p_color, p_width, true);
			}
			run.clear();
		};
		for (const Vector3 &w : p_world) {
			Vector2 s;
			if (to_screen(cam, w, s)) run.push_back(s);
			else flush();
		}
		flush();
	}
};
} // namespace

void ScatterOutlineEditor::draw(Control *p_overlay, Camera3D *p_camera, bool p_handles) {
	TerrainArea *v = get_volume();
	if (!enabled || !v || !p_overlay || !p_camera || !v->is_inside_tree()) return;
	Ref<Curve3D> c = v->get_curve();
	if (c.is_null()) return;
	const Transform3D xf = v->get_global_transform();
	const float fallback_y = xf.origin.y;
	const Pen pen{ p_overlay, p_camera };

	const Color base = !v->get_enabled() ? Color(0.62f, 0.62f, 0.62f) : (v->is_sculpt() ? Color(1.f, 0.6f, 0.2f) : v->is_patch() ? Color(0.78f, 0.45f, 1.f) : v->is_protect() ? Color(0.35f, 0.6f, 1.f) : v->is_lake() ? Color(0.25f, 0.65f, 0.95f) : (v->is_hole() ? Color(0.95f, 0.33f, 0.28f) : Color(0.35f, 0.88f, 0.45f)));

	// outline draped on the terrain, sampled about every metre
	const PackedVector2Array poly = v->get_polygon_xz();
	std::vector<sc::P2> pts;
	pts.reserve(poly.size());
	for (int i = 0; i < poly.size(); i++) pts.emplace_back(poly[i].x, poly[i].y);
	if (TerrainPath *pth = Object::cast_to<TerrainPath>(v)) { // D3: centre line thick, edges thin
		const Color pc = !v->get_enabled() ? Color(0.62f, 0.62f, 0.62f) : (pth->get_path_mode() == 1 ? Color(0.3f, 0.8f, 0.95f) : Color(0.95f, 0.72f, 0.3f));
		const PackedVector3Array cl = v->get_draped_outline(1.f, 1500);
		std::vector<Vector3> centre(cl.ptr(), cl.ptr() + cl.size());
		pen.open_line(centre, pc, 3.f, true);
		// P6: which way it flows: chevrons along the centre line, spring and mouth at the ends (rivers)
		if (centre.size() >= 3) {
			const bool upstream = pth->get_path_mode() == 1 && pth->get_mesh_type() == 2 && pth->get_water_flow_direction() == 1;
			const int count = std::max(2, std::min(12, (int)centre.size() / 20));
			for (int k = 1; k <= count; k++) {
				const int i = std::min((int)centre.size() - 2, std::max(1, (int)((float)k / (count + 1) * (centre.size() - 1))));
				Vector2 a, b, s;
				if (!to_screen(p_camera, centre[i - 1], a) || !to_screen(p_camera, centre[i + 1], b) || !to_screen(p_camera, centre[i], s)) continue;
				Vector2 d = b - a;
				if (d.length() < 1e-3f) continue;
				d = d.normalized() * (upstream ? -1.f : 1.f);
				const Vector2 perp(-d.y, d.x);
				PackedVector2Array chev;
				chev.push_back(s - d * 5.f + perp * 6.f);
				chev.push_back(s + d * 6.f);
				chev.push_back(s - d * 5.f - perp * 6.f);
				p_overlay->draw_polyline(chev, Color(0, 0, 0, 0.6f), 4.f, true);
				p_overlay->draw_polyline(chev, Color(1, 1, 1, 0.9f), 2.f, true);
			}
		}
		PackedVector3Array l, r;
		if (pth->shows_edges()) pth->get_draped_edges(1.f, l, r);
		pen.open_line(std::vector<Vector3>(l.ptr(), l.ptr() + l.size()), Color(pc.r, pc.g, pc.b, 0.7f), 1.5f, false);
		pen.open_line(std::vector<Vector3>(r.ptr(), r.ptr() + r.size()), Color(pc.r, pc.g, pc.b, 0.7f), 1.5f, false);
		if (pth->has_bank_report()) { // P6: bank check: ticks where the water gets over (red) or close to (yellow) a bank
			PackedVector3Array red, yellow;
			pth->get_bank_marks(red, yellow);
			for (int pass = 0; pass < 2; pass++) {
				const PackedVector3Array &pts = pass == 0 ? yellow : red;
				const Color col = pass == 0 ? Color(1.f, 0.82f, 0.25f) : Color(1.f, 0.25f, 0.2f);
				for (int i = 0; i < pts.size(); i++) {
					Vector2 s;
					if (!to_screen(p_camera, pts[i], s)) continue;
					p_overlay->draw_circle(s, 3.5f, Color(0, 0, 0, 0.55f), true, -1.f, true);
					p_overlay->draw_circle(s, 2.5f, col, true, -1.f, true);
				}
			}
		}
		if (pth->has_simulation()) { // P4: where the simulated river overflows its channel
			const PackedVector3Array ov = pth->get_sim_overflow_points();
			for (int i = 0; i < ov.size(); i++) {
				Vector2 s;
				if (!to_screen(p_camera, ov[i], s)) continue;
				p_overlay->draw_circle(s, 7.f, Color(0, 0, 0, 0.6f), true, -1.f, true);
				p_overlay->draw_circle(s, 5.5f, Color(1.f, 0.22f, 0.18f), true, -1.f, true);
			}
		}
		if (pth->get_height_mode() == 1) { // own heights: a thin line from each point down (or up) to the ground
			for (int i = 0; i < c->get_point_count(); i++) {
				const Vector3 w = xf.xform(c->get_point_position(i));
				const float g = draped_y(w.x, w.z, NAN) - v->get_surface_offset();
				if (!std::isfinite(g)) continue;
				pen.open_line({ w, Vector3(w.x, g, w.z) }, Color(1, 1, 1, 0.45f), 1.f, true);
			}
		}
	} else if (pts.size() >= 3) {
		// where edge_falloff (scatter) or feather (protect, D5) begins
		const float inset = v->is_scatter() || v->is_patch() ? v->get_edge_falloff() : (v->is_protect() || (v->is_sculpt() && v->get_clip_to_outline()) ? v->get_feather() : 0.f);
		sc::Hasher key;
		key.word(v->get_instance_id());
		key.word(TerrainScatter::ground_revision);
		key.bytes(poly.ptr(), (size_t)poly.size() * sizeof(Vector2));
		key.f(inset);
		key.f(v->get_surface_offset());
		key.f(fallback_y);
		const uint64_t now = Time::get_singleton()->get_ticks_usec();
		if (draped.key != key.h || now - draped.usec > 2000000) { // (now and then anyway: the terrain can be changed by others)
			draped = Draped();
			draped.key = key.h;
			draped.usec = now;
			for (const sc::P2 &s : sc::resample_closed(pts, 1.f, 1500)) draped.outline.emplace_back(s.x, draped_y(s.x, s.z, fallback_y), s.z);
			if (inset > 0.f) {
				const TypedArray<PackedVector2Array> inner = Geometry2D::get_singleton()->offset_polygon(poly, -inset, Geometry2D::JOIN_ROUND);
				for (int k = 0; k < inner.size(); k++) {
					const PackedVector2Array ring = inner[k];
					std::vector<sc::P2> rp;
					for (int i = 0; i < ring.size(); i++) rp.emplace_back(ring[i].x, ring[i].y);
					std::vector<Vector3> rw;
					for (const sc::P2 &s : sc::resample_closed(rp, 1.f, 1000)) rw.emplace_back(s.x, draped_y(s.x, s.z, fallback_y), s.z);
					draped.inner.push_back(std::move(rw));
				}
			}
		}
		const std::vector<Vector3> &world = draped.outline;
		bool all_front = true;
		for (const Vector3 &w : world) all_front = all_front && !p_camera->is_position_behind(w);

		// soft fill (only when the whole outline is in front of the camera and projects to a valid polygon)
		if (all_front) {
			PackedVector2Array screen;
			const size_t step = std::max<size_t>(1, world.size() / 300);
			for (size_t i = 0; i < world.size(); i += step) screen.push_back(p_camera->unproject_position(world[i]));
			if (screen.size() >= 3 && !Geometry2D::get_singleton()->triangulate_polygon(screen).is_empty()) {
				p_overlay->draw_colored_polygon(screen, Color(base.r, base.g, base.b, 0.10f));
			}
		}
		pen.closed_line(world, base, 3.f, true);

		for (const std::vector<Vector3> &rw : draped.inner) pen.closed_line(rw, Color(base.r, base.g, base.b, 0.55f), 1.5f, false);
	}

	if (!p_handles) return; // E1
	// a path's handles show on the clicked (selected) point only
	// D1: tangent knobs of the selected smooth point (drag to bend); drawn under the point handles
	if (selected >= 0 && selected < c->get_point_count()) {
		Vector2 ps;
		if (to_screen(p_camera, xf.xform(c->get_point_position(selected)), ps)) {
			for (int side = 0; side < 2; side++) {
				Vector3 tw;
				Vector2 ts;
				if (!tangent_world(selected, side == 1, tw) || !to_screen(p_camera, tw, ts)) continue;
				const HitKind kind = side == 1 ? HIT_TANGENT_OUT : HIT_TANGENT_IN;
				const bool hot = hover_kind == kind || (dragging && drag_kind == kind);
				if (v->is_path()) { // P2: free in 3D, so show where the knob is over the ground
					const float g = draped_y(tw.x, tw.z, NAN) - v->get_surface_offset();
					Vector2 gs;
					if (std::isfinite(g) && std::fabs(tw.y - g) > 0.05f && to_screen(p_camera, Vector3(tw.x, g, tw.z), gs)) {
						p_overlay->draw_line(ts, gs, Color(1, 1, 1, 0.35f), 1.f, true);
					}
				}
				p_overlay->draw_line(ps, ts, Color(0, 0, 0, 0.6f), 3.5f, true);
				p_overlay->draw_line(ps, ts, Color(1.f, 0.85f, 0.2f, 0.9f), 1.5f, true);
				const float r = hot ? 7.f : 5.f;
				PackedVector2Array d;
				d.push_back(ts + Vector2(0, -r));
				d.push_back(ts + Vector2(r, 0));
				d.push_back(ts + Vector2(0, r));
				d.push_back(ts + Vector2(-r, 0));
				p_overlay->draw_colored_polygon(d, hot ? Color(1, 1, 1) : Color(1.f, 0.85f, 0.2f));
			}
		}
	}

	// point handles: circle = smooth, square = sharp
	for (int i = 0; i < c->get_point_count(); i++) {
		Vector2 s;
		if (!to_screen(p_camera, xf.xform(c->get_point_position(i)), s)) continue;
		const bool hot = (hover_kind == HIT_POINT && hover_index == i) || (dragging && drag_kind == HIT_POINT && drag_index == i);
		const float r = hot ? HANDLE_PX + 2.f : HANDLE_PX;
		const Color fill = (i == selected) ? Color(1.f, 0.85f, 0.2f) : (hot ? Color(1, 1, 1) : base);
		if (point_is_smooth(i)) {
			p_overlay->draw_circle(s, r + 1.5f, Color(0, 0, 0, 0.7f), true, -1.f, true);
			p_overlay->draw_circle(s, r, fill, true, -1.f, true);
		} else {
			p_overlay->draw_rect(Rect2(s - Vector2(r + 1.5f, r + 1.5f), Vector2(2.f * r + 3.f, 2.f * r + 3.f)), Color(0, 0, 0, 0.7f));
			p_overlay->draw_rect(Rect2(s - Vector2(r, r), Vector2(2.f * r, 2.f * r)), fill);
		}
	}

	Ref<Font> font = p_overlay->get_theme_default_font();
	const int fsize = p_overlay->get_theme_default_font_size();
	auto text = [&](const Vector2 &p_pos, const String &p_text, HorizontalAlignment p_align, float p_width, const Color &p_col) {
		if (font.is_null()) return;
		p_overlay->draw_string_outline(font, p_pos, p_text, p_align, p_width, fsize, 4, Color(0, 0, 0, 0.8f));
		p_overlay->draw_string(font, p_pos, p_text, p_align, p_width, fsize, p_col);
	};

	// a path's zones: a line in the zone's colour beside every part, with its name
	if (TerrainPath *zp = Object::cast_to<TerrainPath>(v)) {
		static const Color COLORS[] = { Color(1.f, 0.45f, 0.35f), Color(1.f, 0.85f, 0.25f), Color(0.45f, 0.9f, 0.5f), Color(0.45f, 0.75f, 1.f), Color(0.85f, 0.55f, 1.f), Color(1.f, 0.65f, 0.85f) };
		for (const TerrainPath::ZoneMark &m : zp->get_zone_marks()) {
			const Color col = COLORS[m.zone % 6];
			pen.open_line(m.line, col, 2.5f, true);
			Vector2 s;
			if (!m.line.empty() && to_screen(p_camera, m.line[m.line.size() / 2], s)) text(s + Vector2(6.f, -6.f), m.name, HORIZONTAL_ALIGNMENT_LEFT, -1.f, col);
		}
	}

	// the points' numbers, when a stretch of a mesh along the path names them
	if (TerrainPath *np = Object::cast_to<TerrainPath>(v)) {
		if (!np->get_stretch_points().is_empty()) {
			for (int i = 0; i < c->get_point_count(); i++) {
				Vector2 s;
				if (to_screen(p_camera, xf.xform(c->get_point_position(i)), s)) text(s + Vector2(-24.f, 5.f), String::num_int64(i + 1), HORIZONTAL_ALIGNMENT_LEFT, -1.f, Color(1.f, 0.95f, 0.6f));
			}
		}
	}

	// P6: where a river starts and ends
	if (TerrainPath *dp = Object::cast_to<TerrainPath>(v)) {
		if (dp->get_path_mode() == 1 && c->get_point_count() >= 2) {
			const bool upstream = dp->get_mesh_type() == 2 && dp->get_water_flow_direction() == 1;
			const int first = 0, last = c->get_point_count() - 1;
			Vector2 s;
			if (to_screen(p_camera, xf.xform(c->get_point_position(upstream ? last : first)), s)) text(s + Vector2(-20.f, -14.f), "spring", HORIZONTAL_ALIGNMENT_LEFT, -1.f, Color(0.7f, 0.9f, 1.f));
			if (to_screen(p_camera, xf.xform(c->get_point_position(upstream ? first : last)), s)) text(s + Vector2(-20.f, -14.f), "mouth", HORIZONTAL_ALIGNMENT_LEFT, -1.f, Color(0.7f, 0.9f, 1.f));
		}
	}

	// stepped bed: each fall's lip (cyan, with its height), and the points set to Fall / No fall
	if (TerrainPath *fp = Object::cast_to<TerrainPath>(v)) {
		if (fp->uses_bed_steps()) {
			const PackedVector3Array fm = fp->get_step_fall_marks();
			const PackedFloat32Array fh = fp->get_step_fall_heights();
			const Color cy(0.35f, 0.95f, 1.f);
			for (int i = 0; i < fm.size(); i++) {
				Vector2 s;
				if (!to_screen(p_camera, fm[i], s)) continue;
				PackedVector2Array tri; // a small downward arrow: the bed drops here
				tri.push_back(s + Vector2(-6.f, -4.f));
				tri.push_back(s + Vector2(6.f, -4.f));
				tri.push_back(s + Vector2(0.f, 5.f));
				tri.push_back(s + Vector2(-6.f, -4.f));
				p_overlay->draw_polyline(tri, Color(0, 0, 0, 0.7f), 4.f, true);
				p_overlay->draw_polyline(tri, cy, 2.f, true);
				if (i < fh.size()) text(s + Vector2(9.f, 5.f), String::num(fh[i], 1) + " m", HORIZONTAL_ALIGNMENT_LEFT, -1.f, cy);
			}
			static const char *tags[] = { "", "fall", "no fall", "waterfall" };
			for (int i = 0; i < c->get_point_count(); i++) {
				const int m = fp->get_point_step(i);
				Vector2 s;
				if (m == TerrainPath::STEP_MODE_AUTO || !to_screen(p_camera, xf.xform(c->get_point_position(i)), s)) continue;
				const Color tc = m == TerrainPath::STEP_MODE_FALL ? cy : m == TerrainPath::STEP_MODE_WATERFALL ? Color(0.8f, 0.92f, 1.f) : Color(1.f, 0.75f, 0.45f);
				text(s + Vector2(10.f, 18.f), tags[m], HORIZONTAL_ALIGNMENT_LEFT, -1.f, tc);
			}
		}
	}

	// P6: at every river point, how far the water stays below its lower bank
	if (TerrainPath *bp = Object::cast_to<TerrainPath>(v)) {
		if (bp->has_bank_report()) {
			for (int i = 0; i < c->get_point_count(); i++) {
				float f;
				int side;
				Vector2 s;
				if (!bp->get_point_freeboard(i, f, side) || !to_screen(p_camera, xf.xform(c->get_point_position(i)), s)) continue;
				const Color col = f < 0.f ? Color(1.f, 0.35f, 0.3f) : (f < 0.15f ? Color(1.f, 0.82f, 0.3f) : Color(0.55f, 0.95f, 0.55f));
				const String t = f < 0.f ? String("spills ") + String::num(-f, 2) + " m" : String("+") + String::num(f, 2) + " m";
				text(s + Vector2(11.f, 16.f), t, HORIZONTAL_ALIGNMENT_LEFT, -1.f, col);
			}
		}
	}

	// D3: height knob of the selected path point (drag up / down) and its height
	Vector2 knob;
	if (height_knob_screen(p_camera, knob)) {
		const Vector2 ps = knob + Vector2(0.f, HEIGHT_KNOB_PX);
		const bool hot = hover_kind == HIT_HEIGHT || (dragging && drag_kind == HIT_HEIGHT);
		const Color kc = hot ? Color(1, 1, 1) : AXIS_COL[1]; // the point's Y axis
		p_overlay->draw_line(ps - Vector2(0.f, HANDLE_PX), knob, Color(0, 0, 0, 0.6f), 3.5f, true);
		p_overlay->draw_line(ps - Vector2(0.f, HANDLE_PX), knob, kc, 1.5f, true);
		const float r = hot ? 8.f : 6.5f;
		for (int dir = -1; dir <= 1; dir += 2) { // two arrow heads: up and down
			PackedVector2Array tri;
			tri.push_back(knob + Vector2(0.f, dir * (r + 2.f)));
			tri.push_back(knob + Vector2(-r, dir * 1.f));
			tri.push_back(knob + Vector2(r, dir * 1.f));
			PackedVector2Array ol = tri;
			ol.push_back(tri[0]);
			p_overlay->draw_colored_polygon(tri, kc);
			p_overlay->draw_polyline(ol, Color(0, 0, 0, 0.7f), 1.f, true);
		}
		if (const TerrainPath *pth = Object::cast_to<TerrainPath>(v); pth && pth->get_carve()) { // which side is left (Banks in Path tools)
			Vector3 w;
			Vector2 nrm, sp;
			float width = 0.f;
			if (pth->point_frame(selected, w, nrm, width))
				for (int side = 0; side < 2; side++) {
					const float off = (side == 0 ? -1.f : 1.f) * (0.5f * width + 0.5f); // (point_frame's normal points right)
					Vector3 q(w.x + nrm.x * off, 0.f, w.z + nrm.y * off);
					q.y = keeps_heights() ? w.y : draped_y(q.x, q.z, w.y);
					if (to_screen(p_camera, q, sp)) text(sp + Vector2(-20.f, -10.f), side == 0 ? "L" : "R", HORIZONTAL_ALIGNMENT_CENTER, 40.f, Color(1.f, 0.85f, 0.45f));
				}
		}
		Vector3 kw;
		Vector2 ks;
		if (width_knob_world(kw) && to_screen(p_camera, kw, ks)) { // D3: width knob on the edge
			const bool whot = hover_kind == HIT_WIDTH || (dragging && drag_kind == HIT_WIDTH);
			const Color wc = whot ? Color(1, 1, 1) : Color(0.45f, 0.95f, 1.f);
			p_overlay->draw_line(ps, ks, Color(0, 0, 0, 0.6f), 3.5f, true);
			p_overlay->draw_line(ps, ks, wc, 1.5f, true);
			const float wr = whot ? 7.f : 5.5f;
			p_overlay->draw_circle(ks, wr + 1.5f, Color(0, 0, 0, 0.7f), true, -1.f, true);
			p_overlay->draw_circle(ks, wr, wc, true, -1.f, true);
			float off, wid;
			if (get_selected_width(off, wid)) {
				String t = String("width ") + String::num(wid, 2) + " m";
				if (off != 0.f) t += String("  (point ") + (off > 0.f ? "+" : "") + String::num(off, 2) + " m)";
				text(ks + Vector2(12.f, 18.f), t, HORIZONTAL_ALIGNMENT_LEFT, -1.f, Color(0.75f, 0.97f, 1.f));
			}
		}
		float h, g;
		if (get_selected_height(h, g)) {
			String t = String::num(h, 2) + " m";
			if (std::isfinite(g)) t += String("  (") + (h - g >= 0.f ? "+" : "") + String::num(h - g, 2) + " m over ground)";
			if (!keeps_heights()) t += String::utf8("  ·  follows the terrain");
			static const char *hm[] = { "auto", "aligned", "free", "sharp" };
			const int mode = get_selected_handle_mode();
			if (mode >= 0) t += String::utf8("  ·  ") + hm[mode] + " handles";
			text(knob + Vector2(14.f, 5.f), t, HORIZONTAL_ALIGNMENT_LEFT, -1.f, Color(1, 1, 1));
		}
	}

	// plane squares (under the arrows), coloured by the axis they are normal to, as in Godot's move gizmo
	for (int code = 0; code < 9; code++) {
		PackedVector2Array q;
		if (!plane_quad(p_camera, code, q)) continue;
		const bool hot = (hover_kind == HIT_PLANE && hover_axis == code) || (dragging && drag_plane == code);
		const Color ac = AXIS_COL[code % 3];
		p_overlay->draw_colored_polygon(q, hot ? Color(1, 1, 1, 0.75f) : Color(ac.r, ac.g, ac.b, 0.45f));
		PackedVector2Array ol = q;
		ol.push_back(q[0]);
		p_overlay->draw_polyline(ol, hot ? Color(1, 1, 1) : Color(ac.r, ac.g, ac.b, 0.95f), 1.5f, true);
		if (hot) {
			static const char *names[] = { "Y-Z", "X-Z", "X-Y" };
			String lbl = names[code % 3];
			if (dragging && drag_plane == code) lbl += String("  ") + String::num(drag_plane_move.length(), 2) + " m";
			text(q[2] + Vector2(6.f, 4.f), lbl, HORIZONTAL_ALIGNMENT_LEFT, -1.f, Color(1, 1, 1));
		}
	}
	// axis arrows: X (red) and Z (blue) on the selected path point, X / Y / Z on its handles; drag one to move along
	// that axis only
	for (int code = 0; code < 9; code++) {
		Vector2 b, t;
		if (!axis_arrow(p_camera, code, b, t)) continue;
		const int axis = code % 3;
		const bool hot = (hover_kind == HIT_AXIS && hover_axis == code) || (dragging && drag_axis == code);
		const Color col = hot ? Color(1, 1, 1) : AXIS_COL[axis];
		const Vector2 d = (t - b).normalized(), nrm(-d.y, d.x);
		const Vector2 from = b + d * (code < 3 ? HANDLE_PX + 3.f : 6.f);
		const float ah = hot ? 9.f : 7.5f;
		p_overlay->draw_line(from, t - d * ah, Color(0, 0, 0, 0.6f), 4.f, true);
		p_overlay->draw_line(from, t - d * ah, col, 2.f, true);
		PackedVector2Array tri;
		tri.push_back(t);
		tri.push_back(t - d * ah * 1.6f + nrm * ah * 0.7f);
		tri.push_back(t - d * ah * 1.6f - nrm * ah * 0.7f);
		PackedVector2Array ol = tri;
		ol.push_back(tri[0]);
		p_overlay->draw_colored_polygon(tri, col);
		p_overlay->draw_polyline(ol, Color(0, 0, 0, 0.7f), 1.f, true);
		static const char *names[] = { "X", "Y", "Z" };
		if (hot) {
			String lbl = names[axis];
			if (dragging && drag_axis == code) lbl += String(" ") + (drag_axis_metres >= 0.f ? "+" : "") + String::num(drag_axis_metres, 2) + " m";
			text(t + d * 6.f + Vector2(4.f, 4.f), lbl, HORIZONTAL_ALIGNMENT_LEFT, -1.f, col);
		}
	}

	if (c->get_point_count() >= 3) {
		// centre (move) and radius (resize) handles
		Vector2 s;
		const bool centre_hot = hover_kind == HIT_CENTER || (dragging && drag_kind == HIT_CENTER);
		if (to_screen(p_camera, centre_world(), s)) {
			const float r = centre_hot ? 10.f : 8.f;
			const Color col = centre_hot ? Color(1, 1, 1) : base;
			p_overlay->draw_circle(s, r + 1.5f, Color(0, 0, 0, 0.7f), true, -1.f, true);
			p_overlay->draw_circle(s, r, col, false, 2.f, true);
			p_overlay->draw_line(s - Vector2(r + 4.f, 0), s + Vector2(r + 4.f, 0), col, 2.f, true);
			p_overlay->draw_line(s - Vector2(0, r + 4.f), s + Vector2(0, r + 4.f), col, 2.f, true);
			// live instance estimate under the shape
			String label;
			if (!v->get_enabled()) label = "disabled";
			else if (TerrainPath *pth = Object::cast_to<TerrainPath>(v)) {
				static const char *names[] = { "road", "river", "path" };
				label = String(names[std::min(2, std::max(0, pth->get_path_mode()))]) + String::utf8("  ·  ") + String::num_int64((int64_t)std::lround(pth->get_length())) + " m";
			}
			else if (v->is_protect()) label = v->get_also_block_scatter() ? "protect terrain + hole" : "protect terrain";
			else if (v->is_sculpt()) label = "paint";
			else if (v->is_patch()) label = (v->get_profile().is_valid() ? String("patch") + String::utf8("  ·  ~") : String("patch (no profile)") + String::utf8("  ·  ~")) + with_commas((int64_t)std::llround(v->estimate_instance_count())) + " instances";
			else if (v->is_lake()) label = v->has_lake_level() ? String("lake") + String::utf8("  ·  ") + "water at " + String::num(v->get_lake_water_level(), 2) + " m" : String("lake");
			else if (v->is_hole()) label = "hole";
			else label = String("~") + with_commas((int64_t)std::llround(v->estimate_instance_count())) + " instances";
			if (v->get_enabled() && v->picks_layers()) label += String::utf8("  ·  ") + String::num_int64(v->get_affected_layers().size()) + (v->get_affected_layers().size() == 1 ? " layer" : " layers");
			label += String::utf8("  ·  ") + String::num_int64(c->get_point_count()) + " points";
			text(s + Vector2(-200.f, 30.f), label, HORIZONTAL_ALIGNMENT_CENTER, 400.f, Color(1, 1, 1));
		}
		const bool radius_hot = hover_kind == HIT_RADIUS || (dragging && drag_kind == HIT_RADIUS);
		Vector2 edge;
		if (radius_knob_screen(p_camera, s)) {
			const float r = radius_hot ? 10.f : 8.f;
			// a thin dashed lead from the shape's edge to the diamond, so it reads as part of this volume
			if (to_screen(p_camera, radius_world(), edge)) p_overlay->draw_dashed_line(edge, s, Color(base, 0.6f), 1.5f, 4.f, true, true);
			PackedVector2Array diamond;
			diamond.push_back(s + Vector2(0, -r));
			diamond.push_back(s + Vector2(r, 0));
			diamond.push_back(s + Vector2(0, r));
			diamond.push_back(s + Vector2(-r, 0));
			PackedVector2Array outline = diamond;
			outline.push_back(diamond[0]);
			p_overlay->draw_colored_polygon(diamond, radius_hot ? Color(1, 1, 1) : base);
			p_overlay->draw_polyline(outline, Color(0, 0, 0, 0.7f), 1.5f, true);
		}
	}

	if (extrude_armed) {
		const Color green(0.45f, 1.f, 0.5f);
		const TerrainPath *ep = Object::cast_to<TerrainPath>(v);
		const bool river = ep && ep->get_path_mode() == 1;
		if (extrude_branch && ep && extrude_index >= 0 && extrude_index < c->get_point_count()) { // the branch to be
			const Vector3 a = xf.xform(c->get_point_position(extrude_index));
			const Vector2 d(extrude_to.x - a.x, extrude_to.z - a.z);
			const float len = d.length();
			if (len > 0.05f) {
				const Vector2 side = Vector2(-d.y, d.x) / len * 0.5f * ep->branch_width();
				const bool level = !river && keeps_heights();
				const int steps = std::min(400, std::max(2, (int)std::ceil(len)));
				std::vector<Vector3> line[3];
				for (int i = 0; i <= steps; i++) {
					const float t = (float)i / steps;
					for (int k = 0; k < 3; k++) {
						const float o = (float)(k - 1);
						Vector3 w(a.x + d.x * t + side.x * o, a.y + (extrude_to.y - a.y) * t, a.z + d.y * t + side.y * o);
						if (!level) w.y = draped_y(w.x, w.z, w.y);
						line[k].push_back(w);
					}
				}
				pen.open_line(line[0], Color(green, 0.7f), 1.5f, false);
				pen.open_line(line[2], Color(green, 0.7f), 1.5f, false);
				pen.open_line(line[1], green, 3.f, true);
				Vector2 s;
				if (to_screen(p_camera, line[1].back(), s)) {
					p_overlay->draw_circle(s, HANDLE_PX + 3.5f, Color(0, 0, 0, 0.7f), true, -1.f, true);
					p_overlay->draw_circle(s, HANDLE_PX + 2.f, green, true, -1.f, true);
					text(s + Vector2(14.f, 5.f), String("branch  ") + String::num(len, 1) + " m", HORIZONTAL_ALIGNMENT_LEFT, -1.f, green);
				}
			}
		}
		for (int i = 0; i < c->get_point_count(); i++) { // a ring on every point that can be pulled
			Vector2 s;
			if (!to_screen(p_camera, xf.xform(c->get_point_position(i)), s)) continue;
			const bool hot = extrude_index == i || (extrude_index < 0 && hover_kind == HIT_POINT && hover_index == i);
			p_overlay->draw_circle(s, HANDLE_PX + 6.f, green, false, hot ? 3.f : 1.5f, true);
			if (hot && !extrude_branch) text(s + Vector2(16.f, -12.f), is_end_point(i) ? "drag: extend the path" : "drag: new branch", HORIZONTAL_ALIGNMENT_LEFT, -1.f, green);
		}
		text(Vector2(12.f, 64.f + (float)fsize), "Extrude: drag an end point to extend the path, any other point to pull out a branch.", HORIZONTAL_ALIGNMENT_LEFT, -1.f, green);
	}

	// the last refusal / mode message, near the top (the help line is in the floating outline panel, bottom left)
	if (!message.is_empty() && !extrude_armed) text(Vector2(12.f, 64.f + (float)fsize), message, HORIZONTAL_ALIGNMENT_LEFT, -1.f, Color(1.f, 0.7f, 0.35f));
}
