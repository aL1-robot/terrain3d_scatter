#include "sculpt_editor.h"
#include "scatter_inspector.h"

#include <cmath>
#include <cstring>

#include <godot_cpp/classes/button_group.hpp>
#include <godot_cpp/classes/editor_inspector.hpp>
#include <godot_cpp/classes/editor_interface.hpp>
#include <godot_cpp/classes/editor_plugin.hpp>
#include <godot_cpp/classes/editor_undo_redo_manager.hpp>
#include <godot_cpp/classes/font.hpp>
#include <godot_cpp/classes/h_separator.hpp>
#include <godot_cpp/classes/image.hpp>
#include <godot_cpp/classes/image_texture.hpp>
#include <godot_cpp/classes/input.hpp>
#include <godot_cpp/classes/input_event_key.hpp>
#include <godot_cpp/classes/input_event_mouse_button.hpp>
#include <godot_cpp/classes/input_event_mouse_motion.hpp>
#include <godot_cpp/classes/rendering_server.hpp>
#include <godot_cpp/classes/resource_loader.hpp>
#include <godot_cpp/classes/texture2d.hpp>
#include <godot_cpp/classes/v_separator.hpp>
#include <godot_cpp/variant/callable_method_pointer.hpp>
#include <godot_cpp/variant/utility_functions.hpp>

#include "scatter_editor_plugin.h"
#include "sculpt_brushes.h"
#include "terrain_area.h"
#include "terrain_scatter.h"

using namespace godot;

static constexpr int32_t PASS = EditorPlugin::AFTER_GUI_INPUT_PASS;
static constexpr int32_t STOP = EditorPlugin::AFTER_GUI_INPUT_STOP;
static constexpr float HOLD_STEP = 0.05f; // seconds between stamps while the mouse is held still
static constexpr float CLICK_TIME = 0.2f; // held still this long first: a click (~0.1 s down) stays one stamp
static constexpr float SPACING = 0.1f; // stamps per brush size

struct ToolInfo {
	const char *name, *icon, *tip;
};
static const ToolInfo TOOLS[sc::SCULPT_TOOL_COUNT] = {
	{ "Raise", "height_add", "Raise (R). Ctrl: lower." },
	{ "Lower", "height_sub", "Lower. Ctrl: raise." },
	{ "Smooth", "height_smooth", "Smooth (hold Shift with any height tool)." },
	{ "Height", "height_flat", "Height (H): toward one height. Alt+click picks it from the terrain." },
	{ "Slope", "height_slope", "Slope (S): an even ramp between two points. Pick both, then paint; or turn on Draw and drag from one end to the other." },
	{ "Paint texture", "texture_paint", "Paint the base texture. Alt+click picks one from the terrain." },
	{ "Spray texture", "texture_spray", "Spray the texture over the base." },
	{ "Autoshader", "autoshader", "Paint the autoshader on. Ctrl: off." },
	{ "Color", "color_paint", "Paint the terrain's colour. Ctrl: back to white. Alt+click picks it." },
	{ "Wetness", "wetness", "Paint wetness. Ctrl: back to neutral." },
	{ "Holes", "holes", "Cut holes. Ctrl: close them." },
	{ "Navigation", "navigation", "Paint the navigable area. Ctrl: take it off." },
};

const char *ScatterSculptEditor::tool_name(int p_tool) { return p_tool >= 0 && p_tool < sc::SCULPT_TOOL_COUNT ? TOOLS[p_tool].name : "Paint"; }

TerrainArea *ScatterSculptEditor::get_area() const {
	TerrainArea *a = area_id ? Object::cast_to<TerrainArea>(UtilityFunctions::instance_from_id((int64_t)area_id)) : nullptr;
	return a && a->paints() && a->is_inside_tree() ? a : nullptr;
}

TerrainScatter *ScatterSculptEditor::scatter() const {
	TerrainArea *a = get_area();
	return a ? a->get_scatter() : nullptr;
}

void ScatterSculptEditor::set_area(TerrainArea *p_area) {
	const uint64_t id = p_area ? p_area->get_instance_id() : 0;
	if (id == area_id) return;
	end_stroke(true);
	area_id = id;
	paint_mode = false; // a newly selected area is edited like any other node until painting is asked for
	has_hover = false;
	pick = PICK_NONE;
	sync_gizmo_hidden();
}

void ScatterSculptEditor::set_painting_mode(bool v) {
	end_stroke(true);
	paint_mode = v;
	pick = PICK_NONE;
	sync_gizmo_hidden();
	redraw();
}

void ScatterSculptEditor::sync_gizmo_hidden() {
	const uint64_t want = is_painting_mode() ? area_id : 0;
	if (want == gizmo_hidden_id) return;
	if (TerrainArea *o = gizmo_hidden_id ? Object::cast_to<TerrainArea>(UtilityFunctions::instance_from_id((int64_t)gizmo_hidden_id)) : nullptr)
		o->set_paint_gizmo_hidden(false);
	gizmo_hidden_id = want;
	if (TerrainArea *a = want ? get_area() : nullptr) a->set_paint_gizmo_hidden(true);
	refresh_transform_gizmo();
}

// What Godot's own Lock / Unlock do after changing the mark (Node3DEditor, MENU_LOCK_SELECTED): the gizmo, the Scene
// dock's lock icon and the toolbar's lock buttons follow it now, not at the next selection change.
void ScatterSculptEditor::refresh_transform_gizmo() {
	Object *ed = node3d_editor_id ? UtilityFunctions::instance_from_id((int64_t)node3d_editor_id) : nullptr;
	if (!ed) {
		EditorInterface *ei = EditorInterface::get_singleton();
		Control *base = ei ? ei->get_base_control() : nullptr;
		TypedArray<Node> found = base ? base->find_children("*", "Node3DEditor", true, false) : TypedArray<Node>();
		ed = found.is_empty() ? nullptr : Object::cast_to<Object>(found[0]);
		node3d_editor_id = ed ? ed->get_instance_id() : 0;
	}
	if (!ed) return;
	if (ed->has_signal("item_lock_status_changed")) ed->emit_signal("item_lock_status_changed");
	if (ed->has_method("_refresh_menu_icons")) ed->call("_refresh_menu_icons");
	if (ed->has_method("update_transform_gizmo")) ed->call("update_transform_gizmo");
}

void ScatterSculptEditor::set_tool(int p_tool) {
	end_stroke(true);
	if (p_tool >= 0 && p_tool < sc::SCULPT_TOOL_COUNT) settings.tool = p_tool;
	pick = PICK_NONE;
	redraw();
}

void ScatterSculptEditor::start_pick(Pick p_pick) {
	end_stroke(true);
	pick = pick == p_pick ? PICK_NONE : p_pick;
	redraw();
}

void ScatterSculptEditor::set_message(const String &p_text) {
	message = p_text;
	message_timer = 4.f;
	redraw();
}

void ScatterSculptEditor::redraw() const {
	if (plugin) plugin->update_overlays();
}

bool ScatterSculptEditor::ray_hit(Camera3D *p_camera, const Vector2 &p_mouse, Vector3 &r_hit) const {
	TerrainScatter *ts = scatter();
	Object *terrain = ts ? ts->get_terrain_object() : nullptr;
	if (!terrain || !p_camera) return false;
	const Vector3 o = p_camera->project_ray_origin(p_mouse), d = p_camera->project_ray_normal(p_mouse);
	if (terrain->has_method("get_intersection")) {
		const Variant hv = terrain->call("get_intersection", o, d, false);
		if (hv.get_type() == Variant::VECTOR3) {
			const Vector3 h = hv;
			if (std::isfinite(h.x) && std::isfinite(h.y) && std::isfinite(h.z) && std::fabs(h.x) < 3.0e38f) {
				r_hit = h;
				return true;
			}
		}
	}
	// outside every region, or over a hole: the plane at the area's height (add_regions, closing holes)
	const TerrainArea *a = get_area();
	if (std::fabs(d.y) < 1e-4f) return false;
	const float t = ((float)a->get_global_position().y - o.y) / d.y;
	if (t <= 0.f || t > 20000.f) return false;
	r_hit = o + d * t;
	return true;
}

void ScatterSculptEditor::pick_at(const Vector3 &p_hit, Pick p_what) {
	TerrainScatter *ts = scatter();
	Object *terrain = ts ? ts->get_terrain_object() : nullptr;
	Object *data = terrain ? (Object *)terrain->call("get_data") : nullptr;
	if (!data) return;
	const float h = ts->get_terrain_height(p_hit);
	const Vector3 on(p_hit.x, std::isfinite(h) ? h : (float)p_hit.y, p_hit.z);
	if (p_what == PICK_SLOPE_A) {
		settings.slope_a = on;
		settings.has_a = true;
		pick = settings.has_b ? PICK_NONE : PICK_SLOPE_B; // the second point is usually next
		set_message(String("Slope starts at ") + String::num(on.y, 2) + " m");
		return;
	}
	if (p_what == PICK_SLOPE_B) {
		settings.slope_b = on;
		settings.has_b = true;
		pick = PICK_NONE;
		set_message(String("Slope ends at ") + String::num(on.y, 2) + " m");
		return;
	}
	pick = PICK_NONE;
	switch (settings.tool) {
		case sc::SCULPT_PAINT:
		case sc::SCULPT_SPRAY: {
			if (!data->has_method("get_texture_id")) break;
			const Vector3 t = data->call("get_texture_id", on); // base, overlay, blend
			if (std::isfinite(t.x)) settings.texture = (int)(t.z > 0.5f ? t.y : t.x);
			set_message(String("Picked texture ") + String::num_int64(settings.texture));
		} break;
		case sc::SCULPT_COLOR: {
			const Color c = data->call("get_color", on);
			settings.color = Color(c.r, c.g, c.b);
			set_message("Picked a colour");
		} break;
		case sc::SCULPT_WETNESS: {
			const float r = (float)(double)data->call("get_roughness", on);
			if (std::isfinite(r)) settings.wetness = std::min(1.f, std::max(-1.f, 1.f - 2.f * r));
			set_message(String("Picked wetness ") + String::num(settings.wetness * 100.f, 0) + " %");
		} break;
		default:
			settings.height = on.y;
			set_message(String("Picked height ") + String::num(on.y, 2) + " m");
			break;
	}
}

void ScatterSculptEditor::fill_stroke(int p_tool, bool p_subtract) {
	const TerrainArea *a = get_area();
	const sc::SculptXform xf = a->get_sculpt_xform();
	stroke = sc::SculptStroke();
	stroke.tool = p_tool;
	stroke.subtract = p_subtract;
	stroke.layer = a->get_active_layer_id();
	stroke.size = settings.size / std::max(1e-4f, xf.size_scale());
	stroke.strength = settings.strength;
	stroke.gamma = settings.gamma;
	stroke.height = settings.height;
	stroke.texture = settings.texture;
	stroke.color[0] = settings.color.r;
	stroke.color[1] = settings.color.g;
	stroke.color[2] = settings.color.b;
	stroke.wetness = settings.wetness;
	stroke.brush = std::string(settings.brush.utf8().get_data());
	xf.to_local(settings.slope_a.x, settings.slope_a.z, stroke.ax, stroke.az);
	xf.to_local(settings.slope_b.x, settings.slope_b.z, stroke.bx, stroke.bz);
	stroke.ah = settings.slope_a.y;
	stroke.bh = settings.slope_b.y;
}

bool ScatterSculptEditor::begin_stroke(const Vector3 &p_hit, bool p_invert, bool p_smooth) {
	TerrainArea *a = get_area();
	TerrainScatter *ts = scatter();
	if (!a || !ts) return false;
	int tool = settings.tool;
	bool subtract = false;
	if (p_smooth && tool_is_height(tool)) tool = sc::SCULPT_SMOOTH;
	else if (p_invert && tool == sc::SCULPT_RAISE) tool = sc::SCULPT_LOWER;
	else if (p_invert && tool == sc::SCULPT_LOWER) tool = sc::SCULPT_RAISE;
	else if (p_invert && !tool_is_height(tool)) subtract = true;
	if (tool == sc::SCULPT_SLOPE && !settings.slope_draw && (!settings.has_a || !settings.has_b)) {
		set_message("Slope: pick its two points first (Point A, Point B), or turn on Draw");
		pick = settings.has_a ? PICK_SLOPE_B : PICK_SLOPE_A;
		return false;
	}
	if (!a->get_enabled() || !ts->get_terrain_changes()) {
		set_message(a->get_enabled() ? "terrain_changes is off on the TerrainScatter node: nothing to paint" : "This area is disabled");
		return false;
	}
	{
		int n = 1;
		float k = 1.f;
		if (!a->get_layer_effect(a->get_active_layer_id(), n, k)) {
			set_message("The active paint layer is off: turn it on, or pick another layer");
			return false;
		}
	}
	const float h = ts->get_terrain_height(p_hit);
	const Vector3 on(p_hit.x, std::isfinite(h) ? h : (float)p_hit.y, p_hit.z);
	if (tool == sc::SCULPT_SLOPE && settings.slope_draw) {
		settings.slope_a = settings.slope_b = on;
		settings.has_a = settings.has_b = true;
		drawing_slope = true;
		return true;
	}
	fill_stroke(tool, subtract);
	if (!ts->sculpt_live_begin(a, tool)) {
		set_message("This area cannot be painted: it needs an outline of at least 3 points, on a terrain");
		return false;
	}
	if (a->sculpt_order() == 0 && (tool == sc::SCULPT_PAINT || tool == sc::SCULPT_SPRAY || tool == sc::SCULPT_AUTOSHADER) && ts->is_on_path(on)) {
		set_message("The path's texture covers this paint: set the area to After paths to paint over it");
	}
	painting = true;
	hold = 0.f;
	stroke_angle = 0.f;
	last_hit = on;
	add_stamp(on);
	ts->sculpt_live_stamps(a, stroke);
	return true;
}

void ScatterSculptEditor::add_stamp(const Vector3 &p_world) {
	const sc::SculptXform xf = get_area()->get_sculpt_xform();
	sc::SculptStamp st;
	xf.to_local(p_world.x, p_world.z, st.x, st.z);
	if (settings.spin_mode == 1) st.rot = (float)UtilityFunctions::randf() * 6.2831853f;
	else st.rot = settings.spin * 0.017453293f + (settings.spin_mode == 2 ? stroke_angle : 0.f);
	stroke.stamps.push_back(st);
}

void ScatterSculptEditor::stamp_to(const Vector3 &p_hit) {
	TerrainArea *a = get_area();
	TerrainScatter *ts = scatter();
	if (!a || !ts) {
		end_stroke(true);
		return;
	}
	Vector3 d = p_hit - last_hit;
	d.y = 0.f;
	const float step = std::max(0.05f, settings.size * SPACING), len = d.length();
	const int n = std::min(400, (int)(len / step));
	if (n <= 0) return;
	stroke_angle = std::atan2(d.z, d.x);
	for (int i = 1; i <= n; i++) add_stamp(last_hit + d * (step * i / len));
	last_hit += d * (std::min(1.f, step * n / len));
	if (n == 400) last_hit = p_hit; // a jump across the map is not a line of thousands of stamps
	hold = 0.f;
	ts->sculpt_live_stamps(a, stroke);
}

void ScatterSculptEditor::end_stroke(bool p_keep) {
	if (drawing_slope) {
		drawing_slope = false;
		TerrainArea *a = get_area();
		TerrainScatter *ts = scatter();
		Vector3 d = settings.slope_b - settings.slope_a;
		d.y = 0.f;
		if (!p_keep || !a || !ts || d.length() < 0.5f) return;
		fill_stroke(sc::SCULPT_SLOPE, false);
		if (!ts->sculpt_live_begin(a, sc::SCULPT_SLOPE)) return;
		painting = true;
		const float step = std::max(0.05f, settings.size * SPACING);
		const int n = std::min(2000, std::max(1, (int)std::ceil(d.length() / step)));
		stroke_angle = std::atan2(d.z, d.x);
		for (int i = 0; i <= n; i++) add_stamp(settings.slope_a + d * ((float)i / n));
		ts->sculpt_live_stamps(a, stroke);
	}
	if (!painting) return;
	painting = false;
	TerrainArea *a = area_id ? Object::cast_to<TerrainArea>(UtilityFunctions::instance_from_id((int64_t)area_id)) : nullptr;
	TerrainScatter *ts = a ? a->get_scatter() : nullptr;
	EditorUndoRedoManager *ur = plugin ? plugin->get_undo_redo_manager() : nullptr;
	const std::string raw = stroke.serialize();
	const bool keep = p_keep && a && ts && ur && a->paints() && ts->is_sculpting();
	if (!ts) { // the area left the scene mid-stroke: whichever node it belonged to lets go of it
		ScatterEditorPlugin *pl = ScatterEditorPlugin::get_singleton();
		ts = pl ? pl->get_target() : nullptr;
	}
	const uint64_t hash = sc::sculpt_hash(raw.data(), raw.size());
	if (ts) ts->sculpt_live_end(a, keep, a ? a->effective_stroke_hash(hash, stroke.layer) : hash, &stroke); // as the area will key it
	if (keep) {
		PackedByteArray bytes;
		bytes.resize((int64_t)raw.size());
		memcpy(bytes.ptrw(), raw.data(), raw.size());
		ur->create_action(String("Paint: ") + tool_name(stroke.tool), UndoRedo::MERGE_DISABLE, a);
		if (a->get_paint_layers().is_empty()) { // the first stroke makes "Layer 1" (stroke.layer: its id), in the same step
			Ref<ScatterPaintLayer> l;
			l.instantiate();
			l->set_layer_name("Layer 1");
			Array ls;
			ls.push_back(l);
			ur->add_do_method(a, "set_paint_layers", ls);
			ur->add_do_method(a, "set_active_paint_layer", 0);
			ur->add_undo_method(a, "set_paint_layers", Array());
		}
		ur->add_do_method(a, "push_stroke", bytes);
		ur->add_undo_method(a, "pop_stroke");
		ur->commit_action();
	}
	stroke = sc::SculptStroke();
	redraw();
}

void ScatterSculptEditor::tick(double p_delta) {
	if (message_timer > 0.f) {
		message_timer -= (float)p_delta;
		if (message_timer <= 0.f) {
			message = String();
			redraw();
		}
	}
	sync_gizmo_hidden(); // the area's mode can change in the inspector
	if (!painting) return;
	if (!get_area() || !Input::get_singleton()->is_mouse_button_pressed(MOUSE_BUTTON_LEFT)) {
		if (!get_area()) end_stroke(false);
		return;
	}
	if (TerrainScatter *ts = scatter()) ts->sculpt_live_stamps(get_area(), stroke); // any that had to wait
	// holding still: these tools keep building up
	if (stroke.tool == sc::SCULPT_SLOPE || stroke.tool == sc::SCULPT_PAINT || stroke.tool == sc::SCULPT_HOLES || stroke.tool == sc::SCULPT_NAVIGATION || stroke.tool == sc::SCULPT_AUTOSHADER) return;
	hold += (float)p_delta;
	if (hold < CLICK_TIME + HOLD_STEP) return;
	hold -= HOLD_STEP;
	add_stamp(last_hit);
	if (TerrainScatter *ts = scatter()) ts->sculpt_live_stamps(get_area(), stroke);
	redraw();
}

int32_t ScatterSculptEditor::gui_input(Camera3D *p_camera, const Ref<InputEvent> &p_event) {
	if (!is_painting_mode() || !p_camera || p_event.is_null()) return PASS;
	Ref<InputEventKey> key = p_event;
	if (key.is_valid()) {
		if (!key->is_pressed()) return PASS;
		const Key k = key->get_keycode();
		if (k == KEY_ESCAPE && (painting || drawing_slope || pick != PICK_NONE)) {
			pick = PICK_NONE;
			end_stroke(false);
			redraw();
			return STOP;
		}
		if (k == KEY_ESCAPE && !key->is_echo() && !painting) { // nothing running: leave paint mode
			set_painting_mode(false);
			if (plugin) plugin->update_overlays();
			return STOP;
		}
		if (key->is_command_or_control_pressed() || key->is_alt_pressed() || key->is_shift_pressed() || painting) return PASS;
		if (Input::get_singleton()->is_mouse_button_pressed(MOUSE_BUTTON_RIGHT)) return PASS; // freelook keys
		switch (k) {
			case KEY_BRACKETLEFT: settings.size = std::max(0.1f, settings.size * 0.9f); break;
			case KEY_BRACKETRIGHT: settings.size = std::min(std::max(1000.f, settings.size), settings.size * 1.1f); break;
			case KEY_R: set_tool(sc::SCULPT_RAISE); break;
			case KEY_H: set_tool(sc::SCULPT_HEIGHT); break;
			case KEY_S: set_tool(sc::SCULPT_SLOPE); break;
			default: return PASS;
		}
		redraw();
		return STOP;
	}

	Ref<InputEventMouseMotion> mm = p_event;
	if (mm.is_valid()) {
		Vector3 hit;
		has_hover = ray_hit(p_camera, mm->get_position(), hit);
		if (has_hover) hover = hit;
		redraw();
		if (painting || drawing_slope) {
			if (!mm->get_button_mask().has_flag(MOUSE_BUTTON_MASK_LEFT)) { // released outside the viewport
				end_stroke(true);
				return PASS;
			}
			if (has_hover && painting) stamp_to(hit);
			if (has_hover && drawing_slope) {
				TerrainScatter *ts = scatter();
				const float h = ts ? ts->get_terrain_height(hit) : NAN;
				settings.slope_b = Vector3(hit.x, std::isfinite(h) ? h : (float)hit.y, hit.z);
			}
			return STOP;
		}
		return PASS;
	}

	Ref<InputEventMouseButton> mb = p_event;
	if (mb.is_null()) return PASS;
	if (painting || drawing_slope) {
		if (mb->get_button_index() == MOUSE_BUTTON_LEFT && !mb->is_pressed()) end_stroke(true);
		else if (mb->get_button_index() == MOUSE_BUTTON_RIGHT && mb->is_pressed()) end_stroke(false);
		else return PASS; // wheel zoom stays
		return STOP;
	}
	if (mb->get_button_index() != MOUSE_BUTTON_LEFT || !mb->is_pressed()) return PASS;
	Vector3 hit;
	if (!ray_hit(p_camera, mb->get_position(), hit)) return STOP; // never deselect the area by a click on the sky
	hover = hit;
	has_hover = true;
	if (mb->is_alt_pressed() || pick != PICK_NONE) pick_at(hit, pick != PICK_NONE ? pick : PICK_VALUE);
	else begin_stroke(hit, mb->is_command_or_control_pressed(), mb->is_shift_pressed());
	redraw();
	return STOP;
}

void ScatterSculptEditor::draw(Control *p_overlay, Camera3D *p_camera) {
	TerrainArea *a = get_area();
	if (!is_painting_mode() || !a || !p_overlay || !p_camera) return;
	TerrainScatter *ts = scatter();
	Ref<Font> font = p_overlay->get_theme_default_font();
	const int fsize = p_overlay->get_theme_default_font_size();
	auto ground = [&](float x, float z, float fallback) {
		const float h = ts ? ts->get_terrain_height(Vector3(x, 0.f, z)) : NAN;
		return Vector3(x, std::isfinite(h) ? h : fallback, z);
	};
	auto text = [&](const Vector2 &p_at, const String &p_t, const Color &p_c) {
		if (font.is_null()) return;
		p_overlay->draw_string(font, p_at + Vector2(1, 1), p_t, HORIZONTAL_ALIGNMENT_LEFT, -1.f, fsize, Color(0, 0, 0, 0.8f));
		p_overlay->draw_string(font, p_at, p_t, HORIZONTAL_ALIGNMENT_LEFT, -1.f, fsize, p_c);
	};
	if (settings.tool == sc::SCULPT_SLOPE) { // the slope's two ends
		const Vector3 pts[] = { settings.slope_a, settings.slope_b };
		const bool has[] = { settings.has_a, settings.has_b };
		Vector2 s[2];
		bool vis[2];
		for (int i = 0; i < 2; i++) {
			vis[i] = has[i] && !p_camera->is_position_behind(pts[i]);
			if (vis[i]) s[i] = p_camera->unproject_position(pts[i]);
		}
		if (vis[0] && vis[1]) p_overlay->draw_line(s[0], s[1], Color(1.f, 0.65f, 0.2f, 0.9f), 2.f, true);
		for (int i = 0; i < 2; i++) {
			if (!vis[i]) continue;
			p_overlay->draw_circle(s[i], 6.f, Color(0, 0, 0, 0.7f), true, -1.f, true);
			p_overlay->draw_circle(s[i], 4.5f, Color(1.f, 0.65f, 0.2f), true, -1.f, true);
			text(s[i] + Vector2(9, -6), String(i ? "B " : "A ") + String::num(pts[i].y, 2) + " m", Color(1, 1, 1));
		}
	}
	if (has_hover && pick == PICK_NONE) {
		// the brush, draped on the ground: its image as vertex colours, and a ring at its size
		const int G = 24;
		const std::shared_ptr<const sc::Brush> brush = SculptBrushes::get(settings.brush);
		const float rot = settings.spin_mode == 1 ? 0.f : settings.spin * 0.017453293f + (settings.spin_mode == 2 ? stroke_angle : 0.f);
		const float c = std::cos(rot), sn = std::sin(rot);
		const bool ctrl = Input::get_singleton()->is_key_pressed(KEY_CTRL), shift = Input::get_singleton()->is_key_pressed(KEY_SHIFT);
		Color tint(1.f, 0.6f, 0.2f);
		if (shift && tool_is_height(settings.tool)) tint = Color(0.5f, 0.8f, 1.f);
		else if ((settings.tool == sc::SCULPT_LOWER) != (ctrl && (settings.tool == sc::SCULPT_LOWER || settings.tool == sc::SCULPT_RAISE))) tint = Color(0.45f, 0.5f, 1.f);
		else if (settings.tool == sc::SCULPT_COLOR) tint = settings.color;
		PackedVector2Array pts;
		PackedColorArray cols;
		PackedInt32Array idx;
		bool ok = true;
		for (int j = 0; j <= G && ok; j++)
			for (int i = 0; i <= G && ok; i++) {
				const float u = (float)i / G, v = (float)j / G, x = (u - 0.5f) * settings.size, z = (v - 0.5f) * settings.size;
				const Vector3 w = ground(hover.x + c * x - sn * z, hover.z + sn * x + c * z, hover.y);
				ok = !p_camera->is_position_behind(w);
				if (!ok) break;
				pts.push_back(p_camera->unproject_position(w));
				cols.push_back(Color(tint.r, tint.g, tint.b, 0.55f * std::pow(brush->sample(u, v), settings.gamma)));
			}
		if (ok) {
			for (int j = 0; j < G; j++)
				for (int i = 0; i < G; i++) {
					const int k = j * (G + 1) + i;
					for (int q : { k, k + 1, k + G + 1, k + 1, k + G + 2, k + G + 1 }) idx.push_back(q);
				}
			RenderingServer::get_singleton()->canvas_item_add_triangle_array(p_overlay->get_canvas_item(), idx, pts, cols);
		}
		PackedVector2Array ring;
		for (int k = 0; k <= 48; k++) {
			const float an = 6.2831853f * k / 48;
			const Vector3 w = ground(hover.x + std::cos(an) * settings.size * 0.5f, hover.z + std::sin(an) * settings.size * 0.5f, hover.y);
			if (p_camera->is_position_behind(w)) {
				ring.clear();
				break;
			}
			ring.push_back(p_camera->unproject_position(w));
		}
		if (ring.size() > 2) {
			p_overlay->draw_polyline(ring, Color(0, 0, 0, 0.5f), 3.f, true);
			p_overlay->draw_polyline(ring, Color(tint.r, tint.g, tint.b, 0.95f), 1.5f, true);
		}
	}
	String t = String(tool_name(settings.tool)) + String::utf8("  ·  ") + String::num(settings.size, 1) + " m";
	if (pick == PICK_VALUE) t = "Click the terrain to pick";
	else if (pick == PICK_SLOPE_A) t = "Click the slope's first point (A)";
	else if (pick == PICK_SLOPE_B) t = "Click the slope's second point (B)";
	text(Vector2(12.f, 64.f + fsize), message.is_empty() ? t : message, message.is_empty() ? Color(1, 1, 1) : Color(1.f, 0.7f, 0.35f));
	text(Vector2(12.f, 70.f + 2 * fsize), "PAINT MODE  -  Esc: stop painting", Color(1.f, 0.75f, 0.4f));
}

// ------------------------------------------------------------------ panel actions
void ScatterSculptEditor::undo_stroke() {
	end_stroke(true);
	TerrainArea *a = get_area();
	EditorUndoRedoManager *ur = plugin ? plugin->get_undo_redo_manager() : nullptr;
	if (!a || !ur || a->get_stroke_count() == 0) return;
	const Array s = a->get_strokes();
	const auto &parsed = a->get_parsed_strokes();
	int64_t last = (int64_t)parsed.size() - 1; // the last stroke of a layer that is still there: removed layers' don't show
	while (last >= 0 && !a->is_stroke_layer_kept(parsed[(size_t)last]->layer)) last--;
	if (last < 0) return;
	ur->create_action("Remove last stroke", UndoRedo::MERGE_DISABLE, a);
	if (last == s.size() - 1) {
		ur->add_do_method(a, "pop_stroke");
		ur->add_undo_method(a, "push_stroke", s[s.size() - 1]);
	} else { // removed layers' strokes come after it: keep them, in place
		Array next = s.duplicate();
		next.remove_at(last);
		ur->add_do_method(a, "set_strokes", next);
		ur->add_undo_method(a, "set_strokes", s.duplicate());
	}
	ur->commit_action();
}

void ScatterSculptEditor::clear_strokes() {
	end_stroke(true);
	TerrainArea *a = get_area();
	EditorUndoRedoManager *ur = plugin ? plugin->get_undo_redo_manager() : nullptr;
	if (!a || !ur || a->get_stroke_count() == 0) return;
	ur->create_action("Clear strokes", UndoRedo::MERGE_DISABLE, a);
	ur->add_do_method(a, "set_strokes", Array());
	ur->add_undo_method(a, "set_strokes", a->get_strokes().duplicate());
	ur->commit_action();
}

void ScatterSculptEditor::collapse_strokes() {
	end_stroke(true);
	TerrainArea *a = get_area();
	TerrainScatter *ts = scatter();
	EditorUndoRedoManager *ur = plugin ? plugin->get_undo_redo_manager() : nullptr;
	if (!a || !ts || !ur) return;
	const PackedByteArray raster = ts->sculpt_collapse(a);
	if (raster.is_empty()) {
		set_message("No height strokes to collapse");
		return;
	}
	const Array layers = a->get_paint_layers();
	Array next, next_layers;
	if (layers.is_empty() && !a->get_paint_layers_checked()) next.push_back(raster); // an area from before layers
	else { // with layers (or all of them deleted): the result is a new first layer, "Collapsed", with the layers' Stamps and Strength baked in
		Ref<ScatterPaintLayer> c;
		c.instantiate();
		c->set_layer_name("Collapsed");
		c->set_layer_id(a->next_paint_layer_id());
		sc::SculptStroke rs;
		if (!sc::SculptStroke::parse(std::string(reinterpret_cast<const char *>(raster.ptr()), (size_t)raster.size()), rs)) return;
		rs.layer = c->get_layer_id();
		const std::string raw = rs.serialize();
		PackedByteArray b;
		b.resize((int64_t)raw.size());
		memcpy(b.ptrw(), raw.data(), raw.size());
		next.push_back(b);
		next_layers.push_back(c);
		next_layers.append_array(layers);
	}
	const Array old = a->get_strokes();
	const auto &parsed = a->get_parsed_strokes();
	for (int i = 0; i < old.size(); i++) {
		int n = 1;
		float k = 1.f;
		const bool applied = a->get_layer_effect(parsed[i]->layer, n, k);
		// paint strokes do not depend on the heights; strokes of a layer that is off are not in the result
		if (!sc::sculpt_is_height(parsed[i]->tool) || !applied) next.push_back(old[i]);
	}
	ur->create_action("Collapse strokes", UndoRedo::MERGE_DISABLE, a);
	if (!next_layers.is_empty()) {
		ur->add_do_method(a, "set_paint_layers", next_layers);
		ur->add_do_method(a, "set_active_paint_layer", a->get_active_paint_layer() + 1);
	}
	ur->add_do_method(a, "set_strokes", next);
	ur->add_do_method(a, "set_fill_tool", 0);
	ur->add_undo_method(a, "set_fill_tool", a->get_fill_tool());
	ur->add_undo_method(a, "set_strokes", old.duplicate());
	if (!next_layers.is_empty()) {
		ur->add_undo_method(a, "set_paint_layers", layers.duplicate());
		ur->add_undo_method(a, "set_active_paint_layer", a->get_active_paint_layer());
	}
	ur->commit_action();
}

void ScatterSculptEditor::fit_outline() {
	end_stroke(true);
	TerrainArea *a = get_area();
	EditorUndoRedoManager *ur = plugin ? plugin->get_undo_redo_manager() : nullptr;
	if (!a || !ur) return;
	const Array data = a->outline_from_strokes();
	if (data.is_empty()) {
		set_message("Nothing painted yet");
		return;
	}
	ur->create_action("Fit outline to strokes", UndoRedo::MERGE_DISABLE, a);
	ur->add_do_method(a, "set_curve_data", data);
	ur->add_undo_method(a, "set_curve_data", a->get_curve_data());
	ur->commit_action();
}

// ------------------------------------------------------------------ panel
ScatterSculptEditor *SculptPanel::ed() const {
	ScatterEditorPlugin *p = ScatterEditorPlugin::get_singleton();
	return p ? p->get_sculpt() : nullptr;
}

TerrainArea *SculptPanel::area() const { return area_id ? Object::cast_to<TerrainArea>(UtilityFunctions::instance_from_id((int64_t)area_id)) : nullptr; }

EditorSpinSlider *SculptPanel::add_slider(Control *p_parent, const char *p_label, const char *p_suffix, double p_min, double p_max, double p_step, const char *p_tip) {
	EditorSpinSlider *s = memnew(EditorSpinSlider);
	s->set_label(p_label);
	s->set_suffix(String::utf8(p_suffix));
	s->set_min(p_min);
	s->set_max(p_max);
	s->set_step(p_step);
	s->set_tooltip_text(p_tip);
	s->set_h_size_flags(Control::SIZE_EXPAND_FILL);
	s->set_custom_minimum_size(Vector2(105, 0));
	p_parent->add_child(s);
	return s;
}

void SculptPanel::setup(TerrainArea *p_area) {
	area_id = p_area->get_instance_id();
	add_theme_constant_override("separation", 4);
	header = memnew(Button); // as the Outline tools' header
	header->set_text_alignment(HORIZONTAL_ALIGNMENT_LEFT);
	header->set_tooltip_text("Click to show or hide the paint tools.");
	header->connect("pressed", callable_mp(this, &SculptPanel::on_header));
	add_child(header);
	box = memnew(VBoxContainer);
	box->add_theme_constant_override("separation", 4);
	add_child(box);
	{ // the mode, as two buttons side by side: the active one is filled
		HBoxContainer *modes = memnew(HBoxContainer);
		modes->add_theme_constant_override("separation", 2);
		box->add_child(modes);
		Ref<ButtonGroup> mgroup;
		mgroup.instantiate();
		const Ref<StyleBoxFlat> on = scatter_selected_style();
		auto mode_button = [&](const char *p_text, const char *p_tip, bool p_paint) {
			Button *b = memnew(Button);
			b->set_text(p_text);
			b->set_tooltip_text(p_tip);
			b->set_toggle_mode(true);
			b->set_button_group(mgroup);
			b->set_clip_text(true);
			b->set_h_size_flags(Control::SIZE_EXPAND_FILL);
			b->set_custom_minimum_size(Vector2(60, 32));
			b->add_theme_stylebox_override("pressed", on);
			b->add_theme_stylebox_override("hover_pressed", on);
			b->add_theme_color_override("font_color", Color(0.6f, 0.6f, 0.6f));
			b->add_theme_color_override("font_pressed_color", Color(1, 1, 1));
			b->add_theme_color_override("font_hover_pressed_color", Color(1, 1, 1));
			b->connect("pressed", callable_mp(this, &SculptPanel::on_mode).bind(p_paint));
			modes->add_child(b);
			return b;
		};
		paint_button = mode_button("Paint terrain", "Left-drag in the viewport paints with the tool below.\nCtrl reverses, Shift smooths, Alt+click picks, [ and ] change the size, R / H / S pick Raise / Height / Slope.\nEsc or right-click drops the running stroke.", true);
		edit_button = mode_button("Edit outline", "Stop painting: the mouse selects as usual and edits the area's outline.\nPressing Esc in the viewport does the same.", false);
	}
	mode_hint = memnew(Label);
	mode_hint->set_autowrap_mode(TextServer::AUTOWRAP_WORD_SMART);
	mode_hint->set_custom_minimum_size(Vector2(50, 0));
	mode_hint->set_modulate(Color(1, 1, 1, 0.6f));
	box->add_child(mode_hint);

	HFlowContainer *row = memnew(HFlowContainer);
	box->add_child(row);
	Ref<ButtonGroup> group;
	group.instantiate();
	for (int i = 0; i < sc::SCULPT_TOOL_COUNT; i++) {
		if (i == sc::SCULPT_PAINT || i == sc::SCULPT_COLOR || i == sc::SCULPT_HOLES) row->add_child(memnew(VSeparator));
		Button *b = memnew(Button);
		b->set_toggle_mode(true);
		b->set_button_group(group);
		b->set_tooltip_text(String(TOOLS[i].name) + "\n" + TOOLS[i].tip);
		const String icon = String("res://addons/terrain_3d/icons/") + TOOLS[i].icon + ".svg";
		Ref<Texture2D> tex;
		if (ResourceLoader::get_singleton()->exists(icon)) tex = ResourceLoader::get_singleton()->load(icon);
		if (tex.is_valid()) b->set_button_icon(tex);
		else b->set_text(TOOLS[i].name);
		b->connect("pressed", callable_mp(this, &SculptPanel::on_tool).bind(i));
		row->add_child(b);
		tools.push_back(b);
	}

	HBoxContainer *brush_row = memnew(HBoxContainer);
	box->add_child(brush_row);
	VBoxContainer *pv = memnew(VBoxContainer);
	brush_row->add_child(pv);
	preview = memnew(TextureRect);
	preview->set_custom_minimum_size(Vector2(84, 84));
	preview->set_expand_mode(TextureRect::EXPAND_IGNORE_SIZE);
	preview->set_stretch_mode(TextureRect::STRETCH_KEEP_ASPECT_CENTERED);
	pv->add_child(preview);
	preview_name = memnew(Label);
	preview_name->set_horizontal_alignment(HORIZONTAL_ALIGNMENT_CENTER);
	preview_name->set_clip_text(true);
	pv->add_child(preview_name);
	HFlowContainer *grid = memnew(HFlowContainer);
	grid->set_h_size_flags(Control::SIZE_EXPAND_FILL);
	grid->add_theme_constant_override("h_separation", 2);
	grid->add_theme_constant_override("v_separation", 2);
	brush_row->add_child(grid);
	Ref<ButtonGroup> bgroup;
	bgroup.instantiate();
	brush_names = SculptBrushes::list();
	for (int i = 0; i < brush_names.size(); i++) {
		Button *b = memnew(Button);
		b->set_toggle_mode(true);
		b->set_button_group(bgroup);
		b->set_custom_minimum_size(Vector2(34, 34));
		b->set_expand_icon(true); // (its picture: load_thumbs)
		const bool own = !SculptBrushes::path_of(brush_names[i]).begins_with(SculptBrushes::BRUSH_DIR);
		b->set_tooltip_text(brush_names[i].get_basename() + (own ? " (your folder)" : ""));
		b->connect("pressed", callable_mp(this, &SculptPanel::on_brush).bind(i));
		b->connect("mouse_entered", callable_mp(this, &SculptPanel::on_brush_hover).bind(i));
		b->connect("mouse_exited", callable_mp(this, &SculptPanel::on_brush_hover).bind(-1));
		grid->add_child(b);
		brushes.push_back(b);
	}
	if (brush_names.is_empty()) {
		Label *l = memnew(Label);
		l->set_text("No brushes found in addons/terrain_3d/brushes: a round brush is used.");
		l->set_autowrap_mode(TextServer::AUTOWRAP_WORD_SMART);
		l->set_h_size_flags(Control::SIZE_EXPAND_FILL);
		grid->add_child(l);
	}

	texture_box = memnew(VBoxContainer);
	texture_name = memnew(Label);
	texture_name->set_text_overrun_behavior(TextServer::OVERRUN_TRIM_ELLIPSIS);
	texture_name->set_clip_text(true);
	texture_box->add_child(texture_name);
	texture_grid = memnew(HFlowContainer);
	texture_grid->add_theme_constant_override("h_separation", 3);
	texture_grid->add_theme_constant_override("v_separation", 3);
	texture_box->add_child(texture_grid);
	box->add_child(texture_box);

	HFlowContainer *f = memnew(HFlowContainer);
	box->add_child(f);
	size = add_slider(f, "Size", "m", 0.1, 200.0, 0.1, "Brush size in metres. [ and ] change it too. Type a value for more than 200 m.");
	size->set_allow_greater(true);
	strength = add_slider(f, "Strength", "%", 0.1, 100.0, 0.1, "How much one stamp does. Type a value for more than 100 %.");
	strength->set_allow_greater(true);
	gamma = add_slider(f, "Gamma", "", 0.01, 4.0, 0.01, "Above 1 the brush gets pointier, below 1 fuller. Type a value for more than 4.");
	gamma->set_allow_greater(true);
	spin = add_slider(f, "Spin", "°", 0.0, 360.0, 0.1, "The brush's rotation. Type a value below 0 or above 360 to go further round.");
	spin->set_allow_greater(true);
	spin->set_allow_lesser(true);
	for (EditorSpinSlider *s : { size, strength, gamma, spin }) s->connect("value_changed", callable_mp(this, &SculptPanel::on_value));
	spin_mode = memnew(OptionButton);
	spin_mode->add_item("Fixed spin");
	spin_mode->add_item("Random spin");
	spin_mode->add_item("Along the stroke");
	spin_mode->set_fit_to_longest_item(false);
	spin_mode->connect("item_selected", callable_mp(this, &SculptPanel::on_option));
	f->add_child(spin_mode);
	height = add_slider(f, "Height", "m", -500.0, 500.0, 0.01, "The height this tool levels to (world Y).");
	height->set_allow_greater(true);
	height->set_allow_lesser(true);
	height->connect("value_changed", callable_mp(this, &SculptPanel::on_value));
	wetness = add_slider(f, "Wetness", "%", -100.0, 100.0, 1.0, "Above 0 wetter and shinier, below 0 rougher.");
	wetness->connect("value_changed", callable_mp(this, &SculptPanel::on_value));
	color = memnew(ColorPickerButton);
	color->set_edit_alpha(false);
	color->set_custom_minimum_size(Vector2(80, 28));
	color->connect("color_changed", callable_mp(this, &SculptPanel::on_color));
	f->add_child(color);
	auto pick_btn = [&](const char *p_text, const char *p_tip, int p_what) {
		Button *b = memnew(Button);
		b->set_text(p_text);
		b->set_tooltip_text(p_tip);
		b->set_toggle_mode(true);
		b->connect("pressed", callable_mp(this, &SculptPanel::on_pick).bind(p_what));
		f->add_child(b);
		return b;
	};
	pick_button = pick_btn("Pick", "Then click the terrain: takes the value there. Alt+click does the same.", ScatterSculptEditor::PICK_VALUE);
	pick_a = pick_btn("Point A", "Then click the terrain: where the slope starts.", ScatterSculptEditor::PICK_SLOPE_A);
	pick_b = pick_btn("Point B", "Then click the terrain: where the slope ends.", ScatterSculptEditor::PICK_SLOPE_B);
	slope_draw = memnew(CheckBox);
	slope_draw->set_text("Draw");
	slope_draw->set_tooltip_text("Drag from one end of the slope to the other: the ramp is made when you let go.");
	slope_draw->connect("toggled", callable_mp(this, &SculptPanel::on_check));
	f->add_child(slope_draw);

	box->add_child(memnew(HSeparator));
	HFlowContainer *g = memnew(HFlowContainer);
	box->add_child(g);
	layer = memnew(OptionButton);
	layer->set_fit_to_longest_item(false);
	layer->set_tooltip_text("The paint layer new strokes go into. Add, remove and set up layers (Stamps, Strength, on/off) under Paint Layers below.");
	layer->connect("item_selected", callable_mp(this, &SculptPanel::on_layer));
	g->add_child(layer);
	amount = add_slider(g, "Amount", "", -10.0, 10.0, 0.01, "Scales everything this area does to the heights: 1 as painted, 0.5 half, 0 off, -1 upside down. Type a value for more (up to 1000): a stroke painted once can be raised into a mountain.");
	amount->set_allow_greater(true); // as the inspector's (TerrainArea.amount): the slider's range, typed values beyond
	amount->set_allow_lesser(true);
	amount->connect("value_changed", callable_mp(this, &SculptPanel::on_amount));
	order = memnew(OptionButton);
	order->add_item("Before paths");
	order->add_item("After paths");
	order->set_fit_to_longest_item(false);
	order->set_tooltip_text("Before paths: roads and rivers are carved into this area's ground, and their textures cover its paint.\nAfter paths: this area sits on top of what the paths carved, and its paint covers their textures.");
	order->connect("item_selected", callable_mp(this, &SculptPanel::on_order));
	g->add_child(order);
	clip = memnew(CheckBox);
	clip->set_text("Clip to outline");
	clip->set_tooltip_text("Only inside the outline, fading over feather. Off: strokes may reach past it.");
	clip->connect("toggled", callable_mp(this, &SculptPanel::on_clip));
	g->add_child(clip);
	feather = add_slider(g, "Feather", "m", 0.0, 100.0, 0.1, "Metres inside the outline over which clipped painting and the fill fade in. Type a value for more than 100 m.");
	feather->set_allow_greater(true);
	feather->connect("value_changed", callable_mp(this, &SculptPanel::on_feather));
	respect = memnew(CheckBox);
	respect->set_text("Respect Protect");
	respect->set_tooltip_text("Protect terrain areas also hold back this area's painting. Off by default: painting is deliberate.");
	respect->connect("toggled", callable_mp(this, &SculptPanel::on_respect));
	g->add_child(respect);
	// Paint Layers: Godot's own array editor, as the inspector would show it
	layer_list = EditorInspector::instantiate_property_editor(p_area, Variant::ARRAY, "paint_layers", PROPERTY_HINT_TYPE_STRING,
			String::num_int64(Variant::OBJECT) + "/" + String::num_int64(PROPERTY_HINT_RESOURCE_TYPE) + ":ScatterPaintLayer", PROPERTY_USAGE_DEFAULT);
	if (layer_list) {
		layer_list->set_label("Paint Layers");
		layer_list->set_tooltip_text("Groups of strokes that can be turned off, repeated (Stamps) or scaled (Strength), applied in this order.\nRemoving a layer removes its strokes (undoable).");
		layer_list->set_selectable(false);
		layer_list->set_use_folding(true); // a layer opens in place
		layer_list->set_object_and_property(p_area, "paint_layers");
		layer_list->connect("property_changed", callable_mp(this, &SculptPanel::on_layer_list));
		layer_list->connect("resource_selected", callable_mp(this, &SculptPanel::on_layer_resource));
		box->add_child(layer_list);
	}
	HFlowContainer *actions = memnew(HFlowContainer);
	box->add_child(actions);
	static const char *acts[] = { "Undo stroke", "Clear strokes", "Fit outline", "Collapse strokes" };
	static const char *tips[] = { "Remove the last stroke of this area (undoable).", "Remove every stroke of this area (undoable).", "Draw the outline around what you painted (undoable).",
		"Merge the fill and all height strokes into one stored layer: fast to update, but Height, Smooth and Slope no longer follow changes under them. Paint strokes are kept. Undoable." };
	for (int i = 0; i < 4; i++) {
		Button *b = memnew(Button);
		b->set_text(acts[i]);
		b->set_tooltip_text(tips[i]);
		b->connect("pressed", callable_mp(this, &SculptPanel::on_action).bind(i));
		actions->add_child(b);
		if (i == 2) fit_button = b;
	}
	info = memnew(Label);
	info->set_modulate(Color(1, 1, 1, 0.6f));
	info->set_autowrap_mode(TextServer::AUTOWRAP_WORD_SMART);
	info->set_custom_minimum_size(Vector2(50, 0));
	box->add_child(info);
	box->add_child(memnew(HSeparator));
	collapse_dialog = memnew(ConfirmationDialog);
	collapse_dialog->set_title("Collapse strokes?");
	collapse_dialog->set_text("The fill and all height strokes of this area become one stored layer.\nIt updates faster, but Height, Smooth and Slope strokes will no longer follow\nchanges to the ground or paths under them. Ctrl+Z undoes it.");
	collapse_dialog->connect("confirmed", callable_mp(this, &SculptPanel::on_collapse_confirmed));
	add_child(collapse_dialog);
	set_process(true);
	sync();
}

// The brushes' pictures, when the panel is first opened: reading them takes 0.1 s, and selecting an area shouldn't.
void SculptPanel::load_thumbs() {
	if (!thumbs.empty()) return;
	for (int i = 0; i < brush_names.size(); i++) {
		const std::shared_ptr<const sc::Brush> br = SculptBrushes::get(brush_names[i]);
		const int S = 84;
		PackedByteArray px;
		px.resize(S * S * 2);
		uint8_t *w = px.ptrw();
		for (int y = 0; y < S; y++)
			for (int x = 0; x < S; x++) {
				w[(y * S + x) * 2] = 255;
				w[(y * S + x) * 2 + 1] = (uint8_t)std::lround(br->sample((x + 0.5f) / S, (y + 0.5f) / S) * 255.f);
			}
		const Ref<ImageTexture> tex = ImageTexture::create_from_image(Image::create_from_data(S, S, false, Image::FORMAT_LA8, px));
		thumbs.push_back(tex);
		brushes[i]->set_button_icon(tex);
	}
	on_brush_hover(-1);
}

void SculptPanel::_notification(int p_what) {
	if (p_what != NOTIFICATION_PROCESS) return;
	timer -= (float)get_process_delta_time();
	if (timer > 0.f) return;
	timer = 0.1f; // follows shortcuts, picks and undo
	sync();
}

void SculptPanel::sync() {
	ScatterSculptEditor *e = ed();
	TerrainArea *a = area();
	if (!e || !a || !paint_button) return;
	syncing = true;
	const ScatterSculptEditor::Settings &s = e->settings;
	const bool on = e->get_paint_mode_setting();
	const String title = String::utf8(e->panel_open ? "▾  " : "▸  ") + "Paint tools" + (on && !e->panel_open ? " (painting, Esc in the viewport stops)" : "");
	if (header->get_text() != title) header->set_text(title);
	if (e->panel_open) load_thumbs();
	box->set_visible(e->panel_open);
	if (!e->panel_open) {
		syncing = false;
		return;
	}
	paint_button->set_pressed_no_signal(on);
	edit_button->set_pressed_no_signal(!on);
	const String hint = on ? "Painting. To stop, press Esc in the viewport or click Edit outline." : "Not painting. Click Paint terrain, or a tool, to paint.";
	if (mode_hint->get_text() != hint) mode_hint->set_text(hint);
	for (int i = 0; i < (int)tools.size(); i++) tools[i]->set_pressed_no_signal(i == s.tool);
	int cur = -1;
	for (int i = 0; i < (int)brushes.size(); i++) {
		const bool on = brush_names[i] == s.brush;
		brushes[i]->set_pressed_no_signal(on);
		if (on) cur = i;
	}
	if (cur >= 0 && preview->get_texture().is_null()) on_brush_hover(-1);
	size->set_value_no_signal(s.size);
	strength->set_value_no_signal(s.strength * 100.0);
	gamma->set_value_no_signal(s.gamma);
	spin->set_value_no_signal(s.spin);
	height->set_value_no_signal(s.height);
	wetness->set_value_no_signal(s.wetness * 100.0);
	if (spin_mode->get_selected() != s.spin_mode) spin_mode->select(s.spin_mode);
	color->set_pick_color(s.color);
	slope_draw->set_pressed_no_signal(s.slope_draw);
	const bool tex = s.tool == sc::SCULPT_PAINT || s.tool == sc::SCULPT_SPRAY, slope = s.tool == sc::SCULPT_SLOPE;
	spin->set_visible(s.spin_mode != 1);
	height->set_visible(s.tool == sc::SCULPT_HEIGHT);
	wetness->set_visible(s.tool == sc::SCULPT_WETNESS);
	texture_box->set_visible(tex);
	color->set_visible(s.tool == sc::SCULPT_COLOR);
	pick_button->set_visible(tex || s.tool == sc::SCULPT_HEIGHT || s.tool == sc::SCULPT_COLOR || s.tool == sc::SCULPT_WETNESS);
	pick_a->set_visible(slope && !s.slope_draw);
	pick_b->set_visible(slope && !s.slope_draw);
	slope_draw->set_visible(slope);
	strength->set_visible(!(s.tool == sc::SCULPT_PAINT || s.tool == sc::SCULPT_AUTOSHADER || s.tool == sc::SCULPT_HOLES || s.tool == sc::SCULPT_NAVIGATION));
	pick_button->set_pressed_no_signal(e->get_pick() == ScatterSculptEditor::PICK_VALUE);
	pick_a->set_pressed_no_signal(e->get_pick() == ScatterSculptEditor::PICK_SLOPE_A);
	pick_b->set_pressed_no_signal(e->get_pick() == ScatterSculptEditor::PICK_SLOPE_B);
	if (tex) sync_textures(a);
	{
		const Array ls = a->get_paint_layers();
		String sig;
		for (int i = 0; i < ls.size(); i++) {
			Ref<ScatterPaintLayer> l = ls[i];
			sig += (l.is_valid() ? l->get_layer_name() + (l->get_enabled() ? "" : " (off)") : String("?")) + "\n";
		}
		if (sig != layer_signature) {
			layer_signature = sig;
			layer->clear();
			for (int i = 0; i < ls.size(); i++) {
				Ref<ScatterPaintLayer> l = ls[i];
				layer->add_item(String("Layer: ") + (l.is_valid() ? l->get_layer_name() + (l->get_enabled() ? "" : " (off)") : String("?")));
			}
		}
		layer->set_visible(!ls.is_empty());
		if (!ls.is_empty() && layer->get_selected() != a->get_active_paint_layer()) layer->select(a->get_active_paint_layer());
	}
	if (layer_list) { // also after an undo
		const Array ls = a->get_paint_layers();
		String ids = "#";
		for (int i = 0; i < ls.size(); i++) {
			const Object *o = ls[i];
			ids += String::num_uint64(o ? o->get_instance_id() : 0) + ",";
		}
		if (ids != layer_list_ids) {
			layer_list_ids = ids;
			layer_list->update_property();
		}
	}
	amount->set_value_no_signal(a->get_amount());
	feather->set_value_no_signal(a->get_feather());
	respect->set_pressed_no_signal(a->get_respect_protect());
	if (order->get_selected() != a->get_apply_order()) order->select(a->get_apply_order());
	clip->set_pressed_no_signal(a->get_clip_to_outline());
	// a lake's strokes: always on top of its basin, free to reach its shore; its outline is the shore, not what was painted
	order->set_visible(!a->is_lake());
	clip->set_visible(!a->is_lake());
	feather->set_visible(!a->is_lake());
	if (fit_button) fit_button->set_visible(!a->is_lake());
	int64_t ns = 0, nst = 0; // strokes of removed layers (kept until the save, for undo) are not counted
	for (const auto &st : a->get_parsed_strokes()) {
		if (!a->is_stroke_layer_kept(st->layer)) continue;
		ns++;
		nst += (int64_t)st->stamps.size();
	}
	String t = String::num_int64(ns) + (ns == 1 ? " stroke, " : " strokes, ") + String::num_int64(nst) + (nst == 1 ? " stamp" : " stamps");
	{
		const Array ls = a->get_paint_layers();
		const int al = a->get_active_paint_layer();
		Ref<ScatterPaintLayer> l = al >= 0 && al < ls.size() ? Ref<ScatterPaintLayer>(ls[al]) : Ref<ScatterPaintLayer>();
		if (l.is_valid()) {
			int in = 0;
			for (const auto &st : a->get_parsed_strokes()) in += st->layer == l->get_layer_id() ? 1 : 0;
			t += String("; layer '") + l->get_layer_name() + "': " + String::num_int64(in) + (in == 1 ? " stroke" : " strokes");
			if (l->get_stamps() > 1) t += String(", each stamp x") + String::num_int64(l->get_stamps());
			if (!l->get_enabled()) t += " (off)";
		}
	}
	if (!e->get_message().is_empty()) t = e->get_message();
	if (info->get_text() != t) info->set_text(t);
	syncing = false;
}

void SculptPanel::sync_textures(TerrainArea *p_area) {
	ScatterSculptEditor *e = ed();
	TerrainScatter *ts = p_area->get_scatter();
	Object *terrain = ts ? ts->get_terrain_object() : nullptr;
	Object *assets = terrain ? (Object *)terrain->call("get_assets") : nullptr;
	const int n = assets && assets->has_method("get_texture_count") ? (int)(int64_t)assets->call("get_texture_count") : 0;
	std::vector<Ref<Texture2D>> icons;
	PackedStringArray names;
	String sig = String::num_int64(n);
	for (int i = 0; i < n; i++) {
		const Ref<Resource> t = assets->call("get_texture_asset", i);
		Ref<Texture2D> th;
		if (t.is_valid() && t->has_method("get_thumbnail")) th = t->call("get_thumbnail");
		if (th.is_null() && t.is_valid() && t->has_method("get_albedo_texture")) th = t->call("get_albedo_texture");
		icons.push_back(th);
		names.push_back((String::num_int64(i) + " " + (t.is_valid() ? String(t->get("name")) : String())).strip_edges());
		sig += String("|") + names[i] + ":" + String::num_int64(th.is_valid() ? (int64_t)th->get_instance_id() : 0);
	}
	if (sig != texture_signature) {
		texture_signature = sig;
		texture_names = names;
		for (Button *b : textures) b->queue_free();
		textures.clear();
		const Ref<StyleBoxFlat> sel = scatter_selected_style();
		for (int i = 0; i < n; i++) {
			Button *b = memnew(Button);
			b->set_toggle_mode(true);
			b->set_custom_minimum_size(Vector2(52, 52));
			b->set_tooltip_text(names[i]);
			if (icons[i].is_valid()) {
				b->set_button_icon(icons[i]);
				b->set_expand_icon(true);
				b->set_icon_alignment(HORIZONTAL_ALIGNMENT_CENTER);
			} else {
				b->set_text(String::num_int64(i));
			}
			b->add_theme_stylebox_override("pressed", sel);
			b->add_theme_stylebox_override("hover_pressed", sel);
			b->connect("pressed", callable_mp(this, &SculptPanel::on_texture).bind(i));
			texture_grid->add_child(b);
			textures.push_back(b);
		}
	}
	for (int i = 0; i < (int)textures.size(); i++) {
		textures[i]->set_pressed_no_signal(i == e->settings.texture);
		textures[i]->set_modulate(i == e->settings.texture ? Color(1, 1, 1) : Color(0.75f, 0.75f, 0.75f));
	}
	const int t = e->settings.texture;
	texture_name->set_text(n == 0 ? String("No textures: add them in the Terrain3D asset dock.") : t >= 0 && t < n ? String("Texture: ") + texture_names[t] : String("Pick a texture"));
}

void SculptPanel::on_texture(int p_id) {
	if (ScatterSculptEditor *e = ed()) e->settings.texture = p_id;
	sync();
}

void SculptPanel::on_header() {
	if (ScatterSculptEditor *e = ed()) e->panel_open = !e->panel_open;
	sync();
}

void SculptPanel::on_mode(bool p_paint) {
	if (ScatterSculptEditor *e = ed()) {
		if (e->get_paint_mode_setting() != p_paint) e->set_painting_mode(p_paint);
	}
	if (ScatterEditorPlugin *p = ScatterEditorPlugin::get_singleton()) p->update_overlays();
	sync();
}

void SculptPanel::on_tool(int p_tool) {
	if (ScatterSculptEditor *e = ed()) {
		e->set_tool(p_tool);
		if (!e->get_paint_mode_setting()) e->set_painting_mode(true);
	}
	sync();
}

void SculptPanel::on_brush(int p_index) {
	if (ScatterSculptEditor *e = ed()) e->settings.brush = brush_names[p_index];
	on_brush_hover(-1);
	sync();
}

void SculptPanel::on_brush_hover(int p_index) { // the large preview: what the mouse is over, else the chosen brush
	ScatterSculptEditor *e = ed();
	if (p_index < 0 && e)
		for (int i = 0; i < brush_names.size(); i++)
			if (brush_names[i] == e->settings.brush) p_index = i;
	if (p_index < 0 || p_index >= (int)thumbs.size()) return;
	preview->set_texture(thumbs[p_index]);
	preview_name->set_text(brush_names[p_index].get_basename());
}

void SculptPanel::on_value(double) {
	ScatterSculptEditor *e = ed();
	if (syncing || !e) return;
	e->settings.size = (float)size->get_value();
	e->settings.strength = (float)strength->get_value() / 100.f;
	e->settings.gamma = (float)gamma->get_value();
	e->settings.spin = (float)spin->get_value();
	e->settings.height = (float)height->get_value();
	e->settings.wetness = (float)wetness->get_value() / 100.f;
}

void SculptPanel::on_option(int) {
	ScatterSculptEditor *e = ed();
	if (syncing || !e) return;
	e->settings.spin_mode = spin_mode->get_selected();
	sync();
}

void SculptPanel::on_color(const Color &p_color) {
	if (ScatterSculptEditor *e = ed()) e->settings.color = p_color;
}

void SculptPanel::on_check(bool p_on) {
	if (ScatterSculptEditor *e = ed()) e->settings.slope_draw = p_on;
	sync();
}

void SculptPanel::on_pick(int p_what) {
	if (ScatterSculptEditor *e = ed()) {
		if (!e->get_paint_mode_setting()) e->set_painting_mode(true);
		e->start_pick((ScatterSculptEditor::Pick)p_what);
	}
	sync();
}

void SculptPanel::set_area_property(const StringName &p_name, const Variant &p_value, bool p_merge) {
	TerrainArea *a = area();
	ScatterEditorPlugin *pl = ScatterEditorPlugin::get_singleton();
	EditorUndoRedoManager *ur = pl ? pl->get_undo_redo_manager() : nullptr;
	if (!a || !ur) return;
	ur->create_action(String("Set ") + String(p_name), p_merge ? UndoRedo::MERGE_ENDS : UndoRedo::MERGE_DISABLE, a);
	ur->add_do_property(a, p_name, p_value);
	ur->add_undo_property(a, p_name, a->get(p_name));
	ur->commit_action();
}

void SculptPanel::on_amount(double p_value) {
	if (!syncing) set_area_property("amount", p_value, true);
}
void SculptPanel::on_order(int p_index) {
	if (!syncing) set_area_property("apply_order", p_index, false);
}
void SculptPanel::on_layer(int p_index) {
	if (!syncing) set_area_property("active_paint_layer", p_index, false);
}
void SculptPanel::on_clip(bool p_on) {
	if (!syncing) set_area_property("clip_to_outline", p_on, false);
}

void SculptPanel::on_feather(double p_value) {
	if (!syncing) set_area_property("feather", p_value, true);
}
void SculptPanel::on_respect(bool p_on) {
	if (!syncing) set_area_property("respect_protect", p_on, false);
}
void SculptPanel::on_layer_list(const StringName &p_property, const Variant &p_value, const StringName &, bool) {
	set_area_property(p_property, p_value, false);
	timer = 0.f; // the list is redrawn by the next sync(), not from within its own signal
}
void SculptPanel::on_layer_resource(const String &, const Ref<Resource> &p_resource) { // "Edit" in a layer's menu
	if (p_resource.is_valid()) EditorInterface::get_singleton()->edit_resource(p_resource);
}

void SculptPanel::on_action(int p_action) {
	ScatterSculptEditor *e = ed();
	if (!e) return;
	if (p_action == 0) e->undo_stroke();
	else if (p_action == 1) e->clear_strokes();
	else if (p_action == 2) e->fit_outline();
	else collapse_dialog->popup_centered();
	sync();
}

void SculptPanel::on_collapse_confirmed() {
	if (ScatterSculptEditor *e = ed()) e->collapse_strokes();
	sync();
}
