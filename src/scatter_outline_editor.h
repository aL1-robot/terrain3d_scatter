#pragma once

#include <vector>

#include <godot_cpp/classes/camera3d.hpp>
#include <godot_cpp/classes/control.hpp>
#include <godot_cpp/classes/input_event.hpp>
#include <godot_cpp/classes/input_event_mouse_button.hpp>
#include <godot_cpp/classes/input_event_mouse_motion.hpp>
#include <godot_cpp/classes/undo_redo.hpp>
#include <godot_cpp/variant/array.hpp>
#include <godot_cpp/variant/string.hpp>
#include <godot_cpp/variant/vector2.hpp>
#include <godot_cpp/variant/vector3.hpp>

using namespace godot;

class ScatterEditorPlugin;
class TerrainArea;

// B2: mouse-only editor for a TerrainArea's outline, drawn over the 3D viewport. Not a Godot class: it is owned by
// ScatterEditorPlugin, which forwards viewport input and drawing to it while a TerrainArea is selected.
//
// Bindings (the volume is not a Path3D any more, D1, so this is the only editor acting on it):
//   drag a point          move it; it follows the terrain surface under the mouse
//   Shift+click           add a point on the nearest edge
//   Delete / Backspace    delete the selected point (refused below 3 points, 2 for a path); without one the key is Godot's
//   double-click a point  toggle smooth / sharp
//   drag a tangent knob   bend the curve at the selected (smooth) point; both sides stay mirrored
//                         (paths, P2: in 3D on the knob's height; Shift = up/down, Ctrl = onto the ground; the
//                         handle type decides what the other side does)
//   drag an axis arrow    (paths) move the selected point (X, Z) or one of its handles (X, Y, Z) along that axis only
//   drag a plane square   (paths) the same on two axes, like Godot's move gizmo: the point on X-Z (its height stays;
//                         the height knob is its Y), a handle on X-Z, X-Y or Y-Z; Shift = fine
//   drag the centre       move the whole shape
//   drag the radius knob  resize; Ctrl+wheel over the shape does the same in steps
//   drag the height knob  (paths) raise / lower the selected point; Shift = fine
//   Alt+wheel on a point  (paths) raise / lower it 0.1 m, with Shift 1 m
//   drag the width knob   (paths) widen / narrow the path at the selected point
//   Ctrl+wheel on a point (paths) its width offset 0.1 m, with Shift 1 m
//   Alt+drag a point      (paths) pull a new point out of it: from either end the path gets longer, from any point
//                         between them a branch starts there (its own TerrainPath, a child of this one)
//   Esc / right-click     cancel the running drag
// Every edit is one undo step (EditorUndoRedoManager).
class ScatterOutlineEditor {
public:
	enum HitKind { HIT_NONE, HIT_POINT, HIT_CENTER, HIT_RADIUS, HIT_TANGENT_IN, HIT_TANGENT_OUT, HIT_HEIGHT, HIT_WIDTH, HIT_AXIS, HIT_PLANE };

	explicit ScatterOutlineEditor(ScatterEditorPlugin *p_plugin) : plugin(p_plugin) {}

	void set_volume(TerrainArea *p_volume);
	TerrainArea *get_volume() const;
	void set_enabled(bool p_enabled);
	bool is_enabled() const { return enabled; }

	// Returns an EditorPlugin::AfterGUIInput value.
	int32_t gui_input(Camera3D *p_camera, const Ref<InputEvent> &p_event);
	void draw(Control *p_overlay, Camera3D *p_camera, bool p_handles = true); // E1: without handles while painting
	void tick(double p_delta);

	int get_selected_point() const { return selected; }
	bool selected_is_smooth() const;
	// Toolbar actions. Each is one undo step.
	void toggle_smooth_selected();
	void delete_selected();
	void reset_to_circle(float p_radius);
	// D3 path point heights. The height is the path surface (the point's world Y minus surface_offset), which is what
	// the path carves to with height_mode Follow curve. Setting one switches a path to Follow curve (same undo step).
	bool is_path() const;
	bool get_selected_height(float &r_height, float &r_ground) const;
	void set_selected_height(float p_height);
	void selected_to_ground();
	// D3 path point width: r_offset is the point's own +/- metres, r_width the full width there (random included)
	bool get_selected_width(float &r_offset, float &r_width) const;
	void set_selected_width_offset(float p_offset);
	// P2 path handle types (TerrainPath::HandleMode); -1 = no path point selected
	int get_selected_handle_mode() const;
	// P6 bank check for the selected river point: freeboard (m, negative = spills), side (0 left, 1 right), the
	// suggested widening (0 = none / not simulated). False without a check.
	bool get_selected_bank(float &r_freeboard, int &r_side, float &r_widen) const;
	void widen_selected();
	// P8: the selected path point's depth offset
	bool get_selected_depth_offset(float &r_offset) const;
	void set_selected_depth_offset(float p_offset);
	bool get_selected_bank_value(int p_which, float &r_value, bool &r_own) const; // TerrainPath::PointBank
	void set_selected_bank_value(int p_which, float p_value);
	void reset_selected_banks(); // back to the path's own
	bool get_selected_flow_speed(float &r_speed) const;
	void set_selected_flow_speed(float p_speed);
	// stepped bed: the selected path point's step mode (TerrainPath::StepMode), -1 without a point
	int get_selected_step() const;
	void set_selected_step(int p_mode);
	// and a Fall point's height, pool depth, pool length (TerrainPath::StepValue), as used; -1 without a point
	float get_selected_step_value(int p_which) const;
	void set_selected_step_value(int p_which, float p_value);
	// River networks: a branch of the edited river, ending on it at the selected point (or the middle)
	void add_branch_here();
	// river sound: the selected point's sound mode (sc::RiverSoundMode), -1 without a point; a sound marker at the
	// selected point (or the middle)
	int get_selected_sound_mode() const;
	void set_selected_sound_mode(int p_mode);
	void add_sound_marker_here();
	// Widens every point that spills (simulated water) or lowers water_level to fit (fixed-level water). One undo step.
	// Returns a short message for the panel.
	String fix_all_spills();
	void set_selected_handle_mode(int p_mode);
	void smooth_all();

private:
	ScatterEditorPlugin *plugin = nullptr;
	uint64_t volume_id = 0; // never a raw pointer: the node can be freed while selected
	bool enabled = true;

	HitKind hover_kind = HIT_NONE;
	int hover_index = -1;
	int hover_axis = -1; // HIT_AXIS: which arrow (see axis_arrow)
	mutable int picked_axis = -1; // set by pick() when it returns HIT_AXIS or HIT_PLANE (a plane's code, see plane_quad)
	int selected = -1;

	bool dragging = false;
	HitKind drag_kind = HIT_NONE;
	int drag_index = -1;
	Array drag_before;
	// the centre handle of an area moves the node itself (its origin stays the outline's centre, so the transform gizmo
	// scales and rotates about the middle): the node's transform when the drag started, before any re-centring
	bool drag_moves_node = false;
	Transform3D drag_before_xform;
	Vector3 drag_origin; // the node's global origin after re-centring
	Vector3 drag_start_hit;
	// the outline and its inner lines on the ground, as last drawn: a moving camera needs no new heights
	struct Draped {
		uint64_t key = 0, usec = 0;
		std::vector<Vector3> outline;
		std::vector<std::vector<Vector3>> inner;
	};
	Draped draped;
	std::vector<Vector3> drag_start_world; // world positions of all points when the drag started
	std::vector<Vector3> drag_start_in, drag_start_out; // local handles
	Vector2 drag_start_offset; // E1: the strokes' offset when the drag started
	Vector2 drag_centre; // world XZ
	float drag_start_radius = 1.f;
	Vector2 drag_start_mouse; // D3 height knob: screen position at the start
	float drag_metres_per_px = 0.05f;
	float drag_height = 0.f; // metres raised so far
	Vector3 drag_knob; // P2: where a path's tangent knob is being dragged to (world)
	bool drag_snap_ground = false; // P2: Ctrl while dragging a path point (Follow curve): onto the ground
	// a click on a handle moves nothing until the mouse has moved a few pixels (a hand never holds it quite still)
	bool drag_waiting = false;
	Vector2 drag_press_mouse;
	int drag_old_height_mode = -1; // D3: the path's height_mode before a height drag (-1 = not a path)
	// axis drag (an X / Y / Z arrow): which arrow (-1 = none), its screen direction and scale, metres moved so far
	int drag_axis = -1;
	Vector2 drag_axis_dir;
	float drag_axis_px_per_m = 1.f;
	String drag_name; // undo step of the running drag, when it isn't the kind's own
	int drag_selected = -1; // selected point put back when the drag is cancelled
	// extrude (Alt+drag)
	bool extrude_armed = false; // Alt is held over a path: its points show that they can be pulled
	int extrude_index = -1; // the point being pulled (-1 = none pressed yet)
	bool extrude_branch = false; // pulling a branch: nothing is in the scene until the release
	Vector2 extrude_press; // where the mouse went down
	Vector3 extrude_to; // the branch's far end (world)
	uint64_t select_point_of = 0; // the new branch: when it is edited, select_point is selected on it
	int select_point = -1;
	float drag_axis_metres = 0.f;
	Vector3 drag_axis_origin; // the point or handle where the drag started (world)
	// plane drag (a two-axis square): its code (-1 = none), where the mouse ray met the plane last, the move so far
	int drag_plane = -1;
	Vector3 drag_plane_last, drag_plane_move;

	String message; // shown in the viewport hint for a few seconds (e.g. "needs at least 3 points")
	float message_timer = 0.f;

	// geometry helpers
	float draped_y(float p_x, float p_z, float p_fallback) const;
	bool ray_hit(Camera3D *p_camera, const Vector2 &p_mouse, Vector3 &r_hit) const;
	void centre_and_radius(Vector2 &r_centre, float &r_radius) const;
	Vector3 centre_world() const;
	Vector3 radius_world() const;
	// The resize diamond on screen: outside the shape, a fixed gap beyond its widest extent, between the points of the
	// default circle, so it never sits on a point (points are picked first and would hide it).
	bool radius_knob_screen(Camera3D *p_camera, Vector2 &r_screen) const;
	HitKind pick(Camera3D *p_camera, const Vector2 &p_mouse, int &r_index) const;
	bool mouse_inside_shape(Camera3D *p_camera, const Vector2 &p_mouse) const;
	bool point_is_smooth(int p_index) const;
	// D1: world position of the in / out tangent knob of point p_index, draped like the points. False for a sharp point.
	bool tangent_world(int p_index, bool p_out, Vector3 &r_world) const;
	// D3: a path whose points keep their own heights (height_mode Follow curve)
	bool keeps_heights() const;
	// D3: screen position of the height knob of the selected path point
	bool height_knob_screen(Camera3D *p_camera, Vector2 &r_screen) const;
	// D3: world position of the width knob (on the right edge at the selected path point)
	bool width_knob_world(Vector3 &r_world) const;
	// Axis arrows of the selected path point and its handles. p_code = target x 3 + axis: target 0 the point, 1 its in
	// handle, 2 its out handle; axis 0 X, 1 Y, 2 Z (the point's Y is the height knob). r_base / r_tip on screen,
	// r_origin the point or handle (world), r_px_per_m: screen pixels per metre along the axis there. False when that
	// arrow isn't shown (no such handle, or the axis points at the camera).
	bool axis_arrow(Camera3D *p_camera, int p_code, Vector2 &r_base, Vector2 &r_tip, Vector3 *r_origin = nullptr, float *r_px_per_m = nullptr) const;
	// Two-axis squares, like Godot's move gizmo. p_code = target x 3 + the axis the plane is normal to (0: the Y-Z plane,
	// 1: X-Z, 2: X-Y); targets as for axis_arrow. The point has only X-Z (its Y is the height knob). r_quad: the square
	// on screen (4 corners), r_origin the point or handle (world). False when not shown (seen edge-on).
	bool plane_quad(Camera3D *p_camera, int p_code, PackedVector2Array &r_quad, Vector3 *r_origin = nullptr) const;
	void update_plane_drag(Camera3D *p_camera, const Vector2 &p_mouse, bool p_fine);

	// editing
	void begin_drag(HitKind p_kind, int p_index, const Vector3 &p_hit);
	void update_drag(const Vector3 &p_hit);
	void end_drag(bool p_commit);
	void update_height_drag(const Vector2 &p_mouse, bool p_fine);
	void update_path_tangent_drag(Camera3D *p_camera, const Vector2 &p_mouse, bool p_vertical, bool p_ground);
	void apply_tangent_knob(); // the dragged handle to drag_knob (the other side follows its handle mode)
	void update_axis_drag(const Vector2 &p_mouse, bool p_fine);
	void set_point_handle_mode(int p_index, int p_mode);
	bool ray_plane_y(Camera3D *p_camera, const Vector2 &p_mouse, float p_y, Vector3 &r_hit) const;
	float metres_per_px(Camera3D *p_camera, const Vector3 &p_world) const;
	void set_point_height(int p_index, float p_world_y, const String &p_name, UndoRedo::MergeMode p_merge);
	void set_point_width_offset(int p_index, float p_offset, UndoRedo::MergeMode p_merge);
	void insert_point(const Vector3 &p_hit);
	// p_before with a point at p_at; its width, depth and so on come from its neighbours
	Array with_point(const Array &p_before, int p_at, const Vector3 &p_local, const Vector3 &p_in, const Vector3 &p_out) const;
	int pick_point(Camera3D *p_camera, const Vector2 &p_mouse) const; // the path point under the mouse, -1 for none
	bool is_end_point(int p_index) const;
	// where point p_index goes while it is dragged (or pulled): on the ground, or level when the path keeps its heights
	bool drag_target(Camera3D *p_camera, const Vector2 &p_mouse, float p_level, bool p_ground, Vector3 &r_hit) const;
	void cancel_extrude();
	void arm_extrude(bool p_on);
	int32_t extrude_motion(Camera3D *p_camera, const Ref<InputEventMouseMotion> &p_event);
	int32_t extrude_button(Camera3D *p_camera, const Ref<InputEventMouseButton> &p_event);
	void finish_extrude_branch();
	void delete_point(int p_index);
	void toggle_smooth(int p_index);
	void scale_about_centre(float p_factor);
	void recentre_origin(TerrainArea *p_area);
	void commit(const String &p_name, const Array &p_before, const Array &p_after, UndoRedo::MergeMode p_merge = UndoRedo::MERGE_DISABLE);
	// D3: the same, and the path ends up in height_mode Follow curve (p_old_mode is put back on undo)
	void commit_heights(const String &p_name, const Array &p_before, const Array &p_after, int p_old_mode, UndoRedo::MergeMode p_merge);
	void set_message(const String &p_text);
	void redraw() const;
	uint64_t last_preview_usec = 0;
	void preview_path_mesh(); // P6: the water / road follows while dragging (throttled)
};
