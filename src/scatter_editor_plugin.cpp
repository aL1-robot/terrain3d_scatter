#include "scatter_editor_plugin.h"
#include "plugin_version.h"
#include <godot_cpp/classes/accept_dialog.hpp>
#include <godot_cpp/classes/file_access.hpp>

#include <godot_cpp/classes/camera3d.hpp>
#include <godot_cpp/classes/editor_interface.hpp>
#include <godot_cpp/classes/os.hpp>
#include <godot_cpp/classes/resource_loader.hpp>
#include <godot_cpp/classes/script.hpp>
#include <godot_cpp/classes/control.hpp>
#include <godot_cpp/classes/editor_selection.hpp>
#include <godot_cpp/classes/sub_viewport.hpp>
#include <godot_cpp/classes/scene_tree.hpp>
#include <godot_cpp/classes/time.hpp>
#include <godot_cpp/classes/line_edit.hpp>
#include <algorithm>
#include <cmath>
#include <godot_cpp/classes/v_separator.hpp>
#include <godot_cpp/classes/h_separator.hpp>
#include <godot_cpp/core/class_db.hpp>
#include <godot_cpp/variant/callable_method_pointer.hpp>
#include <godot_cpp/variant/utility_functions.hpp>

#include "scatter_inspector.h"
#include "scatter_outline_editor.h"
#include "sculpt_brushes.h"
#include "sculpt_editor.h"
#include <godot_cpp/classes/editor_settings.hpp>
#include "scatter_status.h"
#include <godot_cpp/classes/font.hpp>
#include <godot_cpp/classes/style_box_flat.hpp>
#include <godot_cpp/classes/input_event_mouse_button.hpp>
#include "terrain_path.h"
#include "legacy_nodes.h"
#include "terrain_area.h"
#include "terrain_scatter.h"

using namespace godot;

// 1234567 -> "1,234,567"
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

void ScatterEditorPlugin::_bind_methods() {}

// Phase 4 A2
void ScatterEditorPlugin::on_outlines_toggled(bool p_on) {
	ScatterGizmoPlugin::show_all_outlines = p_on;
	if (EditorInterface *ei = EditorInterface::get_singleton()) {
		Ref<EditorSettings> es = ei->get_editor_settings();
		if (es.is_valid()) es->set_setting("terrain3d_scatter/show_all_outlines", p_on);
	}
	refresh_area_gizmos();
}

void ScatterEditorPlugin::on_editor_selection_changed() {
	if (!ScatterGizmoPlugin::show_all_outlines) refresh_area_gizmos(); // which outlines show follows the selection
}

void ScatterEditorPlugin::refresh_area_gizmos() {
	SceneTree *tree = get_tree();
	if (!tree) return;
	const TypedArray<Node> areas = tree->get_nodes_in_group(sc_groups::volumes);
	for (int i = 0; i < areas.size(); i++)
		if (Node3D *n = Object::cast_to<Node3D>((Object *)areas[i])) n->update_gizmos();
}

ScatterEditorPlugin::~ScatterEditorPlugin() {
	delete outline;
	outline = nullptr;
	delete sculpt;
	sculpt = nullptr;
}

TerrainScatter *ScatterEditorPlugin::get_target() const {
	if (target_id == 0) return nullptr;
	Object *o = UtilityFunctions::instance_from_id((int64_t)target_id); // null if the node was freed
	return Object::cast_to<TerrainScatter>(o);
}

// The addon's files and its library must come from the same release. An update copied while Godot was open can leave the
// old library in place (Windows keeps it locked; elsewhere the running editor keeps using it): the plugin then half works.
// The addon's VERSION file is compared with the version compiled into the library, and a mismatch is explained.
// N1, testing only: T3D_SCATTER_EDITOR_TEST=/path/to/test.gd runs that script inside the editor (a Node script, added
// under the editor's base control), so editor-only behaviour (deleting areas, saving, reloading) can be checked from a
// script. Without the variable nothing happens.
void ScatterEditorPlugin::start_editor_test() {
	OS *os = OS::get_singleton();
	const String path = os ? os->get_environment("T3D_SCATTER_EDITOR_TEST") : String();
	if (path.is_empty()) return;
	Ref<Script> script = ResourceLoader::get_singleton()->load(path, "", ResourceLoader::CACHE_MODE_IGNORE);
	EditorInterface *ei = EditorInterface::get_singleton();
	if (script.is_null() || !ei || !ei->get_base_control()) {
		UtilityFunctions::push_error("Terrain3D Scatter: could not run the editor test script '", path, "'.");
		return;
	}
	Node *runner = memnew(Node);
	runner->set_name("T3DScatterEditorTest");
	runner->set_script(script);
	ei->get_base_control()->add_child(runner);
	UtilityFunctions::print("Terrain3D Scatter: running editor test ", path);
}

void ScatterEditorPlugin::check_install_version() {
	const String lib = t3ds_version();
	const String path = "res://addons/terrain3d_scatter/VERSION";
	const String files = FileAccess::file_exists(path) ? FileAccess::get_file_as_string(path).strip_edges() : String();
	if (files == lib) return;
	const String text = files.is_empty()
			? String("The Terrain3D Scatter library is version ") + lib + ", but the addon folder has no VERSION file: its files come from an older release.\n\nClose Godot, delete the folder addons/terrain3d_scatter, copy the new one in, and open the project again."
			: String("Terrain3D Scatter is only half updated: its files are version ") + files + ", but the library that is running is version " + lib + ".\n\nThis happens when the addon is copied while Godot is open. Close Godot, delete the folder addons/terrain3d_scatter, copy the new one in, and open the project again. Until then some features may not work.";
	UtilityFunctions::push_error(text.replace("\n\n", " "));
	EditorInterface *ei = EditorInterface::get_singleton();
	Control *base = ei ? ei->get_base_control() : nullptr;
	if (!base) return;
	AcceptDialog *d = memnew(AcceptDialog);
	d->set_title("Terrain3D Scatter: update not finished");
	d->set_text(text);
	d->set_autowrap(true);
	d->set_min_size(Vector2i(520, 0));
	base->add_child(d);
	d->connect("confirmed", callable_mp((Node *)d, &Node::queue_free));
	d->connect("canceled", callable_mp((Node *)d, &Node::queue_free));
	d->popup_centered();
}

void ScatterEditorPlugin::_enter_tree() {
	singleton = this;
	UtilityFunctions::print("Terrain3D Scatter ", t3ds_version(), " (library ", t3ds_build_stamp(), ").");
	callable_mp(this, &ScatterEditorPlugin::check_install_version).call_deferred(); // once the editor is up
	callable_mp(this, &ScatterEditorPlugin::start_editor_test).call_deferred(); // N1, testing only

	toolbar = memnew(HFlowContainer);
	Label *title = memnew(Label);
	title->set_text("Scatter");
	toolbar->add_child(title);

	pause_button = memnew(Button);
	pause_button->set_text("Pause updates");
	pause_button->set_toggle_mode(true);
	pause_button->set_tooltip_text("Hold all automatic re-scattering. Edits are remembered and applied once when you turn this off.");
	pause_button->connect("toggled", callable_mp(this, &ScatterEditorPlugin::on_pause_toggled));
	toolbar->add_child(pause_button);

	scatter_button = memnew(Button);
	scatter_button->set_text("Scatter all");
	scatter_button->set_tooltip_text("Scatter everything under the volumes now, at full density.");
	scatter_button->connect("pressed", callable_mp(this, &ScatterEditorPlugin::on_scatter_pressed));
	toolbar->add_child(scatter_button);

	toolbar->add_child(memnew(VSeparator));
	progress_bar = memnew(ProgressBar);
	progress_bar->set_min(0.0);
	progress_bar->set_max(1.0);
	progress_bar->set_show_percentage(false);
	progress_bar->set_custom_minimum_size(Vector2(120, 0));
	progress_bar->set_v_size_flags(Control::SIZE_SHRINK_CENTER);

	cancel_button = memnew(Button);
	cancel_button->set_text("Cancel");
	cancel_button->set_tooltip_text("Stop the running scatter (cells already written stay as they are) or river simulation (the water stays as it was).");
	cancel_button->connect("pressed", callable_mp(this, &ScatterEditorPlugin::on_cancel_pressed));
	cancel_button->set_disabled(true);

	// Fixed sizes everywhere, and nothing is shown or hidden while scattering, so the bar never shifts or jitters.
	status_label = memnew(Label);
	status_label->set_custom_minimum_size(Vector2(380, 0));
	status_label->set_clip_text(true);
	status_label->set_text_overrun_behavior(TextServer::OVERRUN_TRIM_ELLIPSIS);
	status_label->set_mouse_filter(Control::MOUSE_FILTER_PASS); // tooltip = the full text
	status_label->set_v_size_flags(Control::SIZE_SHRINK_CENTER);
	toolbar->add_child(status_label);
	toolbar->add_child(progress_bar);
	toolbar->add_child(cancel_button);
	warnings_label = memnew(Label); // A2: warnings in the status line
	warnings_label->add_theme_color_override("font_color", Color(1.f, 0.68f, 0.3f));
	warnings_label->set_mouse_filter(Control::MOUSE_FILTER_PASS); // so the tooltip shows
	warnings_label->set_custom_minimum_size(Vector2(100, 0));
	warnings_label->set_v_size_flags(Control::SIZE_SHRINK_CENTER);
	toolbar->add_child(warnings_label);

	// B2: outline editing, only while a TerrainArea is selected (its tools are in the inspector, see create_outline_panel)
	outline = new ScatterOutlineEditor(this);
	sculpt = new ScatterSculptEditor(this); // E1
	convert_button = memnew(Button);
	convert_button->set_text("Convert old nodes");
	convert_button->set_tooltip_text("Some nodes have new names: ScatterVolume is TerrainArea, ScatterPath is TerrainPath, ScatterCollider is TerrainCollider. Replaces this scene's old ones by the new, with the same settings, children and name (one undo step). Not required: the old nodes keep working.");
	convert_button->connect("pressed", callable_mp(this, &ScatterEditorPlugin::on_convert_pressed));
	convert_button->hide();
	toolbar->add_child(convert_button);
	if (EditorInterface *ei = EditorInterface::get_singleton()) {
		Ref<EditorSettings> es = ei->get_editor_settings();
		if (es.is_valid() && !es->has_setting(SculptBrushes::EXTRA_SETTING)) es->set_setting(SculptBrushes::EXTRA_SETTING, String());
		if (es.is_valid()) {
			es->set_initial_value(SculptBrushes::EXTRA_SETTING, String(), false);
			Dictionary info;
			info["name"] = SculptBrushes::EXTRA_SETTING;
			info["type"] = Variant::STRING;
			info["hint"] = PROPERTY_HINT_GLOBAL_DIR;
			es->add_property_info(info);
		}
	}

	overwrite_dialog = memnew(ConfirmationDialog);
	overwrite_dialog->set_title("Overwrite hand-painted instances?");
	overwrite_dialog->set_ok_button_text("Overwrite");
	overwrite_dialog->connect("confirmed", callable_mp(this, &ScatterEditorPlugin::on_overwrite_confirmed));
	if (EditorInterface *ei = EditorInterface::get_singleton()) {
		if (Control *base = ei->get_base_control()) base->add_child(overwrite_dialog);
	}

	// Phase 4 A2: outlines of areas and paths: only what is selected, unless this is on (remembered in the editor settings)
	outlines_button = memnew(Button);
	outlines_button->set_text("Outlines");
	outlines_button->set_toggle_mode(true);
	outlines_button->set_flat(true);
	outlines_button->set_tooltip_text("Show the outline of every TerrainArea and TerrainPath (and click them to select). Off: only the selected area or path, and the areas and paths of a selected TerrainScatter.");
	if (EditorInterface *ei = EditorInterface::get_singleton()) {
		Ref<EditorSettings> es = ei->get_editor_settings();
		static const char *KEY = "terrain3d_scatter/show_all_outlines";
		if (es.is_valid()) {
			if (!es->has_setting(KEY)) es->set_setting(KEY, false);
			es->set_initial_value(KEY, false, false);
			ScatterGizmoPlugin::show_all_outlines = (bool)es->get_setting(KEY);
		}
		if (EditorSelection *sel = ei->get_selection()) sel->connect("selection_changed", callable_mp(this, &ScatterEditorPlugin::on_editor_selection_changed));
	}
	outlines_button->set_pressed_no_signal(ScatterGizmoPlugin::show_all_outlines);
	outlines_button->connect("toggled", callable_mp(this, &ScatterEditorPlugin::on_outlines_toggled));
	add_control_to_container(CONTAINER_SPATIAL_EDITOR_MENU, outlines_button);

	inspector_plugin = Ref<EditorInspectorPlugin>(memnew(ScatterInspectorPlugin));
	add_inspector_plugin(inspector_plugin);
	gizmo_plugin = Ref<EditorNode3DGizmoPlugin>(memnew(ScatterGizmoPlugin));
	add_node_3d_gizmo_plugin(gizmo_plugin);

	toolbar->hide(); // shown by _make_visible when a TerrainScatter or TerrainArea is selected
	add_control_to_container(CONTAINER_SPATIAL_EDITOR_BOTTOM, toolbar);
	set_process(true);
	set_force_draw_over_forwarding_enabled(); // P6: the paths' progress rings show in every 3D view
}

void ScatterEditorPlugin::_exit_tree() {
	set_process(false);
	if (outlines_button) {
		if (EditorInterface *ei = EditorInterface::get_singleton())
			if (EditorSelection *sel = ei->get_selection()) {
				const Callable cb = callable_mp(this, &ScatterEditorPlugin::on_editor_selection_changed);
				if (sel->is_connected("selection_changed", cb)) sel->disconnect("selection_changed", cb);
			}
		remove_control_from_container(CONTAINER_SPATIAL_EDITOR_MENU, outlines_button);
		outlines_button->queue_free();
		outlines_button = nullptr;
	}
	if (inspector_plugin.is_valid()) {
		remove_inspector_plugin(inspector_plugin);
		inspector_plugin.unref();
	}
	if (gizmo_plugin.is_valid()) {
		remove_node_3d_gizmo_plugin(gizmo_plugin);
		gizmo_plugin.unref();
	}
	warnings_label = nullptr;
	overlay_cancel_rects.clear();
	sim_cancel_rects.clear();
	if (toolbar) {
		remove_control_from_container(CONTAINER_SPATIAL_EDITOR_BOTTOM, toolbar);
		toolbar->queue_free();
		toolbar = nullptr;
		pause_button = nullptr;
		scatter_button = nullptr;
		progress_bar = nullptr;
		cancel_button = nullptr;
		status_label = nullptr;
	}
	// the outline tools belong to the inspector, which frees them
	outline_panel_id = 0;
	outline_panel_volume_id = 0;
	outline_sections.clear();
	if (outline) outline->set_volume(nullptr);
	if (sculpt) sculpt->set_area(nullptr);
	SculptBrushes::clear();
	convert_button = nullptr;
	edited_volume_id = 0;
	if (overwrite_dialog) {
		overwrite_dialog->queue_free();
		overwrite_dialog = nullptr;
	}
	overwrite_target_id = 0;
	target_id = 0;
	if (singleton == this) singleton = nullptr;
}

bool ScatterEditorPlugin::_handles(Object *p_object) const {
	return Object::cast_to<TerrainScatter>(p_object) || Object::cast_to<TerrainArea>(p_object);
}

void ScatterEditorPlugin::_edit(Object *p_object) {
	TerrainArea *vol = Object::cast_to<TerrainArea>(p_object);
	edited_volume_id = vol ? vol->get_instance_id() : 0;
	if (sculpt) sculpt->set_area(vol && !vol->is_path() ? vol : nullptr); // ends a running stroke while its node is still the target
	if (outline) outline->set_volume(vol);
	if (vol && outline_panel_id && UtilityFunctions::instance_from_id((int64_t)outline_panel_id)) circle_radius->set_value(vol->get_shape_radius());
	refresh_outline_toolbar();
	target_id = 0;
	if (TerrainScatter *ts = Object::cast_to<TerrainScatter>(p_object)) {
		target_id = ts->get_instance_id();
	} else if (TerrainArea *v = Object::cast_to<TerrainArea>(p_object)) {
		// a volume is controlled by the TerrainScatter that uses it (may be null: the toolbar then says so)
		if (TerrainScatter *ts = v->get_scatter()) target_id = ts->get_instance_id();
	}
	refresh_toolbar(true);
}

void ScatterEditorPlugin::_make_visible(bool p_visible) {
	if (toolbar) toolbar->set_visible(p_visible);
	if (!p_visible) {
		edited_volume_id = 0;
		if (sculpt) sculpt->set_area(nullptr);
		if (outline) outline->set_volume(nullptr);
		refresh_outline_toolbar();
	}
	if (p_visible) refresh_toolbar(true);
}

// ------------------------------------------------------------------ B2 outline editor
Control *ScatterEditorPlugin::create_outline_panel(TerrainArea *p_volume) {
	// Grouped rows, each with a dim heading on the left; a row's buttons wrap under its own heading
	outline_sections.clear();
	outline_box = memnew(VBoxContainer);
	outline_box->add_theme_constant_override("separation", 4);
	HFlowContainer *shape_flow = add_outline_section("Shape", false);
	HFlowContainer *point_flow = add_outline_section("Point", true);
	HBoxContainer *height_box = add_outline_line(point_flow); // Height [field] [To ground]
	GridContainer *point_grid = add_outline_grid(point_flow); // Width, Depth, Speed
	HFlowContainer *banks_flow = add_outline_section("Banks", true);
	GridContainer *banks_grid = add_outline_grid(banks_flow); // angle and shoulder, left and right
	HFlowContainer *step_flow = add_outline_section("Step", true);
	GridContainer *step_grid = add_outline_grid(step_flow); // the Fall's or the Waterfall's values
	HFlowContainer *sound_flow = add_outline_section("Sound", true);
	HFlowContainer *river_flow = add_outline_section("River", true);
	HFlowContainer *status_flow = add_outline_section("", false);
	outline_toggle = memnew(Button);
	outline_toggle->set_text("Edit outline");
	outline_toggle->set_toggle_mode(true);
	outline_toggle->set_pressed_no_signal(!outline || outline->is_enabled());
	outline_toggle->set_tooltip_text("Edit the volume's outline in the viewport: drag points (they follow the terrain), Shift+click to add, Delete or Backspace to delete the selected one, double-click for smooth/sharp, drag the yellow knobs of the selected point to bend the curve, drag the centre to move, drag the diamond or Ctrl+wheel to resize. Turn off to hide the editor (the thin outline stays)");
	outline_toggle->connect("toggled", callable_mp(this, &ScatterEditorPlugin::on_outline_toggled));
	shape_flow->add_child(outline_toggle);
	smooth_button = memnew(Button);
	smooth_button->set_text("Smooth");
	smooth_button->set_tooltip_text("Toggle the selected point between smooth (curved) and sharp (corner). Same as double-clicking it.");
	smooth_button->connect("pressed", callable_mp(this, &ScatterEditorPlugin::on_smooth_pressed));
	point_flow->add_child(smooth_button);
	delete_point_button = memnew(Button);
	delete_point_button->set_text("Delete point");
	delete_point_button->set_tooltip_text("Delete the selected point (a volume keeps at least 3). Same as Delete or Backspace in the 3D view.");
	delete_point_button->connect("pressed", callable_mp(this, &ScatterEditorPlugin::on_delete_point_pressed));
	point_flow->add_child(delete_point_button);
	// P2: handle type of the selected path point, and Smooth all
	handle_mode = memnew(OptionButton);
	handle_mode->add_item("Auto", 0);
	handle_mode->add_item("Aligned", 1);
	handle_mode->add_item("Free", 2);
	handle_mode->add_item("Sharp", 3);
	handle_mode->set_tooltip_text("Handles of the selected path point.\nAuto: smooth, follows the neighbouring points.\nAligned: you set them; both sides stay in line, each keeps its length.\nFree: each side on its own (a bend with a corner).\nSharp: no handles.\nDragging an Auto handle makes it Aligned. Double-click a point: Sharp / Auto.");
	handle_mode->connect("item_selected", callable_mp(this, &ScatterEditorPlugin::on_handle_mode_selected));
	point_flow->add_child(handle_mode);
	smooth_all_button = memnew(Button);
	smooth_all_button->set_text("Smooth all");
	smooth_all_button->set_tooltip_text("Give every point of the path Auto handles: a smooth curve through all points (undoable).");
	smooth_all_button->connect("pressed", callable_mp(this, &ScatterEditorPlugin::on_smooth_all_pressed));
	shape_flow->add_child(smooth_all_button);
	// D3: exact height of the selected path point
	point_height_label = outline_field_label("Height");
	height_box->add_child(point_height_label);
	point_height = memnew(SpinBox);
	point_height->set_min(-10000.0);
	point_height->set_max(10000.0);
	point_height->set_step(0.01);
	point_height->set_allow_greater(true);
	point_height->set_allow_lesser(true);
	point_height->set_suffix("m");
	point_height->set_custom_minimum_size(Vector2(110, 0));
	point_height->set_tooltip_text("Height of the selected path point (world Y of the path surface). Setting it switches the path's height_mode to Follow curve. In the viewport: drag the arrow knob above the point, or Alt+wheel over it (Shift: 1 m steps).");
	point_height->connect("value_changed", callable_mp(this, &ScatterEditorPlugin::on_point_height_changed));
	height_box->add_child(point_height);
	ground_button = memnew(Button);
	ground_button->set_text("To ground");
	ground_button->set_tooltip_text("Put the selected path point on the terrain under it (switches height_mode to Follow curve).");
	ground_button->connect("pressed", callable_mp(this, &ScatterEditorPlugin::on_ground_pressed));
	height_box->add_child(ground_button);
	point_width_label = outline_field_label("Width");
	point_grid->add_child(point_width_label);
	point_width = memnew(SpinBox);
	point_width->set_min(-100.0);
	point_width->set_max(100.0);
	point_width->set_step(0.01);
	point_width->set_allow_greater(true);
	point_width->set_allow_lesser(true);
	point_width->set_prefix(String::utf8("±"));
	point_width->set_suffix("m");
	point_width->set_custom_minimum_size(Vector2(110, 0));
	point_width->set_tooltip_text("Width offset of the selected path point: + wider, - narrower than the path's width there. It blends smoothly to the next points. In the viewport: drag the round knob on the edge, or Ctrl+wheel over the point (Shift: 1 m steps).");
	point_width->connect("value_changed", callable_mp(this, &ScatterEditorPlugin::on_point_width_changed));
	point_grid->add_child(point_width);
	// P8: depth offset and pin of the selected path point
	point_depth_label = outline_field_label("Depth");
	point_grid->add_child(point_depth_label);
	point_depth = memnew(SpinBox);
	point_depth->set_min(-50.0);
	point_depth->set_max(50.0);
	point_depth->set_step(0.01);
	point_depth->set_allow_greater(true);
	point_depth->set_allow_lesser(true);
	point_depth->set_prefix(String::utf8("±"));
	point_depth->set_suffix("m");
	point_depth->set_custom_minimum_size(Vector2(110, 0));
	point_depth->set_tooltip_text("Extra depth at the selected point: + a deeper pool, - a shallow riffle. Added to the path's depth and blended to the next points; the water level stays the same, so a pool is deeper water.");
	point_depth->connect("value_changed", callable_mp(this, &ScatterEditorPlugin::on_point_depth_changed));
	point_grid->add_child(point_depth);
	point_speed_label = outline_field_label("Speed");
	point_grid->add_child(point_speed_label);
	point_speed = memnew(SpinBox);
	point_speed->set_min(0.0);
	point_speed->set_max(10.0);
	point_speed->set_step(0.05);
	point_speed->set_allow_greater(true);
	point_speed->set_prefix("x");
	point_speed->set_custom_minimum_size(Vector2(110, 0));
	point_speed->set_tooltip_text("How fast the current runs at the selected point (1 = normal), blended to the next points. For fixed-level water; simulated water has its own speed everywhere.");
	point_speed_label->set_tooltip_text(point_speed->get_tooltip_text());
	point_speed->connect("value_changed", callable_mp(this, &ScatterEditorPlugin::on_point_speed_changed));
	point_grid->add_child(point_speed);
	{ // the ground beside the path at the selected point
		static const char *labels[] = { "Angle L", "Angle R", "Shoulder L", "Shoulder R" };
		static const char *angle_tip = "Bank angle on this side at the selected point: how steep the ground beside the path may get here (0 = no limit); on a hillside the hill's own slope adds to it. Dim = the path's own bank_angle. It blends smoothly to the next points. Low: a gentle slope, which takes more room (up to 40 m beyond the shoulder). High: a rock wall; also lower the shoulder, which keeps a wall from being steep.";
		static const char *shoulder_tip = "Shoulder width on this side at the selected point: how far beside the path the ground blends back into your terrain. Dim = the path's own shoulder_width. It blends smoothly to the next points.";
		for (int k = 0; k < 4; k++) {
			const bool angle = k <= TerrainPath::BANK_ANGLE_RIGHT;
			const String tip = String(angle ? angle_tip : shoulder_tip) + "\nL and R: left and right in the path's direction, as marked at the point in the viewport.";
			point_bank_label[k] = outline_field_label(labels[k], tip);
			banks_grid->add_child(point_bank_label[k]);
			point_bank[k] = memnew(SpinBox);
			point_bank[k]->set_min(0.0);
			point_bank[k]->set_max(angle ? 89.0 : 100.0);
			point_bank[k]->set_step(angle ? 0.5 : 0.1);
			point_bank[k]->set_allow_greater(!angle);
			point_bank[k]->set_suffix(angle ? String::utf8("°") : String("m"));
			point_bank[k]->set_custom_minimum_size(Vector2(110, 0));
			point_bank[k]->set_tooltip_text(tip);
			point_bank[k]->connect("value_changed", callable_mp(this, &ScatterEditorPlugin::on_point_bank_changed).bind(k));
			banks_grid->add_child(point_bank[k]);
		}
		reset_banks_button = memnew(Button);
		reset_banks_button->set_text("Reset banks");
		reset_banks_button->set_tooltip_text("Give the selected point the path's own bank_angle and shoulder_width again, on both sides.");
		reset_banks_button->connect("pressed", callable_mp(this, &ScatterEditorPlugin::on_reset_banks_pressed));
		banks_flow->add_child(reset_banks_button);
	}
	// stepped bed: what the river does at the selected point
	step_mode = memnew(OptionButton);
	step_mode->add_item("Auto", 0);
	step_mode->add_item("Fall here", 1);
	step_mode->add_item("No fall", 2);
	step_mode->add_item("Waterfall", 3);
	step_mode->set_tooltip_text("What the river bed does at the selected point.\nAuto: as the bed is; with bed_steps, falls where the drop needs them (reaches no steeper than step_reach_slope, falls up to step_max_height).\nFall here: a waterfall at this point, exactly as tall as you set (Fall), with its own plunge pool (Pool deep, Pool long). Only the stretch just below it changes: the bed there is cut that much lower and runs gently until it meets the ground again, so a small fall stays small.\nNo fall: no fall near this point (half way to its neighbours); the bed follows the slope there, a rapid or chute.\nWaterfall: the terrain stays as you shaped it (the bed as Auto); the simulated water flies off the edge here as a falling sheet and ends where it meets the water below (Throw, Width, Break-up, Mist, Thickness, Core, Shell, Strands). Put the point at or just above the edge; it needs a simulated river.\nFalls show in the viewport as cyan marks with their height.");
	step_mode->connect("item_selected", callable_mp(this, &ScatterEditorPlugin::on_step_mode_selected));
	step_flow->add_child(step_mode);
	// a Fall point's carved fall (height, pool depth, pool length); a Waterfall point's sheet (Throw .. Mist, Thickness) and how
	// many sheets of each kind it is made of
	{
		static const char *labels[] = { "Fall", "Pool deep", "Pool long", "Throw", "Width", "Break-up", "Mist", "Rocks", "Thickness", "Core", "Shell", "Strands" };
		static const char *tips[] = {
			"Height of this point's waterfall (m): the bed drops exactly this much here. Its lip stays on the ground; the stretch just below is cut this much lower and runs at step_reach_slope until it meets the ground again (on steep ground a few metres, on gentle ground much further: put falls where the ground drops). Starts at step_max_height.",
			"Extra depth of the plunge pool below this fall (m), deepest just below it and rising back over Pool long. 0 = no pool. Starts at step_pool_depth x the fall's height. The water level stays the same: a pool is deeper water.",
			"How far the plunge pool reaches downstream (m). Starts at three quarters of the river's width here.",
			"How far out from the lip the falling water lands (m). Small: it drops close to the face. Starts at what the water's own speed over the lip throws it (shown here once the river is simulated). It ends where it meets the water below. Changes only the waterfall: no new carve or simulation.",
			"How wide the waterfall is (m). Starts at the water's own width over the lip. Changes only the waterfall.",
			"How soon the falling water tears into strands (x). 1 = as measured for real falls (Horeni's break-up length), 2 = twice as soon, 0 = a smooth sheet all the way down.",
			"How much spray and mist rises where the water lands (x). 0 = none. Uses water_spray_scene, or the addon's mist when it is empty.",
			"", // (removed: rocks)
			"How thick the falling water is (x; starts at 1). Its top leaves the lip at the water's speed; its underside leaves from the river bed, slower, so it falls closer to the rock: 1 = about a third slower, 2 = it hugs the rock, 0 = a thin sheet off the surface only. The Core sheets fill that thickness.",
			"How many sheets make the jet's body (0-8, starts at 1). They are spread evenly through its thickness, between its underside and its top (Thickness), each with its own streaks: more look fuller and whiter from the side. 0 = no body, only the shell and strands. Each sheet costs about as much to draw as the waterfall's first.",
			"How many streaky shells wrap the jet (0-8, starts at 1), each a little further out and wider than the one inside it: more look thicker and softer at the edges. The innermost one shows the refracted view through the clear water at the lip.",
			"How many sheets of loose strands and drops fly off its outside (0-8, starts at 1), each further out: more make a wider, wispier spray of water around it. 0 = none.",
		};
		// the Waterfall's, in pairs: Throw Width, Break-up Mist, Thickness Core, Shell Strands (its sheets)
		static const int ORDER[12] = { 0, 1, 2, 3, 4, 5, 6, 8, 9, 10, 11, 7 };
		for (int i = 0; i < 12; i++) {
			const int k = ORDER[i];
			step_value_label[k] = outline_field_label(labels[k], tips[k]);
			step_grid->add_child(step_value_label[k]);
			step_value[k] = memnew(SpinBox);
			step_value[k]->set_min(0.0);
			const bool sheets = k >= TerrainPath::STEP_VALUE_CORE_SHEETS; // a count
			step_value[k]->set_max(sheets ? 8.0 : k == 2 ? 100.0 : (k >= 5 ? 3.0 : 30.0));
			step_value[k]->set_step(sheets ? 1.0 : k == 2 ? 0.5 : 0.05);
			step_value[k]->set_allow_greater(!sheets);
			if (!sheets) {
				if (k >= 5) step_value[k]->set_prefix("x");
				else step_value[k]->set_suffix("m");
			}
			step_value[k]->set_custom_minimum_size(Vector2(110, 0));
			step_value[k]->set_tooltip_text(tips[k]);
			step_value[k]->connect("value_changed", callable_mp(this, &ScatterEditorPlugin::on_step_value_changed).bind(k));
			step_grid->add_child(step_value[k]);
		}
	}
	// river sound at the selected point, and markers placed by hand
	sound_mode = memnew(OptionButton);
	sound_mode->add_item("Auto", 0);
	sound_mode->add_item("Calm", 1);
	sound_mode->add_item("Rapids", 2);
	sound_mode->add_item("Fall", 3);
	sound_mode->add_item("Silent", 4);
	sound_mode->set_tooltip_text("The river's sound around the selected point (half way to its neighbours).\nAuto: calm, rapids or a fall, from the water's depth and slope.\nCalm / Rapids: that sound there, whatever the water does.\nFall: a waterfall's sound at the lowest point of the stretch (as tall as it drops, at least this point's Fall height or 2 m), rapids along it.\nSilent: no river sound there (markers still play).\nNeeds sounds in the Sound group.");
	sound_mode->connect("item_selected", callable_mp(this, &ScatterEditorPlugin::on_sound_mode_selected));
	sound_flow->add_child(sound_mode);
	marker_button = memnew(Button);
	marker_button->set_text("Add sound marker");
	marker_button->set_tooltip_text("A RiverSoundMarker on the water at the selected point (or the middle), of the sound the water makes there; it is selected: drag it anywhere with the move gizmo. Each marker plays the river's sound of its kind (or its own stream) with its own volume, range and size. Its circles in the viewport: full loudness inside the bright one, silent beyond the faint one. Delete it like any node.");
	marker_button->connect("pressed", callable_mp(this, &ScatterEditorPlugin::on_marker_pressed));
	sound_flow->add_child(marker_button);
	// P6: bank check for rivers
	bank_label = memnew(Label);
	bank_label->set_tooltip_text("Freeboard: how far the water stays below the lower bank at the selected point (the numbers at the points in the viewport). Red = it spills over, yellow = within 15 cm.\nTo contain it: widen the river there (simulated water runs lower in a wider channel), deepen it (depth), lower that stretch (point height, Follow curve), or send less water (sim_discharge). Without a simulation the water sits water_level above the bed, so lower water_level or raise depth.");
	bank_label->set_mouse_filter(Control::MOUSE_FILTER_PASS);
	status_flow->add_child(bank_label);
	widen_button = memnew(Button);
	widen_button->set_tooltip_text("Add the suggested width to this point (its width offset), so the simulated water would sit about 15 cm under the banks. Simulate again afterwards to check.");
	widen_button->connect("pressed", callable_mp(this, &ScatterEditorPlugin::on_widen_pressed));
	status_flow->add_child(widen_button);
	fix_spills_button = memnew(Button);
	fix_spills_button->connect("pressed", callable_mp(this, &ScatterEditorPlugin::on_fix_spills_pressed));
	status_flow->add_child(fix_spills_button);
	reverse_button = memnew(Button);
	reverse_button->set_text("Reverse");
	reverse_button->set_tooltip_text("Flip the path's direction (the first point is the spring: water flows from it). Widths, depths, handles and step settings go with their points. Undoable.");
	reverse_button->connect("pressed", callable_mp(this, &ScatterEditorPlugin::on_reverse_pressed));
	shape_flow->add_child(reverse_button);
	branch_button = memnew(Button);
	branch_button->set_text("Add branch");
	branch_button->set_tooltip_text("Add a branch (a tributary) to this river: a new river under it in the Scene dock, ending on it at the selected point (or the middle). A river with its branches is one network: the channels merge where they meet, one simulation, and, simulated, one water mesh with this river's look. Any river you put under another in the Scene dock becomes a branch too.");
	branch_button->connect("pressed", callable_mp(this, &ScatterEditorPlugin::on_branch_pressed));
	river_flow->add_child(branch_button);
	// P4: river simulation
	simulate_button = memnew(Button);
	simulate_button->set_text("Simulate river");
	simulate_button->set_tooltip_text("Simulate how the water flows down this path's channel (a 2D flow simulation on the carved terrain) and build the water from it: pools, faster water on slopes, eddies, overflow. Runs in the background; press again to cancel. Sets mesh_type to Water surface.");
	simulate_button->connect("pressed", callable_mp(this, &ScatterEditorPlugin::on_simulate_pressed));
	river_flow->add_child(simulate_button);
	sim_label = memnew(Label);
	status_flow->add_child(sim_label);
	circle_radius = memnew(SpinBox);
	circle_radius->set_min(0.5);
	circle_radius->set_max(5000.0);
	circle_radius->set_step(0.5);
	circle_radius->set_allow_greater(true);
	circle_radius->set_suffix("m");
	circle_radius->set_value(p_volume->get_shape_radius());
	circle_radius->set_tooltip_text("Radius for Reset to circle.");
	shape_flow->add_child(circle_radius);
	circle_button = memnew(Button);
	circle_button->set_text("Reset to circle");
	circle_button->set_tooltip_text("Replace the outline with a smooth circle of this radius around the volume's origin, draped on the terrain (undoable).");
	circle_button->connect("pressed", callable_mp(this, &ScatterEditorPlugin::on_circle_pressed));
	shape_flow->add_child(circle_button);
	// the panel that holds them
	outline_panel = memnew(VBoxContainer);
	outline_panel->set_name("ScatterOutlinePanel");
	outline_collapse = memnew(Button);
	outline_collapse->set_text_alignment(HORIZONTAL_ALIGNMENT_LEFT);
	outline_collapse->connect("pressed", callable_mp(this, &ScatterEditorPlugin::on_outline_collapse_pressed));
	outline_panel->add_child(outline_collapse);
	outline_panel->add_child(outline_box);
	outline_panel->add_child(memnew(HSeparator));
	point_height_label->set_tooltip_text(point_height->get_tooltip_text()); // the labels explain their fields too
	point_width_label->set_tooltip_text(point_width->get_tooltip_text());
	point_depth_label->set_tooltip_text(point_depth->get_tooltip_text());
	sim_label->set_tooltip_text(simulate_button->get_tooltip_text());
	for (Label *l : { point_height_label, point_width_label, point_depth_label, sim_label }) {
		l->set_mouse_filter(Control::MOUSE_FILTER_PASS); // labels ignore the mouse unless told otherwise (no tooltip)
	}
	for (Label *l : { bank_label, sim_label }) { // long status lines wrap instead of widening the inspector
		l->set_autowrap_mode(TextServer::AUTOWRAP_WORD_SMART);
		l->set_custom_minimum_size(Vector2(150, 0));
		l->set_h_size_flags(Control::SIZE_EXPAND_FILL);
	}
	outline_panel_id = outline_panel->get_instance_id();
	outline_panel_volume_id = p_volume->get_instance_id();
	outline_panel->hide(); // shown by refresh_outline_toolbar if this is the volume being edited
	callable_mp(this, &ScatterEditorPlugin::refresh_outline_toolbar).call_deferred();
	return outline_panel;
}

int32_t ScatterEditorPlugin::_forward_3d_gui_input(Camera3D *p_viewport_camera, const Ref<InputEvent> &p_event) {
	// A2: Cancel on the viewport progress overlay
	Ref<InputEventMouseButton> mb = p_event;
	if (mb.is_valid() && mb->is_pressed() && mb->get_button_index() == MOUSE_BUTTON_LEFT && p_viewport_camera) {
		auto it = overlay_cancel_rects.find(p_viewport_camera->get_instance_id());
		TerrainScatter *t = get_target();
		if (t && t->is_busy() && it != overlay_cancel_rects.end() && it->second.has_point(mb->get_position())) {
			t->cancel_run();
			refresh_toolbar(true);
			update_overlays();
			return AFTER_GUI_INPUT_STOP;
		}
	}
	if (mb.is_valid() && mb->is_pressed() && mb->get_button_index() == MOUSE_BUTTON_LEFT && p_viewport_camera) { // a simulation's
		auto it = sim_cancel_rects.find(p_viewport_camera->get_instance_id());
		if (it != sim_cancel_rects.end()) {
			for (const auto &r : it->second) {
				TerrainPath *p = r.first.has_point(mb->get_position()) ? Object::cast_to<TerrainPath>(UtilityFunctions::instance_from_id((int64_t)r.second)) : nullptr;
				if (!p || !p->is_simulating()) continue;
				p->cancel_simulation();
				refresh_toolbar(true);
				update_overlays();
				return AFTER_GUI_INPUT_STOP;
			}
		}
	}
	if (!outline || edited_volume_id == 0) return AFTER_GUI_INPUT_PASS;
	if (sculpt && sculpt->is_painting_mode()) return sculpt->gui_input(p_viewport_camera, p_event); // E1
	const int32_t r = outline->gui_input(p_viewport_camera, p_event);
	if (r == AFTER_GUI_INPUT_STOP) refresh_outline_toolbar();
	return r;
}

// The overlay control of an editor viewport and its SubViewport share a parent (Node3DEditorViewport), which tells
// which camera to project with when the 3D view is split.
Camera3D *ScatterEditorPlugin::camera_for_overlay(Control *p_overlay) const {
	EditorInterface *ei = EditorInterface::get_singleton();
	if (!ei || !p_overlay) return nullptr;
	Camera3D *first = nullptr;
	for (int i = 0; i < 4; i++) {
		SubViewport *sv = ei->get_editor_viewport_3d(i);
		if (!sv) continue;
		Camera3D *cam = sv->get_camera_3d();
		if (!first) first = cam;
		Node *container = sv->get_parent();
		Node *owner_view = container ? container->get_parent() : nullptr;
		if (owner_view && owner_view->is_ancestor_of(p_overlay)) return cam;
	}
	return first;
}

static constexpr float PANEL_Y = 44.f, PANEL_GAP = 6.f;
static float panel_height(const Control *p_overlay) { return (float)p_overlay->get_theme_default_font_size() + 26.f; }

std::vector<TerrainPath *> ScatterEditorPlugin::running_simulations() const {
	std::vector<TerrainPath *> out;
	EditorInterface *ei = EditorInterface::get_singleton();
	Node *root = ei ? ei->get_edited_scene_root() : nullptr;
	if (!root || !root->get_tree()) return out;
	TypedArray<Node> nodes = root->get_tree()->get_nodes_in_group(sc_groups::volumes);
	for (int i = 0; i < nodes.size(); i++) {
		TerrainPath *p = Object::cast_to<TerrainPath>((Object *)nodes[i]);
		if (p && p->runs_simulation()) out.push_back(p);
	}
	return out;
}

bool ScatterEditorPlugin::any_path_working() const { return !running_simulations().empty(); }

// P6: like ProtonScatter's busy icon: a ring at the path's origin fills while it simulates (spins while it waits for the
// carve), with a few words under it. The details are in the path's inspector (Path tools).
void ScatterEditorPlugin::_forward_3d_force_draw_over_viewport(Control *p_overlay) {
	if (!p_overlay) return;
	Camera3D *cam = camera_for_overlay(p_overlay);
	{ // the same progress panel as scattering, below it when both run
		std::vector<std::pair<Rect2, uint64_t>> &rects = sim_cancel_rects[cam ? cam->get_instance_id() : 0];
		rects.clear();
		const bool active = toolbar && toolbar->is_visible(); // Cancel needs our viewport input: one of our nodes is selected
		TerrainScatter *t = get_target();
		float y = PANEL_Y;
		if (active && t && t->is_busy()) y += panel_height(p_overlay) + PANEL_GAP;
		for (TerrainPath *p : running_simulations()) {
			Rect2 cancel;
			draw_progress_panel(p_overlay, y, p->get_sim_progress_text(), p->get_work_progress(), active ? &cancel : nullptr);
			if (active) rects.push_back({ cancel, p->get_instance_id() });
			y += panel_height(p_overlay) + PANEL_GAP;
		}
	}
	if (!paths_working) return;
	EditorInterface *ei = EditorInterface::get_singleton();
	Node *root = ei ? ei->get_edited_scene_root() : nullptr;
	if (!cam || !root || !root->get_tree()) return;
	Ref<Font> font = p_overlay->get_theme_default_font();
	const int fsize = p_overlay->get_theme_default_font_size();
	const double t = (double)Time::get_singleton()->get_ticks_msec() / 1000.0;
	TypedArray<Node> nodes = root->get_tree()->get_nodes_in_group(sc_groups::volumes);
	for (int i = 0; i < nodes.size(); i++) {
		TerrainPath *p = Object::cast_to<TerrainPath>((Object *)nodes[i]);
		if (!p || !p->is_inside_tree() || !p->is_simulating() || p->is_live_previewing()) continue; // the water itself shows it
		const Vector3 w = p->get_global_position();
		if (cam->is_position_behind(w)) continue;
		const Vector2 s = cam->unproject_position(w);
		const float r = 16.f;
		const float prog = p->get_work_progress();
		const Color accent(0.3f, 0.8f, 0.95f);
		p_overlay->draw_circle(s, r + 6.f, Color(0.05f, 0.06f, 0.08f, 0.8f), true, -1.f, true);
		p_overlay->draw_arc(s, r, 0.f, 6.2831853f, 48, Color(1, 1, 1, 0.18f), 4.f, true);
		if (prog >= 0.f) {
			if (prog > 0.001f) p_overlay->draw_arc(s, r, -1.5707963f, -1.5707963f + 6.2831853f * prog, 48, accent, 4.f, true);
		} else { // waiting: a spinning quarter
			const float a0 = (float)std::fmod(t * 4.0, 6.2831853);
			p_overlay->draw_arc(s, r, a0, a0 + 1.6f, 16, accent, 4.f, true);
		}
		const String label = p->get_work_label();
		if (font.is_valid() && !label.is_empty()) {
			const Vector2 pos = s + Vector2(-150.f, r + 8.f + (float)fsize);
			p_overlay->draw_string_outline(font, pos, label, HORIZONTAL_ALIGNMENT_CENTER, 300.f, fsize, 4, Color(0, 0, 0, 0.85f));
			p_overlay->draw_string(font, pos, label, HORIZONTAL_ALIGNMENT_CENTER, 300.f, fsize, Color(1, 1, 1));
		}
	}
}

void ScatterEditorPlugin::_forward_3d_draw_over_viewport(Control *p_viewport_control) {
	Camera3D *cam = camera_for_overlay(p_viewport_control);
	const bool painting = sculpt && sculpt->is_painting_mode(); // E1
	if (outline && edited_volume_id != 0) outline->draw(p_viewport_control, cam, !painting);
	if (painting) sculpt->draw(p_viewport_control, cam);
	draw_progress_overlay(p_viewport_control, cam);
}

void ScatterEditorPlugin::draw_progress_panel(Control *p_overlay, float p_y, const String &p_text, float p_fraction, Rect2 *r_cancel) const {
	Ref<Font> font = p_overlay->get_theme_default_font();
	const int fsize = p_overlay->get_theme_default_font_size();
	const float w = Math::min(420.f, p_overlay->get_size().x - 24.f);
	const float line = (float)fsize + 8.f;
	const Rect2 panel(Vector2((p_overlay->get_size().x - w) * 0.5f, p_y), Vector2(w, panel_height(p_overlay)));
	Ref<StyleBoxFlat> bg;
	bg.instantiate();
	bg->set_bg_color(Color(0.08f, 0.08f, 0.1f, 0.82f));
	bg->set_border_color(Color(1.f, 0.55f, 0.1f));
	bg->set_border_width_all(1);
	bg->set_corner_radius_all(5);
	p_overlay->draw_style_box(bg, panel);

	const float cancel_w = r_cancel ? 70.f : 0.f;
	const float inner = panel.size.x - 20.f - (r_cancel ? cancel_w + 6.f : 0.f);
	if (r_cancel) {
		*r_cancel = Rect2(Vector2(panel.position.x + panel.size.x - cancel_w - 6.f, panel.position.y + 5.f), Vector2(cancel_w, line));
		p_overlay->draw_rect(*r_cancel, Color(0.3f, 0.3f, 0.34f));
		p_overlay->draw_rect(*r_cancel, Color(1, 1, 1, 0.35f), false, 1.f);
		if (font.is_valid()) p_overlay->draw_string(font, Vector2(r_cancel->position.x, r_cancel->position.y + line - 6.f), "Cancel", HORIZONTAL_ALIGNMENT_CENTER, cancel_w, fsize, Color(1, 1, 1));
	}
	if (font.is_valid()) p_overlay->draw_string(font, Vector2(panel.position.x + 10.f, panel.position.y + line - 1.f), p_text, HORIZONTAL_ALIGNMENT_LEFT, inner, fsize, Color(1, 1, 1));
	const Rect2 bar(Vector2(panel.position.x + 10.f, panel.position.y + panel.size.y - 9.f), Vector2(inner, 4.f));
	p_overlay->draw_rect(bar, Color(1, 1, 1, 0.15f));
	p_overlay->draw_rect(Rect2(bar.position, Vector2(bar.size.x * Math::clamp(p_fraction, 0.f, 1.f), bar.size.y)), Color(1.f, 0.55f, 0.1f));
}

// A2: a small panel at the top of each 3D view while a scatter runs: status, progress bar and a Cancel button.
void ScatterEditorPlugin::draw_progress_overlay(Control *p_overlay, Camera3D *p_camera) {
	const uint64_t cam_id = p_camera ? p_camera->get_instance_id() : 0;
	TerrainScatter *t = get_target();
	if (!t || !t->is_busy() || !p_overlay) {
		overlay_cancel_rects.erase(cam_id);
		return;
	}
	const int64_t total = t->get_progress_total_cells();
	Rect2 cancel;
	draw_progress_panel(p_overlay, PANEL_Y, status_for(t), total > 0 ? (float)t->get_progress_done_cells() / (float)total : 0.f, &cancel);
	overlay_cancel_rects[cam_id] = cancel;
}

void ScatterEditorPlugin::refresh_warnings_label() {
	if (!warnings_label) return;
	TerrainScatter *t = get_target();
	const PackedStringArray w = t ? scatter_collect_warnings(t) : PackedStringArray();
	if (w.is_empty()) { // keep its slot so nothing to the right moves
		warnings_label->set_text(String());
		warnings_label->set_tooltip_text(String());
		return;
	}
	warnings_label->set_text(String("| ") + String::num_int64(w.size()) + (w.size() == 1 ? " warning" : " warnings"));
	warnings_label->set_tooltip_text(String("\n").join(w) + "\n\nThe nodes' warning icons in the Scene dock show them too.");
}

void ScatterEditorPlugin::on_outline_toggled(bool p_pressed) {
	if (outline) outline->set_enabled(p_pressed);
	refresh_outline_toolbar();
}

void ScatterEditorPlugin::on_smooth_pressed() {
	if (outline) outline->toggle_smooth_selected();
	refresh_outline_toolbar();
}

void ScatterEditorPlugin::on_delete_point_pressed() {
	if (outline) outline->delete_selected();
	refresh_outline_toolbar();
}

void ScatterEditorPlugin::on_circle_pressed() {
	if (outline && circle_radius) outline->reset_to_circle((float)circle_radius->get_value());
	refresh_outline_toolbar();
}

void ScatterEditorPlugin::on_point_height_changed(double p_value) {
	if (outline) outline->set_selected_height((float)p_value);
	update_overlays();
}

void ScatterEditorPlugin::on_handle_mode_selected(int p_index) {
	if (outline) outline->set_selected_handle_mode(handle_mode->get_item_id(p_index));
	update_overlays();
}

void ScatterEditorPlugin::on_point_depth_changed(double p_value) {
	if (outline) outline->set_selected_depth_offset((float)p_value);
	update_overlays();
}

void ScatterEditorPlugin::on_point_bank_changed(double p_value, int p_which) {
	if (outline) outline->set_selected_bank_value(p_which, (float)p_value);
	update_overlays();
	refresh_outline_toolbar();
}

void ScatterEditorPlugin::on_reset_banks_pressed() {
	if (outline) outline->reset_selected_banks();
	update_overlays();
	refresh_outline_toolbar();
}

void ScatterEditorPlugin::on_point_speed_changed(double p_value) {
	if (outline) outline->set_selected_flow_speed((float)p_value);
}

void ScatterEditorPlugin::on_sound_mode_selected(int p_index) {
	if (outline) outline->set_selected_sound_mode(sound_mode->get_item_id(p_index));
	refresh_outline_toolbar();
}

void ScatterEditorPlugin::on_marker_pressed() {
	if (outline) outline->add_sound_marker_here();
}

void ScatterEditorPlugin::on_step_mode_selected(int p_index) {
	if (outline) outline->set_selected_step(step_mode->get_item_id(p_index));
	update_overlays();
	refresh_outline_toolbar();
}

void ScatterEditorPlugin::on_step_value_changed(double p_value, int p_which) {
	if (outline) outline->set_selected_step_value(p_which, (float)p_value);
	update_overlays();
	refresh_outline_toolbar();
}

void ScatterEditorPlugin::on_widen_pressed() {
	if (outline) outline->widen_selected();
	update_overlays();
	refresh_outline_toolbar();
}

void ScatterEditorPlugin::on_fix_spills_pressed() {
	if (outline) fix_message = outline->fix_all_spills();
	update_overlays();
	refresh_outline_toolbar();
}

void ScatterEditorPlugin::on_branch_pressed() {
	if (outline) outline->add_branch_here();
	update_overlays();
	refresh_outline_toolbar();
}

void ScatterEditorPlugin::on_reverse_pressed() {
	TerrainPath *p = outline ? Object::cast_to<TerrainPath>(outline->get_volume()) : nullptr;
	if (p) p->reverse_path();
	update_overlays();
	refresh_outline_toolbar();
}


void ScatterEditorPlugin::on_simulate_pressed() {
	TerrainPath *p = outline ? Object::cast_to<TerrainPath>(outline->get_volume()) : nullptr;
	if (!p) return;
	if (p->is_simulating()) p->cancel_simulation();
	else p->start_simulation();
	refresh_outline_toolbar();
}

void ScatterEditorPlugin::on_smooth_all_pressed() {
	if (outline) outline->smooth_all();
	update_overlays();
	refresh_outline_toolbar();
}

void ScatterEditorPlugin::on_point_width_changed(double p_value) {
	if (outline) outline->set_selected_width_offset((float)p_value);
	update_overlays();
}

void ScatterEditorPlugin::on_ground_pressed() {
	if (outline) outline->selected_to_ground();
	refresh_outline_toolbar();
}

HFlowContainer *ScatterEditorPlugin::add_outline_section(const char *p_title, bool p_separator) {
	OutlineSection sec;
	if (p_separator) {
		HSeparator *sep = memnew(HSeparator);
		sep->set_modulate(Color(1, 1, 1, 0.5f));
		outline_box->add_child(sep);
		sec.separator = sep;
	}
	HBoxContainer *row = memnew(HBoxContainer);
	row->add_theme_constant_override("separation", 6);
	sec.heading = memnew(Label);
	sec.heading->set_text(p_title);
	sec.heading->set_custom_minimum_size(Vector2(44, 0)); // the same for all, so the rows line up
	sec.heading->set_vertical_alignment(VERTICAL_ALIGNMENT_CENTER);
	sec.heading->set_v_size_flags(Control::SIZE_SHRINK_BEGIN); // beside the first line of a wrapped row
	sec.heading->set_modulate(Color(1, 1, 1, 0.55f)); // dim on light and dark editor themes
	row->add_child(sec.heading);
	sec.body = memnew(VBoxContainer);
	sec.body->set_h_size_flags(Control::SIZE_EXPAND_FILL);
	sec.body->add_theme_constant_override("separation", 4);
	row->add_child(sec.body);
	sec.flow = memnew(HFlowContainer);
	sec.flow->set_h_size_flags(Control::SIZE_EXPAND_FILL);
	sec.body->add_child(sec.flow);
	outline_box->add_child(row);
	sec.row = row;
	outline_sections.push_back(sec);
	return sec.flow;
}

GridContainer *ScatterEditorPlugin::add_outline_grid(HFlowContainer *p_section) {
	for (OutlineSection &sec : outline_sections)
		if (sec.flow == p_section) {
			GridContainer *g = memnew(GridContainer);
			g->set_columns(4); // two label + field pairs a row (hidden pairs close up: they are hidden together)
			g->add_theme_constant_override("h_separation", 6);
			g->add_theme_constant_override("v_separation", 4);
			sec.body->add_child(g);
			sec.lines.push_back(g);
			return g;
		}
	return nullptr;
}

HBoxContainer *ScatterEditorPlugin::add_outline_line(HFlowContainer *p_section) {
	for (OutlineSection &sec : outline_sections)
		if (sec.flow == p_section) {
			HBoxContainer *h = memnew(HBoxContainer);
			h->add_theme_constant_override("separation", 6);
			sec.body->add_child(h);
			sec.lines.push_back(h);
			return h;
		}
	return nullptr;
}

Label *ScatterEditorPlugin::outline_field_label(const String &p_text, const String &p_tooltip) {
	Label *l = memnew(Label);
	l->set_text(p_text);
	l->set_custom_minimum_size(Vector2(64, 0)); // all as wide, so the fields line up in columns
	l->set_vertical_alignment(VERTICAL_ALIGNMENT_CENTER);
	if (!p_tooltip.is_empty()) l->set_tooltip_text(p_tooltip);
	l->set_mouse_filter(Control::MOUSE_FILTER_PASS);
	return l;
}

void ScatterEditorPlugin::refresh_outline_sections() {
	const float line_h = outline_toggle ? outline_toggle->get_combined_minimum_size().y : 0.f;
	// a container is shown while any of its controls other than labels is (labels are hidden with their fields)
	auto shows = [](Control *p_c) {
		for (int j = 0; j < p_c->get_child_count(); j++) {
			Control *cc = Object::cast_to<Control>(p_c->get_child(j));
			if (cc && cc->is_visible() && !Object::cast_to<Label>(cc)) return true;
		}
		return false;
	};
	bool first = true;
	for (const OutlineSection &sec : outline_sections) {
		bool any = shows(sec.flow);
		sec.flow->set_visible(any);
		for (Container *l : sec.lines) {
			const bool on = shows(l);
			l->set_visible(on);
			any = any || on;
		}
		sec.row->set_visible(any);
		if (sec.separator) sec.separator->set_visible(any && !first);
		if (sec.heading->get_custom_minimum_size().y != line_h) sec.heading->set_custom_minimum_size(Vector2(44, line_h));
		first = first && !any;
	}
}

bool &ScatterEditorPlugin::tools_collapsed() {
	return outline && outline->is_path() ? path_tools_collapsed : outline_collapsed;
}

void ScatterEditorPlugin::on_outline_collapse_pressed() {
	tools_collapsed() = !tools_collapsed();
	refresh_outline_toolbar();
}

void ScatterEditorPlugin::refresh_outline_toolbar() {
	if (!outline_panel_id || !UtilityFunctions::instance_from_id((int64_t)outline_panel_id)) return; // freed by the inspector
	const bool has_volume = edited_volume_id != 0 && edited_volume_id == outline_panel_volume_id && outline && outline->get_volume();
	outline_panel->set_visible(has_volume);
	if (!has_volume) return;
	const bool collapsed = tools_collapsed();
	outline_box->set_visible(!collapsed);
	outline_collapse->set_text(String::utf8(collapsed ? "▸  " : "▾  ") + (outline->is_path() ? "Path tools" : "Outline tools"));
	// the mouse help is the header's tip (hover "Path tools" to read it)
	outline_collapse->set_tooltip_text(String("Click to hide or show these tools (the outline stays editable in the viewport).\nIn the viewport: ") + (outline->is_path() ?
			String("drag a point, the centre or a handle (Shift: up/down, Ctrl: onto the ground). Arrow knob or Alt+wheel: height. Edge knob or Ctrl+wheel: width. Shift+click: add a point. Alt+drag a point: extend the path from an end, or branch from any other point. Delete / Backspace: delete the selected point. Double-click: smooth/sharp.") :
			String("drag a point, the centre, the radius knob or a handle. Shift+click: add a point. Delete / Backspace: delete the selected point. Double-click: smooth/sharp. Ctrl+wheel: resize.")));
	const bool on = outline->is_enabled();
	const bool has_point = on && outline->get_selected_point() >= 0;
	smooth_button->set_disabled(!has_point);
	smooth_button->set_text(has_point && outline->selected_is_smooth() ? "Make sharp" : "Make smooth");
	delete_point_button->set_disabled(!has_point);
	const bool path = outline->is_path();
	smooth_button->set_visible(!path); // paths: the handle type below does this and more
	{ // P4
		TerrainPath *sp = path ? Object::cast_to<TerrainPath>(outline->get_volume()) : nullptr;
		simulate_button->set_visible(sp != nullptr);
		sim_label->set_visible(sp != nullptr);
		reverse_button->set_visible(sp != nullptr);
		branch_button->set_visible(sp && sp->get_path_mode() == 1);
		// P6: bank check
		const bool check = sp && sp->has_bank_report();
		bank_label->set_visible(check);
		widen_button->set_visible(false);
		fix_spills_button->set_visible(false);
		if (check) {
			int spilling = 0;
			for (int i = 0; i < sp->get_curve()->get_point_count(); i++) {
				float f;
				int sd;
				if (sp->get_point_freeboard(i, f, sd) && f < 0.f) spilling++;
			}
			float f = 0.f, widen = 0.f;
			int side = 0;
			String t;
			Color col(0.6f, 0.95f, 0.6f);
			static const char *sides[] = { "left", "right" };
			if (outline->get_selected_bank(f, side, widen)) {
				if (f < 0.f) {
					t = String("Spills ") + String::num(-f, 2) + " m over the " + sides[side] + " bank here";
					col = Color(1.f, 0.4f, 0.35f);
				} else if (f < 0.15f) {
					t = String("Only ") + String::num(f, 2) + " m under the " + sides[side] + " bank";
					col = Color(1.f, 0.82f, 0.35f);
				} else {
					t = String("Banks hold: +") + String::num(f, 2) + " m";
				}
				if (widen > 0.f) {
					widen_button->set_text(String("Widen +") + String::num(widen, 1) + " m");
					widen_button->set_visible(true);
				}
			} else {
				t = spilling > 0 ? String::num_int64(spilling) + (spilling == 1 ? " point spills" : " points spill") + " (red numbers)" : String("Banks hold everywhere");
				col = spilling > 0 ? Color(1.f, 0.4f, 0.35f) : col;
			}
			if (!fix_message.is_empty()) t += String::utf8("  ·  ") + fix_message;
			if (bank_label->get_text() != t) bank_label->set_text(t);
			bank_label->add_theme_color_override("font_color", col);
			if (spilling > 0) {
				fix_spills_button->set_text(sp->uses_simulated_levels() ? "Fix all spills (widen)" : "Lower water level to fit");
				fix_spills_button->set_tooltip_text(sp->uses_simulated_levels() ?
								"Widen every point that spills by its suggested amount (one undo step). Simulate again afterwards to check." :
								"Without a simulation the water sits water_level above the bed: lower water_level so it stays 10 cm under the lowest bank (undoable). Or raise depth instead.");
				fix_spills_button->set_visible(true);
			} else {
				fix_message = String();
			}
		}
		if (sp) {
			simulate_button->set_text(sp->is_simulating() ? "Cancel simulation" : (sp->has_simulation() ? "Simulate again" : "Simulate river"));
			const String st = sp->is_simulating() ? String() : sp->get_sim_status(); // running: the panel in the 3D view and the toolbar show it
			sim_label->set_visible(!st.is_empty());
			if (sim_label->get_text() != st) sim_label->set_text(st);
			sim_label->add_theme_color_override("font_color", sp->is_simulation_stale() ? Color(1.f, 0.7f, 0.35f) : Color(0.8f, 0.8f, 0.8f));
		}
	}
	handle_mode->set_visible(path);
	smooth_all_button->set_visible(path);
	const int hm = path && has_point ? outline->get_selected_handle_mode() : -1;
	handle_mode->set_disabled(hm < 0);
	if (hm >= 0 && handle_mode->get_selected_id() != hm) handle_mode->select(handle_mode->get_item_index(hm));
	point_height_label->set_visible(path);
	point_height->set_visible(path);
	ground_button->set_visible(path);
	float h = 0.f, g = 0.f;
	const bool has_height = path && has_point && outline->get_selected_height(h, g);
	point_height->set_editable(has_height);
	ground_button->set_disabled(!has_height);
	{ // P8
		float dof = 0.f;
		const bool has_depth = path && has_point && outline->get_selected_depth_offset(dof);
		point_depth_label->set_visible(path);
		point_depth->set_visible(path);
		point_depth->set_editable(has_depth);
		if (has_depth && !point_depth->get_line_edit()->has_focus()) point_depth->set_value_no_signal(std::round(dof * 100.0) / 100.0);
		const TerrainPath *spp = path ? Object::cast_to<TerrainPath>(outline->get_volume()) : nullptr;
		float fs = 1.f;
		const bool has_speed = spp && spp->get_mesh_type() == 2 && has_point && outline->get_selected_flow_speed(fs);
		point_speed_label->set_visible(spp && spp->get_mesh_type() == 2);
		point_speed->set_visible(spp && spp->get_mesh_type() == 2);
		point_speed->set_editable(has_speed && !spp->has_simulation());
		if (has_speed && !point_speed->get_line_edit()->has_focus()) point_speed->set_value_no_signal(std::round(fs * 100.0) / 100.0);
		const bool banks = spp && spp->get_carve();
		bool any_own = false;
		for (int k = 0; k < 4; k++) {
			float bv = 0.f;
			bool own = false;
			const bool has = banks && has_point && outline->get_selected_bank_value(k, bv, own);
			point_bank_label[k]->set_visible(banks);
			point_bank[k]->set_visible(banks);
			point_bank[k]->set_editable(has);
			point_bank[k]->set_modulate(Color(1, 1, 1, own ? 1.f : 0.55f)); // dim: the path's own value
			if (has && !point_bank[k]->get_line_edit()->has_focus()) point_bank[k]->set_value_no_signal(std::round(bv * 100.0) / 100.0);
			any_own = any_own || own;
		}
		reset_banks_button->set_visible(banks);
		reset_banks_button->set_disabled(!any_own);
		const bool water = spp && spp->get_mesh_type() == 2;
		sound_mode->set_visible(water);
		marker_button->set_visible(water);
		const int snd = water && has_point ? outline->get_selected_sound_mode() : -1;
		sound_mode->set_disabled(snd < 0);
		if (snd >= 0 && sound_mode->get_selected_id() != snd) sound_mode->select(sound_mode->get_item_index(snd));
		const bool steps = spp && spp->get_path_mode() == 1;
		step_mode->set_visible(steps);
		const int sm = steps && has_point ? outline->get_selected_step() : -1;
		step_mode->set_disabled(sm < 0);
		if (sm >= 0 && step_mode->get_selected_id() != sm) step_mode->select(step_mode->get_item_index(sm));
		for (int k = 0; k < 12; k++) { // a Fall point: its height and pool; a Waterfall point: its sheet
			const bool shown = k == TerrainPath::STEP_VALUE_ROCKS ? false : k < 3 ? sm == TerrainPath::STEP_MODE_FALL : sm == TerrainPath::STEP_MODE_WATERFALL;
			step_value_label[k]->set_visible(shown); // the section follows them (refresh_outline_sections)
			step_value[k]->set_visible(shown);
			if (!shown || step_value[k]->get_line_edit()->has_focus()) continue;
			step_value[k]->set_value_no_signal(std::round(outline->get_selected_step_value(k) * 100.0) / 100.0);
		}
	}
	point_width_label->set_visible(path);
	point_width->set_visible(path);
	float wo = 0.f, wf = 0.f;
	const bool has_width = path && has_point && outline->get_selected_width(wo, wf);
	point_width->set_editable(has_width);
	if (has_width && !point_width->get_line_edit()->has_focus()) point_width->set_value_no_signal(std::round(wo * 100.0) / 100.0);
	if (has_height && !point_height->get_line_edit()->has_focus()) point_height->set_value_no_signal(std::round(h * 100.0) / 100.0);
	circle_button->set_disabled(!on);
	circle_radius->set_editable(on);
	refresh_outline_sections();
}

std::vector<Node *> ScatterEditorPlugin::old_nodes() const {
	std::vector<Node *> out;
	EditorInterface *ei = EditorInterface::get_singleton();
	Node *root = ei ? ei->get_edited_scene_root() : nullptr;
	if (!root || !root->get_tree()) return out;
	TypedArray<Node> nodes = root->get_tree()->get_nodes_in_group(legacy_nodes::group);
	for (int i = 0; i < nodes.size(); i++) {
		Node *v = Object::cast_to<Node>((Object *)nodes[i]);
		// only this scene's own nodes: one inside an instanced scene is converted in that scene. The root cannot be swapped.
		if (v && v != root && v->get_owner() == root) out.push_back(v);
	}
	return out;
}

void ScatterEditorPlugin::on_convert_pressed() {
	const int n = legacy_nodes::convert(old_nodes());
	UtilityFunctions::print("TerrainScatter: converted ", n, " node(s) to their new names. Ctrl+Z undoes it.");
	if (convert_button) convert_button->hide();
}

void ScatterEditorPlugin::on_pause_toggled(bool p_pressed) {
	if (TerrainScatter *t = get_target()) t->set_pause_updates(p_pressed);
	refresh_toolbar(true);
}

void ScatterEditorPlugin::on_scatter_pressed() {
	if (TerrainScatter *t = get_target()) t->scatter_all();
	refresh_toolbar(true);
}

void ScatterEditorPlugin::ask_overwrite(TerrainScatter *p_target, int64_t p_cells, int64_t p_instances) {
	if (!p_target || !overwrite_dialog || !overwrite_dialog->is_inside_tree()) {
		UtilityFunctions::push_warning("TerrainScatter: Scatter all found hand-painted instances in its mesh ids but the confirmation dialog is not available. Nothing was scattered. Use scatter_all_overwriting() to overwrite on purpose.");
		return;
	}
	overwrite_target_id = p_target->get_instance_id();
	overwrite_dialog->set_text(String("Scatter all would overwrite ") + with_commas(p_cells) + " cell(s) holding " + with_commas(p_instances) +
			" instance(s) that this scatter did not write.\n\n"
			"These are probably hand-painted, or the scatter record is missing (this also happens once after updating from an older build).\n"
			"The mesh ids used by the scatter layers are owned by the scatter.\n\n"
			"You can undo the overwrite with Ctrl+Z.");
	overwrite_dialog->popup_centered();
}

void ScatterEditorPlugin::on_overwrite_confirmed() {
	Object *o = overwrite_target_id ? UtilityFunctions::instance_from_id((int64_t)overwrite_target_id) : nullptr;
	overwrite_target_id = 0;
	if (TerrainScatter *t = Object::cast_to<TerrainScatter>(o)) t->scatter_all_overwriting();
	refresh_toolbar(true);
}

void ScatterEditorPlugin::on_cancel_pressed() {
	TerrainScatter *t = get_target();
	if (t && t->is_busy()) {
		t->cancel_run();
	} else {
		const std::vector<TerrainPath *> sims = running_simulations();
		if (!sims.empty()) sims[0]->cancel_simulation(); // the one the toolbar shows
	}
	refresh_toolbar(true);
}

String ScatterEditorPlugin::compute_status() const {
	TerrainScatter *t = get_target();
	if (!t || !t->is_busy()) { // a scatter run comes first (its progress), then a river simulation
		const std::vector<TerrainPath *> sims = running_simulations();
		if (!sims.empty()) return sims[0]->get_sim_progress_text() + (sims.size() > 1 ? String(" +") + String::num_int64((int64_t)sims.size() - 1) : String());
	}
	if (!t) return "No TerrainScatter found";
	return status_for(t);
}

String ScatterEditorPlugin::status_for(TerrainScatter *t) const {
	if (!t) return String();
	const PackedStringArray isolated = t->get_isolated_layer_names();
	String prefix = isolated.is_empty() ? String() : String("Isolated: ") + String(", ").join(isolated) + "  |  ";
	const std::vector<TerrainScatter *> stack = t->get_stack(); // D7: where this node sits in the stack
	if (stack.size() > 1) prefix = String::num_int64(t->get_stack_index() + 1) + "/" + String::num_int64((int64_t)stack.size()) + " '" + String(t->get_name()) + "'  |  " + prefix;
	return prefix + compute_status_body(t);
}

String ScatterEditorPlugin::compute_status_body(TerrainScatter *t) const {
	if (t->get_pause_updates()) return "Paused";
	if (t->is_busy()) {
		const int64_t total = t->get_progress_total_cells();
		String s = "Scattering";
		if (total > 0) s += String(" ") + with_commas(t->get_progress_done_cells()) + " / " + with_commas(total) + " cells";
		else s += "...";
		if (t->is_preview_active()) s += " (preview)";
		return s;
	}
	if (t->is_preview_active()) return "Preview shown, full density pending";
	if (t->get_last_skipped_foreign_cells() > 0) {
		return String("Done, ") + with_commas(t->get_last_skipped_foreign_cells()) + " cell(s) skipped: hand-painted instances (Scatter all to overwrite)";
	}
	if (t->get_last_instance_count() > 0) {
		String s = String("Done: ") + String::num_int64(t->get_last_instance_count()) + " instances in " + String::num(t->get_last_duration_ms(), 0) + " ms";
		if (t->get_last_restarted_cells() > 0) s += String(" (") + with_commas(t->get_last_restarted_cells()) + " cells restarted after a change)";
		return s;
	}
	return "Idle";
}

void ScatterEditorPlugin::refresh_toolbar(bool p_force) {
	if (!toolbar || !status_label) return;
	TerrainScatter *t = get_target();
	pause_button->set_disabled(!t);
	scatter_button->set_disabled(!t);
	if (t) pause_button->set_pressed_no_signal(t->get_pause_updates()); // keeps the button right when the property is changed in the inspector
	const bool busy = t && t->is_busy();
	if (progress_bar && cancel_button) {
		const std::vector<TerrainPath *> sims = busy ? std::vector<TerrainPath *>() : running_simulations();
		cancel_button->set_disabled(!busy && sims.empty());
		const int64_t total = busy ? t->get_progress_total_cells() : 0;
		progress_bar->set_value(!sims.empty() ? (double)sims[0]->get_work_progress() : (total > 0 ? (double)t->get_progress_done_cells() / (double)total : 0.0));
		progress_bar->set_modulate(busy || !sims.empty() ? Color(1, 1, 1) : Color(1, 1, 1, 0.35f));
	}
	String s = compute_status();
	if (p_force || s != last_status) {
		last_status = s;
		status_label->set_text(s);
		status_label->set_tooltip_text(s);
	}
}

void ScatterEditorPlugin::_process(double p_delta) {
	{ // P6: the progress ring of paths that simulate or shape, whatever is selected (removed once when they stop)
		const bool working = any_path_working();
		if (working || working != paths_working) update_overlays();
		paths_working = working;
	}
	if (!toolbar || !toolbar->is_visible()) return;
	if (outline && edited_volume_id != 0) {
		outline->tick(p_delta);
		if (sculpt) sculpt->tick(p_delta);
		// keep the overlay glued to the terrain while the camera moves
		if (EditorInterface *ei = EditorInterface::get_singleton()) {
			bool moved = false;
			if (const TerrainPath *p = Object::cast_to<TerrainPath>(outline->get_volume())) {
				const bool edges = p->shows_edges();
				moved = edges != last_edges;
				last_edges = edges;
			}
			for (int i = 0; i < 4; i++) {
				SubViewport *sv = ei->get_editor_viewport_3d(i);
				Camera3D *cam = sv ? sv->get_camera_3d() : nullptr;
				if (!cam) continue;
				const Transform3D xf = cam->get_global_transform();
				if (xf != last_cam_xf[i]) {
					last_cam_xf[i] = xf;
					moved = true;
				}
			}
			if (moved) update_overlays();
		}
	}
	status_timer -= (float)p_delta;
	if (status_timer > 0.f) return;
	status_timer = 0.1f; // fast enough for a smooth progress bar, slow enough to cost nothing
	refresh_toolbar(false);
	warnings_timer -= 0.1f;
	if (warnings_timer <= 0.f) {
		warnings_timer = 0.5f;
		// the Scene dock's warning icons: layer edits don't reach the nodes, so look again (redraws only on a change)
		if (TerrainScatter *wt = get_target()) wt->refresh_all_warnings();
		refresh_warnings_label();
		if (convert_button) convert_button->set_visible(!old_nodes().empty());
	}
	TerrainScatter *t = get_target();
	const bool busy = t && t->is_busy();
	if (edited_volume_id != 0) {
		refresh_outline_toolbar();
		// inspector edits (falloff, mode, width), undo / redo and new ground under the outline; the editor draws the whole
		// view again for this, so only when something changed
		uint64_t now = 0;
		if (const TerrainArea *v = outline ? outline->get_volume() : nullptr) {
			sc::Hasher h;
			h.word(settings_fingerprint(v, 0, [](const String &n) { return n == "strokes" || n == "profile" || n == "path_meshes" || n == "path_mesh_data" || n.ends_with("material"); }));
			h.word((uint64_t)Variant(v->is_inside_tree() ? v->get_global_transform() : v->get_transform()).hash());
			h.word(TerrainScatter::ground_revision);
			h.word(v->get_instance_id());
			if (const TerrainPath *p = Object::cast_to<TerrainPath>(v)) {
				h.word(p->get_bank_version());
				h.word(p->get_stretch_points().is_empty());
				if (p->are_zone_marks_due()) h.word(Time::get_singleton()->get_ticks_usec()); // (drawn from before a change)
			}
			now = h.h;
		}
		if (busy || busy != overlay_busy || now != overlay_drawn) update_overlays();
		overlay_drawn = now;
	} else if (busy || busy != overlay_busy) {
		update_overlays(); // A2: progress overlay (and remove it once when the run ends)
	}
	overlay_busy = busy;
}
