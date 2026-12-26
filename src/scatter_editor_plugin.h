#pragma once

#include <godot_cpp/classes/button.hpp>
#include <godot_cpp/classes/camera3d.hpp>
#include <godot_cpp/classes/input_event.hpp>
#include <godot_cpp/classes/confirmation_dialog.hpp>
#include <godot_cpp/classes/editor_inspector_plugin.hpp>
#include <godot_cpp/classes/editor_plugin.hpp>
#include <godot_cpp/classes/editor_undo_redo_manager.hpp>
#include <godot_cpp/classes/h_box_container.hpp>
#include <godot_cpp/classes/grid_container.hpp>
#include <godot_cpp/classes/h_flow_container.hpp>
#include <godot_cpp/classes/v_box_container.hpp>
#include <godot_cpp/classes/label.hpp>
#include <godot_cpp/classes/option_button.hpp>
#include <godot_cpp/classes/progress_bar.hpp>
#include <godot_cpp/classes/spin_box.hpp>
#include <godot_cpp/classes/editor_node3d_gizmo_plugin.hpp>
#include <godot_cpp/variant/rect2.hpp>
#include <godot_cpp/variant/transform3d.hpp>
#include <map>
#include <vector>
#include <godot_cpp/variant/string.hpp>

using namespace godot;

class TerrainPath;
class TerrainScatter;
class ScatterOutlineEditor;
class ScatterSculptEditor;
class ScatterInspectorPlugin;
class TerrainArea;

// Phase 0: editor-side infrastructure. Registered at the EDITOR initialization level (see register_types.cpp), so it is
// available as soon as the extension loads in the editor; there is nothing to enable in Project Settings > Plugins.
// It tracks which TerrainScatter the user is working on (selected node, or the TerrainScatter that uses the selected
// TerrainArea) and shows a small toolbar under the 3D viewport while one is selected. (It used to sit in the 3D editor's
// menu bar, but that bar grows with its contents and pushed the docks aside whenever the status text changed length.)
// Later items (A2 progress bar, B1 auto-setup, B2 curve editor, B5 inspector) hang off this class.
class ScatterEditorPlugin : public EditorPlugin {
	GDCLASS(ScatterEditorPlugin, EditorPlugin);

private:
	static inline ScatterEditorPlugin *singleton = nullptr;

	HFlowContainer *toolbar = nullptr; // wraps onto a second row instead of widening the editor
	Button *pause_button = nullptr;
	Button *outlines_button = nullptr; // Phase 4 A2: "Outlines" in the 3D view's menu: show every area / path outline
	void on_outlines_toggled(bool p_on);
	void start_editor_test(); // N1: T3D_SCATTER_EDITOR_TEST
	void check_install_version(); // files and library from different releases (update copied while Godot was open)
	void on_editor_selection_changed();
	void refresh_area_gizmos();
	Button *scatter_button = nullptr;
	ProgressBar *progress_bar = nullptr; // A2: only visible while a run is going
	Button *cancel_button = nullptr;
	Label *status_label = nullptr;
	ConfirmationDialog *overwrite_dialog = nullptr; // B6: "this would overwrite hand-painted instances"
	uint64_t overwrite_target_id = 0;

	// B2: outline editor for the selected TerrainArea, and its part of the toolbar (only shown for a volume)
	ScatterOutlineEditor *outline = nullptr;
	ScatterSculptEditor *sculpt = nullptr; // E1: paints into the selected Sculpt area
	Button *convert_button = nullptr; // E1: only while the scene has nodes of the old name
	float convert_timer = 0.f;
	void on_convert_pressed();
	std::vector<Node *> old_nodes() const; // this scene's nodes with an old name (legacy_nodes.h)
	Ref<EditorInspectorPlugin> inspector_plugin; // B5b: mesh/texture pickers and inline warnings
	Ref<EditorNode3DGizmoPlugin> gizmo_plugin; // A2: TerrainScatter icon, orange while busy
	Label *warnings_label = nullptr; // A2: "3 warnings" in the toolbar (hover for the list)
	float warnings_timer = 0.f;
	std::map<uint64_t, Rect2> overlay_cancel_rects; // A2: Cancel button of the viewport overlay, per editor camera
	std::map<uint64_t, std::vector<std::pair<Rect2, uint64_t>>> sim_cancel_rects; // the same for river simulations: rect, path
	bool overlay_busy = false;
	uint64_t overlay_drawn = 0; // what the selected area looked like when its outline was last drawn
	// One progress panel (status, bar, Cancel) at p_y, centred. r_cancel: its Cancel button; null = none drawn.
	void draw_progress_panel(Control *p_overlay, float p_y, const String &p_text, float p_fraction, Rect2 *r_cancel) const;
	void draw_progress_overlay(Control *p_overlay, Camera3D *p_camera);
	void refresh_warnings_label();
	// The outline / path controls sit at the top of the selected volume's inspector (collapsible). The inspector frees
	// them whenever it rebuilds, so they are made anew each time and the widget pointers below are only valid while
	// outline_panel_id still names a live object.
	uint64_t outline_panel_id = 0;
	uint64_t outline_panel_volume_id = 0; // the volume that panel was built for
	VBoxContainer *outline_panel = nullptr;
	Button *outline_collapse = nullptr;
	// whether the tools under the header are hidden, kept while the editor runs, separately for areas and paths (roads,
	// rivers). Both start closed: the viewport handles are enough for most edits
	bool outline_collapsed = true;
	bool path_tools_collapsed = true;
	bool &tools_collapsed();
	VBoxContainer *outline_box = nullptr; // the sections below, one per row
	// A titled group of the outline panel: [separator] / [heading | a wrapping row of buttons, then aligned rows of
	// label + field]. Hidden when none of its controls is visible (e.g. River on a road); so is each of its rows.
	struct OutlineSection {
		Control *separator = nullptr;
		Control *row = nullptr;
		Label *heading = nullptr;
		VBoxContainer *body = nullptr;
		HFlowContainer *flow = nullptr;
		std::vector<Container *> lines; // below the buttons: label + field rows and grids
	};
	std::vector<OutlineSection> outline_sections;
	HFlowContainer *add_outline_section(const char *p_title, bool p_separator);
	// Aligned rows under a section's buttons: a grid of label + field pairs, two pairs a row, labels all as wide; or one
	// line (a label as wide, then any controls).
	GridContainer *add_outline_grid(HFlowContainer *p_section);
	HBoxContainer *add_outline_line(HFlowContainer *p_section);
	static Label *outline_field_label(const String &p_text, const String &p_tooltip = String());
	void refresh_outline_sections();
	void on_outline_collapse_pressed();
	Button *outline_toggle = nullptr;
	Button *smooth_button = nullptr;
	Button *delete_point_button = nullptr;
	OptionButton *handle_mode = nullptr; // P2: handle type of the selected path point
	Button *smooth_all_button = nullptr;
	Label *point_height_label = nullptr; // D3: height of the selected path point
	SpinBox *point_height = nullptr;
	Button *ground_button = nullptr;
	Label *point_width_label = nullptr; // D3: width offset of the selected path point
	SpinBox *point_width = nullptr;
	Label *point_depth_label = nullptr; // P8: depth offset of the selected path point
	SpinBox *point_depth = nullptr;
	Label *point_bank_label[4] = {}; // the ground beside the selected path point, per side
	SpinBox *point_bank[4] = {}; // TerrainPath::PointBank
	Button *reset_banks_button = nullptr;
	Label *point_speed_label = nullptr; // the current's speed at the selected point
	SpinBox *point_speed = nullptr;
	OptionButton *step_mode = nullptr; // stepped bed: Auto / Fall / No fall / Waterfall at the selected point
	Label *step_value_label[12] = {};
	SpinBox *step_value[12] = {}; // TerrainPath::STEP_VALUE_*
	Label *bank_label = nullptr; // P6: does the selected point's water stay under its banks?
	Button *widen_button = nullptr;
	Button *fix_spills_button = nullptr;
	String fix_message;
	Button *reverse_button = nullptr; // P6: flip spring and mouth
	Button *branch_button = nullptr; // river networks: add a branch
	Button *simulate_button = nullptr; // P4: Simulate river / Cancel
	Label *sim_label = nullptr;
	SpinBox *circle_radius = nullptr;
	Button *circle_button = nullptr;
	bool last_edges = true; // ... or the path's shows_edges() changes
	Transform3D last_cam_xf[4]; // redraw the overlay when an editor camera moves
	uint64_t edited_volume_id = 0;

	uint64_t target_id = 0; // instance id of the active TerrainScatter (0 = none); never a raw pointer, nodes can be freed
	String last_status;
	float status_timer = 0.f;

	void on_pause_toggled(bool p_pressed);
	void on_scatter_pressed();
	void on_cancel_pressed();
	void on_overwrite_confirmed();
	void on_outline_toggled(bool p_pressed);
	void on_smooth_pressed();
	void on_delete_point_pressed();
	void on_point_height_changed(double p_value);
	void on_handle_mode_selected(int p_index);
	void on_smooth_all_pressed();
	void on_simulate_pressed();
	void on_reverse_pressed();
	void on_branch_pressed();
	void on_widen_pressed();
	void on_point_depth_changed(double p_value);
	void on_point_speed_changed(double p_value);
	void on_point_bank_changed(double p_value, int p_which);
	void on_reset_banks_pressed();
	void on_step_value_changed(double p_value, int p_which);
	void on_step_mode_selected(int p_index);
	OptionButton *sound_mode = nullptr; // river sound at the selected point: Auto / Calm / Rapids / Fall / Silent
	Button *marker_button = nullptr;
	void on_sound_mode_selected(int p_index);
	void on_marker_pressed();
	void on_fix_spills_pressed();
	void on_ground_pressed();
	void on_point_width_changed(double p_value);
	void on_circle_pressed();
	void refresh_outline_toolbar();
	Camera3D *camera_for_overlay(Control *p_overlay) const;
	String compute_status() const;
	String compute_status_body(TerrainScatter *p_target) const;
	void refresh_toolbar(bool p_force);

protected:
	static void _bind_methods();

public:
	static ScatterEditorPlugin *get_singleton() { return singleton; }
	// A new set of outline / path tools for p_volume's inspector (owned by the caller).
	Control *create_outline_panel(TerrainArea *p_volume);

	ScatterSculptEditor *get_sculpt() const { return sculpt; }
	// The TerrainScatter the toolbar currently controls, or null.
	TerrainScatter *get_target() const;
	// A2: the status line for any TerrainScatter (same text as the toolbar): isolated layers, paused, progress, last result.
	String status_for(TerrainScatter *p_target) const;
	// B6: asks before Scatter all overwrites instances the scatter did not write. If you confirm, the dialog calls
	// TerrainScatter::scatter_all_overwriting(). Nothing has been queued or changed when this is called.
	void ask_overwrite(TerrainScatter *p_target, int64_t p_cells, int64_t p_instances);
	// For later items: every editor action that changes the scene should go through this so it can be undone.
	EditorUndoRedoManager *get_undo_redo_manager() { return get_undo_redo(); }

	void _enter_tree() override;
	void _exit_tree() override;
	void _process(double p_delta) override;
	String _get_plugin_name() const override { return "Terrain3D Scatter"; }
	bool _handles(Object *p_object) const override;
	int32_t _forward_3d_gui_input(Camera3D *p_viewport_camera, const Ref<InputEvent> &p_event) override;
	void _forward_3d_draw_over_viewport(Control *p_viewport_control) override;
	// P6: drawn in every 3D view whatever is selected: a progress ring at each path that is simulating or shaping
	void _forward_3d_force_draw_over_viewport(Control *p_viewport_control) override;
	bool paths_working = false;
	std::vector<TerrainPath *> running_simulations() const; // in the edited scene, one path per run
	bool any_path_working() const;
	void _edit(Object *p_object) override;
	void _make_visible(bool p_visible) override;

	ScatterEditorPlugin() {}
	~ScatterEditorPlugin();
};
