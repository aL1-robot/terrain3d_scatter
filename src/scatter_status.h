#pragma once

#include <godot_cpp/classes/button.hpp>
#include <godot_cpp/classes/editor_node3d_gizmo.hpp>
#include <godot_cpp/classes/editor_node3d_gizmo_plugin.hpp>
#include <godot_cpp/classes/label.hpp>
#include <godot_cpp/classes/progress_bar.hpp>
#include <godot_cpp/classes/v_box_container.hpp>
#include <godot_cpp/variant/packed_string_array.hpp>
#include <godot_cpp/variant/string.hpp>

using namespace godot;

class TerrainScatter;

// A2: everything the user should know about a TerrainScatter in one list: the node's own warnings, its volumes'
// warnings and the inline warnings of every layer it uses (missing mesh, ignored avoid rule, ...), each prefixed with
// where it comes from. Editor only. Used by the toolbar, the inspector status panel and nothing at runtime.
PackedStringArray scatter_collect_warnings(TerrainScatter *p_scatter);

// A2: icon of every TerrainScatter in the 3D viewport. White when idle, orange while a scatter is running.
// D1: also the outline of every TerrainArea (thin, draped on the terrain, same path as the B2 editor's thick line),
// which is what you click to select a volume now that it is no longer a Path3D.
class ScatterGizmoPlugin : public EditorNode3DGizmoPlugin {
	GDCLASS(ScatterGizmoPlugin, EditorNode3DGizmoPlugin);

private:
	bool material_ready = false;
	bool volume_materials_ready = false;
	bool marker_materials_ready = false, marker_icon = false;

protected:
	static void _bind_methods() {}

public:
	// Phase 4 A2: outlines of areas and paths only for what is selected (the area, a path it branches from, or its
	// TerrainScatter), unless "Outlines" in the 3D view's menu shows them all. A hidden outline can't be clicked either.
	static inline bool show_all_outlines = false;
	static bool outline_visible(Node *p_node);
	bool _has_gizmo(Node3D *p_node) const override;
	String _get_gizmo_name() const override { return "TerrainScatter"; }
	void _redraw(const Ref<EditorNode3DGizmo> &p_gizmo) override;
};

// A2: read-only status at the top of the TerrainScatter inspector: the same status line as the toolbar, a progress
// bar and Cancel while running, and the warnings (orange). Refreshes itself while visible.
class ScatterStatusPanel : public VBoxContainer {
	GDCLASS(ScatterStatusPanel, VBoxContainer);

private:
	uint64_t scatter_id = 0;
	Label *status = nullptr;
	ProgressBar *progress = nullptr;
	Button *cancel = nullptr;
	Label *warnings = nullptr;
	VBoxContainer *stack_box = nullptr; // D7: the TerrainScatter nodes on this terrain, in order
	String stack_signature;
	void refresh_stack(TerrainScatter *p_ts);
	void on_stack_select(uint64_t p_id);
	void on_stack_pause(bool p_on, uint64_t p_id);
	float timer = 0.f;
	float warn_timer = 0.f;
	void refresh(bool p_warnings);
	void on_cancel();

protected:
	static void _bind_methods() {}
	void _notification(int p_what);

public:
	void setup(TerrainScatter *p_scatter);
	ScatterStatusPanel();
};
