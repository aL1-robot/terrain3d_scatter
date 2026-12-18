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
class ScatterProfile;

// A2: everything the user should know about a TerrainScatter in one list: the node's own warnings and its volumes'
// warnings (each node's include the warnings of its profile's layers), each prefixed with where it comes from. Editor
// only. Used by the toolbar's warning count and nothing at runtime.
PackedStringArray scatter_collect_warnings(TerrainScatter *p_scatter);
// Adds the warnings of p_profile's enabled layers (missing mesh, ignored avoid rule, ...) as "Layer 'name': ..." to a
// node's warnings (the yellow icon in the Scene dock): layers are resources and have no icon of their own. Editor only.
void scatter_add_layer_warnings(PackedStringArray &r_warnings, const ScatterProfile *p_profile);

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

// D7: at the top of the TerrainScatter inspector, the "Stack" list of the TerrainScatter nodes on this terrain (shown only
// when there is more than one). The status, progress and Cancel are in the toolbar and the viewport; the warnings are on
// the nodes' warning icons.
class ScatterStatusPanel : public VBoxContainer {
	GDCLASS(ScatterStatusPanel, VBoxContainer);

private:
	uint64_t scatter_id = 0;
	VBoxContainer *stack_box = nullptr; // the TerrainScatter nodes on this terrain, in order
	String stack_signature;
	void refresh_stack(TerrainScatter *p_ts);
	void on_stack_select(uint64_t p_id);
	void on_stack_pause(bool p_on, uint64_t p_id);
	float timer = 0.f;
	void refresh();

protected:
	static void _bind_methods() {}
	void _notification(int p_what);

public:
	void setup(TerrainScatter *p_scatter);
	ScatterStatusPanel();
};
