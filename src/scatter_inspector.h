#pragma once

#include <vector>

#include <godot_cpp/classes/button.hpp>
#include <godot_cpp/classes/check_box.hpp>
#include <godot_cpp/classes/confirmation_dialog.hpp>
#include <godot_cpp/classes/h_box_container.hpp>
#include <godot_cpp/classes/editor_inspector_plugin.hpp>
#include <godot_cpp/classes/editor_property.hpp>
#include <godot_cpp/classes/h_flow_container.hpp>
#include <godot_cpp/classes/label.hpp>
#include <godot_cpp/classes/line_edit.hpp>
#include <godot_cpp/classes/menu_button.hpp>
#include <godot_cpp/classes/style_box_flat.hpp>
#include <godot_cpp/classes/v_box_container.hpp>
#include <godot_cpp/variant/packed_int32_array.hpp>
#include <godot_cpp/variant/string.hpp>

using namespace godot;

class ScatterLayer;
class ScatterRule;
class ScatterProfile;

// B5b: friendlier inspector for ScatterLayer and ScatterAvoidRule (editor only, registered by ScatterEditorPlugin).
//   - mesh_ids, allowed_textures and forbidden_textures become clickable thumbnail grids of the Terrain3D assets
//     (several selected = several variants). The IDs can still be typed in a text field under the grid.
//   - warnings appear right above the field that causes them, and refresh by themselves while you edit.

// One warning shown in the inspector. `key` is the property it belongs to ("" = the whole layer or rule).
struct ScatterWarning {
	String key;
	String text;
};
// Warnings for a layer. p_assets is the Terrain3DAssets object (null when no terrain was found: ID checks are skipped).
std::vector<ScatterWarning> scatter_layer_warnings(const ScatterLayer *p_layer, Object *p_assets);
// Warnings for one avoid or attract rule (all with key "").
std::vector<ScatterWarning> scatter_rule_warnings(const ScatterRule *p_rule);
// The Terrain3DAssets of the terrain the editor is working on: the selected TerrainScatter's terrain, otherwise the
// first Terrain3D in the edited scene. Null if there is none.
Object *scatter_find_terrain_assets();
Ref<StyleBoxFlat> scatter_selected_style(); // a picked thumbnail

class ScatterAssetPicker : public EditorProperty {
	GDCLASS(ScatterAssetPicker, EditorProperty);

public:
	enum Kind { KIND_MESH = 0, KIND_TEXTURE = 1 };

private:
	int kind = KIND_MESH;
	bool single = false; // an int property: one id, or -1 for none (ScatterTextureOverride.texture)
	VBoxContainer *box = nullptr;
	Label *info = nullptr;
	HFlowContainer *flow = nullptr;
	LineEdit *ids_edit = nullptr;
	std::vector<Button *> buttons; // index = asset id
	String asset_signature; // rebuild the grid only when the asset list changes
	float poll_timer = 0.f;

	PackedInt32Array current_value();
	void apply(const PackedInt32Array &p_value);
	void refresh(bool p_force_rebuild);
	void rebuild_buttons(Object *p_assets, int p_count);
	void on_toggled(bool p_pressed, int p_id);
	void show_selected(int p_id, bool p_selected); // makes the selection obvious: accent border, tint, others dimmed
	void on_ids_submitted(const String &p_text);
	void on_ids_focus_exited();

protected:
	static void _bind_methods() {}
	void _notification(int p_what);

public:
	void set_kind(int p_kind);
	void set_single(bool p_single) { single = p_single; }
	void _update_property() override;

	ScatterAssetPicker();
};

// Check boxes for TerrainArea.affected_layers.
class ScatterLayerPicker : public EditorProperty {
	GDCLASS(ScatterLayerPicker, EditorProperty);

private:
	VBoxContainer *box = nullptr;
	PackedStringArray shown; // the names the boxes stand for
	std::vector<CheckBox *> boxes;
	float poll_timer = 0.f;

	void refresh();
	void on_toggled(bool p_on, const String &p_name);

protected:
	static void _bind_methods() {}
	void _notification(int p_what);

public:
	void _update_property() override;
	ScatterLayerPicker();
};

// A warning label that keeps itself up to date (polls a few times a second while visible in the inspector), so it
// follows slider drags without rebuilding the inspector.
class ScatterInlineWarning : public Label {
	GDCLASS(ScatterInlineWarning, Label);

private:
	uint64_t object_id = 0;
	String key;
	float timer = 0.f;
	void recompute();

protected:
	static void _bind_methods() {}
	void _notification(int p_what);

public:
	void setup(Object *p_object, const String &p_key);
	ScatterInlineWarning();
};

// B5c: one row of the layer list. Rows can be dragged onto each other to reorder; a row (or the footer) also accepts
// ScatterLayer files dragged from the FileSystem dock.
class ScatterLayerRow : public HBoxContainer {
	GDCLASS(ScatterLayerRow, HBoxContainer);

public:
	uint64_t list_id = 0; // the ScatterLayerList this row belongs to
	int index = 0; // display index; the footer uses index = row count
	String drag_label;

protected:
	static void _bind_methods() {}

public:
	Variant _get_drag_data(const Vector2 &p_at_position) override;
	bool _can_drop_data(const Vector2 &p_at_position, const Variant &p_data) const override;
	void _drop_data(const Vector2 &p_at_position, const Variant &p_data) override;
};

// B5c: replaces the raw `layers` array of a ScatterProfile with a list in placement order (top row is placed first):
// enable, isolate, rename, reorder (drag or arrows), edit, duplicate, remove, add, and preset buttons. Reordering rewrites
// the priorities (top = highest), so priority numbers no longer need to be typed. Every action is one undo step.
class ScatterLayerList : public EditorProperty {
	GDCLASS(ScatterLayerList, EditorProperty);

private:
	struct RowUi {
		ScatterLayerRow *row = nullptr;
		CheckBox *enabled = nullptr;
		Button *isolate = nullptr;
		LineEdit *name = nullptr;
		Label *summary = nullptr;
		MenuButton *menu = nullptr; // move up / down, duplicate, remove
	};
	VBoxContainer *root = nullptr;
	VBoxContainer *rows_box = nullptr;
	CheckBox *all_enabled = nullptr; // above the rows: every layer on or off at once
	ScatterLayerRow *footer = nullptr;
	Label *empty_label = nullptr;
	ConfirmationDialog *preset_dialog = nullptr;
	String pending_preset;
	std::vector<RowUi> rows;
	std::vector<uint64_t> row_ids; // layer instance ids in display order (structure signature)
	bool needs_refresh = true;
	float poll_timer = 0.f;

	Ref<ScatterProfile> get_profile();
	std::vector<Ref<ScatterLayer>> display_layers(); // placement order
	void rebuild_rows(const std::vector<Ref<ScatterLayer>> &p_layers);
	void update_rows(const std::vector<Ref<ScatterLayer>> &p_layers);
	void refresh();
	Ref<Texture2D> icon(const char *p_name) const;
	Button *make_button(const char *p_icon, const String &p_fallback, const String &p_tooltip);

	// edits (each one undo step)
	void commit_rows(const String &p_action, const std::vector<Ref<ScatterLayer>> &p_rows);
	void set_layer_property(int p_index, const StringName &p_property, const Variant &p_value, const String &p_action);
	void on_enabled_toggled(bool p_on, int p_index);
	void on_all_enabled_toggled(bool p_on);
	void on_isolate_toggled(bool p_on, int p_index);
	void on_name_submitted(const String &p_text, int p_index);
	void on_name_focus_exited(int p_index);
	void on_row_menu(int p_id, int p_index);
	void on_preset_menu(int p_id);
	void on_up(int p_index);
	void on_down(int p_index);
	void on_edit(int p_index);
	void on_duplicate(int p_index);
	void on_remove(int p_index);
	void on_add();
	void on_preset(const String &p_name);
	void on_preset_confirmed();
	void apply_preset(const String &p_name);

protected:
	static void _bind_methods();
	void _notification(int p_what);

public:
	// called by rows (drag and drop)
	void move_row(int p_from, int p_to);
	void insert_layer_files(const PackedStringArray &p_paths, int p_at);
	void _update_property() override;
	ScatterLayerList();
};

// Live texture overrides: the "Bake texture overrides" row above TerrainScatter.texture_overrides, with whether they are baked.
class ScatterRuleBakeRow : public HBoxContainer {
	GDCLASS(ScatterRuleBakeRow, HBoxContainer);

private:
	uint64_t node_id = 0;
	Button *bake = nullptr;
	Label *info = nullptr;
	float timer = 0.f;
	void refresh();
	void on_bake();

protected:
	static void _bind_methods() {}
	void _notification(int p_what);

public:
	void setup(Object *p_node);
	ScatterRuleBakeRow();
};

class ScatterInspectorPlugin : public EditorInspectorPlugin {
	GDCLASS(ScatterInspectorPlugin, EditorInspectorPlugin);

protected:
	static void _bind_methods() {}

public:
	bool _can_handle(Object *p_object) const override;
	void _parse_begin(Object *p_object) override;
	bool _parse_property(Object *p_object, Variant::Type p_type, const String &p_name, PropertyHint p_hint_type, const String &p_hint_string, BitField<PropertyUsageFlags> p_usage_flags, bool p_wide) override;
};
