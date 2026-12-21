#pragma once

#include <vector>

#include <godot_cpp/classes/button.hpp>
#include <godot_cpp/classes/camera3d.hpp>
#include <godot_cpp/classes/check_box.hpp>
#include <godot_cpp/classes/color_picker_button.hpp>
#include <godot_cpp/classes/confirmation_dialog.hpp>
#include <godot_cpp/classes/control.hpp>
#include <godot_cpp/classes/editor_property.hpp>
#include <godot_cpp/classes/editor_spin_slider.hpp>
#include <godot_cpp/classes/h_box_container.hpp>
#include <godot_cpp/classes/h_flow_container.hpp>
#include <godot_cpp/classes/input_event.hpp>
#include <godot_cpp/classes/label.hpp>
#include <godot_cpp/classes/option_button.hpp>
#include <godot_cpp/classes/texture2d.hpp>
#include <godot_cpp/classes/texture_rect.hpp>
#include <godot_cpp/classes/v_box_container.hpp>
#include <godot_cpp/variant/color.hpp>
#include <godot_cpp/variant/string.hpp>
#include <godot_cpp/variant/vector2.hpp>
#include <godot_cpp/variant/vector3.hpp>

#include "core/terrain_sculpt.h"

using namespace godot;

class ScatterEditorPlugin;
class TerrainArea;
class TerrainScatter;

// E1: paints strokes into the selected Sculpt area, in the 3D viewport. Not a Godot class; owned by ScatterEditorPlugin,
// which forwards input and drawing to it. The settings here are shared by every area and shown by SculptPanel.
//   left drag       paint (one undo step per stroke); holding still keeps building up
//   Ctrl            reverse (Raise <-> Lower, paint tools: take off)
//   Shift           Smooth (height tools)
//   Alt+click       pick the height (texture, colour) under the mouse
//   [ and ]         brush size          R / H / S   Raise / Height / Slope
//   Esc, right-click while painting     drop the stroke
class ScatterSculptEditor {
public:
	struct Settings {
		int tool = sc::SCULPT_RAISE;
		String brush = "circle0.exr";
		float size = 20.f, strength = 0.33f, gamma = 1.f, height = 10.f;
		int spin_mode = 0; // 0 fixed, 1 random, 2 along the stroke
		float spin = 0.f; // degrees
		int texture = 0;
		Color color = Color(1, 1, 1);
		float wetness = 0.5f;
		bool slope_draw = false; // drag the slope instead of painting between two picked points
		bool has_a = false, has_b = false;
		Vector3 slope_a, slope_b; // world
	};
	enum Pick { PICK_NONE, PICK_VALUE, PICK_SLOPE_A, PICK_SLOPE_B };

	explicit ScatterSculptEditor(ScatterEditorPlugin *p_plugin) : plugin(p_plugin) {}
	Settings settings;

	void set_area(TerrainArea *p_area);
	TerrainArea *get_area() const;
	// Painting (true) or editing the outline (false) while a Sculpt area is selected.
	bool is_painting_mode() const { return paint_mode && get_area() != nullptr; }
	// The area being painted has no move gizmo (it would cover the brush, and isn't used while painting).
	void sync_gizmo_hidden();
	void set_painting_mode(bool v);
	bool panel_open = false; // the inspector's paint tools: closed at first, then as left
	bool get_paint_mode_setting() const { return paint_mode; }
	void set_tool(int p_tool);
	void start_pick(Pick p_pick);
	Pick get_pick() const { return pick; }
	String get_message() const { return message; }

	int32_t gui_input(Camera3D *p_camera, const Ref<InputEvent> &p_event);
	void draw(Control *p_overlay, Camera3D *p_camera);
	void tick(double p_delta);

	// panel actions, each one undo step
	void undo_stroke();
	void clear_strokes();
	void collapse_strokes();
	void fit_outline();
	static const char *tool_name(int p_tool);
	static bool tool_is_height(int p_tool) { return sc::sculpt_is_height(p_tool); }

private:
	ScatterEditorPlugin *plugin = nullptr;
	uint64_t area_id = 0;
	bool paint_mode = false; // off whenever another area is selected
	Pick pick = PICK_NONE;
	bool painting = false;
	bool drawing_slope = false;
	sc::SculptStroke stroke;
	Vector3 last_hit, hover;
	bool has_hover = false;
	float hold = 0.f;
	float stroke_angle = 0.f;
	uint64_t gizmo_hidden_id = 0; // the area whose move gizmo is hidden while painting
	uint64_t node3d_editor_id = 0;
	void refresh_transform_gizmo();
	String message;
	float message_timer = 0.f;

	TerrainScatter *scatter() const;
	bool ray_hit(Camera3D *p_camera, const Vector2 &p_mouse, Vector3 &r_hit) const;
	void pick_at(const Vector3 &p_hit, Pick p_what);
	bool begin_stroke(const Vector3 &p_hit, bool p_invert, bool p_smooth);
	void fill_stroke(int p_tool, bool p_subtract);
	void add_stamp(const Vector3 &p_world);
	void stamp_to(const Vector3 &p_hit);
	void end_stroke(bool p_keep);
	void set_message(const String &p_text);
	void redraw() const;
};

// E1: the sculpt tools at the top of a Sculpt area's inspector.
class SculptPanel : public VBoxContainer {
	GDCLASS(SculptPanel, VBoxContainer);

private:
	uint64_t area_id = 0;
	std::vector<Button *> tools, brushes;
	PackedStringArray brush_names;
	std::vector<Ref<Texture2D>> thumbs;
	void load_thumbs();
	Button *paint_button = nullptr, *edit_button = nullptr, *pick_button = nullptr, *pick_a = nullptr, *pick_b = nullptr;
	TextureRect *preview = nullptr;
	Label *preview_name = nullptr, *info = nullptr;
	EditorSpinSlider *size = nullptr, *strength = nullptr, *gamma = nullptr, *height = nullptr, *spin = nullptr, *wetness = nullptr, *amount = nullptr, *feather = nullptr;
	OptionButton *spin_mode = nullptr, *order = nullptr, *layer = nullptr;
	Button *fit_button = nullptr;
	String layer_signature; // the layer names the dropdown was filled with
	VBoxContainer *texture_box = nullptr; // the chosen texture's name over a grid of thumbnails
	Label *texture_name = nullptr;
	HFlowContainer *texture_grid = nullptr;
	std::vector<Button *> textures;
	PackedStringArray texture_names;
	String texture_signature;
	ColorPickerButton *color = nullptr;
	CheckBox *slope_draw = nullptr, *clip = nullptr, *respect = nullptr;
	EditorProperty *layer_list = nullptr; // Paint Layers
	String layer_list_ids; // the layers it was last drawn with
	ConfirmationDialog *collapse_dialog = nullptr;
	float timer = 0.f;
	bool syncing = false;

	ScatterSculptEditor *ed() const;
	TerrainArea *area() const;
	EditorSpinSlider *add_slider(Control *p_parent, const char *p_label, const char *p_suffix, double p_min, double p_max, double p_step, const char *p_tip);
	void sync();
	Button *header = nullptr;
	VBoxContainer *box = nullptr; // everything under the header
	void on_header();
	void on_mode(bool p_paint);
	Label *mode_hint = nullptr;
	void on_tool(int p_tool);
	void on_brush(int p_index);
	void on_brush_hover(int p_index);
	void on_value(double p_value);
	void on_option(int p_index);
	void on_texture(int p_id);
	void sync_textures(TerrainArea *p_area);
	void on_color(const Color &p_color);
	void on_check(bool p_on);
	void on_pick(int p_what);
	void on_amount(double p_value);
	void on_order(int p_index);
	void on_layer(int p_index);
	void on_clip(bool p_on);
	void on_feather(double p_value);
	void on_respect(bool p_on);
	void on_layer_list(const StringName &p_property, const Variant &p_value, const StringName &p_field, bool p_changing);
	void on_layer_resource(const String &p_path, const Ref<Resource> &p_resource);
	void on_action(int p_action);
	void on_collapse_confirmed();
	void set_area_property(const StringName &p_name, const Variant &p_value, bool p_merge);

protected:
	static void _bind_methods() {}
	void _notification(int p_what);

public:
	void setup(TerrainArea *p_area);
};
