#include "scatter_status.h"
#include "terrain_path.h"
#include "river_sound_marker.h"

#include <cmath>
#include <set>

#include <godot_cpp/classes/editor_interface.hpp>
#include <godot_cpp/classes/editor_selection.hpp>
#include <godot_cpp/classes/check_box.hpp>
#include <godot_cpp/classes/h_box_container.hpp>
#include <godot_cpp/classes/standard_material3d.hpp>
#include <godot_cpp/classes/texture2d.hpp>
#include <godot_cpp/classes/theme.hpp>
#include <godot_cpp/variant/callable_method_pointer.hpp>
#include <godot_cpp/variant/utility_functions.hpp>

#include "scatter_editor_plugin.h"
#include "scatter_inspector.h"
#include "scatter_resources.h"
#include "terrain_area.h"
#include "terrain_scatter.h"
#include <godot_cpp/variant/transform3d.hpp>

using namespace godot;

static const Color BUSY_COLOR(1.f, 0.55f, 0.1f);

// ------------------------------------------------------------------ warnings
PackedStringArray scatter_collect_warnings(TerrainScatter *p_scatter) {
	PackedStringArray out;
	if (!p_scatter || !p_scatter->is_inside_tree()) return out;
	auto add = [&](const String &p_text) {
		if (!out.has(p_text)) out.push_back(p_text);
	};
	const PackedStringArray own = p_scatter->_get_configuration_warnings();
	for (int i = 0; i < own.size(); i++) add(own[i]);

	Object *assets = scatter_find_terrain_assets();
	std::set<uint64_t> seen_layers;
	auto add_profile = [&](const Ref<ScatterProfile> &p_profile) {
		if (p_profile.is_null()) return;
		Array ls = p_profile->get_layers();
		for (int i = 0; i < ls.size(); i++) {
			Ref<ScatterLayer> l = ls[i];
			if (l.is_null() || !l->get_enabled() || !seen_layers.insert(l->get_instance_id()).second) continue;
			for (const ScatterWarning &w : scatter_layer_warnings(l.ptr(), assets)) {
				if (w.key.is_empty() && p_profile->has_isolated()) continue; // "hidden by Isolate": already said once by the node
				add(String("Layer '") + l->get_layer_name() + "': " + w.text);
			}
		}
	};
	add_profile(p_scatter->get_profile());
	TypedArray<Node> vols = p_scatter->find_children("*", "TerrainArea", true, false);
	for (int i = 0; i < vols.size(); i++) {
		TerrainArea *v = Object::cast_to<TerrainArea>((Object *)vols[i]);
		if (!v) continue;
		const PackedStringArray vw = v->_get_configuration_warnings();
		for (int k = 0; k < vw.size(); k++) add(String("Volume '") + String(v->get_name()) + "': " + vw[k]);
		add_profile(v->get_profile());
	}
	return out;
}

// ------------------------------------------------------------------ gizmo
bool ScatterGizmoPlugin::outline_visible(Node *p_node) {
	if (show_all_outlines) return true;
	EditorInterface *ei = EditorInterface::get_singleton();
	EditorSelection *sel = ei ? ei->get_selection() : nullptr;
	if (!sel || !p_node) return false;
	const TypedArray<Node> nodes = sel->get_selected_nodes();
	for (int i = 0; i < nodes.size(); i++) {
		Node *s = Object::cast_to<Node>((Object *)nodes[i]);
		if (!s) continue;
		if (s == p_node) return true;
		// its TerrainScatter, or an area / path it sits under (a river branch under its river)
		if ((Object::cast_to<TerrainScatter>(s) || Object::cast_to<TerrainArea>(s)) && s->is_ancestor_of(p_node)) return true;
	}
	return false;
}

bool ScatterGizmoPlugin::_has_gizmo(Node3D *p_node) const {
	return Object::cast_to<TerrainScatter>(p_node) != nullptr || Object::cast_to<TerrainArea>(p_node) != nullptr || Object::cast_to<RiverSoundMarker>(p_node) != nullptr;
}

void ScatterGizmoPlugin::_redraw(const Ref<EditorNode3DGizmo> &p_gizmo) {
	p_gizmo->clear();
	if (RiverSoundMarker *m = Object::cast_to<RiverSoundMarker>(p_gizmo->get_node_3d())) {
		// a speaker icon (click it to select), a bright circle for its size (full loudness within) and a faint one for
		// its range (silent beyond), level in the world whatever the marker's rotation
		if (!marker_materials_ready) {
			EditorInterface *ei = EditorInterface::get_singleton();
			Ref<Theme> th = ei ? ei->get_editor_theme() : Ref<Theme>();
			marker_icon = th.is_valid() && th->has_icon("AudioStreamPlayer3D", "EditorIcons");
			if (marker_icon) create_icon_material("sound_marker_icon", th->get_icon("AudioStreamPlayer3D", "EditorIcons"));
			create_material("sound_marker_size", Color(0.3f, 0.85f, 1.f));
			create_material("sound_marker_range", Color(0.3f, 0.85f, 1.f, 0.3f));
			marker_materials_ready = true;
		}
		float size, range;
		m->get_reach(size, range);
		const Transform3D inv = m->get_global_transform().affine_inverse();
		const Vector3 c = m->get_global_position();
		auto ring = [&](float p_r, const char *p_mat) {
			PackedVector3Array l;
			const int segs = 64;
			for (int i = 0; i < segs; i++) {
				const float a = 6.2831853f * i / segs, b = 6.2831853f * (i + 1) / segs;
				l.push_back(inv.xform(c + Vector3(std::cos(a) * p_r, 0.f, std::sin(a) * p_r)));
				l.push_back(inv.xform(c + Vector3(std::cos(b) * p_r, 0.f, std::sin(b) * p_r)));
			}
			p_gizmo->add_lines(l, get_material(p_mat, p_gizmo));
		};
		ring(size, "sound_marker_size");
		ring(range, "sound_marker_range");
		if (marker_icon) p_gizmo->add_unscaled_billboard(get_material("sound_marker_icon", p_gizmo), 0.05f, Color(1, 1, 1));
		return;
	}
	if (TerrainArea *v = Object::cast_to<TerrainArea>(p_gizmo->get_node_3d())) {
		if (!outline_visible(v)) return; // Phase 4 A2
		if (!volume_materials_ready) {
			create_material("volume_scatter", Color(0.35f, 0.88f, 0.45f));
			create_material("volume_hole", Color(0.95f, 0.33f, 0.28f));
			create_material("volume_patch", Color(0.78f, 0.45f, 1.f));
			create_material("volume_off", Color(0.62f, 0.62f, 0.62f));
			create_material("volume_sculpt", Color(1.f, 0.6f, 0.2f));
			create_material("volume_protect", Color(0.35f, 0.6f, 1.f));
			create_material("path_road", Color(0.95f, 0.72f, 0.3f));
			create_material("path_river", Color(0.3f, 0.8f, 0.95f));
			volume_materials_ready = true;
		}
		if (TerrainPath *pth = Object::cast_to<TerrainPath>(v)) { // D3: centre line and both edges, open
			const Transform3D inv = v->get_global_transform().affine_inverse();
			PackedVector3Array lines;
			auto add_open = [&](const PackedVector3Array &w) {
				for (int i = 0; i + 1 < w.size(); i++) {
					lines.push_back(inv.xform(w[i]));
					lines.push_back(inv.xform(w[i + 1]));
				}
			};
			add_open(v->get_draped_outline(1.f, 1500));
			PackedVector3Array l, r;
			pth->get_draped_edges(2.f, l, r);
			add_open(l);
			add_open(r);
			if (lines.is_empty()) return;
			const char *mat = !v->get_enabled() ? "volume_off" : (pth->get_path_mode() == 1 ? "path_river" : "path_road");
			p_gizmo->add_lines(lines, get_material(mat, p_gizmo));
			p_gizmo->add_collision_segments(lines);
			return;
		}
		const PackedVector3Array world = v->get_draped_outline(1.f, 1500);
		if (world.size() < 3) return;
		const Transform3D inv = v->get_global_transform().affine_inverse(); // gizmo lines are in the node's local space
		PackedVector3Array lines;
		lines.resize(world.size() * 2);
		Vector3 *w = lines.ptrw();
		for (int i = 0; i < world.size(); i++) {
			w[i * 2] = inv.xform(world[i]);
			w[i * 2 + 1] = inv.xform(world[(i + 1) % world.size()]);
		}
		const char *mat = !v->get_enabled() ? "volume_off" : (v->is_sculpt() ? "volume_sculpt" : v->is_patch() ? "volume_patch" : v->is_protect() ? "volume_protect" : (v->is_hole() ? "volume_hole" : "volume_scatter"));
		p_gizmo->add_lines(lines, get_material(mat, p_gizmo));
		p_gizmo->add_collision_segments(lines); // click the outline to select the volume
		return;
	}
	if (!material_ready) {
		EditorInterface *ei = EditorInterface::get_singleton();
		Ref<Theme> th = ei ? ei->get_editor_theme() : Ref<Theme>();
		Ref<Texture2D> icon;
		for (const char *name : { "MultiMeshInstance3D", "Node3D" }) {
			if (th.is_valid() && th->has_icon(name, "EditorIcons")) {
				icon = th->get_icon(name, "EditorIcons");
				break;
			}
		}
		if (icon.is_null()) return;
		create_icon_material("scatter_icon", icon);
		material_ready = true;
	}
	TerrainScatter *ts = Object::cast_to<TerrainScatter>(p_gizmo->get_node_3d());
	const bool busy = ts && ts->is_busy();
	p_gizmo->add_unscaled_billboard(get_material("scatter_icon", p_gizmo), 0.05f, busy ? BUSY_COLOR : Color(1, 1, 1));
}

// ------------------------------------------------------------------ inspector status panel
ScatterStatusPanel::ScatterStatusPanel() {
	HBoxContainer *row = memnew(HBoxContainer);
	Label *title = memnew(Label);
	title->set_text("Status:");
	row->add_child(title);
	status = memnew(Label);
	status->set_h_size_flags(Control::SIZE_EXPAND_FILL);
	status->set_autowrap_mode(TextServer::AUTOWRAP_WORD_SMART);
	status->set_custom_minimum_size(Vector2(50, 0));
	row->add_child(status);
	cancel = memnew(Button);
	cancel->set_text("Cancel");
	cancel->set_tooltip_text("Stop the running scatter. Cells already written stay as they are.");
	cancel->connect("pressed", callable_mp(this, &ScatterStatusPanel::on_cancel));
	cancel->hide();
	row->add_child(cancel);
	add_child(row);
	progress = memnew(ProgressBar);
	progress->set_min(0.0);
	progress->set_max(1.0);
	progress->set_show_percentage(false);
	progress->set_custom_minimum_size(Vector2(0, 6));
	progress->hide();
	add_child(progress);
	warnings = memnew(Label);
	warnings->set_autowrap_mode(TextServer::AUTOWRAP_WORD_SMART);
	warnings->set_custom_minimum_size(Vector2(50, 0));
	warnings->add_theme_color_override("font_color", Color(1.f, 0.68f, 0.3f));
	warnings->hide();
	add_child(warnings);
	stack_box = memnew(VBoxContainer);
	stack_box->hide();
	add_child(stack_box);
}

// D7: "Stack" list, shown when more than one TerrainScatter uses this terrain. Rebuilt only when the stack changes, and
// only from _process (never inside one of its own button callbacks).
void ScatterStatusPanel::refresh_stack(TerrainScatter *p_ts) {
	const std::vector<TerrainScatter *> st = p_ts->get_stack();
	String sig;
	for (TerrainScatter *n : st) sig += String::num_uint64(n->get_instance_id()) + ":" + String(n->get_name()) + (n->get_pause_updates() ? "p" : "") + ";";
	if (sig == stack_signature) return;
	stack_signature = sig;
	for (int i = stack_box->get_child_count() - 1; i >= 0; i--) stack_box->get_child(i)->queue_free();
	stack_box->set_visible(st.size() > 1);
	if (st.size() <= 1) return;
	Label *title = memnew(Label);
	title->set_text("Stack on this terrain (top is applied first, reorder in the Scene dock):");
	title->set_autowrap_mode(TextServer::AUTOWRAP_WORD_SMART);
	title->set_custom_minimum_size(Vector2(50, 0));
	stack_box->add_child(title);
	for (size_t i = 0; i < st.size(); i++) {
		TerrainScatter *n = st[i];
		HBoxContainer *row = memnew(HBoxContainer);
		Button *sel = memnew(Button);
		sel->set_text(String::num_int64((int64_t)i + 1) + ". " + String(n->get_name()) + (n == p_ts ? "  (this node)" : ""));
		sel->set_h_size_flags(Control::SIZE_EXPAND_FILL);
		sel->set_text_alignment(HORIZONTAL_ALIGNMENT_LEFT);
		sel->set_clip_text(true);
		sel->set_disabled(n == p_ts);
		sel->set_tooltip_text("Select this TerrainScatter");
		sel->connect("pressed", callable_mp(this, &ScatterStatusPanel::on_stack_select).bind(n->get_instance_id()));
		row->add_child(sel);
		CheckBox *pause = memnew(CheckBox);
		pause->set_text("Paused");
		pause->set_pressed_no_signal(n->get_pause_updates());
		pause->set_tooltip_text("pause_updates of that node: hold its automatic re-scattering");
		pause->connect("toggled", callable_mp(this, &ScatterStatusPanel::on_stack_pause).bind(n->get_instance_id()));
		row->add_child(pause);
		stack_box->add_child(row);
	}
}

void ScatterStatusPanel::on_stack_select(uint64_t p_id) {
	Node *n = Object::cast_to<Node>(UtilityFunctions::instance_from_id((int64_t)p_id));
	// deferred: selecting another node rebuilds the inspector, which deletes this panel and the pressed button
	if (n && EditorInterface::get_singleton()) EditorInterface::get_singleton()->call_deferred("edit_node", n);
}

void ScatterStatusPanel::on_stack_pause(bool p_on, uint64_t p_id) {
	if (TerrainScatter *n = Object::cast_to<TerrainScatter>(UtilityFunctions::instance_from_id((int64_t)p_id))) n->set_pause_updates(p_on);
}

void ScatterStatusPanel::setup(TerrainScatter *p_scatter) {
	scatter_id = p_scatter ? p_scatter->get_instance_id() : 0;
	refresh(true);
}

void ScatterStatusPanel::refresh(bool p_warnings) {
	TerrainScatter *ts = scatter_id ? Object::cast_to<TerrainScatter>(UtilityFunctions::instance_from_id((int64_t)scatter_id)) : nullptr;
	ScatterEditorPlugin *pl = ScatterEditorPlugin::get_singleton();
	if (!ts) {
		status->set_text("-");
		return;
	}
	const String s = pl ? pl->status_for(ts) : String(ts->is_busy() ? "Scattering..." : "Idle");
	if (status->get_text() != s) status->set_text(s);
	const bool busy = ts->is_busy();
	status->add_theme_color_override("font_color", busy ? BUSY_COLOR : Color(0.85f, 0.85f, 0.85f));
	progress->set_visible(busy);
	cancel->set_visible(busy);
	if (busy) {
		const int64_t total = ts->get_progress_total_cells();
		progress->set_value(total > 0 ? (double)ts->get_progress_done_cells() / (double)total : 0.0);
	}
	if (p_warnings) {
		refresh_stack(ts);
		const PackedStringArray w = scatter_collect_warnings(ts);
		String text;
		for (int i = 0; i < w.size(); i++) text += (i ? "\n" : "") + String("Warning: ") + w[i];
		if (warnings->get_text() != text) warnings->set_text(text);
		warnings->set_visible(!text.is_empty());
	}
}

void ScatterStatusPanel::on_cancel() {
	TerrainScatter *ts = scatter_id ? Object::cast_to<TerrainScatter>(UtilityFunctions::instance_from_id((int64_t)scatter_id)) : nullptr;
	if (ts) ts->cancel_run();
	refresh(false);
}

void ScatterStatusPanel::_notification(int p_what) {
	if (p_what == NOTIFICATION_READY) set_process(true);
	if (p_what == NOTIFICATION_PROCESS) {
		const float dt = (float)get_process_delta_time();
		timer -= dt;
		warn_timer -= dt;
		if (timer > 0.f) return;
		timer = 0.1f; // smooth progress bar
		const bool w = warn_timer <= 0.f;
		if (w) warn_timer = 0.5f; // warnings walk all layers: a little slower
		refresh(w);
	}
}
