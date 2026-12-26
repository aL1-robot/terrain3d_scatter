// Meshes bent along a TerrainPath: the rule (ScatterPathMesh) and TerrainPath's part of it. The geometry is in
// core/path_mesh.h.
#include "path_meshes.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <functional>
#include <unordered_map>

#include <godot_cpp/classes/array_mesh.hpp>
#include <godot_cpp/classes/dir_access.hpp>
#include <godot_cpp/classes/engine.hpp>
#include <godot_cpp/classes/file_access.hpp>
#include <godot_cpp/classes/importer_mesh.hpp>
#include <godot_cpp/classes/input.hpp>
#include <godot_cpp/classes/mesh_instance3d.hpp>
#include <godot_cpp/classes/packed_scene.hpp>
#include <godot_cpp/classes/physics_server3d.hpp>
#include <godot_cpp/classes/rendering_server.hpp>
#include <godot_cpp/classes/resource_saver.hpp>
#include <godot_cpp/classes/scene_tree.hpp>
#include <godot_cpp/classes/time.hpp>
#include <godot_cpp/classes/worker_thread_pool.hpp>
#include <godot_cpp/classes/world3d.hpp>
#include <godot_cpp/variant/utility_functions.hpp>

#include "core/path_mesh.h"
#include "path_zones.h"
#include "terrain_path.h"
#include "terrain_scatter.h"

using namespace godot;

void scatter_zone_dropdown(PropertyInfo &p_property, const TerrainPath *p_path); // path_zones.cpp

struct PathMeshSource {
	struct Surface {
		sc::bent::Surf s; // x = the mesh's own length axis (see along_z), extra: colour 4, UV 2, UV2 2
		bool color = false, uv = false, uv2 = false;
		int index = 0; // among all surfaces of the source (PathMeshSlot::materials)
	};
	std::vector<Surface> surfaces; // as modelled: X, Y, Z
	float lo[3] = { 0, 0, 0 }, hi[3] = { 0, 0, 0 };
	int64_t vertices = 0;
	uint64_t content = 0; // hash of the triangles: tells whether the mesh really changed
};

// ------------------------------------------------------------------ the rule
namespace {

struct Part {
	Ref<Mesh> mesh;
	Transform3D xf;
	std::vector<Ref<Material>> materials;
};

void collect_parts(Node *p_node, const Transform3D &p_xf, std::vector<Part> &r_out) {
	Transform3D xf = p_xf;
	if (Node3D *n3 = Object::cast_to<Node3D>(p_node)) xf = p_xf * n3->get_transform();
	if (MeshInstance3D *mi = Object::cast_to<MeshInstance3D>(p_node)) {
		const Ref<Mesh> m = mi->get_mesh();
		if (m.is_valid()) {
			Part p{ m, xf, {} };
			for (int s = 0; s < m->get_surface_count(); s++) p.materials.push_back(mi->get_active_material(s));
			r_out.push_back(p);
		}
	}
	for (int i = 0; i < p_node->get_child_count(); i++) collect_parts(p_node->get_child(i), xf, r_out);
}

std::vector<Part> parts_of(const Ref<Resource> &p_res) {
	std::vector<Part> out;
	if (Mesh *m = Object::cast_to<Mesh>(p_res.ptr())) {
		Part p{ Ref<Mesh>(m), Transform3D(), {} };
		for (int s = 0; s < m->get_surface_count(); s++) p.materials.push_back(m->surface_get_material(s));
		out.push_back(p);
	} else if (PackedScene *ps = Object::cast_to<PackedScene>(p_res.ptr())) {
		if (Node *root = ps->can_instantiate() ? ps->instantiate() : nullptr) {
			Node3D *r3 = Object::cast_to<Node3D>(root); // (where the scene's root stands doesn't matter)
			collect_parts(root, r3 ? r3->get_transform().affine_inverse() : Transform3D(), out);
			memdelete(root);
		}
	}
	return out;
}

struct Hasher { // FNV-1a over the raw values
	uint64_t h = 1469598103934665603ull;
	void bytes(const void *p, size_t n) {
		for (size_t i = 0; i < n; i++) h = (h ^ ((const uint8_t *)p)[i]) * 1099511628211ull;
	}
	template <typename T>
	void add(const T &v) { bytes(&v, sizeof(T)); }
};

} // namespace

void PathMeshSlot::set(const Ref<Resource> &v, const Callable &p_on_changed) {
	if (mesh.is_valid() && mesh->is_connected("changed", p_on_changed)) mesh->disconnect("changed", p_on_changed);
	mesh = v;
	if (mesh.is_valid()) mesh->connect("changed", p_on_changed);
	source.reset();
	quick.reset();
}

bool PathMeshSlot::changed() {
	if (reading) return false; // a BoxMesh says so when it is first read: nothing changed
	source.reset();
	quick.reset();
	return true;
}

String PathMeshSlot::label() const {
	if (mesh.is_null()) return "(no mesh)";
	const String n = mesh->get_path().is_empty() || mesh->get_path().contains("::") ? mesh->get_name() : mesh->get_path().get_file().get_basename();
	return n.is_empty() ? mesh->get_class() : n;
}

std::vector<Ref<Material>> PathMeshSlot::materials() const {
	std::vector<Ref<Material>> out;
	for (const Part &p : parts_of(mesh)) out.insert(out.end(), p.materials.begin(), p.materials.end());
	return out;
}

std::shared_ptr<const PathMeshSource> PathMeshSlot::get_source() {
	if (source || mesh.is_null()) return source;
	reading = true;
	auto S = std::make_shared<PathMeshSource>();
	int index = -1;
	for (const Part &p : parts_of(mesh)) {
		const Basis nb = p.xf.basis.inverse().transposed();
		const bool mirrored = p.xf.basis.determinant() < 0.f;
		ArrayMesh *am = Object::cast_to<ArrayMesh>(p.mesh.ptr());
		for (int s = 0; s < p.mesh->get_surface_count(); s++) {
			index++;
			if (am && am->surface_get_primitive_type(s) != Mesh::PRIMITIVE_TRIANGLES) continue;
			const Array a = p.mesh->surface_get_arrays(s);
			if (a.size() < Mesh::ARRAY_MAX) continue;
			const PackedVector3Array v = a[Mesh::ARRAY_VERTEX], n = a[Mesh::ARRAY_NORMAL];
			const PackedFloat32Array t = a[Mesh::ARRAY_TANGENT];
			const PackedColorArray c = a[Mesh::ARRAY_COLOR];
			const PackedVector2Array u = a[Mesh::ARRAY_TEX_UV], u2 = a[Mesh::ARRAY_TEX_UV2];
			const PackedInt32Array ix = a[Mesh::ARRAY_INDEX];
			const int64_t vc = v.size();
			if (vc < 3) continue;
			PathMeshSource::Surface o;
			o.index = index;
			o.color = c.size() == vc;
			o.uv = u.size() == vc;
			o.uv2 = u2.size() == vc;
			o.s.stride = 8;
			for (int64_t i = 0; i < vc; i++) {
				const Vector3 q = p.xf.xform(v[i]);
				for (int k = 0; k < 3; k++) {
					o.s.pos.push_back(q[k]);
					S->lo[k] = S->vertices + i == 0 ? (float)q[k] : std::min(S->lo[k], (float)q[k]);
					S->hi[k] = S->vertices + i == 0 ? (float)q[k] : std::max(S->hi[k], (float)q[k]);
				}
				if (n.size() == vc) {
					const Vector3 m = nb.xform(n[i]).normalized();
					for (int k = 0; k < 3; k++) o.s.nrm.push_back(m[k]);
				}
				if (t.size() == vc * 4) {
					const Vector3 m = p.xf.basis.xform(Vector3(t[i * 4], t[i * 4 + 1], t[i * 4 + 2])).normalized();
					for (int k = 0; k < 3; k++) o.s.tan.push_back(m[k]);
					o.s.tan.push_back(mirrored ? -t[i * 4 + 3] : t[i * 4 + 3]);
				}
				const Color cc = o.color ? c[i] : Color(1, 1, 1, 1);
				const Vector2 a1 = o.uv ? u[i] : Vector2(), a2 = o.uv2 ? u2[i] : Vector2();
				for (float f : { (float)cc.r, (float)cc.g, (float)cc.b, (float)cc.a, (float)a1.x, (float)a1.y, (float)a2.x, (float)a2.y }) o.s.extra.push_back(f);
			}
			const int64_t ic = ix.is_empty() ? vc : ix.size();
			for (int64_t i = 0; i + 2 < ic; i += 3) {
				int q[3];
				for (int k = 0; k < 3; k++) q[k] = ix.is_empty() ? (int)(i + k) : ix[i + k];
				if (mirrored) std::swap(q[1], q[2]);
				o.s.idx.insert(o.s.idx.end(), q, q + 3);
			}
			S->vertices += vc;
			S->surfaces.push_back(std::move(o));
		}
	}
	reading = false;
	if (S->surfaces.empty()) return nullptr;
	Hasher h;
	for (const PathMeshSource::Surface &o : S->surfaces) {
		for (const std::vector<float> *v : { &o.s.pos, &o.s.nrm, &o.s.tan, &o.s.extra }) h.bytes(v->data(), v->size() * sizeof(float));
		h.bytes(o.s.idx.data(), o.s.idx.size() * sizeof(int));
		for (int v : { o.index, (int)o.color, (int)o.uv, (int)o.uv2 }) h.add((int32_t)v);
	}
	S->content = h.h;
	source = S;
	return source;
}

// The same mesh from the coarser of its LODs (its size stays: the row is laid out by it). Made once per mesh.
std::shared_ptr<const PathMeshSource> PathMeshSlot::get_quick_source() {
	if (quick || !get_source()) return quick;
	const size_t WANTED = 200; // triangles per surface
	auto Q = std::make_shared<PathMeshSource>(*source);
	Q->vertices = 0;
	for (PathMeshSource::Surface &sf : Q->surfaces) {
		sc::bent::Surf &s = sf.s;
		const int vc = s.count();
		if (s.idx.size() / 3 > WANTED) {
			Array a;
			a.resize(Mesh::ARRAY_MAX);
			PackedVector3Array v, n;
			v.resize(vc);
			for (int i = 0; i < vc; i++) v.set(i, Vector3(s.pos[(size_t)i * 3], s.pos[(size_t)i * 3 + 1], s.pos[(size_t)i * 3 + 2]));
			a[Mesh::ARRAY_VERTEX] = v;
			if (!s.nrm.empty()) {
				n.resize(vc);
				for (int i = 0; i < vc; i++) n.set(i, Vector3(s.nrm[(size_t)i * 3], s.nrm[(size_t)i * 3 + 1], s.nrm[(size_t)i * 3 + 2]));
				a[Mesh::ARRAY_NORMAL] = n;
			}
			PackedInt32Array ix;
			ix.resize((int64_t)s.idx.size());
			std::memcpy(ix.ptrw(), s.idx.data(), s.idx.size() * sizeof(int));
			a[Mesh::ARRAY_INDEX] = ix;
			Ref<ImporterMesh> im;
			im.instantiate();
			im->add_surface(Mesh::PRIMITIVE_TRIANGLES, a);
			im->generate_lods(25.f, 60.f, Array());
			PackedInt32Array lod; // the finest that is small enough, or the coarsest there is
			for (int k = 0; k < im->get_surface_lod_count(0) && (lod.is_empty() || (size_t)lod.size() / 3 > WANTED); k++) lod = im->get_surface_lod_indices(0, k);
			if (!lod.is_empty()) { // only the vertices it uses
				sc::bent::Surf o;
				o.stride = s.stride;
				std::vector<int> to((size_t)vc, -1);
				auto copy = [](const std::vector<float> &p_from, std::vector<float> &p_to, int p_at, int p_stride) {
					if (!p_from.empty()) p_to.insert(p_to.end(), p_from.begin() + (size_t)p_at * p_stride, p_from.begin() + (size_t)(p_at + 1) * p_stride);
				};
				for (int64_t i = 0; i < lod.size(); i++) {
					const int from = lod[i];
					if (to[(size_t)from] < 0) {
						to[(size_t)from] = o.count();
						copy(s.pos, o.pos, from, 3);
						copy(s.nrm, o.nrm, from, 3);
						copy(s.tan, o.tan, from, 4);
						copy(s.extra, o.extra, from, s.stride);
					}
					o.idx.push_back(to[(size_t)from]);
				}
				s = std::move(o);
			}
		}
		Q->vertices += s.count();
	}
	quick = Q;
	return quick;
}

// ---- a module
ScatterPathModule::ScatterPathModule() {
	scatter_label_watch(this, callable_mp(this, &ScatterPathModule::update_label));
	update_label();
}

void ScatterPathModule::update_label() {
	static const char *TYPES[] = { "Segment", "Joint", "Start", "End", "Corner", "Gate", "Instance" };
	String n = String(TYPES[std::min(6, std::max(0, type))]) + ": " + slot.label();
	if (has_filters()) { // where: its zone, or its first filter
		String w = zone;
		for (int i = 0; i < filters.size() && w.is_empty(); i++)
			if (const Ref<ScatterPathFilter> s = filters[i]; s.is_valid()) w = s->get_name();
		if (!w.is_empty()) n += " (" + w + ")";
	}
	scatter_label_set(this, auto_label, n);
}

bool ScatterPathModule::has_filters() const {
	if (!takes_filters()) return false;
	if (!zone.is_empty()) return true;
	for (int i = 0; i < filters.size(); i++)
		if (Ref<ScatterPathFilter>(filters[i]).is_valid()) return true;
	return false;
}

void ScatterPathModule::set_filters(const Array &v) {
	const Callable cb = callable_mp(this, &ScatterPathModule::on_filter_changed);
	for (int i = 0; i < filters.size(); i++)
		if (const Ref<ScatterPathFilter> s = filters[i]; s.is_valid() && s->is_connected("changed", cb)) s->disconnect("changed", cb);
	filters = scatter_upgrade_path_items(v);
	for (int i = 0; i < filters.size(); i++)
		if (const Ref<ScatterPathFilter> s = filters[i]; s.is_valid() && !s->is_connected("changed", cb)) s->connect("changed", cb);
	set_owner(owner_path_id);
	on_filter_changed();
}

void ScatterPathModule::on_filter_changed() {
	emit_changed();
	if (shown_filters == has_filters()) return;
	shown_filters = !shown_filters;
	notify_property_list_changed();
}

void ScatterPathModule::set_owner(int64_t p_path) {
	owner_path_id = p_path;
	for (int i = 0; i < filters.size(); i++)
		if (const Ref<ScatterPathFilter> s = filters[i]; s.is_valid()) s->owner_path_id = p_path;
}

void ScatterPathModule::_validate_property(PropertyInfo &p_property) const {
	scatter_label_validate(this, auto_label, p_property);
	const StringName n = p_property.name;
	if (n == StringName("zone")) scatter_zone_dropdown(p_property, owner_path_id ? Object::cast_to<TerrainPath>(UtilityFunctions::instance_from_id(owner_path_id)) : nullptr);
	bool hide = false;
	if (n == StringName("repeat")) hide = type != TYPE_SEGMENT || has_filters();
	else if (n == StringName("overlap")) hide = type == TYPE_END || type == TYPE_GATE || type == TYPE_INSTANCE; // (nothing follows)
	else if (n == StringName("zone") || n == StringName("filters")) hide = !takes_filters();
	else if (n == StringName("placement") || n == StringName("yaw_offset")) hide = type != TYPE_INSTANCE;
	else if (n == StringName("spacing")) hide = type != TYPE_INSTANCE || placement != sc::bent::SPOT_EVERY;
	if (hide) p_property.usage = PROPERTY_USAGE_STORAGE;
}

// ---- a filter
ScatterPathFilter::ScatterPathFilter() {
	scatter_label_watch(this, callable_mp(this, &ScatterPathFilter::update_label));
	update_label();
}

// ---- the classes' old names
// The settings that were renamed with them; the others kept their names.
static StringName path_setting_now(const String &p_old, bool p_module) {
	static const char *MODULE[][2] = { { "role", "type" }, { "place", "placement" }, { "turn", "yaw_offset" }, { "rules", "filters" }, { "length_axis", "forward_axis" }, { "fit", "deformation" } };
	static const char *FILTER[][2] = { { "combine", "operation" }, { "where", "filter_type" }, { "extend", "padding" }, { "steep_grade", "slope_min" }, { "steep_grade_max", "slope_max" },
		{ "steep_direction", "slope_direction" }, { "turn_length", "turn_sample_length" }, { "random_share", "random_ratio" } };
	if (p_module) {
		for (const auto &q : MODULE)
			if (p_old == q[0]) return q[1];
	} else {
		for (const auto &q : FILTER)
			if (p_old == q[0]) return q[1];
	}
	return p_old;
}

// Made once: what two lists share stays shared.
template <typename L>
static Ref<Resource> path_item_now(L *p_old, const Ref<Resource> &p_new, bool p_module) {
	if (p_old->now.is_valid()) return p_old->now;
	if (!p_old->get_name().is_empty()) p_new->set_name(p_old->get_name());
	p_new->set_local_to_scene(p_old->is_local_to_scene());
	p_new->set_scene_unique_id(p_old->get_scene_unique_id());
	const Array keys = p_old->values.keys();
	for (int i = 0; i < keys.size(); i++) p_new->set(path_setting_now(keys[i], p_module), p_old->values[keys[i]]);
	p_old->now = p_new;
	return p_new;
}

Array scatter_upgrade_path_items(const Array &p_items) {
	const StringName of = p_items.is_typed() ? p_items.get_typed_class_name() : StringName();
	const bool modules = of == StringName("ScatterPathPiece"), filters = of == StringName("ScatterPathStretch"); // (an empty list has a type too)
	bool any = modules || filters;
	for (int i = 0; i < p_items.size() && !any; i++) {
		const Object *o = p_items[i];
		any = Object::cast_to<ScatterPathPiece>(o) || Object::cast_to<ScatterPathStretch>(o);
	}
	if (!any) return p_items;
	Array out;
	if (modules) out = TypedArray<ScatterPathModule>();
	if (filters) out = TypedArray<ScatterPathFilter>();
	for (int i = 0; i < p_items.size(); i++) {
		Object *o = p_items[i];
		if (ScatterPathPiece *m = Object::cast_to<ScatterPathPiece>(o)) out.push_back(path_item_now(m, memnew(ScatterPathModule), true));
		else if (ScatterPathStretch *f = Object::cast_to<ScatterPathStretch>(o)) out.push_back(path_item_now(f, memnew(ScatterPathFilter), false));
		else out.push_back(p_items[i]);
	}
	return out;
}

// ---- the row
ScatterPathMesh::ScatterPathMesh() {
	scatter_label_watch(this, callable_mp(this, &ScatterPathMesh::update_label));
	update_label();
}

// Item label in the path's list (see scatter_label_set): the mesh's name (of its first Segment module when it has any).
void ScatterPathMesh::update_label() {
	String n = slot.label();
	for (int i = 0; i < modules.size(); i++) {
		const Ref<ScatterPathModule> p = modules[i];
		if (p.is_null() || ((p->type != ScatterPathModule::TYPE_SEGMENT || p->has_filters()) && slot.mesh.is_valid())) continue;
		n = p->slot.label();
		break;
	}
	scatter_label_set(this, auto_label, n);
}

void ScatterPathMesh::set_modules(const Array &v) {
	const Callable cb = callable_mp(this, &ScatterPathMesh::on_module_changed);
	for (int i = 0; i < modules.size(); i++) {
		const Ref<ScatterPathModule> p = modules[i];
		if (p.is_valid() && p->is_connected("changed", cb)) p->disconnect("changed", cb);
	}
	modules = scatter_upgrade_path_items(v);
	for (int i = 0; i < modules.size(); i++) {
		const Ref<ScatterPathModule> p = modules[i];
		if (p.is_valid() && !p->is_connected("changed", cb)) p->connect("changed", cb);
	}
	set_owner(owner_path_id);
	on_module_changed();
}

void ScatterPathMesh::set_filters(const Array &v) {
	const Callable cb = callable_mp(this, &ScatterPathMesh::on_filter_changed);
	for (int i = 0; i < filters.size(); i++) {
		const Ref<ScatterPathFilter> s = filters[i];
		if (s.is_valid() && s->is_connected("changed", cb)) s->disconnect("changed", cb);
	}
	filters = scatter_upgrade_path_items(v);
	for (int i = 0; i < filters.size(); i++) {
		const Ref<ScatterPathFilter> s = filters[i];
		if (s.is_valid() && !s->is_connected("changed", cb)) s->connect("changed", cb);
	}
	set_owner(owner_path_id);
	emit_changed();
}

void ScatterPathMesh::set_owner(int64_t p_path) {
	owner_path_id = p_path;
	for (int i = 0; i < filters.size(); i++)
		if (const Ref<ScatterPathFilter> s = filters[i]; s.is_valid()) s->owner_path_id = p_path;
	for (int i = 0; i < modules.size(); i++)
		if (const Ref<ScatterPathModule> p = modules[i]; p.is_valid()) p->set_owner(p_path);
}

bool ScatterPathMesh::has_filters() const {
	for (int i = 0; i < filters.size(); i++)
		if (Ref<ScatterPathFilter>(filters[i]).is_valid()) return true;
	return false; // (an entry just added is empty until it is made)
}

void ScatterPathMesh::on_module_changed() {
	update_shown();
	emit_changed();
}

// The inspector is rebuilt only when other settings show: not while a slider of a module is dragged.
void ScatterPathMesh::update_shown() {
	const int state = (has_filler() ? 1 : 0) | (has_corners() ? 2 : 0);
	if (state == shown_state) return;
	shown_state = state;
	notify_property_list_changed();
}

bool ScatterPathMesh::has_module(int p_role) const {
	for (int i = 0; i < modules.size(); i++) {
		const Ref<ScatterPathModule> p = modules[i];
		if (p.is_valid() && p->type == p_role) return true;
	}
	return false;
}

bool ScatterPathMesh::has_filler() const {
	for (int i = 0; i < modules.size(); i++)
		if (const Ref<ScatterPathModule> p = modules[i]; p.is_valid() && p->type == ScatterPathModule::TYPE_SEGMENT && !p->has_filters()) return true;
	return false;
}

std::vector<Ref<Material>> ScatterPathMesh::source_materials(int p_source) const {
	if (p_source == 0) return slot.materials();
	const Ref<ScatterPathModule> p = p_source <= modules.size() ? modules[p_source - 1] : Variant();
	return p.is_valid() ? p->slot.materials() : std::vector<Ref<Material>>();
}

void ScatterPathMesh::_validate_property(PropertyInfo &p_property) const {
	scatter_label_validate(this, auto_label, p_property);
	const StringName n = p_property.name; // settings without an effect are hidden (they stay in the file)
	if (n == StringName("zone")) scatter_zone_dropdown(p_property, owner_path_id ? Object::cast_to<TerrainPath>(UtilityFunctions::instance_from_id(owner_path_id)) : nullptr);
	if ((n == StringName("offset") || n == StringName("offset_from")) && sides == 3) p_property.usage = PROPERTY_USAGE_STORAGE;
	if (n == StringName("crossing_margin") && at_crossings != 1) p_property.usage = PROPERTY_USAGE_STORAGE;
	if (n == StringName("smoothing") && ground_mode != GROUND_FOLLOW) p_property.usage = PROPERTY_USAGE_STORAGE;
	if ((n == StringName("mesh") || n == StringName("module_length") || n == StringName("overlap") || n == StringName("forward_axis")) && (shown_state & 1)) p_property.usage = PROPERTY_USAGE_STORAGE; // the Segment modules take its place
	if (n == StringName("corner_angle") && !(shown_state & 2)) p_property.usage = PROPERTY_USAGE_STORAGE;
	if (n == StringName("collision_layer") && !collision) p_property.usage = PROPERTY_USAGE_STORAGE;
}

#define PM_BIND_IN(CLASS, NAME, INFO) \
	ClassDB::bind_method(D_METHOD("set_" #NAME, "value"), &CLASS::set_##NAME); \
	ClassDB::bind_method(D_METHOD("get_" #NAME), &CLASS::get_##NAME); \
	ADD_PROPERTY(INFO, "set_" #NAME, "get_" #NAME);
#define PM_BIND(NAME, INFO) PM_BIND_IN(ScatterPathMesh, NAME, INFO)

void ScatterPathModule::_bind_methods() {
	PM_BIND_IN(ScatterPathModule, type, PropertyInfo(Variant::INT, "type", PROPERTY_HINT_ENUM, "Segment,Joint,Start,End,Corner,Gate,Instance"))
	PM_BIND_IN(ScatterPathModule, mesh, PropertyInfo(Variant::OBJECT, "mesh", PROPERTY_HINT_RESOURCE_TYPE, "Mesh,PackedScene"))
	PM_BIND_IN(ScatterPathModule, placement, PropertyInfo(Variant::INT, "placement", PROPERTY_HINT_ENUM, "Start,Middle,End,Start and End,Interval"))
	PM_BIND_IN(ScatterPathModule, spacing, PropertyInfo(Variant::FLOAT, "spacing", PROPERTY_HINT_RANGE, "0.5,200,0.1,or_greater,suffix:m"))
	PM_BIND_IN(ScatterPathModule, yaw_offset, PropertyInfo(Variant::FLOAT, "yaw_offset", PROPERTY_HINT_RANGE, "-180,180,1,suffix:deg"))
	PM_BIND_IN(ScatterPathModule, zone, PropertyInfo(Variant::STRING, "zone"))
	PM_BIND_IN(ScatterPathModule, filters, PropertyInfo(Variant::ARRAY, "filters", PROPERTY_HINT_TYPE_STRING, String::num_int64(Variant::OBJECT) + "/" + String::num_int64(PROPERTY_HINT_RESOURCE_TYPE) + ":ScatterPathFilter"))
	PM_BIND_IN(ScatterPathModule, repeat, PropertyInfo(Variant::INT, "repeat", PROPERTY_HINT_RANGE, "1,50,1,or_greater"))
	PM_BIND_IN(ScatterPathModule, length, PropertyInfo(Variant::FLOAT, "length", PROPERTY_HINT_RANGE, "0,50,0.05,or_greater,suffix:m"))
	PM_BIND_IN(ScatterPathModule, overlap, PropertyInfo(Variant::FLOAT, "overlap", PROPERTY_HINT_RANGE, "0,5,0.001,or_greater,suffix:m"))
	PM_BIND_IN(ScatterPathModule, forward_axis, PropertyInfo(Variant::INT, "forward_axis", PROPERTY_HINT_ENUM, "Automatic,X,Z"))
	PM_BIND_IN(ScatterPathModule, deformation, PropertyInfo(Variant::INT, "deformation", PROPERTY_HINT_ENUM, "Automatic,Deform,Rigid"))
}

void ScatterPathFilter::_bind_methods() {
	GDVIRTUAL_BIND(_get_spans, "path", "side")
	PM_BIND_IN(ScatterPathFilter, operation, PropertyInfo(Variant::INT, "operation", PROPERTY_HINT_ENUM, "Union,Intersection,Difference"))
	PM_BIND_IN(ScatterPathFilter, filter_type, PropertyInfo(Variant::INT, "filter_type", PROPERTY_HINT_ENUM, "Point Range:0,Turn Angle:12,Slope:6,Outer Curve:2,Straight:5,Drop-off:1,Cut Slope:7,Path Crossing:3,Sight Distance:4,Water Proximity:8,Random:9,Zone:10,Entire Path:11"))
	PM_BIND_IN(ScatterPathFilter, side, PropertyInfo(Variant::INT, "side", PROPERTY_HINT_ENUM, "Both,Left,Right"))
	PM_BIND_IN(ScatterPathFilter, from_point, PropertyInfo(Variant::INT, "from_point", PROPERTY_HINT_RANGE, "1,50,1,or_greater"))
	PM_BIND_IN(ScatterPathFilter, to_point, PropertyInfo(Variant::INT, "to_point", PROPERTY_HINT_RANGE, "1,50,1,or_greater"))
	PM_BIND_IN(ScatterPathFilter, start_shift, PropertyInfo(Variant::FLOAT, "start_shift", PROPERTY_HINT_RANGE, "-50,50,0.1,or_less,or_greater,suffix:m"))
	PM_BIND_IN(ScatterPathFilter, end_shift, PropertyInfo(Variant::FLOAT, "end_shift", PROPERTY_HINT_RANGE, "-50,50,0.1,or_less,or_greater,suffix:m"))
	PM_BIND_IN(ScatterPathFilter, drop_height, PropertyInfo(Variant::FLOAT, "drop_height", PROPERTY_HINT_RANGE, "0.1,20,0.1,or_greater,suffix:m"))
	PM_BIND_IN(ScatterPathFilter, drop_distance, PropertyInfo(Variant::FLOAT, "drop_distance", PROPERTY_HINT_RANGE, "1,50,0.5,or_greater,suffix:m"))
	PM_BIND_IN(ScatterPathFilter, bend_radius, PropertyInfo(Variant::FLOAT, "bend_radius", PROPERTY_HINT_RANGE, "5,300,1,or_greater,suffix:m"))
	PM_BIND_IN(ScatterPathFilter, crossing_kind, PropertyInfo(Variant::INT, "crossing_kind", PROPERTY_HINT_ENUM, "Roads and rivers,Roads,Rivers"))
	PM_BIND_IN(ScatterPathFilter, crossing_name, PropertyInfo(Variant::STRING, "crossing_name"))
	PM_BIND_IN(ScatterPathFilter, crossing_distance, PropertyInfo(Variant::FLOAT, "crossing_distance", PROPERTY_HINT_RANGE, "0,100,0.1,or_greater,suffix:m"))
	PM_BIND_IN(ScatterPathFilter, sight_distance, PropertyInfo(Variant::FLOAT, "sight_distance", PROPERTY_HINT_RANGE, "10,400,1,or_greater,suffix:m"))
	PM_BIND_IN(ScatterPathFilter, sight_beside, PropertyInfo(Variant::FLOAT, "sight_beside", PROPERTY_HINT_RANGE, "0,100,0.5,or_greater,suffix:m"))
	PM_BIND_IN(ScatterPathFilter, slope_min, PropertyInfo(Variant::FLOAT, "slope_min", PROPERTY_HINT_RANGE, "0,50,0.5,or_greater,suffix:%"))
	PM_BIND_IN(ScatterPathFilter, slope_max, PropertyInfo(Variant::FLOAT, "slope_max", PROPERTY_HINT_RANGE, "0,100,0.5,suffix:%"))
	PM_BIND_IN(ScatterPathFilter, slope_direction, PropertyInfo(Variant::INT, "slope_direction", PROPERTY_HINT_ENUM, "Any,Uphill,Downhill"))
	PM_BIND_IN(ScatterPathFilter, turn_min, PropertyInfo(Variant::FLOAT, "turn_min", PROPERTY_HINT_RANGE, "0,180,1,suffix:deg"))
	PM_BIND_IN(ScatterPathFilter, turn_max, PropertyInfo(Variant::FLOAT, "turn_max", PROPERTY_HINT_RANGE, "0,180,1,suffix:deg"))
	PM_BIND_IN(ScatterPathFilter, turn_sample_length, PropertyInfo(Variant::FLOAT, "turn_sample_length", PROPERTY_HINT_RANGE, "1,100,0.5,or_greater,suffix:m"))
	PM_BIND_IN(ScatterPathFilter, turn_direction, PropertyInfo(Variant::INT, "turn_direction", PROPERTY_HINT_ENUM, "Any,Left,Right"))
	PM_BIND_IN(ScatterPathFilter, rise_height, PropertyInfo(Variant::FLOAT, "rise_height", PROPERTY_HINT_RANGE, "0.1,20,0.1,or_greater,suffix:m"))
	PM_BIND_IN(ScatterPathFilter, rise_distance, PropertyInfo(Variant::FLOAT, "rise_distance", PROPERTY_HINT_RANGE, "1,50,0.5,or_greater,suffix:m"))
	PM_BIND_IN(ScatterPathFilter, water_distance, PropertyInfo(Variant::FLOAT, "water_distance", PROPERTY_HINT_RANGE, "0,100,0.5,or_greater,suffix:m"))
	PM_BIND_IN(ScatterPathFilter, random_ratio, PropertyInfo(Variant::FLOAT, "random_ratio", PROPERTY_HINT_RANGE, "0,100,1,suffix:%"))
	PM_BIND_IN(ScatterPathFilter, random_length, PropertyInfo(Variant::FLOAT, "random_length", PROPERTY_HINT_RANGE, "1,200,0.5,or_greater,suffix:m"))
	PM_BIND_IN(ScatterPathFilter, random_seed, PropertyInfo(Variant::INT, "random_seed"))
	PM_BIND_IN(ScatterPathFilter, zone, PropertyInfo(Variant::STRING, "zone"))
	PM_BIND_IN(ScatterPathFilter, padding, PropertyInfo(Variant::FLOAT, "padding", PROPERTY_HINT_RANGE, "0,50,0.5,or_greater,suffix:m"))
}

void ScatterPathMesh::_bind_methods() {
	PM_BIND(enabled, PropertyInfo(Variant::BOOL, "enabled"))
	PM_BIND(mesh, PropertyInfo(Variant::OBJECT, "mesh", PROPERTY_HINT_RESOURCE_TYPE, "Mesh,PackedScene"))
	PM_BIND(material, PropertyInfo(Variant::OBJECT, "material", PROPERTY_HINT_RESOURCE_TYPE, "BaseMaterial3D,ShaderMaterial"))
	PM_BIND(sides, PropertyInfo(Variant::INT, "sides", PROPERTY_HINT_ENUM, "Centre line:3,Both:0,Left:1,Right:2"))
	PM_BIND(offset_from, PropertyInfo(Variant::INT, "offset_from", PROPERTY_HINT_ENUM, "Path edge,Centre line"))
	PM_BIND(offset, PropertyInfo(Variant::FLOAT, "offset", PROPERTY_HINT_RANGE, "-20,50,0.01,or_less,or_greater,suffix:m"))
	PM_BIND(zone, PropertyInfo(Variant::STRING, "zone"))
	PM_BIND(filters, PropertyInfo(Variant::ARRAY, "filters", PROPERTY_HINT_TYPE_STRING, String::num_int64(Variant::OBJECT) + "/" + String::num_int64(PROPERTY_HINT_RESOURCE_TYPE) + ":ScatterPathFilter"))
	PM_BIND(at_crossings, PropertyInfo(Variant::INT, "at_crossings", PROPERTY_HINT_ENUM, "Continue,Break"))
	PM_BIND(crossing_margin, PropertyInfo(Variant::FLOAT, "crossing_margin", PROPERTY_HINT_RANGE, "-5,10,0.05,or_less,or_greater,suffix:m"))
	PM_BIND(height_offset, PropertyInfo(Variant::FLOAT, "height_offset", PROPERTY_HINT_RANGE, "-5,5,0.01,or_less,or_greater,suffix:m"))
	PM_BIND(flip, PropertyInfo(Variant::BOOL, "flip"))
	ADD_GROUP("Modules", "");
	PM_BIND(forward_axis, PropertyInfo(Variant::INT, "forward_axis", PROPERTY_HINT_ENUM, "Automatic,X,Z"))
	PM_BIND(mesh_scale, PropertyInfo(Variant::FLOAT, "mesh_scale", PROPERTY_HINT_RANGE, "0.05,10,0.01,or_greater,suffix:x"))
	PM_BIND(module_length, PropertyInfo(Variant::FLOAT, "module_length", PROPERTY_HINT_RANGE, "0,50,0.05,or_greater,suffix:m"))
	PM_BIND(overlap, PropertyInfo(Variant::FLOAT, "overlap", PROPERTY_HINT_RANGE, "0,5,0.001,or_greater,suffix:m"))
	PM_BIND(scalable, PropertyInfo(Variant::BOOL, "scalable"))
	PM_BIND(modules, PropertyInfo(Variant::ARRAY, "modules", PROPERTY_HINT_TYPE_STRING, String::num_int64(Variant::OBJECT) + "/" + String::num_int64(PROPERTY_HINT_RESOURCE_TYPE) + ":ScatterPathModule"))
	PM_BIND(corner_angle, PropertyInfo(Variant::FLOAT, "corner_angle", PROPERTY_HINT_RANGE, "10,120,1,suffix:deg"))
	ADD_GROUP("Ground", "");
	PM_BIND(ground_mode, PropertyInfo(Variant::INT, "ground_mode", PROPERTY_HINT_ENUM, "Conform to Terrain,Level Modules,Path Height"))
	PM_BIND(smoothing, PropertyInfo(Variant::FLOAT, "smoothing", PROPERTY_HINT_RANGE, "0,50,0.1,or_greater,suffix:m"))
	ADD_GROUP("Rendering and Collision", "");
	PM_BIND(cast_shadows, PropertyInfo(Variant::BOOL, "cast_shadows"))
	PM_BIND(view_distance, PropertyInfo(Variant::FLOAT, "view_distance", PROPERTY_HINT_RANGE, "0,2000,1,or_greater,suffix:m"))
	PM_BIND(collision, PropertyInfo(Variant::BOOL, "collision"))
	PM_BIND(collision_layer, PropertyInfo(Variant::INT, "collision_layer", PROPERTY_HINT_LAYERS_3D_PHYSICS))
	// renamed: old scenes still set these
	auto old_name = [](Variant::Type p_type, const char *p_old, const char *p_set, const char *p_get) {
		ADD_PROPERTY(PropertyInfo(p_type, p_old, PROPERTY_HINT_NONE, "", PROPERTY_USAGE_NONE), p_set, p_get);
	};
	old_name(Variant::ARRAY, "pieces", "set_modules", "get_modules");
	old_name(Variant::ARRAY, "stretches", "set_filters", "get_filters");
	old_name(Variant::INT, "crossings", "set_at_crossings", "get_at_crossings");
	old_name(Variant::INT, "length_axis", "set_forward_axis", "get_forward_axis");
	old_name(Variant::FLOAT, "piece_length", "set_module_length", "get_module_length");
	old_name(Variant::BOOL, "stretch_to_fit", "set_scalable", "get_scalable");
}

void ScatterPathMeshData::_bind_methods() {
	ClassDB::bind_method(D_METHOD("set_chunks", "value"), &ScatterPathMeshData::set_chunks);
	ClassDB::bind_method(D_METHOD("get_chunks"), &ScatterPathMeshData::get_chunks);
	ADD_PROPERTY(PropertyInfo(Variant::ARRAY, "chunks", PROPERTY_HINT_NONE, "", PROPERTY_USAGE_STORAGE), "set_chunks", "get_chunks");
	ClassDB::bind_method(D_METHOD("set_signature", "value"), &ScatterPathMeshData::set_signature);
	ClassDB::bind_method(D_METHOD("get_signature"), &ScatterPathMeshData::get_signature);
	ADD_PROPERTY(PropertyInfo(Variant::INT, "signature", PROPERTY_HINT_NONE, "", PROPERTY_USAGE_STORAGE), "set_signature", "get_signature");
}

// ------------------------------------------------------------------ the path's side
void TerrainPath::set_path_meshes(const Array &v) {
	const Callable cb = callable_mp(this, &TerrainPath::queue_path_meshes);
	for (int i = 0; i < path_meshes.size(); i++) {
		Ref<ScatterPathMesh> r = path_meshes[i];
		if (r.is_valid() && r->is_connected("changed", cb)) r->disconnect("changed", cb);
	}
	path_meshes = v;
	for (int i = 0; i < path_meshes.size(); i++) {
		Ref<ScatterPathMesh> r = path_meshes[i];
		if (r.is_valid()) r->set_owner((int64_t)get_instance_id());
		if (r.is_valid() && !r->is_connected("changed", cb)) r->connect("changed", cb);
	}
	queue_path_meshes();
}

// Whether the path's width does anything to look at. Not on a path that is just a fence on its centre line.
bool TerrainPath::shows_edges() const {
	if (carve || mesh_type != 0 || path_mode == 1 || !center_textures.is_empty() || !shoulder_textures.is_empty() || !side_textures.is_empty() || uses_wetness() || get_profile().is_valid()) return true;
	bool centred = false;
	for (int i = 0; i < path_meshes.size(); i++) {
		const Ref<ScatterPathMesh> r = path_meshes[i];
		if (r.is_null() || !r->get_enabled()) continue;
		if (r->get_sides() != 3) return true;
		centred = true;
	}
	return !centred;
}

// ---- the points filters name: kept on the same points when one is added or deleted
PackedInt32Array TerrainPath::get_stretch_points() const {
	PackedInt32Array o;
	for (const Ref<ScatterPathFilter> &s : all_filters()) {
		if (s->get_filter_type() != ScatterPathFilter::TYPE_POINT_RANGE) continue;
		o.push_back(s->get_from_point());
		o.push_back(s->get_to_point());
	}
	return o;
}

void TerrainPath::set_stretch_points(const PackedInt32Array &v) {
	if (v == get_stretch_points() || v.size() != get_stretch_points().size()) return; // (other filters by now)
	int at = 0;
	for (const Ref<ScatterPathFilter> &s : all_filters()) {
		if (s->get_filter_type() != ScatterPathFilter::TYPE_POINT_RANGE) continue;
		if (s->get_from_point() != v[at]) s->set_from_point(v[at]);
		if (s->get_to_point() != v[at + 1]) s->set_to_point(v[at + 1]);
		at += 2;
	}
}

PackedInt32Array TerrainPath::moved_stretch_points(PackedInt32Array p_points, int p_index, bool p_added) {
	const int at = p_index + 1; // (they count from 1)
	for (int i = 0; i < p_points.size(); i++) {
		const int q = p_points[i];
		if (p_added) p_points.set(i, q >= at ? q + 1 : q);
		else if (q > at || (q == at && (i & 1))) p_points.set(i, std::max(1, q - 1)); // its end goes back to the point before, its start on to the next
	}
	return p_points;
}

bool TerrainPath::opens_at_crossings() const {
	if (!get_enabled()) return false;
	for (const Ref<ScatterPathFilter> &s : all_filters())
		if (s->needs_others()) return true;
	for (int i = 0; i < path_meshes.size(); i++) {
		const Ref<ScatterPathMesh> r = path_meshes[i];
		if (r.is_valid() && r->get_enabled() && r->get_at_crossings() == 1) return true;
	}
	return false;
}

// Built once in the next frame, however many settings changed. No re-scatter: they don't touch the terrain.
void TerrainPath::queue_path_meshes() {
	if (path_meshes_queued || !is_inside_tree() || !is_node_ready() || !Engine::get_singleton()->is_editor_hint()) return;
	path_meshes_queued = true;
	update_gizmos(); // shows_edges() may have changed
}

// While the path or one of its meshes' settings is dragged: the finished meshes when they are cheap to build, a quick
// version when not. tick_path_meshes puts the finished ones in its place once the changes stop.
void TerrainPath::update_moving_path_meshes() {
	if (path_mesh_full_ms >= 0.0 && path_mesh_full_ms < 12.0) rebuild_path_meshes();
	else preview_path_meshes();
}

void TerrainPath::tick_path_meshes() {
	if (!path_meshes_queued && !path_mesh_quick) return;
	const uint64_t now = Time::get_singleton()->get_ticks_usec();
	if (path_meshes_queued) { // at most a quarter of the time, so a dragged slider stays smooth
		if (now - path_mesh_built_usec >= (uint64_t)(path_mesh_ms * 3000.0)) update_moving_path_meshes();
		return;
	}
	if (now - path_mesh_built_usec < 400000 || Input::get_singleton()->is_mouse_button_pressed(MOUSE_BUTTON_LEFT)) return;
	const TerrainScatter *ts = get_scatter();
	if (ts && ts->is_busy()) return; // the ground under them is being written
	rebuild_path_meshes();
}

void TerrainPath::set_path_mesh_data(const Ref<ScatterPathMeshData> &v) {
	path_mesh_data = v;
	if (is_node_ready()) show_path_meshes();
}

void TerrainPath::free_path_meshes() {
	RenderingServer *rs = RenderingServer::get_singleton();
	PhysicsServer3D *ps = PhysicsServer3D::get_singleton();
	for (const PathMeshShown &s : path_meshes_shown) {
		if (rs && s.instance.is_valid()) rs->free_rid(s.instance);
		if (ps && s.body.is_valid()) ps->free_rid(s.body);
		if (ps && s.shape.is_valid()) ps->free_rid(s.shape);
	}
	path_meshes_shown.clear();
}

void TerrainPath::update_path_mesh_visibility() {
	RenderingServer *rs = RenderingServer::get_singleton();
	if (!rs || !is_inside_tree()) return;
	const bool on = is_visible_in_tree();
	for (const PathMeshShown &s : path_meshes_shown) rs->instance_set_visible(s.instance, on);
}

// Draws what is built, with the rules' materials and settings as they are now; in a game it also gets its collision.
void TerrainPath::show_path_meshes() {
	free_path_meshes();
	RenderingServer *rs = RenderingServer::get_singleton();
	if (!rs || !is_inside_tree() || !get_enabled() || path_mesh_data.is_null()) return;
	const Ref<World3D> world = get_world_3d();
	if (world.is_null()) return;
	const bool game = !Engine::get_singleton()->is_editor_hint();
	std::unordered_map<int64_t, std::vector<Ref<Material>>> materials; // per rule and source
	const Array chunks = path_mesh_data->get_chunks();
	for (int i = 0; i < chunks.size(); i++) {
		const Dictionary c = chunks[i];
		const Ref<ArrayMesh> m = c.get("mesh", Variant());
		const int ri = c.get("rule", -1);
		if (m.is_null() || ri < 0 || ri >= path_meshes.size()) continue;
		const Ref<ScatterPathMesh> r = path_meshes[ri];
		if (r.is_null() || !r->get_enabled()) continue;
		const Transform3D xf(Basis(), c.get("origin", Vector3()));
		PathMeshShown s;
		s.instance = rs->instance_create2(m->get_rid(), world->get_scenario());
		rs->instance_set_transform(s.instance, xf);
		rs->instance_attach_object_instance_id(s.instance, get_instance_id()); // clicking it selects the path
		rs->instance_geometry_set_cast_shadows_setting(s.instance, r->get_cast_shadows() ? RenderingServer::SHADOW_CASTING_SETTING_ON : RenderingServer::SHADOW_CASTING_SETTING_OFF);
		if (r->get_view_distance() > 0.f) rs->instance_geometry_set_visibility_range(s.instance, 0.f, r->get_view_distance(), 0.f, 0.f, RenderingServer::VISIBILITY_RANGE_FADE_DISABLED);
		const PackedInt32Array from = c.get("surfaces", PackedInt32Array());
		for (int k = 0; k < m->get_surface_count() && k < from.size(); k++) {
			Ref<Material> mat = r->get_material();
			if (mat.is_null()) {
				const int source = from[k] / ScatterPathMesh::SOURCE_STEP, surface = from[k] % ScatterPathMesh::SOURCE_STEP;
				const auto f = materials.try_emplace(((int64_t)ri << 32) | source);
				if (f.second) f.first->second = r->source_materials(source);
				if (surface < (int)f.first->second.size()) mat = f.first->second[surface];
			}
			if (mat.is_valid()) {
				rs->instance_set_surface_override_material(s.instance, k, mat->get_rid());
				s.materials.push_back(mat); // kept alive while it is drawn
			}
		}
		if (game && r->get_collision()) {
			PhysicsServer3D *ps = PhysicsServer3D::get_singleton();
			const PackedVector3Array faces = m->get_faces();
			if (ps && !faces.is_empty()) {
				Dictionary d;
				d["faces"] = faces;
				d["backface_collision"] = false;
				s.shape = ps->concave_polygon_shape_create();
				ps->shape_set_data(s.shape, d);
				s.body = ps->body_create();
				ps->body_set_mode(s.body, PhysicsServer3D::BODY_MODE_STATIC);
				ps->body_add_shape(s.body, s.shape);
				ps->body_set_collision_layer(s.body, (uint32_t)r->get_collision_layer());
				ps->body_set_collision_mask(s.body, 0); // it never moves
				ps->body_set_state(s.body, PhysicsServer3D::BODY_STATE_TRANSFORM, xf);
				ps->body_attach_object_instance_id(s.body, get_instance_id());
				ps->body_set_space(s.body, world->get_space());
			}
		}
		path_meshes_shown.push_back(s);
	}
	update_path_mesh_visibility();
}

void TerrainPath::preview_path_meshes() {
	if (path_meshes.is_empty() || !get_enabled()) return;
	quick_path_meshes = true;
	rebuild_path_meshes();
	quick_path_meshes = false;
}

// What the worker threads share while the meshes are built: every part (about 32 m of one rule on one side) is bent on its own.
struct PathMeshJob {
	struct Strip {
		int rule = 0;
		struct Mold { // one mesh of the row
			std::vector<PathMeshSource::Surface> src; // x along, z to the right; the indices as stored (SOURCE_STEP)
			sc::bent::Piece piece; // what its modules have in common
			bool keep = false; // placed as it is, not bent
			bool used = false;
		};
		struct Spot {
			int mold;
			double from, length;
			bool corner;
			float y; // Level modules and those that keep their shape: the height it stands at
		};
		sc::bent::Line line;
		std::vector<Mold> molds;
		std::vector<Spot> spots;
	};
	struct Part {
		std::shared_ptr<const Strip> strip;
		int first = 0, last = 0; // modules
		Vector3 origin;
		std::vector<Array> arrays; // per surface
		PackedInt32Array surfaces;
		Ref<ImporterMesh> lod_mesh; // the same surfaces with LODs (null: too few triangles, or a preview)
		int64_t triangles = 0;
	};
	std::vector<Part> parts;
	bool lods = true;
};

void TerrainPath::run_path_mesh_part(int p_index) {
	using namespace sc::bent;
	PathMeshJob::Part &part = path_mesh_job->parts[(size_t)p_index];
	const PathMeshJob::Strip &S = *part.strip;
	const double start = S.spots[(size_t)part.first].from, stop = S.spots[(size_t)part.last - 1].from + S.spots[(size_t)part.last - 1].length;
	const int g = S.line.segment_at(0.5 * (start + stop));
	part.origin = Vector3(std::round(S.line.p[g].x), std::round(S.line.p[g].y), std::round(S.line.p[g].z)); // whole metres: exact
	auto on_line = [&](double p_s) {
		const int i = S.line.segment_at(p_s);
		const Line::Seg &e = S.line.seg[i];
		return Vector2((float)(S.line.p[i].x - part.origin.x + e.fx * (p_s - S.line.s[i])), (float)(S.line.p[i].z - part.origin.z + e.fz * (p_s - S.line.s[i])));
	};
	std::vector<std::pair<const PathMeshSource::Surface *, int>> todo;
	for (size_t m = 0; m < S.molds.size(); m++)
		for (const PathMeshSource::Surface &sf : S.molds[m].src) todo.push_back({ &sf, (int)m });
	for (const auto &t : todo) {
		const PathMeshSource::Surface &sf = *t.first;
		const PathMeshJob::Strip::Mold &mold = S.molds[(size_t)t.second];
		Surf o;
		o.stride = sf.s.stride;
		for (int p = part.first; p < part.last; p++) {
			const PathMeshJob::Strip::Spot &at = S.spots[(size_t)p];
			if (at.mold != t.second) continue;
			Piece c = mold.piece;
			c.from = at.from;
			c.length = at.length;
			c.ox = part.origin.x;
			c.oy = part.origin.y;
			c.oz = part.origin.z;
			c.y = at.y;
			if (!mold.keep) {
				bend(sf.s, S.line, c, o);
				continue;
			}
			// as it is: on the straight line between its ends; on a corner, on the corner itself and facing half way
			const Vector2 a = on_line(at.from), b = on_line(at.from + at.length);
			const Vector2 mid = at.corner ? on_line(at.from + 0.5 * at.length) : 0.5f * (a + b);
			Vector2 dir = b - a;
			if (dir.length() < 1e-4f) dir = Vector2((float)S.line.seg[g].fx, (float)S.line.seg[g].fz);
			dir = dir.normalized();
			c.ox = c.oz = 0.0; // (on_line is around the origin already)
			place(sf.s, c, mid.x, mid.y, dir.x, dir.y, o);
		}
		const int vc = o.count();
		if (o.idx.empty()) continue;
		Array a;
		a.resize(Mesh::ARRAY_MAX);
		auto vec3 = [vc](const std::vector<float> &v) {
			PackedVector3Array r;
			r.resize(vc);
			Vector3 *w = r.ptrw();
			for (int i = 0; i < vc; i++) w[i] = Vector3(v[(size_t)i * 3], v[(size_t)i * 3 + 1], v[(size_t)i * 3 + 2]);
			return r;
		};
		auto vec2 = [&](int p_at) {
			PackedVector2Array r;
			r.resize(vc);
			Vector2 *w = r.ptrw();
			for (int i = 0; i < vc; i++) w[i] = Vector2(o.extra[(size_t)i * 8 + p_at], o.extra[(size_t)i * 8 + p_at + 1]);
			return r;
		};
		a[Mesh::ARRAY_VERTEX] = vec3(o.pos);
		if (!o.nrm.empty()) a[Mesh::ARRAY_NORMAL] = vec3(o.nrm);
		if (!o.tan.empty()) {
			PackedFloat32Array t;
			t.resize((int64_t)o.tan.size());
			std::memcpy(t.ptrw(), o.tan.data(), o.tan.size() * sizeof(float));
			a[Mesh::ARRAY_TANGENT] = t;
		}
		if (sf.color) {
			PackedColorArray c;
			c.resize(vc);
			Color *w = c.ptrw();
			for (int i = 0; i < vc; i++) w[i] = Color(o.extra[(size_t)i * 8], o.extra[(size_t)i * 8 + 1], o.extra[(size_t)i * 8 + 2], o.extra[(size_t)i * 8 + 3]);
			a[Mesh::ARRAY_COLOR] = c;
		}
		if (sf.uv) a[Mesh::ARRAY_TEX_UV] = vec2(4);
		if (sf.uv2) a[Mesh::ARRAY_TEX_UV2] = vec2(6);
		PackedInt32Array ix;
		ix.resize((int64_t)o.idx.size());
		std::memcpy(ix.ptrw(), o.idx.data(), o.idx.size() * sizeof(int));
		a[Mesh::ARRAY_INDEX] = ix;
		part.arrays.push_back(a);
		part.surfaces.push_back(sf.index);
		part.triangles += (int64_t)o.idx.size() / 3;
	}
	if (path_mesh_job->lods && part.triangles >= 1000) { // (fewer: not worth it)
		part.lod_mesh.instantiate();
		for (const Array &a : part.arrays) part.lod_mesh->add_surface(Mesh::PRIMITIVE_TRIANGLES, a);
		part.lod_mesh->generate_lods(25.f, 60.f, Array()); // as for the scatter's meshes
	}
}

// Builds path_mesh_data from the terrain as it is now. Nothing to do when the path, the ground under the meshes and the
// settings are what it was built from.
void TerrainPath::rebuild_path_meshes() {
	path_meshes_queued = false;
	if (!is_inside_tree()) return;
	using namespace sc::bent;
	const uint64_t t0 = Time::get_singleton()->get_ticks_usec();
	TerrainScatter *ts = get_scatter();

	struct Source { // one mesh of a rule
		int id; // 0 the rule's mesh, 1.. its modules
		int role, repeat;
		bool keep, along_z;
		float length; // m, 0 = the mesh's own
		bool fixed; // Keep its shape: not even made longer
		float over; // m of its end under the next module
		std::shared_ptr<const PathMeshSource> src;
		PathMeshSlot *slot;
		ScatterPathModule *piece; // null: the rule's mesh
		bool ruled; // only where its filters hold
	};
	std::vector<std::unique_ptr<std::vector<Source>>> rule_sources;
	struct Strip { // one rule on one side
		int rule;
		ScatterPathMesh *r;
		const std::vector<Source> *sources;
		bool reversed; // the line runs against the path
		std::vector<Pt> line;
		std::vector<Gap> gaps; // where roads and rivers cross it, along the line
		std::vector<sc::zone::Spans> where; // per source: the parts of the centre line its filters hold on
		sc::zone::Spans wanted; // ... and the row itself is wanted on
	};
	std::vector<Strip> strips;
	PathZones zones_now(*this);
	auto ground = [&](double x, double z) { return zones_now.ground(x, z); };
	Hasher h;
	h.add((int32_t)1); // version of the build: raise it when the same input gives another mesh
	const int n = get_enabled() && !path_meshes.is_empty() ? zones_now.n : 0;
	const std::vector<float> &ws = zones_now.widths;
	const bool loop = zones_now.loop;
	std::vector<Band> bands; // the roads and rivers near this path
	bool opens = false;
	for (int i = 0; i < path_meshes.size() && n >= 2; i++) {
		const Ref<ScatterPathMesh> r = path_meshes[i];
		opens = opens || (r.is_valid() && r->get_enabled() && r->get_at_crossings() == 1);
	}
	if (opens)
		for (const PathZones::Other &o : zones_now.others()) bands.push_back(o.band);
	for (int i = 0; i < path_meshes.size() && n >= 2; i++) {
		Ref<ScatterPathMesh> r = path_meshes[i];
		if (r.is_null()) continue;
		if (!r->get_enabled()) continue;
		auto sources = std::make_unique<std::vector<Source>>();
		auto add_source = [&](int p_id, PathMeshSlot &p_slot, int p_role, int p_repeat, bool p_keep, int p_axis, float p_length, bool p_fixed, float p_over, ScatterPathModule *p_piece) {
			const std::shared_ptr<const PathMeshSource> src = p_slot.get_source();
			if (!src) return;
			const bool along_z = p_axis == 2 || (p_axis == 0 && src->hi[2] - src->lo[2] > src->hi[0] - src->lo[0]);
			const int ax = along_z ? 2 : 0;
			if (src->hi[ax] - src->lo[ax] < 0.005f) {
				UtilityFunctions::push_warning(String("TerrainPath '") + String(get_name()) + "': the mesh '" + p_slot.label() + "' in path_meshes[" + String::num_int64(i) + "] is flat along its length axis; choose another forward_axis.");
				return;
			}
			sources->push_back({ p_id, p_role, p_repeat, p_keep, along_z, p_length, p_fixed, std::max(0.f, p_over), src, &p_slot, p_piece, p_piece && p_piece->has_filters() });
		};
		const Array pcs = r->get_modules();
		if (!r->has_filler()) add_source(0, r->slot, ScatterPathModule::TYPE_SEGMENT, 1, false, r->get_forward_axis(), r->get_module_length(), false, r->get_overlap(), nullptr);
		for (int q = 0; q < pcs.size(); q++) {
			const Ref<ScatterPathModule> p = pcs[q];
			if (p.is_valid()) add_source(q + 1, p->slot, p->get_type(), std::max(1, p->get_repeat()), p->keeps_shape(), p->get_forward_axis(), p->get_length(), p->get_deformation() == ScatterPathModule::DEFORM_RIGID, p->get_overlap(), p.ptr());
		}
		if (sources->empty()) continue;
		const bool plain = pcs.is_empty(); // the mesh alone
		const bool corners = r->has_corners();
		bool fills = false, ruled = false, spotted = false; // has segments without filters, with filters; modules on their own
		for (const Source &q : *sources) {
			fills = fills || (q.role == ScatterPathModule::TYPE_SEGMENT && !q.ruled);
			ruled = ruled || (q.role == ScatterPathModule::TYPE_SEGMENT && q.ruled);
			spotted = spotted || q.role == ScatterPathModule::TYPE_INSTANCE;
		}
		const int sides = std::min(3, std::max(0, r->get_sides()));
		for (int k = 0; k < 2; k++) {
			const bool left = k == 0;
			if ((sides == 1 && !left) || (sides >= 2 && left)) continue; // (the centre line is done once)
			std::vector<Pt> c = zones_now.line;
			std::vector<float> d((size_t)n, 0.f);
			for (int q = 0; q < n && sides != 3; q++) d[q] = (left ? 1.f : -1.f) * ((r->get_offset_from() == 1 ? 0.f : 0.5f * ws[q]) + r->get_offset());
			bool some = r->has_filters() || !r->get_zone().is_empty();
			const int side = sides == 3 ? 3 : left ? 1 : 2;
			sc::zone::Spans on_row = some ? zones_now.row(*r.ptr(), side) : sc::zone::Spans(), wanted;
			std::vector<sc::zone::Spans> where(sources->size());
			if (ruled || spotted) {
				wanted = some ? sc::zone::normalized(on_row, zones_now.total(), loop) : sc::zone::Spans{ { 0.0, zones_now.total() } };
				sc::zone::Spans any;
				for (size_t q = 0; q < sources->size(); q++) {
					const Source &o = (*sources)[q];
					if (!o.ruled) continue;
					where[q] = zones_now.piece(*o.piece, side);
					if (o.role == ScatterPathModule::TYPE_SEGMENT) any = sc::zone::united(any, where[q], zones_now.total());
				}
				if (ruled && !fills) { // nothing for the rest of the path: the row is only where one of them stands
					on_row = sc::zone::common(wanted, any);
					some = true;
				}
				for (int q = 0; q < n; q++) c[q].cs = zones_now.s[(size_t)q];
			}
			if (some) {
				const std::vector<float> on = stretch_margin(zones_now.s, on_row, loop);
				for (int q = 0; q < n; q++) c[q].on = on[q];
			}
			if (loop) seam_on_straight(c, d, 2.0);
			if (corners) sharpen_corners(c, d, Math::deg_to_rad(std::max(5.f, r->get_corner_angle())), 0.75);
			std::vector<Pt> line = densify(offset_line(c, d), 0.25); // the ground is sampled at each: it may crease within a metre
			if (line.size() < 2) continue;
			// the mesh's +Z side faces right of the way it runs: toward the path on both sides
			const bool reversed = (sides == 2 || (sides == 0 && !left)) != r->get_flip();
			if (reversed) std::reverse(line.begin(), line.end());
			if (r->get_ground_mode() != ScatterPathMesh::GROUND_PATH) {
				std::vector<uint8_t> has(line.size(), 0);
				for (size_t q = 0; q < line.size(); q++) {
					const float g = ground(line[q].x, line[q].z);
					if ((has[q] = std::isfinite(g))) line[q].y = g;
				}
				// over a hole in the terrain: straight on from one side to the other
				for (size_t q = 0; q < line.size();) {
					if (has[q]) {
						q++;
						continue;
					}
					size_t e = q;
					while (e < line.size() && !has[e]) e++;
					if (q == 0 && e == line.size()) break; // no ground at all: the path's height
					const float a = q > 0 ? line[q - 1].y : line[e].y, b = e < line.size() ? line[e].y : a;
					for (size_t w = q; w < e; w++) line[w].y = a + (b - a) * (float)(w - q + 1) / (float)(e - q + 1);
					q = e;
				}
				if (r->get_ground_mode() == ScatterPathMesh::GROUND_FOLLOW) smooth_heights(line, r->get_smoothing(), loop);
			}
			std::vector<Gap> gaps;
			if (r->get_at_crossings() == 1) gaps = find_gaps(line, bands, r->get_crossing_margin(), loop);
			if (r->get_ground_mode() == ScatterPathMesh::GROUND_PATH && !gaps.empty()) { // a pipe or rail well above the road runs on over it
				const std::vector<double> at = arc(line);
				gaps.erase(std::remove_if(gaps.begin(), gaps.end(), [&](const Gap &g) {
					const double mid = std::fmod(0.5 * (g.from + g.to), at.back() + 1e-9);
					const Pt &q = line[std::min(line.size() - 1, (size_t)(std::lower_bound(at.begin(), at.end(), mid) - at.begin()))];
					return q.y - ground(q.x, q.z) > 2.f;
				}), gaps.end());
			}
			if (some) {
				const std::vector<Gap> off = off_gaps(line, loop);
				gaps.insert(gaps.end(), off.begin(), off.end());
				merge_gaps(gaps, arc(line).back(), loop, 0.3); // (a row shorter than that is left out)
			}
			h.add((int32_t)i);
			h.add((int32_t)r->get_ground_mode());
			if (plain) h.add((int32_t)(*sources)[0].along_z);
			h.add((int32_t)r->get_scalable());
			for (float f : { r->get_height_offset(), r->get_mesh_scale(), r->get_module_length() }) h.add(f);
			for (const Source &q : *sources) {
				if (!plain) {
					for (int v : { q.id, q.role, q.repeat, (int)q.keep, (int)q.along_z }) h.add((int32_t)v);
					h.add(q.length);
					if (q.role == ScatterPathModule::TYPE_GATE) h.add((int32_t)q.fixed);
				}
				if (q.over > 0.f) {
					h.add((int32_t)-4);
					h.add(q.over);
				}
				h.add(q.src->lo);
				h.add(q.src->hi);
				h.add(q.src->vertices);
				h.add(q.src->content);
				if (q.role == ScatterPathModule::TYPE_INSTANCE) {
					for (int v : { -5, q.piece->get_placement(), (int)q.fixed }) h.add((int32_t)v);
					for (float f : { q.piece->get_spacing(), q.piece->get_yaw_offset(), r->get_at_crossings() == 1 ? r->get_crossing_margin() : -1e6f }) h.add(f);
				}
			}
			if (ruled || spotted) {
				h.add((int32_t)-6);
				for (const sc::zone::Spans &v : where) {
					h.add((int32_t)v.size());
					for (const sc::bent::Span &q : v) {
						h.add((float)q.from);
						h.add((float)q.to);
					}
				}
				for (const sc::bent::Span &q : wanted) {
					h.add((float)q.from);
					h.add((float)q.to);
				}
			}
			if (!plain || !r->get_scalable()) h.add((int32_t)reversed);
			for (const Pt &q : line) {
				h.add((float)q.x);
				h.add((float)q.z);
				h.add(q.y);
				if (q.corner) h.add((int32_t)-1);
			}
			if (loop) h.add((int32_t)-2);
			for (const Gap &g : gaps) {
				h.add((float)g.from);
				h.add((float)g.to);
				if (!g.gate) h.add((int32_t)-3);
			}
			strips.push_back({ i, r.ptr(), sources.get(), reversed, std::move(line), std::move(gaps), std::move(where), std::move(wanted) });
		}
		rule_sources.push_back(std::move(sources));
	}
	const int64_t sig = (int64_t)h.h;
	const bool same = path_mesh_data.is_valid() && path_mesh_data->get_signature() == sig;
	if (same || (quick_path_meshes && path_mesh_quick == sig && path_mesh_data.is_valid())) {
		if (same) path_mesh_quick = 0;
		else path_mesh_built_usec = Time::get_singleton()->get_ticks_usec(); // (still being changed)
		show_path_meshes(); // (a material, shadows, ... may have changed)
		return;
	}

	PathMeshJob job;
	job.lods = !quick_path_meshes;
	int pieces = 0;
	for (Strip &S : strips) {
		const float scale = std::max(0.01f, S.r->get_mesh_scale());
		const bool level = S.r->get_ground_mode() == ScatterPathMesh::GROUND_LEVEL, stretch = S.r->get_scalable();
		float reach = 0.f;
		for (const Source &q : *S.sources) {
			const int cr = q.along_z ? 0 : 2;
			reach = std::max(reach, std::max(std::fabs(q.src->lo[cr]), std::fabs(q.src->hi[cr])) * scale);
		}
		// which mesh goes where. Molds: every source, and after them the same turned round for the ends of a line that
		// runs against the path (its start module still joins the wall with the same side).
		const int count = (int)S.sources->size();
		Set set;
		for (int q = 0; q < count; q++) {
			const Source &o = (*S.sources)[(size_t)q];
			const int ax = o.along_z ? 2 : 0;
			const Item item{ q, o.length > 0.f ? std::max(0.05, (double)o.length) : (double)(o.src->hi[ax] - o.src->lo[ax]) * scale, o.role == ScatterPathModule::TYPE_SEGMENT && !o.keep, (double)o.over };
			if (o.role == ScatterPathModule::TYPE_GATE) { // as long as its opening, unless it has a length of its own
				if (set.gate.id < 0) set.gate = { q, item.length, !(o.length > 0.f) && !o.fixed };
				continue;
			}
			if (o.role == ScatterPathModule::TYPE_INSTANCE) continue;
			if (o.role == ScatterPathModule::TYPE_SEGMENT && o.ruled) set.ruled.push_back(item);
			else if (o.role == ScatterPathModule::TYPE_SEGMENT) set.middle.insert(set.middle.end(), (size_t)std::min(1000, o.repeat), item);
			Item *slot = o.role == ScatterPathModule::TYPE_JOINT ? &set.between : o.role == ScatterPathModule::TYPE_START ? &set.start : o.role == ScatterPathModule::TYPE_END ? &set.end : o.role == ScatterPathModule::TYPE_CORNER ? &set.corner : nullptr;
			if (slot && slot->id < 0) *slot = item; // (the first of its role)
		}
		for (Item *e : { &set.start, &set.end, &set.corner })
			if (e->id < 0) *e = set.between;
		limit_overlaps(set);
		// laid out in the path's direction, so that start is its first point on both sides. A single stretched mesh fills
		// the line evenly either way and is laid out along the line.
		const bool turned = S.reversed && (count > 1 || (*S.sources)[0].id != 0 || !stretch);
		auto corners_of = [&](const std::vector<Pt> &p_p, const std::vector<double> &p_s) {
			std::vector<double> o;
			for (size_t q = 1; q + 1 < p_p.size(); q++)
				if (p_p[q].corner) o.push_back(turned ? p_s.back() - p_s[q] : p_s[q]);
			if (turned) std::reverse(o.begin(), o.end());
			return o;
		};
		std::vector<Gap> gaps = S.gaps; // in the direction of the layout
		const double measured = arc(S.line).back();
		if (turned) {
			for (Gap &g : gaps) g = { measured - g.to, measured - g.from, g.gate };
			for (Gap &g : gaps)
				if (g.from < 0.0 && loop) g = { g.from + measured, g.to + measured, g.gate };
			std::sort(gaps.begin(), gaps.end(), [](const Gap &a, const Gap &b) { return a.from < b.from; });
		}
		fit_gaps(gaps, set.gate, measured, loop);
		if (loop) { // it begins where a module or an opening does
			const double at = loop_start(gaps, corners_of(S.line, arc(S.line)), set);
			if (at != 0.0) turn_line(S.line, turned ? measured - at : at);
			for (Gap &g : gaps) g = { g.from - at, g.to - at, g.gate };
		}
		auto strip = std::make_shared<PathMeshJob::Strip>();
		strip->rule = S.rule;
		strip->line = make_line(simplify(S.line, 0.02, !level), reach, loop);
		Line &line = strip->line;
		if (!level && reach > 1.f) refine_twist(line, reach, 0.003); // (nothing is laid on a narrow rail or wall)
		const double total = line.length();
		if (!(total > 0.0)) continue;
		for (Gap &g : gaps) g = { g.from * total / measured, g.to * total / measured, g.gate }; // (the reduced line is a hair shorter)
		const std::vector<double> ground_at = arc(S.line);
		const double ratio = ground_at.back() / total, round = zones_now.total(); // the reduced line is a hair shorter
		if (!set.ruled.empty())
			set.holds = [&](int p_ruled, double p_from, double p_to) { // its filters, at the middle of where it would stand
				double at = 0.5 * (p_from + p_to);
				at = std::min(ground_at.back(), std::max(0.0, (turned ? total - at : at) * ratio));
				const size_t q = std::min(ground_at.size() - 1, std::max<size_t>(1, std::upper_bound(ground_at.begin(), ground_at.end(), at) - ground_at.begin()));
				const double l = ground_at[q] - ground_at[q - 1];
				double cs = S.line[q - 1].cs + (S.line[q].cs - S.line[q - 1].cs) * (l > 0.0 ? (at - ground_at[q - 1]) / l : 0.0);
				if (loop) cs -= round * std::floor(cs / round);
				return sc::zone::holds(S.where[(size_t)set.ruled[(size_t)p_ruled].id], cs);
			};
		std::vector<Placed> row = layout_open(total, corners_of(line.p, line.s), gaps, set, stretch, loop);
		if (turned) {
			for (Placed &q : row) q.from = total - q.from - q.length;
			std::reverse(row.begin(), row.end());
		}
		struct Alone { // a Instance module: on the line, and which way round
			int id;
			double from, length;
			int turn; // whole degrees
		};
		std::vector<Alone> alone;
		for (int q = 0; q < count; q++) {
			const Source &o = (*S.sources)[(size_t)q];
			if (o.role != ScatterPathModule::TYPE_INSTANCE) continue;
			const sc::zone::Spans parts = sc::zone::rejoined(o.ruled ? sc::zone::common(S.wanted, S.where[(size_t)q]) : S.wanted, round, loop);
			for (const sc::bent::Span &v : parts)
				for (const SpotAt &w : spots(v.from, v.to, o.piece->get_placement(), o.piece->get_spacing(), stretch, loop && v.to - v.from >= round - 1e-6)) {
					double at = -1.0;
					for (int k = loop ? -1 : 0; k <= (loop ? 1 : 0) && at < 0.0; k++) at = find_cs(S.line, ground_at, w.at + k * round);
					if (at < 0.0) continue; // (on the inside of a hairpin: cut off)
					if (S.r->get_at_crossings() == 1 && !bands.empty()) { // not on the crossing road
						double x, z, fx, fz;
						sc::zone::line_at(S.line, ground_at, at, x, z, fx, fz);
						if (band_distance(bands, x, z) < S.r->get_crossing_margin()) continue;
					}
					// on the centre line the one at the end is turned round: it faces those who come from there
					int turn = (int)std::lround(o.piece->get_yaw_offset()) + (w.end && S.r->get_sides() == 3 ? 180 : 0);
					turn = ((turn % 360) + 360) % 360;
					alone.push_back({ q, at / ratio, 0.0, turn });
				}
		}
		if (row.empty() && alone.empty()) continue;
		if (loop && !row.empty()) { // a module that overlaps the first one lies across the seam
			if (row[0].from < -1e-6) {
				row[0].from += total;
				std::rotate(row.begin(), row.begin() + 1, row.end());
			}
			const double end = row.back().from + row.back().length;
			if (end > total + 1e-6) wrap_line(line, end - total);
		}
		double vertices = 0.0;
		for (const Placed &q : row) vertices += (double)(*S.sources)[(size_t)q.id].src->vertices;
		for (const Alone &q : alone) vertices += (double)(*S.sources)[(size_t)q.id].src->vertices;
		if (vertices > 6e6) {
			UtilityFunctions::push_warning(String("TerrainPath '") + String(get_name()) + "': path_meshes[" + String::num_int64(S.rule) + "] would need " + String::num_int64((int64_t)(row.size() + alone.size())) +
					" modules with " + String::num_int64((int64_t)(vertices / 1e6)) + " million vertices: too many, so it is not built. Use simpler meshes or longer modules.");
			continue;
		}
		const bool simple = quick_path_meshes && vertices > 40000.0;
		auto height_at = [&](double p_s) {
			const double at = std::min(ground_at.back(), std::max(0.0, p_s * ratio));
			const size_t q = std::min(ground_at.size() - 1, std::max<size_t>(1, std::upper_bound(ground_at.begin(), ground_at.end(), at) - ground_at.begin()));
			const double l = ground_at[q] - ground_at[q - 1];
			return (float)(S.line[q - 1].y + (S.line[q].y - S.line[q - 1].y) * (l > 0.0 ? (at - ground_at[q - 1]) / l : 0.0));
		};
		auto lowest = [&](double p_from, double p_to, double p_margin) { // (the line has a point at least every 0.25 m)
			float y = p_margin > 0.0 ? INFINITY : std::min(height_at(p_from), height_at(p_to));
			const double a = p_from * ratio - p_margin, b = p_to * ratio + p_margin;
			for (size_t q = std::lower_bound(ground_at.begin(), ground_at.end(), a) - ground_at.begin(); q < ground_at.size() && ground_at[q] <= b; q++) y = std::min(y, S.line[q].y);
			return y;
		};
		// one mesh of the row, in the module's axes (x along, z to the right); p_turn: whole degrees round the upright axis
		auto make_mold = [&](PathMeshJob::Strip &r_strip, int p_mold, const Source &o, bool p_mirror, int p_turn) {
			PathMeshJob::Strip::Mold &m = r_strip.molds[(size_t)p_mold];
			if (m.used) return;
			m.used = true;
			m.keep = o.keep;
			const int ax = o.along_z ? 2 : 0;
			m.piece.x0 = o.src->lo[ax];
			m.piece.size = o.src->hi[ax] - o.src->lo[ax];
			m.piece.scale = scale;
			m.piece.lift = S.r->get_height_offset();
			m.piece.level = level;
			for (const PathMeshSource::Surface &f : (simple ? o.slot->get_quick_source() : o.src)->surfaces) {
				PathMeshSource::Surface t = f;
				t.index = o.id * ScatterPathMesh::SOURCE_STEP + std::min(f.index, ScatterPathMesh::SOURCE_STEP - 1);
				if (o.along_z) { // a quarter turn: z becomes along, -x right
					auto turn = [](std::vector<float> &v, int p_stride) {
						for (size_t i = 0; i + 2 < v.size(); i += p_stride) {
							const float x = v[i];
							v[i] = v[i + 2];
							v[i + 2] = -x;
						}
					};
					turn(t.s.pos, 3);
					turn(t.s.nrm, 3);
					turn(t.s.tan, 4);
				}
				if (p_mirror) t.s = mirrored(t.s, o.src->lo[ax], o.src->hi[ax]);
				if (p_turn) t.s = rotated(t.s, Math::deg_to_rad((double)p_turn));
				m.src.push_back(std::move(t));
			}
			if (!p_turn) return;
			float lo = INFINITY, hi = -INFINITY; // it is as long as it is that way round
			for (const PathMeshSource::Surface &t : m.src)
				for (size_t i = 0; i < t.s.pos.size(); i += 3) {
					lo = std::min(lo, t.s.pos[i]);
					hi = std::max(hi, t.s.pos[i]);
				}
			m.piece.x0 = lo;
			m.piece.size = std::max(1e-4f, hi - lo);
		};
		auto cut = [&](const std::shared_ptr<PathMeshJob::Strip> &p_strip) { // parts of about 32 m: culling and LOD work on them
			const std::vector<PathMeshJob::Strip::Spot> &w = p_strip->spots;
			for (int first = 0, i = 0; i < (int)w.size(); i++) {
				if (i + 1 < (int)w.size() && w[(size_t)i].from + w[(size_t)i].length - w[(size_t)first].from < 32.0 - 1e-6) continue;
				PathMeshJob::Part part;
				part.strip = p_strip;
				part.first = first;
				part.last = first = i + 1;
				job.parts.push_back(std::move(part));
			}
		};
		strip->molds.resize((size_t)count * 2);
		for (const Placed &q : row) {
			const bool mirror = turned && (q.role == 2 || q.role == 3);
			const Source &o = (*S.sources)[(size_t)q.id];
			PathMeshJob::Strip::Spot spot{ q.id + (mirror ? count : 0), q.from, q.length, q.role == 4, 0.f };
			if (level) spot.y = lowest(q.from, q.from + q.length, 0.3); // the lowest ground under it: no gap below
			else if (o.keep) spot.y = S.r->get_ground_mode() == ScatterPathMesh::GROUND_PATH ? height_at(q.from + 0.5 * q.length) : lowest(q.from, q.from + q.length, 0.0);
			strip->spots.push_back(spot);
			make_mold(*strip, spot.mold, o, mirror, 0);
		}
		cut(strip);
		if (!alone.empty()) { // in parts of their own
			std::sort(alone.begin(), alone.end(), [](const Alone &a, const Alone &b) { return a.from < b.from; });
			auto extra = std::make_shared<PathMeshJob::Strip>();
			extra->rule = S.rule;
			extra->line = strip->line;
			std::vector<std::pair<int, int>> kinds; // source and turn of every mold
			for (Alone &q : alone) {
				const std::pair<int, int> kind(q.id, q.turn);
				const int mold = (int)(std::find(kinds.begin(), kinds.end(), kind) - kinds.begin());
				const Source &o = (*S.sources)[(size_t)q.id];
				if (mold == (int)kinds.size()) {
					kinds.push_back(kind);
					extra->molds.emplace_back();
					make_mold(*extra, mold, o, false, q.turn);
				}
				const Piece &m = extra->molds[(size_t)mold].piece;
				const int ax = o.along_z ? 2 : 0;
				const double own = (double)(o.src->hi[ax] - o.src->lo[ax]), k = o.length > 0.f ? std::max(0.05, (double)o.length) / own : (double)scale;
				q.length = m.size * k;
				q.from += m.x0 * k; // the mesh's origin stands on the spot
				PathMeshJob::Strip::Spot spot{ mold, q.from, q.length, false, 0.f };
				if (level || o.keep) spot.y = S.r->get_ground_mode() == ScatterPathMesh::GROUND_PATH ? height_at(q.from + 0.5 * q.length) : lowest(q.from, q.from + q.length, 0.0);
				extra->spots.push_back(spot);
			}
			if (loop && extra->spots.back().from + extra->spots.back().length > total + 1e-6 && extra->line.length() <= total + 1e-6) wrap_line(extra->line, extra->spots.back().from + extra->spots.back().length - total);
			cut(extra);
			pieces += (int)alone.size();
		}
		pieces += (int)row.size();
	}
	if (!job.parts.empty()) { // the bending and the LODs, on all cores; the meshes themselves are made here
		path_mesh_job = &job;
		WorkerThreadPool *pool = WorkerThreadPool::get_singleton();
		pool->wait_for_group_task_completion(pool->add_group_task(callable_mp(this, &TerrainPath::run_path_mesh_part), (int)job.parts.size(), -1, true, "TerrainPath meshes"));
		path_mesh_job = nullptr;
	}
	Array chunks;
	int64_t triangles = 0;
	for (const PathMeshJob::Part &part : job.parts) {
		if (part.arrays.empty()) continue;
		Ref<ArrayMesh> am;
		if (part.lod_mesh.is_valid()) am = part.lod_mesh->get_mesh();
		else {
			am.instantiate();
			for (const Array &a : part.arrays) am->add_surface_from_arrays(Mesh::PRIMITIVE_TRIANGLES, a);
		}
		if (am.is_null()) continue;
		Dictionary d;
		d["mesh"] = am;
		d["origin"] = part.origin;
		d["rule"] = part.strip->rule;
		d["surfaces"] = part.surfaces;
		chunks.push_back(d);
		triangles += part.triangles;
	}
	free_path_meshes(); // before the meshes they draw go
	if (chunks.is_empty()) path_mesh_data.unref();
	else {
		path_mesh_data.instantiate();
		path_mesh_data->set_chunks(chunks);
		path_mesh_data->set_signature(quick_path_meshes ? 0 : sig); // the quick ones are built again when the drag is done
	}
	path_mesh_quick = quick_path_meshes && !chunks.is_empty() ? sig : 0;
	path_mesh_stats = Dictionary();
	show_path_meshes();
	path_mesh_built_usec = Time::get_singleton()->get_ticks_usec();
	path_mesh_ms = (path_mesh_built_usec - t0) / 1000.0;
	if (!quick_path_meshes) path_mesh_full_ms = path_mesh_ms;
	path_mesh_stats["quick"] = path_mesh_quick != 0;
	path_mesh_stats["pieces"] = pieces;
	path_mesh_stats["parts"] = chunks.size();
	path_mesh_stats["triangles"] = triangles;
	path_mesh_stats["build_ms"] = path_mesh_ms;
}

// Before the scene is saved: like write_mesh_file, into a file of its own next to the surface mesh's.
void TerrainPath::write_path_mesh_file() {
	if (path_meshes_queued || path_mesh_quick) rebuild_path_meshes(); // saved in the middle of a drag: the finished ones
	TerrainScatter *ts = is_inside_tree() ? get_scatter() : nullptr;
	if (!ts || ts->is_read_only() || ts->get_data_dir().is_empty()) return;
	auto file = [&]() { return get_area_uid().is_empty() ? String() : ts->get_path_mesh_path(String("bent_") + get_area_uid()); };
	if (path_mesh_data.is_null()) { // none any more: its file goes too
		const String own = file();
		if (!own.is_empty() && FileAccess::file_exists(own)) DirAccess::remove_absolute(own);
		path_mesh_written.unref();
		return;
	}
	ensure_area_uid();
	const String path = file(), had = path_mesh_data->get_path();
	if (had == path && path_mesh_written == path_mesh_data && FileAccess::file_exists(path)) return; // unchanged
	if (!had.is_empty() && had != path) { // a duplicated path shares the original's: a copy of our own
		const Ref<ScatterPathMeshData> o = path_mesh_data;
		path_mesh_data.instantiate();
		path_mesh_data->set_chunks(o->get_chunks());
		path_mesh_data->set_signature(o->get_signature());
	}
	DirAccess::make_dir_recursive_absolute(path.get_base_dir());
	if (ResourceSaver::get_singleton()->save(path_mesh_data, path, ResourceSaver::FLAG_COMPRESS) != OK) {
		UtilityFunctions::push_warning(String("TerrainPath '") + String(get_name()) + "': could not write '" + path + "'; the meshes along the path are saved in the scene.");
		return;
	}
	path_mesh_data->take_over_path(path); // the scene now refers to the file
	path_mesh_written = path_mesh_data;
	if (!had.is_empty() && had != path && had.get_file() == path.get_file() && FileAccess::file_exists(had)) DirAccess::remove_absolute(had); // from an older data folder
}
