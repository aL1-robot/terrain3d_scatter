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
#include "terrain_path.h"
#include "terrain_scatter.h"

using namespace godot;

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

// ---- a piece
ScatterPathPiece::ScatterPathPiece() {
	scatter_label_watch(this, callable_mp(this, &ScatterPathPiece::update_label));
	update_label();
}

void ScatterPathPiece::update_label() {
	static const char *ROLES[] = { "Middle", "Between", "Start", "End", "Corner", "Gate" };
	scatter_label_set(this, auto_label, String(ROLES[std::min(5, std::max(0, role))]) + ": " + slot.label());
}

void ScatterPathPiece::_validate_property(PropertyInfo &p_property) const {
	scatter_label_validate(this, auto_label, p_property);
	if (p_property.name == StringName("repeat") && role != ROLE_MIDDLE) p_property.usage = PROPERTY_USAGE_STORAGE;
	if (p_property.name == StringName("overlap") && (role == ROLE_END || role == ROLE_GATE)) p_property.usage = PROPERTY_USAGE_STORAGE; // (nothing follows)
}

// ---- a stretch
ScatterPathStretch::ScatterPathStretch() {
	scatter_label_watch(this, callable_mp(this, &ScatterPathStretch::update_label));
	update_label();
}

void ScatterPathStretch::update_label() {
	String n;
	if (where == WHERE_DROP) n = String("Drops over ") + String::num(drop_height, 1) + " m";
	else if (where == WHERE_BEND) n = String("Outside of bends under ") + String::num(bend_radius, 0) + " m";
	else n = String("Point ") + String::num_int64(from_point) + " to " + String::num_int64(to_point);
	if (side == 1 || side == 2) n += side == 1 ? ", left" : ", right";
	scatter_label_set(this, auto_label, n);
}

void ScatterPathStretch::_validate_property(PropertyInfo &p_property) const {
	scatter_label_validate(this, auto_label, p_property);
	const String n = p_property.name;
	const bool points = n == "from_point" || n == "to_point" || n == "start_shift" || n == "end_shift";
	if ((points && where != WHERE_POINTS) || (n == "extend" && where == WHERE_POINTS) || (n.begins_with("drop_") && where != WHERE_DROP) || (n.begins_with("bend_") && where != WHERE_BEND)) p_property.usage = PROPERTY_USAGE_STORAGE;
}

// ---- the rule
ScatterPathMesh::ScatterPathMesh() {
	scatter_label_watch(this, callable_mp(this, &ScatterPathMesh::update_label));
	update_label();
}

// Item label in the path's list (see scatter_label_set): the mesh's name (of its first middle piece when it has any).
void ScatterPathMesh::update_label() {
	String n = slot.label();
	for (int i = 0; i < pieces.size(); i++) {
		const Ref<ScatterPathPiece> p = pieces[i];
		if (p.is_null() || (p->role != ScatterPathPiece::ROLE_MIDDLE && slot.mesh.is_valid())) continue;
		n = p->slot.label();
		break;
	}
	scatter_label_set(this, auto_label, n);
}

void ScatterPathMesh::set_pieces(const Array &v) {
	const Callable cb = callable_mp(this, &ScatterPathMesh::on_piece_changed);
	for (int i = 0; i < pieces.size(); i++) {
		const Ref<ScatterPathPiece> p = pieces[i];
		if (p.is_valid() && p->is_connected("changed", cb)) p->disconnect("changed", cb);
	}
	pieces = v;
	for (int i = 0; i < pieces.size(); i++) {
		const Ref<ScatterPathPiece> p = pieces[i];
		if (p.is_valid() && !p->is_connected("changed", cb)) p->connect("changed", cb);
	}
	on_piece_changed();
}

void ScatterPathMesh::set_stretches(const Array &v) {
	const Callable cb = callable_mp(this, &ScatterPathMesh::on_stretch_changed);
	for (int i = 0; i < stretches.size(); i++) {
		const Ref<ScatterPathStretch> s = stretches[i];
		if (s.is_valid() && s->is_connected("changed", cb)) s->disconnect("changed", cb);
	}
	stretches = v;
	for (int i = 0; i < stretches.size(); i++) {
		const Ref<ScatterPathStretch> s = stretches[i];
		if (s.is_valid() && !s->is_connected("changed", cb)) s->connect("changed", cb);
	}
	emit_changed();
}

bool ScatterPathMesh::has_stretches() const {
	for (int i = 0; i < stretches.size(); i++)
		if (Ref<ScatterPathStretch>(stretches[i]).is_valid()) return true;
	return false; // (an entry just added is empty until it is made)
}

void ScatterPathMesh::on_piece_changed() {
	update_shown();
	emit_changed();
}

// The inspector is rebuilt only when other settings show: not while a slider of a piece is dragged.
void ScatterPathMesh::update_shown() {
	const int state = (has_piece(ScatterPathPiece::ROLE_MIDDLE) ? 1 : 0) | (has_corners() ? 2 : 0);
	if (state == shown_state) return;
	shown_state = state;
	notify_property_list_changed();
}

bool ScatterPathMesh::has_piece(int p_role) const {
	for (int i = 0; i < pieces.size(); i++) {
		const Ref<ScatterPathPiece> p = pieces[i];
		if (p.is_valid() && p->role == p_role) return true;
	}
	return false;
}

std::vector<Ref<Material>> ScatterPathMesh::source_materials(int p_source) const {
	if (p_source == 0) return slot.materials();
	const Ref<ScatterPathPiece> p = p_source <= pieces.size() ? pieces[p_source - 1] : Variant();
	return p.is_valid() ? p->slot.materials() : std::vector<Ref<Material>>();
}

void ScatterPathMesh::_validate_property(PropertyInfo &p_property) const {
	scatter_label_validate(this, auto_label, p_property);
	const StringName n = p_property.name; // settings without an effect are hidden (they stay in the file)
	if ((n == StringName("offset") || n == StringName("offset_from")) && sides == 3) p_property.usage = PROPERTY_USAGE_STORAGE;
	if (n == StringName("crossing_margin") && crossings != 1) p_property.usage = PROPERTY_USAGE_STORAGE;
	if (n == StringName("smoothing") && ground_mode != GROUND_FOLLOW) p_property.usage = PROPERTY_USAGE_STORAGE;
	if ((n == StringName("mesh") || n == StringName("piece_length") || n == StringName("overlap") || n == StringName("length_axis")) && (shown_state & 1)) p_property.usage = PROPERTY_USAGE_STORAGE; // the Middle pieces take its place
	if (n == StringName("corner_angle") && !(shown_state & 2)) p_property.usage = PROPERTY_USAGE_STORAGE;
	if (n == StringName("collision_layer") && !collision) p_property.usage = PROPERTY_USAGE_STORAGE;
}

#define PM_BIND_IN(CLASS, NAME, INFO) \
	ClassDB::bind_method(D_METHOD("set_" #NAME, "value"), &CLASS::set_##NAME); \
	ClassDB::bind_method(D_METHOD("get_" #NAME), &CLASS::get_##NAME); \
	ADD_PROPERTY(INFO, "set_" #NAME, "get_" #NAME);
#define PM_BIND(NAME, INFO) PM_BIND_IN(ScatterPathMesh, NAME, INFO)

void ScatterPathPiece::_bind_methods() {
	PM_BIND_IN(ScatterPathPiece, role, PropertyInfo(Variant::INT, "role", PROPERTY_HINT_ENUM, "Middle,Between,Start,End,Corner,Gate"))
	PM_BIND_IN(ScatterPathPiece, mesh, PropertyInfo(Variant::OBJECT, "mesh", PROPERTY_HINT_RESOURCE_TYPE, "Mesh,PackedScene"))
	PM_BIND_IN(ScatterPathPiece, repeat, PropertyInfo(Variant::INT, "repeat", PROPERTY_HINT_RANGE, "1,50,1,or_greater"))
	PM_BIND_IN(ScatterPathPiece, length, PropertyInfo(Variant::FLOAT, "length", PROPERTY_HINT_RANGE, "0,50,0.05,or_greater,suffix:m"))
	PM_BIND_IN(ScatterPathPiece, overlap, PropertyInfo(Variant::FLOAT, "overlap", PROPERTY_HINT_RANGE, "0,5,0.001,or_greater,suffix:m"))
	PM_BIND_IN(ScatterPathPiece, length_axis, PropertyInfo(Variant::INT, "length_axis", PROPERTY_HINT_ENUM, "Automatic,X,Z"))
	PM_BIND_IN(ScatterPathPiece, fit, PropertyInfo(Variant::INT, "fit", PROPERTY_HINT_ENUM, "Automatic,Bend with the path,Keep its shape"))
}

void ScatterPathStretch::_bind_methods() {
	PM_BIND_IN(ScatterPathStretch, where, PropertyInfo(Variant::INT, "where", PROPERTY_HINT_ENUM, "Between two points,Where the ground drops,Outside of bends"))
	PM_BIND_IN(ScatterPathStretch, side, PropertyInfo(Variant::INT, "side", PROPERTY_HINT_ENUM, "Both sides,Left,Right"))
	PM_BIND_IN(ScatterPathStretch, from_point, PropertyInfo(Variant::INT, "from_point", PROPERTY_HINT_RANGE, "1,50,1,or_greater"))
	PM_BIND_IN(ScatterPathStretch, to_point, PropertyInfo(Variant::INT, "to_point", PROPERTY_HINT_RANGE, "1,50,1,or_greater"))
	PM_BIND_IN(ScatterPathStretch, start_shift, PropertyInfo(Variant::FLOAT, "start_shift", PROPERTY_HINT_RANGE, "-50,50,0.1,or_less,or_greater,suffix:m"))
	PM_BIND_IN(ScatterPathStretch, end_shift, PropertyInfo(Variant::FLOAT, "end_shift", PROPERTY_HINT_RANGE, "-50,50,0.1,or_less,or_greater,suffix:m"))
	PM_BIND_IN(ScatterPathStretch, drop_height, PropertyInfo(Variant::FLOAT, "drop_height", PROPERTY_HINT_RANGE, "0.1,20,0.1,or_greater,suffix:m"))
	PM_BIND_IN(ScatterPathStretch, drop_distance, PropertyInfo(Variant::FLOAT, "drop_distance", PROPERTY_HINT_RANGE, "1,50,0.5,or_greater,suffix:m"))
	PM_BIND_IN(ScatterPathStretch, bend_radius, PropertyInfo(Variant::FLOAT, "bend_radius", PROPERTY_HINT_RANGE, "5,300,1,or_greater,suffix:m"))
	PM_BIND_IN(ScatterPathStretch, extend, PropertyInfo(Variant::FLOAT, "extend", PROPERTY_HINT_RANGE, "0,50,0.5,or_greater,suffix:m"))
}

void ScatterPathMesh::_bind_methods() {
	PM_BIND(enabled, PropertyInfo(Variant::BOOL, "enabled"))
	PM_BIND(mesh, PropertyInfo(Variant::OBJECT, "mesh", PROPERTY_HINT_RESOURCE_TYPE, "Mesh,PackedScene"))
	PM_BIND(material, PropertyInfo(Variant::OBJECT, "material", PROPERTY_HINT_RESOURCE_TYPE, "BaseMaterial3D,ShaderMaterial"))
	PM_BIND(sides, PropertyInfo(Variant::INT, "sides", PROPERTY_HINT_ENUM, "Centre line:3,Both sides:0,Left:1,Right:2"))
	PM_BIND(offset_from, PropertyInfo(Variant::INT, "offset_from", PROPERTY_HINT_ENUM, "Path edge,Centre line"))
	PM_BIND(offset, PropertyInfo(Variant::FLOAT, "offset", PROPERTY_HINT_RANGE, "-20,50,0.01,or_less,or_greater,suffix:m"))
	PM_BIND(stretches, PropertyInfo(Variant::ARRAY, "stretches", PROPERTY_HINT_TYPE_STRING, String::num_int64(Variant::OBJECT) + "/" + String::num_int64(PROPERTY_HINT_RESOURCE_TYPE) + ":ScatterPathStretch"))
	PM_BIND(crossings, PropertyInfo(Variant::INT, "crossings", PROPERTY_HINT_ENUM, "Run on,Leave an opening"))
	PM_BIND(crossing_margin, PropertyInfo(Variant::FLOAT, "crossing_margin", PROPERTY_HINT_RANGE, "-5,10,0.05,or_less,or_greater,suffix:m"))
	PM_BIND(height_offset, PropertyInfo(Variant::FLOAT, "height_offset", PROPERTY_HINT_RANGE, "-5,5,0.01,or_less,or_greater,suffix:m"))
	PM_BIND(flip, PropertyInfo(Variant::BOOL, "flip"))
	ADD_GROUP("Pieces", "");
	PM_BIND(length_axis, PropertyInfo(Variant::INT, "length_axis", PROPERTY_HINT_ENUM, "Automatic,X,Z"))
	PM_BIND(mesh_scale, PropertyInfo(Variant::FLOAT, "mesh_scale", PROPERTY_HINT_RANGE, "0.05,10,0.01,or_greater,suffix:x"))
	PM_BIND(piece_length, PropertyInfo(Variant::FLOAT, "piece_length", PROPERTY_HINT_RANGE, "0,50,0.05,or_greater,suffix:m"))
	PM_BIND(overlap, PropertyInfo(Variant::FLOAT, "overlap", PROPERTY_HINT_RANGE, "0,5,0.001,or_greater,suffix:m"))
	PM_BIND(stretch_to_fit, PropertyInfo(Variant::BOOL, "stretch_to_fit"))
	PM_BIND(pieces, PropertyInfo(Variant::ARRAY, "pieces", PROPERTY_HINT_TYPE_STRING, String::num_int64(Variant::OBJECT) + "/" + String::num_int64(PROPERTY_HINT_RESOURCE_TYPE) + ":ScatterPathPiece"))
	PM_BIND(corner_angle, PropertyInfo(Variant::FLOAT, "corner_angle", PROPERTY_HINT_RANGE, "10,120,1,suffix:deg"))
	ADD_GROUP("Ground", "");
	PM_BIND(ground_mode, PropertyInfo(Variant::INT, "ground_mode", PROPERTY_HINT_ENUM, "Follow the ground,Level pieces,Path height"))
	PM_BIND(smoothing, PropertyInfo(Variant::FLOAT, "smoothing", PROPERTY_HINT_RANGE, "0,50,0.1,or_greater,suffix:m"))
	ADD_GROUP("Drawing and collision", "");
	PM_BIND(cast_shadows, PropertyInfo(Variant::BOOL, "cast_shadows"))
	PM_BIND(view_distance, PropertyInfo(Variant::FLOAT, "view_distance", PROPERTY_HINT_RANGE, "0,2000,1,or_greater,suffix:m"))
	PM_BIND(collision, PropertyInfo(Variant::BOOL, "collision"))
	PM_BIND(collision_layer, PropertyInfo(Variant::INT, "collision_layer", PROPERTY_HINT_LAYERS_3D_PHYSICS))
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

// ---- the points stretches name: kept on the same points when one is added or deleted
PackedInt32Array TerrainPath::get_stretch_points() const {
	PackedInt32Array o;
	for (int i = 0; i < path_meshes.size(); i++) {
		const Ref<ScatterPathMesh> r = path_meshes[i];
		if (r.is_null()) continue;
		const Array st = r->get_stretches();
		for (int k = 0; k < st.size(); k++) {
			const Ref<ScatterPathStretch> s = st[k];
			if (s.is_null() || s->get_where() != ScatterPathStretch::WHERE_POINTS) continue;
			o.push_back(s->get_from_point());
			o.push_back(s->get_to_point());
		}
	}
	return o;
}

void TerrainPath::set_stretch_points(const PackedInt32Array &v) {
	if (v == get_stretch_points() || v.size() != get_stretch_points().size()) return; // (other stretches by now)
	int at = 0;
	for (int i = 0; i < path_meshes.size(); i++) {
		const Ref<ScatterPathMesh> r = path_meshes[i];
		if (r.is_null()) continue;
		const Array st = r->get_stretches();
		for (int k = 0; k < st.size(); k++) {
			const Ref<ScatterPathStretch> s = st[k];
			if (s.is_null() || s->get_where() != ScatterPathStretch::WHERE_POINTS) continue;
			if (s->get_from_point() != v[at]) s->set_from_point(v[at]);
			if (s->get_to_point() != v[at + 1]) s->set_to_point(v[at + 1]);
			at += 2;
		}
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

// The stretches of the path (metres along p_line, its centre line) where p_r wants its mesh. p_side: 1 the left, 2 the
// right, 3 the centre line.
static std::vector<sc::bent::Span> stretch_spans(const ScatterPathMesh &p_r, int p_side, const std::vector<sc::bent::Pt> &p_line, const std::vector<float> &p_widths, const std::vector<float> &p_points, float p_length, bool p_loop, const std::function<float(double, double)> &p_ground) {
	using namespace sc::bent;
	std::vector<sc::bent::Span> o;
	const int n = (int)p_line.size();
	const std::vector<double> s = arc(p_line);
	const Array st = p_r.get_stretches();
	for (int k = 0; k < st.size(); k++) {
		const Ref<ScatterPathStretch> q = st[k];
		if (q.is_null() || (p_side != 3 && q->get_side() != 0 && q->get_side() != p_side)) continue;
		if (q->get_where() == ScatterPathStretch::WHERE_POINTS) {
			const int last = (int)p_points.size() - (p_loop ? 2 : 1); // (a closed path's list ends with its first point again)
			if (last < 0) continue;
			auto at = [&](int p_point) {
				const double f = p_length > 0.f ? p_points[(size_t)std::min(last, std::max(0, p_point - 1))] / p_length * (n - 1) : 0.0;
				const int i = std::min(n - 2, std::max(0, (int)f));
				return s[i] + (s[i + 1] - s[i]) * (f - i);
			};
			double a = at(q->get_from_point()), b = at(q->get_to_point());
			if (b < a) {
				if (p_loop) b += s.back(); // on round, past the first point
				else std::swap(a, b);
			}
			o.push_back({ a + q->get_start_shift(), b + q->get_end_shift() });
			continue;
		}
		std::vector<uint8_t> on((size_t)n, 0);
		if (q->get_where() == ScatterPathStretch::WHERE_BEND) {
			const std::vector<int> out = bend_outsides(p_line, q->get_bend_radius(), p_loop);
			for (int i = 0; i < n; i++) on[i] = out[i] != 0 && (p_side == 3 || out[i] == (p_side == 1 ? 1 : -1));
		} else {
			const double reach = std::max(1.f, q->get_drop_distance());
			for (int i = 0; i < n; i++) {
				const Pt &a = p_line[(size_t)std::max(0, i - 1)], &b = p_line[(size_t)std::min(n - 1, i + 1)], &c = p_line[(size_t)i];
				const double l = std::max(1e-9, std::hypot(b.x - a.x, b.z - a.z)), lx = (b.z - a.z) / l, lz = -(b.x - a.x) / l; // to the left
				const float here = p_ground(c.x, c.z);
				if (!std::isfinite(here)) continue;
				for (int side = 1; side <= 2 && !on[i]; side++) {
					if (p_side != 3 && side != p_side) continue;
					const double sg = side == 1 ? 1.0 : -1.0;
					for (double d = std::min(1.0, reach); d <= reach + 1e-6 && !on[i]; d += 1.0) {
						const double far = 0.5 * p_widths[(size_t)i] + d;
						const float g = p_ground(c.x + lx * sg * far, c.z + lz * sg * far);
						on[i] = std::isfinite(g) && here - g >= q->get_drop_height();
					}
				}
			}
		}
		const double more = std::max(0.f, q->get_extend());
		for (int i = 0; i < n; i++) {
			if (!on[i]) continue;
			int e = i;
			while (e + 1 < n && on[e + 1]) e++;
			o.push_back({ s[i] - more, s[e] + more });
			i = e;
		}
	}
	return o;
}

bool TerrainPath::opens_at_crossings() const {
	if (!get_enabled()) return false;
	for (int i = 0; i < path_meshes.size(); i++) {
		const Ref<ScatterPathMesh> r = path_meshes[i];
		if (r.is_valid() && r->get_enabled() && r->get_crossings() == 1) return true;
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
			sc::bent::Piece piece; // what its pieces have in common
			bool keep = false; // placed as it is, not bent
			bool used = false;
		};
		struct Spot {
			int mold;
			double from, length;
			bool corner;
			float y; // Level pieces and those that keep their shape: the height it stands at
		};
		sc::bent::Line line;
		std::vector<Mold> molds;
		std::vector<Spot> spots;
	};
	struct Part {
		std::shared_ptr<const Strip> strip;
		int first = 0, last = 0; // pieces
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
		int id; // 0 the rule's mesh, 1.. its pieces
		int role, repeat;
		bool keep, along_z;
		float length; // m, 0 = the mesh's own
		bool fixed; // Keep its shape: not even made longer
		float over; // m of its end under the next piece
		std::shared_ptr<const PathMeshSource> src;
		PathMeshSlot *slot;
	};
	std::vector<std::unique_ptr<std::vector<Source>>> rule_sources;
	struct Strip { // one rule on one side
		int rule;
		ScatterPathMesh *r;
		const std::vector<Source> *sources;
		bool reversed; // the line runs against the path
		std::vector<Pt> line;
		std::vector<Gap> gaps; // where roads and rivers cross it, along the line
	};
	std::vector<Strip> strips;
	// The ground between the terrain's vertices. Terrain3D 1.1's get_height doesn't interpolate: it returns the
	// height of one corner of the cell (steps a metre wide), so all four are read and blended here. NaN where one is missing (a hole).
	Object *terrain = ts ? ts->get_terrain_object() : nullptr;
	const double vs = terrain ? std::max(0.01, (double)terrain->call("get_vertex_spacing")) : 1.0;
	std::unordered_map<int64_t, float> vertex;
	auto vertex_at = [&](int64_t x, int64_t z) {
		const auto f = vertex.try_emplace((x << 32) ^ (z & 0xffffffff), 0.f);
		if (f.second) f.first->second = ts->get_terrain_height(Vector3((x + 1e-3) * vs, 0.f, (z + 1e-3) * vs)); // (just inside: it rounds down)
		return f.first->second;
	};
	auto ground = [&](double x, double z) {
		if (!ts) return (float)NAN;
		const double fx = std::floor(x / vs), fz = std::floor(z / vs);
		const float u = (float)(x / vs - fx), v = (float)(z / vs - fz);
		const int64_t ix = (int64_t)fx, iz = (int64_t)fz;
		return (vertex_at(ix, iz) * (1.f - u) + vertex_at(ix + 1, iz) * u) * (1.f - v) + (vertex_at(ix, iz + 1) * (1.f - u) + vertex_at(ix + 1, iz + 1) * u) * v;
	};
	Hasher h;
	h.add((int32_t)1); // version of the build: raise it when the same input gives another mesh
	const PackedVector3Array cl = get_enabled() && !path_meshes.is_empty() ? get_centerline(0.5f) : PackedVector3Array();
	const int n = cl.size();
	const std::vector<float> ws = n >= 2 ? widths_along(n) : std::vector<float>();
	const bool loop = is_loop() && n > 3;
	// the roads and rivers near this path, of every TerrainScatter on this terrain
	std::vector<Band> bands;
	if (n >= 2 && ts && opens_at_crossings()) {
		float reach = 0.f;
		for (int i = 0; i < path_meshes.size(); i++) {
			const Ref<ScatterPathMesh> r = path_meshes[i];
			if (r.is_valid()) reach = std::max(reach, std::fabs(r->get_offset()) + std::max(0.f, r->get_crossing_margin()));
		}
		const AABB here = get_bounds().grow(reach);
		const TypedArray<Node> nodes = get_tree()->get_nodes_in_group(sc_groups::volumes);
		for (int i = 0; i < nodes.size(); i++) {
			const TerrainPath *p = Object::cast_to<TerrainPath>((Object *)nodes[i]);
			if (!p || p == this || !p->makes_openings()) continue;
			const AABB b = p->get_bounds();
			if (b.size == Vector3() || b.position.x > here.position.x + here.size.x || b.position.x + b.size.x < here.position.x || b.position.z > here.position.z + here.size.z || b.position.z + b.size.z < here.position.z) continue;
			TerrainScatter *other = p->get_scatter();
			if (!other || (other != ts && other->get_terrain_object() != terrain)) continue;
			const PackedVector3Array pc = p->get_centerline(1.f);
			const std::vector<float> pw = p->widths_along(pc.size());
			Band band;
			for (int k = 0; k < pc.size(); k++) band.add(pc[k].x, pc[k].z, 0.5f * pw[(size_t)k] + (p->get_mesh_type() == 1 ? std::max(0.f, p->get_mesh_extra_width()) : 0.f));
			if (band.p.size() >= 2) bands.push_back(std::move(band));
		}
	}
	for (int i = 0; i < path_meshes.size() && n >= 2; i++) {
		Ref<ScatterPathMesh> r = path_meshes[i];
		if (r.is_null()) continue;
		if (!r->get_enabled()) continue;
		auto sources = std::make_unique<std::vector<Source>>();
		auto add_source = [&](int p_id, PathMeshSlot &p_slot, int p_role, int p_repeat, bool p_keep, int p_axis, float p_length, bool p_fixed, float p_over) {
			const std::shared_ptr<const PathMeshSource> src = p_slot.get_source();
			if (!src) return;
			const bool along_z = p_axis == 2 || (p_axis == 0 && src->hi[2] - src->lo[2] > src->hi[0] - src->lo[0]);
			const int ax = along_z ? 2 : 0;
			if (src->hi[ax] - src->lo[ax] < 0.005f) {
				UtilityFunctions::push_warning(String("TerrainPath '") + String(get_name()) + "': the mesh '" + p_slot.label() + "' in path_meshes[" + String::num_int64(i) + "] is flat along its length axis; choose another length_axis.");
				return;
			}
			sources->push_back({ p_id, p_role, p_repeat, p_keep, along_z, p_length, p_fixed, std::max(0.f, p_over), src, &p_slot });
		};
		const Array pcs = r->get_pieces();
		if (!r->has_piece(ScatterPathPiece::ROLE_MIDDLE)) add_source(0, r->slot, ScatterPathPiece::ROLE_MIDDLE, 1, false, r->get_length_axis(), r->get_piece_length(), false, r->get_overlap());
		for (int q = 0; q < pcs.size(); q++) {
			const Ref<ScatterPathPiece> p = pcs[q];
			if (p.is_valid()) add_source(q + 1, p->slot, p->get_role(), std::max(1, p->get_repeat()), p->keeps_shape(), p->get_length_axis(), p->get_length(), p->get_fit() == ScatterPathPiece::FIT_KEEP, p->get_overlap());
		}
		if (sources->empty()) continue;
		const bool plain = pcs.is_empty(); // the mesh alone
		const bool corners = r->has_corners();
		const int sides = std::min(3, std::max(0, r->get_sides()));
		for (int k = 0; k < 2; k++) {
			const bool left = k == 0;
			if ((sides == 1 && !left) || (sides >= 2 && left)) continue; // (the centre line is done once)
			std::vector<Pt> c((size_t)n);
			std::vector<float> d((size_t)n, 0.f);
			const float lift = height_mode == 0 ? get_surface_offset() : 0.f; // a draped line floats this far above the ground
			for (int q = 0; q < n; q++) {
				c[q] = { cl[q].x, cl[q].z, (float)cl[q].y - lift };
				if (sides != 3) d[q] = (left ? 1.f : -1.f) * ((r->get_offset_from() == 1 ? 0.f : 0.5f * ws[q]) + r->get_offset());
			}
			const bool some = r->has_stretches();
			if (some) {
				const Ref<Curve3D> cu = get_curve();
				const std::vector<float> on = stretch_margin(arc(c), stretch_spans(*r.ptr(), sides == 3 ? 3 : left ? 1 : 2, c, ws, point_distances(), cu.is_valid() ? (float)cu->get_baked_length() : 0.f, loop, ground), loop);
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
			if (r->get_crossings() == 1) gaps = find_gaps(line, bands, r->get_crossing_margin(), loop);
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
			h.add((int32_t)r->get_stretch_to_fit());
			for (float f : { r->get_height_offset(), r->get_mesh_scale(), r->get_piece_length() }) h.add(f);
			for (const Source &q : *sources) {
				if (!plain) {
					for (int v : { q.id, q.role, q.repeat, (int)q.keep, (int)q.along_z }) h.add((int32_t)v);
					h.add(q.length);
					if (q.role == ScatterPathPiece::ROLE_GATE) h.add((int32_t)q.fixed);
				}
				if (q.over > 0.f) {
					h.add((int32_t)-4);
					h.add(q.over);
				}
				h.add(q.src->lo);
				h.add(q.src->hi);
				h.add(q.src->vertices);
				h.add(q.src->content);
			}
			if (!plain || !r->get_stretch_to_fit()) h.add((int32_t)reversed);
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
			strips.push_back({ i, r.ptr(), sources.get(), reversed, std::move(line), std::move(gaps) });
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
		const bool level = S.r->get_ground_mode() == ScatterPathMesh::GROUND_LEVEL, stretch = S.r->get_stretch_to_fit();
		float reach = 0.f;
		for (const Source &q : *S.sources) {
			const int cr = q.along_z ? 0 : 2;
			reach = std::max(reach, std::max(std::fabs(q.src->lo[cr]), std::fabs(q.src->hi[cr])) * scale);
		}
		// which mesh goes where. Molds: every source, and after them the same turned round for the ends of a line that
		// runs against the path (its start piece still joins the wall with the same side).
		const int count = (int)S.sources->size();
		Set set;
		for (int q = 0; q < count; q++) {
			const Source &o = (*S.sources)[(size_t)q];
			const int ax = o.along_z ? 2 : 0;
			const Item item{ q, o.length > 0.f ? std::max(0.05, (double)o.length) : (double)(o.src->hi[ax] - o.src->lo[ax]) * scale, o.role == ScatterPathPiece::ROLE_MIDDLE && !o.keep, (double)o.over };
			if (o.role == ScatterPathPiece::ROLE_GATE) { // as long as its opening, unless it has a length of its own
				if (set.gate.id < 0) set.gate = { q, item.length, !(o.length > 0.f) && !o.fixed };
				continue;
			}
			if (o.role == ScatterPathPiece::ROLE_MIDDLE) set.middle.insert(set.middle.end(), (size_t)std::min(1000, o.repeat), item);
			Item *slot = o.role == ScatterPathPiece::ROLE_BETWEEN ? &set.between : o.role == ScatterPathPiece::ROLE_START ? &set.start : o.role == ScatterPathPiece::ROLE_END ? &set.end : o.role == ScatterPathPiece::ROLE_CORNER ? &set.corner : nullptr;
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
		if (loop) { // it begins where a piece or an opening does
			const double at = loop_start(gaps, corners_of(S.line, arc(S.line)), set);
			if (at != 0.0) turn_line(S.line, turned ? measured - at : at);
			for (Gap &g : gaps) g = { g.from - at, g.to - at, g.gate };
		}
		auto strip = std::make_shared<PathMeshJob::Strip>();
		strip->rule = S.rule;
		strip->line = make_line(simplify(S.line, 0.02, !level), reach, loop);
		Line &line = strip->line;
		const double total = line.length();
		if (!(total > 0.0)) continue;
		for (Gap &g : gaps) g = { g.from * total / measured, g.to * total / measured, g.gate }; // (the reduced line is a hair shorter)
		std::vector<Placed> row = layout_open(total, corners_of(line.p, line.s), gaps, set, stretch, loop);
		if (turned) {
			for (Placed &q : row) q.from = total - q.from - q.length;
			std::reverse(row.begin(), row.end());
		}
		if (row.empty()) continue;
		if (loop) { // a piece that overlaps the first one lies across the seam
			if (row[0].from < -1e-6) {
				row[0].from += total;
				std::rotate(row.begin(), row.begin() + 1, row.end());
			}
			const double end = row.back().from + row.back().length;
			if (end > total + 1e-6) wrap_line(line, end - total);
		}
		double vertices = 0.0;
		for (const Placed &q : row) vertices += (double)(*S.sources)[(size_t)q.id].src->vertices;
		if (vertices > 6e6) {
			UtilityFunctions::push_warning(String("TerrainPath '") + String(get_name()) + "': path_meshes[" + String::num_int64(S.rule) + "] would need " + String::num_int64((int64_t)row.size()) +
					" pieces with " + String::num_int64((int64_t)(vertices / 1e6)) + " million vertices: too many, so it is not built. Use simpler meshes or longer pieces.");
			continue;
		}
		const bool simple = quick_path_meshes && vertices > 40000.0;
		const std::vector<double> ground_at = arc(S.line);
		const double ratio = ground_at.back() / total; // the reduced line is a hair shorter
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
		strip->molds.resize((size_t)count * 2);
		for (const Placed &q : row) {
			const bool mirror = turned && (q.role == 2 || q.role == 3);
			const Source &o = (*S.sources)[(size_t)q.id];
			PathMeshJob::Strip::Spot spot{ q.id + (mirror ? count : 0), q.from, q.length, q.role == 4, 0.f };
			if (level) spot.y = lowest(q.from, q.from + q.length, 0.3); // the lowest ground under it: no gap below
			else if (o.keep) spot.y = S.r->get_ground_mode() == ScatterPathMesh::GROUND_PATH ? height_at(q.from + 0.5 * q.length) : lowest(q.from, q.from + q.length, 0.0);
			strip->spots.push_back(spot);
			PathMeshJob::Strip::Mold &m = strip->molds[(size_t)spot.mold];
			if (m.used) continue;
			m.used = true;
			m.keep = o.keep;
			const int ax = o.along_z ? 2 : 0;
			m.piece.x0 = o.src->lo[ax];
			m.piece.size = o.src->hi[ax] - o.src->lo[ax];
			m.piece.scale = scale;
			m.piece.lift = S.r->get_height_offset();
			m.piece.level = level;
			for (const PathMeshSource::Surface &f : (simple ? o.slot->get_quick_source() : o.src)->surfaces) { // in the piece's axes: x along, z to the right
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
				if (mirror) t.s = mirrored(t.s, o.src->lo[ax], o.src->hi[ax]);
				m.src.push_back(std::move(t));
			}
		}
		for (int first = 0, i = 0; i < (int)row.size(); i++) { // parts of about 32 m: culling and LOD work on them
			if (i + 1 < (int)row.size() && row[(size_t)i].from + row[(size_t)i].length - row[(size_t)first].from < 32.0 - 1e-6) continue;
			PathMeshJob::Part part;
			part.strip = strip;
			part.first = first;
			part.last = first = i + 1;
			job.parts.push_back(std::move(part));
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
	show_path_meshes();
	path_mesh_built_usec = Time::get_singleton()->get_ticks_usec();
	path_mesh_ms = (path_mesh_built_usec - t0) / 1000.0;
	path_mesh_quick = quick_path_meshes && !chunks.is_empty() ? sig : 0;
	if (!quick_path_meshes) path_mesh_full_ms = path_mesh_ms;
	path_mesh_stats = Dictionary();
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
