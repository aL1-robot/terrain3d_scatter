// Meshes bent along a TerrainPath: the rule (ScatterPathMesh) and TerrainPath's part of it. The geometry is in
// core/path_mesh.h.
#include "path_meshes.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <unordered_map>

#include <godot_cpp/classes/array_mesh.hpp>
#include <godot_cpp/classes/dir_access.hpp>
#include <godot_cpp/classes/engine.hpp>
#include <godot_cpp/classes/file_access.hpp>
#include <godot_cpp/classes/importer_mesh.hpp>
#include <godot_cpp/classes/mesh_instance3d.hpp>
#include <godot_cpp/classes/packed_scene.hpp>
#include <godot_cpp/classes/physics_server3d.hpp>
#include <godot_cpp/classes/rendering_server.hpp>
#include <godot_cpp/classes/resource_saver.hpp>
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
		int index = 0; // among all surfaces of the source (surface_materials)
	};
	std::vector<Surface> surfaces; // as modelled: X, Y, Z
	float lo[3] = { 0, 0, 0 }, hi[3] = { 0, 0, 0 };
	int64_t vertices = 0;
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

ScatterPathMesh::ScatterPathMesh() {
	scatter_label_watch(this, callable_mp(this, &ScatterPathMesh::update_label));
	update_label();
}

// Item label in the path's list (see scatter_label_set): the mesh's name.
void ScatterPathMesh::update_label() {
	String n = "(no mesh)";
	if (mesh.is_valid()) {
		n = mesh->get_path().is_empty() || mesh->get_path().contains("::") ? mesh->get_name() : mesh->get_path().get_file().get_basename();
		if (n.is_empty()) n = mesh->get_class();
	}
	scatter_label_set(this, auto_label, n);
}

void ScatterPathMesh::set_mesh(const Ref<Resource> &v) {
	const Callable cb = callable_mp(this, &ScatterPathMesh::on_mesh_changed);
	if (mesh.is_valid() && mesh->is_connected("changed", cb)) mesh->disconnect("changed", cb);
	mesh = v;
	if (mesh.is_valid()) mesh->connect("changed", cb);
	source.reset();
	emit_changed();
}

void ScatterPathMesh::on_mesh_changed() {
	if (reading) return; // a BoxMesh says so when it is first read: nothing changed
	source.reset();
	mesh_edits++;
	emit_changed();
}

std::vector<Ref<Material>> ScatterPathMesh::surface_materials() const {
	std::vector<Ref<Material>> out;
	for (const Part &p : parts_of(mesh)) out.insert(out.end(), p.materials.begin(), p.materials.end());
	return out;
}

std::shared_ptr<const PathMeshSource> ScatterPathMesh::get_source() {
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
	source = S;
	return source;
}

void ScatterPathMesh::_validate_property(PropertyInfo &p_property) const {
	scatter_label_validate(this, auto_label, p_property);
	const StringName n = p_property.name; // settings without an effect are hidden (they stay in the file)
	if (n == StringName("smoothing") && ground_mode != GROUND_FOLLOW) p_property.usage = PROPERTY_USAGE_STORAGE;
	if (n == StringName("collision_layer") && !collision) p_property.usage = PROPERTY_USAGE_STORAGE;
}

#define PM_BIND(NAME, INFO) \
	ClassDB::bind_method(D_METHOD("set_" #NAME, "value"), &ScatterPathMesh::set_##NAME); \
	ClassDB::bind_method(D_METHOD("get_" #NAME), &ScatterPathMesh::get_##NAME); \
	ADD_PROPERTY(INFO, "set_" #NAME, "get_" #NAME);

void ScatterPathMesh::_bind_methods() {
	PM_BIND(enabled, PropertyInfo(Variant::BOOL, "enabled"))
	PM_BIND(mesh, PropertyInfo(Variant::OBJECT, "mesh", PROPERTY_HINT_RESOURCE_TYPE, "Mesh,PackedScene"))
	PM_BIND(material, PropertyInfo(Variant::OBJECT, "material", PROPERTY_HINT_RESOURCE_TYPE, "BaseMaterial3D,ShaderMaterial"))
	PM_BIND(sides, PropertyInfo(Variant::INT, "sides", PROPERTY_HINT_ENUM, "Both sides,Left,Right,Centre line"))
	PM_BIND(offset, PropertyInfo(Variant::FLOAT, "offset", PROPERTY_HINT_RANGE, "-20,50,0.01,or_less,or_greater,suffix:m"))
	PM_BIND(height_offset, PropertyInfo(Variant::FLOAT, "height_offset", PROPERTY_HINT_RANGE, "-5,5,0.01,or_less,or_greater,suffix:m"))
	PM_BIND(flip, PropertyInfo(Variant::BOOL, "flip"))
	ADD_GROUP("Pieces", "");
	PM_BIND(length_axis, PropertyInfo(Variant::INT, "length_axis", PROPERTY_HINT_ENUM, "Automatic,X,Z"))
	PM_BIND(mesh_scale, PropertyInfo(Variant::FLOAT, "mesh_scale", PROPERTY_HINT_RANGE, "0.05,10,0.01,or_greater,suffix:x"))
	PM_BIND(piece_length, PropertyInfo(Variant::FLOAT, "piece_length", PROPERTY_HINT_RANGE, "0,50,0.05,or_greater,suffix:m"))
	PM_BIND(stretch_to_fit, PropertyInfo(Variant::BOOL, "stretch_to_fit"))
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

// Built once at the end of the frame, however many settings changed. No re-scatter: they don't touch the terrain.
void TerrainPath::queue_path_meshes() {
	if (path_meshes_queued || !is_inside_tree() || !is_node_ready() || !Engine::get_singleton()->is_editor_hint()) return;
	path_meshes_queued = true;
	call_deferred("rebuild_path_meshes");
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
	std::vector<std::vector<Ref<Material>>> materials((size_t)path_meshes.size());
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
		std::vector<Ref<Material>> &mats = materials[ri];
		if (mats.empty()) mats = r->surface_materials();
		const PackedInt32Array from = c.get("surfaces", PackedInt32Array());
		for (int k = 0; k < m->get_surface_count() && k < from.size(); k++) {
			const Ref<Material> mat = r->get_material().is_valid() ? r->get_material() : (from[k] < (int)mats.size() ? mats[from[k]] : Ref<Material>());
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
	preview_build = true;
	rebuild_path_meshes();
	preview_build = false;
}

// What the worker threads share while the meshes are built: every part (about 32 m of one rule on one side) is bent on its own.
struct PathMeshJob {
	struct Strip {
		int rule = 0;
		std::vector<PathMeshSource::Surface> src; // x along, z to the right
		sc::bent::Line line;
		sc::bent::Fit fit;
		sc::bent::Piece piece; // what its pieces have in common
		std::vector<float> level_y; // Level pieces: each one's height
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
	const int g = S.line.segment_at(0.5 * (part.first + part.last) * S.fit.length);
	part.origin = Vector3(std::round(S.line.p[g].x), std::round(S.line.p[g].y), std::round(S.line.p[g].z)); // whole metres: exact
	for (const PathMeshSource::Surface &sf : S.src) {
		Surf o;
		o.stride = sf.s.stride;
		for (int p = part.first; p < part.last; p++) {
			Piece c = S.piece;
			c.from = p * S.fit.length;
			c.ox = part.origin.x;
			c.oy = part.origin.y;
			c.oz = part.origin.z;
			if (c.level) c.y = S.level_y[(size_t)p];
			bend(sf.s, S.line, c, o);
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

	struct Strip { // one rule on one side
		int rule;
		ScatterPathMesh *r;
		std::shared_ptr<const PathMeshSource> src;
		bool along_z;
		std::vector<Pt> line;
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
	int edits = 0;
	for (int i = 0; i < path_meshes.size() && n >= 2; i++) {
		Ref<ScatterPathMesh> r = path_meshes[i];
		if (r.is_null()) continue;
		edits += r->mesh_edits;
		if (!r->get_enabled()) continue;
		const std::shared_ptr<const PathMeshSource> src = r->get_source();
		if (!src) continue;
		const bool along_z = r->get_length_axis() == 2 || (r->get_length_axis() == 0 && src->hi[2] - src->lo[2] > src->hi[0] - src->lo[0]);
		const int sides = std::min(3, std::max(0, r->get_sides()));
		for (int k = 0; k < 2; k++) {
			const bool left = k == 0;
			if ((sides == 1 && !left) || (sides >= 2 && left)) continue; // (the centre line is done once)
			std::vector<Pt> c((size_t)n);
			std::vector<float> d((size_t)n, 0.f);
			const float lift = height_mode == 0 ? get_surface_offset() : 0.f; // a draped line floats this far above the ground
			for (int q = 0; q < n; q++) {
				c[q] = { cl[q].x, cl[q].z, (float)cl[q].y - lift };
				if (sides != 3) d[q] = (left ? 1.f : -1.f) * (0.5f * ws[q] + r->get_offset());
			}
			std::vector<Pt> line = densify(offset_line(c, d), 0.25); // the ground is sampled at each: it may crease within a metre
			if (line.size() < 2) continue;
			// the mesh's +Z side faces right of the way it runs: toward the path on both sides
			if ((sides == 2 || (sides == 0 && !left)) != r->get_flip()) std::reverse(line.begin(), line.end());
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
				if (r->get_ground_mode() == ScatterPathMesh::GROUND_FOLLOW) smooth_heights(line, r->get_smoothing());
			}
			h.add((int32_t)i);
			h.add((int32_t)r->get_ground_mode());
			h.add((int32_t)along_z);
			h.add((int32_t)r->get_stretch_to_fit());
			for (float f : { r->get_height_offset(), r->get_mesh_scale(), r->get_piece_length() }) h.add(f);
			h.add(src->lo);
			h.add(src->hi);
			h.add(src->vertices);
			for (const Pt &q : line) {
				h.add((float)q.x);
				h.add((float)q.z);
				h.add(q.y);
			}
			strips.push_back({ i, r.ptr(), src, along_z, std::move(line) });
		}
	}
	const int64_t sig = (int64_t)h.h;
	if (path_mesh_data.is_valid() && path_mesh_data->get_signature() == sig && edits == path_mesh_edits) {
		show_path_meshes(); // (a material, shadows, ... may have changed)
		return;
	}
	path_mesh_edits = edits;

	PathMeshJob job;
	job.lods = !preview_build;
	int pieces = 0;
	for (const Strip &S : strips) {
		const float scale = std::max(0.01f, S.r->get_mesh_scale());
		const int ax = S.along_z ? 2 : 0;
		const float size = S.src->hi[ax] - S.src->lo[ax];
		if (size < 0.005f) {
			UtilityFunctions::push_warning(String("TerrainPath '") + String(get_name()) + "': the mesh of path_meshes[" + String::num_int64(S.rule) + "] is flat along its length axis; choose another length_axis.");
			continue;
		}
		const bool level = S.r->get_ground_mode() == ScatterPathMesh::GROUND_LEVEL;
		const int cr = S.along_z ? 0 : 2;
		const Line line = make_line(simplify(S.line, 0.02, !level), std::max(std::fabs(S.src->lo[cr]), std::fabs(S.src->hi[cr])) * scale);
		const double want = S.r->get_piece_length() > 0.f ? std::max(0.05f, S.r->get_piece_length()) : size * scale;
		const Fit fit = fit_pieces(line.length(), want, S.r->get_stretch_to_fit());
		if (fit.count <= 0) continue;
		if ((double)fit.count * (double)S.src->vertices > 6e6) {
			UtilityFunctions::push_warning(String("TerrainPath '") + String(get_name()) + "': path_meshes[" + String::num_int64(S.rule) + "] would need " + String::num_int64(fit.count) +
					" pieces of " + String::num_int64(S.src->vertices) + " vertices: too many, so it is not built. Use a simpler mesh or longer pieces.");
			continue;
		}
		const std::vector<double> ground_at = arc(S.line);
		const double ratio = ground_at.back() / line.length(); // the reduced line is a hair shorter
		// the source in the piece's axes: x along, z to the right
		auto strip = std::make_shared<PathMeshJob::Strip>();
		for (const PathMeshSource::Surface &f : S.src->surfaces) {
			PathMeshSource::Surface t = f;
			Surf &s = t.s;
			if (S.along_z) { // a quarter turn: z becomes along, -x right
				auto turn = [](std::vector<float> &v, int p_stride) {
					for (size_t i = 0; i + 2 < v.size(); i += p_stride) {
						const float x = v[i];
						v[i] = v[i + 2];
						v[i + 2] = -x;
					}
				};
				turn(s.pos, 3);
				turn(s.nrm, 3);
				turn(s.tan, 4);
			}
			strip->src.push_back(std::move(t));
		}
		strip->rule = S.rule;
		strip->fit = fit;
		strip->piece.length = fit.length;
		strip->piece.x0 = S.src->lo[ax];
		strip->piece.size = size;
		strip->piece.scale = scale;
		strip->piece.lift = S.r->get_height_offset();
		strip->piece.level = level;
		if (level) { // each at the lowest ground under it: no gap below
			for (int p = 0; p < fit.count; p++) {
				const double a = p * fit.length * ratio, b = a + fit.length * ratio;
				float y = INFINITY;
				for (size_t q = std::lower_bound(ground_at.begin(), ground_at.end(), a - 0.3) - ground_at.begin(); q < ground_at.size() && ground_at[q] <= b + 0.3; q++) y = std::min(y, S.line[q].y);
				strip->level_y.push_back(y); // (the line has a point at least every 0.25 m)
			}
		}
		strip->line = line;
		const int per_part = std::max(1, (int)std::ceil(32.0 / fit.length - 1e-6)); // about 32 m: culling and LOD work on them
		for (int first = 0; first < fit.count; first += per_part) {
			PathMeshJob::Part part;
			part.strip = strip;
			part.first = first;
			part.last = std::min(fit.count, first + per_part);
			job.parts.push_back(std::move(part));
		}
		pieces += fit.count;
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
		path_mesh_data->set_signature(preview_build ? 0 : sig); // a preview has no LODs: built again when the drag is done
	}
	show_path_meshes();
	path_mesh_stats = Dictionary();
	path_mesh_stats["pieces"] = pieces;
	path_mesh_stats["parts"] = chunks.size();
	path_mesh_stats["triangles"] = triangles;
	path_mesh_stats["build_ms"] = (Time::get_singleton()->get_ticks_usec() - t0) / 1000.0;
}

// Before the scene is saved: like write_mesh_file, into a file of its own next to the surface mesh's.
void TerrainPath::write_path_mesh_file() {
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
