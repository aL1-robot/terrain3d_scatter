#include "river_curtain.h"

#include <cstring>

#include <godot_cpp/classes/mesh.hpp>
#include <godot_cpp/classes/node3d.hpp>
#include <godot_cpp/classes/packed_scene.hpp>
#include <godot_cpp/classes/rendering_server.hpp>
#include <godot_cpp/classes/resource_loader.hpp>
#include <godot_cpp/classes/standard_material3d.hpp>
#include <godot_cpp/classes/visual_instance3d.hpp>
#include <godot_cpp/classes/world3d.hpp>
#include <godot_cpp/variant/utility_functions.hpp>

namespace {
PackedFloat32Array to_packed(const std::vector<float> &p_v) {
	PackedFloat32Array a;
	a.resize((int64_t)p_v.size());
	if (!p_v.empty()) memcpy(a.ptrw(), p_v.data(), p_v.size() * sizeof(float));
	return a;
}
uint64_t mix(uint64_t h, uint64_t v) { return (h ^ v) * 1099511628211ull; }
uint64_t mixf(uint64_t h, float f) {
	uint32_t b;
	memcpy(&b, &f, 4);
	return mix(h, b);
}
Node *node_of(uint64_t p_id) {
	return p_id ? Object::cast_to<Node>(UtilityFunctions::instance_from_id((int64_t)p_id)) : nullptr;
}
// The visible bounds of a scene's meshes, in its root's frame.
void scene_bounds(Node *p_node, const Transform3D &p_xf, AABB &r_box, bool &r_any) {
	Transform3D xf = p_xf;
	if (Node3D *n3 = Object::cast_to<Node3D>(p_node)) xf = p_xf * n3->get_transform();
	if (VisualInstance3D *vi = Object::cast_to<VisualInstance3D>(p_node)) {
		const AABB b = xf.xform(vi->get_aabb());
		if (b.size.length_squared() > 1e-8f) {
			r_box = r_any ? r_box.merge(b) : b;
			r_any = true;
		}
	}
	for (int i = 0; i < p_node->get_child_count(); i++) scene_bounds(p_node->get_child(i), xf, r_box, r_any);
}
} // namespace

RiverCurtain::~RiverCurtain() {
	clear();
	clear_rocks();
	if (instance.is_valid())
		if (RenderingServer *rs = RenderingServer::get_singleton()) rs->free_rid(instance);
}

void RiverCurtain::clear() {
	curtains.clear();
	mesh.unref();
	triangles = 0;
	if (instance.is_valid()) RenderingServer::get_singleton()->instance_set_base(instance, RID());
}

void RiverCurtain::clear_rocks() {
	for (uint64_t id : rock_nodes)
		if (Node *n = node_of(id)) n->queue_free();
	rock_nodes.clear();
}

// Yours, or the addon's waterfall material (loaded once by the engine's cache); a plain white see-through one when missing.
Ref<Material> RiverCurtain::material(const Ref<Material> &p_override) {
	if (p_override.is_valid()) return p_override;
	if (default_mat.is_valid()) return default_mat;
	static const char *PATH = "res://addons/terrain3d_scatter/materials/river_fall.tres";
	if (ResourceLoader::get_singleton()->exists(PATH)) default_mat = ResourceLoader::get_singleton()->load(PATH);
	if (default_mat.is_null()) {
		Ref<StandardMaterial3D> s;
		s.instantiate();
		s->set_albedo(Color(0.9f, 0.93f, 0.95f, 0.6f));
		s->set_transparency(BaseMaterial3D::TRANSPARENCY_ALPHA);
		s->set_cull_mode(BaseMaterial3D::CULL_DISABLED);
		s->set_render_priority(1);
		default_mat = s;
	}
	return default_mat;
}

void RiverCurtain::update(Node3D *p_owner, const Ref<ArrayMesh> &p_water, const std::vector<sc::FallSpec> &p_specs, const Array &p_rocks, float p_rock_size,
		const Ref<Material> &p_material, bool p_shown) {
	if (p_specs.empty() || p_water.is_null() || p_water->get_surface_count() == 0 || !p_owner || !p_owner->is_inside_tree()) {
		clear();
		clear_rocks();
		built = false;
		built_key = rocks_key = 0;
		return;
	}
	RenderingServer *rs = RenderingServer::get_singleton();
	uint64_t key = mix(1469598103934665603ull, p_water->get_rid().get_id());
	for (const sc::FallSpec &f : p_specs) {
		key = mix(key, (uint64_t)f.id);
		for (float v : { f.x, f.z, f.ux, f.uz, f.width, f.throw_dist, f.break_up, f.mist, f.rocks, f.river_width }) key = mixf(key, v);
	}
	key = mix(key, p_material.is_valid() ? p_material->get_instance_id() : 0);
	if (!built || key != built_key) { // the waterfalls: once per water mesh and settings
		clear();
		built = true;
		built_key = key;
		const Array a = p_water->surface_get_arrays(0);
		if (a.size() >= Mesh::ARRAY_MAX && a[Mesh::ARRAY_CUSTOM0].get_type() == Variant::PACKED_FLOAT32_ARRAY &&
				a[Mesh::ARRAY_CUSTOM1].get_type() == Variant::PACKED_FLOAT32_ARRAY) {
			const PackedVector3Array pv = a[Mesh::ARRAY_VERTEX];
			const PackedFloat32Array p0 = a[Mesh::ARRAY_CUSTOM0], p1 = a[Mesh::ARRAY_CUSTOM1];
			std::vector<float> v((size_t)pv.size() * 3), c0(p0.ptr(), p0.ptr() + p0.size()), c1(p1.ptr(), p1.ptr() + p1.size());
			for (int i = 0; i < pv.size(); i++) {
				v[i * 3] = pv[i].x;
				v[i * 3 + 1] = pv[i].y;
				v[i * 3 + 2] = pv[i].z;
			}
			sc::WaterGrid G;
			if (sc::water_grid_from_mesh(v, c0, c1, G))
				for (const sc::FallSpec &f : p_specs) {
					sc::Curtain C;
					if (sc::make_fall_curtain(f, G, C)) curtains.push_back(C);
				}
			if (!curtains.empty()) {
				// the waterfall mesh
				const sc::CurtainMesh M = sc::build_curtain_mesh(curtains, &G);
				const int n = M.vertex_count();
				PackedVector3Array verts, norms;
				PackedVector2Array uv, uv2;
				PackedColorArray col;
				verts.resize(n);
				norms.resize(n);
				uv.resize(n);
				uv2.resize(n);
				col.resize(n);
				for (int i = 0; i < n; i++) {
					verts.set(i, Vector3(M.vert[i * 3], M.vert[i * 3 + 1], M.vert[i * 3 + 2]));
					norms.set(i, Vector3(M.normal[i * 3], M.normal[i * 3 + 1], M.normal[i * 3 + 2]));
					uv.set(i, Vector2(M.uv[i * 2], M.uv[i * 2 + 1]));
					uv2.set(i, Vector2(M.uv2[i * 2], M.uv2[i * 2 + 1]));
					col.set(i, Color(M.color[i * 4], M.color[i * 4 + 1], M.color[i * 4 + 2], M.color[i * 4 + 3]));
				}
				PackedInt32Array idx;
				idx.resize((int64_t)M.index.size());
				memcpy(idx.ptrw(), M.index.data(), M.index.size() * sizeof(int));
				Array arr;
				arr.resize(Mesh::ARRAY_MAX);
				arr[Mesh::ARRAY_VERTEX] = verts;
				arr[Mesh::ARRAY_NORMAL] = norms;
				arr[Mesh::ARRAY_TANGENT] = to_packed(M.tangent);
				arr[Mesh::ARRAY_TEX_UV] = uv;
				arr[Mesh::ARRAY_TEX_UV2] = uv2;
				arr[Mesh::ARRAY_COLOR] = col;
				arr[Mesh::ARRAY_CUSTOM0] = to_packed(M.custom0);
				arr[Mesh::ARRAY_INDEX] = idx;
				mesh.instantiate();
				mesh->add_surface_from_arrays(Mesh::PRIMITIVE_TRIANGLES, arr, TypedArray<Array>(), Dictionary(),
						(BitField<Mesh::ArrayFormat>)(Mesh::ARRAY_CUSTOM_RGBA_FLOAT << Mesh::ARRAY_FORMAT_CUSTOM0_SHIFT));
				mesh->surface_set_material(0, material(p_material));
				triangles = (int)M.index.size() / 3;
			}
		}
		if (mesh.is_valid() && !instance.is_valid()) {
			Ref<World3D> world = p_owner->get_world_3d();
			if (world.is_valid()) {
				instance = rs->instance_create();
				rs->instance_set_scenario(instance, world->get_scenario());
				rs->instance_set_transform(instance, Transform3D()); // world space, as the water mesh
				rs->instance_attach_object_instance_id(instance, p_owner->get_instance_id()); // a click selects the river
				rs->instance_geometry_set_cast_shadows_setting(instance, RenderingServer::SHADOW_CASTING_SETTING_OFF);
			}
		}
		if (instance.is_valid()) rs->instance_set_base(instance, mesh.is_valid() ? mesh->get_rid() : RID());
	}
	if (instance.is_valid()) rs->instance_set_visible(instance, p_shown && mesh.is_valid());
	// the rocks: again when the waterfalls, the scenes or their size change
	uint64_t rk = mixf(built_key, p_rock_size);
	for (int i = 0; i < p_rocks.size(); i++) {
		const Ref<PackedScene> ps = p_rocks[i];
		rk = mix(rk, ps.is_valid() ? ps->get_instance_id() : 0);
	}
	if (rk != rocks_key) {
		rocks_key = rk;
		clear_rocks();
		std::vector<Ref<PackedScene>> scenes;
		std::vector<AABB> boxes;
		for (int i = 0; i < p_rocks.size(); i++) {
			const Ref<PackedScene> ps = p_rocks[i];
			if (ps.is_null()) continue;
			Node *probe = ps->instantiate();
			if (!probe) continue;
			AABB box;
			bool any = false;
			scene_bounds(probe, Transform3D(), box, any);
			memdelete(probe);
			if (!any) continue;
			scenes.push_back(ps);
			boxes.push_back(box);
		}
		if (!scenes.empty())
			for (const sc::Curtain &C : curtains)
				for (const sc::FallRock &r : sc::fall_rocks(C, p_rock_size)) {
					const int k = (int)(r.pick % scenes.size());
					Node *n = scenes[k]->instantiate();
					Node3D *n3 = Object::cast_to<Node3D>(n);
					if (!n3) {
						if (n) memdelete(n);
						continue;
					}
					const AABB &box = boxes[k];
					const float ext = std::max(box.size.x, std::max(box.size.y, box.size.z));
					const float sc_ = ext > 1e-4f ? r.size / ext : 1.f;
					const Basis b = Basis(Vector3(0, 1, 0), r.yaw) * Basis::from_euler(Vector3(r.tilt_x, 0.f, r.tilt_z)) * Basis::from_scale(Vector3(sc_, sc_, sc_));
					n3->set_name(String("FallRock") + String::num_int64((int64_t)rock_nodes.size()));
					n3->set_as_top_level(true);
					p_owner->add_child(n3, false, Node::INTERNAL_MODE_BACK);
					n3->set_global_transform(Transform3D(b, Vector3(r.x, r.y, r.z) - b.xform(box.get_center())));
					rock_nodes.push_back(n3->get_instance_id());
				}
	}
	for (uint64_t id : rock_nodes)
		if (Node3D *n = Object::cast_to<Node3D>(node_of(id))) n->set_visible(p_shown);
}

std::vector<sc::SprayEmitter> RiverCurtain::spray(float p_spacing) const {
	return curtains.empty() ? std::vector<sc::SprayEmitter>() : sc::curtain_spray(curtains, p_spacing);
}
