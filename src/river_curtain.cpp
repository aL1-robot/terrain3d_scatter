#include "river_curtain.h"

#include <cstring>

#include <godot_cpp/classes/mesh.hpp>
#include <godot_cpp/classes/node3d.hpp>
#include <godot_cpp/classes/rendering_server.hpp>
#include <godot_cpp/classes/resource_loader.hpp>
#include <godot_cpp/classes/standard_material3d.hpp>
#include <godot_cpp/classes/world3d.hpp>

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
} // namespace

RiverCurtain::~RiverCurtain() {
	clear();
	if (instance.is_valid())
		if (RenderingServer *rs = RenderingServer::get_singleton()) rs->free_rid(instance);
}

void RiverCurtain::clear() {
	curtains.clear();
	mesh.unref();
	triangles = 0;
	sheet_surface = foam_surface = -1;
	if (instance.is_valid()) RenderingServer::get_singleton()->instance_set_base(instance, RID());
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

// Yours, or the addon's material for the foam where the falls land (river_fall_foam.tres); a plain white see-through one
// when missing.
Ref<Material> RiverCurtain::foam_material(const Ref<Material> &p_override) {
	if (p_override.is_valid()) return p_override;
	if (default_foam_mat.is_valid()) return default_foam_mat;
	static const char *PATH = "res://addons/terrain3d_scatter/materials/river_fall_foam.tres";
	if (ResourceLoader::get_singleton()->exists(PATH)) default_foam_mat = ResourceLoader::get_singleton()->load(PATH);
	if (default_foam_mat.is_null()) {
		Ref<StandardMaterial3D> s;
		s.instantiate();
		s->set_albedo(Color(0.92f, 0.94f, 0.95f, 0.5f));
		s->set_transparency(BaseMaterial3D::TRANSPARENCY_ALPHA);
		s->set_flag(BaseMaterial3D::FLAG_ALBEDO_FROM_VERTEX_COLOR, true); // (its alpha: how strong the foam is there)
		s->set_render_priority(1);
		default_foam_mat = s;
	}
	return default_foam_mat;
}

void RiverCurtain::update(Node3D *p_owner, const Ref<ArrayMesh> &p_water, const sc::GroundFn &p_ground, uint64_t p_ground_key,
		const std::vector<sc::FallSpec> &p_specs, const Ref<Material> &p_material, const Ref<Material> &p_foam_material, bool p_shown) {
	const bool has_water = p_water.is_valid() && p_water->get_surface_count() > 0;
	if (p_specs.empty() || (!has_water && !p_ground) || !p_owner || !p_owner->is_inside_tree()) {
		clear();
		built = false;
		built_key = 0;
		return;
	}
	RenderingServer *rs = RenderingServer::get_singleton();
	uint64_t key = mix(1469598103934665603ull, has_water ? p_water->get_rid().get_id() : 0);
	key = mix(key, p_ground_key);
	for (const sc::FallSpec &f : p_specs) {
		key = mix(key, (uint64_t)f.id);
		for (float v : { f.x, f.z, f.ux, f.uz, f.width, f.throw_dist, f.break_up, f.mist, f.thickness, f.river_width, f.discharge, (float)f.core_sheets,
				 (float)f.shell_sheets, (float)f.strand_sheets })
			key = mixf(key, v);
	}
	key = mix(key, p_material.is_valid() ? p_material->get_instance_id() : 0);
	key = mix(key, p_foam_material.is_valid() ? p_foam_material->get_instance_id() : 0);
	if (!built || key != built_key) { // the waterfalls: once per water mesh, terrain and settings
		clear();
		built = true;
		built_key = key;
		// the simulated water when there is some (its level, depth and speed over the lip); the terrain always (the edge,
		// where it lands): a Waterfall point over a cliff has its fall before, or without, a simulation
		sc::WaterGrid G;
		bool has_grid = false;
		if (has_water) {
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
				has_grid = sc::water_grid_from_mesh(v, c0, c1, G);
			}
		}
		for (const sc::FallSpec &f : p_specs) {
			sc::Curtain C;
			if (sc::make_fall_curtain(f, has_grid ? &G : nullptr, p_ground, C)) curtains.push_back(C);
		}
		if (!curtains.empty()) {
			// the waterfall mesh: its sheets (surface 0) and the churned foam where it lands (surface 1), each with its own
			// material
			sc::CurtainMesh F;
			const sc::CurtainMesh M = sc::build_curtain_mesh(curtains, has_grid ? &G : nullptr, sc::CurtainParams(), &F, p_ground);
			mesh.instantiate();
			triangles = 0;
			auto add = [&](const sc::CurtainMesh &S, const Ref<Material> &p_mat) {
				const int n = S.vertex_count();
				if (n == 0 || S.index.empty()) return;
				PackedVector3Array verts, norms;
				PackedVector2Array uv, uv2;
				PackedColorArray col;
				verts.resize(n);
				norms.resize(n);
				uv.resize(n);
				uv2.resize(n);
				col.resize(n);
				for (int i = 0; i < n; i++) {
					verts.set(i, Vector3(S.vert[i * 3], S.vert[i * 3 + 1], S.vert[i * 3 + 2]));
					norms.set(i, Vector3(S.normal[i * 3], S.normal[i * 3 + 1], S.normal[i * 3 + 2]));
					uv.set(i, Vector2(S.uv[i * 2], S.uv[i * 2 + 1]));
					uv2.set(i, Vector2(S.uv2[i * 2], S.uv2[i * 2 + 1]));
					col.set(i, Color(S.color[i * 4], S.color[i * 4 + 1], S.color[i * 4 + 2], S.color[i * 4 + 3]));
				}
				PackedInt32Array idx;
				idx.resize((int64_t)S.index.size());
				memcpy(idx.ptrw(), S.index.data(), S.index.size() * sizeof(int));
				Array arr;
				arr.resize(Mesh::ARRAY_MAX);
				arr[Mesh::ARRAY_VERTEX] = verts;
				arr[Mesh::ARRAY_NORMAL] = norms;
				arr[Mesh::ARRAY_TANGENT] = to_packed(S.tangent);
				arr[Mesh::ARRAY_TEX_UV] = uv;
				arr[Mesh::ARRAY_TEX_UV2] = uv2;
				arr[Mesh::ARRAY_COLOR] = col;
				arr[Mesh::ARRAY_CUSTOM0] = to_packed(S.custom0);
				if (S.custom1.size() == (size_t)n * 4) arr[Mesh::ARRAY_CUSTOM1] = to_packed(S.custom1);
				arr[Mesh::ARRAY_INDEX] = idx;
				uint64_t fmt = (uint64_t)Mesh::ARRAY_CUSTOM_RGBA_FLOAT << Mesh::ARRAY_FORMAT_CUSTOM0_SHIFT;
				if (S.custom1.size() == (size_t)n * 4) fmt |= (uint64_t)Mesh::ARRAY_CUSTOM_RGBA_FLOAT << Mesh::ARRAY_FORMAT_CUSTOM1_SHIFT;
				mesh->add_surface_from_arrays(Mesh::PRIMITIVE_TRIANGLES, arr, TypedArray<Array>(), Dictionary(), (BitField<Mesh::ArrayFormat>)fmt);
				mesh->surface_set_material(mesh->get_surface_count() - 1, p_mat);
				triangles += (int)S.index.size() / 3;
			};
			add(M, material(p_material));
			sheet_surface = M.index.empty() ? -1 : 0;
			foam_surface = F.index.empty() ? -1 : mesh->get_surface_count();
			add(F, foam_material(p_foam_material));
			if (mesh->get_surface_count() == 0) mesh.unref();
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
}

std::vector<sc::SprayEmitter> RiverCurtain::spray(float p_spacing) const {
	return curtains.empty() ? std::vector<sc::SprayEmitter>() : sc::curtain_spray(curtains, p_spacing);
}
