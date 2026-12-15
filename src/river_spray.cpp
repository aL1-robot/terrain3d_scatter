#include "river_spray.h"

#include <algorithm>
#include <cmath>
#include <cstring>

#include <godot_cpp/classes/mesh.hpp>
#include <godot_cpp/classes/node3d.hpp>
#include <godot_cpp/variant/utility_functions.hpp>

namespace {
Node *node_of(uint64_t p_id) {
	return p_id ? Object::cast_to<Node>(UtilityFunctions::instance_from_id((int64_t)p_id)) : nullptr;
}

// Particle nodes (GPUParticles3D, CPUParticles3D or anything with amount_ratio) emit in proportion to the place's
// strength, so a weak spot shows a little of the effect and a big fall all of it.
void scale_amount(Node *p_node, float p_ratio) {
	const Variant r = p_node->get("amount_ratio");
	if (r.get_type() == Variant::FLOAT) p_node->set("amount_ratio", (double)r * p_ratio);
	for (int i = 0; i < p_node->get_child_count(); i++) scale_amount(p_node->get_child(i), p_ratio);
}
} // namespace

RiverSpray::~RiverSpray() { clear(); }

void RiverSpray::clear() {
	for (uint64_t id : nodes)
		if (Node *n = node_of(id)) n->queue_free();
	nodes.clear();
	built = false;
}

void RiverSpray::update(Node *p_parent, const Ref<ArrayMesh> &p_mesh, const Ref<PackedScene> &p_scene, float p_spacing, bool p_shown,
		const std::vector<sc::Curtain> &p_curtains, const Ref<PackedScene> &p_fall_scene) {
	if (p_scene.is_null() || p_mesh.is_null() || p_mesh->get_surface_count() == 0 || !p_parent || !p_parent->is_inside_tree()) {
		clear();
		return;
	}
	const uint64_t id = p_mesh->get_rid().get_id();
	uint64_t ck = p_curtains.size();
	for (const sc::Curtain &c : p_curtains) {
		uint32_t b;
		memcpy(&b, &c.drop, 4);
		ck = ck * 1000003u ^ b ^ ((uint64_t)c.cols.size() << 32);
		memcpy(&b, &c.mist, 4);
		ck = ck * 1000003u ^ b;
		memcpy(&b, &c.throw_used, 4);
		ck = ck * 1000003u ^ b;
	}
	if (id != mesh_id || p_spacing != found_spacing || ck != found_curtains) { // the places: once per mesh and spacing
		const bool rescan = id != mesh_id || p_spacing != found_spacing; // (the water mesh's own: not when only a waterfall changed)
		mesh_id = id;
		found_spacing = p_spacing;
		found_curtains = ck;
		built = false;
		if (rescan) {
			found.clear();
			const Array a = p_mesh->surface_get_arrays(0);
			if (a.size() >= Mesh::ARRAY_MAX && a[Mesh::ARRAY_CUSTOM0].get_type() == Variant::PACKED_FLOAT32_ARRAY) {
				const PackedVector3Array pv = a[Mesh::ARRAY_VERTEX];
				const PackedVector3Array pn = a[Mesh::ARRAY_NORMAL].get_type() == Variant::PACKED_VECTOR3_ARRAY ? PackedVector3Array(a[Mesh::ARRAY_NORMAL]) : PackedVector3Array();
				const PackedFloat32Array p0 = a[Mesh::ARRAY_CUSTOM0];
				const PackedFloat32Array p1 = a[Mesh::ARRAY_CUSTOM1].get_type() == Variant::PACKED_FLOAT32_ARRAY ? PackedFloat32Array(a[Mesh::ARRAY_CUSTOM1]) : PackedFloat32Array();
				const PackedInt32Array pi = a[Mesh::ARRAY_INDEX].get_type() == Variant::PACKED_INT32_ARRAY ? PackedInt32Array(a[Mesh::ARRAY_INDEX]) : PackedInt32Array();
				std::vector<float> v((size_t)pv.size() * 3), nrm((size_t)pn.size() * 3), c0(p0.ptr(), p0.ptr() + p0.size()), c1(p1.ptr(), p1.ptr() + p1.size());
				for (int i = 0; i < pv.size(); i++) {
					v[i * 3] = pv[i].x;
					v[i * 3 + 1] = pv[i].y;
					v[i * 3 + 2] = pv[i].z;
				}
				for (int i = 0; i < pn.size(); i++) {
					nrm[i * 3] = pn[i].x;
					nrm[i * 3 + 1] = pn[i].y;
					nrm[i * 3 + 2] = pn[i].z;
				}
				std::vector<int> idx(pi.ptr(), pi.ptr() + pi.size());
				sc::SprayParams sp;
				sp.spacing = std::max(0.5f, p_spacing);
				found = sc::find_spray(v, nrm, c0, c1, idx, sp);
			}
		}
		emitters = found;
		if (!p_curtains.empty()) emitters = sc::merge_curtain_spray(found, sc::curtain_spray(p_curtains, std::max(0.5f, p_spacing)), p_curtains, std::max(0.5f, p_spacing));
	}
	if (!built || p_scene != built_scene || p_fall_scene != built_fall_scene) {
		clear();
		built_scene = p_scene;
		built_fall_scene = p_fall_scene;
		built = true;
		for (size_t e = 0; e < emitters.size(); e++) {
			const sc::SprayEmitter &m = emitters[e];
			const Ref<PackedScene> &scene = m.fall && p_fall_scene.is_valid() ? p_fall_scene : p_scene;
			Node *n = scene->instantiate();
			if (!n) continue;
			Node3D *n3 = Object::cast_to<Node3D>(n);
			if (!n3) { // the copies are placed in 3D: a scene whose root isn't a Node3D can't be
				if (!warned) UtilityFunctions::push_warning("TerrainPath ", p_parent->get_name(), ": water_spray_scene and water_fall_mist_scene need a 3D scene (its root a Node3D, e.g. GPUParticles3D); none placed from it.");
				warned = true;
				memdelete(n);
				continue;
			}
			n3->set_name(String("Spray") + String::num_int64((int64_t)e));
			n3->set_as_top_level(true); // world space: the path's own transform doesn't move them
			n3->set_meta("spray_strength", m.strength);
			n3->set_meta("spray_speed", m.speed);
			n3->set_meta("spray_radius", m.radius);
			scale_amount(n3, 0.25f + 0.75f * m.strength);
			p_parent->add_child(n3, false, Node::INTERNAL_MODE_BACK);
			const Vector3 down(m.fx, 0.f, m.fz);
			const Basis b = down.length_squared() > 1e-6f ? Basis::looking_at(down, Vector3(0, 1, 0)) : Basis(); // -Z downstream
			n3->set_global_transform(Transform3D(b, Vector3(m.x, m.y, m.z)));
			nodes.push_back(n3->get_instance_id());
		}
	}
	for (uint64_t nid : nodes)
		if (Node3D *n = Object::cast_to<Node3D>(node_of(nid))) n->set_visible(p_shown);
}
