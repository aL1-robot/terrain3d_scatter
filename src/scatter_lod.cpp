#include "scatter_lod.h"

#include <algorithm>
#include <cmath>
#include <map>
#include <vector>

#include <godot_cpp/classes/area3d.hpp>
#include <godot_cpp/classes/array_mesh.hpp>
#include <godot_cpp/classes/base_material3d.hpp>
#include <godot_cpp/classes/camera3d.hpp>
#include <godot_cpp/classes/collision_object3d.hpp>
#include <godot_cpp/classes/collision_shape3d.hpp>
#include <godot_cpp/classes/dir_access.hpp>
#include <godot_cpp/classes/editor_file_system.hpp>
#include <godot_cpp/classes/editor_interface.hpp>
#include <godot_cpp/classes/editor_toaster.hpp>
#include <godot_cpp/classes/engine.hpp>
#include <godot_cpp/classes/environment.hpp>
#include <godot_cpp/classes/image.hpp>
#include <godot_cpp/classes/image_texture.hpp>
#include <godot_cpp/classes/importer_mesh.hpp>
#include <godot_cpp/classes/material.hpp>
#include <godot_cpp/classes/mesh_instance3d.hpp>
#include <godot_cpp/classes/node3d.hpp>
#include <godot_cpp/classes/packed_scene.hpp>
#include <godot_cpp/classes/rendering_server.hpp>
#include <godot_cpp/classes/resource_loader.hpp>
#include <godot_cpp/classes/resource_saver.hpp>
#include <godot_cpp/classes/scene_tree.hpp>
#include <godot_cpp/classes/shader.hpp>
#include <godot_cpp/classes/shader_material.hpp>
#include <godot_cpp/classes/shape3d.hpp>
#include <godot_cpp/classes/static_body3d.hpp>
#include <godot_cpp/classes/sub_viewport.hpp>
#include <godot_cpp/classes/viewport_texture.hpp>
#include <godot_cpp/classes/window.hpp>
#include <godot_cpp/classes/world3d.hpp>
#include <godot_cpp/core/class_db.hpp>
#include <godot_cpp/variant/callable_method_pointer.hpp>
#include <godot_cpp/variant/utility_functions.hpp>

#include "core/auto_lod.h"
#include "core/leaf_reduce.h"
#include "core/lod_compare.h"
#include "core/voxel_shell.h"
#include "scatter_inspector.h"
#include "scatter_resources.h"
#include "scatter_wind.h"

using namespace godot;

static const char *META = "scatter_lod_original"; // on the Terrain3D mesh asset: what to put back
// impostors baked since 0.9 (depth, averaged normals; cut-out or alpha hash as the leaves); those baked before keep
// impostor.gdshader, which stays as it was
static const char *SHADER_PATH = "res://addons/terrain3d_scatter/materials/impostor_v2.gdshader";
static const char *SHADER_HASH_PATH = "res://addons/terrain3d_scatter/materials/impostor_v2_hash.gdshader";
// L2 voxel shell (its "impostor" prefix keeps it out of the wind materials, see scatter_wind.cpp)
static const char *SHELL_PATH = "res://addons/terrain3d_scatter/materials/impostor_shell.gdshader";
static const char *SHELL_HASH_PATH = "res://addons/terrain3d_scatter/materials/impostor_shell_hash.gdshader";

namespace {

sc::V3 to_v3(const Vector3 &v) { return { v.x, v.y, v.z }; }
Vector3 to_vec(const sc::V3 &v) { return Vector3(v.x, v.y, v.z); }

Transform3D relative_xform(Node *p_node, Node *p_root) {
	Transform3D t;
	for (Node *n = p_node; n && n != p_root; n = n->get_parent())
		if (Node3D *n3 = Object::cast_to<Node3D>(n)) t = n3->get_transform() * t;
	return t;
}

// Terrain3D's choice of the mesh it draws: the lowest "...LOD<digit>" MeshInstance3D, else the first one.
MeshInstance3D *drawn_mesh(Node *p_root) {
	MeshInstance3D *best = nullptr;
	int best_digit = 100;
	TypedArray<Node> lods = p_root->find_children("*LOD?", "MeshInstance3D", true, false);
	for (int i = 0; i < lods.size(); i++) {
		MeshInstance3D *m = Object::cast_to<MeshInstance3D>((Object *)lods[i]);
		if (!m) continue;
		const String n = m->get_name();
		const int d = (int)n.unicode_at(n.length() - 1) - '0';
		if (d >= 0 && d < best_digit) {
			best_digit = d;
			best = m;
		}
	}
	if (best) return best;
	if (MeshInstance3D *m = Object::cast_to<MeshInstance3D>(p_root)) return m;
	TypedArray<Node> all = p_root->find_children("*", "MeshInstance3D", true, false);
	return all.is_empty() ? nullptr : Object::cast_to<MeshInstance3D>((Object *)all[0]);
}

// p_src[order[i] * stride + c] for every i, c
template <typename PA>
PA gather(const PA &p_src, int p_stride, const std::vector<int> &p_order) {
	PA out;
	out.resize((int64_t)p_order.size() * p_stride);
	for (size_t i = 0; i < p_order.size(); i++)
		for (int c = 0; c < p_stride; c++) out.set((int64_t)i * p_stride + c, p_src[(int64_t)p_order[i] * p_stride + c]);
	return out;
}

// Surface arrays with only the vertices p_indices uses, re-indexed.
Array compact_surface(const Array &p_arrays, const PackedInt32Array &p_indices) {
	const PackedVector3Array verts = p_arrays[Mesh::ARRAY_VERTEX];
	const int64_t vc = verts.size();
	std::vector<int> remap((size_t)vc, -1), order;
	PackedInt32Array idx;
	idx.resize(p_indices.size());
	for (int64_t i = 0; i < p_indices.size(); i++) {
		const int v = p_indices[i];
		if (remap[v] < 0) {
			remap[v] = (int)order.size();
			order.push_back(v);
		}
		idx.set(i, remap[v]);
	}
	Array out;
	out.resize(Mesh::ARRAY_MAX);
	for (int k = 0; k < Mesh::ARRAY_MAX; k++) {
		const Variant a = p_arrays[k];
		if (k == Mesh::ARRAY_INDEX || a.get_type() == Variant::NIL) continue;
		switch (a.get_type()) {
			case Variant::PACKED_VECTOR3_ARRAY: {
				const PackedVector3Array s = a;
				out[k] = gather(s, (int)(s.size() / std::max<int64_t>(1, vc)), order);
			} break;
			case Variant::PACKED_VECTOR2_ARRAY: {
				const PackedVector2Array s = a;
				out[k] = gather(s, (int)(s.size() / std::max<int64_t>(1, vc)), order);
			} break;
			case Variant::PACKED_COLOR_ARRAY: {
				const PackedColorArray s = a;
				out[k] = gather(s, (int)(s.size() / std::max<int64_t>(1, vc)), order);
			} break;
			case Variant::PACKED_FLOAT32_ARRAY: {
				const PackedFloat32Array s = a;
				out[k] = gather(s, (int)(s.size() / std::max<int64_t>(1, vc)), order);
			} break;
			case Variant::PACKED_INT32_ARRAY: {
				const PackedInt32Array s = a;
				out[k] = gather(s, (int)(s.size() / std::max<int64_t>(1, vc)), order);
			} break;
			case Variant::PACKED_BYTE_ARRAY: {
				const PackedByteArray s = a;
				out[k] = gather(s, (int)(s.size() / std::max<int64_t>(1, vc)), order);
			} break;
			default:
				break;
		}
	}
	out[Mesh::ARRAY_INDEX] = idx;
	return out;
}

struct Level {
	Ref<ArrayMesh> mesh;
	float error = 0.f; // m, unscaled
	int triangles = 0;
	bool fewer_leaves = false; // L3: a leaf surface has fewer, larger cards
	int own = -1; // L4: the model's own level (the digit of its LOD<n> node), -1 = made here
};

// Cut-out transparency (or alpha hash): leaves.
bool is_cutout(const Ref<Material> &p_mat) {
	if (BaseMaterial3D *b = Object::cast_to<BaseMaterial3D>(p_mat.ptr())) return b->get_transparency() != BaseMaterial3D::TRANSPARENCY_DISABLED;
	if (ShaderMaterial *sm = Object::cast_to<ShaderMaterial>(p_mat.ptr())) return sm->get_shader().is_valid() && sm->get_shader()->get_code().contains("ALPHA");
	return false;
}

// The simplified levels of p_mesh (not the full mesh itself). L3 p_leaves: surfaces of leaf cards (cut-out material,
// many small separate pieces, which the simplifier can't reduce) keep fewer, larger cards instead (sc::reduce_leaves).
// Their error (how far a grown card's edge moves) counts p_leaf_scale times (lod_pixel_error / lod_leaf_pixel_error):
// thinning leaves keeps the crown's look (same coverage, same leaves), so it may move edges further than a simplifier.
// p_leaf_error_at > 0 (lod_leaf_distance): the scale is chosen instead so the first leaf step's error is that (it then
// switches in at that distance); the sparser steps keep their spacing after it.
std::vector<Level> simplify(const Ref<Mesh> &p_mesh, const Ref<Material> &p_override, bool p_leaves, float p_leaf_scale, float p_leaf_error_at, int p_levels, int &r_full_triangles) {
	r_full_triangles = 0;
	std::vector<Level> out;
	Ref<ImporterMesh> im;
	im.instantiate();
	std::vector<int> full;
	std::vector<int> surf; // surface index in the source mesh
	ArrayMesh *am = Object::cast_to<ArrayMesh>(p_mesh.ptr());
	for (int s = 0; s < p_mesh->get_surface_count(); s++) {
		if (am && am->surface_get_primitive_type(s) != Mesh::PRIMITIVE_TRIANGLES) continue;
		Array arr = p_mesh->surface_get_arrays(s);
		const PackedVector3Array v = arr[Mesh::ARRAY_VERTEX];
		if (v.is_empty()) continue;
		PackedInt32Array idx = arr[Mesh::ARRAY_INDEX];
		if (idx.is_empty()) { // not indexed: one index per vertex
			idx.resize(v.size());
			for (int64_t i = 0; i < v.size(); i++) idx.set(i, (int)i);
			arr[Mesh::ARRAY_INDEX] = idx;
		}
		const uint64_t flags = am ? (am->surface_get_format(s) & ~(uint64_t)((1 << Mesh::ARRAY_MAX) - 1)) : 0;
		im->add_surface(Mesh::PRIMITIVE_TRIANGLES, arr, TypedArray<Array>(), Dictionary(), p_mesh->surface_get_material(s), String(), flags);
		full.push_back((int)idx.size());
		surf.push_back(s);
		r_full_triangles += (int)idx.size() / 3;
	}
	if (full.empty() || p_levels <= 0) return out;
	im->generate_lods(25.f, 60.f, Array());
	std::vector<std::vector<sc::LodStep>> steps(full.size());
	for (int s = 0; s < (int)full.size(); s++)
		for (int l = 0; l < im->get_surface_lod_count(s); l++)
			steps[s].push_back({ 2.f * im->get_surface_lod_size(s, l), (int)im->get_surface_lod_indices(s, l).size() }); // 2x: the measured error is up to twice the reported size
	std::vector<std::vector<sc::LeafLevel>> leaves(full.size());
	for (int s = 0; s < (int)full.size() && p_leaves; s++) {
		if (!is_cutout(p_override.is_valid() ? p_override : im->get_surface_material(s))) continue;
		const Array arr = im->get_surface_arrays(s);
		const PackedVector3Array v = arr[Mesh::ARRAY_VERTEX];
		const PackedInt32Array ix = arr[Mesh::ARRAY_INDEX];
		std::vector<sc::V3> pos((size_t)v.size());
		for (int64_t i = 0; i < v.size(); i++) pos[(size_t)i] = to_v3(v[i]);
		const std::vector<int> idx(ix.ptr(), ix.ptr() + ix.size());
		const sc::LeafCards cards = sc::find_cards(pos, idx);
		if (!sc::is_leaf_cards(cards, (int)idx.size() / 3)) continue;
		leaves[s] = sc::reduce_leaves(pos, idx, cards, { 0.5f, 0.25f, 0.125f });
	}
	if (p_leaf_error_at > 0.f) { // the first leaf step of any surface lands at the distance set
		float first = 0.f;
		for (const std::vector<sc::LeafLevel> &lf : leaves)
			if (!lf.empty() && lf[0].error > 0.f) first = first > 0.f ? std::min(first, lf[0].error) : lf[0].error;
		if (first > 0.f) p_leaf_scale = p_leaf_error_at / first;
	}
	for (int s = 0; s < (int)full.size(); s++) {
		if (leaves[s].empty()) continue;
		steps[s].clear();
		for (const sc::LeafLevel &L : leaves[s]) steps[s].push_back({ L.error * p_leaf_scale, (int)L.idx.size() });
	}
	for (const sc::LodLevel &L : sc::pick_lod_levels(full, steps, p_levels)) {
		Level lv;
		lv.mesh.instantiate();
		lv.error = L.error;
		lv.triangles = L.indices / 3;
		for (int s = 0; s < (int)full.size(); s++) {
			Array arr = im->get_surface_arrays(s);
			PackedInt32Array idx = L.pick[s] < 0 ? PackedInt32Array(arr[Mesh::ARRAY_INDEX]) : PackedInt32Array();
			if (L.pick[s] >= 0 && !leaves[s].empty()) { // fewer cards, grown
				const sc::LeafLevel &lf = leaves[s][L.pick[s]];
				PackedVector3Array v;
				v.resize((int64_t)lf.pos.size());
				for (size_t i = 0; i < lf.pos.size(); i++) v.set((int64_t)i, to_vec(lf.pos[i]));
				arr = arr.duplicate();
				arr[Mesh::ARRAY_VERTEX] = v;
				idx.resize((int64_t)lf.idx.size());
				for (size_t i = 0; i < lf.idx.size(); i++) idx.set((int64_t)i, lf.idx[i]);
				lv.fewer_leaves = true;
			} else if (L.pick[s] >= 0)
				idx = im->get_surface_lod_indices(s, L.pick[s]);
			const uint64_t flags = am ? (am->surface_get_format(surf[s]) & ~(uint64_t)((1 << Mesh::ARRAY_MAX) - 1)) : 0;
			lv.mesh->add_surface_from_arrays(Mesh::PRIMITIVE_TRIANGLES, compact_surface(arr, idx), Array(), Dictionary(), flags);
			lv.mesh->surface_set_material(s, im->get_surface_material(s));
			if (am) lv.mesh->surface_set_name(s, am->surface_get_name(surf[s]));
		}
		out.push_back(lv);
	}
	return out;
}

// L4 one surface as engine-free arrays (triangles only)
void surface_arrays(const Ref<Mesh> &p_mesh, int p_surface, std::vector<sc::V3> &r_pos, std::vector<int> &r_idx) {
	const Array arr = p_mesh->surface_get_arrays(p_surface);
	const PackedVector3Array v = arr[Mesh::ARRAY_VERTEX];
	const PackedInt32Array ix = arr[Mesh::ARRAY_INDEX];
	const int64_t base = (int64_t)r_pos.size();
	for (int64_t i = 0; i < v.size(); i++) r_pos.push_back(to_v3(v[i]));
	if (ix.is_empty())
		for (int64_t i = 0; i + 2 < v.size(); i += 3) r_idx.insert(r_idx.end(), { (int)(base + i), (int)(base + i + 1), (int)(base + i + 2) });
	else
		for (int64_t i = 0; i < ix.size(); i++) r_idx.push_back((int)(base + ix[i]));
}

int mesh_triangles(const Ref<Mesh> &p_mesh) {
	int n = 0;
	for (int s = 0; s < p_mesh->get_surface_count(); s++) {
		const Array arr = p_mesh->surface_get_arrays(s);
		const PackedInt32Array ix = arr[Mesh::ARRAY_INDEX];
		n += ix.is_empty() ? (int)PackedVector3Array(arr[Mesh::ARRAY_VERTEX]).size() / 3 : (int)ix.size() / 3;
	}
	return n;
}

// L4 the model's own LOD levels: the other "...LOD<digit>" meshes of its scene (Terrain3D draws them as LOD1, LOD2 ...
// when no LODs are generated), at the drawn mesh's place. Their error is measured against the full mesh
// (sc::lod_level_error, per surface when the surfaces match, else as a whole). In a mesh with leaf cards it counts
// p_leaf_scale times (lod_leaf_pixel_error, as the thinned leaves): a tree's own levels drop branches inside the crown,
// geometrically far off but hidden among the leaves. They join the simplified levels in p_levels; per error, only a
// level with at most 4/5 of the triangles of the closer one is kept, so whichever is cheaper for its error wins.
void add_model_levels(Node *p_src, MeshInstance3D *p_drawn, const Ref<Mesh> &p_full, const Ref<Material> &p_override, float p_leaf_scale, int p_full_tris, int p_max, std::vector<Level> &r_levels, PackedStringArray &r_notes) {
	if (!p_src || !p_drawn || p_full.is_null() || p_max <= 0) return;
	const Transform3D at = relative_xform(p_drawn, p_src);
	bool leaves = false;
	for (int s = 0; s < p_full->get_surface_count(); s++) leaves = leaves || is_cutout(p_override.is_valid() ? p_override : p_full->surface_get_material(s));
	std::vector<std::vector<sc::V3>> full_pos((size_t)p_full->get_surface_count());
	std::vector<std::vector<int>> full_idx((size_t)p_full->get_surface_count());
	for (int s = 0; s < p_full->get_surface_count(); s++) surface_arrays(p_full, s, full_pos[(size_t)s], full_idx[(size_t)s]);
	std::vector<Level> own;
	TypedArray<Node> found = p_src->find_children("*LOD?", "MeshInstance3D", true, false);
	for (int i = 0; i < found.size(); i++) {
		MeshInstance3D *m = Object::cast_to<MeshInstance3D>((Object *)found[i]);
		if (!m || m == p_drawn) continue;
		const String n = m->get_name();
		const int digit = (int)n.unicode_at(n.length() - 1) - '0';
		Ref<ArrayMesh> mesh = m->get_mesh();
		if (mesh.is_null()) continue;
		if (!relative_xform(m, p_src).is_equal_approx(at)) {
			r_notes.push_back(String("model's ") + n + String(" not used: placed differently from the full mesh"));
			continue;
		}
		const int tris = mesh_triangles(mesh);
		if (tris >= p_full_tris || tris == 0) continue;
		float err = 0.f;
		if (mesh->get_surface_count() == p_full->get_surface_count()) {
			for (int s = 0; s < mesh->get_surface_count(); s++) {
				std::vector<sc::V3> pos;
				std::vector<int> idx;
				surface_arrays(mesh, s, pos, idx);
				err = std::max(err, sc::lod_level_error(full_pos[(size_t)s], full_idx[(size_t)s], pos, idx));
			}
		} else { // surfaces don't match: compare the whole meshes
			std::vector<sc::V3> pa, pb;
			std::vector<int> ia, ib;
			for (int s = 0; s < p_full->get_surface_count(); s++) surface_arrays(p_full, s, pa, ia);
			for (int s = 0; s < mesh->get_surface_count(); s++) surface_arrays(mesh, s, pb, ib);
			err = sc::lod_level_error(pa, ia, pb, ib);
		}
		Level lv;
		lv.mesh = mesh;
		lv.error = err * (leaves ? p_leaf_scale : 1.f);
		lv.triangles = tris;
		lv.own = digit;
		own.push_back(lv);
	}
	if (own.empty()) return;
	r_levels.insert(r_levels.end(), own.begin(), own.end());
	std::stable_sort(r_levels.begin(), r_levels.end(), [](const Level &a, const Level &b) { return a.error < b.error; });
	std::vector<Level> kept;
	int prev = p_full_tris;
	for (const Level &lv : r_levels) {
		if ((int)kept.size() >= p_max) break;
		if (lv.triangles > 0.8f * prev) continue;
		prev = lv.triangles;
		kept.push_back(lv);
	}
	r_levels = kept;
}

struct Impostor {
	Ref<Image> albedo, normal;
	Vector3 center;
	float radius = 1.f;
	bool depth = false; // I1: the normal atlas' alpha holds each view's depth
	// L2 for the voxel shell only (not saved): per atlas texel, the depth of the nearest surface any of its supersamples
	// shows (-2: none). The atlas' depth is their average, which lies behind a sparse leaf in front of others.
	std::vector<float> nearest;
};

// p_inner_shade 0..1: the albedo darkens by up to this much deep inside the silhouette (a crown shades itself; a flat
// card can't).
void inner_shade(const Ref<Image> &p_albedo, int p_views, int p_res, float p_inner_shade) {
	if (p_inner_shade <= 0.f) return;
	const int W = p_views * p_res, F = p_res;
	PackedByteArray px = p_albedo->get_data();
	uint8_t *a = px.ptrw();
	std::vector<float> d((size_t)F * F);
	const float D = 1.4142f, reach = 0.12f * F; // full shade this far (in texels) from the edge
	for (int fj = 0; fj < p_views; fj++)
		for (int fi = 0; fi < p_views; fi++) {
			auto at = [&](int x, int y) -> uint8_t * { return a + (((int64_t)(fj * F + y) * W) + fi * F + x) * 4; };
			for (int y = 0; y < F; y++)
				for (int x = 0; x < F; x++) d[(size_t)y * F + x] = at(x, y)[3] >= 128 ? 1e9f : 0.f;
			auto g = [&](int x, int y) { return (x < 0 || y < 0 || x >= F || y >= F) ? 0.f : d[(size_t)y * F + x]; };
			for (int y = 0; y < F; y++) // two-pass chamfer distance to the nearest empty texel
				for (int x = 0; x < F; x++) {
					float &c = d[(size_t)y * F + x];
					if (c > 0.f) c = std::min({ c, g(x - 1, y) + 1.f, g(x, y - 1) + 1.f, g(x - 1, y - 1) + D, g(x + 1, y - 1) + D });
				}
			for (int y = F - 1; y >= 0; y--)
				for (int x = F - 1; x >= 0; x--) {
					float &c = d[(size_t)y * F + x];
					if (c > 0.f) c = std::min({ c, g(x + 1, y) + 1.f, g(x, y + 1) + 1.f, g(x + 1, y + 1) + D, g(x - 1, y + 1) + D });
				}
			for (int y = 0; y < F; y++)
				for (int x = 0; x < F; x++) {
					const float t = std::min(1.f, d[(size_t)y * F + x] / reach);
					const float k = 1.f - p_inner_shade * t * t * (3.f - 2.f * t);
					uint8_t *p = at(x, y);
					for (int c = 0; c < 3; c++) p[c] = (uint8_t)std::lround(p[c] * k);
				}
		}
	p_albedo->set_data(W, W, false, Image::FORMAT_RGBA8, px);
}

// Renders p_views x p_views views of the mesh (each p_res pixels, rendered up to 4x larger): albedo with Godot's
// unshaded debug view, normals from the normal buffer debug view (view-space normals, rgb * 2 - 1; their average kept
// to object space with its length), and the depth of what each view shows (normal atlas alpha, see I1 below).
String bake_impostor(const Ref<Mesh> &p_mesh, const Ref<Material> &p_override, int p_views, int p_res, bool p_hemi, Impostor &r) {
	SceneTree *tree = Object::cast_to<SceneTree>(Engine::get_singleton()->get_main_loop());
	if (!tree || !tree->get_root()) return "no scene tree to render in";
	// the views are centred on the bounding box and wide enough for the farthest vertex (tighter than the box's corner)
	const AABB ab = p_mesh->get_aabb();
	r.center = ab.get_center();
	float far2 = 0.f;
	for (int s = 0; s < p_mesh->get_surface_count(); s++) {
		const Array arr = p_mesh->surface_get_arrays(s);
		const PackedVector3Array v = arr[Mesh::ARRAY_VERTEX];
		for (int64_t i = 0; i < v.size(); i++) far2 = std::max(far2, (v[i] - r.center).length_squared());
	}
	r.radius = std::max(0.01f, far2 > 0.f ? std::sqrt(far2) * 1.01f : 0.5f * ab.size.length());
	const float R = r.radius;
	const int N = p_views, F = p_res, total = N * N;
	// I2: each view is rendered up to 4 times as large and averaged down (sc::downsample_view): leaves that cover part
	// of a texel give partial alpha instead of all or nothing, which is what made the crown blotchy (and alpha-hash
	// foliage noisy), and the normals' spread within a texel is measured (below). Very large atlases render at their
	// own size.
	const int S = std::min(4, std::max(1, 6144 / (N * F))), H = F * S;
	const int batch = std::max(1, std::min(total, (int)(36LL * 256 * 256 / ((int64_t)H * H)))); // about 2.4 Mpx of viewports at once

	// I1: the depth pass. A black object in depth fog shows the fog, a smoothstep of the distance to the camera
	// (sc::fog_to_distance): the depth of what each material really draws, its own cut-outs and alpha hash included.
	Ref<Environment> env;
	env.instantiate();
	env->set_background(Environment::BG_CLEAR_COLOR);
	env->set_ambient_source(Environment::AMBIENT_SOURCE_COLOR);
	env->set_ambient_light_color(Color(0, 0, 0));
	env->set_ambient_light_energy(0.f);
	env->set_reflection_source(Environment::REFLECTION_SOURCE_DISABLED);
	env->set_tonemapper(Environment::TONE_MAPPER_LINEAR);
	env->set_fog_enabled(true);
	env->set_fog_mode(Environment::FOG_MODE_DEPTH);
	env->set_fog_light_color(Color(1, 1, 1));
	env->set_fog_light_energy(1.f);
	env->set_fog_density(1.f);
	env->set_fog_sun_scatter(0.f);
	env->set_fog_aerial_perspective(0.f);
	env->set_fog_sky_affect(0.f);
	env->set_fog_height_density(0.f);
	env->set_fog_depth_curve(1.f);
	const float fog_begin = 0.5f * R, fog_end = 3.5f * R; // the object is 1..3.3 radii from the camera
	env->set_fog_depth_begin(fog_begin);
	env->set_fog_depth_end(fog_end);

	Node *holder = memnew(Node);
	tree->get_root()->add_child(holder);
	Ref<World3D> world;
	world.instantiate();
	std::vector<SubViewport *> vps;
	std::vector<Camera3D *> cams;
	for (int b = 0; b < batch; b++) {
		SubViewport *vp = memnew(SubViewport);
		vp->set_size(Vector2i(H, H));
		vp->set_world_3d(world);
		vp->set_transparent_background(true);
		vp->set_update_mode(SubViewport::UPDATE_ALWAYS);
		// plain rendering whatever the project uses: FSR 2 (and TAA) lose the alpha channel and blend frames over time,
		// MSAA / screen-space AA blur the edges, and Godot's own mesh LOD would capture a reduced mesh
		vp->set_scaling_3d_mode(Viewport::SCALING_3D_MODE_BILINEAR);
		vp->set_scaling_3d_scale(1.f);
		vp->set_msaa_3d(Viewport::MSAA_DISABLED);
		vp->set_screen_space_aa(Viewport::SCREEN_SPACE_AA_DISABLED);
		vp->set_use_taa(false);
		vp->set_use_debanding(false);
		vp->set_mesh_lod_threshold(0.f);
		vp->set_use_occlusion_culling(false);
		holder->add_child(vp);
		Camera3D *cam = memnew(Camera3D);
		cam->set_projection(Camera3D::PROJECTION_ORTHOGONAL);
		cam->set_size(2.f * R);
		cam->set_near(0.01f * R);
		cam->set_far(4.f * R);
		vp->add_child(cam);
		cam->set_current(true);
		vps.push_back(vp);
		cams.push_back(cam);
	}
	MeshInstance3D *mi = memnew(MeshInstance3D);
	mi->set_mesh(p_mesh);
	if (p_override.is_valid()) mi->set_material_override(p_override);
	vps[0]->add_child(mi);

	RenderingServer *rs = RenderingServer::get_singleton();
	const int W = N * F;
	PackedByteArray abytes, nbytes;
	abytes.resize((int64_t)W * W * 4);
	abytes.fill(0);
	nbytes.resize((int64_t)W * W * 4);
	nbytes.fill(0);
	std::vector<uint8_t> cover_hi((size_t)total * H * H, 0); // alpha of the albedo pass: what the other passes average over
	std::vector<float> depth((size_t)W * W, 0.f), hi((size_t)H * H * 4), lo((size_t)F * F * 4);
	int depth_mid = 0, depth_covered = 0; // how many covered texels got a depth inside the fog's range
	for (int pass = 0; pass < 3; pass++) {
		for (int b = 0; b < batch; b++) {
			vps[b]->set_debug_draw(pass == 0 ? Viewport::DEBUG_DRAW_UNSHADED : pass == 1 ? Viewport::DEBUG_DRAW_NORMAL_BUFFER : Viewport::DEBUG_DRAW_DISABLED);
			vps[b]->set_use_hdr_2d(pass > 0); // normals and fog as they are (no conversion to sRGB)
			cams[b]->set_environment(pass == 2 ? env : Ref<Environment>());
		}
		bool warmed = false;
		for (int start = 0; start < total; start += batch) {
			for (int b = 0; b < batch; b++) {
				const int k = std::min(start + b, total - 1);
				const sc::V3 d = sc::view_direction(k % N, k / N, N, p_hemi);
				sc::V3 x, y;
				sc::frame_basis(d, x, y);
				// straight to the rendering server: a node's transform change only reaches it at the end of the frame,
				// after this forced draw
				const Transform3D xf(Basis(to_vec(x), to_vec(y), to_vec(d)), r.center + to_vec(d) * (2.f * R));
				cams[b]->set_transform(xf);
				rs->camera_set_transform(cams[b]->get_camera_rid(), xf);
			}
			if (!warmed) { // each pass draws with other shader variants: one frame for them first
				rs->force_draw(false, 0.0);
				warmed = true;
			}
			rs->force_draw(false, 0.0);
			for (int b = 0; b < batch && start + b < total; b++) {
				const int k = start + b, i = k % N, j = k / N;
				Ref<Image> img = vps[b]->get_texture()->get_image();
				if (img.is_null() || img->get_width() != H) continue;
				img->convert(Image::FORMAT_RGBAF);
				const PackedByteArray raw = img->get_data();
				const float *px = reinterpret_cast<const float *>(raw.ptr());
				uint8_t *cov = cover_hi.data() + (size_t)k * H * H;
				for (int q = 0; q < H * H; q++) {
					const float *p = px + (size_t)q * 4;
					float *o = hi.data() + (size_t)q * 4;
					if (pass == 0) {
						for (int c = 0; c < 4; c++) o[c] = p[c];
						cov[q] = (uint8_t)std::lround(std::min(1.f, std::max(0.f, p[3])) * 255.f);
						continue;
					}
					o[3] = cov[q] / 255.f;
					if (pass == 1) {
						for (int c = 0; c < 3; c++) o[c] = p[c];
						continue;
					}
					// the distance to the camera (fog) to the depth along the view: the camera is 2 R from the centre
					const float dist = sc::fog_to_distance(p[0], fog_begin, fog_end);
					const float ox = (((q % H) + 0.5f) / H * 2.f - 1.f) * R, oy = (((q / H) + 0.5f) / H * 2.f - 1.f) * R;
					const float along = std::sqrt(std::max(0.f, dist * dist - ox * ox - oy * oy));
					o[0] = std::min(1.f, std::max(-1.f, (2.f * R - along) / R));
					if (cov[q] >= 128) {
						depth_covered++;
						depth_mid += p[0] > 0.002f && p[0] < 0.998f;
					}
				}
				if (pass == 2) { // L2: the nearest covered supersample of each texel
					if (r.nearest.empty()) r.nearest.assign((size_t)W * W, -2.f);
					for (int py = 0; py < F; py++)
						for (int qx = 0; qx < F; qx++) {
							float zn = -2.f;
							for (int sy = 0; sy < S; sy++)
								for (int sx = 0; sx < S; sx++) {
									const int q = (py * S + sy) * H + qx * S + sx;
									if (cov[q] >= 128) zn = std::max(zn, hi[(size_t)q * 4]);
								}
							r.nearest[((size_t)(j * F + py) * W) + i * F + qx] = zn;
						}
				}
				sc::downsample_view(hi.data(), F, S, lo.data());
				const sc::V3 d = sc::view_direction(i, j, N, p_hemi);
				sc::V3 x, y;
				sc::frame_basis(d, x, y);
				for (int py = 0; py < F; py++)
					for (int qx = 0; qx < F; qx++) {
						const float *l = lo.data() + ((size_t)py * F + qx) * 4;
						const int64_t at = ((int64_t)(j * F + py) * W) + i * F + qx;
						if (pass == 0) {
							uint8_t *o = abytes.ptrw() + at * 4;
							for (int c = 0; c < 4; c++) o[c] = (uint8_t)std::lround(std::min(1.f, std::max(0.f, l[c])) * 255.f);
						} else if (pass == 1) { // view-space normals (rgb * 2 - 1) to object space
							// I3: their average keeps its length: short where the leaves in the texel face many ways (the
							// shader then lights it as softly as the mesh's leaves average out, instead of as one surface)
							const float vx = l[0] * 2.f - 1.f, vy = l[1] * 2.f - 1.f, vz = l[2] * 2.f - 1.f;
							sc::V3 n = { x.x * vx + y.x * vy + d.x * vz, x.y * vx + y.y * vy + d.y * vz, x.z * vx + y.z * vy + d.z * vz };
							const float len = std::sqrt(sc::dot(n, n));
							n = len > 1.f ? sc::normalized(n) : len < 1e-3f ? d : n;
							uint8_t *o = nbytes.ptrw() + at * 4;
							o[0] = (uint8_t)std::lround((n.x * 0.5f + 0.5f) * 255.f);
							o[1] = (uint8_t)std::lround((n.y * 0.5f + 0.5f) * 255.f);
							o[2] = (uint8_t)std::lround((n.z * 0.5f + 0.5f) * 255.f);
						} else {
							depth[(size_t)at] = l[0];
						}
					}
			}
		}
	}
	holder->queue_free();
	r.albedo = Image::create_from_data(W, W, false, Image::FORMAT_RGBA8, abytes);
	// the normals take the albedo's coverage, then both spread their colour into the empty texels around the
	// object (so filtering and mipmaps don't pull in black)
	uint8_t *dst = nbytes.ptrw();
	const uint8_t *asrc = abytes.ptr();
	for (int64_t i = 3; i < nbytes.size(); i += 4) dst[i] = asrc[i];
	r.normal = Image::create_from_data(W, W, false, Image::FORMAT_RGBA8, nbytes);
	r.normal->fix_alpha_edges();
	// I1: the normal atlas' alpha (unused until now) holds the depth: 0.5 + 0.5 z, empty texels that of the nearest
	// covered one. Only when the fog came through (a renderer without depth fog leaves it black: no depth then).
	r.depth = depth_covered > 0 && depth_mid > 0.9f * depth_covered;
	if (!r.depth) {
		r.nearest.clear();
		UtilityFunctions::push_warning("Terrain3D Scatter: the impostor's depth could not be baked (", depth_mid, " of ", depth_covered, " texels): it blends its views without depth correction.");
		return String();
	}
	nbytes = r.normal->get_data();
	dst = nbytes.ptrw();
	std::vector<float> tile((size_t)F * F);
	std::vector<uint8_t> covered((size_t)F * F);
	for (int j = 0; j < N; j++)
		for (int i = 0; i < N; i++) {
			for (int py = 0; py < F; py++)
				for (int qx = 0; qx < F; qx++) {
					const int64_t at = ((int64_t)(j * F + py) * W) + i * F + qx;
					tile[(size_t)py * F + qx] = depth[(size_t)at];
					covered[(size_t)py * F + qx] = asrc[at * 4 + 3] > 0;
				}
			sc::fill_from_nearest(tile, covered, F, F);
			for (int py = 0; py < F; py++)
				for (int qx = 0; qx < F; qx++) {
					const int64_t at = ((int64_t)(j * F + py) * W) + i * F + qx;
					dst[at * 4 + 3] = (uint8_t)std::lround((tile[(size_t)py * F + qx] * 0.5f + 0.5f) * 255.f);
				}
		}
	r.normal = Image::create_from_data(W, W, false, Image::FORMAT_RGBA8, nbytes);
	return String(); // the albedo's edges are fixed after inner_shade (finish_texture)
}

// p_coverage: the alpha is coverage (the colour spreads into the empty texels around the object, so filtering and
// mipmaps don't pull in black); else it is data (the normal atlas' depth), left as it is. p_alpha_cut >= 0: it is cut
// out at that value, and its mipmaps keep the coverage (sc::keep_alpha_coverage); alpha hash keeps the plain average.
Ref<ImageTexture> finish_texture(const Ref<Image> &p_img, bool p_compress, bool p_srgb, int p_views, bool p_coverage, float p_alpha_cut) {
	if (p_coverage) p_img->fix_alpha_edges();
	p_img->generate_mipmaps();
	if (p_alpha_cut >= 0.f && p_img->get_format() == Image::FORMAT_RGBA8) {
		PackedByteArray data = p_img->get_data();
		std::vector<uint8_t *> levels;
		std::vector<int> sizes;
		for (int k = 0; k <= p_img->get_mipmap_count(); k++) {
			levels.push_back(data.ptrw() + p_img->get_mipmap_offset(k));
			sizes.push_back(std::max(1, p_img->get_width() >> k));
		}
		sc::keep_alpha_coverage(levels, sizes, p_views, p_alpha_cut);
		p_img->set_data(p_img->get_width(), p_img->get_height(), true, Image::FORMAT_RGBA8, data);
	}
	if (p_compress) {
		Ref<Image> c = p_img->duplicate();
		if (c->compress(Image::COMPRESS_BPTC, p_srgb ? Image::COMPRESS_SOURCE_SRGB : Image::COMPRESS_SOURCE_GENERIC) == OK ||
				(c = p_img->duplicate(), c->compress(Image::COMPRESS_S3TC, p_srgb ? Image::COMPRESS_SOURCE_SRGB : Image::COMPRESS_SOURCE_GENERIC) == OK))
			return ImageTexture::create_from_image(c);
	}
	return ImageTexture::create_from_image(p_img);
}

// Does any material of the mesh (or the override) use backlight (p_what 0: leaves let light through) or cut-out
// transparency (1: foliage, whose crown shades itself)?
bool materials_use(const Ref<Mesh> &p_mesh, const Ref<Material> &p_override, int p_what) {
	auto check = [p_what](const Ref<Material> &m) {
		if (BaseMaterial3D *b = Object::cast_to<BaseMaterial3D>(m.ptr()))
			return p_what == 0 ? b->get_feature(BaseMaterial3D::FEATURE_BACKLIGHT) : b->get_transparency() != BaseMaterial3D::TRANSPARENCY_DISABLED;
		if (ShaderMaterial *sm = Object::cast_to<ShaderMaterial>(m.ptr())) {
			Ref<Shader> sh = sm->get_shader();
			return sh.is_valid() && sh->get_code().contains(p_what == 0 ? "BACKLIGHT" : "ALPHA");
		}
		return false;
	};
	if (p_override.is_valid()) return check(p_override);
	for (int s = 0; s < p_mesh->get_surface_count(); s++)
		if (check(p_mesh->surface_get_material(s))) return true;
	return false;
}

// I3 how the leaves take light, so the impostor is lit like the mesh: the specular, roughness and backlight of the
// foliage material (cut-out transparency, the most triangles), else of the largest surface. Leaves often have no
// specular and strong backlight (light through the leaves on the shadow side); a default impostor (specular 0.5, no
// backlight) shows a sun highlight on one side and a black other side.
struct ImpostorLook {
	float specular = 0.5f, roughness = 0.85f;
	Color backlight_color = Color(0, 0, 0); // constant part
	float backlight = 0.f; // times the impostor's albedo (a backlight texture: usually the leaf texture)
	bool alpha_hash = false; // the leaves use alpha hash: so does the impostor (partly see-through, as the mesh)
};
ImpostorLook impostor_look(const Ref<Mesh> &p_mesh, const Ref<Material> &p_override) {
	auto is_cutout = [](const Ref<Material> &m) {
		if (BaseMaterial3D *b = Object::cast_to<BaseMaterial3D>(m.ptr())) return b->get_transparency() != BaseMaterial3D::TRANSPARENCY_DISABLED;
		if (ShaderMaterial *sm = Object::cast_to<ShaderMaterial>(m.ptr())) return sm->get_shader().is_valid() && sm->get_shader()->get_code().contains("ALPHA");
		return false;
	};
	Ref<Material> pick = p_override;
	if (pick.is_null()) {
		int64_t best = -1;
		for (int pass = 0; pass < 2 && pick.is_null(); pass++) // foliage first, then anything
			for (int s = 0; s < p_mesh->get_surface_count(); s++) {
				const Ref<Material> m = p_mesh->surface_get_material(s);
				if (m.is_null() || (pass == 0 && !is_cutout(m))) continue;
				const Array arr = p_mesh->surface_get_arrays(s);
				const PackedInt32Array idx = arr[Mesh::ARRAY_INDEX];
				const int64_t n = idx.is_empty() ? PackedVector3Array(arr[Mesh::ARRAY_VERTEX]).size() : idx.size();
				if (n > best) {
					best = n;
					pick = m;
				}
			}
	}
	ImpostorLook l;
	if (BaseMaterial3D *b = Object::cast_to<BaseMaterial3D>(pick.ptr())) {
		l.alpha_hash = b->get_transparency() == BaseMaterial3D::TRANSPARENCY_ALPHA_HASH;
		l.specular = b->get_specular();
		l.roughness = b->get_roughness();
		if (b->get_feature(BaseMaterial3D::FEATURE_BACKLIGHT)) {
			l.backlight_color = b->get_backlight();
			l.backlight = b->get_texture(BaseMaterial3D::TEXTURE_BACKLIGHT).is_valid() ? 1.f : 0.f;
		}
	} else if (ShaderMaterial *sm = Object::cast_to<ShaderMaterial>(pick.ptr())) {
		// Godot's own converted StandardMaterial3D shaders (and many hand-written ones) use these names
		const Variant sp = sm->get_shader_parameter("specular"), ro = sm->get_shader_parameter("roughness");
		if (sp.get_type() == Variant::FLOAT) l.specular = sp;
		l.alpha_hash = sm->get_shader().is_valid() && sm->get_shader()->get_code().contains("ALPHA_HASH_SCALE");
		if (ro.get_type() == Variant::FLOAT) l.roughness = ro;
		if (sm->get_shader().is_valid() && sm->get_shader()->get_code().contains("BACKLIGHT")) {
			const Variant bc = sm->get_shader_parameter("backlight");
			const Ref<Texture> bt = sm->get_shader_parameter("texture_backlight");
			if (bc.get_type() == Variant::COLOR) l.backlight_color = bc;
			l.backlight = bt.is_valid() ? 1.f : (bc.get_type() == Variant::COLOR ? 0.f : 0.3f); // unknown names: as before
		}
	}
	l.specular = std::min(1.f, std::max(0.f, l.specular));
	l.roughness = std::min(1.f, std::max(0.f, l.roughness));
	return l;
}

Ref<ArrayMesh> impostor_mesh(const Impostor &p_imp, const Ref<Texture2D> &p_albedo, const Ref<Texture2D> &p_normal, int p_views, bool p_hemi, const ImpostorLook &p_look) {
	Array arr;
	arr.resize(Mesh::ARRAY_MAX);
	PackedVector3Array v = { Vector3(-1, -1, 0), Vector3(1, -1, 0), Vector3(1, 1, 0), Vector3(-1, 1, 0) };
	PackedVector3Array n = { Vector3(0, 0, 1), Vector3(0, 0, 1), Vector3(0, 0, 1), Vector3(0, 0, 1) };
	PackedVector2Array uv = { Vector2(0, 1), Vector2(1, 1), Vector2(1, 0), Vector2(0, 0) };
	PackedInt32Array idx = { 0, 2, 1, 0, 3, 2 };
	arr[Mesh::ARRAY_VERTEX] = v;
	arr[Mesh::ARRAY_NORMAL] = n;
	arr[Mesh::ARRAY_TEX_UV] = uv;
	arr[Mesh::ARRAY_INDEX] = idx;
	Ref<ArrayMesh> m;
	m.instantiate();
	m->add_surface_from_arrays(Mesh::PRIMITIVE_TRIANGLES, arr);
	const Vector3 r3(p_imp.radius, p_imp.radius, p_imp.radius);
	m->set_custom_aabb(AABB(p_imp.center - r3, 2.f * r3)); // the shader moves the card anywhere in this sphere
	Ref<ShaderMaterial> mat;
	mat.instantiate();
	mat->set_shader(ResourceLoader::get_singleton()->load(p_look.alpha_hash ? SHADER_HASH_PATH : SHADER_PATH));
	mat->set_shader_parameter("albedo_atlas", p_albedo);
	mat->set_shader_parameter("normal_atlas", p_normal);
	mat->set_shader_parameter("views", (float)p_views);
	mat->set_shader_parameter("hemisphere", p_hemi);
	mat->set_shader_parameter("center", p_imp.center);
	mat->set_shader_parameter("radius", p_imp.radius);
	mat->set_shader_parameter("use_depth", p_imp.depth);
	mat->set_shader_parameter("specular_value", p_look.specular);
	mat->set_shader_parameter("roughness_value", p_look.roughness);
	mat->set_shader_parameter("backlight_color", p_look.backlight_color);
	mat->set_shader_parameter("backlight", p_look.backlight);
	m->surface_set_material(0, mat);
	return m;
}

// L2 the voxel shell's geometry (sc::carve_voxels, sc::surface_nets), simplified by Godot's simplifier (a closed surface
// simplifies well, unlike leaf cards), see below. Reads the impostor's atlases as baked (before finish_texture changes
// them); the shader paints it with them.
struct Shell {
	Ref<ArrayMesh> mesh;
	float voxel = 0.f; // m
	float grown = 0.f; // m: how far it was pushed out (the simplification's error)
	int triangles = 0;
};
Shell shell_geometry(const Impostor &p_imp, int p_views, int p_res, bool p_hemi, int p_grid) {
	Shell out;
	const PackedByteArray alb = p_imp.albedo->get_data(), nrm = p_imp.normal->get_data();
	sc::BakedViews b;
	b.n = p_views;
	b.f = p_res;
	b.hemi = p_hemi;
	b.depth = p_imp.depth;
	b.center = to_v3(p_imp.center);
	b.radius = p_imp.radius;
	b.albedo = alb.ptr();
	b.normal = nrm.ptr();
	b.nearest = p_imp.nearest.empty() ? nullptr : p_imp.nearest.data();
	b.prepare();
	const int g = std::min(128, std::max(16, p_grid));
	const float h = 2.f * p_imp.radius / g;
	const std::vector<uint8_t> occ = sc::carve_voxels(b, g, 0.25f); // (without the supersamples) a quarter covered: thin twigs keep their voxels
	const sc::V3 origin = sc::vsub(b.center, sc::V3{ b.radius, b.radius, b.radius });
	const sc::ShellMesh m = sc::surface_nets(occ, g, origin, h, 3);
	if (m.tri.empty()) return out;
	PackedVector3Array v, n;
	PackedInt32Array idx;
	v.resize((int64_t)m.pos.size());
	n.resize((int64_t)m.pos.size());
	for (size_t i = 0; i < m.pos.size(); i++) {
		v.set((int64_t)i, to_vec(m.pos[i]));
		n.set((int64_t)i, to_vec(m.nrm[i]));
	}
	idx.resize((int64_t)m.tri.size());
	for (size_t t = 0; t + 2 < m.tri.size(); t += 3) { // Godot's front faces are clockwise
		idx.set((int64_t)t, m.tri[t]);
		idx.set((int64_t)t + 1, m.tri[t + 2]);
		idx.set((int64_t)t + 2, m.tri[t + 1]);
	}
	Array arr;
	arr.resize(Mesh::ARRAY_MAX);
	arr[Mesh::ARRAY_VERTEX] = v;
	arr[Mesh::ARRAY_NORMAL] = n;
	arr[Mesh::ARRAY_INDEX] = idx;
	Ref<ImporterMesh> im;
	im.instantiate();
	im->add_surface(Mesh::PRIMITIVE_TRIANGLES, arr);
	im->generate_lods(25.f, 60.f, Array());
	// the most simplified level that stays within 2 voxels of the full shell (measured: Godot's own estimate counts
	// the normals too and rejects even the first halving), then grown by that much: it still wraps the object, so the
	// outline, cut from the views' coverage, is complete; lying a little in front of the real surface only shifts the
	// colours by a few per cent of that (the three views used are a few degrees from the camera)
	const Array full = im->get_surface_arrays(0);
	const PackedVector3Array fv = full[Mesh::ARRAY_VERTEX];
	const PackedInt32Array fi = full[Mesh::ARRAY_INDEX];
	std::vector<sc::V3> fpos((size_t)fv.size());
	for (int64_t i = 0; i < fv.size(); i++) fpos[(size_t)i] = to_v3(fv[i]);
	PackedInt32Array pick = fi;
	float dev = 0.f;
	for (int l = im->get_surface_lod_count(0) - 1; l >= 0; l--) {
		const PackedInt32Array li = im->get_surface_lod_indices(0, l);
		std::vector<int> tri(li.ptr(), li.ptr() + li.size());
		const float d = sc::max_deviation(fpos, fpos, tri, 2.f * h);
		if (d <= 2.f * h) {
			pick = li;
			dev = d;
			break;
		}
	}
	const Array small = compact_surface(full, pick);
	const PackedVector3Array sv = small[Mesh::ARRAY_VERTEX], sn = small[Mesh::ARRAY_NORMAL];
	PackedVector3Array grown = sv;
	for (int64_t i = 0; i < sv.size(); i++) grown.set(i, sv[i] + sn[i].normalized() * dev);
	Array fin = small;
	fin[Mesh::ARRAY_VERTEX] = grown;
	out.mesh.instantiate();
	out.mesh->add_surface_from_arrays(Mesh::PRIMITIVE_TRIANGLES, fin);
	out.voxel = h;
	out.grown = dev;
	out.triangles = (int)(pick.size() / 3);
	return out;
}

void shell_material(const Shell &p_shell, const Impostor &p_imp, const Ref<Texture2D> &p_albedo, const Ref<Texture2D> &p_normal, int p_views, bool p_hemi, const ImpostorLook &p_look) {
	Ref<ShaderMaterial> mat;
	mat.instantiate();
	mat->set_shader(ResourceLoader::get_singleton()->load(p_look.alpha_hash ? SHELL_HASH_PATH : SHELL_PATH));
	mat->set_shader_parameter("albedo_atlas", p_albedo);
	mat->set_shader_parameter("normal_atlas", p_normal);
	mat->set_shader_parameter("views", (float)p_views);
	mat->set_shader_parameter("hemisphere", p_hemi);
	mat->set_shader_parameter("center", p_imp.center);
	mat->set_shader_parameter("radius", p_imp.radius);
	mat->set_shader_parameter("use_depth", p_imp.depth);
	mat->set_shader_parameter("depth_tolerance", (1.5f * p_shell.voxel + p_shell.grown) / p_imp.radius + 2.f / 255.f);
	mat->set_shader_parameter("specular_value", p_look.specular);
	mat->set_shader_parameter("roughness_value", p_look.roughness);
	mat->set_shader_parameter("backlight_color", p_look.backlight_color);
	mat->set_shader_parameter("backlight", p_look.backlight);
	p_shell.mesh->surface_set_material(0, mat);
}

// Collision shapes of the original scene, placed relative to its drawn mesh, under one StaticBody3D (TerrainCollider's
// "From scene" reads them from the asset's scene).
void copy_collision(Node *p_src_root, Node3D *p_dst_root) {
	MeshInstance3D *drawn = drawn_mesh(p_src_root);
	const Transform3D to_instance = relative_xform(drawn ? (Node *)drawn : p_src_root, p_src_root).affine_inverse();
	StaticBody3D *body = nullptr;
	TypedArray<Node> found = p_src_root->find_children("*", "CollisionShape3D", true, false);
	for (int i = 0; i < found.size(); i++) {
		CollisionShape3D *cs = Object::cast_to<CollisionShape3D>((Object *)found[i]);
		if (!cs || cs->get_shape().is_null()) continue;
		bool in_area = false;
		for (Node *n = cs->get_parent(); n; n = n->get_parent())
			if (Object::cast_to<CollisionObject3D>(n)) {
				in_area = Object::cast_to<Area3D>(n) != nullptr;
				break;
			}
		if (in_area) continue;
		if (!body) {
			body = memnew(StaticBody3D);
			body->set_name("_collision");
			p_dst_root->add_child(body);
			body->set_owner(p_dst_root);
		}
		CollisionShape3D *c = memnew(CollisionShape3D);
		c->set_name(cs->get_name());
		c->set_shape(cs->get_shape());
		c->set_disabled(cs->is_disabled());
		c->set_transform(to_instance * relative_xform(cs, p_src_root));
		body->add_child(c);
		c->set_owner(p_dst_root);
	}
}

String lod_folder(const Ref<PackedScene> &p_scene) {
	const String p = p_scene.is_valid() ? p_scene->get_path() : String();
	if (p.is_empty() || p.contains("::")) return "res://scatter_lods";
	return p.get_base_dir().path_join(p.get_file().get_basename() + "_lods");
}

bool has_generated(const Ref<Resource> &p_asset) { return p_asset.is_valid() && p_asset->has_meta(META); }

// the asset's own scene (from before any generated LODs and wind materials)
Ref<PackedScene> original_scene(const Ref<Resource> &p_asset) {
	if (has_generated(p_asset)) return Dictionary(p_asset->get_meta(META)).get("scene", Variant());
	return scatter_wind_base_scene(p_asset); // W1: under wind materials
}

// one mesh asset: { line, error }
Dictionary generate_one(ScatterLayer *p_layer, const Ref<Resource> &p_asset) {
	Dictionary res;
	const String name = p_asset->call("get_asset_name");
	const Ref<PackedScene> scene = original_scene(p_asset);
	if (scene.is_null()) {
		res["error"] = name + String(": no scene (generated meshes such as texture cards are left as they are)");
		return res;
	}
	Node *src = scene->instantiate();
	MeshInstance3D *drawn = src ? drawn_mesh(src) : nullptr;
	Ref<Mesh> mesh = drawn ? drawn->get_mesh() : Ref<Mesh>();
	if (mesh.is_null()) {
		if (src) memdelete(src);
		res["error"] = name + String(": its scene has no mesh");
		return res;
	}
	// the original LOD settings, kept the first time
	Dictionary orig;
	if (has_generated(p_asset)) orig = p_asset->get_meta(META);
	else {
		orig["scene"] = scene;
		PackedFloat32Array ranges;
		for (int i = 0; i < 10; i++) ranges.push_back((float)(double)p_asset->call("get_lod_range", i));
		orig["ranges"] = ranges;
		orig["last_lod"] = p_asset->call("get_last_lod");
		orig["last_shadow_lod"] = p_asset->call("get_last_shadow_lod");
		orig["fade_margin"] = p_asset->call("get_fade_margin");
	}
	// how far the asset was drawn: the range of its last LOD (Terrain3D's default for a mesh without LODs is 128 m)
	const PackedFloat32Array oranges = orig["ranges"];
	const int olast = std::min(9, std::max(0, (int)orig["last_lod"]));
	const float asset_end = oranges.size() > olast ? oranges[olast] : 128.f;
	// levels may start only before view_end: lod_view_distance when set, else anywhere (Auto draws the asset further
	// when a level starts beyond its own distance, below), so the user needn't raise the distance in Terrain3D first
	const float by_hand = p_layer->get_lod_view_distance();
	const float view_end = by_hand > 0.f ? by_hand : 1e30f;
	const String no_room = by_hand > 0.f ? String("lod_view_distance is ") + String::num(by_hand, 0) + " m" : String("no LOD slot left");

	int full_tris = 0;
	const float scale = std::max(0.01f, p_layer->get_scale_max()); // a bigger instance shows its error further away
	const float px = std::max(0.1f, p_layer->get_lod_pixel_error());
	const float leaf_scale = px / std::max(px, p_layer->get_lod_leaf_pixel_error()); // never stricter than the mesh levels
	// lod_leaf_distance: the error that switches in there (lod_switch_distance is proportional to the error)
	const float leaf_err = p_layer->get_lod_leaf_distance() > 0.f ? p_layer->get_lod_leaf_distance() / (sc::lod_switch_distance(1.f, px) * scale) : 0.f;
	std::vector<Level> levels = simplify(mesh, p_asset->call("get_material_override"), p_layer->get_lod_leaf_reduction(), leaf_scale, leaf_err, std::min(8, std::max(0, p_layer->get_lod_mesh_levels())), full_tris);
	PackedStringArray model_notes;
	if (p_layer->get_lod_model_levels()) // L4: the model's own LOD1, LOD2 ... compete with the simplified levels
		add_model_levels(src, drawn, mesh, p_asset->call("get_material_override"), leaf_scale, full_tris, std::min(8, std::max(0, p_layer->get_lod_mesh_levels())), levels, model_notes);

	Ref<Material> override_mat = p_asset->call("get_material_override");
	const bool want_imp = p_layer->get_lod_impostor() && override_mat.is_null();
	// L2 the voxel shell is painted with the impostor's views: they are baked (and saved) for it even when the impostor
	// itself is off, and the shell is then the last level
	const bool want_voxel = p_layer->get_lod_voxel() && override_mat.is_null();
	const int views = std::min(32, std::max(4, p_layer->get_lod_impostor_views()));
	const int res_px = std::min(1024, std::max(16, p_layer->get_lod_impostor_resolution()));
	const bool hemi = p_layer->get_lod_impostor_hemisphere();
	Impostor imp;
	float imp_dist = 1e30f;
	if (want_imp || want_voxel) {
		String err = bake_impostor(mesh, override_mat, views, res_px, hemi, imp);
		if (err.is_empty() && materials_use(mesh, override_mat, 1)) // foliage only: a solid object doesn't shade its own inside
			inner_shade(imp.albedo, views, res_px, std::min(1.f, std::max(0.f, p_layer->get_lod_impostor_inner_shade())));
		if (!err.is_empty()) {
			memdelete(src);
			res["error"] = name + String(": ") + err;
			return res;
		}
		// its error: one texel of a view, plus how far a flat card is off between two baked directions (the object's
		// depth times the square of half the angle between neighbouring views)
		// (I1: with the depth baked the views line up, so only the texel is left)
		const float half_step = 0.5f * (hemi ? 1.5707963f : 3.1415927f) / views;
		const float flat = imp.depth ? 0.f : imp.radius * half_step * half_step;
		if (want_imp) {
			imp_dist = sc::lod_switch_distance((2.f * imp.radius / res_px + flat) * scale, px);
			if (p_layer->get_lod_impostor_distance() > 0.f) imp_dist = p_layer->get_lod_impostor_distance(); // set by hand
		}
	}
	// L2 the voxel shell, before the impostor: its outline and colours come from the impostor's views, so its error is
	// one baked texel, as the impostor's; it is real geometry around the object, so it switches in where the impostor
	// would have, and the impostor waits until the object is half as large on screen (or, when the impostor's distance
	// is set by hand, the shell starts at most at half of it). Without the impostor it just starts there.
	Shell shell;
	float shell_dist = 1e30f;
	String shell_note;
	if (p_layer->get_lod_voxel() && !want_voxel) shell_note = "no voxel shell: the asset has a material override";
	if (want_voxel) {
		shell = shell_geometry(imp, views, res_px, hemi, p_layer->get_lod_voxel_resolution());
		if (shell.mesh.is_null()) shell_note = "no voxel shell: nothing was carved";
		else {
			shell_dist = sc::lod_switch_distance(2.f * imp.radius / res_px * scale, px);
			const bool imp_by_hand = want_imp && p_layer->get_lod_impostor_distance() > 0.f;
			if (p_layer->get_lod_voxel_distance() > 0.f) shell_dist = p_layer->get_lod_voxel_distance();
			else if (imp_by_hand) shell_dist = std::min(shell_dist, 0.5f * imp_dist);
			if (want_imp && !imp_by_hand) imp_dist = std::max(imp_dist, 2.f * shell_dist);
			if (want_imp && shell_dist >= imp_dist) {
				shell.mesh.unref();
				shell_note = "no voxel shell: lod_voxel_distance is beyond the impostor's";
			}
		}
	}
	const float mesh_end = std::min(imp_dist, shell_dist); // mesh levels only up to the first stand-in

	// switch distances: a mesh level as soon as its error is below the pixel limit, the impostor likewise; mesh levels
	// that the impostor would already replace are dropped, nothing beyond the asset's own view distance
	std::vector<float> starts; // where each kept level starts (level 0 starts at 0)
	std::vector<Ref<Mesh>> chain = { mesh };
	std::vector<String> names = { "LOD0" };
	PackedStringArray parts;
	parts.push_back(String::num_int64(full_tris));
	for (const Level &lv : levels) {
		const float d = sc::lod_switch_distance(lv.error * scale, px);
		if (d >= mesh_end || d >= view_end || (!starts.empty() && d <= starts.back())) continue;
		starts.push_back(d);
		chain.push_back(lv.mesh);
		parts.push_back(String::num_int64(lv.triangles) + String(" (") + String::num(d, 0) + (lv.own >= 0 ? String(" m, model's LOD") + String::num_int64(lv.own) + ")" : String(lv.fewer_leaves ? " m, fewer leaves)" : " m)")));
	}
	const int mesh_count = (int)chain.size(); // LOD0 and the mesh levels (the shell and impostor come after)
	Ref<Texture2D> at, nt;
	const bool add_shell = shell.mesh.is_valid() && shell_dist < view_end && chain.size() < 9;
	const bool add_imp = want_imp && imp_dist < view_end && chain.size() + (add_shell ? 1 : 0) < 10;
	if (shell.mesh.is_valid() && !add_shell) shell_note = String("no voxel shell: ") + no_room;
	if (add_shell || add_imp) { // the impostor's textures: the shell is painted with them too
		const String folder = lod_folder(scene);
		DirAccess::make_dir_recursive_absolute(folder);
		const String base = folder.path_join(name.validate_filename());
		const ImpostorLook look = impostor_look(mesh, override_mat);
		at = finish_texture(imp.albedo, p_layer->get_lod_compress_textures(), true, views, true, look.alpha_hash ? -1.f : 0.5f); // the shader's alpha_cut
		nt = finish_texture(imp.normal, p_layer->get_lod_compress_textures(), false, views, !imp.depth, -1.f);
		ResourceSaver::get_singleton()->save(at, base + String("_impostor_albedo.res"));
		at->take_over_path(base + String("_impostor_albedo.res"));
		ResourceSaver::get_singleton()->save(nt, base + String("_impostor_normal.res"));
		nt->take_over_path(base + String("_impostor_normal.res"));
		if (add_shell) {
			if (!starts.empty() && shell_dist <= starts.back()) shell_dist = starts.back() + 1.f;
			shell_material(shell, imp, at, nt, views, hemi, look);
			starts.push_back(shell_dist);
			chain.push_back(shell.mesh);
			parts.push_back(String("voxel shell ") + String::num_int64(shell.triangles) + String(" (") + String::num(shell_dist, 0) + " m)");
		}
	}
	if (add_imp) {
		if (!starts.empty() && imp_dist <= starts.back()) imp_dist = starts.back() + 1.f;
		const ImpostorLook look = impostor_look(mesh, override_mat);
		starts.push_back(imp_dist);
		chain.push_back(impostor_mesh(imp, at, nt, views, hemi, look));
		parts.push_back(String("impostor (") + String::num(imp_dist, 0) + " m)");
	} else if (want_imp) {
		parts.push_back(String("no impostor: ") + no_room);
	}
	if (!shell_note.is_empty()) parts.push_back(shell_note);
	for (int i = 0; i < model_notes.size(); i++) parts.push_back(model_notes[i]);
	if (chain.size() < 2) {
		memdelete(src);
		// say what was missing: the mesh levels, and the stand-ins that were off or didn't fit
		const bool cut = by_hand > 0.f && !levels.empty() && sc::lod_switch_distance(levels.front().error * scale, px) >= by_hand;
		String why = name + String(": nothing to add (") + (cut ? String("every simplified level starts beyond lod_view_distance, ") + String::num(by_hand, 0) + " m" : String("too few triangles to simplify"));
		if (!want_imp && !want_voxel) why += override_mat.is_valid() ? ", and no impostor or voxel shell for an asset with a material override" : ", and Lod Impostor and Lod Voxel are off";
		else why += String(", and no ") + (want_imp && want_voxel ? "impostor or voxel shell" : want_imp ? "impostor" : "voxel shell") + " that fits (" + no_room + ")";
		if (!shell_note.is_empty() && !shell_note.contains(no_room)) why += String("; ") + shell_note;
		res["error"] = why + ")";
		return res;
	}

	// the scene: LOD0..LODn at the origin (Terrain3D sorts them by the digit), then the original's collision
	Node3D *root = memnew(Node3D);
	root->set_name(name.validate_node_name());
	for (size_t k = 0; k < chain.size(); k++) {
		MeshInstance3D *m = memnew(MeshInstance3D);
		m->set_name(String("LOD") + String::num_int64((int64_t)k));
		m->set_mesh(chain[k]);
		root->add_child(m);
		m->set_owner(root);
	}
	copy_collision(src, root);
	memdelete(src);
	Ref<PackedScene> packed;
	packed.instantiate();
	packed->pack(root);
	memdelete(root);
	const String folder = lod_folder(scene);
	DirAccess::make_dir_recursive_absolute(folder);
	const String path = folder.path_join(name.validate_filename() + ".scn");
	if (ResourceSaver::get_singleton()->save(packed, path) != OK) {
		res["error"] = name + String(": could not save ") + path;
		return res;
	}
	packed->take_over_path(path);

	p_asset->set_meta(META, orig);
	p_asset->call("set_scene_file", packed);
	const int last = (int)chain.size() - 1;
	for (int k = 0; k < last; k++) p_asset->call("set_lod_range", k, starts[k]);
	// the draw distance: by hand, or Auto: the asset's own when every level starts inside it, else 4x the last start
	const float draw_end = by_hand > 0.f ? by_hand : (starts.back() < asset_end ? asset_end : 4.f * starts.back());
	p_asset->call("set_lod_range", last, std::max(draw_end, starts.back() + 1.f));
	p_asset->call("set_last_lod", last);
	p_asset->call("set_last_shadow_lod", last); // the impostor faces the light in the shadow pass: its shadow has the right outline
	p_asset->call("set_fade_margin", std::min(8.f, std::max(0.5f, 0.1f * starts.front())));
	// L5 shadow proxy: foliage casts its shadows nearby with its cheapest mesh level (Terrain3D's shadow_impostor: the
	// closer levels cast none, that level's shadow stands in for them). Thousands of alpha-tested leaf cards are the
	// costly part of a tree's shadow, and a shadow on the ground or another crown doesn't show which leaves made it.
	String shadow_note;
	if (p_asset->has_method("set_shadow_impostor")) {
		const bool proxy = p_layer->get_lod_shadow_proxy() && mesh_count >= 2 && materials_use(mesh, override_mat, 1);
		p_asset->call("set_shadow_impostor", proxy ? mesh_count - 1 : 0);
		if (proxy) shadow_note = String(", shadows from LOD") + String::num_int64(mesh_count - 1);
	}
	res["line"] = name + String(": ") + String(" -> ").join(parts) + String(", drawn to ") + String::num(std::max(draw_end, starts.back() + 1.f), 0) + " m" + shadow_note;
	if (scatter_wind_has(p_asset)) { // W1: the wind materials go onto the new levels
		scatter_wind_rebase(p_asset);
		res["line"] = String(res["line"]) + " (wind materials kept)";
	}
	return res;
}

} // namespace

void scatter_copy_collision(Node *p_src_root, Node3D *p_dst_root) { copy_collision(p_src_root, p_dst_root); }

Dictionary scatter_generate_lods(ScatterLayer *p_layer, Object *p_assets) {
	Dictionary out;
	PackedStringArray done, skipped;
	if (!p_layer || !p_assets) {
		out["error"] = "no Terrain3D found (open the scene with the terrain)";
		return out;
	}
	if (!ResourceLoader::get_singleton()->exists(SHADER_PATH) || !ResourceLoader::get_singleton()->exists(SHADER_HASH_PATH)) {
		out["error"] = String("the impostor shaders are missing: ") + SHADER_PATH + ", " + SHADER_HASH_PATH;
		return out;
	}
	if (p_layer->get_lod_voxel() && (!ResourceLoader::get_singleton()->exists(SHELL_PATH) || !ResourceLoader::get_singleton()->exists(SHELL_HASH_PATH))) {
		out["error"] = String("the voxel shell shaders are missing: ") + SHELL_PATH + ", " + SHELL_HASH_PATH;
		return out;
	}
	const PackedInt32Array ids = p_layer->get_mesh_ids();
	for (int i = 0; i < ids.size(); i++) {
		Ref<Resource> a = p_assets->call("get_mesh_asset", ids[i]);
		if (a.is_null()) {
			skipped.push_back(String("mesh id ") + String::num_int64(ids[i]) + ": not in Terrain3D's assets");
			continue;
		}
		const Dictionary r = generate_one(p_layer, a);
		if (r.has("error")) skipped.push_back(r["error"]);
		else done.push_back(r["line"]);
	}
	if (ids.is_empty()) out["error"] = "the layer has no meshes";
	out["done"] = done;
	out["skipped"] = skipped;
	if (EditorInterface *ei = Engine::get_singleton()->is_editor_hint() ? EditorInterface::get_singleton() : nullptr) {
		if (!done.is_empty()) ei->mark_scene_as_unsaved();
		if (EditorFileSystem *fs = ei->get_resource_filesystem()) fs->scan();
	}
	return out;
}

Dictionary scatter_remove_lods(ScatterLayer *p_layer, Object *p_assets) {
	Dictionary out;
	int restored = 0;
	if (!p_layer || !p_assets) {
		out["error"] = "no Terrain3D found (open the scene with the terrain)";
		return out;
	}
	const PackedInt32Array ids = p_layer->get_mesh_ids();
	for (int i = 0; i < ids.size(); i++) {
		Ref<Resource> a = p_assets->call("get_mesh_asset", ids[i]);
		if (!has_generated(a)) continue;
		const Dictionary o = a->get_meta(META);
		a->call("set_scene_file", o.get("scene", Variant()));
		const PackedFloat32Array r = o.get("ranges", PackedFloat32Array());
		for (int k = 0; k < r.size(); k++) a->call("set_lod_range", k, r[k]);
		a->call("set_last_lod", o.get("last_lod", 0));
		a->call("set_last_shadow_lod", o.get("last_shadow_lod", 0));
		a->call("set_fade_margin", o.get("fade_margin", 0.0));
		a->remove_meta(META);
		scatter_wind_rebase(a); // W1: wind materials stay, now on the asset's own scene
		restored++;
	}
	out["restored"] = restored;
	if (EditorInterface *ei = Engine::get_singleton()->is_editor_hint() ? EditorInterface::get_singleton() : nullptr)
		if (restored) ei->mark_scene_as_unsaved();
	return out;
}

void scatter_lod_status(ScatterLayer *p_layer, Object *p_assets, int &r_generated, int &r_total) {
	r_generated = r_total = 0;
	if (!p_layer || !p_assets) return;
	const PackedInt32Array ids = p_layer->get_mesh_ids();
	for (int i = 0; i < ids.size(); i++) {
		Ref<Resource> a = p_assets->call("get_mesh_asset", ids[i]);
		if (a.is_null()) continue;
		r_total++;
		if (has_generated(a)) r_generated++;
	}
}

// ------------------------------------------------------------------ inspector row
static void lod_report(const String &p_what, const Dictionary &p_r) {
	String msg;
	EditorToaster::Severity sev = EditorToaster::SEVERITY_INFO;
	const String err = p_r.get("error", String());
	if (!err.is_empty()) {
		msg = p_what + String(": ") + err;
		sev = EditorToaster::SEVERITY_WARNING;
	} else if (p_r.has("restored")) {
		msg = p_what + String(": ") + String::num_int64((int64_t)p_r["restored"]) + " mesh(es) back to their own scene and LODs.";
	} else {
		const PackedStringArray done = p_r.get("done", PackedStringArray()), skipped = p_r.get("skipped", PackedStringArray());
		msg = p_what + String(": ") + String::num_int64(done.size()) + " mesh(es) done";
		if (!skipped.is_empty()) {
			msg += String(", ") + String::num_int64(skipped.size()) + " skipped";
			sev = EditorToaster::SEVERITY_WARNING;
		}
		for (int i = 0; i < done.size(); i++) msg += String("\n  ") + done[i];
		for (int i = 0; i < skipped.size(); i++) msg += String("\n  skipped ") + skipped[i];
	}
	UtilityFunctions::print(msg);
	if (EditorInterface *ei = Engine::get_singleton()->is_editor_hint() ? EditorInterface::get_singleton() : nullptr)
		if (EditorToaster *t = ei->get_editor_toaster()) t->push_toast(msg, sev);
}

static void lod_run(uint64_t p_layer_id, bool p_remove) {
	ScatterLayer *l = Object::cast_to<ScatterLayer>(UtilityFunctions::instance_from_id((int64_t)p_layer_id));
	if (!l) return;
	if (p_remove) lod_report("Remove generated LODs", scatter_remove_lods(l, scatter_find_terrain_assets()));
	else lod_report("Generate LODs", scatter_generate_lods(l, scatter_find_terrain_assets()));
}

ScatterLodTools::ScatterLodTools() {
	generate = memnew(Button);
	generate->set_text("Generate LODs");
	generate->set_tooltip_text("For every mesh of this layer: simplified LOD levels, a voxel shell when lod_voxel is on (a 3D surface wrapped around the object, painted from the impostor) and an impostor (a baked picture of the object from many directions) as the last level, with switch distances worked out from lod_pixel_error.\nSaved as <mesh's scene folder>/<scene>_lods/. The Terrain3D mesh asset then uses them; its own scene and LOD settings are kept and come back with Remove.\nRun it again after changing the settings or the model.");
	add_child(generate);
	generate->connect("pressed", callable_mp(this, &ScatterLodTools::on_generate));
	remove = memnew(Button);
	remove->set_text("Remove");
	remove->set_tooltip_text("Puts this layer's meshes back on their own scenes and LOD settings (the generated files stay on disk).");
	add_child(remove);
	remove->connect("pressed", callable_mp(this, &ScatterLodTools::on_remove));
	info = memnew(Label);
	info->set_h_size_flags(Control::SIZE_EXPAND_FILL);
	info->set_clip_text(true);
	info->set_text_overrun_behavior(TextServer::OVERRUN_TRIM_ELLIPSIS);
	info->set_custom_minimum_size(Vector2(40, 0));
	info->set_modulate(Color(1, 1, 1, 0.7f));
	add_child(info);
}

void ScatterLodTools::setup(ScatterLayer *p_layer) {
	layer_id = p_layer ? p_layer->get_instance_id() : 0;
	refresh();
}

// deferred: the inspector may be rebuilt while it runs, which frees this row
void ScatterLodTools::on_generate() { callable_mp_static(&lod_run).bind(layer_id, false).call_deferred(); }
void ScatterLodTools::on_remove() { callable_mp_static(&lod_run).bind(layer_id, true).call_deferred(); }

void ScatterLodTools::refresh() {
	ScatterLayer *l = Object::cast_to<ScatterLayer>(UtilityFunctions::instance_from_id((int64_t)layer_id));
	int gen = 0, total = 0;
	scatter_lod_status(l, scatter_find_terrain_assets(), gen, total);
	remove->set_disabled(gen == 0);
	generate->set_disabled(total == 0);
	const String t = total == 0 ? String("No meshes") : String::num_int64(gen) + " of " + String::num_int64(total) + " meshes have generated LODs";
	if (info->get_text() != t) {
		info->set_text(t);
		info->set_tooltip_text(t);
	}
}

void ScatterLodTools::_notification(int p_what) {
	if (p_what == NOTIFICATION_READY) set_process(true);
	if (p_what == NOTIFICATION_PROCESS) {
		timer -= (float)get_process_delta_time();
		if (timer > 0.f) return;
		timer = 0.5f;
		refresh();
	}
}
