#include "terrain_displacement.h"

#include <algorithm>
#include <cmath>

#include <godot_cpp/classes/image.hpp>
#include <godot_cpp/classes/object.hpp>
#include <godot_cpp/variant/callable_method_pointer.hpp>
#include <godot_cpp/variant/packed_byte_array.hpp>

#include "core/terrain_displacement_math.h"

std::unordered_map<uint64_t, std::shared_ptr<const GroundDisplacement::Heights>> GroundDisplacement::unpacked;
uint64_t GroundDisplacement::epoch = 0;

void GroundDisplacement::on_texture_changed(uint64_t p_id) {
	if (unpacked.erase(p_id)) epoch++;
}

std::shared_ptr<const GroundDisplacement::Heights> GroundDisplacement::heights_of(const Ref<Texture2D> &p_texture) {
	if (p_texture.is_null()) return std::make_shared<Heights>();
	const uint64_t id = p_texture->get_instance_id();
	const auto it = unpacked.find(id);
	if (it != unpacked.end()) return it->second;
	for (auto k = unpacked.begin(); k != unpacked.end();) k = ObjectDB::get_instance(k->first) ? std::next(k) : unpacked.erase(k); // freed textures
	const Callable cb = callable_mp_static(&GroundDisplacement::on_texture_changed).bind(id);
	if (!p_texture->is_connected("changed", cb)) p_texture->connect("changed", cb);
	auto out = std::make_shared<Heights>();
	unpacked[id] = out;
	Ref<Image> img = p_texture->get_image();
	if (img.is_null() || img->is_empty()) return out;
	img = img->duplicate(); // never touch the texture's own image
	if (img->is_compressed() && img->decompress() != OK) return out;
	if (img->has_mipmaps()) img->clear_mipmaps();
	img->convert(Image::FORMAT_RGBA8);
	const PackedByteArray d = img->get_data();
	const int w = img->get_width(), h = img->get_height();
	if (d.size() < (int64_t)w * h * 4) return out;
	out->w = w;
	out->h = h;
	out->a.resize((size_t)w * h);
	const uint8_t *src = d.ptr();
	double sum = 0.0;
	for (size_t k = 0; k < out->a.size(); k++) sum += out->a[k] = src[k * 4 + 3];
	out->mean = (float)(sum / 255.0 / (double)std::max<size_t>(1, out->a.size()));
	return out;
}

float GroundDisplacement::Tex::sample(float u, float v) {
	if (!px) px = heights_of(albedo);
	const int w = px->w, h = px->h;
	const std::vector<uint8_t> &a = px->a;
	if (detiled || w <= 0 || h <= 0) return px->mean; // a detiled texture is turned and shifted by the GPU's own random numbers: its mean height
	const float fx = (u - std::floor(u)) * w - 0.5f, fy = (v - std::floor(v)) * h - 0.5f;
	const int x0 = (int)std::floor(fx), y0 = (int)std::floor(fy);
	const float tx = fx - x0, ty = fy - y0;
	auto at = [&](int x, int y) { return (float)a[(size_t)((y % h + h) % h) * w + (x % w + w) % w] / 255.f; };
	return (at(x0, y0) * (1.f - tx) + at(x0 + 1, y0) * tx) * (1.f - ty) + (at(x0, y0 + 1) * (1.f - tx) + at(x0 + 1, y0 + 1) * tx) * ty;
}

GroundDisplacement::GroundDisplacement(Object *p_terrain, Object *p_data, float p_amount) {
	if (!p_terrain || !p_data || p_amount <= 0.f || !p_terrain->has_method("get_tessellation_level")) return; // (older Terrain3D: no displacement)
	if ((int)p_terrain->call("get_tessellation_level") <= 0) return;
	Object *mat = p_terrain->call("get_material");
	Object *assets = p_terrain->call("get_assets");
	if (!mat || !assets) return;
	data = p_data;
	vs = std::max(0.01f, (float)(double)p_terrain->call("get_vertex_spacing"));
	amount = p_amount * (float)(double)mat->call("get_displacement_scale");
	float blend_sharp = 0.5f;
	const Variant bs = mat->call("get_shader_param", "blend_sharpness");
	if (bs.get_type() == Variant::FLOAT) blend_sharp = (float)(double)bs;
	sharpness = 60.f * blend_sharp * (float)(double)mat->call("get_displacement_sharpness") + 4.f;
	const int n = (int)assets->call("get_texture_count");
	tex.resize(std::max(0, n));
	bool any = false;
	for (int i = 0; i < n; i++) {
		Object *ta = assets->call("get_texture_asset", i);
		if (!ta) continue;
		Tex &t = tex[i];
		t.used = true;
		t.offset = (float)(double)ta->call("get_displacement_offset");
		t.scale = (float)(double)ta->call("get_displacement_scale");
		t.uv = (float)(double)ta->call("get_uv_scale");
		t.detiled = (double)ta->call("get_detiling_rotation") != 0.0 || (double)ta->call("get_detiling_shift") != 0.0;
		if (t.scale != 0.f) any = true;
		t.albedo = ta->call("get_albedo_texture");
	}
	on = any && amount > 0.f;
}

const GroundDisplacement::Corner &GroundDisplacement::corner(int x, int z) {
	const int64_t key = ((int64_t)x << 32) ^ (uint32_t)z;
	auto it = cache.find(key);
	if (it != cache.end()) return it->second;
	Corner c;
	const Vector3 pos(x * vs, 0.f, z * vs);
	const Vector3 ids = data->call("get_texture_id", pos); // base, overlay, blend (autoshader worked out); NaN off the terrain
	if (std::isfinite(ids.x)) {
		c.id[0] = (int)ids.x;
		c.id[1] = (int)ids.y;
		c.w[1] = std::min(1.f, std::max(0.f, (float)ids.z));
		c.w[0] = 1.f - c.w[1];
	}
	const Variant cv = data->call("get_control", pos);
	const uint32_t ctl = cv.get_type() == Variant::INT ? (uint32_t)(int64_t)cv : 0u;
	if (ctl != 0xFFFFFFFFu) {
		c.scale = 0.9f - (float)(((ctl >> 7 & 7u) + 3u) % 8u + 1u) * 0.1f;
		const float ang = (float)(ctl >> 10 & 15u) * -0.392699081698724f;
		c.c = std::cos(ang);
		c.s = std::sin(ang);
	}
	if (c.scale < 0.05f) c.scale = 1.f;
	return cache.emplace(key, c).first->second;
}

float GroundDisplacement::at(float x, float z) {
	if (!on) return 0.f;
	const float fx = x / vs, fz = z / vs;
	const int x0 = (int)std::floor(fx), z0 = (int)std::floor(fz);
	const float tx = fx - x0, tz = fz - z0;
	const float w4[4] = { (1.f - tx) * (1.f - tz), tx * (1.f - tz), (1.f - tx) * tz, tx * tz };
	Corner c4[4]; // copies: the cache may grow while they are read
	for (int k = 0; k < 4; k++) c4[k] = corner(x0 + (k & 1), z0 + (k >> 1));
	float sum = 0.f, total = 0.f;
	for (int k = 0; k < 4; k++) {
		const Corner &c = c4[k];
		for (int m = 0; m < 2; m++) {
			const int id = c.id[m];
			if (m == 0 && c.w[1] >= 1.f) continue; // like the shader: fully covered by the overlay
			if (m == 1 && (c.w[1] <= 0.f || c.id[1] == c.id[0])) continue;
			if (id < 0 || id >= (int)tex.size() || !tex[id].used) continue;
			float id_w = 0.f; // this texture's share over the four corners
			for (int j = 0; j < 4; j++)
				for (int q = 0; q < 2; q++)
					if (c4[j].id[q] == id) id_w += w4[j] * c4[j].w[q];
			Tex &t = tex[id];
			const float ux = x * c.scale, uz = z * c.scale;
			const float u = (c.c * ux + c.s * uz) * t.uv - 0.5f, v = (c.c * uz - c.s * ux) * t.uv - 0.5f;
			const float h = t.sample(u, v);
			const float wt = sc::t3d_height_weight(w4[k], id_w, h, sharpness);
			sum += wt * sc::t3d_displacement(h, t.offset, t.scale, t.uv, c.scale);
			total += wt;
		}
	}
	return total > 1e-8f ? sum / total * amount : 0.f;
}

String GroundDisplacement::signature(Object *p_terrain, float p_amount) {
	if (!p_terrain || p_amount <= 0.f || !p_terrain->has_method("get_tessellation_level") || (int)p_terrain->call("get_tessellation_level") <= 0) return String();
	Object *mat = p_terrain->call("get_material");
	Object *assets = p_terrain->call("get_assets");
	if (!mat || !assets) return String();
	const float scale = (float)(double)mat->call("get_displacement_scale");
	if (scale <= 0.f) return String();
	String s;
	bool any = false;
	for (int i = 0; i < (int)assets->call("get_texture_count"); i++) {
		Object *ta = assets->call("get_texture_asset", i);
		if (!ta) continue;
		const float ts = (float)(double)ta->call("get_displacement_scale");
		any = any || ts != 0.f;
		s += String::num(ts, 3) + "," + String::num((double)ta->call("get_displacement_offset"), 3) + "," + String::num((double)ta->call("get_uv_scale"), 4) + ";";
	}
	return any ? String("disp:") + String::num(scale * p_amount, 3) + ":" + s : String();
}
