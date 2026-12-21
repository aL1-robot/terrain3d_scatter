#pragma once

#include <cstdint>
#include <memory>
#include <unordered_map>
#include <vector>

#include <godot_cpp/classes/object.hpp>
#include <godot_cpp/classes/texture2d.hpp>
#include <godot_cpp/variant/string.hpp>

using namespace godot;

// How far Terrain3D's displacement moves the drawn ground (tessellation + texture heights), worked out on the CPU the way
// its displacement buffer shader does. The terrain's height data doesn't contain it, so water built from that data alone
// is cut by the displaced river bed. Built for one mesh or simulation, main thread only.
class GroundDisplacement {
	struct Heights { // one texture's heights (albedo alpha)
		int w = 0, h = 0;
		float mean = 0.5f;
		std::vector<uint8_t> a;
	};
	struct Tex {
		bool used = false, detiled = false;
		float offset = 0.f, scale = 0.f, uv = 0.1f;
		Ref<Texture2D> albedo;
		std::shared_ptr<const Heights> px; // read when the first point on this texture is asked for
		float sample(float u, float v);
	};
	// Unpacking a texture takes 10-20 ms, so each is unpacked once and kept until it changes.
	static std::unordered_map<uint64_t, std::shared_ptr<const Heights>> unpacked;
	static uint64_t epoch;
	static std::shared_ptr<const Heights> heights_of(const Ref<Texture2D> &p_texture);
	static void on_texture_changed(uint64_t p_id);
	struct Corner {
		int id[2] = { 0, 0 };
		float w[2] = { 1.f, 0.f };
		float scale = 1.f, c = 1.f, s = 0.f;
	};
	std::vector<Tex> tex;
	std::unordered_map<int64_t, Corner> cache;
	Object *data = nullptr;
	float vs = 1.f, amount = 0.f, sharpness = 4.f;
	bool on = false;

	const Corner &corner(int x, int z);

public:
	// p_amount: 0 off .. 1 as drawn. Off too when the terrain has no tessellation or no texture is displaced.
	GroundDisplacement(Object *p_terrain, Object *p_data, float p_amount);
	bool active() const { return on; }
	// What it depends on, cheaply (no textures read); empty when it is off.
	static String signature(Object *p_terrain, float p_amount);
	// Goes up when a texture read for a displacement changes (re-imported, say): what was built from it is out of date.
	static uint64_t textures_epoch() { return epoch; }
	// Metres at world (x, z), up along the ground's normal (on flat ground: the height).
	float at(float x, float z);
};
