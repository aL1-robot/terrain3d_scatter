// B5c: starting points for a ScatterProfile (Meadow, Forest, Rocky Slope, Desert, Beach).
// Layers are listed in placement order (big things first). Priorities are set from that order, smaller layers avoid the
// bigger ones, and the terrain's meshes are guessed from their names (see sc::match_meshes). Everything stays editable.

#include <string>
#include <vector>

#include <godot_cpp/core/class_db.hpp>

#include "core/layer_order.h"
#include "scatter_resources.h"

using namespace godot;

namespace {
struct LayerSpec {
	const char *name;
	const char *keywords; // comma separated, matched against mesh names
	float density; // per m2
	float spacing; // min_spacing, m
	float footprint; // footprint_radius, m
	float scale_min, scale_max;
	float align; // align_to_normal
	float tilt; // degrees
	float sink; // m
	float color;
	float slope_min, slope_max;
	bool noise; // natural patches
	float noise_threshold;
	const char *avoid; // comma separated layer names (must be listed above this one)
};
struct PresetSpec {
	const char *name;
	std::vector<LayerSpec> layers;
};

const std::vector<PresetSpec> &presets() {
	static const std::vector<PresetSpec> p = {
		// B1: what a new TerrainScatter starts with (not in the preset menu: Reset to defaults gives it back)
		{ "Starter",
				{
						{ "Trees", "tree,pine,oak,birch,fir,spruce,conifer,palm", 0.02f, 4.f, 0.6f, 0.8f, 1.3f, 0.f, 3.f, 0.1f, 0.15f, 0.f, 35.f, false, 0.5f, "" },
						{ "Rocks", "rock,stone,boulder,pebble", 0.01f, 3.f, 0.6f, 0.6f, 1.6f, 1.f, 15.f, 0.2f, 0.1f, 0.f, 60.f, false, 0.5f, "Trees" },
						{ "Grass", "grass,flower,fern,plant", 2.f, 0.f, 0.1f, 0.7f, 1.2f, 0.6f, 8.f, 0.f, 0.25f, 0.f, 35.f, false, 0.5f, "Trees,Rocks" },
				} },
		{ "Meadow",
				{
						{ "Rocks", "rock,stone", 0.004f, 4.f, 0.6f, 0.6f, 1.6f, 1.f, 15.f, 0.2f, 0.1f, 0.f, 50.f, false, 0.5f, "" },
						{ "Bushes", "bush,shrub", 0.02f, 3.f, 0.8f, 0.8f, 1.3f, 0.2f, 4.f, 0.05f, 0.15f, 0.f, 30.f, true, 0.45f, "Rocks" },
						{ "Flowers", "flower", 0.3f, 0.f, 0.15f, 0.8f, 1.2f, 0.5f, 5.f, 0.f, 0.2f, 0.f, 30.f, true, 0.55f, "Rocks,Bushes" },
						{ "Grass", "grass", 4.f, 0.f, 0.1f, 0.7f, 1.3f, 0.6f, 8.f, 0.f, 0.25f, 0.f, 35.f, false, 0.5f, "Rocks,Bushes" },
				} },
		{ "Forest",
				{
						{ "Trees", "tree,pine,oak,birch,fir,spruce,conifer", 0.03f, 4.f, 0.6f, 0.8f, 1.3f, 0.f, 3.f, 0.1f, 0.15f, 0.f, 35.f, false, 0.5f, "" },
						{ "Rocks", "rock,stone,boulder", 0.01f, 3.f, 0.6f, 0.6f, 1.8f, 1.f, 15.f, 0.2f, 0.1f, 0.f, 60.f, false, 0.5f, "Trees" },
						{ "Bushes", "bush,shrub", 0.05f, 2.f, 0.7f, 0.8f, 1.3f, 0.2f, 4.f, 0.05f, 0.15f, 0.f, 40.f, true, 0.4f, "Trees,Rocks" },
						{ "Ferns", "fern,undergrowth", 0.8f, 0.f, 0.3f, 0.7f, 1.3f, 0.5f, 6.f, 0.f, 0.2f, 0.f, 40.f, true, 0.5f, "Trees,Rocks,Bushes" },
						{ "Grass", "grass", 1.5f, 0.f, 0.1f, 0.7f, 1.2f, 0.6f, 8.f, 0.f, 0.25f, 0.f, 35.f, true, 0.4f, "Trees,Rocks,Bushes" },
				} },
		{ "Rocky Slope",
				{
						{ "Boulders", "boulder,cliff", 0.01f, 5.f, 1.2f, 0.8f, 2.f, 1.f, 20.f, 0.3f, 0.1f, 20.f, 70.f, false, 0.5f, "" },
						{ "Rocks", "rock,stone", 0.05f, 1.5f, 0.5f, 0.6f, 1.6f, 1.f, 20.f, 0.15f, 0.1f, 15.f, 75.f, false, 0.5f, "Boulders" },
						{ "Shrubs", "shrub,bush", 0.05f, 2.f, 0.6f, 0.7f, 1.2f, 0.3f, 5.f, 0.05f, 0.15f, 0.f, 35.f, true, 0.5f, "Boulders,Rocks" },
						{ "Pebbles", "pebble,gravel", 0.6f, 0.f, 0.1f, 0.5f, 1.2f, 1.f, 25.f, 0.02f, 0.1f, 0.f, 60.f, false, 0.5f, "Boulders,Rocks" },
						{ "Grass", "grass", 1.f, 0.f, 0.1f, 0.7f, 1.2f, 0.6f, 8.f, 0.f, 0.25f, 0.f, 30.f, true, 0.45f, "Boulders,Rocks,Shrubs" },
				} },
		{ "Desert",
				{
						{ "Rocks", "rock,stone,boulder", 0.008f, 4.f, 0.7f, 0.6f, 1.8f, 1.f, 15.f, 0.25f, 0.1f, 0.f, 60.f, false, 0.5f, "" },
						{ "Cacti", "cactus,cacti,saguaro", 0.005f, 6.f, 0.5f, 0.7f, 1.4f, 0.f, 3.f, 0.05f, 0.1f, 0.f, 20.f, false, 0.5f, "Rocks" },
						{ "Dry bushes", "bush,shrub,dry,dead,tumbleweed", 0.02f, 3.f, 0.6f, 0.7f, 1.3f, 0.2f, 5.f, 0.05f, 0.2f, 0.f, 30.f, true, 0.5f, "Rocks,Cacti" },
						{ "Dry grass", "grass", 0.3f, 0.f, 0.1f, 0.6f, 1.2f, 0.5f, 8.f, 0.f, 0.3f, 0.f, 30.f, true, 0.55f, "Rocks,Cacti,Dry bushes" },
				} },
		{ "Beach",
				{
						{ "Rocks", "rock,stone,boulder", 0.004f, 5.f, 0.7f, 0.6f, 1.8f, 1.f, 15.f, 0.3f, 0.1f, 0.f, 60.f, false, 0.5f, "" },
						{ "Palms", "palm", 0.004f, 7.f, 0.5f, 0.8f, 1.3f, 0.f, 8.f, 0.1f, 0.1f, 0.f, 20.f, false, 0.5f, "Rocks" },
						{ "Driftwood", "driftwood,wood,log", 0.01f, 3.f, 0.6f, 0.7f, 1.3f, 1.f, 5.f, 0.05f, 0.15f, 0.f, 25.f, false, 0.5f, "Rocks,Palms" },
						{ "Shells", "shell,starfish", 0.1f, 0.f, 0.05f, 0.5f, 1.f, 1.f, 10.f, 0.01f, 0.2f, 0.f, 25.f, true, 0.5f, "Rocks,Palms,Driftwood" },
						{ "Beach grass", "grass,dune", 0.6f, 0.f, 0.1f, 0.7f, 1.2f, 0.5f, 8.f, 0.f, 0.25f, 0.f, 30.f, true, 0.55f, "Rocks,Palms,Driftwood" },
				} },
	};
	return p;
}

std::vector<std::string> split(const char *p_csv) {
	std::vector<std::string> out;
	std::string cur;
	for (const char *c = p_csv; *c; c++) {
		if (*c == ',') {
			if (!cur.empty()) out.push_back(cur);
			cur.clear();
		} else cur += *c;
	}
	if (!cur.empty()) out.push_back(cur);
	return out;
}
} // namespace

PackedStringArray ScatterProfile::get_preset_names() {
	PackedStringArray out;
	for (const PresetSpec &p : presets())
		if (String(p.name) != "Starter") out.push_back(p.name);
	return out;
}

Array ScatterProfile::make_preset_layers(const String &p_name, Object *p_assets) {
	Array out;
	const PresetSpec *spec = nullptr;
	for (const PresetSpec &p : presets()) {
		if (p_name.to_lower() == String(p.name).to_lower()) spec = &p;
	}
	if (!spec) return out;

	// guess meshes from the terrain's mesh names
	std::vector<std::string> mesh_names;
	std::vector<bool> available;
	if (p_assets && p_assets->has_method("get_mesh_count")) {
		const int n = (int)(int64_t)p_assets->call("get_mesh_count");
		for (int i = 0; i < n; i++) {
			Ref<Resource> a = p_assets->call("get_mesh_asset", i);
			String nm;
			if (a.is_valid()) nm = a->has_method("get_asset_name") ? String(a->call("get_asset_name")) : a->get_name(); // Terrain3D's name, not resource_name
			mesh_names.push_back(std::string(nm.utf8().get_data()));
			available.push_back(a.is_valid());
		}
	}
	std::vector<std::vector<std::string>> keywords;
	for (const LayerSpec &l : spec->layers) keywords.push_back(split(l.keywords));
	std::vector<std::vector<int>> meshes = sc::match_meshes(mesh_names, keywords);
	if (String(spec->name) == "Starter") sc::fill_unmatched(meshes, available); // B1: something visible at once
	const std::vector<int> prio = sc::priorities_for_rows((int)spec->layers.size());

	for (size_t i = 0; i < spec->layers.size(); i++) {
		const LayerSpec &s = spec->layers[i];
		Ref<ScatterLayer> l;
		l.instantiate();
		l->set_layer_name(s.name);
		l->set_priority(prio[i]);
		l->set_seed((int)i + 1);
		PackedInt32Array ids;
		for (int id : meshes[i]) ids.push_back(id);
		l->set_mesh_ids(ids);
		l->set_density(s.density);
		l->set_min_spacing(s.spacing);
		l->set_footprint_radius(s.footprint);
		l->set_use_exclusion_raster(s.density >= 0.3f); // dense layers: fast overlap lookups
		l->set_scale_min(s.scale_min);
		l->set_scale_max(s.scale_max);
		l->set_align_to_normal(s.align);
		l->set_tilt_max_degrees(s.tilt);
		l->set_sink_depth(s.sink);
		l->set_color_variation(s.color);
		l->set_slope_min_degrees(s.slope_min);
		l->set_slope_max_degrees(s.slope_max);
		l->set_noise_enabled(s.noise);
		l->set_noise_threshold(s.noise_threshold);
		l->set_noise_frequency(0.03f);
		l->set_noise_softness(0.12f);
		Array avoid;
		for (const std::string &t : split(s.avoid)) {
			Ref<ScatterAvoidRule> r;
			r.instantiate();
			r->set_layer_name(String(t.c_str()));
			r->set_distance(0.2f);
			avoid.push_back(r);
		}
		l->set_avoid(avoid);
		out.push_back(l);
	}
	return out;
}

void ScatterProfile::apply_preset(const String &p_name, Object *p_assets) {
	Array ls = make_preset_layers(p_name, p_assets);
	if (!ls.is_empty()) set_layers(ls);
}
