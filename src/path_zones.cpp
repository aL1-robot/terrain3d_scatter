// Zones of a path: the filters (ScatterPathFilter) worked out on it, and TerrainPath's part of it.
#include "path_zones.h"

#include <algorithm>
#include <cmath>

#include <godot_cpp/classes/engine.hpp>
#include <godot_cpp/classes/scene_tree.hpp>
#include <godot_cpp/variant/utility_functions.hpp>

#include "terrain_path.h"
#include "terrain_scatter.h"

using namespace godot;
using sc::zone::Spans;

static TerrainPath *path_of(int64_t p_id) {
	return p_id ? Object::cast_to<TerrainPath>(UtilityFunctions::instance_from_id(p_id)) : nullptr;
}

// A property that names a zone, as a dropdown of the path's zones (another name can still be typed).
void scatter_zone_dropdown(PropertyInfo &p_property, const TerrainPath *p_path) {
	if (!p_path) return;
	p_property.hint = PROPERTY_HINT_ENUM_SUGGESTION;
	p_property.hint_string = String(",").join(p_path->get_zone_names());
}

void ScatterPathFilter::_validate_property(PropertyInfo &p_property) const {
	scatter_label_validate(this, auto_label, p_property);
	const String n = p_property.name;
	if (n == "zone") scatter_zone_dropdown(p_property, path_of(owner_path_id));
	bool hide = false;
	if (n == "from_point" || n == "to_point" || n == "start_shift" || n == "end_shift") hide = filter_type != TYPE_POINT_RANGE;
	else if (n == "padding") hide = filter_type == TYPE_POINT_RANGE || filter_type == TYPE_PATH_CROSSING || filter_type == TYPE_STRAIGHT || (filter_type >= TYPE_RANDOM && filter_type != TYPE_TURN_ANGLE);
	else if (n.begins_with("drop_")) hide = filter_type != TYPE_DROP_OFF;
	else if (n == "bend_radius") hide = filter_type != TYPE_OUTER_CURVE && filter_type != TYPE_STRAIGHT;
	else if (n.begins_with("crossing_")) hide = filter_type != TYPE_PATH_CROSSING;
	else if (n.begins_with("sight_")) hide = filter_type != TYPE_SIGHT_DISTANCE;
	else if (n.begins_with("slope_")) hide = filter_type != TYPE_SLOPE;
	else if (n.begins_with("turn_")) hide = filter_type != TYPE_TURN_ANGLE;
	else if (n.begins_with("rise_")) hide = filter_type != TYPE_CUT_SLOPE;
	else if (n == "water_distance") hide = filter_type != TYPE_WATER;
	else if (n.begins_with("random_")) hide = filter_type != TYPE_RANDOM;
	else if (n == "zone") hide = filter_type != TYPE_ZONE;
	else if (n == "filter_type") hide = scripted();
	else return;
	if (hide || (scripted() && n != "side")) p_property.usage = PROPERTY_USAGE_STORAGE;
}

void ScatterPathFilter::update_label() {
	String n;
	auto m = [](float v, int d) { return String::num(v, d) + " m"; };
	auto range = [](float p_min, float p_max, float p_any, int d) { return p_max >= p_any ? "over " + String::num(p_min, d) : String::num(p_min, d) + " to " + String::num(p_max, d); };
	switch (filter_type) {
		case TYPE_DROP_OFF: n = "Drop-off over " + m(drop_height, 1); break;
		case TYPE_OUTER_CURVE: n = "Outer Curve under " + m(bend_radius, 0); break;
		case TYPE_PATH_CROSSING:
			n = String(crossing_kind == 1 ? "Road Crossing" : crossing_kind == 2 ? "River Crossing" : "Path Crossing");
			if (!crossing_name.is_empty()) n += " (" + crossing_name + ")";
			break;
		case TYPE_SIGHT_DISTANCE: n = "Sight Distance under " + m(sight_distance, 0); break;
		case TYPE_STRAIGHT: n = "Straight over " + m(bend_radius, 0); break;
		case TYPE_SLOPE: n = String(slope_direction == 1 ? "Slope uphill " : slope_direction == 2 ? "Slope downhill " : "Slope ") + range(slope_min, slope_max, 100.f, 1) + " %"; break;
		case TYPE_TURN_ANGLE:
			n = String(turn_direction == 1 ? "Turn Angle left " : turn_direction == 2 ? "Turn Angle right " : "Turn Angle ") + range(turn_min, turn_max, 180.f, 0) + " deg in " + m(turn_sample_length, 0);
			break;
		case TYPE_CUT_SLOPE: n = "Cut Slope over " + m(rise_height, 1); break;
		case TYPE_WATER: n = "Water Proximity " + m(water_distance, 0); break;
		case TYPE_RANDOM: n = "Random " + String::num(random_ratio, 0) + " %"; break;
		case TYPE_ZONE: n = "Zone " + (zone.is_empty() ? String("(none)") : zone); break;
		case TYPE_ENTIRE_PATH: n = "Entire Path"; break;
		default: n = String("Points ") + String::num_int64(from_point) + " to " + String::num_int64(to_point);
	}
	if (scripted()) n = "Script";
	if (side == 1 || side == 2) n += side == 1 ? ", left side" : ", right side";
	if (operation == OP_INTERSECTION) n = "Intersection: " + n;
	if (operation == OP_DIFFERENCE) n = "Difference: " + n;
	scatter_label_set(this, auto_label, n);
}

// ------------------------------------------------------------------ the zone
ScatterPathZone::ScatterPathZone() {
	scatter_label_watch(this, callable_mp(this, &ScatterPathZone::update_label));
	last_name = zone_name;
	update_label();
}

void ScatterPathZone::set_zone_name(const String &v) {
	const String old = last_name;
	zone_name = v;
	if (!v.is_empty()) last_name = v;
	if (!v.is_empty() && v != old)
		if (TerrainPath *p = path_of(owner_path_id)) p->rename_zone(old, v, this);
	emit_changed();
}

void ScatterPathZone::set_owner(int64_t p_path) {
	owner_path_id = p_path;
	for (int i = 0; i < filters.size(); i++)
		if (Ref<ScatterPathFilter> r = filters[i]; r.is_valid()) r->owner_path_id = p_path;
}

void ScatterPathZone::set_filters(const Array &v) {
	const Callable cb = callable_mp(this, &ScatterPathZone::on_filter_changed);
	for (int i = 0; i < filters.size(); i++)
		if (Ref<ScatterPathFilter> r = filters[i]; r.is_valid() && r->is_connected("changed", cb)) r->disconnect("changed", cb);
	filters = scatter_upgrade_path_items(v);
	for (int i = 0; i < filters.size(); i++)
		if (Ref<ScatterPathFilter> r = filters[i]; r.is_valid() && !r->is_connected("changed", cb)) r->connect("changed", cb);
	set_owner(owner_path_id);
	emit_changed();
}

void ScatterPathZone::set_preset(int v) {
	auto put = [&](const String &p_name, const Array &p_rules) {
		TypedArray<ScatterPathFilter> t;
		for (int i = 0; i < p_rules.size(); i++) t.push_back(p_rules[i]);
		set_filters(t);
		set_zone_name(p_name);
		notify_property_list_changed();
	};
	if (v <= 0) {
		if (before_preset.empty()) return;
		const std::pair<String, Array> b = before_preset.back();
		before_preset.pop_back();
		put(b.first, b.second);
		return;
	}
	auto rule = [](int p_combine, int p_where) {
		Ref<ScatterPathFilter> r;
		r.instantiate();
		r->set_operation(p_combine);
		r->set_filter_type(p_where);
		return r;
	};
	Array o;
	String name;
	typedef ScatterPathFilter S;
	if (v == 1) { // about where a road authority puts one: slopes steeper than 1:3 and more than 8 ft (2.4 m) down
		name = "guard rail";
		Ref<S> drop = rule(S::OP_UNION, S::TYPE_DROP_OFF), gap = rule(S::OP_DIFFERENCE, S::TYPE_PATH_CROSSING);
		drop->set_drop_height(2.4f);
		drop->set_drop_distance(7.f);
		gap->set_crossing_kind(1);
		gap->set_crossing_distance(2.f);
		o.push_back(drop);
		o.push_back(rule(S::OP_UNION, S::TYPE_OUTER_CURVE));
		o.push_back(gap);
	} else if (v == 2) {
		name = "no passing";
		o.push_back(rule(S::OP_UNION, S::TYPE_SIGHT_DISTANCE));
	} else if (v == 3) {
		name = "passing";
		Ref<S> no = rule(S::OP_DIFFERENCE, S::TYPE_ZONE);
		no->set_zone("no passing");
		o.push_back(rule(S::OP_UNION, S::TYPE_ENTIRE_PATH));
		o.push_back(no);
	} else if (v == 4) {
		name = "crossing";
		Ref<S> r = rule(S::OP_UNION, S::TYPE_PATH_CROSSING);
		r->set_crossing_kind(1);
		r->set_crossing_distance(5.f);
		o.push_back(r);
	} else return;
	before_preset.push_back({ zone_name, filters });
	put(name, o);
}

void ScatterPathZone::_validate_property(PropertyInfo &p_property) const { scatter_label_validate(this, auto_label, p_property); }

#define PZ_BIND(NAME, INFO) \
	ClassDB::bind_method(D_METHOD("set_" #NAME, "value"), &ScatterPathZone::set_##NAME); \
	ClassDB::bind_method(D_METHOD("get_" #NAME), &ScatterPathZone::get_##NAME); \
	ADD_PROPERTY(INFO, "set_" #NAME, "get_" #NAME);

void ScatterPathZone::_bind_methods() {
	PZ_BIND(preset, PropertyInfo(Variant::INT, "preset", PROPERTY_HINT_ENUM, "Choose...,Guard Rail,No Passing,Passing,Crossing", PROPERTY_USAGE_EDITOR))
	PZ_BIND(zone_name, PropertyInfo(Variant::STRING, "zone_name"))
	PZ_BIND(filters, PropertyInfo(Variant::ARRAY, "filters", PROPERTY_HINT_TYPE_STRING, String::num_int64(Variant::OBJECT) + "/" + String::num_int64(PROPERTY_HINT_RESOURCE_TYPE) + ":ScatterPathFilter"))
	PZ_BIND(merge_distance, PropertyInfo(Variant::FLOAT, "merge_distance", PROPERTY_HINT_RANGE, "0,100,0.5,or_greater,suffix:m"))
	PZ_BIND(min_length, PropertyInfo(Variant::FLOAT, "min_length", PROPERTY_HINT_RANGE, "0,100,0.5,or_greater,suffix:m"))
	// renamed: old scenes still set these
	ADD_PROPERTY(PropertyInfo(Variant::ARRAY, "rules", PROPERTY_HINT_NONE, "", PROPERTY_USAGE_NONE), "set_filters", "get_filters");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "join_gaps", PROPERTY_HINT_NONE, "", PROPERTY_USAGE_NONE), "set_merge_distance", "get_merge_distance");
}

// ------------------------------------------------------------------ working them out
PathZones::PathZones(const TerrainPath &p_path) :
		path(p_path) {
	ts = p_path.is_inside_tree() ? p_path.get_scatter() : nullptr;
	terrain = ts ? ts->get_terrain_object() : nullptr;
	vs = terrain ? std::max(0.01, (double)terrain->call("get_vertex_spacing")) : 1.0;
	const PackedVector3Array cl = p_path.get_centerline(0.5f);
	n = (int)cl.size();
	if (n < 2) return;
	widths = p_path.widths_along(n);
	loop = p_path.is_loop() && n > 3;
	const float lift = p_path.get_height_mode() == 0 ? p_path.get_surface_offset() : 0.f; // a draped line floats this far above the ground
	line.resize((size_t)n);
	for (int i = 0; i < n; i++) line[(size_t)i] = { cl[i].x, cl[i].z, (float)cl[i].y - lift };
	s = sc::bent::arc(line);
	const Ref<Curve3D> cu = p_path.get_curve();
	curve_length = cu.is_valid() ? cu->get_baked_length() : 0.0;
}

// The ground between the terrain's vertices. Terrain3D 1.1's get_height doesn't interpolate: it returns the height of
// one corner of the cell (steps a metre wide), so all four are read and blended here. NaN where one is missing (a hole).
float PathZones::ground(double x, double z) {
	if (!ts) return (float)NAN;
	auto vertex_at = [&](int64_t p_x, int64_t p_z) {
		const auto f = vertex.try_emplace((p_x << 32) ^ (p_z & 0xffffffff), 0.f);
		if (f.second) f.first->second = ts->get_terrain_height(Vector3((p_x + 1e-3) * vs, 0.f, (p_z + 1e-3) * vs)); // (just inside: it rounds down)
		return f.first->second;
	};
	const double fx = std::floor(x / vs), fz = std::floor(z / vs);
	const float u = (float)(x / vs - fx), v = (float)(z / vs - fz);
	const int64_t ix = (int64_t)fx, iz = (int64_t)fz;
	return (vertex_at(ix, iz) * (1.f - u) + vertex_at(ix + 1, iz) * u) * (1.f - v) + (vertex_at(ix, iz + 1) * (1.f - u) + vertex_at(ix + 1, iz + 1) * u) * v;
}

const std::vector<float> &PathZones::line_heights() {
	if (heights.empty())
		for (const sc::bent::Pt &p : line) {
			const float g = path.get_height_mode() == 1 ? NAN : ground(p.x, p.z);
			heights.push_back(std::isfinite(g) ? g : p.y);
		}
	return heights;
}

double PathZones::along(double p_curve_offset) const {
	const double f = curve_length > 0.0 ? std::min(1.0, std::max(0.0, p_curve_offset / curve_length)) * (n - 1) : 0.0;
	const int i = std::min(n - 2, std::max(0, (int)f));
	return s[(size_t)i] + (s[(size_t)i + 1] - s[(size_t)i]) * (f - i);
}

// The roads and rivers near the path, of every TerrainScatter on this terrain.
const std::vector<PathZones::Other> &PathZones::others() {
	if (others_known) return others_near;
	others_known = true;
	if (!ts || n < 2) return others_near;
	const AABB here = path.get_bounds().grow(path.others_reach());
	const TypedArray<Node> nodes = path.get_tree()->get_nodes_in_group(sc_groups::volumes);
	for (int i = 0; i < nodes.size(); i++) {
		const TerrainPath *p = Object::cast_to<TerrainPath>((Object *)nodes[i]);
		if (!p || p == &path || !p->makes_openings()) continue;
		const AABB b = p->get_bounds();
		if (b.size == Vector3() || b.position.x > here.position.x + here.size.x || b.position.x + b.size.x < here.position.x || b.position.z > here.position.z + here.size.z || b.position.z + b.size.z < here.position.z) continue;
		TerrainScatter *other = p->get_scatter();
		if (!other || (other != ts && other->get_terrain_object() != terrain)) continue;
		const PackedVector3Array pc = p->get_centerline(1.f);
		const std::vector<float> pw = p->widths_along(pc.size());
		Other o{ {}, p, p->get_path_mode() == 1 };
		for (int k = 0; k < pc.size(); k++) o.band.add(pc[k].x, pc[k].z, 0.5f * pw[(size_t)k] + (p->get_mesh_type() == 1 ? std::max(0.f, p->get_mesh_extra_width()) : 0.f));
		if (o.band.p.size() >= 2) others_near.push_back(std::move(o));
	}
	return others_near;
}

Spans PathZones::spans_of(ScatterPathFilter &q, int p_side) {
	using namespace sc::bent;
	typedef ScatterPathFilter S;
	Spans o;
	if (p_side != 3 && q.get_side() != 0 && q.get_side() != p_side) return o;
	if (q.scripted()) {
		PackedFloat32Array a;
		q.by_script(const_cast<TerrainPath *>(&path), p_side, a); // (false: a script without @tool in the editor)
		for (int i = 0; i + 1 < a.size(); i += 2) o.push_back({ a[i], a[i + 1] });
		return o;
	}
	const int where = q.get_filter_type();
	const double more = std::max(0.f, q.get_padding());
	if (where == S::TYPE_ENTIRE_PATH) return { { 0.0, total() } };
	if (where == S::TYPE_ZONE) return zone(q.get_zone(), p_side);
	if (where == S::TYPE_RANDOM) return sc::zone::random_parts(total(), q.get_random_length(), 0.01 * q.get_random_ratio(), (uint64_t)(int64_t)q.get_random_seed() * 4 + p_side);
	if (where == S::TYPE_POINT_RANGE) {
		if (points.empty()) points = path.point_distances();
		const int last = (int)points.size() - (loop ? 2 : 1); // (a closed path's list ends with its first point again)
		if (last < 0) return o;
		auto at = [&](int p_point) { return along(points[(size_t)std::min(last, std::max(0, p_point - 1))]); };
		double a = at(q.get_from_point()), b = at(q.get_to_point());
		if (b < a) {
			if (loop) b += s.back(); // on round, past the first point
			else std::swap(a, b);
		}
		o.push_back({ a + q.get_start_shift(), b + q.get_end_shift() });
		return o;
	}
	auto ground_at = [this](double x, double z) { return ground(x, z); };
	if (where == S::TYPE_SIGHT_DISTANCE) return sc::zone::runs(sc::zone::short_sight(line, line_heights(), widths, q.get_sight_distance(), q.get_sight_beside(), loop, ground_at), s, more);
	std::vector<uint8_t> on((size_t)n, 0);
	if (where == S::TYPE_SLOPE) {
		const std::vector<double> up = sc::zone::slopes(line_heights(), s, loop);
		const int way = q.get_slope_direction() == 1 ? 2 : q.get_slope_direction() == 2 ? 1 : 0;
		for (int i = 0; i < n; i++) on[i] = sc::zone::within(up[(size_t)i], 0.01 * q.get_slope_min(), q.get_slope_max() >= 100.f ? 1e9 : 0.01 * q.get_slope_max(), way);
		return sc::zone::runs(on, s, more);
	}
	if (where == S::TYPE_TURN_ANGLE) {
		const std::vector<double> turns = turn_angles(line, q.get_turn_sample_length(), loop);
		for (int i = 0; i < n; i++) on[i] = sc::zone::within(turns[(size_t)i], q.get_turn_min(), q.get_turn_max() >= 180.f ? 1e9 : (double)q.get_turn_max(), q.get_turn_direction());
		return sc::zone::runs(on, s, more);
	}
	if (where == S::TYPE_OUTER_CURVE || where == S::TYPE_STRAIGHT) {
		const std::vector<int> out = bend_outsides(line, q.get_bend_radius(), loop);
		for (int i = 0; i < n; i++) on[i] = where == S::TYPE_STRAIGHT ? out[i] == 0 : out[i] != 0 && (p_side == 3 || out[i] == (p_side == 1 ? 1 : -1));
		return sc::zone::runs(on, s, where == S::TYPE_STRAIGHT ? 0.0 : more);
	}
	std::vector<Band> bands; // what crosses, or the rivers
	std::vector<std::shared_ptr<const sc::LakeShape>> lakes;
	if (where == S::TYPE_PATH_CROSSING || where == S::TYPE_WATER) {
		const String name = q.get_crossing_name();
		for (const Other &b : others()) {
			if (where == S::TYPE_WATER ? !b.river : (q.get_crossing_kind() == 1 && b.river) || (q.get_crossing_kind() == 2 && !b.river)) continue;
			if (where == S::TYPE_PATH_CROSSING && !name.is_empty() && !String(b.path->get_name()).matchn(name) && !b.path->is_in_group(name)) continue;
			bands.push_back(b.band);
		}
		if (where == S::TYPE_WATER)
			for (TerrainArea *l : TerrainArea::lakes())
				if (l->shows_lake() && l->get_scatter() && l->get_scatter()->get_terrain_object() == terrain)
					if (const std::shared_ptr<const sc::LakeShape> sh = l->get_lake_shape(); sh && sh->valid()) lakes.push_back(sh);
		if (bands.empty() && lakes.empty()) return o;
	}
	const double reach = where == S::TYPE_WATER ? std::max(0.f, q.get_water_distance()) : std::max(1.f, where == S::TYPE_CUT_SLOPE ? q.get_rise_distance() : q.get_drop_distance());
	for (int i = 0; i < n; i++) {
		const Pt &a = line[(size_t)std::max(0, i - 1)], &b = line[(size_t)std::min(n - 1, i + 1)], &c = line[(size_t)i];
		const double l = std::max(1e-9, std::hypot(b.x - a.x, b.z - a.z)), lx = (b.z - a.z) / l, lz = -(b.x - a.x) / l; // to the left
		const double hw = 0.5 * widths[(size_t)i];
		if (where == S::TYPE_PATH_CROSSING) { // it reaches the path's edge on this side: a side road opens only its own side
			on[i] = p_side == 3 && band_distance(bands, c.x, c.z) < 0.5;
			for (int side = 1; side <= 2 && !on[i]; side++)
				if (p_side == 3 || side == p_side) on[i] = band_distance(bands, c.x + lx * (side == 1 ? hw : -hw), c.z + lz * (side == 1 ? hw : -hw)) < 0.5;
			continue;
		}
		if (where == S::TYPE_WATER) {
			auto wet = [&](double x, double z) {
				if (!bands.empty() && band_distance(bands, x, z) < 0.0) return true;
				for (const auto &k : lakes)
					if (k->inside((float)x, (float)z)) return true;
				return false;
			};
			for (int side = 1; side <= 2 && !on[i]; side++) {
				if (p_side != 3 && side != p_side) continue;
				for (double d = 0.0; d <= reach + 1e-6 && !on[i]; d += 2.0) on[i] = wet(c.x + lx * (side == 1 ? hw + d : -hw - d), c.z + lz * (side == 1 ? hw + d : -hw - d));
			}
			continue;
		}
		const float here = ground(c.x, c.z);
		if (!std::isfinite(here)) continue;
		for (int side = 1; side <= 2 && !on[i]; side++) {
			if (p_side != 3 && side != p_side) continue;
			const double sg = side == 1 ? 1.0 : -1.0;
			for (double d = std::min(1.0, reach); d <= reach + 1e-6 && !on[i]; d += 1.0) {
				const float g = ground(c.x + lx * sg * (hw + d), c.z + lz * sg * (hw + d));
				on[i] = std::isfinite(g) && (where == S::TYPE_CUT_SLOPE ? g - here >= q.get_rise_height() : here - g >= q.get_drop_height());
			}
		}
	}
	return sc::zone::runs(on, s, where == S::TYPE_PATH_CROSSING ? std::max(0.f, q.get_crossing_distance()) : more);
}

std::vector<sc::zone::Rule> PathZones::rules_of(const Array &p_rules, int p_side) {
	std::vector<sc::zone::Rule> o;
	for (int i = 0; i < p_rules.size(); i++) {
		const Ref<ScatterPathFilter> r = p_rules[i];
		if (r.is_null()) continue; // (an entry just added is empty until it is made)
		o.push_back({ r->get_operation(), spans_of(*r.ptr(), p_side) });
	}
	return o;
}

const Spans &PathZones::zone(const String &p_name, int p_side) {
	static const Spans none;
	const std::pair<String, int> key(p_name, p_side);
	const auto f = known.find(key);
	if (f != known.end()) return f->second;
	if (n < 2 || p_name.is_empty() || !asked.insert(key).second) return none; // (a zone made from itself)
	const Array zones = path.get_zones();
	Spans o;
	for (int i = 0; i < zones.size(); i++) {
		const Ref<ScatterPathZone> z = zones[i];
		if (z.is_null() || z->get_zone_name() != p_name) continue;
		o = sc::zone::combined(rules_of(z->get_filters(), p_side), total(), loop, z->get_merge_distance(), z->get_min_length());
		break;
	}
	return known[key] = o;
}

Spans PathZones::wanted(const Array &p_rules, const String &p_zone, int p_side) {
	if (n < 2) return {};
	const std::vector<sc::zone::Rule> rules = rules_of(p_rules, p_side);
	const bool in_zone = !p_zone.is_empty();
	bool adds = !in_zone;
	for (const sc::zone::Rule &r : rules) adds = adds && r.combine == sc::zone::ADD;
	if (adds) { // as they are: so the meshes saved before there were zones stay up to date
		Spans o;
		for (const sc::zone::Rule &r : rules) o.insert(o.end(), r.spans.begin(), r.spans.end());
		return o;
	}
	const Spans begin = in_zone ? zone(p_zone, p_side) : Spans();
	return sc::zone::combined(rules, total(), loop, 0.0, 0.0, in_zone ? &begin : nullptr);
}

// ------------------------------------------------------------------ the path's side
uint32_t TerrainPath::zones_epoch = 0;

void TerrainPath::set_zones(const Array &v) {
	const Callable cb = callable_mp(this, &TerrainPath::on_zone_changed);
	for (int i = 0; i < zones.size(); i++) {
		const Ref<ScatterPathZone> z = zones[i];
		if (z.is_null()) continue;
		if (z->is_connected("changed", cb)) z->disconnect("changed", cb);
		if (z->owner_path_id == (int64_t)get_instance_id()) z->set_owner(0);
	}
	zones = v;
	for (int i = 0; i < zones.size(); i++) {
		const Ref<ScatterPathZone> z = zones[i];
		if (z.is_null()) continue;
		z->set_owner((int64_t)get_instance_id());
		if (!z->is_connected("changed", cb)) z->connect("changed", cb);
	}
	on_zone_changed();
}

void TerrainPath::refresh_zones() {
	zone_cache.clear();
	zones_epoch++;
}

void TerrainPath::on_zone_changed() {
	refresh_zones();
	const PackedStringArray names = get_zone_names();
	if (names != zone_names_shown) { // the dropdowns
		zone_names_shown = names;
		if (Engine::get_singleton()->is_editor_hint()) {
			auto again = [](const Array &p_items) {
				for (int i = 0; i < p_items.size(); i++)
					if (Resource *r = Object::cast_to<Resource>((Object *)p_items[i])) r->notify_property_list_changed();
			};
			again(path_meshes);
			for (int i = 0; i < path_meshes.size(); i++)
				if (const Ref<ScatterPathMesh> r = path_meshes[i]; r.is_valid()) again(r->get_modules());
			for (int i = 0; i < zones.size(); i++)
				if (const Ref<ScatterPathZone> z = zones[i]; z.is_valid()) again(z->get_filters());
			if (get_profile().is_valid()) again(get_profile()->get_layers());
		}
	}
	if (!is_inside_tree()) return;
	refresh_warnings();
	queue_path_meshes();
	if (has_layer_zones()) notify_changed();
}

void TerrainPath::rename_zone(const String &p_old, const String &p_new, const ScatterPathZone *p_zone) {
	if (p_old.is_empty() || !is_inside_tree()) return;
	for (int i = 0; i < zones.size(); i++) {
		const Ref<ScatterPathZone> z = zones[i];
		if (z.is_valid() && z.ptr() != p_zone && z->get_zone_name() == p_old) return; // they may mean that one
	}
	for (int i = 0; i < path_meshes.size(); i++) {
		const Ref<ScatterPathMesh> r = path_meshes[i];
		if (r.is_null()) continue;
		if (r->get_zone() == p_old) r->set_zone(p_new);
		const Array pieces = r->get_modules();
		for (int k = 0; k < pieces.size(); k++)
			if (const Ref<ScatterPathModule> p = pieces[k]; p.is_valid() && p->get_zone() == p_old) p->set_zone(p_new);
	}
	for (const Ref<ScatterPathFilter> &r : all_filters())
		if (r->get_zone() == p_old) r->set_zone(p_new);
	if (get_profile().is_valid()) {
		const Array layers = get_profile()->get_layers();
		for (int i = 0; i < layers.size(); i++)
			if (const Ref<ScatterLayer> l = layers[i]; l.is_valid() && l->get_path_zone() == p_old) l->set_path_zone(p_new);
	}
}

PackedStringArray TerrainPath::get_zone_names() const {
	PackedStringArray o;
	for (int i = 0; i < zones.size(); i++) {
		const Ref<ScatterPathZone> z = zones[i];
		if (z.is_valid() && !z->get_zone_name().is_empty() && !o.has(z->get_zone_name())) o.push_back(z->get_zone_name());
	}
	return o;
}

std::vector<Ref<ScatterPathFilter>> TerrainPath::all_filters() const {
	std::vector<Ref<ScatterPathFilter>> o;
	auto add = [&](const Array &p_items) {
		for (int i = 0; i < p_items.size(); i++)
			if (const Ref<ScatterPathFilter> s = p_items[i]; s.is_valid()) o.push_back(s);
	};
	for (int i = 0; i < path_meshes.size(); i++)
		if (const Ref<ScatterPathMesh> r = path_meshes[i]; r.is_valid()) {
			add(r->get_filters());
			const Array pieces = r->get_modules();
			for (int k = 0; k < pieces.size(); k++)
				if (const Ref<ScatterPathModule> p = pieces[k]; p.is_valid() && p->takes_filters()) add(p->get_filters());
		}
	for (int i = 0; i < zones.size(); i++)
		if (const Ref<ScatterPathZone> z = zones[i]; z.is_valid()) add(z->get_filters());
	return o;
}

// How far beyond its bounds other paths matter to it.
float TerrainPath::others_reach() const {
	float m = 1.f;
	for (int i = 0; i < path_meshes.size(); i++)
		if (const Ref<ScatterPathMesh> r = path_meshes[i]; r.is_valid()) m = std::max(m, std::fabs(r->get_offset()) + std::max(0.f, r->get_crossing_margin()));
	for (const Ref<ScatterPathFilter> &s : all_filters())
		if (s->get_filter_type() == ScatterPathFilter::TYPE_WATER) m = std::max(m, s->get_water_distance());
	return m;
}

bool TerrainPath::has_layer_zones() const {
	const Ref<ScatterProfile> p = get_profile();
	if (p.is_null()) return false;
	const Array layers = p->get_layers();
	for (int i = 0; i < layers.size(); i++)
		if (const Ref<ScatterLayer> l = layers[i]; l.is_valid() && l->get_enabled() && !l->get_path_zone().is_empty()) return true;
	return false;
}

// The parts of the path (share of its length, from and to in turn) where a layer with this path_zone stands.
std::vector<float> TerrainPath::layer_zone_parts(PathZones &r_zones, const String &p_zone, int p_side) const {
	std::vector<float> o;
	const double t = r_zones.total();
	if (!(t > 0.0)) return o;
	for (const sc::bent::Span &q : r_zones.zone(p_zone, p_side)) {
		o.push_back((float)(q.from / t));
		o.push_back((float)(q.to / t));
	}
	return o;
}

// Whether the zones its layers stand in are others now than when they were last placed (the ground, a crossing road).
uint64_t TerrainPath::layer_zones_key(PathZones &r_zones) const {
	sc::Hasher h;
	const Ref<ScatterProfile> p = get_profile();
	const Array layers = p.is_valid() ? p->get_layers() : Array();
	std::set<String> names;
	for (int i = 0; i < layers.size(); i++)
		if (const Ref<ScatterLayer> l = layers[i]; l.is_valid() && l->get_enabled() && !l->get_path_zone().is_empty()) names.insert(l->get_path_zone());
	for (const String &n : names)
		for (int side = 1; side <= 3; side++) {
			const Spans &z = r_zones.zone(n, side);
			h.word(z.size());
			for (const sc::bent::Span &q : z) {
				h.word((uint64_t)std::llround(q.from * 4.0));
				h.word((uint64_t)std::llround(q.to * 4.0));
			}
		}
	return h.h | 1u;
}

bool TerrainPath::layer_zones_moved() {
	if (!is_inside_tree() || !get_enabled() || !has_layer_zones()) return false;
	PathZones z(*this);
	return z.valid() && layer_zones_key(z) != layer_zones_used;
}

const Spans &TerrainPath::zone_spans(const String &p_zone, int p_side) const {
	const std::pair<String, int> key(p_zone, p_side);
	// in a game nothing around the path is expected to change; the editor always looks again
	if (Engine::get_singleton()->is_editor_hint() && zone_cache_epoch != zones_epoch) zone_cache.clear();
	zone_cache_epoch = zones_epoch;
	auto f = zone_cache.find(key);
	if (f == zone_cache.end()) {
		PathZones z(*this);
		zone_arc = z.s;
		f = zone_cache.emplace(key, z.valid() ? z.zone(p_zone, p_side) : Spans()).first;
	}
	return f->second;
}

PackedFloat32Array TerrainPath::get_zone_spans(const String &p_zone, int p_side) const {
	PackedFloat32Array o;
	for (const sc::bent::Span &q : zone_spans(p_zone, p_side >= 1 && p_side <= 2 ? p_side : 3)) {
		o.push_back((float)q.from);
		o.push_back((float)q.to);
	}
	return o;
}

double TerrainPath::share_along(const Vector3 &p_position, float &r_beside) const {
	const Ref<Curve3D> c = get_curve();
	if (c.is_null() || c->get_point_count() < 2 || !(c->get_baked_length() > 0.f)) return -1.0;
	const Transform3D xf = is_inside_tree() ? get_global_transform() : get_transform();
	const double at = c->get_closest_offset(xf.affine_inverse().xform(p_position));
	const Vector3 on = xf.xform(c->sample_baked(at, true));
	r_beside = Vector2(p_position.x - on.x, p_position.z - on.z).length();
	return at / c->get_baked_length();
}

bool TerrainPath::is_in_zone(const String &p_zone, const Vector3 &p_position) const {
	float beside = 0.f;
	const double u = share_along(p_position, beside);
	if (u < 0.0) return false;
	const std::vector<float> w = widths_along(65);
	if (beside > 0.5f * w[(size_t)std::min(64, std::max(0, (int)std::lround(u * 64.0)))] + shoulder_width) return false;
	const Spans &z = zone_spans(p_zone, 3);
	if (zone_arc.size() < 2) return false;
	// the centre line's points are evenly spread over the curve's length, slopes included; zones are measured flat
	const double f = u * (double)(zone_arc.size() - 1);
	const size_t i = std::min(zone_arc.size() - 2, (size_t)f);
	return sc::zone::holds(z, zone_arc[i] + (zone_arc[i + 1] - zone_arc[i]) * (f - (double)i));
}

PackedStringArray TerrainPath::get_zones_at(const Vector3 &p_position) const {
	PackedStringArray o;
	const PackedStringArray names = get_zone_names();
	for (int i = 0; i < names.size(); i++)
		if (is_in_zone(names[i], p_position)) o.push_back(names[i]);
	return o;
}

// For the viewport: where every zone is, beside the path. Worked out again when something changed, but at most a third
// of the time: a dragged path stays smooth.
const std::vector<TerrainPath::ZoneMark> &TerrainPath::get_zone_marks() {
	const uint64_t now = Time::get_singleton()->get_ticks_usec();
	const uint64_t key = ((uint64_t)zones_epoch << 32) ^ TerrainScatter::ground_revision;
	zone_marks_due = false;
	if (key == zone_marks_key) return zone_marks;
	if (now - zone_marks_usec < 3 * zone_marks_cost) {
		zone_marks_due = true;
		return zone_marks;
	}
	zone_marks_key = key;
	zone_marks.clear();
	if (!zones.is_empty()) {
		PathZones z(*this);
		const PackedStringArray names = get_zone_names();
		for (int k = 0; z.valid() && k < names.size(); k++)
			for (int side = 1; side <= 2; side++)
				for (const sc::bent::Span &q : z.zone(names[k], side)) {
					ZoneMark m{ k, side, names[k], {} };
					const int steps = std::max(1, std::min(2000, (int)std::ceil((q.to - q.from) / 2.0)));
					for (int i = 0; i <= steps; i++) {
						double x, y, fx, fz;
						const double at = q.from + (q.to - q.from) * i / steps;
						sc::zone::line_at(z.line, z.s, at, x, y, fx, fz);
						const size_t e = std::min(z.s.size() - 1, (size_t)(std::lower_bound(z.s.begin(), z.s.end(), at) - z.s.begin()));
						const double d = (0.5 * z.widths[e] + 0.8 + 0.6 * k) * (side == 1 ? 1.0 : -1.0);
						const double px = x + fz * d, pz = y - fx * d;
						const float g = z.ground(px, pz);
						m.line.push_back(Vector3((float)px, (std::isfinite(g) ? std::max(g, z.line[e].y) : z.line[e].y) + 0.15f, (float)pz));
					}
					zone_marks.push_back(std::move(m));
				}
	}
	zone_marks_usec = Time::get_singleton()->get_ticks_usec();
	zone_marks_cost = zone_marks_usec - now;
	return zone_marks;
}

bool TerrainPath::uses_rules() const {
	if (!zones.is_empty() || has_point_banks()) return true;
	if (const Ref<ScatterProfile> p = get_profile(); p.is_valid()) {
		const Array layers = p->get_layers();
		for (int i = 0; i < layers.size(); i++)
			if (const Ref<ScatterLayer> l = layers[i]; l.is_valid() && l->fills_path()) return true;
	}
	for (int i = 0; i < path_meshes.size(); i++) {
		const Ref<ScatterPathMesh> r = path_meshes[i];
		if (r.is_null()) continue;
		const Array pieces = r->get_modules();
		for (int k = 0; k < pieces.size(); k++)
			if (const Ref<ScatterPathModule> p = pieces[k]; p.is_valid() && (p->has_filters() || p->get_type() == ScatterPathModule::TYPE_INSTANCE)) return true;
	}
	for (const Ref<ScatterPathFilter> &s : all_filters())
		if (s->get_filter_type() > ScatterPathFilter::TYPE_OUTER_CURVE || s->get_operation() != ScatterPathFilter::OP_UNION || s->scripted()) return true;
	return false;
}

// Names of zones that something refers to and that aren't there.
PackedStringArray TerrainPath::missing_zones() const {
	const PackedStringArray names = get_zone_names();
	PackedStringArray o;
	auto look = [&](const String &p_name) {
		if (!p_name.is_empty() && !names.has(p_name) && !o.has(p_name)) o.push_back(p_name);
	};
	for (int i = 0; i < path_meshes.size(); i++)
		if (const Ref<ScatterPathMesh> r = path_meshes[i]; r.is_valid()) {
			look(r->get_zone());
			const Array pieces = r->get_modules();
			for (int k = 0; k < pieces.size(); k++)
				if (const Ref<ScatterPathModule> p = pieces[k]; p.is_valid() && p->takes_filters()) look(p->get_zone());
		}
	for (const Ref<ScatterPathFilter> &r : all_filters())
		if (r->get_filter_type() == ScatterPathFilter::TYPE_ZONE) look(r->get_zone());
	if (get_profile().is_valid()) {
		const Array layers = get_profile()->get_layers();
		for (int i = 0; i < layers.size(); i++)
			if (const Ref<ScatterLayer> l = layers[i]; l.is_valid()) look(l->get_path_zone());
	}
	return o;
}
