#pragma once
// TerrainPath.zones (ScatterPathZone: named parts of a path, from rules). The arithmetic is in core/path_zone.h.

#include <functional>
#include <map>
#include <set>
#include <unordered_map>
#include <vector>

#include "core/path_zone.h"
#include "path_meshes.h"

class TerrainPath;
class TerrainScatter;
class TerrainArea;

// A named part of a path (TerrainPath.zones). Its meshes, the layers along it and scripts refer to it by name.
class ScatterPathZone : public Resource {
	GDCLASS(ScatterPathZone, Resource);

public:
	String zone_name = "zone";
	void set_zone_name(const String &v);
	String get_zone_name() const { return zone_name; }
	Array filters; // ScatterPathFilter, one after the other
	void set_filters(const Array &v);
	Array get_filters() const { return filters; }
	SC_PROP(float, merge_distance, 10.f) // m: shorter gaps are closed (not what a Difference filter takes out)
	SC_PROP(float, min_length, 0.f) // m: shorter parts are left out
	// Starting points in the inspector (not saved). 0 = undo: what was there before the last one.
	void set_preset(int v);
	int get_preset() const { return 0; }

	int64_t owner_path_id = 0; // weak link to the path holding it
	void set_owner(int64_t p_path);

	ScatterPathZone();
	void update_label() { scatter_label_set(this, auto_label, zone_name.is_empty() ? String("(no name)") : zone_name); }

protected:
	String auto_label, last_name; // (the last name that wasn't empty: what the others call it)
	std::vector<std::pair<String, Array>> before_preset;
	void on_filter_changed() { emit_changed(); }
	static void _bind_methods();
	void _validate_property(PropertyInfo &p_property) const;
};

// Works out the zones of one path as it, the ground and what is around it are now. Made, asked and thrown away.
class PathZones {
public:
	struct Other { // a road or river near the path
		sc::bent::Band band;
		const TerrainPath *path;
		bool river;
	};
	explicit PathZones(const TerrainPath &p_path);
	bool valid() const { return n >= 2; }
	double total() const { return s.empty() ? 0.0 : s.back(); }
	// p_side: 1 the left, 2 the right, 3 the centre line (what holds on either side counts)
	const sc::zone::Spans &zone(const String &p_name, int p_side);
	// Where a mesh of the path is wanted (its zone and its filters). Only asked when it has some.
	sc::zone::Spans row(const ScatterPathMesh &p_row, int p_side) { return wanted(p_row.get_filters(), p_row.get_zone(), p_side); }
	// Where the filters of one of its modules hold; a set
	sc::zone::Spans piece(const ScatterPathModule &p_piece, int p_side) { return sc::zone::normalized(wanted(p_piece.get_filters(), p_piece.get_zone(), p_side), total(), loop); }
	float ground(double x, double z); // between the terrain's vertices; NaN = none
	const std::vector<Other> &others();
	double along(double p_curve_offset) const; // metres along the line, from metres along the curve
	Object *terrain_object() const { return terrain; }

	std::vector<sc::bent::Pt> line; // the centre line, every 0.5 m; y the path's own height
	std::vector<float> widths;
	std::vector<double> s;
	int n = 0;
	bool loop = false;

private:
	const TerrainPath &path;
	TerrainScatter *ts = nullptr;
	Object *terrain = nullptr;
	double vs = 1.0;
	std::unordered_map<int64_t, float> vertex;
	std::vector<float> points; // the curve's points, metres along the curve
	double curve_length = 0.0;
	std::map<std::pair<String, int>, sc::zone::Spans> known;
	std::set<std::pair<String, int>> asked;
	std::vector<Other> others_near;
	bool others_known = false;
	std::vector<float> heights; // the ground under the line
	const std::vector<float> &line_heights();
	sc::zone::Spans spans_of(ScatterPathFilter &p_rule, int p_side);
	sc::zone::Spans wanted(const Array &p_rules, const String &p_zone, int p_side);
	std::vector<sc::zone::Rule> rules_of(const Array &p_rules, int p_side);
};
