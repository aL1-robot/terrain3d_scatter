#pragma once

#include <atomic>
#include <deque>
#include <functional>
#include <map>
#include <memory>
#include <set>
#include <string>
#include <vector>

#include <godot_cpp/classes/image.hpp>
#include <godot_cpp/classes/node3d.hpp>
#include <godot_cpp/classes/resource.hpp>
#include <godot_cpp/classes/time.hpp>
#include <godot_cpp/variant/aabb.hpp>
#include <godot_cpp/variant/dictionary.hpp>
#include <godot_cpp/variant/rid.hpp>
#include <godot_cpp/variant/node_path.hpp>
#include <godot_cpp/variant/packed_byte_array.hpp>
#include <godot_cpp/variant/packed_string_array.hpp>
#include <godot_cpp/variant/string.hpp>
#include <godot_cpp/variant/vector2i.hpp>

#include "core/scatter_core.h"
#include "core/scatter_record.h"
#include "core/texture_rules.h"
#include "scatter_resources.h"
#include "terrain_path.h"
#include "terrain_area.h"

using namespace godot;

// Procedural scattering on top of Terrain3D. Generation runs in C++ worker threads straight from the
// terrain's height/control maps (no raycasts); results are written into Terrain3D's own instancer storage,
// so they are culled, LOD'd and saved with the terrain exactly like hand-painted instances.
// The engine-free form of a texture override (scatter_live_rules.cpp). False when it does nothing (off, no texture).
bool scatter_core_rule(const ScatterTextureOverride *p_rule, sc::TextureRule &r_out);

// Runs p_fn(0) .. p_fn(p_n - 1) on Godot's worker threads and waits for them. Also from a worker task.
void scatter_parallel(int p_n, const std::function<void(int)> &p_fn);

// A hash of every saved property of an object, its sub-resources included (meshes, textures and scenes: which one).
uint64_t settings_fingerprint(const Object *p_object, int p_depth, const std::function<bool(const String &)> &p_skip = nullptr);

class TerrainScatter : public Node3D {
	GDCLASS(TerrainScatter, Node3D);

private:
	struct VolumeScene {
		sc::Scene scene;
		std::vector<std::vector<int>> layer_mesh_ids; // per sorted layer
		int patch = -1; // Patch mode: this scene's patch, in tree order (-1: a Scatter area or the whole terrain)
	};
	// Everything a batch needs, immutable once the jobs start.
	struct Snapshot {
		sc::TerrainView terrain;
		std::vector<std::unique_ptr<VolumeScene>> volumes; // one per active volume (or one whole-terrain scene)
		std::vector<PackedByteArray> keep_alive; // keeps region map bytes valid for worker threads
		std::vector<std::shared_ptr<const void>> keep; // the same for maps shared with the node (ground_regions, sculpt_stage)
		// This snapshot's own copies of the regions it changes: the others are shared and must not be written.
		std::map<std::pair<int, int>, std::shared_ptr<float>> own_heights;
		std::map<std::pair<int, int>, std::shared_ptr<uint32_t>> own_controls;
		float *height_rw(int p_rx, int p_rz); // to write into (null = no such region)
		uint32_t *control_rw(int p_rx, int p_rz);
		void hash_regions(); // works out the height and hole hashes that are missing
		std::vector<int> mesh_ids; // all mesh ids owned by any layer
		std::vector<float> mesh_height_offset; // parallel to mesh_ids
		int region_size = 256;
		float vertex_spacing = 1.f;
		float dirty_margin = 0.f;
		float density_scale = 1.f; // B3: 1 = full density, < 1 while a low-density preview is running
		// D7 shared meshes: scenes of other TerrainScatter nodes on this terrain that use some of this node's mesh ids.
		// Their instances of those meshes are merged into every cell this node writes, so nodes never wipe each other.
		std::vector<std::unique_ptr<VolumeScene>> partners;
		std::set<int> shared_ids; // mesh ids this node shares with at least one other node
		std::map<int, std::vector<uint64_t>> partner_nodes; // shared mesh id -> the other nodes using it
		// F1 / D5: protect-terrain areas of every node on this terrain, and whether any scene changes the terrain.
		std::vector<std::shared_ptr<const sc::Mask>> protect; // every protect area (paths and sculpt areas)
		std::vector<std::shared_ptr<const sc::Mask>> protect_all; // only those for all layers (objects' terrain changes)
		struct LayerMask { // hole and protect areas limited to some of this node's layers
			std::shared_ptr<const sc::Mask> mask;
			std::set<std::string> names;
			int patch = -1; // a patch's cut: skips its own scene and later patches' scenes (-1: a hole, cuts all)
			bool except = false; // names are the layers it does NOT apply to (an all-layers area with per-layer overrides)
			bool applies_to(const std::string &p_layer) const { return names.count(p_layer) != (size_t)except; }
		};
		std::vector<LayerMask> layer_holes, layer_protect;
		// protect areas for all layers, also those with per-layer overrides (for ground paint, which is no layer)
		std::vector<std::shared_ptr<const sc::Mask>> protect_ground;
		bool any_influence = false;
		bool any_paint = false; // D2
		// D3: this node's paths, carved into `terrain` already; per cell what they change (written with the cell)
		struct PathCell {
			std::vector<float> delta;
			std::vector<int> tex;
			std::vector<float> blend;
			std::vector<int> base; // Phase 4: the base texture the path sets under its paint (-1 = the pixel keeps its own)
			bool painted = false;
			bool moved = false; // delta is not all 0
		};
		std::map<std::pair<int, int>, std::shared_ptr<const PathCell>> path_cells;
		// E1: what this node's sculpt areas change, per cell
		struct SculptCell {
			std::vector<float> delta;
			std::vector<uint32_t> mask, bits; // control map fields (empty = none)
			std::vector<uint8_t> over_path; // areas after paths: their texture replaces the path's (empty = nowhere)
			std::vector<uint8_t> color_on; // colour map (empty = none)
			std::vector<uint32_t> color;
		};
		std::map<std::pair<int, int>, SculptCell> sculpt_cells; // a cell here holds sculpt_base's changes too
		std::shared_ptr<const std::map<std::pair<int, int>, SculptCell>> sculpt_base; // those of the areas under the paths
		const SculptCell *sculpt_cell(const std::pair<int, int> &p_c) const {
			const auto it = sculpt_cells.find(p_c);
			if (it != sculpt_cells.end()) return &it->second;
			if (!sculpt_base) return nullptr;
			const auto b = sculpt_base->find(p_c);
			return b == sculpt_base->end() ? nullptr : &b->second;
		}
		std::map<std::pair<int, int>, std::vector<uint32_t>> sculpt_colors; // region -> colour words without this node's changes
		bool own_sculpt = false;
		bool own_paths = false; // this node has paths (cells without a PathCell then get none)
		std::shared_ptr<const sc::ShownRules> shown_rules; // for the paint areas, once one needs it
		bool shown_rules_known = false;
		std::shared_ptr<const sc::PathField> scatter_paths; // paths the layers react to (this and earlier nodes)
		std::shared_ptr<const sc::PathField> wet_paths; // this node's paths, when one of them wets its banks
		std::vector<sc::LakeDef> lakes; // this node's, dug into `terrain` already (in path_cells, like the paths)
		// texture overrides: per region, the rule word of every pixel (ctl::RULE_NONE = none). Empty = no rules.
		std::map<std::pair<int, int>, std::shared_ptr<const std::vector<uint16_t>>> rule_words;
		// texture override masks: the rule names the layers' masks use (index = mask group) and where each group shows
		std::vector<String> mask_groups;
		std::shared_ptr<const sc::RuleMaskView> rule_masks;
		uint64_t rule_mask_hash = 0; // what rule_masks was worked out from (0 = none): part of the layer cache keys
		sc::Scene ground_scene; // terrain + protect only: finishes the ground of a cell when no volume scene exists
		float ground_scene_protect_factor(float x, float z) const {
			float p = 0.f;
			for (const auto &m : protect) p = std::max(p, m->sample(x, z));
			return p;
		}
	};
	struct CellParts {
		int cx = 0, cz = 0;
		std::vector<sc::CellResult> parts; // one per VolumeScene
		std::vector<sc::CellResult> partner_parts; // D7 shared meshes: one per Snapshot::partners scene
		bool has_delta = false; // F1: delta holds this node's terrain change for the cell (else: none)
		std::vector<float> delta;
		bool has_paint = false; // D2: tex / blend hold this node's paint for the cell (tex -1 = none)
		std::vector<int> tex;
		std::vector<float> blend;
		std::vector<uint32_t> mask, bits; // E1: control map fields of sculpt areas (empty = none)
		std::vector<uint8_t> color_on; // E1: their colour map pixels (empty = none)
		std::vector<uint32_t> color;
		std::vector<uint8_t> wet; // river wetness over the colour map, 0..255 (empty = none)
		std::vector<uint16_t> rule; // texture overrides: the rule word per pixel (empty = none)
		bool rules_only = false; // only `rule` was worked out: apply_cell repaints it and leaves everything else
	};
	struct Batch {
		std::shared_ptr<Snapshot> snap;
		std::vector<Vector2i> cells;
		std::vector<uint8_t> rules_only; // per cell: a rules-only job
		std::vector<CellParts> results;
		int64_t group_id = -1;
		uint64_t started_usec = 0; // S2
		size_t applied = 0;
		bool jobs_done = false;
		// A1.5: cells that went stale while the batch was running (a newer change queued them again). Workers skip them
		// if they have not started yet, and the main thread never writes them: the requeued copy is generated with the
		// new settings instead. Written on the main thread, read by the workers.
		std::unique_ptr<std::atomic<bool>[]> stale;
	};

	NodePath terrain_path;
	Ref<ScatterProfile> profile;
	bool auto_update = true;
	bool scatter_on_ready = false;
	bool whole_terrain_without_volumes = false;
	float debounce_seconds = 0.4f;
	float apply_budget_ms = 4.f;
	int batch_cells = 96;
	bool debug_log = false;
	String last_warning_key; // so the editor warning icon is only refreshed when the warnings actually change
	bool redraw_after_scatter = true;

	// B3: pause + low-density preview while a value is being dragged.
	bool paused = false; // pause_updates: changes are remembered (dirty) but nothing is re-scattered until unpaused
	bool preview_while_dragging = true;
	bool area_preview_while_dragging = false; // re-scattered while moved or resized (paint areas copy the whole terrain each run)
	bool path_preview_while_dragging = true; // the same for paths and their sliders
	float preview_density = 0.25f; // fraction of the normal density used for previews
	float preview_settle_seconds = 0.6f; // quiet time after the last change before the full-density pass
	bool use_preview = false; // the next batches are generated at preview density
	std::set<std::pair<int, int>> preview_cells; // cells that were generated (or are queued) at preview density
	uint64_t last_change_usec = 0;
	int change_streak = 0; // consecutive changes that arrived less than DRAG_WINDOW apart

	std::deque<Vector2i> pending;
	std::set<std::pair<int, int>> pending_set;
	std::set<std::pair<int, int>> dirty;
	// texture overrides changed and no layer reads textures: these cells only need their rule words repainted, no layer is
	// placed again (a cell also in `dirty`, or holding this node's paint, is done in full instead)
	std::set<std::pair<int, int>> rule_dirty;
	std::set<std::pair<int, int>> pending_rules_only; // queued cells that are rules-only jobs
	float dirty_timer = 0.f;
	float volume_scan_timer = 0.f;
	bool dirty_clear_only = false;
	std::unique_ptr<Batch> batch;
	std::set<std::pair<int, std::pair<int, int>>> touched; // (mesh_id, region loc) awaiting update_mmis
	uint64_t connected_data_id = 0;
	std::set<uint64_t> connected_volumes;
	// A1: every Resource whose `changed` signal we listen to (profiles, layers, avoid rules).
	std::vector<Ref<Resource>> watched;
	std::set<uint64_t> watched_ids;

	// A4: what each volume last covered, so removing a volume (or invalidating its shape) can still clear its footprint.
	struct VolumeRecord {
		AABB bounds; // current + last baked footprint
		std::vector<int> mesh_ids; // mesh ids its profile owns
		int mode = 0; // D5: the volume's mode when last seen (a protect area that changes affects every node)
		bool ground = false; // a path that changes the terrain, or did when it was last redone
	};
	std::map<uint64_t, VolumeRecord> volume_records;
	bool volumes_initialized = false;
	std::set<int> extra_clear_ids; // mesh ids of removed volumes, cleared on the next run
	// B5c: mesh ids owned at the last settings change. An id that drops out (layer removed, preset replaced the layers,
	// id taken out of mesh_ids) goes into extra_clear_ids, so its scattered instances are cleared instead of left behind.
	std::set<int> last_owned_ids;
	bool owned_ids_known = false;
	std::set<int> current_owned_ids() const;
	void track_owned_ids();

	// B6: safety. Editor only; at runtime none of this is used.
	// - record: what the scatter wrote (per mesh id and 32 m cell), saved as a text file next to the terrain data. It is how
	//   hand-painted instances in an owned mesh id are told apart from scatter output, and how leftovers of deleted volumes are found.
	// - recorder / undo_store: before-images of every cell a user-started run (Scatter all, Clear all, Cancel) changes, so Ctrl+Z restores them.
	struct UndoEntry {
		Variant before; // Terrain3D cell triple [transforms, colors, true], or nil when the cell did not exist
		Variant after;
		int rec_before = -1; // record count before / after (-1 = not recorded)
		int rec_after = -1;
	};
	using DeltaCells = std::map<std::pair<int, int>, std::vector<float>>; // F1: cell -> delta (empty vector = none)
	struct PaintUndo { // D2: a cell's control words and this node's paint record for it
		std::vector<uint32_t> pixels;
		bool had = false;
		sc::PaintCell cell;
		bool had_rule = false; // texture overrides
		sc::RuleCell rule;
	};
	using PaintCells = std::map<std::pair<int, int>, PaintUndo>;
	struct UndoSnapshot {
		String title;
		std::map<sc::CellKey, UndoEntry> entries;
		DeltaCells delta_before, delta_after; // F1
		PaintCells paint_before, paint_after; // D2
		PaintCells color_before, color_after; // E1
		bool stream_cleared_before = false, stream_cleared_after = false; // S1: Clear all hides streamed layers too
		int64_t instances = 0; // instances held in the before-images (memory estimate)
	};
	struct Recorder {
		bool active = false;
		bool overflow = false;
		String title;
		std::map<sc::CellKey, UndoEntry> entries;
		DeltaCells delta_before; // F1: terrain-change cells as they were before the run
		PaintCells paint_before; // D2
		PaintCells color_before; // E1
		bool stream_cleared_before = false; // S1
		int64_t instances = 0;
	};
	Recorder recorder;
	std::map<int64_t, UndoSnapshot> undo_store;
	int64_t next_undo_id = 1;
	int64_t undo_store_instances = 0;
	int undo_memory_mb = 256; // 0 = no undo for Scatter all / Clear all / Cancel
	sc::WriteRecord record;
	bool record_loaded = false;
	bool record_dirty = false;
	String record_loaded_path;
	bool record_unsaved_warned = false;
	bool allow_overwrite = false; // this run may overwrite cells the record does not explain (set by confirming the dialog)
	int64_t skipped_foreign_cells = 0; // cells the current run left alone because they hold hand-painted instances
	int64_t last_skipped_foreign_cells = 0;

	// B5a: deleting the node in the editor removes what it scattered. Editor only.
	// On EXIT_TREE the terrain is remembered and a deferred check decides what happened: still out of the tree while the terrain
	// is in it = the node was deleted (not moved, not a scene switch or close), then its mesh ids are cleared.
	bool clear_on_delete = true;
	int64_t exit_terrain_id = 0; // Terrain3D this node pointed at when it left the tree
	bool exit_check_queued = false;
	bool removed_cleanup_done = false; // true after a delete cleanup: undoing the delete re-scatters once the node is back
	Object *exit_cleanup_terrain = nullptr; // only set while the delete cleanup runs: get_terrain() answers with it while outside the tree
	std::set<std::string> footprint_warned; // layers already warned about an unreadable mesh size (no repeat on every live update)

	// D7: stack of TerrainScatter nodes on one terrain (scene-tree order, top first)
	String scatter_uid; // stable id: names the record file, survives renames; regenerated for duplicates
	bool quiet_build = false; // set while an earlier node builds its layers for a later node: no warnings, no prints
	// S1: set while the stream snapshot is built: only stream_near_camera layers emit, on the terrain as it is now
	bool stream_build = false;
	void ensure_uid();
	// 0.9.0: a scene saved as a copy (Save As, a duplicated .tscn) carries the original's ids, so both would use the same
	// data files. saved_scene: the scene file this node was last saved in; opening (or saving) it under another name
	// while that file still has these ids makes this node and its areas take new ids, with copies of their files.
	String saved_scene;
	String own_scene_path() const;
	void check_scene_copy(bool p_after_save);
	void become_copy(const String &p_original);
	// Mesh ids this node's profiles list, before removing the ones earlier nodes own.
	std::vector<int> raw_owned_ids() const;
	// D7 shared meshes: copies the scenes of the other nodes that use this snapshot's mesh ids into snap.partners.
	void add_partner_scenes(Snapshot &r_snap);
	// Safety net: cells holding a terrain change or paint of this node that no current volume or path can reach any more
	// are redone (taking the change back out). Cells already queued for that are remembered, so nothing loops.
	std::set<std::pair<int, int>> reconcile_queued;
	float ground_reach = 0.f; // widest reach of a mound / paint seen in the last snapshot (m)
	void reconcile_ground();
	// N1 safety net for scattered instances: recorded cells of a mesh that no enabled Scatter / Patch area (of any node on
	// the terrain) using that mesh can reach any more are redone, which clears them (an area deleted while the cleanup
	// could not run, e.g. the scene was closed first). Keys already queued are remembered, so nothing loops.
	std::set<sc::CellKey> reconcile_inst_queued;
	void reconcile_instances();
	// N1: cells a removed area or path left behind. Redone even with auto_update off or paused: removing something always
	// takes back what it made. Areas removed while auto_update was off are remembered, so an undo puts their result back too.
	std::set<std::pair<int, int>> removal_dirty;
	std::set<uint64_t> removed_shape_ids;
	void mark_removed_cells(const std::set<std::pair<int, int>> &p_cells, const char *p_reason);
	void process_removals();
	// N1: the data files (record, terrain changes, paint, colour) are written only when the scene is saved, together with
	// the terrain (Terrain3D saves its data then too), so the two always match: closing without saving drops both.
	bool file_flush = false;
	void flush_data_files();
	// D7: TerrainScatter nodes on p_terrain (also works while this node is leaving the tree), without p_exclude.
	static std::vector<TerrainScatter *> nodes_on_terrain(Object *p_terrain, const TerrainScatter *p_exclude);
	std::set<uint64_t> partner_records_touched; // other nodes whose record this node updated (saved when the run ends)
	// D7: adds the layers of earlier nodes that this scene's avoid rules point at ("<node>/<layer>"), as obstacle-only
	// layers in front of the scene's own layers. Fills r_names with the qualified name -> scene layer indices.
	void add_upstream_layers(const std::vector<Ref<ScatterLayer>> &p_layers, VolumeScene &r_vs, std::map<std::string, std::vector<int>> &r_names);
	// D7: later nodes whose rules point at this node get the cells this node is about to redo (plus a ring).
	void cascade_dirty(const std::set<std::pair<int, int>> &p_cells);

	// F1: non-destructive terrain changes (editor only). Terrain3D's heights = your terrain + every node's delta.
	// This node's delta is kept per 32 px cell and saved next to the terrain data (scatter_terrain_delta_<uid>.dat).
	bool terrain_changes = true;
	sc::DeltaStore delta;
	bool delta_loaded = false;
	String delta_loaded_path;
	bool delta_dirty = false;
	bool delta_unsaved_warned = false;
	std::map<std::pair<int, int>, std::map<std::pair<int, int>, std::vector<float>>> height_diffs; // region -> its cells' pending height changes
	std::set<std::pair<int, int>> delta_changed_cells; // cells whose delta or paint changed since the last flush (stack cascade)
	// D2: paint, kept like the delta: what this node painted and what was there before (scatter_terrain_paint_<uid>.dat)
	sc::PaintStore paint;
	bool paint_loaded = false;
	String paint_loaded_path;
	bool paint_dirty = false;
	struct PaintJob {
		int cx = 0, cz = 0;
		std::vector<int> tex;
		std::vector<float> blend;
		std::vector<uint32_t> mask, bits; // E1
		std::vector<uint16_t> rule; // texture overrides
	};
	std::map<std::pair<int, int>, std::vector<PaintJob>> paint_jobs; // region -> cells waiting to be painted
	String get_paint_path() const;
	void load_paint();
	void save_paint();
	void queue_paint_cell(int p_cx, int p_cz, const int *p_tex, const float *p_blend, int p_region_size, const std::vector<uint32_t> *p_mask = nullptr, const std::vector<uint32_t> *p_bits = nullptr,
			const std::vector<uint16_t> *p_rule = nullptr);
	// Texture overrides (TerrainScatter.texture_overrides): a stack of ScatterTextureOverride that replaces Terrain3D's two-texture
	// autoshader where the terrain is autoshaded. Worked out per region (cached by content) when a snapshot is built,
	// written with the paint (the rule record lives in `paint`, its file is scatter_terrain_rules_<uid>.dat).
	Array texture_overrides;
	std::vector<Ref<Resource>> rule_watched;
	// Live texture overrides (scatter_live_rules.cpp). Editing texture_overrides writes nothing: the editor's terrain shader shows
	// them per pixel. "Bake" copies them into baked_texture_overrides (and the autoshader settings into baked_autoshade);
	// only the baked copy is written into the control map and seen by layers' texture filters and override masks.
	Array baked_texture_overrides; // copies of the rules, saved with the scene (hidden)
	PackedFloat32Array baked_autoshade; // slope, height reduction, base, overlay at the bake (empty = the material's now)
	struct LiveRules {
		bool installed = false; // the terrain shader has the rules
		RID shader; // Terrain3D's shader (its code is changed on the rendering server only, never in a resource)
		String injected_code; // what we set; Terrain3D regenerating its shader replaces it
		RID mask_tex, fields_tex, shapes_tex; // Texture2DArrays in the order of Terrain3D's region layers
		std::vector<Vector2i> layers; // region locations in that order
		std::map<std::pair<int, int>, PackedByteArray> heights; // per region, read once (refreshed when the ground changes)
		std::vector<float> radii; // shape radii in shapes_tex's channels
		float path_max = 0.f;
		bool shapes_used = false;
		std::shared_ptr<const sc::PathField> paths;
		std::vector<std::shared_ptr<const sc::Mask>> protect;
		uint64_t fields_key = 0; // radii and path reach the fields were built for
		bool rebuild = true; // everything again (regions added or removed, paths or protect areas changed)
		std::set<std::pair<int, int>> ground_dirty, mask_dirty; // regions to redo
		float delay = 0.f, poll = 0.f;
		bool params_dirty = true;
		uint64_t params_hash = 0;
		bool unbaked = false; // cached: the rules (or the autoshader) differ from the bake
		bool bake_running = false; // a bake was asked for and is being written
		uint64_t live_hash = 0, baked_hash = 0;
	};
	LiveRules live;
	void live_rules_process(double p_delta);
	bool live_rules_install(Object *p_terrain);
	void live_rules_uninstall();
	std::shared_ptr<const sc::PathField> rule_paths();
	std::shared_ptr<const sc::ShownRules> shown_rules(Object *p_terrain); // null = no overrides
	bool live_rules_build_maps(Object *p_terrain, bool p_all);
	void live_rules_push_params(Object *p_terrain);
	// regions whose control words (and, p_ground, heights) changed: the live maps follow
	void live_rules_regions_changed(const std::set<std::pair<int, int>> &p_regions, bool p_ground);
	std::vector<String> baked_rule_names() const; // mask names of the baked rules
	void update_rules_baked_state();
	static uint64_t rule_settings_hash(const Array &p_rules, const float *p_autoshade);
	void migrate_baked_rules();
	void live_map_job(int p_index);
	struct LiveJobs { // live_rules_build_maps' worker jobs
		std::vector<std::pair<int, int>> regions;
		std::vector<PackedByteArray> control, fields, shapes, mask;
		const sc::TerrainView *view = nullptr;
		int region_size = 0;
		float vertex_spacing = 1.f;
	} live_jobs;
	struct RuleRegion {
		uint64_t key = 0;
		std::shared_ptr<const std::vector<uint16_t>> words;
		std::shared_ptr<const std::vector<uint8_t>> masks; // where each mask group shows (null = nowhere, or no groups)
	};
	std::map<std::pair<int, int>, RuleRegion> rule_regions; // cache, by region
	std::map<std::pair<int, int>, RuleRegion> stream_rule_regions; // the same for stream snapshots (the finished terrain)
	uint64_t autoshade_hash = 0; // the terrain material's autoshader settings at the last check
	float rules_poll = 0.f;
	// p_groups: the mask groups' rule names (rules named so get that group); null = none
	sc::TextureRuleSet build_rule_set(Object *p_terrain, const std::vector<String> *p_groups = nullptr) const;
	bool rules_active(); // terrain changes seen and at least one enabled rule with a texture
	// false: many regions, started in the background (p_async): build the snapshot again once ground_job is done
	bool build_rule_words(const std::shared_ptr<Snapshot> &p_snap, Object *p_terrain, std::map<std::pair<int, int>, RuleRegion> &r_cache, bool p_async);
	int mask_group(Snapshot &r_snap, const String &p_name); // the group of a rule name (-1: no enabled rule has it)
	std::set<String> rule_name_set; // names of the enabled rules, filled when a snapshot is built
	void on_rules_changed();
	void mark_rules_dirty(const char *p_reason);
	void connect_rules();
	int wanted_data_version() const;
	String get_rules_path() const;
	// E1: the colour map of sculpt areas (paint tools Color and Wetness), kept like the paint (scatter_terrain_color_<uid>.dat)
	sc::PaintStore color;
	bool color_loaded = false, color_dirty = false, color_warned = false;
	String color_loaded_path;
	struct ColorJob {
		int cx = 0, cz = 0;
		std::vector<uint8_t> on, touch; // touch empty = the whole cell
		std::vector<uint32_t> val;
		std::vector<uint8_t> wet; // river wetness (empty = none)
	};
	std::map<std::pair<int, int>, std::vector<ColorJob>> color_jobs;
	String get_color_path() const;
	void load_color();
	void save_color();
	void queue_color_cell(int p_cx, int p_cz, const std::vector<uint8_t> &p_on, const std::vector<uint32_t> &p_val, int p_region_size, const std::vector<uint8_t> &p_wet = std::vector<uint8_t>());
	void flush_colors(Object *p_terrain);
	struct AutoShade { // the terrain material's autoshader
		bool on = true;
		float slope = 1.f, reduction = 0.1f;
		int base = 0, over = 1;
	};
	// E1 sculpt areas (terrain_sculpt.cpp)
	struct LivePaint { // a cell being painted right now: only touched pixels change
		std::vector<uint8_t> touch;
		std::vector<uint32_t> mask, bits;
	};
	sc::DeltaStore sculpt_before; // what the areas before the paths add, for get_base_height
	bool sculpt_before_valid = false;
	uint64_t sculpt_live_id = 0; // the area being painted (updates wait until the stroke ends)
	std::shared_ptr<SculptCache> sculpt_live; // what it is painted into: a window around it (or the area's own field)
	size_t sculpt_live_done = 0; // its stamps that are in the terrain
	std::set<std::pair<int, int>> sculpt_live_cells; // cells the running stroke changed
	std::set<std::pair<int, int>> sculpt_live_regions; // regions it changed (collision and height range follow at its end)
	Array added_regions; // regions sculpt areas added (Vector2i)
	static constexpr int MAX_ADD_REGIONS = 256; // missing regions one area adds at once (see sculpt_add_regions)
	int64_t add_regions_warned = 0; // the size last warned about
	std::vector<TerrainArea *> find_sculpts() const; // enabled, in scene-tree order
	// What a run needs to know of a sculpt area, so its strokes can be worked out on a worker thread.
	struct SculptDesc {
		uint64_t area_id = 0, key = 0, fill_key = 0, plain_key = 0; // key: everything its result depends on besides the ground
		String name;
		sc::SculptXform xf;
		std::vector<std::shared_ptr<const sc::SculptStroke>> strokes; // in layer order, as the layers change them
		std::vector<uint64_t> hashes;
		std::vector<std::shared_ptr<const sc::Brush>> brushes; // per stroke
		PackedVector2Array poly;
		sc::SculptRect rect; // what the strokes and the fill can reach
		sc::SculptFill fill;
		AutoShade shade;
		std::shared_ptr<const sc::ShownRules> rules; // the texture overrides a brush starts from (null = none, or no texture strokes)
		float feather = 0.f, amount = 1.f;
		bool want_control = false, want_color = false, clip = true, respect_protect = false, after = false;
		std::shared_ptr<SculptCache> cache;
	};
	SculptDesc sculpt_desc(TerrainArea *p_area, Snapshot &r_snap, Object *p_data, const sc::SculptRect *p_only = nullptr);
	static std::shared_ptr<SculptCache> ensure_sculpt(SculptDesc &r_desc, const Snapshot &p_snap, bool p_window = false);
	static float sculpt_weight(bool p_clip, bool p_respect_protect, const SculptCache &p_cache, size_t p_index, float p_x, float p_z, const std::vector<std::shared_ptr<const sc::Mask>> &p_protect);
	static void build_sculpt(Snapshot &r_snap, std::vector<SculptDesc> &r_descs, bool p_after); // no nodes: may run on a worker thread
	// The ground between snapshots (scatter_ground.cpp)
	struct GroundRegion {
		PackedByteArray raw_h, raw_c; // Terrain3D's buffers when last looked at: held, so a change shows as another buffer
		const uint8_t *raw_hp = nullptr, *raw_cp = nullptr;
		uint64_t delta_print = 0, paint_print = 0, raw_h_hash = 0; // what this node had changed here
		std::shared_ptr<const float> h; // without this node's changes (and the later nodes')
		std::shared_ptr<const uint32_t> c;
		uint64_t h_hash = 0, c_hash = 0, hole_hash = 0;
	};
	std::map<std::pair<int, int>, GroundRegion> ground_regions;
	void refresh_ground(Object *p_data, int p_region_size, const std::vector<const sc::DeltaStore *> &p_subtract, const std::vector<const sc::PaintStore *> &p_unpaint);
	void use_ground(Snapshot &r_snap, bool p_finished);
	struct SculptStage { // the ground after the areas under the paths
		uint64_t key = 0;
		std::map<std::pair<int, int>, std::pair<std::shared_ptr<const float>, uint64_t>> heights; // changed regions, with their hash
		std::map<std::pair<int, int>, std::pair<std::shared_ptr<const uint32_t>, uint64_t>> controls;
		std::shared_ptr<const std::map<std::pair<int, int>, Snapshot::SculptCell>> cells;
		std::map<std::pair<int, int>, std::vector<uint32_t>> colors;
		std::vector<std::shared_ptr<SculptCache>> caches;
	};
	std::shared_ptr<SculptStage> sculpt_stage;
	static uint64_t sculpt_stage_key(const Snapshot &p_snap, const std::vector<SculptDesc> &p_descs);
	static std::shared_ptr<SculptStage> take_sculpt_stage(Snapshot &r_snap, const std::vector<SculptDesc> &p_descs, uint64_t p_key);
	static void use_sculpt_stage(Snapshot &r_snap, const std::shared_ptr<const SculptStage> &p_stage);
	bool apply_sculpts_before(const std::shared_ptr<Snapshot> &p_snap, std::vector<SculptDesc> &p_descs, bool p_async);
	void finish_sculpt_stage(const std::vector<SculptDesc> &p_descs, const std::shared_ptr<SculptStage> &p_stage);
	static constexpr double ASYNC_WORK = 4.0e6; // vertices: below this the editor doesn't notice
	static constexpr int ASYNC_REGIONS = 32; // the same for texture overrides
	struct GroundJob { // worked out in the background while the run waits: the paint areas, or texture overrides
		int64_t task = -1, group = -1;
		uint64_t started = Time::get_singleton()->get_ticks_usec();
		std::shared_ptr<Snapshot> snap;
		std::vector<SculptDesc> descs;
		uint64_t key = 0;
		std::shared_ptr<SculptStage> stage;
		sc::TextureRuleSet rules;
		std::vector<std::pair<int, int>> regions;
		std::vector<uint64_t> keys;
		std::vector<std::shared_ptr<std::vector<uint16_t>>> words;
		std::vector<std::shared_ptr<std::vector<uint8_t>>> masks;
		bool resume = false; // snap is complete but for this: carry on with it instead of building it again
		uint64_t serial = 0; // ... as long as nothing else was queued
		bool preview = false;
	};
	std::unique_ptr<GroundJob> ground_job;
	int ground_retries = 0;
	bool ground_job_done() const;
	void finish_ground_job();
	// Paths and sculpt areas over changed ground: a path is redone as a whole, an area where its strokes meet the change.
	// p_from: the path or area whose change it is (null: the terrain itself).
	void mark_dependents(const AABB &p_area, const TerrainArea *p_from = nullptr);
	float ground_change_reach(bool p_ground); // m a change reaches beyond the neighbouring cells, which are always redone
	bool path_needs_run(TerrainPath *p_path, const AABB &p_area); // a path that leaves the terrain alone: anything to redo?
	float last_dirty_margin = -1.f; // the last snapshot's dirty_margin (-1 = none yet)
	std::set<uint64_t> mesh_paths; // paths whose meshes are rebuilt without a run, once their changes stop
	float mesh_paths_timer = 0.f;
	// Paths being dragged with path_preview_while_dragging. Their runs only bring their own meshes up to date; the other
	// paths' and the lakes' wait until it is over (meshes_due).
	std::set<uint64_t> moving_paths;
	uint64_t moving_usec = 0; // their last change
	double moving_mesh_ms = 0.0; // what their meshes took in the last run
	bool meshes_due = false;
	bool zone_check = false; // look whether the layers in a path's zone still stand in it (check_layer_zones)
	int zone_reruns = 0;
	void check_layer_zones();
	bool paths_moving() const;
	void update_meshes(); // of the paths and lakes, from the ground as it is now
	void sculpt_region_colors(Snapshot &r_snap, Object *p_data, int p_rx, int p_rz);
	enum LiveState { LIVE_READY, LIVE_OUTSIDE, LIVE_WAIT };
	bool sculpt_live_window(TerrainArea *p_area, const sc::SculptRect &p_rect, bool p_busy);
	LiveState sculpt_live_ensure(TerrainArea *p_area, const sc::SculptRect &p_need, const sc::SculptStroke &p_stroke, size_t p_done, bool p_busy);
	void own_changes(std::vector<const sc::DeltaStore *> &r_subtract, std::vector<const sc::PaintStore *> &r_unpaint);
	void sculpt_live_write(TerrainArea *p_area, const sc::SculptRect &p_rect, const std::vector<float> &p_before, const std::vector<uint32_t> &p_control_before, const std::vector<uint32_t> &p_color_before);
	void flush_controls(Object *p_terrain);
	// heights, then paint, then the stack cascade
	void flush_ground(Object *p_terrain);
	void cascade_ground_changes();
	// D2 undo: reads / writes the control words of cells (grouped per region)
	void read_control_cells(Object *p_terrain, const std::vector<std::pair<int, int>> &p_cells, std::map<std::pair<int, int>, std::vector<uint32_t>> &r_out, bool p_color = false) const;
	void write_control_cells(Object *p_terrain, const std::map<std::pair<int, int>, const std::vector<uint32_t> *> &p_cells, bool p_color = false);
	String get_delta_path() const;
	void load_delta();
	void save_delta();
	// Who changes Terrain3D's heights, paint and colour: the editor (or a test session). A game never does.
	bool terrain_writes_allowed() const;
	// terrain_changes on and terrain_writes_allowed(): the editor making, moving and taking back changes.
	bool terrain_changes_active() const;
	// What a scatter run places objects on: the changes worked out as the editor does, in a game too while this node's
	// record of them is there (otherwise a game sees the terrain as saved).
	bool terrain_changes_seen();
	// Sets this node's delta for one cell to p_new (N*N floats) and queues the height difference. Notes the old cell for undo.
	void write_delta_cell(int p_cx, int p_cz, const float *p_new, int p_region_size);
	// Writes the queued height differences into Terrain3D (one pass per region), updates its maps and collision, and
	// tells the later nodes of the stack which cells changed under them.
	void flush_heights(Object *p_terrain, bool p_live = false);
	void finish_heights(Object *p_terrain, const std::set<std::pair<int, int>> &p_regions); // height range and collision
	static AutoShade get_autoshade(Object *p_terrain);
	// D5: masks of the enabled protect-terrain volumes of every node on this terrain.
	// r_all / r_some (optional): the same areas split by affect_all_layers, r_some with the names of this node's layers.
	std::vector<std::shared_ptr<const sc::Mask>> collect_protect_masks(Object *p_terrain, std::vector<std::shared_ptr<const sc::Mask>> *r_all = nullptr, std::vector<Snapshot::LayerMask> *r_some = nullptr, std::vector<std::shared_ptr<const sc::Mask>> *r_ground = nullptr) const;
	// D5: a protect area changed: every other node on the terrain redoes those cells.
	void dirty_other_nodes(const std::set<std::pair<int, int>> &p_cells, const char *p_reason);
	uint64_t reconciled = 0; // what reconcile_ground last looked at
	std::set<std::pair<int, int>> cells_of(const AABB &p_area) const;

	uint64_t run_start_usec = 0;
	int64_t run_instances = 0;
	double last_duration_ms = 0.0;
	int64_t last_instance_count = 0;
	// A2: progress of the current run, in 32 m cells. Total grows when more cells are queued mid-run; both reset when the run ends or is cancelled.
	int64_t run_total_cells = 0;
	int64_t run_done_cells = 0;

	Object *get_terrain() const;
	Object *get_data(Object *p_terrain) const;
	void connect_terrain();
	void on_maps_edited(const AABB &p_area);
	// p_async: may return null with ground_job running (call again when it is done) instead of blocking for long
	std::shared_ptr<Snapshot> build_snapshot(bool p_with_terrain, bool p_async = false);
	bool finish_snapshot(const std::shared_ptr<Snapshot> &p_snap, Object *p_terrain, bool p_with_terrain, bool p_async);
	// D3: path fields for the layers, and this node's path carve / paint carved into the snapshot's heights
	void build_paths(Snapshot &r_snap, const std::vector<TerrainPath *> &p_own);
	// What the paths and lakes made of each cell in the last snapshot, and what that was worked out from: a cell whose
	// paths, lakes and starting ground are the same is taken over.
	struct PathCellKept {
		uint64_t key = 0;
		std::shared_ptr<const Snapshot::PathCell> cell; // null = nothing changes there
	};
	std::map<std::pair<int, int>, PathCellKept> path_cells_kept;
	float find_lake_level(TerrainArea *p_lake, const std::function<float(float, float)> &p_ground, const std::function<float(const TerrainPath *, float, float)> &p_river);
	void collect_lakes(Snapshot &r_snap, const sc::PathField *p_own, const std::map<const TerrainPath *, size_t> &p_index);
	void on_lake_level_changed(Object *p_lake);
	void queue_rect(float x0, float z0, float x1, float z1);
	std::vector<TerrainArea *> find_shapes() const; // volumes and paths (D3): everything whose changes are tracked
public:
	std::vector<TerrainArea *> find_volumes() const; // areas only (no paths)
	std::vector<TerrainPath *> find_paths() const; // D3, in scene-tree order
	// Goes up whenever a node or a brush changes the terrain's maps: what was read from them may be out of date.
	static uint64_t ground_revision;
	// A hash of the terrain's height and control maps in the cells within p_reach of a line.
	uint64_t ground_print(const PackedVector3Array &p_line, float p_reach) const;
private:
	void connect_volumes();
	void on_volume_changed(Object *p_volume);
	void track_volumes();
	void resync_watchers();
	void on_settings_changed();
	void note_change();
	void enter_preview();
	void leave_preview();
	void mark_dirty_all(const char *p_reason);
	void request_viewport_redraw();
	void freeze_name_seeds(const Array &p_layers);
	bool build_layers(Snapshot &p_snap, Object *p_assets, const Ref<ScatterProfile> &p_profile, VolumeScene &r_vs, TerrainArea *p_area = nullptr);
	void queue_cell(int cx, int cz, bool p_rules_only = false);
	// a texture filter of a layer here, or of a later node in the stack, sees the rule textures: rule edits then redo
	// the cells in full
	bool rules_reach_layers() const;
	static void copy_rule_words(const Snapshot &p_snap, CellParts &r_out);
	void start_next_batch();
	void run_job(int p_index);
	void apply_cell(const CellParts &p_res, Snapshot &p_snap, Object *p_data);
	void finish_run();
	void flush_touched(Object *p_terrain);
	void wait_for_batch();
	Node *find_terrain_node() const;
	void select_in_editor(uint64_t p_node_id); // B1
	void reset_progress() { run_total_cells = 0; run_done_cells = 0; }
	// A1.5: marks the running batch's unwritten cells that are in p_cells as stale. Returns how many were marked.
	int64_t drop_stale_batch_cells(const std::set<std::pair<int, int>> &p_cells);
	int64_t restarted_cells = 0; // A1.5: cells dropped from a running batch and regenerated with newer settings (this run)
	int64_t last_restarted_cells = 0;
	int64_t warned_foreign_cells = 0; // last "left N cells alone" count printed, so the log is not flooded
	bool gizmo_busy = false; // A2: the editor icon is redrawn (orange / white) when this flips

	// S1: layers with stream_near_camera. They are never written to Terrain3D; the cells around the camera are generated
	// on worker threads from a snapshot of the terrain as it is now and drawn straight through the RenderingServer, one
	// MultiMesh per cell, mesh and LOD, like Terrain3D's instancer. Cells out of range are freed (scatter_stream.cpp).
	struct StreamMeshInfo {
		int id = -1;
		bool enabled = true;
		int last_lod = 0;
		int last_shadow_lod = 0;
		int cast_shadows = 1; // GeometryInstance3D shadow casting setting
		float fade_margin = 0.f;
		float ranges[10] = {};
		uint32_t layers = 1;
		std::vector<Ref<Resource>> meshes; // per LOD (null = missing)
		Ref<Resource> material_override, material_overlay;
		float height_offset = 0.f;
		float reach() const; // where its last LOD ends, plus the fade margin
	};
	struct StreamDraw {
		RID mm, inst;
	};
	struct StreamCell {
		uint64_t generation = 0; // stream snapshot it was generated from
		std::vector<StreamDraw> draws;
		int64_t instances = 0;
	};
	struct StreamCellOut {
		int cx = 0, cz = 0;
		std::vector<std::pair<int, std::vector<float>>> meshes; // mesh id -> RS buffer, 16 floats per instance
	};
	struct StreamJob {
		std::shared_ptr<Snapshot> snap;
		uint64_t generation = 0;
		std::vector<Vector2i> cells;
		std::vector<StreamCellOut> out;
		int64_t group_id = -1;
	};
	std::shared_ptr<Snapshot> stream_snap;
	uint64_t stream_generation = 0;
	std::map<int, StreamMeshInfo> stream_meshes;
	uint64_t stream_mesh_hash = 0;
	std::map<std::pair<int, int>, StreamCell> stream_cells;
	std::unique_ptr<StreamJob> stream_job;
	bool stream_dirty = true; // the stream snapshot is out of date
	float stream_idle = 0.f; // seconds since the normal scatter was last busy
	float stream_poll = 0.f;
	float stream_radius = 0.f;
	bool stream_radius_warned = false;
	int64_t stream_instances = 0;
	// S1: Clear all also empties the streamed layers; they stay hidden (saved with the scene) until the next scatter run
	// finishes, like the stored layers stay empty until then.
	bool stream_cleared = false;
	float stream_kick = -1.f; // >= 0: s since a change the stream shows without waiting for the normal scatter (-1 = none)
	// S2: speed. Layer results shared between cells, batches and edits (normal and stream snapshots), keyed by content.
	std::shared_ptr<sc::LayerCache> layer_cache = std::make_shared<sc::LayerCache>();
	void assign_cache_keys(Snapshot &r_snap);
	// S2: what the layers looked like at the last settings change (fingerprints), to tell stream-only changes apart
	struct SettingsLayer {
		uint64_t fp = 0;
		bool stream = false;
		PackedInt32Array mesh_ids;
	};
	bool settings_known = false;
	std::map<uint64_t, SettingsLayer> settings_layers;
	struct SettingsProfile {
		uint64_t fp = 0; // its seed and which layers it has
		bool ground = false; // a layer shapes or paints the ground, so it can reach past its areas
	};
	std::map<uint64_t, SettingsProfile> settings_profiles;
	// What the last change of a setting asks for: nothing (the same value again, or a profile no area uses), only the
	// streamed layers, the areas and paths whose profile changed, or everything (not known what it was before).
	enum class SettingsScope { NOTHING, STREAM_ONLY, PROFILES, ALL };
	std::set<uint64_t> settings_changed; // PROFILES: which ones
	SettingsScope settings_change_scope();
	bool settings_stream_only(const std::vector<Ref<ScatterLayer>> &p_mine, const std::map<uint64_t, SettingsLayer> &p_before) const;
	void mark_profiles_dirty();
	std::vector<std::pair<int, int>> nearest_first(const std::set<std::pair<int, int>> &p_cells) const;
	int64_t skipped_same_cells = 0;
	std::shared_ptr<Snapshot> last_batch_snap; // S2: reused by the next batch while nothing new was queued
	uint64_t queue_serial = 0, last_snap_serial = 0;
	bool last_snap_preview = false;
	int dyn_batch_cells = 0; // S2: current batch size (batch_cells .. 1024)
	uint64_t prof_snapshot_us = 0, prof_generate_us = 0, prof_apply_us = 0; // S2: where a run's time goes (debug_log)
	int64_t prof_batches = 0, prof_apply_frames = 0;
	bool has_stream_layers() const;
	void stream_process(double p_delta);
	void stream_rebuild();
	bool stream_read_meshes(std::map<int, StreamMeshInfo> &r_out, uint64_t &r_hash) const;
	void stream_start_job(const Vector3 &p_camera);
	void run_stream_job(int p_index);
	void stream_apply(const StreamCellOut &p_out, uint64_t p_generation);
	void stream_free_cell(StreamCell &r_cell);
	void stream_clear(); // waits for the running job, frees every drawn cell
	void build_stream_terrain(Snapshot &r_snap, Object *p_data);

	// B6
	String get_record_path() const;
	void load_record();
	void save_record();
	void begin_recording(const String &p_title);
	void note_before(const sc::CellKey &p_key, const Variant &p_before, int p_existing_count);
	void end_recording(const String &p_suffix);
	void end_run_cleanup(const String &p_suffix);
	void trim_undo_store();
	void scatter_all_impl(bool p_confirmed);
	void remove_scattered(Object *p_terrain); // B5a
	void count_foreign(const std::set<std::pair<int, int>> &p_cells, const Snapshot &p_snap, int64_t &r_cells, int64_t &r_instances);

protected:
	static void _bind_methods();
	void _notification(int p_what);

public:
	void _ready() override;
	void _check_removed(); // B5a internal: deferred from EXIT_TREE
	void _restore_after_removal(); // B5a internal: deferred from ENTER_TREE after a delete cleanup
	void _process(double p_delta) override;
	void refresh_warnings();
	void refresh_all_warnings();
	PackedStringArray _get_configuration_warnings() const override;

	void set_terrain_path(const NodePath &p) { terrain_path = p; record_loaded = false; forget_data_paths(); connect_terrain(); refresh_warnings(); }
	NodePath get_terrain_path() const { return terrain_path; }
	// P2: the folder of this node's own files (scatter record, terrain changes, ground paint and colour, the paint
	// areas' strokes). Empty = the Terrain3D data directory, where they always were. Changing it moves the files.
	String data_directory;
	void set_data_directory(const String &p);
	String get_data_directory() const { return data_directory; }
	String get_data_dir() const; // the folder in use ("" = nowhere yet: terrain data not saved, no data_directory)
	String get_strokes_path(const String &p_area_uid) const;
	String get_path_mesh_path(const String &p_area_uid) const; // 0.9.0: a TerrainPath's surface mesh
	// 0.9.0: subfolders of the data folder, one per kind of file
	static const char *const SUB_RECORDS;
	static const char *const SUB_TERRAIN;
	static const char *const SUB_STROKES;
	static const char *const SUB_MESHES;
	String data_file(const char *p_sub, const String &p_name) const; // in its subfolder, or where an older one still is
	String terrain_file_name(const char *p_kind) const; // scatter_terrain_<kind>_<id>.dat
	void move_legacy_files();
	// The per-cell code asks for the stored changes tens of thousands of times a run, and each file's place takes a look
	// at the disk: it is looked up once per frame. forget_data_paths: the files moved or the node has a new id.
	enum { FILE_RECORD, FILE_DELTA, FILE_PAINT, FILE_COLOR, FILE_KINDS };
	uint64_t file_checked[FILE_KINDS] = {}; // process frame + 1
	bool file_checked_now(int p_kind);
	void forget_data_paths() { for (uint64_t &f : file_checked) f = 0; }
	bool strokes_missing_warned = false;
	// Phase 4 A1: legacy. Profiles live on the TerrainAreas; a profile set here (old scene, script) is moved onto the
	// Scatter areas without one as soon as the node is in the tree, then this is empty again.
	void set_profile(const Ref<ScatterProfile> &p);
	Ref<ScatterProfile> get_profile() const { return profile; }
	void migrate_legacy_profile();
	// Phase 4 F7: versions (plugin_version.h). data_version is saved with the scene; a higher one than this plugin's, or a
	// sidecar file of a newer format, makes the node read only (refuse_writes) so newer data is never damaged.
	int data_version = 0;
	void set_data_version(int v) { data_version = v; }
	int get_data_version() const { return data_version; }
	bool newer_files = false;
	bool read_only_warned = false;
	bool is_read_only() const;
	bool refuse_writes();
	bool note_newer_file(const std::string &p_raw, const char *p_magic, const String &p_path);
	static String get_plugin_version();
	// A new Starter profile (Starter layers with meshes guessed from the Terrain3D assets), for a new Scatter area.
	Ref<ScatterProfile> make_starter_profile(Object *p_terrain) const;
	Ref<ScatterProfile> make_starter_profile_bound() const;
	static void warn_starter_meshes(const Ref<ScatterProfile> &p_profile);
	void set_texture_overrides(const Array &p_rules);
	Array get_texture_overrides() const { return texture_overrides; }
	void set_baked_texture_overrides(const Array &p_rules);
	Array get_baked_texture_overrides() const { return baked_texture_overrides; }
	void set_baked_autoshade(const PackedFloat32Array &p_v) { baked_autoshade = p_v; }
	PackedFloat32Array get_baked_autoshade() const { return baked_autoshade; }
	// Bake: writes the texture overrides as they are now into the terrain (the editor's Bake button does this as an undo step).
	void bake_texture_overrides();
	bool is_texture_overrides_baked();
	bool is_texture_overrides_baking() const { return live.bake_running; }
	// The names layers' texture override masks can use (ScatterTextureOverride::mask_name of every enabled rule with a texture).
	PackedStringArray get_texture_override_names() const;
	void set_auto_update(bool v) { auto_update = v; }
	bool get_auto_update() const { return auto_update; }
	void set_scatter_on_ready(bool v) { scatter_on_ready = v; }
	bool get_scatter_on_ready() const { return scatter_on_ready; }
	void set_whole_terrain_without_volumes(bool v); // Phase 4 A1: legacy, becomes a Scatter area over the terrain
	bool get_whole_terrain_without_volumes() const { return whole_terrain_without_volumes; }
	void set_debounce_seconds(float v) { debounce_seconds = v; }
	float get_debounce_seconds() const { return debounce_seconds; }
	void set_apply_budget_ms(float v) { apply_budget_ms = v; }
	float get_apply_budget_ms() const { return apply_budget_ms; }
	void set_batch_cells(int v) { batch_cells = v < 1 ? 1 : v; }
	int get_batch_cells() const { return batch_cells; }

	void set_debug_log(bool v) { debug_log = v; }
	bool get_debug_log() const { return debug_log; }
	void set_pause_updates(bool v);
	bool get_pause_updates() const { return paused; }
	void set_preview_while_dragging(bool v) { preview_while_dragging = v; if (!v && !preview_cells.empty() && !paused) leave_preview(); }
	bool get_preview_while_dragging() const { return preview_while_dragging; }
	void set_area_preview_while_dragging(bool v) { area_preview_while_dragging = v; }
	bool get_area_preview_while_dragging() const { return area_preview_while_dragging; }
	void set_path_preview_while_dragging(bool v) { path_preview_while_dragging = v; }
	bool get_path_preview_while_dragging() const { return path_preview_while_dragging; }
	bool paths_update_live() const { return path_preview_while_dragging && auto_update && !paused; }
	void set_preview_density(float v) { preview_density = v < 0.02f ? 0.02f : (v > 1.f ? 1.f : v); }
	float get_preview_density() const { return preview_density; }
	void set_preview_settle_seconds(float v) { preview_settle_seconds = v < 0.1f ? 0.1f : v; }
	float get_preview_settle_seconds() const { return preview_settle_seconds; }
	// true while the shown result is a low-density preview that still waits for its full-density pass
	bool is_preview_active() const { return use_preview || !preview_cells.empty(); }
	void set_undo_memory_mb(int v) { undo_memory_mb = v < 0 ? 0 : v; if (undo_memory_mb == 0) { undo_store.clear(); undo_store_instances = 0; } }
	int get_undo_memory_mb() const { return undo_memory_mb; }
	void set_stream_cleared(bool v) { stream_cleared = v; stream_dirty = true; }
	bool get_stream_cleared() const { return stream_cleared; }
	void set_clear_on_delete(bool v) { clear_on_delete = v; }
	bool get_clear_on_delete() const { return clear_on_delete; }
	void set_redraw_after_scatter(bool v) { redraw_after_scatter = v; }
	bool get_redraw_after_scatter() const { return redraw_after_scatter; }

	// Inspector buttons: tool-button properties (a Callable the inspector calls), see TerrainArea for why not bools
	Callable get_btn_scatter_all() const { return Callable(const_cast<TerrainScatter *>(this), "scatter_all"); }
	Callable get_btn_clear_all() const { return Callable(const_cast<TerrainScatter *>(this), "clear_all"); }

	// B1: fills in whatever a new node is missing (Terrain3D link, starter profile, a 10 m volume on the terrain) as ONE undoable
	// editor action. With p_force it also overwrites terrain_path and profile and resets this node's settings to their defaults.
	// Editor only; does nothing in a running game.
	void apply_setup(bool p_force);
	void reset_to_defaults() { apply_setup(true); }
	Callable get_btn_reset_defaults() const { return Callable(const_cast<TerrainScatter *>(this), "reset_to_defaults"); }

	void scatter_all();
	// B6: like scatter_all(), but also overwrites cells that hold instances the scatter did not write (hand-painted). The editor
	// dialog calls this after you confirm; scripts can call it to skip the question.
	void scatter_all_overwriting();
	// B6: cells the last finished run left alone because they hold hand-painted instances (0 when none).
	int64_t get_last_skipped_foreign_cells() const { return last_skipped_foreign_cells; }
	// B6 internal: undo/redo target. Writes the stored before- (or after-) image of snapshot p_id back into the terrain.
	void _apply_undo_snapshot(int64_t p_id, bool p_use_after);
	void scatter_area(const AABB &p_area);
	void clear_all();
	void clear_area(const AABB &p_area);
	// D7: the TerrainScatter nodes on this node's terrain, in stack order (scene-tree order, top first).
	std::vector<TerrainScatter *> get_stack() const;
	// Editor: the ground at the centre of the 3D view, or below the camera when it looks past the terrain.
	bool get_camera_ground(Vector3 &r_pos) const;
	// Whether one of this node's paths paints its flat part at p_pos.
	bool is_on_path(const Vector3 &p_pos) const;
	// Whether an area or this node uses the profile.
	bool uses_profile(const ScatterProfile *p_profile) const;
	// Layers an area can be limited to, in placement order: this node's by name, and with p_other_nodes those of the
	// other nodes on this terrain as "<node>/<layer>".
	PackedStringArray get_layer_choices(bool p_other_nodes) const;
	int get_stack_index() const; // 0-based, -1 if not in a stack (no terrain)
	// Mesh ids this node writes: every id its layers use. D7: ids may be shared with other nodes (merged on write).
	std::set<int> owned_mesh_ids() const;
	// D7: the other nodes on this terrain whose layers use p_mesh_id (empty = not shared).
	std::vector<TerrainScatter *> partners_using(int p_mesh_id) const;
	// D7: names "<node>/<layer>" of the enabled layers of all earlier nodes (for the avoid dropdown).
	PackedStringArray get_upstream_layer_names() const;
	// D7: true when one of this node's avoid rules points at a layer of p_node.
	bool references_node(const TerrainScatter *p_node) const;
	// D7: queue cells for a re-scatter (used by an earlier node whose output changed). Cells outside the volumes are cheap.
	void mark_cells_dirty(const std::set<std::pair<int, int>> &p_cells, const char *p_reason);
	String get_scatter_uid() const { return scatter_uid; }
	void set_saved_scene(const String &v) { saved_scene = v; }
	String get_saved_scene() const { return saved_scene; }
	void set_scatter_uid(const String &v) { scatter_uid = v; }
	// B5b: names of the isolated layers in this node's profile and its volumes' profiles (empty = none isolated).
	PackedStringArray get_isolated_layer_names() const;
	// A volume or path leaves the tree (deleted, cut, moved): everything it covered is redone at once, so its terrain
	// changes, paint and instances go with it. Called by TerrainArea.
	void on_shape_exit(TerrainArea *p_shape);
	// F1: terrain changes (mounds and dips of layers with a terrain_influence; later: paths, flatten). Editor only.
	void set_terrain_changes(bool v);
	bool get_terrain_changes() const { return terrain_changes; }
	// F1: keeps the terrain as it is now and forgets this node's delta, then turns terrain_changes off: the changes
	// become part of your terrain. One undo step.
	void bake_terrain_changes();
	Callable get_btn_bake_terrain() const { return Callable(const_cast<TerrainScatter *>(this), "bake_terrain_changes"); }
	int64_t get_terrain_delta_cell_count() const { return (int64_t)delta.cells.size(); }
	// F1: this node's delta (loaded on first use). Later nodes read it to rebuild their starting terrain.
	const sc::DeltaStore &terrain_delta();
	const sc::PaintStore &terrain_paint(); // D2
	const sc::PaintStore &terrain_color(); // E1
	void _set_color_data(const PackedByteArray &p_data);
	PackedByteArray _get_color_data() const;
	// E1: painting a stroke into a sculpt area, live. begin: true when the area can be painted. stamps: applies the new ones
	// of the stroke and shows them at once. end: the stroke was committed (p_keep, with its bytes' hash) or dropped.
	bool sculpt_live_begin(TerrainArea *p_area, int p_tool);
	void sculpt_live_stamps(TerrainArea *p_area, const sc::SculptStroke &p_stroke, bool p_wait = false);
	bool sculpt_live_layer_stamps(TerrainArea *p_area, const sc::SculptStroke &p_stroke, size_t p_from, bool p_busy); // p_stroke as its layer applies it
	void sculpt_live_end(TerrainArea *p_area, bool p_keep, uint64_t p_hash, const sc::SculptStroke *p_stroke = nullptr);
	bool is_sculpting() const { return sculpt_live_id != 0; }
	// The strokes (and fill) of an area as one stored height stroke, for Collapse strokes. Empty when there is nothing.
	PackedByteArray sculpt_collapse(TerrainArea *p_area);
	// Adds the regions missing under p_area (world X/Z). Returns how many.
	int sculpt_add_regions(const AABB &p_area, const PackedVector2Array &p_outline = PackedVector2Array());
	int sculpt_add_regions_for(const TerrainArea *p_area);
	// Adds the regions every paint area with add_regions needs, then updates the terrain's maps once. Not while an area
	// is being dragged (regions_after_drag remembers it): _process adds them when the drag ends. Returns how many.
	int add_needed_regions();
	bool regions_after_drag = false;
	void set_added_regions(const Array &v) { added_regions = v; }
	Array get_added_regions() const { return added_regions; }
	// Removes the regions sculpt areas added that hold nothing (flat, unpainted, no instances). Returns how many.
	int remove_empty_added_regions();
	void _remove_added_regions_pressed() { remove_empty_added_regions(); }
	Callable get_btn_remove_regions() const { return Callable(const_cast<TerrainScatter *>(this), "_remove_added_regions_pressed"); }
	void _set_paint_data(const PackedByteArray &p_data);
	PackedByteArray _get_paint_data() const;
	// F1 internal (undo of Bake): replaces the stored delta without touching the terrain.
	void _set_delta_data(const PackedByteArray &p_data);
	PackedByteArray _get_delta_data() const;
	// B2: the Terrain3D node this scatter writes to (null if none). Used by the outline editor for ray casts.
	void update_lake_level(TerrainArea *p_lake); // without a snapshot
	Object *get_terrain_object() const { return get_terrain(); }
	void queue_crossed_meshes(TerrainPath *p_path, const AABB &p_area, bool p_all);
	// World-space terrain height at p_global's X/Z, or NAN when unknown (no terrain, no region, hole).
	float get_terrain_height(const Vector3 &p_global) const;
	// P7: the terrain height without this node's own changes (its carves, mounds), bilinear like Terrain3D's. NaN off it.
	float get_base_height(const Vector3 &p_global);
	bool is_busy() const { return batch != nullptr || !pending.empty(); }
	// A1.5: cells of the last run that were dropped mid-run and regenerated with newer settings (0 when none).
	int64_t get_last_restarted_cells() const { return last_restarted_cells; }
	double get_last_duration_ms() const { return last_duration_ms; }
	int64_t get_last_instance_count() const { return last_instance_count; }
	// A2: progress of the running scatter in cells (both 0 when idle), and a way to stop it.
	int64_t get_progress_total_cells() const { return run_total_cells; }
	int64_t get_progress_done_cells() const { return run_done_cells; }
	// Stops queued and running work and drops anything not yet written. Cells already written stay as they are.
	void cancel_run();
	// S1: what the stream_near_camera layers draw right now: cells (with instances), instances, radius (m).
	Dictionary get_stream_stats() const;

	TerrainScatter() {}
	~TerrainScatter();
};
