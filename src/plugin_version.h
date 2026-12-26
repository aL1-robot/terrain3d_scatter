// The plugin's version, and the versions of the data it saves.
#pragma once

#include <cstdint>

// Release version, from project/addons/terrain3d_scatter/VERSION (compiled in by SConstruct). The same file ships with
// the addon, so the editor can tell when the files and the library come from different releases (an update copied
// while Godot was open: on Windows the library stays locked and isn't replaced).
const char *t3ds_version();
const char *t3ds_build_stamp(); // "built <date time>, commit <hash>[ + uncommitted changes]"

// Version of what a TerrainScatter saves with the scene (TerrainScatter.data_version) and how its sidecar files are
// read. Raise it when a release changes saved data so that an older plugin would misread it: an older plugin that finds
// a higher number then refuses to change anything (it can't damage data it doesn't understand). Loading older data in a
// newer plugin must keep working (migrate it on load).
// 2 (P2): a paint area's strokes may be kept in a file (scatter_strokes_<id>.dat) instead of in the scene.
// 3 (0.9.0): the data files are in subfolders of the data folder (scatter_records, scatter_terrain_changes,
//   scatter_paint_strokes, scatter_path_meshes), and path meshes are files the scene refers to.
// 4 (0.10.0): texture overrides (TerrainScatter.texture_overrides, their record scatter_terrain_rules_<id>.dat). Only a scene that
//   uses them (or layers' texture override masks, ScatterLayer.texture_override_masks) is marked 4; one without stays 3, so the plugin versions before it can still open and edit it.
// 5 (0.10.0): lakes (TerrainArea mode 5): an older plugin would take one for a patch and fill in its basin. Only a scene
//   with a lake is marked 5.
// 6: a path's zones (TerrainPath.zones), and filters of its meshes and their modules that only came with them. An older
//   plugin would place what they limit all along the path, and drop them on saving. Also layers that fill a path's area
//   (ScatterLayer.path_distribution): it would place them in rows; and points with a bank angle or
//   shoulder width of their own (TerrainPath.point_bank_angles_left ...): it would carve them away. Only a scene that uses one of these is marked 6.
constexpr int T3DS_DATA_VERSION = 6;
constexpr int T3DS_DATA_VERSION_NO_ZONES = 5;
constexpr int T3DS_DATA_VERSION_NO_LAKES = 4;
constexpr int T3DS_DATA_VERSION_NO_RULES = 3;
// Highest version of the binary sidecar files ("SCTD" terrain delta, "SCTP" paint and colour, "SCSK" strokes, "SCTR"
// texture overrides) this plugin reads.
constexpr uint32_t T3DS_SIDECAR_VERSION = 1;
