#include "register_types.h"

#include <gdextension_interface.h>
#include <godot_cpp/core/defs.hpp>
#include <godot_cpp/godot.hpp>

#include <godot_cpp/classes/editor_plugin_registration.hpp>

#include "terrain_collider.h"
#include "scatter_editor_plugin.h"
#include "scatter_inspector.h"
#include "sculpt_editor.h"
#include "scatter_lod.h"
#include "scatter_wind.h"
#include "scatter_variants.h"
#include "scatter_status.h"
#include "scatter_resources.h"
#include "terrain_path.h"
#include "river_sound_marker.h"
#include "legacy_nodes.h"
#include "terrain_area.h"
#include "terrain_scatter.h"

using namespace godot;

void initialize_terrain3d_scatter_module(ModuleInitializationLevel p_level) {
	if (p_level == MODULE_INITIALIZATION_LEVEL_EDITOR) {
		// Phase 0: editor-only classes. This level is only reached inside the editor, never in a game or export.
		GDREGISTER_INTERNAL_CLASS(ScatterInlineWarning); // B5b inspector
		GDREGISTER_INTERNAL_CLASS(ScatterAssetPicker);
		GDREGISTER_INTERNAL_CLASS(ScatterLayerPicker);
		GDREGISTER_INTERNAL_CLASS(ScatterVariantImport);
		GDREGISTER_INTERNAL_CLASS(ScatterLodTools); // L1
		GDREGISTER_INTERNAL_CLASS(ScatterRuleBakeRow); // live texture overrides
		GDREGISTER_INTERNAL_CLASS(ScatterWindTools); // W1
		GDREGISTER_INTERNAL_CLASS(ScatterLayerRow); // B5c layer list
		GDREGISTER_INTERNAL_CLASS(ScatterLayerList);
		GDREGISTER_INTERNAL_CLASS(SculptPanel); // E1
		GDREGISTER_INTERNAL_CLASS(ScatterInspectorPlugin);
		GDREGISTER_INTERNAL_CLASS(ScatterGizmoPlugin); // A2
		GDREGISTER_INTERNAL_CLASS(ScatterStatusPanel);
		GDREGISTER_INTERNAL_CLASS(ScatterEditorPlugin);
		EditorPlugins::add_by_type<ScatterEditorPlugin>();
		return;
	}
	if (p_level != MODULE_INITIALIZATION_LEVEL_SCENE) return;
	GDREGISTER_ABSTRACT_CLASS(ScatterRule);
	GDREGISTER_CLASS(ScatterAvoidRule);
	GDREGISTER_CLASS(ScatterAttractRule);
	GDREGISTER_CLASS(ScatterTerrainInfluence);
	GDREGISTER_CLASS(ScatterGroundPaint);
	GDREGISTER_CLASS(ScatterTextureOverride);
	GDREGISTER_CLASS(ScatterTextureOverrideMask);
	GDREGISTER_CLASS(ScatterTextureRule); // the old names, so scenes saved with them load (exposed: the loader needs that)
	GDREGISTER_CLASS(ScatterTextureRuleMask);
	GDREGISTER_CLASS(ScatterCollisionShape);
	GDREGISTER_CLASS(ScatterCollisionEntry);
	GDREGISTER_INTERNAL_CLASS(ScatterWindCatcher); // W1 (scene level: Make wind materials also runs from scripts)
	GDREGISTER_CLASS(ScatterLayer);
	GDREGISTER_CLASS(ScatterProfile);
	GDREGISTER_CLASS(ScatterPaintLayer);
	GDREGISTER_CLASS(ScatterAreaRule);
	GDREGISTER_CLASS(TerrainArea);
	GDREGISTER_CLASS(ScatterPathRule);
	GDREGISTER_CLASS(ScatterPathStretch); // the old names of the next two, as above
	GDREGISTER_CLASS(ScatterPathPiece);
	GDREGISTER_CLASS(ScatterPathModule);
	GDREGISTER_CLASS(ScatterPathFilter);
	GDREGISTER_CLASS(ScatterPathMesh);
	GDREGISTER_CLASS(ScatterPathZone);
	GDREGISTER_CLASS(ScatterPathMeshData);
	GDREGISTER_CLASS(TerrainPath);
	GDREGISTER_CLASS(RiverSoundMarker);
	GDREGISTER_CLASS(TerrainScatter);
	GDREGISTER_CLASS(TerrainCollider);
	GDREGISTER_CLASS(ScatterVolume); // the old names, so old scenes load
	GDREGISTER_CLASS(ScatterPath);
	GDREGISTER_CLASS(ScatterCollider);
	scatter_wind_table_init(); // W1: the wind table, before any scene (and its wind materials) loads
}

void uninitialize_terrain3d_scatter_module(ModuleInitializationLevel p_level) {
	if (p_level == MODULE_INITIALIZATION_LEVEL_EDITOR) {
		EditorPlugins::remove_by_type<ScatterEditorPlugin>();
		return;
	}
	if (p_level != MODULE_INITIALIZATION_LEVEL_SCENE) return;
	scatter_wind_table_finish();
}

extern "C" {
GDExtensionBool GDE_EXPORT terrain3d_scatter_init(GDExtensionInterfaceGetProcAddress p_get_proc_address, const GDExtensionClassLibraryPtr p_library, GDExtensionInitialization *r_initialization) {
	GDExtensionBinding::InitObject init_obj(p_get_proc_address, p_library, r_initialization);
	init_obj.register_initializer(initialize_terrain3d_scatter_module);
	init_obj.register_terminator(uninitialize_terrain3d_scatter_module);
	init_obj.set_minimum_library_initialization_level(MODULE_INITIALIZATION_LEVEL_SCENE);
	return init_obj.init();
}
}
