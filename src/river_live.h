#pragma once

#include <cstdint>

namespace godot {
class Node;
class Node3D;
}
class TerrainPath;

// Live interaction, in a running game and in the editor's 3D view: the water meshes of all rivers in the tree react to the nodes in their live_group
// and to the rocks in their sim_obstacle_group.
// One small wave grid near the player (core/river_live.h), stepped on a worker thread; the water shader reads it.
namespace river_live {
void add(TerrainPath *p_path); // entered the tree
void remove(TerrainPath *p_path); // leaves it
void changed(TerrainPath *p_path); // its water mesh or settings changed
void lakes_changed(); // a lake's surface changed (lakes react where a river does too)
void tick(TerrainPath *p_path, double p_delta); // every frame, from every river; only the first one in a frame does something
godot::Node3D *listener(godot::Node *p_node); // where the player hears from: the current AudioListener3D, else the camera (the editor: its 3D view)
} // namespace river_live
