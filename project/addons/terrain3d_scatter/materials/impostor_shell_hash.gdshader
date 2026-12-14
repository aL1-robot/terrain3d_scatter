// Voxel shell of leaves with alpha hash (see impostor_shell.gdshaderinc).
shader_type spatial;
render_mode cull_back, depth_draw_opaque;

#define IMPOSTOR_ALPHA_HASH
#include "res://addons/terrain3d_scatter/materials/impostor_shell.gdshaderinc"
