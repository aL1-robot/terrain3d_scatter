shader_type spatial;
// Waterfalls at a river's Waterfall points (TerrainPath; the mesh from core/river_curtain.h). Each fall is a few sheets
// following the path the water takes from the lip (free fall, x = v0 t, y = -g t^2 / 2): its underside, its core, a
// shell just outside it and loose strands further out (COLOR.r: the layer / 8, COLOR.g: which copy / 8). Per vertex:
// UV (m across the sheet where it is, m along it from the lip), UV2 (speed and depth over the lip), CUSTOM0 (t: s since
// this water left the lip, d: m fallen, D: m down to where this sheet ends, L_b: its break-up length, Horeni 1956, over
// the point's Break-up), COLOR.a (0 at the ragged ends). The foam where it lands: river_fall_foam.gdshader.
// What a falling sheet looks like (photographs; Chanson's self-aeration review: the water is glassy until air is drawn
// in at its surface, white after, https://staff.civil.uq.edu.au/h.chanson/self_aer.html):
//   - at the brink: clear, glassy water, bending what is behind it (as the river's water does: Snell, Beer-Lambert, the
//     river's colour and index of refraction, set by TerrainPath), unevenly across: rough patches of the lip go white
//     at once, smooth ones stay glassy longer;
//   - lower: white, aerated water in streaks along the fall, a solid body tearing into strands and clumps after L_b,
//     with a thin veil of loose strands and spray around it;
//   - motion: the patterns ride with the water: sampled at the time it left the lip (TIME - t), so they speed up and
//     draw out into long streaks as it falls (a streak 0.1 s behind another is g t 0.1 m behind it), and the time per
//     texture tile is short (under a second) so even a tall fall keeps streaks metres long, not tens of metres;
//   - lit as white water: bright, a little translucent against the light (backlight), and with some light of its own
//     (multiple scattering keeps aerated water white in shade where a lit-only surface goes grey).
// The texture (textures/waterfall.png, tileable; tools/gen_waterfall_texture.py): r fine streaks drawn out along the
// fall, g clumps and drops, b wide strands, a bubbly foam.
// Cost: one transparent mesh per river with waterfalls; about seven texture reads per pixel, plus the screen and depth
// textures for the clear water.
// depth_test_disabled, tested here instead with some room: water running down a face lies just off the rock, and the
// terrain is drawn coarser further from the camera (its LOD rings: 2 m, 4 m triangles), a metre or more off the rock's
// true height on a steep or stepped face; a plain depth test hid the sheet inside it there. A sheet is hidden only where
// what is in front of it is clearly in front (in the air: more than about half a metre, more far off; on the rock:
// more, growing with the distance).
render_mode blend_mix, depth_draw_never, depth_test_disabled, cull_disabled, diffuse_burley, specular_schlick_ggx;

uniform sampler2D screen_tex : hint_screen_texture, filter_linear_mipmap, repeat_disable;
uniform sampler2D depth_tex : hint_depth_texture, filter_nearest, repeat_disable;
// the river's water (TerrainPath sets them to its colour preset or its material's, and its index of refraction)
instance uniform vec3 fall_absorption = vec3(0.42, 0.11, 0.075); // per metre (r, g, b)
instance uniform vec3 fall_scatter = vec3(0.0024, 0.0116, 0.0091); // linear
instance uniform float fall_ior = 1.333;

uniform sampler2D waterfall_tex : filter_linear_mipmap_anisotropic, repeat_enable;
/** Aerated (white) water. */
uniform vec3 foam_color : source_color = vec3(0.92, 0.94, 0.95);
/** How strongly the clear water at the brink bends what is behind it (0: not at all). */
uniform float refraction_strength : hint_range(0.0, 3.0) = 1.0;
/** How much thicker the clear water looks to the light than the water over the lip. */
uniform float thickness : hint_range(0.1, 5.0) = 1.5;
/** Metres fallen before the sheet is mostly white. */
uniform float aeration_length : hint_range(0.05, 5.0) = 1.0;
/** Metres across per tile of the fine streaks. */
uniform float streak_scale : hint_range(0.2, 10.0) = 3.5;
/** Metres across per tile of the wide strands. */
uniform float strand_scale : hint_range(0.5, 20.0) = 7.0;
/** How long the streaks are drawn out along the fall (larger: longer). */
uniform float streak_length : hint_range(0.2, 4.0) = 1.0;
/** How fast the patterns move (1 = with the water). */
uniform float speed : hint_range(0.0, 3.0) = 1.0;
/** Metres above where a sheet ends over which it fades out (at least 4 % of its height), into the foam where it lands. */
uniform float foot_fade : hint_range(0.0, 3.0) = 0.6;
/** How opaque the white body of the fall is (1: you see little through it). */
uniform float opacity : hint_range(0.0, 1.0) = 0.9;
/** Light scattered inside the white water: it stays bright in shade. */
uniform float glow : hint_range(0.0, 1.0) = 0.25;
/** Bumpiness of the sheet (its streaks as ridges). */
uniform float normal_strength : hint_range(0.0, 2.0) = 0.8;

varying vec4 fall; // t, d, D, L_b
varying vec2 at; // m across, m along from the lip
varying vec4 info; // layer, copy, 0 .. 1 across, 0 at the ragged ends .. 1
varying vec2 lip; // speed m/s and depth m over the lip
varying float rock; // 1 where it lies on the rock (running down a face) .. 0 in the air
varying vec3 back_col; // light through the sheet from behind (light())

void vertex() {
	fall = CUSTOM0;
	at = UV;
	info = vec4(floor(COLOR.r * 8.0 + 0.5), floor(COLOR.g * 8.0 + 0.5), COLOR.b, COLOR.a);
	lip = UV2;
	rock = CUSTOM1.x;
}

vec3 scene_view(vec2 p_uv, mat4 p_inv_proj) {
	float d = texture(depth_tex, p_uv).r;
	vec4 v = p_inv_proj * vec4(p_uv * 2.0 - 1.0, d, 1.0); // Forward+ / Mobile NDC
	return v.xyz / v.w;
}

vec4 tex(vec2 p) {
	return texture(waterfall_tex, p);
}
// the streaks without their finest detail (a coarser mip): bands a hand to a forearm wide, not hair
float streaks(vec2 p) {
	return texture(waterfall_tex, p, 1.6).r;
}

void fragment() {
	float layer = info.x, copy = info.y;
	float d = fall.y, D = fall.z, lb = max(fall.w, 0.3);
	float h0 = lip.y;
	float s = at.y; // m along from the lip (negative on the brink)
	bool under = layer > 3.5; // the underside: torn and aerated like the core
	float kind = under ? 0.0 : layer; // 0 core, 1 shell, 2 strands
	float seed = layer * 0.37 + copy * 0.613;
	// when the water here left the lip: the patterns ride with it. From the distance along the sheet (the same for
	// every column, s = v0 t + g t^2 / 2), not each column's own time: where the water meets the face and slides, the
	// columns slow down at different heights and their own times warped the patterns into swirls with a hard line
	float v0c = max(lip.x, 0.3);
	float ts = s <= 0.0 ? s / v0c : (sqrt(v0c * v0c + 2.0 * 9.81 * s) - v0c) / 9.81;
	float tau = TIME * speed - ts + seed * 1.7;
	float len = max(0.2, streak_length);
	float u = at.x + seed * 3.1;
	float streak = streaks(vec2(u / streak_scale, tau / (0.9 * len)));
	float strand = tex(vec2(u / strand_scale + 0.5, tau / (2.4 * len))).b;
	float clump = tex(vec2(u / (streak_scale * 0.5) + 0.21, tau / 0.35)).g;
	// the body's broad bands (wide strands) with the fine streaks on them: denser and brighter water a metre or two
	// across, not an even comb of fine lines. Only its shade: the bands change slowly (seconds), so where they decided
	// what is torn open the whole fall thinned out for seconds at a time
	float body = streak * 0.5 + strand * 0.5;
	// across the lip, slowly drifting: rough patches (white at once) and smooth ones (glassy longer); never even across
	float lip_a = tex(vec2(at.x / 1.7 + 0.13, 0.37 + TIME * 0.015)).b;
	float lip_b = tex(vec2(at.x / 0.75 + 0.61, 0.71 - TIME * 0.02)).g;
	float rough = smoothstep(0.5, 0.8, lip_a * 0.7 + lip_b * 0.3);
	// how torn: whole at the lip, strands with gaps after L_b; the outer layers sooner
	float br = clamp(d / lb * (1.0 + 0.6 * kind), 0.0, 2.0);
	// glassy at the brink, white once it has fallen a little (the streaks only change how soon)
	float aer = 1.0 - exp(-max(d, 0.0) / (aeration_length * mix(1.6, 0.6, streak)));
	aer = clamp(aer * 1.1 + 0.25 * kind, 0.0, 1.0);
	aer = max(aer, rough * smoothstep(-0.2, 0.4, s) * mix(0.55, 1.0, streak));
	if (under) aer = clamp(aer * 1.15, 0.0, 1.0);
	float cover, dens;
	// near its ends it tears sooner (the jet frays from its sides)
	float side = 1.0 - smoothstep(0.0, 0.25, min(info.z, 1.0 - info.z));
	if (kind < 0.5) { // the core: a white body that holds together, tearing into fingers (fine streaks, clumps) lower down
		float n = streak * 0.6 + clump * 0.3 + strand * 0.1;
		float thr = mix(-0.4, 0.3, smoothstep(0.5, 2.0, br)) + 0.25 * side * smoothstep(0.2, 1.2, br);
		cover = smoothstep(thr - 0.08, thr + 0.25, n);
		dens = mix(0.7, 1.0, body);
	} else if (kind < 1.5) { // the shell: thinner, streaky
		float n = streak * 0.65 + clump * 0.3 + strand * 0.05;
		float thr = mix(0.2, 0.45, smoothstep(0.0, 1.5, br)) + 0.15 * side;
		cover = smoothstep(thr - 0.12, thr + 0.2, n);
		dens = 0.6 * mix(0.5, 1.0, body);
	} else { // loose strands, turning to a soft veil of spray lower down
		float k = smoothstep(0.3, 1.2, br);
		float n = streak * mix(1.0, 0.5, k) + clump * mix(0.0, 0.5, k);
		float hard = smoothstep(0.6, 0.8, n);
		float veil = smoothstep(0.2, 0.8, streak * 0.5 + clump * 0.5) * 0.45;
		cover = mix(hard, veil, smoothstep(0.8, 2.0, br)) * smoothstep(0.1, 0.8, d);
		dens = 0.6;
	}
	// the sheets further out (more shells, the strands) only show once they have parted from the jet
	if (kind > 1.5 || copy > 0.5) cover *= smoothstep(0.1, 0.7, d);
	cover *= smoothstep(0.0, 0.9, info.w * (0.6 + streak)); // ragged ends
	cover *= smoothstep(0.0, max(foot_fade, 0.04 * D) + 1e-3, D - d + 0.1 + (clump - 0.5) * 0.3); // into the water where it ends
	// out of the river's surface on the brink, ragged across it
	float start = -0.35 + (lip_a - 0.5) * 0.3;
	cover *= smoothstep(start, start + 0.2, s);
	// the clear water is drawn by the innermost shell only: the screen texture holds only what is opaque, so other clear
	// sheets painting it in would cut holes in the white ones in front of them
	float glass = abs(layer - 1.0) < 0.5 && copy < 0.5 ? 1.0 : 0.15;
	glass *= mix(0.45, 1.0, smoothstep(start, start + 0.5, s));
	// ridges along the fall from the streaks: the shading normal
	float e = 1.0 / 512.0;
	float gx = (streaks(vec2(u / streak_scale + e * 3.0, tau / (0.9 * len))) - streak) / 3.0;
	vec3 nv = normalize(NORMAL + TANGENT * gx * normal_strength * 8.0);
	if (dot(nv, VIEW) < 0.0) nv = -nv; // the side we see (both are drawn)
	// --- the clear water: what is behind, refracted and absorbed, as in the river
	float ndv = clamp(dot(nv, VIEW), 0.0, 1.0);
	float ior = max(1.0, fall_ior);
	vec2 ruv = SCREEN_UV;
	vec3 view_dir = normalize(VERTEX);
	vec3 bent = refract(view_dir, nv, 1.0 / ior);
	float gap = max(0.0, length(scene_view(SCREEN_UV, INV_PROJECTION_MATRIX)) - length(VERTEX));
	if (ior > 1.0 && dot(bent, bent) > 0.0 && gap > 0.0) {
		float reach = min(gap, max(0.05, h0) * thickness + 0.05) * refraction_strength;
		vec4 c1 = PROJECTION_MATRIX * vec4(VERTEX + bent * reach, 1.0);
		vec4 c0 = PROJECTION_MATRIX * vec4(VERTEX + view_dir * reach, 1.0);
		if (c1.w > 0.0 && c0.w > 0.0) {
			vec2 off = (c1.xy / c1.w - c0.xy / c0.w) * 0.5;
			vec2 room = mix(SCREEN_UV, 1.0 - SCREEN_UV, step(0.0, off)) - 0.002;
			vec2 need = max(abs(off), vec2(1e-6));
			ruv = SCREEN_UV + off * clamp(min(room.x / need.x, room.y / need.y), 0.0, 1.0);
		}
	}
	if (scene_view(ruv, INV_PROJECTION_MATRIX).z > VERTEX.z - 0.01) ruv = SCREEN_UV; // that pixel is in front of the sheet
	vec3 bg = textureLod(screen_tex, ruv, 1.5).rgb;
	// the depth test, with room (see render_mode)
	float behind = length(VERTEX) - length(scene_view(SCREEN_UV, INV_PROJECTION_MATRIX));
	// (more where it lies on the rock, the further off: the terrain's coarser triangles there cut across the bumps and
	// steps of the face by up to a few metres; in the air the usual room, so a ridge in front still hides the fall)
	float room = mix(0.5 + 0.02 * length(VERTEX), 0.8 + 0.07 * length(VERTEX), rock);
	float shown = 1.0 - smoothstep(room * 0.6, room, behind);
	float path = max(0.02, h0) * thickness / max(0.25, ndv);
	vec3 trans = exp(-fall_absorption * path);
	float f0 = pow((ior - 1.0) / (ior + 1.0), 2.0);
	float fres = f0 + (1.0 - f0) * pow(1.0 - ndv, 5.0);
	// white water: brightest on the streaks' crests, a little darker between them
	vec3 white = foam_color * mix(0.74, 1.05, body) * mix(0.94, 1.0, streak);
	ALBEDO = mix(fall_scatter * (1.0 - trans) * 4.0, white, aer);
	ALPHA = clamp(cover * mix(glass, dens * opacity, aer), 0.0, 1.0) * shown;
	EMISSION = (bg * trans * (1.0 - fres) * (1.0 - aer) + foam_color * aer * dens * cover * glow) * shown;
	ROUGHNESS = mix(0.03, 0.5, aer);
	SPECULAR = mix(clamp(sqrt(f0 / 0.16), 0.0, 1.0), 0.4, aer); // Godot: F0 = 0.16 SPECULAR^2
	back_col = mix(fall_scatter * 2.0, foam_color * 0.6, aer); // light through the thin sheet from behind
	NORMAL_MAP = normalize(vec3(gx * normal_strength * 12.0, 0.0, 1.0)) * 0.5 + 0.5;
}

// Lit as white water: light wraps round it (it scatters inside; Burley's falloff on a lit-only surface left its sides
// grey), light from behind comes through, and a glint off the clear water. Where it lies on the rock its shadow is
// ignored: the terrain casts its shadow from coarser triangles further off (its LOD rings), which lie over the water
// running down a face and darkened it in a band starting where it met the rock; in the air it takes shadows as usual.
void light() {
	float att = mix(ATTENUATION, 1.0, rock);
	float ndl = dot(NORMAL, LIGHT);
	float wrap = clamp((ndl + 0.5) / 1.5, 0.0, 1.0);
	DIFFUSE_LIGHT += LIGHT_COLOR * att * (wrap + back_col * clamp(-ndl, 0.0, 1.0)) / PI;
	vec3 h = normalize(VIEW + LIGHT);
	float a2 = max(ROUGHNESS * ROUGHNESS, 0.002);
	a2 *= a2;
	float nh = max(dot(NORMAL, h), 0.0);
	float dd = nh * nh * (a2 - 1.0) + 1.0;
	float ggx = a2 / (PI * dd * dd);
	float f = 0.02 + 0.98 * pow(1.0 - max(dot(VIEW, h), 0.0), 5.0); // water's F0
	SPECULAR_LIGHT += LIGHT_COLOR * SPECULAR_AMOUNT * att * ggx * f * max(ndl, 0.0) * 0.25;
}
