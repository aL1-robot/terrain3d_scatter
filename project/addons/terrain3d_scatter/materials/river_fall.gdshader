shader_type spatial;
// Waterfalls at a river's Waterfall points (TerrainPath; the mesh from core/river_curtain.h). The sheets follow the path
// the water takes from the lip (free fall, x = v0 t, y = -g t^2 / 2) and carry, per vertex, t (s since this water left
// the lip; negative on the brink above it), d (m fallen), D (m to where it meets the water below) and L_b (its break-up
// length, Horeni 1956, over the fall's Break-up). Layers (uv.y): 0 the jet's core (half way through it), 1 its shell,
// 2 loose strands, 3 the churned water where it lands, 4 its underside (from the bed at the lip, toward the rock).
//   - clear water (the brink, before it has drawn in air) is shaded like the river's (river_water.gdshader): what is
//     behind it, bent by Snell's law through the sheet's surface and absorbed over the jet's thickness (Beer-Lambert,
//     the river's absorption), its own scattered colour, and Fresnel reflection; the river's colour and index of
//     refraction come from the river (instance uniforms set by TerrainPath), so the two blend at the lip;
//   - motion: the patterns are sampled at the time the water left the lip (TIME - t), so they fall with the water,
//     speeding up and stretching out as it does (a streak released 0.1 s after another is g t 0.1 m behind it);
//   - glassy and dark at the brink, white lower down: falling water draws in air, more the further it falls;
//   - torn into strands with the distance fallen over L_b, the outer layers first;
//   - the texture (textures/waterfall.png, tileable; tools/gen_waterfall_texture.py): r fine streaks drawn out along the
//     fall, g clumps and drops, b wide strands, a bubbly foam.
// Cost: one transparent mesh per river with waterfalls, about five texture reads per pixel.
render_mode blend_mix, depth_draw_never, cull_disabled, diffuse_burley, specular_schlick_ggx;

uniform sampler2D screen_tex : hint_screen_texture, filter_linear_mipmap, repeat_disable;
uniform sampler2D depth_tex : hint_depth_texture, filter_nearest, repeat_disable;
// the river's water (TerrainPath sets them to its colour preset or its material's, and its index of refraction)
instance uniform vec3 fall_absorption = vec3(0.42, 0.11, 0.075); // per metre (r, g, b)
instance uniform vec3 fall_scatter = vec3(0.0024, 0.0116, 0.0091); // linear
instance uniform float fall_ior = 1.333;

uniform sampler2D waterfall_tex : filter_linear_mipmap_anisotropic, repeat_enable;
/** Aerated (white) water. */
uniform vec3 foam_color : source_color = vec3(0.92, 0.94, 0.95);
/** How strongly the clear water bends what is behind it (1 = as a jet as thick as the water over the lip, lensed by its
 * curved surface; 0 = no bending). */
uniform float refraction_strength : hint_range(0.0, 3.0) = 1.0;
/** How much thicker the jet looks to the light than the water over the lip (it bunches up at the brink). */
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
/** Metres above where a sheet ends over which it fades out (at least 3.5 % of its height), running into the foam where it lands. */
uniform float foot_fade : hint_range(0.0, 2.0) = 0.4;
/** Light scattered inside the white water: aerated water stays bright in shade (multiple scattering), where a lit-only
 * white surface turns as grey as the rock behind it. */
uniform float glow : hint_range(0.0, 1.0) = 0.2;
/** Bumpiness of the sheet. */
uniform float normal_strength : hint_range(0.0, 2.0) = 0.8;
/** How strongly the pool churns where the water lands. */
uniform float pool_foam : hint_range(0.0, 2.0) = 1.0;

varying vec4 fall; // sheets: t, d, D, L_b; pool patch: along from where it lands, beyond the ends, the fall's height, radius
varying vec3 lip; // metres across the lip, layer, 0 at the ragged ends .. 1
varying float v0; // m/s over the lip
varying float h0; // m: the water's depth over the lip

void vertex() {
	fall = CUSTOM0;
	lip = vec3(UV.x, UV.y, COLOR.a);
	v0 = UV2.x;
	h0 = UV2.y;
}

vec3 scene_view(vec2 p_uv, mat4 p_inv_proj) {
	float d = texture(depth_tex, p_uv).r;
	vec4 v = p_inv_proj * vec4(p_uv * 2.0 - 1.0, d, 1.0); // Forward+ / Mobile NDC
	return v.xyz / v.w;
}

vec4 tex(vec2 p) {
	return texture(waterfall_tex, p);
}

void fragment() {
	float layer = floor(lip.y + 0.5);
	if (abs(layer - 3.0) < 0.5) {
		// the pool where it lands: foam boiling up and carried away downstream, thinning out to the rim
		float along = fall.x, beyond = fall.y, rad = max(fall.w, 0.3);
		float r = length(vec2(along * (along < 0.0 ? 1.8 : 0.8), beyond * 1.2)) / rad;
		vec2 p = vec2(lip.x, along) / 2.5;
		float f1 = tex(p - vec2(0.0, TIME * 0.18)).a;
		float f2 = tex(p * 1.7 + vec2(0.31, 0.0) - vec2(0.0, TIME * 0.11)).a;
		float boil = tex(p * 0.6 + vec2(sin(TIME * 0.7) * 0.05, -TIME * 0.05)).b;
		// milky churn with brighter patches, not hard-thresholded speckles
		float foam = smoothstep(0.25, 0.8, f1 * 0.6 + f2 * 0.4);
		// dense only right where it lands, thinning out gradually (about Gaussian) into broken foam with water between
		float core = 1.0 - smoothstep(0.0, 1.0, r + (boil - 0.5) * 0.5);
		core *= core;
		float a = clamp(core * mix(0.12, 0.95, foam) * pool_foam, 0.0, 1.0);
		// lip.z: 0 at the patch's rim and where the water drops away; a ragged, soft fade rather than a line
		a *= smoothstep(0.0, 0.8, lip.z + (boil - 0.5) * 0.5) * smoothstep(0.0, 0.25, lip.z);
		// seen edge-on (over the crest of the water heaped up where it lands) the foam would pack into a hard white line:
		// thin it out there, using the surface's real slope (the mesh follows the water; its stored normal is just up)
		vec3 gn = normalize(cross(dFdx(VERTEX), dFdy(VERTEX)));
		a *= smoothstep(0.04, 0.3, abs(dot(gn, VIEW)) + (boil - 0.5) * 0.1);
		ALBEDO = foam_color;
		ALPHA = a;
		EMISSION = foam_color * glow * a;
		ROUGHNESS = 0.6;
		SPECULAR = 0.3;
		BACKLIGHT = vec3(0.0);
		NORMAL_MAP = vec3(0.5, 0.5, 1.0);
	} else {
		float t = fall.x, d = fall.y, D = fall.z, lb = max(fall.w, 0.3);
		// which copy of its kind (Core / Shell / Strands sheets: uv.y = layer + 0.02 x copy): its own patterns
		float copy = floor((lip.y - layer) / 0.02 + 0.5);
		float seed = layer * 0.37 + copy * 0.613;
		bool under = layer > 3.5; // the underside: torn and aerated like the core, from its own seed
		// the clear water: the innermost shell shows what is behind, refracted; the other sheets (inside it drawn before it,
		// further out after it) are mostly see-through there: the screen texture holds only what is opaque, so a clear
		// inner sheet painting it in would cut holes in the white sheets in front of it
		float glass = abs(layer - 1.0) < 0.5 && copy < 0.5 ? 1.0 : 0.2;
		if (under) layer = 0.0;
		float s = t * max(v0, 0.3); // m along the flow from the lip (negative on the brink above it)
		float tau = TIME * speed - t + copy * 0.29; // when this water left the lip
		// what the lip does to the water across it, in patches a metre or two wide, drifting slowly: where it is rough
		// (a stone, a step) the water leaves white straight away, where smooth it stays glassy longer; and it is thicker
		// in some places than others. Real lips are never even across (the reference: glassy tongues between white ones)
		float lip_a = tex(vec2(lip.x / 1.7 + 0.13, 0.37 + TIME * 0.015)).b;
		float lip_b = tex(vec2(lip.x / 0.75 + 0.61, 0.71 - TIME * 0.02)).g;
		float rough = smoothstep(0.5, 0.8, lip_a * 0.7 + lip_b * 0.3);
		float thick_k = mix(0.45, 1.5, lip_b);
		// the streaks meander a little as the water falls instead of running in perfectly parallel lines
		float u = lip.x + seed * 3.1 + (tex(vec2(lip.x / 3.0 + seed, d * 0.035 - TIME * 0.01)).b - 0.5) * 0.6 * min(d, 1.5);
		float rate = 1.0 / max(0.2, streak_length);
		vec4 a = tex(vec2(u / streak_scale, tau * 0.35 * rate));
		vec4 b = tex(vec2(u / strand_scale + 0.5, tau * 0.12 * rate));
		vec4 c = tex(vec2(u / (streak_scale * 0.6) + 0.21, tau * 1.6));
		float streak = a.r, strand = b.b, clump = c.g;
		// how torn it is: none at the lip, strands with gaps after L_b; the outer layers sooner
		float br = clamp(d / lb * (1.0 + 0.7 * layer), 0.0, 1.6);
		// glassy at the brink, white once it has fallen a little: the streaks only vary how soon, not how white in the end
		float aer = clamp((1.0 - exp(-d / (aeration_length * mix(1.5, 0.6, streak)))) * 1.1 + 0.2 * layer, 0.0, 1.0);
		if (under) aer = clamp(aer * 1.15, 0.0, 1.0); // (the underside draws air in from below as well)
		// rough patches of the lip: white from the brink, in streaks
		aer = max(aer, rough * smoothstep(-0.2, 0.4, s) * mix(0.55, 1.0, streak));
		float cover, dens;
		if (layer < 0.5) { // the core: a sheet that holds together, torn into wide strands lower down
			float n = strand * 0.55 + streak * 0.3 + clump * 0.15;
			// a body that holds together (the reference's thick white mass), opening into wide strands only near L_b
			float thr = mix(-0.3, 0.42, smoothstep(0.2, 1.3, br));
			cover = smoothstep(thr - 0.06, thr + 0.2, n);
			dens = mix(0.8, 1.0, streak);
		} else if (layer < 1.5) { // the shell: thinner, streaky
			float n = streak * 0.6 + strand * 0.25 + clump * 0.15;
			float thr = mix(0.15, 0.55, smoothstep(0.0, 1.0, br));
			cover = smoothstep(thr - 0.1, thr + 0.2, n);
			dens = 0.6 * mix(0.5, 1.0, streak);
		} else { // loose strands and drops: only the brightest streaks, breaking into clumps
			float n = streak * mix(1.0, 0.5, smoothstep(0.3, 1.2, br)) + clump * mix(0.0, 0.5, smoothstep(0.3, 1.2, br));
			cover = smoothstep(0.62, 0.8, n) * smoothstep(0.05, 0.6, d);
			dens = 0.75;
		}
		cover *= smoothstep(0.0, 0.9, lip.z * (0.6 + streak)); // ragged ends
		cover *= smoothstep(0.0, max(foot_fade, 0.035 * D) + 1e-3, D - d + 0.1 + (clump - 0.5) * 0.25); // into the water (and its foam) where this sheet ends
		// out of the river's surface above the brink: a ragged start that wanders across the width and slowly over time,
		// not one straight line (the river's surface is never level across a lip)
		float rag = tex(vec2(lip.x / 2.3 + seed, TIME * 0.04)).b * 0.5 + lip_b * 0.25 + streak * 0.25;
		float start = -0.6 + rag * 1.5 - rough * 0.4; // rough patches spill over first
		cover *= smoothstep(start, start + 0.3 + 0.4 * clump, s);
		// the clear sheet only takes over from the river's own water gradually: near the lip the river (drawn see-through,
		// so not in the screen texture) shows through it, further down it is the jet's own refracted glass
		glass *= smoothstep(start, start + 0.9, s + (streak - 0.5) * 0.3);
		// ridges along the fall from the streaks: the sheet's shading normal (view space)
		float e = 1.0 / 512.0;
		float gx = tex(vec2(u / streak_scale + e, tau * 0.35 * rate)).r - tex(vec2(u / streak_scale - e, tau * 0.35 * rate)).r;
		vec3 nv = normalize(NORMAL + TANGENT * gx * normal_strength * 6.0);
		if (dot(nv, VIEW) < 0.0) nv = -nv; // the side we see (both are drawn)
		// --- the clear water: what is behind, refracted and absorbed, as in the river
		float ndv = clamp(dot(nv, VIEW), 0.0, 1.0);
		float ior = max(1.0, fall_ior);
		vec3 behind_v = scene_view(SCREEN_UV, INV_PROJECTION_MATRIX);
		float gap = max(0.0, length(behind_v) - length(VERTEX)); // m from the sheet to what is behind it
		vec2 ruv = SCREEN_UV;
		vec3 view_dir = normalize(VERTEX);
		vec3 bent = refract(view_dir, nv, 1.0 / ior);
		if (ior > 1.0 && dot(bent, bent) > 0.0 && gap > 0.0) {
			// the jet is a lens of about its own thickness: follow the bent ray that far past the sheet (at most to what is
			// behind it) and see where it lands on screen, against the straight ray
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
		vec3 bg = textureLod(screen_tex, ruv, 1.5).rgb; // a little blurred: its surface is never still
		float path = max(0.02, h0) * thickness * thick_k / max(0.25, ndv); // m through the water along the view
		vec3 trans = exp(-fall_absorption * path);
		float f0 = pow((ior - 1.0) / (ior + 1.0), 2.0);
		float fres = f0 + (1.0 - f0) * pow(1.0 - ndv, 5.0);
		vec3 white = foam_color * (0.72 + 0.32 * streak + 0.1 * strand);
		ALBEDO = mix(fall_scatter * (1.0 - trans) * 4.0, white, aer); // lit like any surface: its scattered colour, or white
		// the clear part of the shell replaces what is behind with what is seen through it, so it is opaque there;
		// aerated water is the white surface, a little see-through where it is thin
		ALPHA = clamp(cover * mix(glass, dens * 0.95, aer), 0.0, 1.0);
		EMISSION = bg * trans * (1.0 - fres) * (1.0 - aer) + foam_color * aer * dens * cover * glow;
		ROUGHNESS = mix(0.03, 0.45, aer);
		SPECULAR = mix(clamp(sqrt(f0 / 0.16), 0.0, 1.0), 0.5, aer); // Godot: F0 = 0.16 SPECULAR^2 (water: 0.36)
		BACKLIGHT = mix(fall_scatter * 2.0, foam_color * 0.55, aer); // light through the thin sheet from behind
		NORMAL_MAP = normalize(vec3(gx * normal_strength * 10.0, 0.0, 1.0)) * 0.5 + 0.5;
	}
}
