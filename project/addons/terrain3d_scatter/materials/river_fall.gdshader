shader_type spatial;
// Waterfalls at a river's Fall points (TerrainPath; the mesh from core/river_curtain.h). The sheets follow the path the
// water takes from the lip (free fall, x = v0 t, y = -g t^2 / 2; sliding where it meets the rock) and carry, per vertex,
// t (s since this water left the lip; negative on the brink above it), d (m fallen), D (m to the pool) and L_b (its
// break-up length, Horeni 1956, over the fall's Break-up). Layers (uv.y): 0 the sheet's core, 1 its shell, 2 loose
// strands, 3 the churned water on the pool where it lands.
//   - motion: the patterns are sampled at the time the water left the lip (TIME - t), so they fall with the water,
//     speeding up and stretching out as it does (a streak released 0.1 s after another is g t 0.1 m behind it);
//   - glassy and dark at the brink, white lower down: falling water draws in air, more the further it falls;
//   - torn into strands with the distance fallen over L_b, the outer layers first;
//   - the texture (textures/waterfall.png, tileable; tools/gen_waterfall_texture.py): r fine streaks drawn out along the
//     fall, g clumps and drops, b wide strands, a bubbly foam.
// Cost: one transparent mesh per river with waterfalls, about five texture reads per pixel.
render_mode blend_mix, depth_draw_never, cull_disabled, diffuse_burley, specular_schlick_ggx;

uniform sampler2D waterfall_tex : filter_linear_mipmap_anisotropic, repeat_enable;
/** The water's colour where it is still clear (the brink). */
uniform vec3 water_color : source_color = vec3(0.1, 0.15, 0.15);
/** Aerated (white) water. */
uniform vec3 foam_color : source_color = vec3(0.92, 0.94, 0.95);
/** How see-through the clear water at the brink is (0 = invisible). */
uniform float clear_opacity : hint_range(0.0, 1.0) = 0.7;
/** Metres fallen before the sheet is mostly white. */
uniform float aeration_length : hint_range(0.05, 5.0) = 0.6;
/** Metres across per tile of the fine streaks. */
uniform float streak_scale : hint_range(0.2, 10.0) = 3.5;
/** Metres across per tile of the wide strands. */
uniform float strand_scale : hint_range(0.5, 20.0) = 7.0;
/** How long the streaks are drawn out along the fall (larger: longer). */
uniform float streak_length : hint_range(0.2, 4.0) = 1.0;
/** How fast the patterns move (1 = with the water). */
uniform float speed : hint_range(0.0, 3.0) = 1.0;
/** Metres above the pool over which the sheet fades into it. */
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

void vertex() {
	fall = CUSTOM0;
	lip = vec3(UV.x, UV.y, COLOR.a);
	v0 = UV2.x;
}

vec4 tex(vec2 p) {
	return texture(waterfall_tex, p);
}

void fragment() {
	float layer = floor(lip.y + 0.5);
	if (layer > 2.5) {
		// the pool where it lands: foam boiling up and carried away downstream, thinning out to the rim
		float along = fall.x, beyond = fall.y, rad = max(fall.w, 0.3);
		float r = length(vec2(along * (along < 0.0 ? 1.8 : 0.8), beyond * 1.2)) / rad;
		vec2 p = vec2(lip.x, along) / 2.5;
		float f1 = tex(p - vec2(0.0, TIME * 0.18)).a;
		float f2 = tex(p * 1.7 + vec2(0.31, 0.0) - vec2(0.0, TIME * 0.11)).a;
		float boil = tex(p * 0.6 + vec2(sin(TIME * 0.7) * 0.05, -TIME * 0.05)).b;
		float foam = smoothstep(0.42, 0.75, f1 * 0.6 + f2 * 0.4);
		float core = 1.0 - smoothstep(0.15, 1.0, r + (boil - 0.5) * 0.35);
		float a = clamp(core * mix(0.35, 1.0, foam) * mix(0.75, 1.0, core) * pool_foam, 0.0, 1.0) * lip.z;
		ALBEDO = foam_color;
		ALPHA = a;
		EMISSION = foam_color * glow * a;
		ROUGHNESS = 0.6;
		SPECULAR = 0.3;
		BACKLIGHT = vec3(0.0);
		NORMAL_MAP = vec3(0.5, 0.5, 1.0);
	} else {
		float t = fall.x, d = fall.y, D = fall.z, lb = max(fall.w, 0.3);
		float seed = layer * 0.37;
		float tau = TIME * speed - t; // when this water left the lip
		float u = lip.x + seed * 3.1;
		float rate = 1.0 / max(0.2, streak_length);
		vec4 a = tex(vec2(u / streak_scale, tau * 0.35 * rate));
		vec4 b = tex(vec2(u / strand_scale + 0.5, tau * 0.12 * rate));
		vec4 c = tex(vec2(u / (streak_scale * 0.6) + 0.21, tau * 1.6));
		float streak = a.r, strand = b.b, clump = c.g;
		// how torn it is: none at the lip, strands with gaps after L_b; the outer layers sooner
		float br = clamp(d / lb * (1.0 + 0.7 * layer), 0.0, 1.6);
		float aer = clamp((1.0 - exp(-d / aeration_length)) * (0.55 + 0.6 * streak) + 0.2 * layer, 0.0, 1.0);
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
		cover *= smoothstep(0.0, foot_fade + 1e-3, D - d + (clump - 0.5) * 0.25); // into the pool
		cover *= smoothstep(-0.3, -0.05, t * max(v0, 0.3)); // out of the river's surface above the brink
		ALBEDO = mix(water_color, foam_color * (0.72 + 0.32 * streak + 0.1 * strand), aer);
		ALPHA = clamp(cover * dens * mix(clear_opacity, 0.95, aer), 0.0, 1.0);
		EMISSION = foam_color * aer * dens * cover * glow;
		ROUGHNESS = mix(0.04, 0.45, aer);
		SPECULAR = 0.5;
		BACKLIGHT = mix(water_color * 0.4, foam_color * 0.55, aer); // light through the thin sheet from behind
		// ridges along the fall from the streaks
		float e = 1.0 / 512.0;
		float gx = tex(vec2(u / streak_scale + e, tau * 0.35 * rate)).r - tex(vec2(u / streak_scale - e, tau * 0.35 * rate)).r;
		NORMAL_MAP = normalize(vec3(gx * normal_strength * 10.0, 0.0, 1.0)) * 0.5 + 0.5;
	}
}
