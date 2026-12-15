shader_type spatial;
// The churned white water where a waterfall lands (TerrainPath's Waterfall points; the mesh from core/river_curtain.h
// build_curtain_foam, its own surface so it can have its own material: TerrainPath.water_fall_foam_material). Per
// vertex: UV (m across from the fall's middle, m out from where it lands: negative toward the face), UV2 (half the
// fall's width, the patch's radius, m), CUSTOM0 (m beyond the fall's ends, the fall's height, its Mist), COLOR.a (how
// strong it is there: fades out where the patch ends, at the face, at a bank).
// What a plunge pool looks like (photographs of real falls): a dense, bright, churning white mass all along where the
// water lands (behind the sheet too), surging outward and thinning as it goes: solid white, then broken clumps, then
// a lace of foam on clear water.
// How: foam "height" from a few octaves of value noise, carried outward from the line where the water lands (two copies
// of it half a cycle apart, cross-faded, so it moves without stretching for ever) and boiling in place; its density is
// that height plus how close to the impact it is: solid in the middle, only the highest clumps further out. Lit as a
// bumpy surface (the height's slope tilts the normal).
// Cost: per pixel of the patch only: about 24 value-noise lookups (no textures).
// depth_draw_always: the patch is a height field seen at a slant; without depth, foam behind a mound of it showed over
// the foam in front. cull_back: only its top.
render_mode blend_mix, depth_draw_always, cull_back, diffuse_burley, specular_schlick_ggx;

/** The foam's colour. */
uniform vec3 foam_color : source_color = vec3(0.93, 0.95, 0.96);
/** Colour of thin foam and of the hollows in thick foam (light through it picks up the water's tint). */
uniform vec3 thin_color : source_color = vec3(0.62, 0.78, 0.8);
/** How strong (opaque) the foam is. */
uniform float strength : hint_range(0.0, 2.0) = 1.0;
/** Size of the dense white mass around where the water lands (x). */
uniform float impact_size : hint_range(0.2, 3.0) = 1.0;
/** How far the broken foam reaches out before it is gone (x). */
uniform float trail : hint_range(0.0, 2.0) = 1.0;
/** Metres per large foam clump. */
uniform float cell_size : hint_range(0.1, 4.0) = 0.9;
/** Metres per second the foam surges out from where the water lands. */
uniform float drift_speed : hint_range(0.0, 6.0) = 2.5;
/** How fast it churns in place. */
uniform float boil_speed : hint_range(0.0, 4.0) = 1.0;
/** Seconds per flow cycle (two copies of the pattern half a cycle apart, cross-faded). */
uniform float cycle : hint_range(0.3, 6.0) = 0.8;
/** Light scattered inside the foam: it stays bright in shade. */
uniform float glow : hint_range(0.0, 1.0) = 0.2;
/** How lumpy it is lit (the clumps' relief). */
uniform float bump : hint_range(0.0, 2.0) = 1.0;

varying vec2 at; // m across, m out from where it lands
varying flat vec2 size; // half the fall's width, the patch's radius
varying float beyond; // m beyond the fall's ends
varying float strength_here;

void vertex() {
	at = UV;
	size = UV2;
	beyond = CUSTOM0.x;
	strength_here = COLOR.a;
}

float hash13(vec3 p3) { // Hoskins, hash without sine
	p3 = fract(p3 * 0.1031);
	p3 += dot(p3, p3.zyx + 31.32);
	return fract((p3.x + p3.y) * p3.z);
}

float vnoise(vec3 p) {
	vec3 i = floor(p), f = fract(p);
	f = f * f * (3.0 - 2.0 * f);
	float a = mix(mix(hash13(i), hash13(i + vec3(1, 0, 0)), f.x), mix(hash13(i + vec3(0, 1, 0)), hash13(i + vec3(1, 1, 0)), f.x), f.y);
	float b = mix(mix(hash13(i + vec3(0, 0, 1)), hash13(i + vec3(1, 0, 1)), f.x), mix(hash13(i + vec3(0, 1, 1)), hash13(i + vec3(1, 1, 1)), f.x), f.y);
	return mix(a, b, f.z);
}

float fbm(vec2 p, float w) {
	float v = 0.0, amp = 0.55;
	vec3 q = vec3(p, w);
	for (int i = 0; i < 3; i++) {
		v += amp * vnoise(q);
		q = vec3(q.xy * 2.03 + vec2(1.7, 9.2), q.z * 1.6);
		amp *= 0.48;
	}
	return v / 0.9;
}

// the foam's height at p (m across, m out), carried outward from the landing line along p_dir
float foam_height(vec2 p, vec2 p_dir, float p_slow) {
	float h = 0.0;
	float boil = TIME * boil_speed * 0.35;
	for (int k = 0; k < 2; k++) {
		float c = TIME / cycle + float(k) * 0.5;
		float ph = fract(c);
		float w = 1.0 - abs(2.0 * ph - 1.0);
		vec2 jump = vec2(hash13(vec3(floor(c), float(k), 3.1)), hash13(vec3(floor(c), float(k), 7.7))) * 37.0;
		vec2 q = p - p_dir * drift_speed * p_slow * ph * cycle;
		h += w * fbm(q / cell_size + jump, boil);
	}
	return h;
}

void fragment() {
	float hw = max(size.x, 0.1), rad = max(size.y, 0.3);
	// from the nearest point of the line where the water lands
	vec2 p = at;
	vec2 near = vec2(clamp(p.x, -hw, hw), 0.0);
	vec2 off = p - near;
	float r = length(off);
	vec2 dir = r > 1e-3 ? off / r : vec2(0.0, 1.0);
	if (p.y < 0.0) dir = normalize(dir + vec2(0.0, 0.6)); // (behind the sheet it is pushed back out from under it)
	// dense where it lands, thinning outward: behind it (toward the face) it stays close
	float reach_out = rad * 2.2 * trail + 0.3, reach_in = rad * 0.9;
	float core = exp(-pow(r / (rad * 0.7 * impact_size), 2.0));
	float tr = exp(-max(p.y, 0.0) / reach_out - max(-p.y, 0.0) / reach_in - beyond / (rad * 1.2 * trail + 0.2));
	float slow = 1.0 / (1.0 + r / max(rad, 0.5)); // fast where it lands, slower further out
	float h = foam_height(p, dir, slow);
	float dens = clamp(core * 1.3 + tr * (h * 1.5 - 0.45), 0.0, 1.5);
	float cover = smoothstep(0.25, 0.6, dens);
	// relief: the height's slope, by a small step each way
	float e = 0.08 * cell_size;
	float hx = foam_height(p + vec2(e, 0.0), dir, slow) - h;
	float hy = foam_height(p + vec2(0.0, e), dir, slow) - h;
	vec3 bn = normalize(vec3(-hx * bump * 3.0, -hy * bump * 3.0, 1.0));
	float thick = smoothstep(0.3, 1.0, dens);
	ALBEDO = mix(thin_color, foam_color, thick) * mix(0.82, 1.0, smoothstep(0.3, 0.8, h));
	ALPHA = clamp(cover * strength * strength_here, 0.0, 1.0);
	ROUGHNESS = mix(0.35, 0.7, thick);
	SPECULAR = 0.4;
	NORMAL_MAP = bn * 0.5 + 0.5;
	EMISSION = foam_color * glow * thick * cover;
	BACKLIGHT = thin_color * 0.4;
}
