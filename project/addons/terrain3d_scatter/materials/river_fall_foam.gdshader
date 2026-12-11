shader_type spatial;
// The churned white water where a waterfall lands (TerrainPath's Waterfall points; the mesh from core/river_curtain.h,
// its own surface so it can have its own material: TerrainPath.water_fall_foam_material). Per vertex: across the fall
// (m, UV.x), out from where it lands (m, CUSTOM0.x; negative behind the sheet, toward the face), beyond the fall's ends
// (m, CUSTOM0.y), the fall's height and the patch's radius (CUSTOM0.zw), and how strong it is there (COLOR.a: fades out
// over about a metre where the patch ends).
// What a plunge pool looks like (photographs of real falls):
//   - all around where the water lands (behind the sheet too): a dense, bright white mass of foam, churning, its surface
//     lumpy with clusters of bubbles, the hollows between them in shade;
//   - it surges outward fast and thins out as it goes: dense white, then broken clumps, then a lace of foam on clear water.
// How:
//   - one foam "height" from several scales: domain-warped billows (Quilez, "Domain warping") and round bubbles (the
//     nearest-point distance of cellular noise, Worley 1996: domes, round by construction). Its density is that height
//     plus how close to the impact it is: solid in the middle, only the highest clumps further out. Never a sharp cut
//     through grid-based noise (squares, diamonds, polygons);
//   - carried outward from where it lands, fast there and slower further out: scrolled along "how long the foam takes
//     to get this far", so a steady radial surge never stretches the pattern; reset by a slow cross-fade of two copies
//     (as flow maps are: Vlachos, "Water Flow in Portal 2", SIGGRAPH 2010);
//   - lit as a bumpy surface: the normal is tilted by the height's slope (surface gradient, Mikkelsen 2010, "Bump
//     mapping unparametrized surfaces on the GPU"), hollows darkened, wet bubble tops glinting.
// Cost: per pixel of the patch only: about 30 gradient-noise and 6 cellular-noise (9-cell) lookups.
// depth_draw_always: the patch is a heightfield seen at a slant; without depth, foam hidden behind a mound of it
// was drawn over the foam in front (drawn last of the fall, so it hides nothing else);
// cull_back: only its top, so a fold never shows twice
render_mode blend_mix, depth_draw_always, cull_back, diffuse_burley, specular_schlick_ggx;

/** The foam's colour. */
uniform vec3 foam_color : source_color = vec3(0.93, 0.95, 0.96);
/** Colour of thin foam and of the hollows in thick foam (light through it picks up the water's tint). */
uniform vec3 thin_color : source_color = vec3(0.62, 0.78, 0.8);
/** How strong (opaque) the foam is. */
uniform float strength : hint_range(0.0, 2.0) = 1.0;
/** Size of the dense white mass around where the water lands (x; 1: past the fall's ends and behind it by about a metre or two). */
uniform float impact_size : hint_range(0.2, 3.0) = 1.0;
/** How far the broken foam and lace reach out before they are gone (x). */
uniform float trail : hint_range(0.0, 2.0) = 1.0;
/** Metres per large foam clump / lace cell. */
uniform float cell_size : hint_range(0.1, 4.0) = 0.9;
/** Metres per bubble cluster (the smallest bubbles are a third of it). */
uniform float bubble_size : hint_range(0.03, 1.0) = 0.15;
/** How thin the lace's filaments are (1: thin threads; 0: thick). */
uniform float lace : hint_range(0.0, 1.0) = 0.55;
/** Metres per second the foam surges out from where the water lands (it slows further out). */
uniform float drift_speed : hint_range(0.0, 6.0) = 2.5;
/** How fast it churns, most where the water lands. */
uniform float boil_speed : hint_range(0.0, 4.0) = 1.0;
/** Seconds between the foam pattern's resets (a slow cross-fade; only so it never runs for hours in one piece). */
uniform float cycle : hint_range(0.3, 60.0) = 20.0;
/** Light scattered inside the foam: it stays bright in shade. */
uniform float glow : hint_range(0.0, 1.0) = 0.2;
/** How lumpy it is lit (the bubbles' and clumps' relief). */
uniform float bump : hint_range(0.0, 2.0) = 1.0;
/** How strong the rings are that the falling water sends out through the foam (0: none). The rings on the open water
 * around it are the river's live waves (TerrainPath live_strength), not this material's. */
uniform float ripple_strength : hint_range(0.0, 3.0) = 1.0;
/** Metres per second the rings spread out. */
uniform float ripple_speed : hint_range(0.2, 3.0) = 0.9;
/** How strong the surges are: wider swells rolling out from the whole landing line every few seconds, bunching the foam. */
uniform float surge_strength : hint_range(0.0, 3.0) = 1.0;

varying vec4 fall; // out from where it lands, beyond the ends, the fall's height, the patch's radius
varying vec3 lip; // metres across, layer, strength there
varying float half_w; // half the fall's width (m; 0 from meshes made before it was stored)

void vertex() {
	fall = CUSTOM0;
	lip = vec3(UV.x, UV.y, COLOR.a);
	half_w = UV2.x;
}

// hash without sine (Hoskins): no precision bands at large coordinates or late TIME; -1..1
vec3 hash33(vec3 p3) {
	p3 = fract(p3 * vec3(0.1031, 0.1030, 0.0973));
	p3 += dot(p3, p3.yxz + 33.33);
	return fract((p3.xxy + p3.yxx) * p3.zyx) * 2.0 - 1.0;
}
// 3D gradient noise with quintic fade (no visible grid, unlike value noise); about -1..1
float gnoise(vec3 p) {
	vec3 i = floor(p), f = fract(p);
	vec3 u = f * f * f * (f * (f * 6.0 - 15.0) + 10.0);
	float n000 = dot(hash33(i), f);
	float n100 = dot(hash33(i + vec3(1.0, 0.0, 0.0)), f - vec3(1.0, 0.0, 0.0));
	float n010 = dot(hash33(i + vec3(0.0, 1.0, 0.0)), f - vec3(0.0, 1.0, 0.0));
	float n110 = dot(hash33(i + vec3(1.0, 1.0, 0.0)), f - vec3(1.0, 1.0, 0.0));
	float n001 = dot(hash33(i + vec3(0.0, 0.0, 1.0)), f - vec3(0.0, 0.0, 1.0));
	float n101 = dot(hash33(i + vec3(1.0, 0.0, 1.0)), f - vec3(1.0, 0.0, 1.0));
	float n011 = dot(hash33(i + vec3(0.0, 1.0, 1.0)), f - vec3(0.0, 1.0, 1.0));
	float n111 = dot(hash33(i + vec3(1.0, 1.0, 1.0)), f - vec3(1.0, 1.0, 1.0));
	return 1.6 * mix(mix(mix(n000, n100, u.x), mix(n010, n110, u.x), u.y), mix(mix(n001, n101, u.x), mix(n011, n111, u.x), u.y), u.z);
}
// three octaves, each rotated so no direction lines up; about -1..1
float fbm(vec3 p) {
	float s = 0.0, w = 0.5;
	mat2 m = mat2(vec2(0.8, 0.6), vec2(-0.6, 0.8)) * 2.03;
	for (int i = 0; i < 3; i++) {
		s += w * gnoise(p);
		p = vec3(m * p.xy, p.z * 1.6);
		w *= 0.5;
	}
	return s / 0.875;
}
// round bubbles: a dome of random size around each cell's wandering point (0 between them, 1 on top). Round by
// construction, never polygons. aa: how many cells a pixel covers; past about half a cell the bubbles blur to their
// average instead of sparkling
float bubbles(vec2 p, float t, float aa) {
	vec2 i = floor(p), f = fract(p);
	float h = 0.0;
	for (int y = -1; y <= 1; y++)
		for (int x = -1; x <= 1; x++) {
			vec2 g = vec2(float(x), float(y));
			vec3 o = hash33(vec3(i + g, 3.0)) * 0.5 + 0.5;
			vec2 c = 0.5 + 0.38 * sin(t * (0.6 + o.z) + 6.2831 * o.xy);
			float rr = mix(0.32, 0.62, o.z);
			float d = length(g + c - f) / rr;
			h = max(h, sqrt(max(0.0, 1.0 - d * d)) * mix(0.6, 1.0, o.x));
		}
	return mix(h, 0.38, smoothstep(0.15, 0.5, aa));
}
// F2 - F1 of cellular noise whose centres wander with time t: 0 on the borders between cells
float cell_edge(vec2 p, float t) {
	vec2 i = floor(p), f = fract(p);
	float f1 = 8.0, f2 = 8.0;
	for (int y = -1; y <= 1; y++)
		for (int x = -1; x <= 1; x++) {
			vec2 g = vec2(float(x), float(y));
			vec2 o = hash33(vec3(i + g, 7.0)).xy * 0.5 + 0.5;
			o = 0.5 + 0.42 * sin(t + 6.2831 * o);
			vec2 r = g + o - f;
			float d = dot(r, r);
			if (d < f1) {
				f2 = f1;
				f1 = d;
			} else if (d < f2) {
				f2 = d;
			}
		}
	return sqrt(f2) - sqrt(f1);
}
// the foam carried to q (m) at time t: x where it is (the clumps, 0..1), y its relief (clumps plus bubbles, 0..1),
// z the lace (thin filaments, 0..1)
vec3 foam_at(vec2 q, float t, float px) {
	// clumps: domain-warped billows, so they are lumpy blobs, never a regular pattern
	vec2 w = vec2(gnoise(vec3(q / (cell_size * 1.6), t * 0.15)), gnoise(vec3(q / (cell_size * 1.6) + vec2(5.2, 1.3), t * 0.15)));
	float bil = fbm(vec3(q / cell_size + w * 0.9, t * 0.35)) * 0.5 + 0.5;
	// bubble clusters and the small bubbles on them: only its relief (deciding where foam is, they scattered dots)
	float b1 = bubbles(q / bubble_size, t * 1.2, px / bubble_size);
	float b2 = bubbles(q / (bubble_size * 0.33) + vec2(7.1, 3.3), t * 1.8, px / (bubble_size * 0.33));
	float h = clamp(bil * 0.6 + b1 * 0.28 + b2 * 0.12, 0.0, 1.0);
	// lace: a network of films around bubble cells (cellular borders), the borders bent by smooth noise of about the
	// cells' own size so none stays straight (unbent they drew a geometric net; noise's zero lines alone drew worms);
	// broken where the clumps are low
	vec2 lq = q / (cell_size * 0.7);
	vec2 bend = vec2(gnoise(vec3(lq * 0.9, t * 0.2 + 2.0)), gnoise(vec3(lq * 0.9 + vec2(4.4, 7.2), t * 0.2 + 2.0)));
	float e = cell_edge(lq + bend * 0.45, t * 0.5), fe = fwidth(e);
	float th = mix(0.025, 0.08, 1.0 - lace);
	float ln = (1.0 - smoothstep(0.0, th + fe, e)) * (th / (th + fe));
	return vec3(bil, h, ln * smoothstep(0.45, 0.72, bil)); // (only in patches: a net everywhere read as cracked tiles)
}

// the foam pattern at q, scrolled outward (see fragment): the two copies of the slow reset cycle, cross-faded
vec3 foam_flow(vec2 q, float tt, float px) {
	float c = max(0.3, cycle);
	float k0 = TIME / c, k1 = k0 + 0.5;
	float ph0 = fract(k0), ph1 = fract(k1);
	vec2 j0 = vec2(3.7, 6.1) * floor(k0), j1 = vec2(3.7, 6.1) * floor(k1) + vec2(1.9, 4.3); // a new place each reset
	vec3 f0 = foam_at(q - vec2(0.0, drift_speed * ph0 * c) + j0, tt, px);
	vec3 f1 = foam_at(q - vec2(0.0, drift_speed * ph1 * c) + j1, tt, px);
	return mix(f0, f1, abs(ph0 - 0.5) * 2.0);
}

// Rings through the foam from where the water hits, as from drops hitting a pond (on the open water around it the
// river's live waves draw them: river_live.h, LiveFall): impact points every 0.45 m along the landing line
// (half width hw), each firing again and again at its own pace; each hit sends out a ring that spreads at
// ripple_speed, its waves longer and its height lower as it spreads (the energy spread over a longer ring: height
// ~ 1 / sqrt(radius)), gone after four seconds. At (s across, a out from the landing line): x the water's height (m), y how steep it is there.
// px: metres per pixel (waves shorter than a few pixels fade instead of flickering).
vec2 rings(float s, float a, float hw, float px) {
	const float SP = 0.45, LIFE = 4.0;
	float reach = ripple_speed * LIFE;
	int i0 = int(floor((max(-hw, s - reach)) / SP)), i1 = int(floor((min(hw, s + reach)) / SP));
	i0 = max(i0, int(floor(-hw / SP)));
	i1 = min(i1, int(floor(hw / SP)));
	vec2 r = vec2(0.0);
	for (int i = i0; i <= i1; i++) {
		vec3 hsh = hash33(vec3(float(i), 5.0, 1.0)) * 0.5 + 0.5;
		vec2 at = vec2(clamp((float(i) + hsh.x) * SP, -hw, hw), (hsh.y - 0.5) * 0.5);
		float d = length(vec2(s, a) - at);
		float per = mix(0.6, 1.4, hsh.z);
		float f = fract(TIME / per + hsh.x * 7.0);
		for (int g = 0; g < 4; g++) {
			float age = (f + float(g)) * per;
			if (age > LIFE) break;
			float rad = ripple_speed * age, w = 0.1 + 0.1 * age, lam = 0.22 + 0.12 * age;
			float e = exp(-(d - rad) * (d - rad) / (w * w));
			if (e < 0.01) continue;
			float amp = 0.02 / sqrt(1.0 + 2.0 * rad) * (1.0 - age / LIFE) * smoothstep(0.0, 0.1, age) * smoothstep(3.0, 8.0, lam / px);
			float k = 6.2831 / lam, ph = (d - rad) * k;
			r += vec2(amp * sin(ph) * e, amp * k * e);
		}
	}
	return r;
}

// Surges: the fall's flow is never steady; every few seconds a swell rolls out from the whole landing line. Two
// trains at unrelated paces, their fronts wavy. rr: distance from the landing line (m). x: height (m), y: 0..1 where a
// front is (the foam bunches there).
vec2 surges(float rr, float u) {
	vec2 r = vec2(0.0);
	for (int k = 0; k < 2; k++) {
		float per = k == 0 ? 2.3 : 3.7, life = 3.0;
		float f = fract(TIME / per + 0.37 * float(k));
		for (int g = 0; g < 2; g++) {
			float age = (f + float(g)) * per;
			if (age > life) break;
			float front = 1.4 * age + 0.3 * gnoise(vec3(u / 1.5, float(k) * 3.1 + floor(TIME / per - float(g)) * 1.7, 0.5));
			float e = exp(-(rr - front) * (rr - front) / 0.12) * (1.0 - age / life) * smoothstep(0.0, 0.3, age);
			r += vec2(0.035 * e, e);
		}
	}
	return r;
}

void fragment() {
	float along = fall.x, beyond = fall.y, rad = max(fall.w, 0.3);
	vec2 p = vec2(lip.x, along);
	float bt = TIME * boil_speed;
	float px = length(fwidth(p)); // metres per pixel here

	// how close to where it lands: 0 at the landing line, 1 at the dense mass's edge; it reaches behind the sheet less
	// far than downstream (the current carries it), out past the ends in between
	float ir = max(1.0, 0.45 * rad) * impact_size;
	float di = length(vec2(beyond / ir, along / (along < 0.0 ? 0.85 * ir : 1.4 * ir)));
	// its outline wanders and pulses (the boils welling up), never a fixed oval
	float wob = fbm(vec3(p / 1.8, bt * 0.5));
	di *= 1.0 + 0.35 * wob;

	// surging outward from the landing line, fast there, slowing further out. A steady outward flow needs no flow-map
	// cycling (whose shift, a different way at every spot, smeared the pattern into rings and rays): the pattern is laid
	// out in (u: along the landing line and around its ends, y: how long the foam takes to get out this far) and
	// scrolled in y. Speed v(r) = v0 (k + (1 - k) e^(-r/L)), so y = (L / k) ln(k e^(r/L) + 1 - k) (the integral of
	// v0 / v): the foam bunches up where it slows, as it does. Behind the sheet it surges toward the face.
	// half the fall's width: stored per vertex (worked out from "beyond" it wobbles across the triangles near the ends)
	float hw = half_w > 0.0 ? half_w : abs(lip.x) - beyond;
	float rr = beyond > 0.0 ? length(vec2(beyond, along)) : abs(along);
	float ang = beyond > 0.0 ? atan(beyond, abs(along)) : 0.0;
	// (arc length around the ends: a fixed radius pinched the pattern into a point at the end, or squeezed it into
	// arcs further out)
	float u = sign(lip.x) * (min(abs(lip.x), hw) + ang * rr); // (inside the width: just across)
	const float K = 0.75, L = 1.5; // (slowing to 0.45 squeezed the pattern into thin arcs around the mass)
	float yr = (L / K) * log(K * exp(min(rr, 12.0) / L) + 1.0 - K);
	vec2 sw = vec2(gnoise(vec3(p / 2.5, bt * 0.2)), gnoise(vec3(p / 2.5 + vec2(5.2, 1.7), bt * 0.2))) * 0.35;
	vec2 q = vec2(u, yr) + sw;
	// one churn rate everywhere: a rate that differs from place to place puts neighbours ever further apart in the
	// noise's time as TIME grows, which draws contour rings around the impact, denser every second (wood grain)
	float tt = bt * 1.6;
	// behind the sheet another part of the pattern than in front (the same one mirrored the foam across the landing
	// line), the two blended in a strip under the impact
	float side_w = smoothstep(-0.4, 0.4, along);
	vec3 fm = side_w > 0.001 ? foam_flow(q, tt, px) : vec3(0.0);
	if (side_w < 0.999) fm = mix(foam_flow(q + vec2(19.3, 41.7), tt, px), fm, side_w);
	float h = fm.y;

	// the rings and the surges
	vec2 rg = rings(lip.x, along, hw, px) * ripple_strength;
	vec2 sg = surges(rr, u) * surge_strength;

	// density: solid inside the mass; further out only the higher clumps, then only lace; a soft but definite edge
	// on each clump (a few centimetres, widened by the pixel size so it never aliases). A surge's front bunches it.
	float body = 1.0 - smoothstep(0.0, 1.0, di); // 1 at the landing .. 0 at the mass's edge
	float reach = 1.0 - smoothstep(0.6, 1.6 + 0.8 * trail, di); // where broken foam can still be
	float dens = fm.x + body * 1.0 - 0.72 + 0.2 * reach + 0.3 * sg.y * reach;
	float soft = 0.05 + 2.0 * px;
	// (thinner foam lets some water through: opaque only where it is thick)
	float a = smoothstep(-soft, soft + 0.3, dens) * max(body, reach);
	a = max(a, fm.z * reach * min(trail, 1.0) * 0.6);
	a = clamp(a * strength, 0.0, 1.0);
	// seen edge-on it would pack into a hard white line: thin it out there (the mesh's normals follow the water)
	a *= smoothstep(0.04, 0.3, abs(dot(normalize(NORMAL), VIEW)));
	// where the patch ends (COLOR.a, already a soft fade over about a metre), broken up by the clumps
	a *= clamp(lip.z * (0.5 + h) * 1.3, 0.0, 1.0);

	// lit as a lumpy, rippled surface: the height's slope tilts the normal (a few centimetres of relief)
	vec3 dpx = dFdx(VERTEX), dpy = dFdy(VERTEX);
	vec3 n = normalize(NORMAL);
	vec3 r1 = cross(dpy, n), r2 = cross(n, dpx);
	float det = dot(dpx, r1);
	float hs = h * 0.06 * bump + rg.x + sg.x;
	NORMAL = normalize(abs(det) * n - sign(det) * (dFdx(hs) * r1 + dFdy(hs) * r2));
	// thick foam white on its tops and bluish in the hollows between clumps; thin foam takes the water's tint
	float thick = clamp(dens * 2.0, 0.0, 1.0);
	float ao = mix(0.45, 1.0, smoothstep(0.2, 0.85, h));
	vec3 foam_alb = mix(thin_color, foam_color, mix(0.45, ao, thick)) * mix(1.0, ao, 0.5);
	ALBEDO = foam_alb;
	ALPHA = a;
	EMISSION = foam_color * glow * a * ao;
	// wet bubble tops glint
	ROUGHNESS = mix(0.75, 0.3, smoothstep(0.55, 0.9, h));
	SPECULAR = 0.5;
}
