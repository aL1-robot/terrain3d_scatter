shader_type spatial;
// The churned white water where a waterfall lands (TerrainPath's Waterfall points; the mesh from core/river_curtain.h,
// its own surface so it can have its own material: TerrainPath.water_fall_foam_material). Per vertex: across the fall
// (m, UV.x), out from where it lands (m, CUSTOM0.x; negative behind the sheet, toward the face), beyond the fall's ends
// (m, CUSTOM0.y), the fall's height and the patch's radius (CUSTOM0.zw), and how strong it is there (COLOR.a: fades out
// over about a metre where the patch ends).
// What a plunge pool looks like (photographs of real falls):
//   - all around where the water lands (behind the sheet too): a dense, bright white mass of foam, churning, its surface
//     lumpy, the hollows between the clumps in shade;
//   - it surges outward fast and thins out as it goes: dense white, then broken clumps, then a lace of foam on clear water.
// How:
//   - one foam "height" from domain-warped billows (Quilez, "Domain warping"; round bubble domes were tried and
//     removed: close up they read as separate blisters drifting slowly). Its density is that height
//     plus how close to the impact it is: solid in the middle, only the highest clumps further out. Never a sharp cut
//     through grid-based noise (squares, diamonds, polygons);
//   - the water plunges in at a few points along where it lands (off a straight line, wandering, pulsing), each a boil
//     carrying the foam radially out of it, fast there and slower further out; where two outflows meet it bunches up;
//     swells roll out of each point in round bursts (see boil_flow and fragment);
//   - lit as a bumpy surface: the normal is tilted by the height's slope (surface gradient, Mikkelsen 2010, "Bump
//     mapping unparametrized surfaces on the GPU"), hollows darkened, wet clump tops glinting.
// Cost: per pixel of the patch only: about 30 gradient-noise and 2 cellular-noise (9-cell) lookups.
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
/** How thin the lace's filaments are (1: thin threads; 0: thick). */
uniform float lace : hint_range(0.0, 1.0) = 0.55;
/** Metres per second the foam surges out from where the water lands (it slows further out). */
uniform float drift_speed : hint_range(0.0, 6.0) = 2.5;
/** How fast it churns, most where the water lands. */
uniform float boil_speed : hint_range(0.0, 4.0) = 1.0;
/** Seconds per flow cycle (two copies of the pattern half a cycle apart, cross-faded; longer: more stretched as it spreads). */
uniform float cycle : hint_range(0.3, 6.0) = 0.8;
/** Light scattered inside the foam: it stays bright in shade. */
uniform float glow : hint_range(0.0, 1.0) = 0.2;
/** How lumpy it is lit (the clumps' relief). */
uniform float bump : hint_range(0.0, 2.0) = 1.0;
/** How strong the rings are that the falling water sends out through the foam (0: none). The rings on the open water
 * around it are the river's live waves (TerrainPath live_strength), not this material's. */
uniform float ripple_strength : hint_range(0.0, 3.0) = 1.0;
/** Drops hitting the foam per second, per metre of the fall's width (each sends out a ring). The more drops, the
 * sooner each ring fades (the per-pixel cost stays the same): many small rings instead of a few wide ones (2.2: the
 * few wide rings of before). */
uniform float ripple_rate : hint_range(0.5, 40.0, 0.1) = 10.0;
/** Metres per second the rings spread out. */
uniform float ripple_speed : hint_range(0.2, 3.0) = 0.9;
/** How strong the surges are: wider swells rolling out from the whole landing line every few seconds, bunching the foam. */
uniform float surge_strength : hint_range(0.0, 3.0) = 1.0;

varying vec4 fall; // out from where it lands, beyond the ends, the fall's height, the patch's radius
varying vec3 lip; // metres across, layer, strength there
// flat: the same at every vertex of a fall, so not interpolated: interpolated, it came out 2.4999 or 2.5001 from pixel
// to pixel, and on a width like 5 m the number of plunge points (rounded from it) flipped between neighbouring
// pixels: dark dots in triangle-shaped patches (the lighting's slope between two different patterns)
varying flat float half_w; // half the fall's width (m; 0 from meshes made before it was stored)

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
// the foam carried to q (m) at time t: x where it is (the clumps, 0..1), y its relief (the clumps, 0..1),
// z the lace (thin filaments, 0..1)
vec3 foam_at(vec2 q, float t, float px) {
	// clumps: domain-warped billows, so they are lumpy blobs, never a regular pattern
	vec2 w = vec2(gnoise(vec3(q / (cell_size * 1.6), t * 0.15)), gnoise(vec3(q / (cell_size * 1.6) + vec2(5.2, 1.3), t * 0.15)));
	float bil = fbm(vec3(q / cell_size + w * 0.9, t * 0.35)) * 0.5 + 0.5;
	// (no bubble domes in the relief: close up they read as separate round blisters drifting slowly)
	float h = clamp(bil * 1.1 - 0.05, 0.0, 1.0);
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

// The foam carried radially out of one plunge point: dv the way from the point to here (m), d its length, off where in
// the pattern this point's foam comes from. The pattern is laid on circles around the point and scrolled outward: the
// pixel samples the pattern's plane in its own direction at radius y(d) + (half a cycle's travel - what of it is done),
// about its own distance (an offset radius squeezed the whole pattern into a small circle at the point: noise), so
// there is no angle and no seam anywhere around the point. Near the point (where the radius would cross it) the
// fragment uses the calm core instead. y(d) = (L / K) ln(K e^(d/L) + 1 - K): the time the foam
// takes to get out this far, slowing from drift_speed near the point to K of it (it bunches where it slows). Two
// copies half a cycle apart, cross-faded (as flow maps are: Vlachos, "Water Flow in Portal 2", SIGGRAPH 2010).
vec3 boil_flow(vec2 dv, float d, vec2 off, float tt, float px) {
	const float K = 0.75, L = 1.5;
	float yr = (L / K) * log(K * exp(min(d, 12.0) / L) + 1.0 - K);
	vec2 dir = d > 1e-4 ? dv / d : vec2(0.0, 1.0);
	float c = max(0.3, cycle);
	float k0 = TIME / c, k1 = k0 + 0.5;
	float ph0 = fract(k0), ph1 = fract(k1);
	vec2 j0 = vec2(3.7, 6.1) * floor(k0), j1 = vec2(3.7, 6.1) * floor(k1) + vec2(1.9, 4.3); // a new place each reset
	vec3 f0 = foam_at(dir * (yr + drift_speed * c * (0.5 - ph0)) + off + j0, tt, px);
	vec3 f1 = foam_at(dir * (yr + drift_speed * c * (0.5 - ph1)) + off + j1, tt, px);
	return mix(f0, f1, abs(ph0 - 0.5) * 2.0);
}

// Rings through the foam from where the water hits, as from drops hitting a pond (on the open water around it the
// river's live waves draw them: river_live.h, LiveFall): ripple_rate drops per second per metre along the landing
// line (half width hw): impact slots every 1 / ripple_rate m, each firing about once a second at its own pace, each
// drop at a new random spot near its slot; each hit sends out a ring that spreads at ripple_speed, its waves longer
// and its height lower as it spreads (the energy spread over a longer ring: height ~ 1 / sqrt(radius)), gone after
// LIFE seconds. LIFE shrinks as the rate grows (rate * LIFE^2 kept at today's 2.2 * 16) so a pixel always sums
// about the same number of rings: denser drops make smaller rings, at the same cost. At (s across, a out from the landing line): x the water's height (m), y how steep it is there.
// px: metres per pixel (waves shorter than a few pixels fade instead of flickering).
vec2 rings(float s, float a, float hw, float px) {
	float rate = max(ripple_rate, 0.5);
	float SP = 1.0 / rate, LIFE = min(4.0, sqrt(35.2 / rate));
	float reach = ripple_speed * LIFE;
	int i0 = int(floor((max(-hw, s - reach)) / SP)), i1 = int(floor((min(hw, s + reach)) / SP));
	i0 = max(i0, int(floor(-hw / SP)));
	i1 = min(i1, int(floor(hw / SP)));
	vec2 r = vec2(0.0);
	for (int i = i0; i <= i1; i++) {
		vec3 hsh = hash33(vec3(float(i), 5.0, 1.0)) * 0.5 + 0.5;
		float per = mix(0.6, 1.4, hsh.z);
		float cyc = TIME / per + hsh.x * 7.0, f = fract(cyc), n = floor(cyc);
		for (int g = 0; g < 4; g++) {
			float age = (f + float(g)) * per;
			if (age > LIFE) break;
			// this drop's own spot near the slot (a new one each time it fires)
			vec3 hd = hash33(vec3(float(i), n - float(g), 1.0)) * 0.5 + 0.5;
			vec2 at = vec2(clamp((float(i) + hd.x) * SP, -hw, hw), (hd.y - 0.5) * 0.5);
			float d = length(vec2(s, a) - at);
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

void fragment() {
	float along = fall.x, beyond = fall.y, rad = max(fall.w, 0.3);
	vec2 p = vec2(lip.x, along);
	float bt = TIME * boil_speed;
	float px = length(fwidth(p)); // metres per pixel here

	// half the fall's width: stored per vertex (worked out from "beyond" it wobbles across the triangles near the ends)
	float hw = half_w > 0.0 ? half_w : abs(lip.x) - beyond;
	// The water doesn't land as an even sheet: its thickest jets plunge in at a few points, each its own boil pushing
	// foam out all around it; where two outflows meet the foam bunches up. A few large ones: about one point per 2 m
	// of the fall's width (at most 4), each off the line (behind or in front of it) and to the side by its own amount,
	// wandering slowly, its strength pulsing: never a row, never still. From each: the white mass around it, its
	// outflow, its swells.
	float ir = max(1.1, 0.45 * rad) * impact_size; // a point's white mass (m)
	int np = clamp(int(round(2.0 * hw / 2.0)), 1, 4);
	float sp = 2.0 * hw / float(np);
	float d1 = 1e9, d2 = 1e9, di = 1e9, swell = 0.0;
	vec2 v1 = vec2(0.0), v2 = vec2(0.0), o1 = vec2(0.0), o2 = vec2(0.0);
	for (int k = 0; k < np; k++) {
		vec3 hk = hash33(vec3(float(k), 9.0, 2.0)) * 0.5 + 0.5;
		vec2 at = vec2(-hw + (float(k) + 0.5) * sp + (hk.x - 0.5) * 0.5 * sp + 0.2 * sp * sin(TIME * (0.11 + 0.07 * hk.y) + 6.2831 * hk.z),
				(hk.y - 0.5) * 0.9 + 0.2 * sin(TIME * (0.09 + 0.05 * hk.x) + 6.2831 * hk.x));
		float st = 0.75 + 0.25 * sin(TIME * (0.5 + 0.4 * hk.z) + 6.2831 * hk.y);
		vec2 dv = p - at;
		float d = length(dv);
		// its white mass: further downstream than behind (the current carries it), bigger when it pulses
		float irk = ir * mix(0.8, 1.15, st);
		float dk = length(vec2(dv.x / irk, dv.y / (dv.y < 0.0 ? 0.85 * irk : 1.4 * irk)));
		// (smooth union: one mass, bulging at each point; started from the first point, not from a huge number: in
		// floats huge + (d - huge) is 0, which made the mass cover everything)
		if (k == 0) di = dk;
		else {
			float hh = clamp(0.5 + 0.5 * (di - dk) / 0.35, 0.0, 1.0);
			di = mix(di, dk, hh) - 0.35 * hh * (1.0 - hh);
		}
		// its swells: every 2-3.5 s a round burst rolls out of it, its front a little wavy
		float per = mix(2.0, 3.5, hk.x), age = fract(TIME / per + hk.z) * per;
		float front = 1.5 * age + 0.12 * sin(atan(dv.y, dv.x) * 3.0 + 6.2831 * hk.y);
		swell += exp(-(d - front) * (d - front) / 0.1) * max(0.0, 1.0 - age / 2.6) * smoothstep(0.0, 0.25, age) * st;
		// the two nearest
		vec2 ok = (hk.xy - 0.5) * 60.0;
		if (d < d1) {
			d2 = d1;
			v2 = v1;
			o2 = o1;
			d1 = d;
			v1 = dv;
			o1 = ok;
		} else if (d < d2) {
			d2 = d;
			v2 = dv;
			o2 = ok;
		}
	}
	// its outline wanders and pulses (the boils welling up), never a fixed shape
	float wob = fbm(vec3(p / 1.8, bt * 0.5));
	di *= 1.0 + 0.35 * wob;

	// the foam carried out of the nearest point; where the next one's outflow meets it, both, and the foam bunches
	// one churn rate everywhere: a rate that differs from place to place puts neighbours ever further apart in the
	// noise's time as TIME grows, which draws contour rings around the impact, denser every second (wood grain)
	float tt = bt * 1.6;
	vec2 sw = vec2(gnoise(vec3(p / 2.5, bt * 0.2)), gnoise(vec3(p / 2.5 + vec2(5.2, 1.7), bt * 0.2))) * 0.35; // a slow swirl
	float gap = d2 - d1;
	float w1 = np > 1 ? 0.5 + 0.5 * smoothstep(0.0, 0.7, gap) : 1.0;
	vec3 fm = boil_flow(v1, d1, o1 + sw, tt, px);
	if (w1 < 0.995) fm = mix(boil_flow(v2, d2, o2 + sw, tt, px), fm, w1);
	// the point's core (about its white mass's size): boiling in place at the pattern's own size, the outflow
	// starting at its edge
	float core = ir * 0.9, wc = 1.0 - smoothstep(0.5 * core, 1.2 * core, d1);
	if (wc > 0.005) fm = mix(fm, foam_at(p + o1 + sw, tt, px), wc);
	float meet = np > 1 ? 1.0 - smoothstep(0.0, 0.6, gap) : 0.0;
	float h = fm.y;

	// the rings and the swells
	vec2 rg = rings(lip.x, along, hw, px) * ripple_strength;
	vec2 sg = vec2(0.035, 1.0) * min(swell, 1.5) * surge_strength;

	// density: solid inside the mass; further out only the higher clumps, then only lace; a soft but definite edge
	// on each clump (a few centimetres, widened by the pixel size so it never aliases). A surge's front bunches it.
	float body = 1.0 - smoothstep(0.0, 1.0, di); // 1 at the landing .. 0 at the mass's edge
	float reach = 1.0 - smoothstep(0.6, 1.6 + 0.8 * trail, di); // where broken foam can still be
	float dens = fm.x + body * 1.0 - 0.72 + 0.2 * reach + 0.3 * sg.y * reach + 0.25 * meet * reach * (1.0 - body);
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
	// wet clump tops glint
	ROUGHNESS = mix(0.75, 0.3, smoothstep(0.55, 0.9, h));
	SPECULAR = 0.5;
}
