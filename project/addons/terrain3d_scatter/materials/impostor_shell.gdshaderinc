// Voxel shell (L2): the LOD between the last mesh level and the octahedral impostor, made by ScatterLayer "Generate
// LODs" when lod_voxel is on. A closed, simplified surface around the object (carved from the impostor's views, see
// src/core/voxel_shell.h), painted with the impostor's own textures: each point is looked up where the three baked
// views nearest to the camera show it. Unlike the impostor it is real 3D geometry, so its outline, its shadow, where it
// meets the ground and how it turns as you walk around it are right; no depth guess is needed, since the point is on
// the surface already.
// - A view that doesn't see the point (something nearer hides it, from that view's baked depth) counts for little; if
//   none sees it (the underside of a crown, with views only from above), the three show what lies along that line,
//   as the impostor would.
// - The leaves' gaps are cut out from the views' coverage (or alpha hash, as the impostor), so the shell, slightly
//   larger than the object, is trimmed to its outline.
// - Lit as the impostor (averaged normals keep their length, the leaves' specular, roughness and backlight).
// Used by impostor_shell.gdshader and impostor_shell_hash.gdshader. The "impostor" prefix keeps it out of the wind
// materials (it stands still, like the impostor). oct_encode, oct_decode, frame_basis and light() repeat those of
// impostor_v2.gdshaderinc (and src/core/auto_lod.h): keep them in step.
uniform sampler2D albedo_atlas : source_color, filter_linear_mipmap, repeat_disable;
uniform sampler2D normal_atlas : filter_linear_mipmap, repeat_disable;
uniform float views = 12.0; // views per side of the atlas
uniform bool hemisphere = true; // only views from above and the side were baked
uniform vec3 center = vec3(0.0); // object space
uniform float radius = 1.0; // half the width of one view (m, object space)
uniform float alpha_cut : hint_range(0.0, 1.0) = 0.5;
uniform bool use_depth = true; // normal_atlas.a holds each view's depth (0.5 + 0.5 z, z in radii toward that view)
uniform float depth_tolerance = 0.05; // radii: how far behind a view's surface a point still counts as seen (~ a voxel)
uniform float roughness_value : hint_range(0.0, 1.0) = 0.85;
uniform float specular_value : hint_range(0.0, 1.0) = 0.5;
uniform vec3 backlight_color : source_color = vec3(0.0); // light through the leaves: this ...
uniform float backlight : hint_range(0.0, 1.0) = 0.0; // ... plus this times the albedo

varying flat vec2 frame_a;
varying flat vec2 frame_b;
varying flat vec2 frame_c;
varying vec3 weights;
varying vec3 proj_a; // where this point shows in each view (uv, 0..1, y down) and its depth there (radii)
varying vec3 proj_b;
varying vec3 proj_c;
varying float agree; // fragment -> light
varying vec3 leaf_normal; // fragment -> light (view space)
varying vec3 leaf_backlight; // fragment -> light

vec2 oct_encode(vec3 n) {
	n /= abs(n.x) + abs(n.y) + abs(n.z);
	vec2 p = n.xz;
	if (hemisphere) return vec2(p.x + p.y, p.x - p.y);
	if (n.y < 0.0) p = (1.0 - abs(p.yx)) * vec2(p.x >= 0.0 ? 1.0 : -1.0, p.y >= 0.0 ? 1.0 : -1.0);
	return p;
}

vec3 oct_decode(vec2 e) {
	vec2 p = hemisphere ? vec2(0.5 * (e.x + e.y), 0.5 * (e.x - e.y)) : e;
	vec3 n = vec3(p.x, 1.0 - abs(p.x) - abs(p.y), p.y);
	if (n.y < 0.0) {
		if (hemisphere) n.y = 0.0;
		else {
			float t = -n.y;
			n.x += n.x >= 0.0 ? -t : t;
			n.z += n.z >= 0.0 ? -t : t;
		}
	}
	return normalize(n);
}

void frame_basis(vec3 d, out vec3 x, out vec3 y) {
	vec3 up = abs(d.y) > 0.999 ? vec3(0.0, 0.0, -1.0) : vec3(0.0, 1.0, 0.0);
	x = normalize(cross(up, d));
	y = cross(d, x);
}

// object-space point p in view `frame`: uv (linear in p, so exact when interpolated) and depth toward that view
vec3 frame_proj(vec3 p, vec2 frame) {
	vec3 d = oct_decode((frame + 0.5) / views * 2.0 - 1.0);
	vec3 x, y;
	frame_basis(d, x, y);
	vec3 h = p - center;
	return vec3(vec2(dot(h, x), -dot(h, y)) / (2.0 * radius) + 0.5, dot(h, d) / radius);
}

void vertex() {
	mat4 inv = inverse(MODEL_MATRIX);
	vec3 v;
	bool ortho = PROJECTION_MATRIX[3][3] != 0.0; // the sun's shadow pass (or an orthographic camera)
	if (ortho) v = (inv * vec4(INV_VIEW_MATRIX[2].xyz, 0.0)).xyz;
	else v = (inv * vec4(INV_VIEW_MATRIX[3].xyz, 1.0)).xyz - center;
	v = normalize(v);
	// the three views around the direction to the camera (from the object's centre: the same for the whole object)
	vec3 lv = v;
	if (hemisphere && lv.y < 0.0) lv = normalize(vec3(lv.x, 0.0, lv.z) + vec3(0.0, 1e-4, 0.0));
	vec2 g = (oct_encode(lv) * 0.5 + 0.5) * views - 0.5;
	vec2 base = floor(g);
	vec2 f = g - base;
	if (f.x + f.y < 1.0) {
		frame_a = base; frame_b = base + vec2(1.0, 0.0); frame_c = base + vec2(0.0, 1.0);
		weights = vec3(1.0 - f.x - f.y, f.x, f.y);
	} else {
		frame_a = base + vec2(1.0); frame_b = base + vec2(0.0, 1.0); frame_c = base + vec2(1.0, 0.0);
		weights = vec3(f.x + f.y - 1.0, 1.0 - f.x, 1.0 - f.y);
	}
	frame_a = clamp(frame_a, vec2(0.0), vec2(views - 1.0));
	frame_b = clamp(frame_b, vec2(0.0), vec2(views - 1.0));
	frame_c = clamp(frame_c, vec2(0.0), vec2(views - 1.0));
	proj_a = frame_proj(VERTEX, frame_a);
	proj_b = frame_proj(VERTEX, frame_b);
	proj_c = frame_proj(VERTEX, frame_c);
}

// outside the view: transparent
vec4 fetch(sampler2D tex, vec2 frame, vec2 uv, float lod) {
	vec4 t = textureLod(tex, (frame + clamp(uv, vec2(0.0), vec2(1.0))) / views, lod);
	if (uv.x < 0.0 || uv.y < 0.0 || uv.x > 1.0 || uv.y > 1.0) t.a = 0.0;
	return t;
}

// 1 where the view sees this point, 0 where its baked surface lies clearly in front of it
float seen(vec4 nz, float z) {
	if (!use_depth) return 1.0;
	return 1.0 - smoothstep(depth_tolerance, 2.0 * depth_tolerance, (nz.a * 2.0 - 1.0) - z);
}

void fragment() {
	vec2 texels = vec2(textureSize(albedo_atlas, 0)) / views; // of one view
	float lod = max(0.0, log2(max(length(dFdx(proj_a.xy) * texels), length(dFdy(proj_a.xy) * texels))));
	vec4 na = fetch(normal_atlas, frame_a, proj_a.xy, lod);
	vec4 nb = fetch(normal_atlas, frame_b, proj_b.xy, lod);
	vec4 nc = fetch(normal_atlas, frame_c, proj_c.xy, lod);
	vec4 ca = fetch(albedo_atlas, frame_a, proj_a.xy, lod);
	vec4 cb = fetch(albedo_atlas, frame_b, proj_b.xy, lod);
	vec4 cc = fetch(albedo_atlas, frame_c, proj_c.xy, lod);
	// coverage: whether the camera's line of sight through this point hits the object (all three views, as the
	// impostor); colour and normal: from the views that see this point, else from all three
	float alpha = ca.a * weights.x + cb.a * weights.y + cc.a * weights.z;
	vec3 w = weights * (vec3(seen(na, proj_a.z), seen(nb, proj_b.z), seen(nc, proj_c.z)) * 0.98 + 0.02) * vec3(ca.a, cb.a, cc.a);
	w /= max(w.x + w.y + w.z, 1e-6);
	vec3 col = ca.rgb * w.x + cb.rgb * w.y + cc.rgb * w.z;
	vec3 n = (na.rgb * w.x + nb.rgb * w.y + nc.rgb * w.z) * 2.0 - 1.0; // the length is kept (see light())
	agree = clamp(length(n), 0.0, 1.0);
	leaf_normal = normalize((VIEW_MATRIX * MODEL_MATRIX * vec4(n + vec3(0.0, 1e-5, 0.0), 0.0)).xyz);
	ALBEDO = col;
	ALPHA = alpha;
#ifdef IMPOSTOR_ALPHA_HASH
	ALPHA_HASH_SCALE = 1.0;
#else
	ALPHA_SCISSOR_THRESHOLD = alpha_cut;
#endif
	NORMAL = normalize(leaf_normal * agree + VIEW * (1.0 - agree));
	ROUGHNESS = roughness_value;
	SPECULAR = specular_value;
	leaf_backlight = backlight_color + col * backlight;
}

// as impostor_v2.gdshaderinc's light()
void light() {
	float spread_d = (1.0 + dot(VIEW, LIGHT)) * 0.25;
	float d = mix(spread_d, max(dot(leaf_normal, LIGHT), 0.0), agree);
	vec3 lc = ATTENUATION * LIGHT_COLOR / PI;
	DIFFUSE_LIGHT += lc * (d + (1.0 - d) * leaf_backlight);
	vec3 h = normalize(VIEW + LIGHT);
	float ndl = max(dot(leaf_normal, LIGHT), 0.0), ndv = max(dot(leaf_normal, VIEW), 1e-3), ndh = max(dot(leaf_normal, h), 0.0);
	float a = max(ROUGHNESS * ROUGHNESS, 0.002), a2 = a * a;
	float dd = ndh * ndh * (a2 - 1.0) + 1.0;
	float D = a2 / (PI * dd * dd);
	float k = a * 0.5;
	float V = 0.25 / ((ndl * (1.0 - k) + k) * (ndv * (1.0 - k) + k));
	float f0 = 0.16 * specular_value * specular_value;
	float f90 = clamp(50.0 * 0.33 * f0, 0.0, 1.0);
	float F = f0 + (f90 - f0) * pow(1.0 - max(dot(LIGHT, h), 0.0), 5.0);
	SPECULAR_LIGHT += ATTENUATION * LIGHT_COLOR * D * V * F * ndl * agree * agree;
}
