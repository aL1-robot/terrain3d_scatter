// The compute shaders of river_gpu.cpp: the scheme of SweCpu (river_swe.h), keep both alike.
// The same source three times: STEP 0 slopes (and the fastest wave), 1 time step, 2 update.
#pragma once

namespace sc {
static const char *SWE_GLSL = R"(
layout(set = 0, binding = 0, std430) restrict buffer U0 { vec4 u0[]; }; // h, hu, hv, foam x h
layout(set = 0, binding = 1, std430) restrict buffer U1 { vec4 u1[]; };
layout(set = 0, binding = 2, std430) restrict buffer SL { vec4 sl[]; }; // 2 per cell: slopes of h, w, u, v along x / z
layout(set = 0, binding = 3, std430) restrict readonly buffer BED { vec4 bed[]; }; // b, cos^2, rate (springs) or -1 - keep (outlets), n^2
layout(set = 0, binding = 4, std430) restrict readonly buffer NB { ivec4 nb[]; };
layout(set = 0, binding = 5, std430) restrict buffer LOST { vec2 lost_at[]; }; // m3 spilled, drained
layout(set = 0, binding = 6, std430) restrict buffer HEAD { uint fastest; float dt; float time; float avg_time; };
layout(set = 0, binding = 7, std430) restrict buffer AVG { vec4 avg[]; };
layout(push_constant, std430) uniform PC {
	int stage; int active_n; int total_n; int averaging;
	float dx; float g; float unused; float cfl;
	float dt_max; float dry; float max_speed; float foam_decay;
} pc;

vec4 st(int i) { return pc.stage == 0 ? u0[i] : u1[i]; }
vec2 vel(int i, vec4 s) { // (inactive cells are dry, so it is 0 there)
	return s.x > pc.dry ? clamp(s.yz / s.x, vec2(-pc.max_speed), vec2(pc.max_speed)) : vec2(0.0);
}
float minmod(float a, float b) { return a * b <= 0.0 ? 0.0 : (abs(a) < abs(b) ? a : b); }

#if STEP == 0
void main() {
	int i = int(gl_GlobalInvocationID.x);
	if (i >= pc.active_n) return;
	vec4 s = st(i);
	vec4 sx = vec4(0.0), sz = vec4(0.0);
	if (s.x > pc.dry) {
		vec2 v = vel(i, s);
		if (pc.stage == 0) {
			vec2 a = abs(v);
			atomicMax(fastest, floatBitsToUint(max(a.x, a.y) + sqrt(pc.g * bed[i].y * s.x)));
		}
		for (int k = 0; k < 2; k++) {
			int ia = k == 0 ? nb[i].x : nb[i].z, ic = k == 0 ? nb[i].y : nb[i].w;
			vec4 a = st(ia), c = st(ic);
			if (a.x <= pc.dry || c.x <= pc.dry) continue;
			vec2 va = vel(ia, a), vc = vel(ic, c);
			vec4 r = vec4(minmod(s.x - a.x, c.x - s.x),
					minmod(s.x + bed[i].x - a.x - bed[ia].x, c.x + bed[ic].x - s.x - bed[i].x),
					minmod(v.x - va.x, vc.x - v.x), minmod(v.y - va.y, vc.y - v.y));
			if (k == 0) sx = r; else sz = r;
		}
	}
	sl[i * 2] = sx;
	sl[i * 2 + 1] = sz;
}
#endif

#if STEP == 1
void main() {
	if (gl_GlobalInvocationID.x != 0u) return;
	dt = min(pc.dt_max, pc.cfl * pc.dx / max(1e-3, uintBitsToFloat(fastest)));
	fastest = 0u;
	time += dt;
	if (pc.averaging != 0) avg_time += dt;
}
#endif

#if STEP == 2
struct Face { float mass; float normal; float pressure; float trans; float foam; float hl; float hr; };

Face face(int l, int r, int k) {
	vec4 a = l < pc.active_n ? sl[l * 2 + k] : vec4(0.0), c = r < pc.active_n ? sl[r * 2 + k] : vec4(0.0);
	vec4 L = st(l), R = st(r);
	float hl = max(0.0, L.x + 0.5 * a.x), hr = max(0.0, R.x - 0.5 * c.x);
	float bl = L.x + bed[l].x + 0.5 * a.y - (L.x + 0.5 * a.x), br = R.x + bed[r].x - 0.5 * c.y - (R.x - 0.5 * c.x);
	float top = max(bl, br);
	Face f = Face(0.0, 0.0, 0.0, 0.0, 0.0, max(0.0, hl + bl - top), max(0.0, hr + br - top));
	if (f.hl <= 1e-6 && f.hr <= 1e-6) return f;
	vec2 vl = vel(l, L) + 0.5 * a.zw, vr = vel(r, R) - 0.5 * c.zw;
	if (k == 1) { vl = vl.yx; vr = vr.yx; } // x: across the face, y: along it
	float gg = pc.g * 0.5 * (bed[l].y + bed[r].y);
	float cl = sqrt(gg * f.hl), cr = sqrt(gg * f.hr), s0, s1;
	if (f.hr <= 1e-6) { s0 = vl.x - cl; s1 = vl.x + 2.0 * cl; }
	else if (f.hl <= 1e-6) { s0 = vr.x - 2.0 * cr; s1 = vr.x + cr; }
	else { s0 = min(vl.x - cl, vr.x - cr); s1 = max(vl.x + cl, vr.x + cr); }
	s0 = min(0.0, s0);
	s1 = max(0.0, s1);
	float w = s1 - s0;
	if (w < 1e-6) { f.pressure = 0.25 * (f.hl * f.hl + f.hr * f.hr); return f; }
	float ml = f.hl * vl.x, mr = f.hr * vr.x;
	f.mass = (s1 * ml - s0 * mr + s1 * s0 * (f.hr - f.hl)) / w;
	f.normal = (s1 * ml * vl.x - s0 * mr * vr.x + s1 * s0 * (mr - ml)) / w;
	f.pressure = (s1 * 0.5 * f.hl * f.hl - s0 * 0.5 * f.hr * f.hr) / w;
	f.trans = f.mass * (f.mass >= 0.0 ? vl.y : vr.y);
	vec4 up = f.mass >= 0.0 ? L : R;
	f.foam = up.x > pc.dry ? f.mass * up.w / up.x : 0.0;
	return f;
}

void main() {
	int i = int(gl_GlobalInvocationID.x);
	if (i >= pc.active_n) return;
	vec4 s = st(i), d = vec4(0.0), B = bed[i];
	vec2 vi = vel(i, s);
	float lost = 0.0, div = 0.0, curl = 0.0, vmax = 0.0;
	for (int k = 0; k < 2; k++) {
		int a = k == 0 ? nb[i].x : nb[i].z, c = k == 0 ? nb[i].y : nb[i].w;
		vec4 q = sl[i * 2 + k];
		Face fl = face(a, i, k), fr = face(i, c, k);
		float hl = max(0.0, s.x - 0.5 * q.x), hr = max(0.0, s.x + 0.5 * q.x);
		float bl = B.x - 0.5 * (q.y - q.x), br = B.x + 0.5 * (q.y - q.x);
		float push = (fr.pressure + 0.5 * (hr * hr - fr.hl * fr.hl)) - (fl.pressure + 0.5 * (hl * hl - fl.hr * fl.hr)) + 0.5 * (hl + hr) * (br - bl);
		float wl = a == i ? 0.0 : 1.0, wr = c == i ? 0.0 : 1.0; // the grid's own edge is a wall
		float ml = fl.mass * wl, mr = fr.mass * wr;
		d.x -= mr - ml;
		float dn = fr.normal * wr - fl.normal * wl + pc.g * B.y * push, dt_ = fr.trans * wr - fl.trans * wl;
		d.yz -= k == 0 ? vec2(dn, dt_) : vec2(dt_, dn);
		d.w -= fr.foam * wr - fl.foam * wl;
		if (c >= pc.active_n) lost += max(0.0, mr);
		if (a >= pc.active_n) lost += max(0.0, -ml);
		if (s.x > 0.02) {
			vec4 A = st(a), C = st(c);
			vec2 va = A.x > 0.02 ? vel(a, A) : vi, vc = C.x > 0.02 ? vel(c, C) : vi, dv = vc - va;
			div += (k == 0 ? dv.x : dv.y) / (2.0 * pc.dx);
			curl += (k == 0 ? dv.y : -dv.x) / (2.0 * pc.dx); // dv/dx - du/dz
			if (A.x > 0.02) vmax = max(vmax, length(va));
			if (C.x > 0.02) vmax = max(vmax, length(vc));
		}
	}
	vec4 n = s + d * (dt / pc.dx);
	n.x = max(0.0, n.x) + dt * max(0.0, B.z);
	n.w = max(0.0, n.w);
	if (n.x > pc.dry) {
		float sp = length(n.yz) / n.x;
		n.yz /= 1.0 + dt * pc.g * B.w * sp / pow(n.x, 4.0 / 3.0);
		float cap = pc.max_speed * n.x, m = length(n.yz);
		if (m > cap) n.yz *= cap / m;
		float froude = sp / sqrt(pc.g * n.x);
		float rough = pc.g * B.w * sp * sp * sp / pow(n.x, 4.0 / 3.0);
		float tear = smoothstep(0.8, 5.8, rough);
		float sh = smoothstep(1.0, 4.0, abs(curl)); // shear: eddy lines (trapped air)
		float en = smoothstep(0.4, 1.6, max(vmax, sp)); // energy: slow water takes in no air
		float make = en * (0.35 * tear + 1.2 * max(0.0, -div - 0.25) + 0.5 * clamp((froude - 1.2) / 1.5, 0.0, 1.0) + 0.6 * sh);
		float foam = min(1.0, n.w / min(n.x, 0.4));
		n.w = (foam + dt * make * (1.0 - foam)) / (1.0 + dt * pc.foam_decay) * min(n.x, 0.4);
	} else n.yzw = vec3(0.0);
	lost_at[i].x += 0.5 * lost * dt * pc.dx;
	if (pc.stage == 0) {
		u1[i] = n;
		return;
	}
	n = 0.5 * (u0[i] + n);
	float keep = -1.0 - B.z;
	if (keep >= 0.0 && n.x > keep) { // outlet
		lost_at[i].y += (n.x - keep) * pc.dx * pc.dx;
		n.yzw *= keep / n.x;
		n.x = keep;
	}
	u0[i] = n;
	if (pc.averaging != 0) avg[i] += n * dt;
}
#endif
)";
} // namespace sc
