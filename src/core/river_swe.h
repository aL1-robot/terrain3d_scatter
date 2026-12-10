// Full-momentum river simulation. Engine-free, unit-tested in tests/core_test.cpp; src/river_gpu.cpp runs the same scheme
// as compute shaders (GLSL in river_swe_glsl.h: keep both alike).
//
// The shallow-water equations with everything in them (RiverSim's own step leaves the water's momentum out): water keeps
// going the way it goes, so currents cross pools, eddy behind rocks, swing around bends and jump (hydraulic jumps) at the
// foot of a chute.
//   - second order in space (MUSCL, minmod-limited slopes) and time (Heun);
//   - HLL fluxes with the transverse velocity and the foam carried upwind (as in HLLC);
//   - hydrostatic reconstruction (Audusse et al. 2004, second order): depths stay >= 0, still water stays still over any
//     bed, wet and dry;
//   - the pressure and the bed's push count cos^2 of the bed's angle (the thickness of a sheet on a slope is measured at
//     right angles to it), so on a steep face water neither accelerates nor spreads as a level pool would;
//   - Manning friction, implicit;
//   - foam: made where the flow breaks (it slows abruptly, or runs far above critical), where a rough, steep bed tears
//     it up (rapids) and along eddy lines (strong shear), all weighted by the water's speed (slow water takes in no air):
//     the potentials of Ihmsen et al. 2012 (trapped air, kinetic energy), as Blender's Mantaflow uses for its
//     whitewater; carried along, fading.
// It works on a RiverSim's grid, cells, springs, outlets and spill, and leaves the result in it.
#pragma once

#include "river_sim.h"

namespace sc {

// Foam floats: what is carried is foam x the depth of the layer it is in, so it isn't diluted in a deep plunge pool.
inline float foam_layer(float p_h) { return std::min(p_h, 0.4f); }

struct SweParams {
	float cfl = 0.25f;
	float dt_max = 0.1f;
	float dry = 1e-3f; // m: thinner water doesn't move by itself
	float max_speed = 20.f;
	float foam_decay = 0.22f; // per second (river_water.gdshader's foam_relife uses the same number)
};

// Foam lifetime (TerrainPath.water_foam_lifetime). The solver fades foam at its fixed rate; how much has faded tells how
// long ago it was made (exactly so below a place that whitened the water fully; foam from a weaker source reads as
// older). The water mesh keeps that age per vertex, and the shader fades the foam over the river's own lifetime instead,
// so the setting needs no new simulation. Real foam on fresh water bursts within seconds: whitecap foam at sea decays with
// e-folding times of 1.4-4.8 s (Callaghan et al. 2012), fresh-water bubbles live shorter than salt-water ones.
inline float foam_age(float p_foam, float p_decay = SweParams().foam_decay) {
	return std::log(1.f / std::min(1.f, std::max(1e-3f, p_foam))) / p_decay; // s, at most ~31
}
// What is left of foam made p_age seconds ago, with a lifetime of p_life seconds: e^(-3 t / L), brought to 0 exactly at L.
inline float foam_left(float p_age, float p_life) {
	if (p_life <= 0.f) return 0.f;
	const float e3 = 0.049787068f; // e^-3
	return std::max(0.f, (std::exp(-3.f * p_age / p_life) - e3) / (1.f - e3));
}
// The speed the water mesh draws on a steep drop (F6). The solver's speed is horizontal and its water slides: over a step it
// can't fall, so a 0.5-1 m step showed 1-2 m/s where falling water reaches 3-4.5. Water leaving the lip at p_v0 and p_drop
// metres lower moves at sqrt(v0^2 + 2 g drop) (free fall, energy kept). Blended in by the drop's slope p_slope (rise over
// run): none up to 0.5 (27 deg: sliding water, slowed by the bed, which the solver gets right), all from 1.2 (50 deg: it
// falls). The caller measures only the step itself (TerrainPath: at most 1.5 m back). Never slower than p_v.
inline float fall_speed(float p_v, float p_v0, float p_drop, float p_slope) {
	if (p_drop <= 0.f) return p_v;
	const float t = std::min(1.f, std::max(0.f, (p_slope - 0.5f) / 0.7f));
	const float w = t * t * (3.f - 2.f * t);
	return std::max(p_v, p_v + (std::sqrt(p_v0 * p_v0 + 2.f * 9.81f * p_drop) - p_v) * w);
}

// The factor on the solver's foam: what the lifetime leaves over what the solver left (capped, so the faint foam far
// downstream isn't magnified into noise by a long lifetime). river_water.gdshader: keep alike.
inline float foam_relife(float p_age, float p_life, float p_decay = SweParams().foam_decay) {
	return std::min(4.f, foam_left(p_age, p_life) * std::exp(p_decay * p_age));
}

// The active cells in a row, then the inactive ones beside them (dry ground that swallows what flows there).
struct SweGrid {
	int active = 0, total = 0;
	std::vector<int> cell; // index into the RiverSim grid
	std::vector<int> nb; // 4 per active cell: -x, +x, -z, +z (index here; its own at the grid's edge)
	std::vector<float> b, cs; // bed height, cos^2 of its angle
	std::vector<float> n2; // roughness squared
	std::vector<float> rate, keep; // m/s added (springs); outlets: the depth that stays (< 0 = no outlet)

	void build(const RiverSim &S) {
		std::vector<int> at((size_t)S.nx * S.nz, -1);
		cell = S.cells;
		active = (int)cell.size();
		for (int i = 0; i < active; i++) at[cell[i]] = i;
		const int nx = S.nx, nz = S.nz;
		auto beside = [&](int i, int k) {
			const int x = i % nx, z = i / nx;
			if (k == 0) return x > 0 ? i - 1 : -1;
			if (k == 1) return x + 1 < nx ? i + 1 : -1;
			if (k == 2) return z > 0 ? i - nx : -1;
			return z + 1 < nz ? i + nx : -1;
		};
		for (int i = 0; i < active; i++)
			for (int k = 0; k < 4; k++) {
				const int j = beside(cell[i], k);
				if (j >= 0 && at[j] < 0) {
					at[j] = (int)cell.size();
					cell.push_back(j);
				}
			}
		total = (int)cell.size();
		nb.assign((size_t)active * 4, 0);
		b.resize(total);
		cs.assign(total, 1.f);
		rate.assign(total, 0.f);
		keep.assign(total, -1.f);
		n2.assign(total, S.manning * S.manning);
		if (!S.manning_at.empty())
			for (int i = 0; i < active; i++) n2[i] = S.manning_at[cell[i]] * S.manning_at[cell[i]];
		const float area = S.cell * S.cell;
		int nsrc = 0;
		for (int i = 0; i < active; i++) nsrc += S.kind[cell[i]] == RiverSim::SOURCE;
		for (int i = 0; i < total; i++) b[i] = S.b[cell[i]];
		for (int i = 0; i < active; i++) {
			for (int k = 0; k < 4; k++) {
				const int j = beside(cell[i], k);
				nb[i * 4 + k] = j >= 0 ? at[j] : i;
			}
			// the slope of a face, not of a wall beside the water: the gentler side counts (0 where they turn)
			auto diff = [&](int lo, int hi) {
				const float l = b[lo] > -1.0e3f ? b[lo] : b[i], h = b[hi] > -1.0e3f ? b[hi] : b[i];
				const float p0 = (b[i] - l) / S.cell, p1 = (h - b[i]) / S.cell;
				return p0 * p1 <= 0.f ? 0.f : (std::fabs(p0) < std::fabs(p1) ? p0 : p1);
			};
			const float gx = diff(nb[i * 4], nb[i * 4 + 1]), gz = diff(nb[i * 4 + 2], nb[i * 4 + 3]);
			cs[i] = 1.f / (1.f + gx * gx + gz * gz);
			if (S.kind[cell[i]] == RiverSim::SOURCE) rate[i] = (S.source_rate.empty() ? S.inflow / (float)std::max(1, nsrc) : S.source_rate[cell[i]]) / area;
			if (S.kind[cell[i]] == RiverSim::OUTLET) keep[i] = std::max(0.f, S.outlet_level[cell[i]] - b[i]);
		}
		for (int i = active; i < total; i++) cs[i] = 1.f;
	}
};

// Decides when a run is done, the same way for both solvers: once what flows out matches what flows in (smoothed), the
// water's mean over the next while is what is kept, so eddies that never stop don't leave a frozen wobble in the mesh.
struct SweSettle {
	double window = 20.0; // s averaged
	double since = -1.0; // when it settled
	double last_t = 0.0, last_v = 0.0;
	float out = 0.f, trend = 1.f;
	bool averaging() const { return since >= 0.0; }
	bool done(double p_t) const { return since >= 0.0 && p_t - since >= window; }
	// p_left: m3 that left so far (outlets + spill); p_volume: m3 in the river now
	void update(double p_t, double p_left, double p_volume, float p_inflow) {
		const double dt = p_t - last_t;
		if (dt < 0.5) return;
		const float a = (float)std::min(1.0, dt / 6.0);
		out += ((float)((p_left - last_left) / dt) - out) * a;
		trend += ((float)(std::fabs(p_volume - last_v) / dt) - trend) * a; // m3/s the volume changes
		last_t = p_t;
		last_left = p_left;
		last_v = p_volume;
		const float q = std::max(1e-3f, p_inflow);
		if (since < 0.0 && p_t > 15.0 && std::fabs(out - q) <= 0.04f * q && trend <= 0.04f * q) since = p_t;
	}

private:
	double last_left = 0.0;
};

// Closes a run: what the settled state means for RiverSim::steady and its status line.
inline void swe_store(RiverSim &S, const SweGrid &G, const std::vector<float> &p_h, const std::vector<float> &p_hu, const std::vector<float> &p_hv, const std::vector<float> &p_hf) {
	S.foam.assign(S.d.size(), 0.f);
	S.max_depth = S.max_speed = 0.f;
	for (int i = 0; i < G.active; i++) {
		const int c = G.cell[i];
		const float h = std::max(0.f, p_h[i]);
		S.d[c] = h;
		S.u[c] = h > 1e-3f ? p_hu[i] / h : 0.f;
		S.v[c] = h > 1e-3f ? p_hv[i] / h : 0.f;
		S.foam[c] = h > 1e-3f ? std::min(1.f, std::max(0.f, p_hf[i] / foam_layer(h))) : 0.f;
		S.max_depth = std::max(S.max_depth, h);
		S.max_speed = std::max(S.max_speed, std::sqrt(S.u[c] * S.u[c] + S.v[c] * S.v[c]));
	}
}

// The reference solver (CPU), used when there is no GPU compute.
struct SweCpu {
	SweParams p;
	SweGrid G;
	float dx = 1.f, g = 9.81f;
	double time = 0.0, drained = 0.0, spilled = 0.0;
	std::vector<float> h, hu, hv, hf; // per cell: depth, momentum, foam x depth
	std::vector<float> ah, ahu, ahv, ahf; // sums for the mean (x time)
	double avg_time = 0.0;

	void setup(const RiverSim &S) {
		G.build(S);
		dx = S.cell;
		g = S.gravity;
		h.assign(G.total, 0.f);
		hu = hv = hf = h;
		ah = ahu = ahv = ahf = h;
		for (int i = 0; i < G.active; i++) h[i] = S.d[G.cell[i]];
		spill.assign(G.active, 0.f);
	}
	double volume() const {
		double s = 0.0;
		for (int i = 0; i < G.active; i++) s += h[i];
		return s * dx * dx;
	}
	float step(bool p_average = false) {
		float fastest = 1e-3f;
		slopes(h, hu, hv, hf);
		for (int i = 0; i < G.active; i++)
			if (h[i] > p.dry) fastest = std::max(fastest, std::max(std::fabs(uu[i]), std::fabs(vv[i])) + std::sqrt(g * G.cs[i] * h[i]));
		const float dt = std::min(p.dt_max, p.cfl * dx / fastest);
		h0 = h;
		hu0 = hu;
		hv0 = hv;
		hf0 = hf;
		advance(dt, 1.f);
		slopes(h, hu, hv, hf);
		advance(dt, 0.5f);
		time += dt;
		if (p_average) {
			for (int i = 0; i < G.active; i++) {
				ah[i] += dt * h[i];
				ahu[i] += dt * hu[i];
				ahv[i] += dt * hv[i];
				ahf[i] += dt * hf[i];
			}
			avg_time += dt;
		}
		return dt;
	}
	void finish(RiverSim &S) const {
		S.time = time;
		S.drained = drained;
		S.spilled = spilled;
		for (int i = 0; i < G.active; i++) S.spill_at[G.cell[i]] = spill[i];
		S.added = (double)S.total_inflow() * time;
		if (avg_time > 1.0) {
			std::vector<float> a = ah, b = ahu, c = ahv, d = ahf;
			const float k = (float)(1.0 / avg_time);
			for (int i = 0; i < G.active; i++) {
				a[i] *= k;
				b[i] *= k;
				c[i] *= k;
				d[i] *= k;
			}
			swe_store(S, G, a, b, c, d);
		} else swe_store(S, G, h, hu, hv, hf);
	}

private:
	std::vector<float> uu, vv, ff, h0, hu0, hv0, hf0, spill;
	std::vector<float> sl; // 8 per active cell: slopes of h, w, u, v along x, then along z (per cell)
	std::vector<float> nh, nhu, nhv, nhf;

	static float minmod(float a, float b) { return a * b <= 0.f ? 0.f : (std::fabs(a) < std::fabs(b) ? a : b); }
	void slopes(const std::vector<float> &H, const std::vector<float> &HU, const std::vector<float> &HV, const std::vector<float> &HF) {
		uu.assign(G.total, 0.f);
		vv.assign(G.total, 0.f);
		ff.assign(G.total, 0.f);
		for (int i = 0; i < G.active; i++)
			if (H[i] > p.dry) {
				uu[i] = std::min(p.max_speed, std::max(-p.max_speed, HU[i] / H[i]));
				vv[i] = std::min(p.max_speed, std::max(-p.max_speed, HV[i] / H[i]));
				ff[i] = HF[i] / H[i];
			}
		sl.assign((size_t)G.active * 8, 0.f);
		for (int i = 0; i < G.active; i++) {
			if (H[i] <= p.dry) continue;
			for (int k = 0; k < 2; k++) {
				const int a = G.nb[i * 4 + k * 2], c = G.nb[i * 4 + k * 2 + 1];
				if (H[a] <= p.dry || H[c] <= p.dry) continue; // first order beside dry ground
				float *s = &sl[(size_t)i * 8 + k * 4];
				s[0] = minmod(H[i] - H[a], H[c] - H[i]);
				s[1] = minmod(H[i] + G.b[i] - H[a] - G.b[a], H[c] + G.b[c] - H[i] - G.b[i]);
				s[2] = minmod(uu[i] - uu[a], uu[c] - uu[i]);
				s[3] = minmod(vv[i] - vv[a], vv[c] - vv[i]);
			}
		}
	}
	struct Face {
		float mass, normal, pressure, trans, foam, hl, hr; // pressure: without gravity; hl, hr: reconstructed depths
	};
	// between cell l and the next one along axis k (0 x, 1 z)
	Face face(int l, int r, int k) const {
		static const float zero[4] = { 0, 0, 0, 0 };
		const float *a = l < G.active ? &sl[(size_t)l * 8 + k * 4] : zero, *c = r < G.active ? &sl[(size_t)r * 8 + k * 4] : zero;
		const float hl = std::max(0.f, h[l] + 0.5f * a[0]), hr = std::max(0.f, h[r] - 0.5f * c[0]);
		const float bl = h[l] + G.b[l] + 0.5f * a[1] - (h[l] + 0.5f * a[0]), br = h[r] + G.b[r] - 0.5f * c[1] - (h[r] - 0.5f * c[0]);
		const float top = std::max(bl, br);
		Face f = {};
		f.hl = std::max(0.f, hl + bl - top);
		f.hr = std::max(0.f, hr + br - top);
		if (f.hl <= 1e-6f && f.hr <= 1e-6f) return f;
		const std::vector<float> &un = k ? vv : uu, &ut = k ? uu : vv;
		const int n = k ? 3 : 2, t = k ? 2 : 3;
		const float ul = un[l] + 0.5f * a[n], ur = un[r] - 0.5f * c[n], tl = ut[l] + 0.5f * a[t], tr = ut[r] - 0.5f * c[t];
		const float gg = g * 0.5f * (G.cs[l] + G.cs[r]);
		const float cl = std::sqrt(gg * f.hl), cr = std::sqrt(gg * f.hr);
		float sl_, sr_;
		if (f.hr <= 1e-6f) {
			sl_ = ul - cl;
			sr_ = ul + 2.f * cl;
		} else if (f.hl <= 1e-6f) {
			sl_ = ur - 2.f * cr;
			sr_ = ur + cr;
		} else {
			sl_ = std::min(ul - cl, ur - cr);
			sr_ = std::max(ul + cl, ur + cr);
		}
		sl_ = std::min(0.f, sl_);
		sr_ = std::max(0.f, sr_);
		const float w = sr_ - sl_;
		if (w < 1e-6f) {
			f.pressure = 0.25f * (f.hl * f.hl + f.hr * f.hr);
			return f;
		}
		const float ml = f.hl * ul, mr = f.hr * ur;
		f.mass = (sr_ * ml - sl_ * mr + sr_ * sl_ * (f.hr - f.hl)) / w;
		f.normal = (sr_ * ml * ul - sl_ * mr * ur + sr_ * sl_ * (mr - ml)) / w;
		f.pressure = (sr_ * 0.5f * f.hl * f.hl - sl_ * 0.5f * f.hr * f.hr) / w;
		f.trans = f.mass * (f.mass >= 0.f ? tl : tr);
		f.foam = f.mass * (f.mass >= 0.f ? ff[l] : ff[r]);
		return f;
	}
	// one Euler stage from the current state; p_mix: the part of it in the result (the rest: the state before the step)
	void advance(float dt, float p_mix) {
		nh.resize(G.total, 0.f);
		nhu.resize(G.total, 0.f);
		nhv.resize(G.total, 0.f);
		nhf.resize(G.total, 0.f);
		const float k = dt / dx, part = p_mix < 1.f ? 1.f - p_mix : 0.5f; // Heun: each stage counts half
		for (int i = 0; i < G.active; i++) {
			const int *q = &G.nb[(size_t)i * 4];
			float d[4] = { 0, 0, 0, 0 }, lost = 0.f, div = 0.f, curl = 0.f, vmax = 0.f;
			for (int ax = 0; ax < 2; ax++) {
				const int a = q[ax * 2], c = q[ax * 2 + 1];
				const float *s = &sl[(size_t)i * 8 + ax * 4];
				const Face fl = face(a, i, ax), fr = face(i, c, ax);
				const float hl = std::max(0.f, h[i] - 0.5f * s[0]), hr = std::max(0.f, h[i] + 0.5f * s[0]);
				const float bl = G.b[i] - 0.5f * (s[1] - s[0]), br = G.b[i] + 0.5f * (s[1] - s[0]);
				const float push = (fr.pressure + 0.5f * (hr * hr - fr.hl * fr.hl)) - (fl.pressure + 0.5f * (hl * hl - fl.hr * fl.hr)) + 0.5f * (hl + hr) * (br - bl);
				// the grid's own edge is a wall
				const float ml = a == i ? 0.f : fl.mass, mr = c == i ? 0.f : fr.mass;
				d[0] -= mr - ml;
				d[ax ? 2 : 1] -= (c == i ? 0.f : fr.normal) - (a == i ? 0.f : fl.normal) + g * G.cs[i] * push;
				d[ax ? 1 : 2] -= (c == i ? 0.f : fr.trans) - (a == i ? 0.f : fl.trans);
				d[3] -= (c == i ? 0.f : fr.foam) - (a == i ? 0.f : fl.foam);
				if (c >= G.active) lost += std::max(0.f, mr);
				if (a >= G.active) lost += std::max(0.f, -ml);
				const std::vector<float> &un = ax ? vv : uu, &ut = ax ? uu : vv;
				if (h[i] > 0.02f) {
					div += ((h[c] > 0.02f ? un[c] : un[i]) - (h[a] > 0.02f ? un[a] : un[i])) / (2.f * dx);
					const float tg = ((h[c] > 0.02f ? ut[c] : ut[i]) - (h[a] > 0.02f ? ut[a] : ut[i])) / (2.f * dx);
					curl += ax ? -tg : tg; // dv/dx - du/dz
					for (int q : { a, c })
						if (h[q] > 0.02f) vmax = std::max(vmax, std::sqrt(uu[q] * uu[q] + vv[q] * vv[q]));
				}
			}
			float H = std::max(0.f, h[i] + k * d[0]), U = hu[i] + k * d[1], V = hv[i] + k * d[2], F = std::max(0.f, hf[i] + k * d[3]);
			H += dt * G.rate[i];
			if (H > p.dry) {
				const float sp = std::sqrt(U * U + V * V) / H;
				const float fr = 1.f / (1.f + dt * g * G.n2[i] * sp / std::pow(H, 4.f / 3.f));
				U *= fr;
				V *= fr;
				const float cap = p.max_speed * H, m = std::sqrt(U * U + V * V);
				if (m > cap) {
					U *= cap / m;
					V *= cap / m;
				}
				const float froude = sp / std::sqrt(g * H);
				const float rough = g * G.n2[i] * sp * sp * sp / std::pow(H, 4.f / 3.f); // W/kg the bed takes out of the flow: rapids whiten
				const float tear = std::min(1.f, std::max(0.f, (rough - 0.8f) / 5.f));
				// shear (eddy lines beside fast water), Ihmsen et al.'s trapped air: |curl| in 1/s
				const float sh = std::min(1.f, std::max(0.f, (std::fabs(curl) - 1.f) / 3.f));
				// all of it weighted by the water's energy (Ihmsen et al.'s kinetic energy potential): slow water doesn't take
				// in air, however thin; the fastest of the cell and its wet neighbours, so a jump's foot counts the jet that hits it
				const float en = std::min(1.f, std::max(0.f, (std::max(vmax, sp) - 0.4f) / 1.2f));
				const float make = en * en * (3.f - 2.f * en) *
						(0.35f * tear * tear * (3.f - 2.f * tear) + 1.2f * std::max(0.f, -div - 0.25f) + 0.5f * std::min(1.f, std::max(0.f, (froude - 1.2f) / 1.5f)) + 0.6f * sh * sh * (3.f - 2.f * sh));
				float foam = std::min(1.f, F / foam_layer(H));
				foam = (foam + dt * make * (1.f - foam)) / (1.f + dt * p.foam_decay);
				F = foam * foam_layer(H);
			} else U = V = F = 0.f;
			if (p_mix < 1.f) {
				H = (1.f - p_mix) * h0[i] + p_mix * H;
				U = (1.f - p_mix) * hu0[i] + p_mix * U;
				V = (1.f - p_mix) * hv0[i] + p_mix * V;
				F = (1.f - p_mix) * hf0[i] + p_mix * F;
				if (G.keep[i] >= 0.f && H > G.keep[i]) { // outlet
					drained += (double)(H - G.keep[i]) * dx * dx;
					const float r = G.keep[i] / H;
					H = G.keep[i];
					U *= r;
					V *= r;
					F *= r;
				}
			}
			spill[i] += part * lost * dt * dx;
			spilled += part * lost * dt * dx;
			nh[i] = H;
			nhu[i] = U;
			nhv[i] = V;
			nhf[i] = F;
		}
		h.swap(nh);
		hu.swap(nhu);
		hv.swap(nhv);
		hf.swap(nhf);
		for (int i = G.active; i < G.total; i++) h[i] = hu[i] = hv[i] = hf[i] = 0.f;
	}
};

} // namespace sc
