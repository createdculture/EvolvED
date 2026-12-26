/* EvolvED DSI analog section: oscillators 1/2, mixer, stereo lowpass and VCA for four voices at once.
 * Part of EvolvED DSI by Granular Drift, a fork of Morpho-PE by sd88me. GPL-3.0-or-later.
 *
 * Each vector lane is one voice, so on ARM four voices cost about what one did in scalar VFP code. Written with the compiler's portable
 * vectors (NEON on the Force, SSE on a Mac or PC). The oscillator and filter equations started from mpc_analog.h (MIT, sd88me).
 *
 * Everything about the filter's character is in filt_cal_t, so it can be fitted to recordings without touching the DSP. */
#pragma once
#include <math.h>
#include <stdint.h>
#include <string.h>

typedef float v4f __attribute__((vector_size(16)));
typedef int32_t v4i __attribute__((vector_size(16)));
typedef uint32_t v4u __attribute__((vector_size(16)));
#define V4(x) ((v4f){(x), (x), (x), (x)})

static inline v4f vsel(v4i m, v4f a, v4f b) { return (v4f)((m & (v4i)a) | (~m & (v4i)b)); }
static inline v4f vclamp(v4f x, float a, float b) { x = vsel(x < V4(a), V4(a), x); return vsel(x > V4(b), V4(b), x); }
static inline v4f vabs(v4f x) { return (v4f)((v4i)x & (v4i){0x7fffffff, 0x7fffffff, 0x7fffffff, 0x7fffffff}); }
/* 1/x: NEON has no vector divide on ARMv7, so an estimate and two Newton steps (about 23 bits) */
#if defined(__ARM_NEON) && !defined(__aarch64__)
#include <arm_neon.h>
static inline v4f vrcp(v4f x) {
    float32x4_t a = (float32x4_t)x, e = vrecpeq_f32(a);
    e = vmulq_f32(e, vrecpsq_f32(a, e));
    e = vmulq_f32(e, vrecpsq_f32(a, e));
    return (v4f)e;
}
#else
static inline v4f vrcp(v4f x) { return V4(1.0f) / x; }
#endif
static inline v4f vtanh(v4f x) { x = vclamp(x, -3, 3); v4f q = x * x; return x * (27.0f + q) * vrcp(27.0f + 9.0f * q); }

/* ---- filter calibration ---- */
typedef struct {
    float env_range;       /* semitones of cutoff at Env Amount 99 */
    float k4, k2;          /* feedback at Resonance 100, 4-pole and 2-pole (4-pole self-oscillates from 4) */
    float comp4, comp2;    /* how much of the level lost to resonance is given back (0 = none: the bass thins out) */
    float in_lim;          /* input limiter: level where it starts to round (larger = cleaner) */
    float stage;           /* how hard each stage limits */
    float bias;            /* input asymmetry: even harmonics */
    float mis_cut, mis_res;/* left/right filter spread: semitones, fraction */
    float cut_ofs, cut_scale; /* cutoff knob: semitone offset, semitones a step */
    int chip;              /* 1: the chip's own loop (vchip), 0: Classic (vlpf) */
    float pull;            /* semitones from the calibrated note (where it self-oscillates) up to the pole frequency */
} filt_cal_t;

/* CLASSIC is Morpho-PE's filter, for comparison. CURTIS is this fork's; its numbers are provisional until fitted to recordings
 * of the instrument (docs/CALIBRATION.md says which are measured, reasoned or guessed). */
static const filt_cal_t CAL_CLASSIC = {164, 4.5f, 12, 0.35f, 0.1f, 3.0f, 1.0f, 0, 0, 0, 0, 1, 0, 0};
static const filt_cal_t CAL_CURTIS = {178.6f, 5.05f, 5.05f, 1, 1, 1.45f, 1, 0, 0.18f, 0.015f, 0, 1, 1, 5.06f};

/* ---- four-lane half-band decimator (coefficients from mpc_analog.h) ---- */
typedef struct { v4f z[128]; int p; } vhb_t;
static inline v4f vhb_dec(vhb_t *h, const float *c, int m, v4f x0, v4f x1) {
    int q0 = h->p & 63, q1 = (h->p + 1) & 63;
    h->z[q0] = h->z[q0 + 64] = x0;
    h->z[q1] = h->z[q1 + 64] = x1;
    h->p = (h->p + 2) & 63;
    const v4f *z = h->z + 64 + q1 - (2 * m - 1);
    v4f y = 0.5f * z[0];
    for (int j = 0; j < m; j++) y += c[j] * (z[-2 * j - 1] + z[2 * j + 1]);
    return y;
}

/* ---- oscillators ---- */
static inline v4f vblep(v4f t, v4f dt, v4f idt) {
    v4f a = t * idt, b = (t - 1.0f) * idt;
    v4f lo = a + a - a * a - 1.0f, hi = b * b + b + b + 1.0f;
    return vsel(t < dt, lo, vsel(t > 1.0f - dt, hi, V4(0)));
}
static inline v4f vblamp(v4f t, v4f dt, v4f idt) {
    v4f a = t * idt - 1.0f, b = (t - 1.0f) * idt + 1.0f;
    v4f lo = (-1.0f / 3) * a * a * a * dt, hi = (1.0f / 3) * b * b * b * dt;
    return vsel(t < dt, lo, vsel(t > 1.0f - dt, hi, V4(0)));
}
static inline v4f vosc_tri(v4f ph, v4f inc, v4f idt) {
    v4f t2 = ph + 0.5f;
    t2 = vsel(t2 >= V4(1), t2 - 1.0f, t2);
    v4f tri = vsel(ph < V4(0.5f), 4.0f * ph - 1.0f, 3.0f - 4.0f * ph);
    return tri + 4.0f * (vblamp(ph, inc, idt) - vblamp(t2, inc, idt));
}
/* A digitally clocked ramp: straight, no wander of its own (Osc Slop adds that). shape 0 saw, 1 triangle, 2 saw-triangle, 3 pulse. */
static inline v4f vosc(int shape, v4f ph, v4f inc, v4f idt, v4f duty, v4i pulse_on) {
    switch (shape) {
    case 0: return 2.0f * ph - 1.0f - vblep(ph, inc, idt);
    case 1: return vosc_tri(ph, inc, idt);
    case 2: return 0.5f * (2.0f * ph - 1.0f - vblep(ph, inc, idt) + vosc_tri(ph, inc, idt));
    default: {
        v4i hi = ph < duty;
        v4f x = vsel(hi, V4(1), V4(-1)) + vblep(ph, inc, idt);
        v4f t3 = ph - duty;
        t3 = vsel(hi, t3 + 1.0f, t3);
        x -= vblep(t3, inc, idt);
        return vsel(pulse_on, x - (2.0f * duty - 1.0f), V4(0));
    }
    }
}
static inline v4f vnaive(int shape, v4f ph, v4f duty, v4i pulse_on) {
    v4f saw = 2.0f * ph - 1.0f, tri = vsel(ph < V4(0.5f), 4.0f * ph - 1.0f, 3.0f - 4.0f * ph);
    switch (shape) {
    case 0: return saw;
    case 1: return tri;
    case 2: return 0.5f * (saw + tri);
    default: return vsel(pulse_on, vsel(ph < duty, V4(1), V4(-1)) - (2.0f * duty - 1.0f), V4(0));
    }
}

/* ---- the lowpass: four current-limited stages with zero-delay feedback ---- */
typedef struct { v4f st[4], nl[4]; } vlpf_t;
/* il: 1 / input limit */
static inline v4f vlpf(vlpf_t *f, v4f G0, v4f k, int ns, float comp, float lim, float ilim, float stage, float bias, v4f in) {
    v4f Gs[4], a = V4(1), b = V4(0);
    for (int j = 0; j < ns; j++) {
        v4f n = f->nl[j], ng = n * G0;
        Gs[j] = G0 * (1.0f - n) * (1.0f + ng * (1.0f + ng));
        b = Gs[j] * b + (1.0f - Gs[j]) * f->st[j];
        a *= Gs[j];
    }
    v4f u = (in * (1.0f + comp * k) - k * b) * vrcp(1.0f + k * a) * ilim;
    v4f x = lim * (vtanh(u + bias) - bias * (1.0f - bias * bias * (1.0f / 3)));
    for (int j = 0; j < ns; j++) {
        v4f vv = (x - f->st[j]) * Gs[j], yy = vv + f->st[j];
        f->st[j] = yy + vv;
        v4f d = (x - yy) * 0.5f;
        v4f q = d * d * stage;
        f->nl[j] = q * vrcp(3.0f + q);
        x = yy;
    }
    return x;
}

/* The voice chip's filter as its circuit works (Bluebox's reading of the CEM3396/3397 and the Evolver's board, docs/CALIBRATION.md):
 * the resonance pair amplifies output MINUS input, so the bass keeps its level at any resonance; the pair and every cell are bare
 * differential pairs that saturate at the same small voltage (lim, 2 kT/q). In 2-pole mode the same loop runs round two cells: the corner
 * rises with resonance, the peak stays small, and it cannot oscillate. */
static inline v4f vchip(vlpf_t *f, v4f G0, v4f k, int ns, float lim, float ilim, v4f in) {
    v4f Gs[4], a = V4(1), b = V4(0);
    for (int j = 0; j < ns; j++) {
        v4f n = f->nl[j], ng = n * G0;
        Gs[j] = G0 * (1.0f - n) * (1.0f + ng * (1.0f + ng));
        b = Gs[j] * b + (1.0f - Gs[j]) * f->st[j];
        a *= Gs[j];
    }
    /* output predicted without delay, then the feedback pair's saturation applied to it */
    v4f y = (a * in * (1.0f + k) + b) * vrcp(1.0f + k * a);
    v4f x = in - k * lim * vtanh((y - in) * ilim);
    for (int j = 0; j < ns; j++) {
        v4f vv = (x - f->st[j]) * Gs[j], yy = vv + f->st[j];
        f->st[j] = yy + vv;
        v4f d = (x - yy) * ilim, q = d * d;
        f->nl[j] = q * vrcp(3.0f + q);      /* 1 - tanh(d)/d */
        x = yy;
    }
    return x;
}

/* What follows the filter: the VCA is clean, and a hot voice meets the full scale of the converter that takes it back into the DSP (the
 * panel's clip light). 1.075 filter units, where one oscillator is 0.5 either way; the last fifth is rounded off to keep aliasing down. */
static inline v4f vadc(v4f x) {
    const float on = 0.875f, h = 0.2f;
    v4f a = vabs(x), d = vclamp(a - on, 0, 2 * h);
    v4f y = vsel(a > V4(on), on + d - d * d * (1 / (4 * h)), a);
    return vsel(x < V4(0), -y, y);
}

/* the state of four voices' analog sections */
typedef struct {
    v4f ph[2], sync_corr, bpre[2];
    vlpf_t f[2];
    vhb_t dec[2][2];
    v4u rng;
    int mode;
} vgroup_t;
