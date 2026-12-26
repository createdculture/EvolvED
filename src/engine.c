/* Morpho-PE: a four-voice instrument modelled on the DSI Poly Evolver's voice (manual v1.4 and the DSP 3.5 firmware tables).
 * The program is the instrument's own 192 bytes (128 parameters + 4 x 16 sequencer steps), so its SysEx dumps load as they are.
 *
 * One voice = two analog-style channels (Osc 1 + Osc 3 left, Osc 2 + Osc 4 right) into a 2/4-pole lowpass and a VCA per channel,
 * then the DSP side: output pan, tuned feedback, 4-pole highpass, distortion with noise gate, a three-tap delay and the output hack.
 * Modulation (3 envelopes, 4 LFOs, 4 mod slots, fixed controller routes, 4 x 16 sequencer) is computed every CTL samples. */
#include <dirent.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <sys/stat.h>
#include "engine.h"
#include "mpc_analog.h"
#include "curtis.h"
#include "patch_tab.h"
#include "curves.h"
#include "syx.h"
#include "waves.h"
#include "presets.h"

#define FS 44100.0f
#define MAXV 8
#ifndef PE_DEFAULT_OS
#define PE_DEFAULT_OS 2     /* analog section oversampling at start-up; the Quality parameter changes it */
#endif
#define CTL 8
#define DT (CTL / FS)
#define DLEN 65536           /* delay memory per voice: > 1 s at 44.1 kHz */
#define FBLEN 4096           /* tuned feedback line per channel: C0 = 2697 samples */
#define MAXBANKS 48
#define PATHLEN 512

static const char *const DEST_NAMES[76] = {"Off", "Osc1 Freq", "Osc2 Freq", "Osc3 Freq", "Osc4 Freq", "OscAll Freq", "Osc1 Level",
    "Osc2 Level", "Osc3 Level", "Osc4 Level", "OscAll Lev", "Noise Level", "ExtIn Level", "Osc1 PW", "Osc2 PW", "OscAll PW",
    "FM 4>3", "FM 3>4", "RM 4>3", "RM 3>4", "Lowpass", "LP Split", "Resonance", "Highpass", "VCA Level", "Output Pan",
    "FBack Freq", "FBack Amt", "Delay1 Time", "Delay2 Time", "Delay3 Time", "DlyAll Time", "Delay1 Amt", "Delay2 Amt",
    "Delay3 Amt", "DlyAll Amt", "Delay FB1", "Delay FB2", "LFO1 Freq", "LFO2 Freq", "LFO3 Freq", "LFO4 Freq", "LFOAll Freq",
    "LFO1 Amt", "LFO2 Amt", "LFO3 Amt", "LFO4 Amt", "LFOAll Amt", "Env1 Amt", "Env2 Amt", "Env3 Amt", "EnvAll Amt",
    "Env1 Attack", "Env2 Attack", "Env3 Attack", "EnvAll Att", "Env1 Decay", "Env2 Decay", "Env3 Decay", "EnvAll Dec",
    "Env1 Rel", "Env2 Rel", "Env3 Rel", "EnvAll Rel", "Left LP", "Right LP", "Left Res", "Right Res", "Distortion",
    "Seq Clock", "MIDI Note", "MIDI Vel", "MIDI ModWh", "MIDI Press", "MIDI Breath", "MIDI Foot"};
static const char *const SRC_NAMES[25] = {"Off", "Seq 1", "Seq 2", "Seq 3", "Seq 4", "LFO 1", "LFO 2", "LFO 3", "LFO 4",
    "Filter Env", "VCA Env", "Env 3", "ExtIn Peak", "ExtIn EnvF", "Pitch Bend", "Mod Wheel", "Pressure", "Breath", "Foot",
    "Velocity", "Key Number", "Expression", "Noise", "Osc 3", "Osc 4"};
static const char *const SYNC_NAMES[16] = {"32 Steps", "16 Steps", "8 Steps", "4 Steps", "2 Steps", "1 Step", "1/2 Step",
    "1/4 Step", "1/8 Step", "1/16 Step", "6 Steps", "3 Steps", "1.5 Steps", "2/3 Step", "1/3 Step", "1/6 Step"};
static const float SYNC_STEPS[16] = {32, 16, 8, 4, 2, 1, 0.5f, 0.25f, 0.125f, 0.0625f, 6, 3, 1.5f, 2.0f / 3, 1.0f / 3, 1.0f / 6};
/* Steps per beat for each clock divide, and the swing (fraction of a step the odd steps are delayed by). */
static const float DIV_MULT[13] = {0.5f, 1, 2, 2, 2, 3, 4, 4, 4, 6, 8, 12, 24};
static const float DIV_SWING[13] = {0, 0, 0, 1.0f / 6, 1.0f / 3, 0, 0, 1.0f / 6, 1.0f / 3, 0, 0, 0, 0};
/* Modulation depth: destination steps reached by a source of full scale (an LFO at amount 100: 25 600 accumulator units, see
 * docs/FIRMWARE.md section 6). Read from the way the DSP consumes each accumulator: pitch 512 units a semitone, level, FM and RM
 * parameters 326 a step, pulse width 331 a step with the accumulator doubled, LFO frequency and amount 256 a step, envelope rates
 * 512, feedback frequency 512, highpass 512 (50), delay time 512 (50, a positive amount shortens it), delay and VCA level, delay feedback 1
 * and VCA envelope amount 326 (78.5), delay feedback 2 and resonance 256 (100), pan about 4.7 positions. Distortion adds the accumulator / 8 to the firmware's gain x 16 (25 600 units). Filter frequency (20, 64, 65) is an estimate: the cutoff CV is computed as 256 units a semitone and the accumulator enters at 0.563, which gives 56, but the calibration tables the voice CPU fills in were not available to check it. Split and the sequencer destinations are not traced yet
 * and keep the destination's full range. */
static const float DR[69] = {0, 50, 50, 50, 50, 50, 78.5, 78.5, 78.5, 78.5, 78.5, 78.5, 78.5, 155, 155, 155, 78.5, 78.5, 78.5, 78.5,
    100.5f, 178.6f, 100, 50, 78.5, 4.7, 50, 100, 50, 50, 50, 50, 78.5, 78.5, 78.5, 78.5, 78.5, 100, 100, 100,
    100, 100, 100, 100, 100, 100, 100, 100, 99, 78.5, 99, 99, 50, 50, 50, 50, 50, 50, 50, 50,
    50, 50, 50, 50, 178.6f, 178.6f, 100, 100, 25600};

enum { ST_IDLE, ST_DELAY, ST_ATT, ST_DEC, ST_SUS, ST_REL };
typedef struct { int st; float lvl, x, t; } env_t;
typedef struct { float ph, out, hold; } lfo_t;
typedef struct { int pos[4], running, gate, once, steps_done; float phase, gate_t, cur[4]; } seq_t;

typedef struct {
    int note, vel, gated, sounding;
    unsigned age;
    float key[4], tgt;            /* per oscillator key pitch (glides), the note it glides to */
    float ph[4], o3, o4, nz;      /* oscillator phases, last digital outputs, noise sample */
    float slop[4], slopv[4];
    env_t env[3];
    lfo_t lfo[4];
    seq_t seq;
    float d[69], dprev[69];       /* modulation sums this tick, last tick */
    float src[25];
    /* control results */
    float inc[4], lvl[4], duty[2], fm43, fm34, rm43, rm34, noise;
    float cut[2], cut_prev[2], res[2], vca, vca_prev, panl[2], panr[2], fblen, fblvl, fb2, fb1;
    int shape[2], wave[2], hpv, distv, hack;
    float dlen[3], damt[3];
    /* audio state */
    float fbuf[2][FBLEN], fbo[2], hpz[2][2][2], hpc[2][5], gate_peak, gate_fade, gate_g0, gain_gate, distg, distcomp, dfb;
    int gate_state, gate_hold;
    int fpos, dpos, hp_cur;
    float *dly;
    uint32_t rng;
} voice_t;

typedef struct { char name[40]; char path[PATHLEN]; int bank; } bankref_t;

typedef struct {
    uint8_t patch[NPATCH];
    char name[17];
    voice_t v[MAXV];
    int nv, os;                   /* voices; analog section oversampling 1, 2 or 4 */
    unsigned age;
    struct { int note, vel; } held[16];
    int nheld, pedal, deferred[128];
    int last_note, rr;
    float bend, wheel, press, breath, foot, expr, cc_vol, bright;      /* smoothed controllers */
    float sm_cut, sm_res, sm_dist, sm_vol, sm_am, sm_fb; int sm_init;   /* the panel knobs, smoothed (the integer steps would zipper) */
    float t_wheel, t_press, t_breath, t_foot, t_expr, t_bright;
    float host_bpm;
    int seq_run, clock_src, transport;
    float waves[PE_NWAVES][PE_WLEN];
    int fmodel, env_depth, fdrive, ftune;  /* filter: 0 Curtis / 1 Classic; envelope range in semitones; drive 0..100 */
    filt_cal_t cal;
    vgroup_t grp[(MAXV + 3) / 4];
    int trim;                      /* output trim: 0..30 = -12..+18 dB */
    int rom_waves;                 /* the 95 ROM waves came from the user's VS ROM images */
    char wave_name[PE_NWAVES][13]; /* what the wave dial shows after the number */
    uint8_t wave_from_file[PE_NWAVES];   /* slots a file replaced (the status counts each slot once) */
    bankref_t banks[MAXBANKS];
    int nbanks, cur_bank, cur_prog, browse_bank, browse_page, browse_valid;
    uint8_t bankdata[128][NPATCH];
    char banknames[128][17];
    char browsenames[128][17];     /* the program names of the browsed bank (the Banks page) */
    char dir[PATHLEN];
    int display_rev;
    uint32_t rng;
} pe_t;

static float G_TAB[3][4096];      /* for the analog section at 1x, 2x and 4x oversampling */
        /* ladder G = g/(1+g), g = tan(pi f / fs), at 1/16 semitone from C0 - 48 semitones */
static float HB_A[8], HB_B[16];   /* half-band decimators 4x -> 2x and 2x -> 1x: the coefficients of the odd taps */
static float ENV_S[441], ENV_T[441];   /* envelope ramp time and decay time constant at quarter steps of 0..110 */
static float LFO_HZ[151];

/* ---------------- helpers ---------------- */
static float clampf(float x, float a, float b) { return x < a ? a : x > b ? b : x; }
static int clampi(int x, int a, int b) { return x < a ? a : x > b ? b : x; }
static float rnd(uint32_t *s) { *s = *s * 1664525u + 1013904223u; return (float)(int32_t)*s * (1.0f / 2147483648.0f); }
static int P(const pe_t *s, int i) { return s->patch[i]; }
static float s99(const pe_t *s, int i) { return (float)s->patch[i] - 99; }

/* The amount curves of the DSP, as a fraction of 25 600 accumulator units: an LFO amount 0-100 (gentle below 16, then 256 a step) and
 * a -99..+99 amount (256 a step to +-72, then 512, reaching 32 767 at 99, i.e. 1.28). */
static float amt_lfo(float a) {
    static const short lo[16] = {0, 50, 100, 150, 200, 300, 400, 600, 800, 1100, 1500, 1900, 2300, 2800, 3300, 3700};
    if (a >= 16) return a * (256.0f / 25600);
    int i = (int)a;
    float f = a - i;
    return (lo[i] + f * ((i < 15 ? lo[i + 1] : 4096) - lo[i])) * (1.0f / 25600);
}
static float amt_s99(float a) {
    float m = fabsf(a), v = m <= 72 ? m * 256 : fminf(18432 + (m - 72) * 512, 32767);
    return (a < 0 ? -v : v) * (1.0f / 25600);
}

/* A 0..100 setting through the same two-slope table (envelope sustains, resonance, velocity amounts): 72 is 0.5625, 100 is 1. Read off the
 * control voltages of the instrument's own firmware (docs/CALIBRATION.md). */
static float two_slope(float a) { return (a <= 72 ? fmaxf(a, 0) : 72 + (fminf(a, 100) - 72) * 2) * (1.0f / 128); }

/* The voice chip's oscillator balance: the level knob moves a control voltage in a straight line, and the chip answers with this S-curve
 * (half level at 58.7, full from about 80, all but off below 30). */
static float osc_level(float a) { return 1 / (1 + expf(-0.1985f * (a - 58.7f))); }

/* The voice chip's VCA against its control voltage (x = 1: 5 V): nothing below 0.3 V, straight, full from about 4.5 V. */
static float vca_law(float x) {
    float t = (5 * x - 0.30f) * (1 / 4.2f);
    if (t <= -0.013f) return 0;
    if (t < 0.013f) return (t + 0.013f) * (t + 0.013f) * (1 / 0.052f);
    if (t < 0.7f) return t;
    float t2 = t * t, t4 = t2 * t2, t8 = t4 * t4;
    return t / sqrtf(sqrtf(sqrtf(sqrtf(1 + t8 * t8))));
}

static void init_tables(void) {
    static int done;
    if (done) return;
    for (int i = 0; i < 4096; i++) {
        float f = pe_lpf_hz(i / 16.0f - 48);
        if (f > 0.45f * FS) f = 0.45f * FS;
        for (int q = 0; q < 3; q++) { float gq = tanf(3.14159265f * f / (FS * (1 << q))); G_TAB[q][i] = gq / (1 + gq); }
    }
    ma_hb_design_standard(HB_A, HB_B);
    for (int i = 0; i <= 440; i++) { ENV_S[i] = pe_env_seconds(i * 0.25f); ENV_T[i] = pe_env_tau_seconds(i * 0.25f); }
    for (int i = 0; i <= 150; i++) LFO_HZ[i] = pe_lfo_hz(i);
    done = 1;
}
static float lpf_G(int q, float semis) {
    const float *T = G_TAB[q];
    float x = (semis + 48) * 16;
    if (x <= 0) return T[0];
    if (x >= 4094) return T[4094];
    int i = (int)x;
    return T[i] + (x - i) * (T[i + 1] - T[i]);
}

static float env_s(float v) { return ENV_S[clampi((int)(v * 4 + 0.5f), 0, 440)]; }
static float env_tau(float v) { return ENV_T[clampi((int)(v * 4 + 0.5f), 0, 440)]; }

static float steps_per_sec(const pe_t *s) {
    float bpm = (s->clock_src && s->host_bpm > 0) ? s->host_bpm : (float)P(s, P_TEMPO);
    return clampf(bpm, 30, 250) / 60.0f * DIV_MULT[clampi(P(s, P_CLOCK_DIV), 0, 12)];
}

/* ---------------- program handling ---------------- */
static void patch_init(uint8_t *p, char *name) {
    for (int i = 0; i < NPATCH; i++) p[i] = (uint8_t)PTAB[i].def;
    if (name) strcpy(name, "Basic Program");
}
static void patch_clamp(uint8_t *p) {
    for (int i = 0; i < NPATCH; i++) if (p[i] > PTAB[i].max) p[i] = (uint8_t)PTAB[i].max;
    if (p[P_TEMPO] < 30) p[P_TEMPO] = 30;
}

/* ---------------- banks: the built-in presets plus programs found in .syx files ---------------- */
typedef struct { uint8_t (*data)[NPATCH]; char (*names)[17]; int want_bank, found, any_bank[4]; } loadctx_t;
static void load_cb(void *c, int cmd, const uint8_t *b, int n) {
    loadctx_t *x = c;
    if (cmd == SYX_PROGRAM && n >= 2 + 200) {
        int bank = b[0] & 3, num = b[1] & 0x7F;
        x->any_bank[bank] = 1;
        if (bank != x->want_bank || !x->data) return;
        uint8_t tmp[NPATCH];
        if (syx_unpack(b + 2, n - 2, tmp, NPATCH) < NPATCH) return;
        memcpy(x->data[num], tmp, NPATCH);
        patch_clamp(x->data[num]);
        x->found++;
    } else if (cmd == SYX_EDIT && n >= 200) {
        x->any_bank[0] = 1;
        if (x->want_bank != 0 || !x->data) return;
        uint8_t tmp[NPATCH];
        if (syx_unpack(b, n, tmp, NPATCH) < NPATCH) return;
        for (int k = 0; k < 128; k++)
            if (!x->names[k][0] || !strcmp(x->names[k], "-")) { memcpy(x->data[k], tmp, NPATCH); patch_clamp(x->data[k]); strcpy(x->names[k], "Edit Buffer"); x->found++; break; }
    } else if (cmd == SYX_NAME && n >= 18) {
        int bank = b[0] & 3, num = b[1] & 0x7F;
        if (bank != x->want_bank || !x->names) return;
        for (int i = 0; i < 16; i++) x->names[num][i] = (char)((b[2 + i] >= 32 && b[2 + i] < 127) ? b[2 + i] : ' ');
        x->names[num][16] = 0;
        for (int i = 15; i >= 0 && x->names[num][i] == ' '; i--) x->names[num][i] = 0;
    }
}
static uint8_t *read_file(const char *path, size_t *len) {
    FILE *f = fopen(path, "rb");
    if (!f) return NULL;
    fseek(f, 0, SEEK_END);
    long n = ftell(f);
    fseek(f, 0, SEEK_SET);
    if (n <= 0 || n > (8 << 20)) { fclose(f); return NULL; }
    uint8_t *b = malloc((size_t)n);
    if (b && fread(b, 1, (size_t)n, f) != (size_t)n) { free(b); b = NULL; }
    fclose(f);
    *len = (size_t)n;
    return b;
}
typedef struct { pe_t *s; } wavectx_t;
static void wave_cb(void *c, int cmd, const uint8_t *b, int n) {
    pe_t *s = ((wavectx_t *)c)->s;
    float w[PE_WLEN];
    if (cmd != SYX_WAVE) return;
    int slot = waves_from_dump(b, n, w);
    if (slot >= 0) { memcpy(s->waves[slot], w, sizeof w); s->wave_from_file[slot] = 1; }
}
static int cmpstr(const void *a, const void *b) { return strcasecmp(*(char *const *)a, *(char *const *)b); }
static void scan_dir(pe_t *s, const char *dir) {
    DIR *d = opendir(dir);
    if (!d) return;
    char *names[256];
    int n = 0;
    struct dirent *e;
    while ((e = readdir(d)) && n < 256) {
        size_t l = strlen(e->d_name);
        if (l > 4 && (!strcasecmp(e->d_name + l - 4, ".syx") || !strcasecmp(e->d_name + l - 4, ".wav") ||
                      !strcasecmp(e->d_name + l - 4, ".bin") || !strcasecmp(e->d_name + l - 4, ".rom"))) names[n++] = strdup(e->d_name);
    }
    closedir(d);
    qsort(names, (size_t)n, sizeof names[0], cmpstr);
    uint8_t *rom[8];                     /* Prophet VS program ROM images, paired up after the scan */
    size_t romlen[8];
    int nrom = 0;
    for (int i = 0; i < n; i++) {
        char path[PATHLEN];
        snprintf(path, sizeof path, "%s/%s", dir, names[i]);
        size_t len;
        uint8_t *buf = read_file(path, &len);
        size_t nl = strlen(names[i]);
        if (buf && (!strcasecmp(names[i] + nl - 4, ".bin") || !strcasecmp(names[i] + nl - 4, ".rom"))) {
            if ((len == 16384 || len == 32768 || len == 65536) && nrom < 8) { rom[nrom] = buf; romlen[nrom++] = len; }
            else free(buf);
            buf = NULL;
        }
        float one[PE_WLEN];
        if (buf && !strcasecmp(names[i] + nl - 4, ".wav") && waves_from_single(buf, len, one)) {
            /* one wave per file: "097-Name.wav" goes to slot 97, a file without a number to the next free user slot (97-128) */
            char *q = names[i];
            int slot = 0;
            while (*q >= '0' && *q <= '9' && slot < 1000) slot = slot * 10 + (*q++ - '0');
            const int sep = *q == '-' || *q == '_' || *q == ' ' || *q == '.';
            if (q == names[i] || !sep || slot < 1 || slot > PE_NWAVES) {
                q = names[i];
                for (slot = 97; slot <= PE_NWAVES && s->wave_from_file[slot - 1]; slot++) ;
            }
            while (*q == '-' || *q == '_' || *q == ' ') q++;
            if (slot <= PE_NWAVES && !(slot <= 95 && s->rom_waves)) {
                memcpy(s->waves[slot - 1], one, sizeof one);
                s->wave_from_file[slot - 1] = 1;
                int l = (int)(names[i] + nl - 4 - q);
                snprintf(s->wave_name[slot - 1], sizeof s->wave_name[0], "%.*s", l > 0 ? l : 0, q);
            }
            free(buf);
            buf = NULL;
        }
        if (buf && !strcasecmp(names[i] + nl - 4, ".wav") && s->rom_waves) { free(buf); buf = NULL; }   /* the ROM's own waves win */
        if (buf && !strcasecmp(names[i] + nl - 4, ".wav")) {
            /* single-cycle waves of a Prophet VS recording (the Morphagene collection, 104 cycles): cycles 0-86 are the 95 ROM waves in
             * order with some left out, so each goes to its own slot (docs/FIRMWARE.md section 14); cycle 91 is wave 2 and the others
             * (repeats and waves that are not in the ROM) are not used. Slots the recording leaves out keep their stand-ins; the user
             * waves 97-128 are left alone. */
            float (*tmp)[PE_WLEN] = malloc(sizeof(float) * 128 * PE_WLEN);
            int got = tmp ? waves_from_wav(buf, len, tmp, 128) : 0;
            for (int k = 0; k < got && k < 87; k++) {
                int slot = k + (k <= 10 ? 3 : k <= 19 ? 4 : k == 20 ? 5 : k <= 47 ? 6 : 7);
                memcpy(s->waves[slot], tmp[k], sizeof tmp[k]);
                s->wave_from_file[slot] = 1;
            }
            if (got > 91) { memcpy(s->waves[1], tmp[91], sizeof tmp[91]); s->wave_from_file[1] = 1; }
            free(tmp);
            free(buf);
            buf = NULL;
        }
        if (buf) {
            for (size_t p = 0; p + 4 < len; p++)   /* Prophet VS RAM wave dumps: its 32 user waves become waves 97-128 */
                if (buf[p] == 0xF0 && buf[p + 1] == 0x01 && buf[p + 2] == 0x0A && buf[p + 3] == 0x7F) {
                    float (*vs)[PE_WLEN] = malloc(sizeof(float) * 32 * PE_WLEN);
                    if (vs && waves_from_vs_dump(buf + p, len - p, vs) == 32) { memcpy(s->waves[96], vs, sizeof(float) * 32 * PE_WLEN); memset(s->wave_from_file + 96, 1, 32); }
                    free(vs);
                }
            wavectx_t wc = {s};
            syx_each(buf, len, wave_cb, &wc);
            loadctx_t lc = {0};
            lc.want_bank = -1;
            syx_each(buf, len, load_cb, &lc);
            int nb = lc.any_bank[0] + lc.any_bank[1] + lc.any_bank[2] + lc.any_bank[3];
            for (int b = 0; b < 4 && s->nbanks < MAXBANKS; b++) {
                if (!lc.any_bank[b]) continue;
                bankref_t *r = &s->banks[s->nbanks++];
                char base[40];
                snprintf(base, sizeof base, "%s", names[i]);
                char *dot = strrchr(base, '.');
                if (dot) *dot = 0;
                if (nb > 1) snprintf(r->name, sizeof r->name, "%.30s B%c", base, (char)('1' + b));
                else snprintf(r->name, sizeof r->name, "%.38s", base);
                snprintf(r->path, sizeof r->path, "%s", path);
                r->bank = b;
            }
            free(buf);
        }
        free(names[i]);
    }
    /* the VS's 95 ROM waves from its program ROM: a high/low chip pair in either order, or one interleaved image (slots 1-95) */
    float (*vw)[PE_WLEN] = nrom ? malloc(sizeof(float) * 95 * PE_WLEN) : NULL;
    for (int a = 0; vw && a < nrom && !s->rom_waves; a++)
        for (int b = a; b < nrom && !s->rom_waves; b++)
            if (waves_from_vs_rom(rom[a], romlen[a], a == b ? NULL : rom[b], romlen[b], vw) == 95) {
                memcpy(s->waves[0], vw, sizeof(float) * 95 * PE_WLEN);
                s->rom_waves = 1;
                memset(s->wave_from_file, 1, 95);
                memset(s->wave_name, 0, sizeof s->wave_name[0] * 95);
            }
    free(vw);
    for (int a = 0; a < nrom; a++) free(rom[a]);
}
static void load_bank(pe_t *s, int bi) {
    bi = clampi(bi, 0, s->nbanks - 1);
    for (int k = 0; k < 128; k++) { patch_init(s->bankdata[k], NULL); strcpy(s->banknames[k], "-"); }
    if (bi == 0) {
        for (int k = 0; k < presets_count() && k < 128; k++) {
            patch_init(s->bankdata[k], NULL);
            presets_apply(k, s->bankdata[k], s->banknames[k]);
        }
    } else {
        size_t len;
        uint8_t *buf = read_file(s->banks[bi].path, &len);
        if (buf) {
            for (int k = 0; k < 128; k++) s->banknames[k][0] = 0;
            loadctx_t lc = {s->bankdata, s->banknames, s->banks[bi].bank, 0, {0}};
            syx_each(buf, len, load_cb, &lc);
            for (int k = 0; k < 128; k++) if (!s->banknames[k][0]) snprintf(s->banknames[k], 17, "Prog %d", k + 1);
            free(buf);
        }
    }
    s->cur_bank = bi;
    s->browse_bank = bi;
    s->browse_valid = 0;
    s->browse_page = 0;
}
#define BANK_SLOTS 22
#define PROG_SLOTS 42
#define PROG_PAGES ((128 + PROG_SLOTS - 1) / PROG_SLOTS)
/* the names of the browsed bank's programs: the loaded bank's own, the factory list, or read from the bank's file */
static void browse_names(pe_t *s) {
    if (s->browse_valid) return;
    int bi = clampi(s->browse_bank, 0, s->nbanks - 1);
    if (bi == s->cur_bank) memcpy(s->browsenames, s->banknames, sizeof s->browsenames);
    else if (bi == 0) {
        uint8_t tmp[NPATCH];
        for (int k = 0; k < 128; k++) {
            s->browsenames[k][0] = 0;
            if (k < presets_count()) { patch_init(tmp, NULL); presets_apply(k, tmp, s->browsenames[k]); }
            else strcpy(s->browsenames[k], "-");
        }
    } else {
        for (int k = 0; k < 128; k++) s->browsenames[k][0] = 0;
        size_t len;
        uint8_t *buf = read_file(s->banks[bi].path, &len);
        uint8_t (*data)[NPATCH] = buf ? malloc((size_t)128 * NPATCH) : NULL;
        if (data) {
            loadctx_t lc = {data, s->browsenames, s->banks[bi].bank, 0, {0}};
            syx_each(buf, len, load_cb, &lc);
        }
        free(data);
        free(buf);
        for (int k = 0; k < 128; k++) if (!s->browsenames[k][0]) snprintf(s->browsenames[k], 17, "Prog %d", k + 1);
    }
    s->browse_valid = 1;
}
static void browse_set(pe_t *s, int bank, int page) {
    bank = clampi(bank, 0, s->nbanks - 1);
    if (bank != s->browse_bank) s->browse_valid = 0;
    s->browse_bank = bank;
    s->browse_page = clampi(page, 0, PROG_PAGES - 1);
    s->display_rev++;
}
static void select_program(pe_t *s, int p) {
    s->cur_prog = clampi(p, 0, 127);
    if (s->browse_bank != s->cur_bank) { s->browse_bank = s->cur_bank; s->browse_valid = 0; }
    s->browse_page = s->cur_prog / PROG_SLOTS;
    memcpy(s->patch, s->bankdata[s->cur_prog], NPATCH);
    snprintf(s->name, sizeof s->name, "%s", s->banknames[s->cur_prog]);
    s->sm_init = 0;      /* a new program starts at its own settings, without the knobs' glide */
    s->display_rev++;
}

/* ---------------- envelopes and LFOs ---------------- */
/* 1 - exp(-x), cheap: exact enough for the small per-tick steps of these envelopes */
static float one_minus_exp(float x) { return x < 0.05f ? x * (1 - 0.5f * x) : 1 - expf(-x); }
static void env_gate(env_t *e, int on, float delay_s, int lin) {
    if (on) {   /* a retrigger resumes the ramp at the current level (the firmware searches its curve backwards for it) */
        e->st = delay_s > 0 ? ST_DELAY : ST_ATT; e->t = 0;
        e->x = lin ? e->lvl : -logf(1 - e->lvl * (1 - expf(-1.3f))) * (1 / 1.3f);
    }
    else if (e->st != ST_IDLE) e->st = ST_REL;
}
/* The firmware's envelope (docs/FIRMWARE.md section 6): attack is a linear ramp of x (full scale in the attack table's time), the
 * level being x itself (linear shape) or pe_env_curve(x) (exponential shape). Decay and release: linear shape subtracts a fixed
 * slope (full scale in the table's time, release 4x), exponential shape closes a fraction of the distance every tick (decay time
 * constant tau, release 4 tau). rv/dv are the rate values (0..110 plus modulation). */
static float env_tick(env_t *e, float av, float dv, float sus, float rv, int lin, float delay_s) {
    switch (e->st) {
    case ST_DELAY:
        e->t += DT;
        if (e->t >= delay_s) e->st = ST_ATT;
        break;
    case ST_ATT:
        e->x += DT / fmaxf(env_s(av), 1e-4f);
        if (e->x >= 1) { e->x = 1; e->lvl = 1; e->st = ST_DEC; }
        else e->lvl = lin ? e->x : pe_env_curve(e->x);
        break;
    case ST_DEC:
        if (lin) { e->lvl -= DT / fmaxf(env_s(dv), 1e-4f); if (e->lvl <= sus) { e->lvl = sus; e->st = ST_SUS; } }
        else { e->lvl += (sus - e->lvl) * one_minus_exp(DT / fmaxf(env_tau(dv), 1e-4f)); if (fabsf(e->lvl - sus) < 1e-4f) e->st = ST_SUS; }
        break;
    case ST_SUS: e->lvl = sus; break;
    case ST_REL:
        if (lin) e->lvl -= DT / fmaxf(4 * env_s(rv), 1e-4f);
        else e->lvl -= e->lvl * one_minus_exp(DT / fmaxf(4 * env_tau(rv), 1e-4f));
        if (e->lvl <= 1e-4f) { e->lvl = 0; e->x = 0; e->st = ST_IDLE; }
        break;
    default: e->lvl = 0;
    }
    return e->lvl;
}
static float lfo_tick(lfo_t *l, float hz, int shape, uint32_t *rng) {
    l->ph += hz * DT;
    if (l->ph >= 1) { l->ph -= floorf(l->ph); l->hold = rnd(rng); }
    float p = l->ph;
    switch (shape) {
    case 0: l->out = p < 0.5f ? 4 * p - 1 : 3 - 4 * p; break;
    case 1: l->out = 1 - p; break;       /* only the triangle swings both ways: the others run from 0 up */
    case 2: l->out = p; break;
    case 3: l->out = p < 0.5f ? 1 : 0; break;
    default: l->out = 0.5f + 0.5f * l->hold;
    }
    return l->out;
}

/* ---------------- sequencer ---------------- */
static int trig_auto(int t) { return t == 4 || t == 5 || t == 8 || t == 9 || (t >= 10 && t <= 13); }
static int trig_seq_env(int t) { return t == 0 || t == 1 || trig_auto(t); }
static void seq_reset(seq_t *q) { for (int k = 0; k < 4; k++) q->pos[k] = 0; q->phase = 0; q->steps_done = 0; }
static void seq_load(pe_t *s, voice_t *v) {
    seq_t *q = &v->seq;
    for (int k = 0; k < 4; k++) {
        int val = s->patch[NPROG + k * 16 + q->pos[k]];
        if (val <= 100) q->cur[k] = (float)val;
    }
}
/* Advance one step: every track moves on, wrapping at 16 or at a Reset step. Returns 1 if the new step triggers (not a rest). */
static int seq_advance(pe_t *s, voice_t *v) {
    seq_t *q = &v->seq;
    for (int k = 0; k < 4; k++) {
        int p = q->pos[k] + 1;
        if (p >= 16 || s->patch[NPROG + k * 16 + p] == 101) p = 0;
        q->pos[k] = p;
    }
    q->steps_done++;
    seq_load(s, v);
    return s->patch[NPROG + q->pos[0]] != 102;
}
static void voice_trigger(pe_t *s, voice_t *v, int on);
/* Runs this voice's sequencer for one control tick; handles the trigger modes that let it fire the envelopes. */
static void seq_tick(pe_t *s, voice_t *v, float sps, float clockmul) {
    seq_t *q = &v->seq;
    if (!q->running) return;
    int trig = P(s, P_TRIGGER);
    float swing = DIV_SWING[clampi(P(s, P_CLOCK_DIV), 0, 12)];
    float len = 1 + ((q->steps_done & 1) ? -swing : swing);
    q->phase += sps * DT / clockmul / len;
    if (q->gate && (q->gate_t -= DT) <= 0) { q->gate = 0; if (trig_seq_env(trig)) voice_trigger(s, v, 0); }
    if (q->phase < 1) return;
    q->phase -= floorf(q->phase);
    if ((trig == 10 || trig == 11) && q->steps_done >= 15) {   /* play once: stop after the 16th step or a reset of sequence 1 */
        q->running = 0;
        if (q->gate) { q->gate = 0; voice_trigger(s, v, 0); }
        return;
    }
    int fire = seq_advance(s, v);
    if ((trig == 10 || trig == 11) && q->pos[0] == 0) { q->running = 0; if (q->gate) { q->gate = 0; voice_trigger(s, v, 0); } return; }
    if (fire && trig_seq_env(trig)) {
        q->gate = 1;
        q->gate_t = 0.5f / (sps / clockmul);
        voice_trigger(s, v, 1);
    }
}

/* ---------------- voices ---------------- */
static float glide_rate(const pe_t *s, int osc, int legato) {
    static const int gi[4] = {P_OSC1_GLIDE, P_OSC2_GLIDE, P_OSC3_GLIDE, P_OSC4_GLIDE};
    int g = P(s, gi[osc]);
    if (g == 0 || g == 200) return 0;
    if (g > 100) { if (!legato) return 0; g -= 99; }
    return 12.0f / pe_glide_seconds(g);    /* semitones per second */
}
static void voice_trigger(pe_t *s, voice_t *v, int on) {
    float d3 = pe_env_delay_seconds(P(s, P_ENV3_DELAY));
    for (int e = 0; e < 3; e++) env_gate(&v->env[e], on, e == 2 ? d3 : 0, P(s, P_ENV_SHAPE));
    if (on) {
        v->sounding = 1;
        static const int la[4] = {P_LFO1_AMT, P_LFO2_AMT, P_LFO3_AMT, P_LFO4_AMT};
        for (int l = 0; l < 4; l++) if (P(s, la[l]) > 100) { v->lfo[l].ph = 0; v->lfo[l].hold = rnd(&v->rng); }
    }
}
static void voice_note(pe_t *s, voice_t *v, int note, int vel, int legato, int retrig) {
    v->note = note;
    v->vel = vel;
    v->tgt = (float)note;
    for (int o = 0; o < 4; o++) if (!legato && glide_rate(s, o, 0) == 0) v->key[o] = (float)note;
    if (!v->sounding || !legato) for (int o = 0; o < 4; o++) if (glide_rate(s, o, legato) == 0) v->key[o] = (float)note;
    if (!v->sounding) for (int o = 0; o < 4; o++) v->key[o] = (float)note;
    v->gated = 1;
    v->age = ++s->age;
    int trig = P(s, P_TRIGGER);
    seq_t *q = &v->seq;
    if (trig == 3 || trig == 5 || trig == 7 || trig == 9 || trig == 11) { seq_reset(q); seq_load(s, v); }
    if (trig == 4 || trig == 5 || trig == 8 || trig == 9) {
        if (!q->running || trig == 5 || trig == 9) { seq_reset(q); seq_load(s, v); }
        q->running = 1;
    }
    if (trig == 10 || trig == 11) {
        if (!q->running || trig == 11) { seq_reset(q); seq_load(s, v); q->running = 1; q->gate = 1; q->gate_t = 0.5f / steps_per_sec(s); voice_trigger(s, v, 1); }
        return;
    }
    if (trig == 12 || trig == 13) {     /* each key plays one step */
        if (q->steps_done || q->gate) seq_advance(s, v); else seq_load(s, v);
        q->steps_done++;
        q->running = 0;
        voice_trigger(s, v, 1);
        return;
    }
    if (trig == 4 || trig == 5 || trig == 8 || trig == 9) { q->phase = 0; q->gate = 1; q->gate_t = 0.5f / steps_per_sec(s); voice_trigger(s, v, 1); return; }
    if (trig == 1) return;              /* sequencer only */
    if (!legato || retrig || v->env[1].st == ST_IDLE || v->env[1].st == ST_REL) voice_trigger(s, v, 1);
}
static void voice_release(pe_t *s, voice_t *v) {
    v->gated = 0;
    int trig = P(s, P_TRIGGER);
    if (trig == 4 || trig == 5 || trig == 8 || trig == 9) { v->seq.running = 0; v->seq.gate = 0; }
    if (trig == 10 || trig == 11) return;  /* the sequence plays to its end */
    voice_trigger(s, v, 0);
}

static int voices_mode(const pe_t *s) { return P(s, P_KEY_MODE) / 6; }   /* 0 poly 1 mono 2 unison1 3 unison2 */
static int key_pick(const pe_t *s) {
    int pri = (P(s, P_KEY_MODE) % 6) / 2, best = -1;
    for (int i = 0; i < s->nheld; i++) {
        if (best < 0) { best = i; continue; }
        if (pri == 0 && s->held[i].note < s->held[best].note) best = i;
        if (pri == 1 && s->held[i].note > s->held[best].note) best = i;
        if (pri == 2) best = i;
    }
    return best;
}
static void mono_update(pe_t *s, int was_held) {
    int mode = voices_mode(s), n = mode == 1 ? 1 : s->nv, retrig = P(s, P_KEY_MODE) & 1;
    int k = key_pick(s);
    for (int i = 0; i < n; i++) {
        voice_t *v = &s->v[i];
        if (k < 0) { if (v->gated) voice_release(s, v); continue; }
        int note = s->held[k].note;
        if (v->gated && v->note == note) continue;
        voice_note(s, v, note, s->held[k].vel, was_held && v->gated, retrig);
    }
}
static void note_on(pe_t *s, int note, int vel) {
    if (P(s, P_KEY_XPOSE) == 0) return;    /* keyboard off */
    s->last_note = note;
    s->deferred[note & 127] = 0;
    int was = s->nheld;
    for (int i = 0; i < s->nheld; i++) if (s->held[i].note == note) { memmove(&s->held[i], &s->held[i + 1], sizeof s->held[0] * (size_t)(--s->nheld - i)); break; }
    if (s->nheld < 16) { s->held[s->nheld].note = note; s->held[s->nheld].vel = vel; s->nheld++; }
    if (voices_mode(s) != 0) { mono_update(s, was > 0); return; }
    voice_t *best = NULL;
    for (int i = 0; i < s->nv; i++) {             /* circular: the next voice not playing, else the oldest */
        voice_t *v = &s->v[(s->rr + i) % s->nv];
        if (!v->gated && v->env[1].st == ST_IDLE) { best = v; s->rr = (int)(v - s->v) + 1; break; }
    }
    if (!best) for (int i = 0; i < s->nv; i++) { voice_t *v = &s->v[(s->rr + i) % s->nv]; if (!v->gated) { best = v; s->rr = (int)(v - s->v) + 1; break; } }
    if (!best) { best = &s->v[0]; for (int i = 1; i < s->nv; i++) if (s->v[i].age < best->age) best = &s->v[i]; }
    voice_note(s, best, note, vel, 0, 1);
}
static void note_off(pe_t *s, int note) {
    if (s->pedal) { s->deferred[note & 127] = 1; return; }
    for (int i = 0; i < s->nheld; i++) if (s->held[i].note == note) { memmove(&s->held[i], &s->held[i + 1], sizeof s->held[0] * (size_t)(--s->nheld - i)); break; }
    if (voices_mode(s) != 0) { mono_update(s, 1); return; }
    for (int i = 0; i < s->nv; i++) if (s->v[i].gated && s->v[i].note == note) voice_release(s, &s->v[i]);
}
static void all_off(pe_t *s) {
    s->nheld = 0;
    memset(s->deferred, 0, sizeof s->deferred);
    for (int i = 0; i < s->nv; i++) if (s->v[i].gated) voice_release(s, &s->v[i]);
}

/* Biquad highpass, two sections (Butterworth 4-pole: Q 0.541 and 1.307), as the firmware's coefficient sets are built. */
static void hpf_design(voice_t *v, int val) {
    float fc = clampf(pe_hpf_hz((float)val), 10, 0.45f * FS);
    static const float Q[2] = {0.5412f, 1.3066f};
    for (int k = 0; k < 2; k++) {
        float w = 6.2831853f * fc / FS, c = cosf(w), al = sinf(w) / (2 * Q[k]), a0 = 1 + al;
        v->hpc[k][0] = (1 + c) / 2 / a0; v->hpc[k][1] = -(1 + c) / a0; v->hpc[k][2] = (1 + c) / 2 / a0;
        v->hpc[k][3] = 2 * c / a0; v->hpc[k][4] = -(1 - al) / a0;
    }
    v->hp_cur = val;
}

/* Fixed part tolerances, -1..1: each voice's left and right cutoff, then left and right resonance. No two filters are quite alike. */
static const float MIS[8][4] = {{-0.62f, 0.41f, 0.3f, -0.55f}, {0.35f, -0.74f, -0.8f, 0.2f}, {0.88f, 0.17f, 0.5f, 0.71f}, {-0.29f, -0.95f, -0.36f, 0.44f},
    {0.55f, -0.33f, 0.92f, -0.12f}, {-0.81f, 0.69f, -0.21f, -0.9f}, {0.12f, 0.97f, 0.64f, 0.05f}, {-0.46f, -0.08f, -0.67f, 0.83f}};

/* The control tick: modulation sums, then everything the audio loop needs. */
static void voice_control(pe_t *s, voice_t *v, int vi, float sps) {
    int trig = P(s, P_TRIGGER), auto_seq = trig_auto(trig);
    int has_seq = auto_seq ? 1 : (vi == 0 && v->seq.running);
    float *d = v->d;
    memcpy(v->dprev, d, sizeof v->dprev);
    memset(d, 0, sizeof v->d);
    const float *dp = v->dprev;
    float vel = v->vel / 127.0f;

    /* sequencer: its clock multiplier is a sequencer-only destination */
    float clockmul = 1;
    for (int k = 0; k < 4; k++) if (has_seq && P(s, P_SEQ1_DEST + k) == 69 && v->seq.cur[k] > 0) clockmul = v->seq.cur[k] / 40.0f;
    if (auto_seq || vi == 0) seq_tick(s, v, sps, clockmul);

    /* envelopes */
    static const int ep[3][4] = {{P_FENV_A, P_FENV_D, P_FENV_S, P_FENV_R}, {P_AENV_A, P_AENV_D, P_AENV_S, P_AENV_R}, {P_ENV3_A, P_ENV3_D, P_ENV3_S, P_ENV3_R}};
    int lin = P(s, P_ENV_SHAPE);
    for (int e = 0; e < 3; e++) {
        float a = P(s, ep[e][0]) - dp[52 + e] - dp[55];
        float dd = P(s, ep[e][1]) - dp[56 + e] - dp[59];
        float r = P(s, ep[e][3]) - dp[60 + e] - dp[63];
        env_tick(&v->env[e], a, dd, two_slope((float)P(s, ep[e][2])), r, lin, pe_env_delay_seconds(P(s, P_ENV3_DELAY)));
    }
    /* velocity adds to an envelope's amount (it does not scale it down): full velocity at 100 adds a whole table's worth */
    float fenv = v->env[0].lvl, aenv = v->env[1].lvl, env3 = v->env[2].lvl;

    /* LFOs */
    static const int lp[4][4] = {{P_LFO1_FREQ, P_LFO1_SHAPE, P_LFO1_AMT, P_LFO1_DEST}, {P_LFO2_FREQ, P_LFO2_SHAPE, P_LFO2_AMT, P_LFO2_DEST},
        {P_LFO3_FREQ, P_LFO3_SHAPE, P_LFO3_AMT, P_LFO3_DEST}, {P_LFO4_FREQ, P_LFO4_SHAPE, P_LFO4_AMT, P_LFO4_DEST}};
    float lfo_raw[4];
    for (int l = 0; l < 4; l++) {
        int fv = P(s, lp[l][0]);
        float hz = fv > 150 ? sps / SYNC_STEPS[fv - 151] : LFO_HZ[(int)clampf(fv + dp[38 + l] + dp[42], 0, 150)];
        lfo_raw[l] = lfo_tick(&v->lfo[l], hz, P(s, lp[l][1]), &v->rng);
        int amt = P(s, lp[l][2]);
        if (amt > 100) amt -= 100;
        float a = amt_lfo(clampf(amt + dp[43 + l] + dp[47], 0, 100));
        int dst = P(s, lp[l][3]);
        if (dst > 0 && dst < 69) d[dst] += lfo_raw[l] * a * DR[dst];
    }

    /* sources */
    float *sr = v->src;
    for (int k = 0; k < 4; k++) sr[1 + k] = has_seq ? v->seq.cur[k] / 100.0f : 0;
    for (int l = 0; l < 4; l++) sr[5 + l] = lfo_raw[l];
    sr[9] = fenv; sr[10] = aenv; sr[11] = env3; sr[12] = 0; sr[13] = 0;
    sr[14] = s->bend; sr[15] = s->wheel; sr[16] = s->press; sr[17] = s->breath; sr[18] = s->foot;
    sr[19] = vel; sr[20] = (v->note + P(s, P_KEY_XPOSE) - 37) / 127.0f; sr[21] = s->expr; sr[22] = rnd(&v->rng); sr[23] = v->o3; sr[24] = v->o4;

    /* routes with an amount (-99..+99) */
    static const int route[][2] = {{P_MOD1_SRC, 0}, {P_MOD2_SRC, 0}, {P_MOD3_SRC, 0}, {P_MOD4_SRC, 0}};
    (void)route;
    static const int mods[4][3] = {{P_MOD1_SRC, P_MOD1_AMT, P_MOD1_DEST}, {P_MOD2_SRC, P_MOD2_AMT, P_MOD2_DEST},
        {P_MOD3_SRC, P_MOD3_AMT, P_MOD3_DEST}, {P_MOD4_SRC, P_MOD4_AMT, P_MOD4_DEST}};
    for (int m = 0; m < 4; m++) {
        int src = P(s, mods[m][0]), dst = P(s, mods[m][2]);
        if (!src || !dst || dst > 68) continue;
        float amt = amt_s99(s99(s, mods[m][1])), x = sr[src];
        d[dst] += x * amt * DR[dst];
    }
    static const int fixed[7][3] = {{12, P_PEAK_AMT, P_PEAK_DEST}, {13, P_ENVF_AMT, P_ENVF_DEST}, {19, P_VEL_AMT, P_VEL_DEST},
        {15, P_WHEEL_AMT, P_WHEEL_DEST}, {16, P_PRESS_AMT, P_PRESS_DEST}, {17, P_BREATH_AMT, P_BREATH_DEST}, {18, P_FOOT_AMT, P_FOOT_DEST}};
    for (int m = 0; m < 7; m++) {
        int dst = P(s, fixed[m][2]);
        if (dst > 0 && dst < 69) d[dst] += sr[fixed[m][0]] * amt_s99(s99(s, fixed[m][1])) * DR[dst];
    }
    { int dst = P(s, P_ENV3_DEST); if (dst > 0 && dst < 69) d[dst] += env3 * (amt_s99(clampf(s99(s, P_ENV3_AMT) + dp[50] + dp[51], -99, 99)) + 1.28f * two_slope((float)P(s, P_ENV3_VEL)) * vel) * DR[dst]; }
    if (has_seq)
        for (int k = 0; k < 4; k++) {
            int dst = P(s, P_SEQ1_DEST + k);
            if (dst <= 0 || dst > 68) continue;
            d[dst] += (dst <= 5) ? v->seq.cur[k] * 0.5f : v->seq.cur[k] / 100.0f * DR[dst];
        }

    /* pitch: osc value + key (with glide) + transpose + bend + modulation + slop + unison spread */
    int mode = voices_mode(s), legato = s->nheld > 1;
    /* unison detune: the main CPU adds a fixed offset per voice to the master fine tune it sends each voice (main 2.2, table at
     * PSV 0x8844, docs/FIRMWARE.md section 12): Unison 1 -1/+1/-3/+3 cents, Unison 2 -3/+3/-8/+8 cents; voices 5-8 repeat it */
    static const signed char UNI[2][4] = {{-1, 1, -3, 3}, {-3, 3, -8, 8}};
    float spread = mode >= 2 ? UNI[mode - 2][vi & 3] / 100.0f : 0;
    static const int of[4][3] = {{P_OSC1_FREQ, P_OSC1_FINE, P_OSC1_GLIDE}, {P_OSC2_FREQ, P_OSC2_FINE, P_OSC2_GLIDE},
        {P_OSC3_FREQ, P_OSC3_FINE, P_OSC3_GLIDE}, {P_OSC4_FREQ, P_OSC4_FINE, P_OSC4_GLIDE}};
    float xpose = (float)P(s, P_KEY_XPOSE) - 37, slop = P(s, P_SLOP) * 0.03f;
    for (int o = 0; o < 4; o++) {
        float rate = glide_rate(s, o, legato || mode == 0);
        if (rate > 0) {
            float dk = v->tgt - v->key[o], st = rate * DT;
            v->key[o] += dk > st ? st : dk < -st ? -st : dk;
        } else v->key[o] = v->tgt;
        if ((v->rng & 0xff) < 3) v->slopv[o] = rnd(&v->rng) * slop;
        v->slop[o] += (v->slopv[o] - v->slop[o]) * 0.002f;
        float key = P(s, of[o][2]) == 200 ? 0 : v->key[o] + xpose;
        float semis = P(s, of[o][0]) + (P(s, of[o][1]) - 50) / 100.0f + key + s->bend * P(s, P_BEND_RANGE) + d[1 + o] + d[5] + v->slop[o] + spread;
        v->inc[o] = fminf(pe_note_hz(semis) / FS, 0.49f);
    }
    for (int o = 0; o < 4; o++) {
        float a = clampf(P(s, P_OSC1_LEVEL + 4 * o) + d[6 + o] + d[10], 0, 100);
        v->lvl[o] = o < 2 ? osc_level(a) : a / 100.0f;
    }
    for (int c = 0; c < 2; c++) {
        int sh = P(s, c ? P_OSC2_SHAPE : P_OSC1_SHAPE);
        v->shape[c] = sh < 3 ? sh : 3;
        float pw = clampf(sh - 3 + d[13 + c] + d[15], 0, 99);
        v->duty[c] = sh < 3 ? 0.5f : pw / 99.0f;
    }
    for (int c = 0; c < 2; c++) {
        int ss = P(s, c ? P_SHAPESEQ4 : P_SHAPESEQ3);
        int w = P(s, c ? P_OSC4_SHAPE : P_OSC3_SHAPE);
        if (ss && has_seq) w = clampi((int)v->seq.cur[ss - 1] - 1, 0, 127);
        v->wave[c] = w;
    }
    v->fm43 = clampf(P(s, P_FM_43) + d[16], 0, 100) / 100.0f; v->fm34 = clampf(P(s, P_FM_34) + d[17], 0, 100) / 100.0f;
    v->rm43 = clampf(P(s, P_RM_43) + d[18], 0, 100) / 100.0f; v->rm34 = clampf(P(s, P_RM_34) + d[19], 0, 100) / 100.0f;
    v->noise = clampf(P(s, P_NOISE_LEVEL) + d[11], 0, 100) / 100.0f;

    const filt_cal_t *K = &s->cal;
    /* lowpass: base + envelope + key tracking (72 = one semitone per note) + split + controllers */
    float ea = s99(s, P_LPF_ENV), key = v->key[0] * P(s, P_LPF_KEY) / 72.0f, cut, split = P(s, P_LPF_SPLIT) * 1.786f + d[21];
    if (K->chip) {
        float a = clampf(amt_s99(ea) + (dp[48] + dp[51]) * 0.01f + 1.28f * two_slope((float)P(s, P_LPF_VEL)) * vel, -1.28f, 1.28f);
        cut = s->sm_cut + fenv * a * K->env_range + key + d[20] + s->bright * 40;
    } else cut = s->sm_cut + fenv * clampf(ea + dp[48] + dp[51], -99, 99) / 99.0f * K->env_range + key + d[20] + s->bright * 40;
    for (int c = 0; c < 2; c++) {
        v->cut_prev[c] = v->cut[c];
        float x = cut + (c ? -split : split) + d[64 + c];
        if (K->chip) {
            /* the sum is a note, 12 above the MIDI number the filter is calibrated to oscillate at; the scale narrows a little past the top
             * calibration point, and the control voltage ends at both ends */
            x -= 12;
            if (x > 100) x = 100 + (x - 100) * 0.944f;
            x = clampf(x, -26, 137) - 12;       /* this engine counts from C0 */
        }
        v->cut[c] = clampf(x + K->cut_ofs + MIS[vi & 7][c] * K->mis_cut, -40, 200);
        if (K->chip) {
            float volts = clampf(5 * two_slope(s->sm_res) + (d[22] + d[66 + c]) * (5.0f / 128), 0, 5);
            v->res[c] = fmaxf(volts - 0.2f, 0) * (4 / 3.8f) * (1 + MIS[vi & 7][2 + c] * K->mis_res);     /* oscillates from 4 V (knob 87) */
        } else v->res[c] = clampf(s->sm_res + d[22] + d[66 + c], 0, 100) / 100.0f * (P(s, P_POLES) ? K->k4 : K->k2);
        /* the knob is calibrated where the filter self-oscillates, which is below the pole frequency */
        if (K->chip) {
            float up = K->pull;
            if (P(s, P_POLES) && v->res[c] > 4) {
                /* the saturation is one sample late (curtis.h vchip), so at high cutoffs the oscillation lands sharp: measured, per 12
                 * semitones from 24 at 2x, taken off as resonance passes the oscillation threshold */
                static const float SHARP[11] = {0.2f, 0.35f, 0.5f, 0.73f, 1.2f, 1.97f, 3.0f, 4.15f, 3.3f, 3.3f, 3.3f};
                float x = clampf((v->cut[c] + (s->os == 1 ? 12 : s->os == 4 ? -12 : 0) - 24) / 12.0f, 0, 9.99f);
                int i = (int)x;
                up -= (SHARP[i] + (SHARP[i + 1] - SHARP[i]) * (x - i)) * clampf((v->res[c] - 4) / 1.05f, 0, 1);
            }
            v->cut[c] = fminf(v->cut[c] + up, 200);
        }
    }

    /* VCA: base level plus envelope (full base level makes the envelope irrelevant) */
    float vamt = P(s, P_VCA_ENV) / 100.0f + (dp[49] + dp[51]) / 100.0f + two_slope((float)P(s, P_VCA_VEL)) * vel;
    v->vca_prev = v->vca;
    v->vca = vca_law(clampf(P(s, P_VCA_LEVEL) / 100.0f + aenv * vamt + d[24] / 100.0f, 0, 1));

    /* output pan: where the left channel sits (0 = hard left); the right channel mirrors it */
    /* the DSP's own gain pairs (table 0x2002, docs/FIRMWARE.md section 11); modulation moves the first gain up and the other down */
    static const float PA[7] = {1.0f, 0.7f, 0.6f, 0.5f, 0.4f, 0.3f, 0.0f};
    float pa = clampf(PA[clampi(P(s, P_PAN), 0, 6)] + d[25] * (0.785f / 4.7f), 0, 1);
    v->panl[0] = pa; v->panl[1] = 1 - pa; v->panr[0] = 1 - pa; v->panr[1] = pa;

    /* tuned feedback, highpass, distortion, delay */
    /* the instrument's loop also passes its converters: measured against the firmware's, what our own path lacks of that, in samples */
    const int fos = s->os == 4 && s->nv > 4 ? 2 : s->os;
    v->fblen = clampf((fos == 4 ? 16.0f : fos == 2 ? 18.6f : 30.4f) + FS / pe_note_hz(24 + clampf(P(s, P_FB_FREQ) + d[26], 0, 48)), 2, FBLEN - 2);
    v->fblvl = clampf(s->sm_fb + d[27], 0, 100) / 100.0f;
    int hpf = P(s, P_HPF);
    v->hpv = (hpf > 0 && hpf < 100) ? clampi(hpf + (int)d[23], 1, 99) : 0;
    if (v->hpv && v->hpv != v->hp_cur) hpf_design(v, v->hpv);
    int dist = P(s, P_DIST);
    v->distv = (dist > 0 && dist < 100) ? dist : 0;
    v->distg = dist > 1 && dist < 100 ? fmaxf(pe_dist_gain(fmaxf(s->sm_dist, 2.0f)) + d[68] * (1.0f / 128), 0) : 1;
    /* The firmware's gain (to 64 dB) and hard clip are kept as they are, but the clipped output is full scale at every setting, so a small
     * turn was a big jump in level. The output is scaled back by 1/sqrt(g^0.6) (a drive stage normalised as in the maze voice): the knob
     * adds harmonics rather than volume. Not in the firmware, which has no such makeup. */
    v->distcomp = 1.0f / sqrtf(powf(fmaxf(v->distg, 0.25f), 0.6f));   /* floor: modulation can take the gain to 0, and 0 x infinity killed the voice for good */
      /* the accumulator adds 1/8 to the table entry, which is gain x 16 */
    static const int dt[3] = {P_DLY1_TIME, P_DLY2_TIME, P_DLY3_TIME}, da[3] = {P_DLY1_LEVEL, P_DLY2_LEVEL, P_DLY3_LEVEL};
    for (int k = 0; k < 3; k++) {
        int tv = P(s, dt[k]);
        float sec;
        if (tv > 150) {
            sec = SYNC_STEPS[clampi(tv - 151, 0, 15)] / sps;
            while (sec > 1.0f) sec *= 0.5f;    /* too long for one second of memory: halve until it fits (manual) */
        } else sec = pe_delay_seconds((int)clampf(tv - d[28 + k] - d[31], 0, 150));   /* a positive mod shortens the delay */
        v->dlen[k] = clampf(sec * FS, 1, DLEN - 4);
        v->damt[k] = clampf(P(s, da[k]) + d[32 + k] + d[35], 0, 100) / 100.0f;
    }
    v->fb1 = clampf(P(s, P_DLY_FB1) + d[36], 0, 100) / 100.0f;
    v->fb2 = clampf(P(s, P_DLY_FB2) + d[37], 0, 100) / 100.0f;
    v->hack = P(s, P_OUT_HACK);
}

static float wave_read(const float *w, float ph) {
    float x = ph * PE_WLEN;
    int i = (int)x;
    float f = x - i;
    i &= PE_WLEN - 1;
    return w[i] + f * (w[(i + 1) & (PE_WLEN - 1)] - w[i]);
}

/* One voice, one sample: everything after the analog section (the instrument's DSP). a, b: the left and right channel. */
static inline void voice_dsp(pe_t *s, voice_t *v, float a, float b, float vol, float *out) {
    (void)s;
    /* output pan (it feeds the feedback, so one channel can feed back into the other) */
    float L = a * v->panl[0] + b * v->panr[0], R = a * v->panl[1] + b * v->panr[1];
    /* tuned feedback lines */
    v->fbuf[0][v->fpos] = L; v->fbuf[1][v->fpos] = R;
    float rp = v->fpos - v->fblen;
    if (rp < 0) rp += FBLEN;
    int ri = (int)rp & (FBLEN - 1);
    float rf = rp - floorf(rp);
    for (int c = 0; c < 2; c++) v->fbo[c] = v->fbuf[c][ri] + rf * (v->fbuf[c][(ri + 1) & (FBLEN - 1)] - v->fbuf[c][ri]);
    v->fpos = (v->fpos + 1) & (FBLEN - 1);
    /* highpass (post), distortion (post) with the noise gate keyed from the left channel */
    if (v->hpv) {
        float io[2] = {L, R};
        for (int c = 0; c < 2; c++)
            for (int k = 0; k < 2; k++) {
                float *z = v->hpz[c][k], *q = v->hpc[k];
                float yv = q[0] * io[c] + z[0];
                z[0] = q[1] * io[c] + q[3] * yv + z[1];
                z[1] = q[2] * io[c] + q[4] * yv;
                io[c] = yv;
            }
        L = io[0]; R = io[1];
    }
    if (v->distv) {
        /* the DSP's noise gate, keyed from the left channel before the distortion: open while the sample is at least 122/32768,
         * held 2048 samples (at 48 kHz) after it drops below, then closed at once, or for a quiet tail (peak up to 409) faded out
         * linearly over 8192 samples; the gain then multiplies the clipped signal. Measured with the interpreter (FIRMWARE.md 7). */
        const float k48 = FS / 48000.0f;
        float lv = fabsf(L) * 32768.0f;
        if (lv > v->gate_peak) v->gate_peak = lv;
        if (lv >= 122) {
            v->gate_state = 1; v->gate_hold = 0;
            if (v->gate_peak <= 409) v->gate_g0 = fminf(1.0f, (55.0f * v->gate_peak + 1792.0f) / 32768.0f);
            v->gain_gate = 1;
        } else if (v->gate_state == 1) {
            if (++v->gate_hold >= (int)(2048 * k48)) { v->gate_state = 2; v->gate_fade = 8192 * k48; }
        } else if (v->gate_state == 2) {
            v->gate_fade -= 1;
            v->gain_gate = v->gate_fade > 0 ? v->gate_fade / (8192 * k48) * v->gate_g0 : 0;
            if (v->gate_fade <= 0) { v->gate_state = 0; v->gate_peak = 0; }
        } else v->gain_gate = 0;
        L = clampf(L * v->distg, -1, 1) * v->distcomp * v->gain_gate;
        R = clampf(R * v->distg, -1, 1) * v->distcomp * v->gain_gate;
    }
    /* three-tap delay on the summed channels; FB1 back into the delay, FB2 back into the filters */
    float din = 0.5f * (L + R), dsum = 0;
    for (int k = 0; k < 3; k++) {
        if (v->damt[k] <= 0) continue;
        float p = v->dpos - v->dlen[k];
        if (p < 0) p += DLEN;
        int pi = (int)p & (DLEN - 1);    /* p + DLEN can round up to DLEN */
        float pf = p - floorf(p);
        float x0 = v->dly[pi], x1 = v->dly[(pi + 1) & (DLEN - 1)];
        dsum += (x0 + pf * (x1 - x0)) * v->damt[k];
    }
    v->dly[v->dpos] = din + ma_tanh(dsum * v->fb1);
    v->dpos = (v->dpos + 1) & (DLEN - 1);
    v->dfb = dsum;
    L += dsum; R += dsum;
    /* output hack: drops bits, quite rudely */
    if (v->hack) {
        /* the mixer's full scale is 0.5 and a program sits well below it, so the 16-bit word is taken as 4x this signal (else the top
         * settings only ever saw a sample or two of quantiser and sounded like silence); rounding, so there is no DC */
        float q = (float)(1 << (15 - v->hack)) * 0.25f;
        L = roundf(L * q) / q; R = roundf(R * q) / q;
    }
    out[0] += L * vol;
    out[1] += R * vol;
}

/* Up to four voices (vs[], NULL = lane unused), n <= CTL samples, added into out[] (stereo float). The analog section runs in vector lanes
 * (curtis.h); the digital oscillators and the DSP effects run per voice around it. */
static void group_audio(pe_t *s, vgroup_t *g, voice_t *const vs[4], float *out, int n) {
    const filt_cal_t *K = &s->cal;
    const float am = 12 * fmaxf(s->sm_am * 0.0391f - 0.234f, 0) * (1 / 4.5f);     /* audio mod: semitones of cutoff per unit of oscillator */
    const int OS = (s->os == 4 && s->nv > 4) ? 2 : s->os, tab = OS == 4 ? 2 : OS == 2 ? 1 : 0;
    const int four = P(s, P_POLES), ns = four ? 4 : 2, chip = K->chip, grunge = P(s, P_GRUNGE), sync = P(s, P_SYNC);
    const float vol = s->sm_vol / 100.0f, iOS = 1.0f / OS, step = 1.0f / (n * OS);
    const float comp = four ? K->comp4 : K->comp2, lim = K->in_lim, ilim = 1 / lim;
    int sh0 = 0, sh1 = 0;
    if (g->mode != chip * 2 + four) { g->mode = chip * 2 + four; memset(g->f, 0, sizeof g->f); }   /* the states mean different things */
    v4f inc[2], idt[2], duty[2], lvl[2], res[2], nzl, vca0, dvca, c0[2], dc[2], G[2], dG[2], ratio;
    v4i pon[2];
    const float nzg = OS == 1 ? 0.59f : OS == 2 ? 0.835f : 1.18f;       /* the same noise in the audio band at any oversampling */
    for (int l = 0; l < 4; l++) {
        const voice_t *v = vs[l];
        for (int c = 0; c < 2; c++) {
            float in1 = v ? v->inc[c] * iOS : 0.01f, d = v ? v->duty[c] : 0.5f;
            inc[c][l] = in1; idt[c][l] = 1 / in1; duty[c][l] = d; pon[c][l] = d > 0 && d < 1 ? -1 : 0;
            lvl[c][l] = v ? v->lvl[c] * 0.5f : 0; res[c][l] = v ? v->res[c] : 0;
            float a = v ? v->cut_prev[c] : 0, b = v ? v->cut[c] : 0;
            c0[c][l] = a; dc[c][l] = (b - a) * step;
            float ga = lpf_G(tab, a), gb = lpf_G(tab, b);
            G[c][l] = ga; dG[c][l] = (gb - ga) * step;
        }
        if (v) { sh0 = v->shape[0]; sh1 = v->shape[1]; }
        nzl[l] = v ? v->noise * nzg : 0;
        vca0[l] = v ? v->vca_prev : 0; dvca[l] = v ? (v->vca - v->vca_prev) * step : 0;
        ratio[l] = inc[0][l] * idt[1][l];
    }
    v4f nstep = V4(0);
    for (int i = 0; i < n; i++) {
        v4f bn[2] = {V4(0), V4(0)};
        for (int l = 0; l < 4; l++) {
            voice_t *v = vs[l];
            if (!v) continue;
            /* digital oscillators (base rate) */
            float r3 = wave_read(s->waves[v->wave[0]], v->ph[2]), r4 = wave_read(s->waves[v->wave[1]], v->ph[3]);
            v->ph[2] += v->inc[2] * (1 + v->fm43 * 4 * v->o4);
            v->ph[3] += v->inc[3] * (1 + v->fm34 * 4 * v->o3);
            v->ph[2] -= floorf(v->ph[2]);
            v->ph[3] -= floorf(v->ph[3]);
            v->o3 = r3; v->o4 = r4;
            float o3 = r3 * v->lvl[2] + v->rm43 * r3 * r4, o4 = r4 * v->lvl[3] + v->rm34 * r3 * r4;
            float bnow[2] = {o3, o4}, fbg = v->fblvl * (2 / 1.075f);     /* converter in to converter out is unity at 50, their full scales being 1.075 and 0.663 */
            for (int c = 0; c < 2; c++) {
                bnow[c] += v->fbo[c] * fbg + v->dfb * v->fb2;
                /* the DSP saturates this sum at full scale; with grunge on it wraps round instead */
                float x = bnow[c];
                x = grunge ? x - 2 * floorf((x + 1) * 0.5f) : clampf(x, -1, 1);
                bn[c][l] = x * 0.663f;       /* the converter's full scale at the filter, an analog oscillator's being 0.5 */
            }
        }
        v4f dbn[2] = {(bn[0] - g->bpre[0]) * iOS, (bn[1] - g->bpre[1]) * iOS}, y[2][4];
        for (int k = 0; k < OS; k++) {
            nstep += 1.0f;
            v4f o2 = vosc(sh1, g->ph[1], inc[1], idt[1], duty[1], pon[1]);
            v4f o1 = vosc(sh0, g->ph[0], inc[0], idt[0], duty[0], pon[0]) + g->sync_corr;
            g->sync_corr = V4(0);
            v4f p1 = g->ph[1] + inc[1], p0 = g->ph[0] + inc[0];
            v4i w2 = p1 >= V4(1);
            p1 = vsel(w2, p1 - 1.0f, p1);
            p0 = vsel(p0 >= V4(1), p0 - 1.0f, p0);
            if (sync && (w2[0] | w2[1] | w2[2] | w2[3])) {
                /* hard sync: oscillator 2 wrapped d samples ago and resets oscillator 1 there; the jump is band-limited */
                static const float own[4] = {-2, 0, -1, 2};
                v4f d = p1 * idt[1], pre = p0 - inc[0] * d;
                pre = vsel(pre < V4(0), pre + 1.0f, pre);
                v4f jump = vnaive(sh0, V4(0), duty[0], pon[0]) - vnaive(sh0, pre, duty[0], pon[0]);
                o1 += vsel(w2, 0.5f * jump * d * d, V4(0));
                g->sync_corr = vsel(w2, 0.5f * (jump - own[sh0]) * (2.0f * d - d * d - 1.0f), V4(0));
                v4f rp = p1 * ratio;
                rp = rp - __builtin_convertvector(__builtin_convertvector(rp, v4i), v4f);
                p0 = vsel(w2, rp, p0);
            }
            g->ph[1] = p1; g->ph[0] = p0;
            g->rng = g->rng * 1664525u + 1013904223u;
            v4f nz = __builtin_convertvector((v4i)g->rng, v4f) * (1.0f / 2147483648.0f) * nzl;
            v4f vg = vca0 + dvca * nstep;
            const v4f osc[2] = {o1, o2};
            for (int c = 0; c < 2; c++) {
                g->bpre[c] += dbn[c];
                v4f in = osc[c] * lvl[c] + nz + g->bpre[c], Gc;
                if (am > 0) {
                    v4f sm = c0[c] + dc[c] * nstep + am * osc[c];
                    for (int l = 0; l < 4; l++) Gc[l] = vs[l] ? lpf_G(tab, sm[l]) : 0.1f;
                } else Gc = G[c] + dG[c] * nstep;
                v4f f = chip ? vchip(&g->f[c], Gc, res[c], ns, lim, ilim, in)
                                : ns == 4 ? vlpf(&g->f[c], Gc, res[c], 4, comp, lim, ilim, K->stage, K->bias, in)
                                : vlpf(&g->f[c], Gc, res[c], 2, comp, lim, ilim, K->stage, K->bias, in);
                y[c][k] = chip ? vadc(f * vg) : vtanh(f * vg * 0.8f) * 1.25f;
            }
        }
        g->bpre[0] = bn[0]; g->bpre[1] = bn[1];
        v4f ab[2];
        for (int c = 0; c < 2; c++) {
            if (OS == 1) ab[c] = y[c][0];
            else if (OS == 2) ab[c] = vhb_dec(&g->dec[c][1], HB_B, MA_HB_B_M, y[c][0], y[c][1]);
            else {
                v4f u0 = vhb_dec(&g->dec[c][0], HB_A, MA_HB_A_M, y[c][0], y[c][1]);
                v4f u1 = vhb_dec(&g->dec[c][0], HB_A, MA_HB_A_M, y[c][2], y[c][3]);
                ab[c] = vhb_dec(&g->dec[c][1], HB_B, MA_HB_B_M, u0, u1);
            }
        }
        for (int l = 0; l < 4; l++) if (vs[l]) voice_dsp(s, vs[l], ab[0][l], ab[1][l], vol, out + 2 * i);
    }
}

/* the filter constants in use: the model, with the panel's envelope depth and drive (Curtis only: Classic stays as it was) */
static void cal_update(pe_t *s) {
    s->cal = s->fmodel ? CAL_CLASSIC : CAL_CURTIS;
    if (s->fmodel) return;
    s->cal.cut_ofs = (float)(s->ftune - 24);
    s->cal.env_range = 1.786f * s->env_depth;     /* Env Depth is a percentage: 100 is the instrument's */
    s->cal.in_lim = CAL_CURTIS.in_lim * powf(4.0f, (50 - s->fdrive) / 50.0f);    /* 0: four times cleaner, 100: four times dirtier */
}

/* ---------------- engine API ---------------- */
static void *pe_create(const char *dir) {
    init_tables();
    pe_t *s = calloc(1, sizeof *s);
    if (!s) return NULL;
    s->nv = 4;
    s->cc_vol = 1;
    s->last_note = 60;
    s->clock_src = 1;
    s->os = PE_DEFAULT_OS;
    s->trim = 18;
    s->env_depth = 100; s->fdrive = 50; s->ftune = 24;
    cal_update(s);
    for (int q = 0; q < (MAXV + 3) / 4; q++) for (int l = 0; l < 4; l++) {
        s->grp[q].rng[l] = 0x2468ACE1u + 7919u * (uint32_t)(q * 4 + l);
        for (int o = 0; o < 2; o++) s->grp[q].ph[o][l] = (float)(((q * 4 + l) * 37 + o * 11) % 100) / 100.0f;
    }
    s->rng = 0x13579BDFu;
    for (int i = 0; i < MAXV; i++) {
        s->v[i].dly = calloc(DLEN, sizeof(float));
        s->v[i].rng = 0x2468ACE1u + 7919u * (uint32_t)i;
        s->v[i].note = 60;
        for (int o = 0; o < 4; o++) { s->v[i].key[o] = 60; s->v[i].ph[o] = (float)((i * 37 + o * 11) % 100) / 100.0f; }
        s->v[i].tgt = 60;
        if (!s->v[i].dly) { for (int j = 0; j <= i; j++) free(s->v[j].dly); free(s); return NULL; }
    }
    waves_open(s->waves);
    strcpy(s->banks[0].name, "Morpho");
    s->nbanks = 1;
    if (dir && *dir) {
        snprintf(s->dir, sizeof s->dir, "%s", dir);
        char sub[PATHLEN];
        snprintf(sub, sizeof sub, "%s/SYSEX", dir);
        mkdir(sub, 0755);
        scan_dir(s, dir);
        scan_dir(s, sub);
        /* The user's files outside the plugin folder, so an update (which replaces that folder) leaves them alone:
         * <drive>/MPC Documents/EvolvED. Else, if there is nothing yet, the folder's name before 0.2.0, or whatever Morpho-PE has next door. */
        snprintf(sub, sizeof sub, "%s/../../MPC Documents", dir);
        DIR *md = opendir(sub);
        if (md) {
            closedir(md);
            snprintf(sub, sizeof sub, "%s/../../MPC Documents/EvolvED", dir);
            mkdir(sub, 0755);
            scan_dir(s, sub);
        }
        int nw = 0;
        for (int w = 0; w < PE_NWAVES; w++) nw += s->wave_from_file[w];
        if (s->nbanks == 1 && !nw) {
            snprintf(sub, sizeof sub, "%s/../../MPC Documents/EvolvED DSI", dir);
            scan_dir(s, sub);
            for (int w = 0; w < PE_NWAVES; w++) nw += s->wave_from_file[w];
        }
        if (s->nbanks == 1 && !nw) {
            snprintf(sub, sizeof sub, "%s/../sd88me - VST - Morpho-PE/SYSEX", dir);
            scan_dir(s, sub);
        }
    }
    /* the instrument leaves the factory with waves 1-32 again in the user slots 97-128 (some factory programs use them there) */
    for (int w = 96; w < PE_NWAVES; w++) if (!s->wave_from_file[w]) memcpy(s->waves[w], s->waves[w - 96], sizeof s->waves[w]);
    for (int w = 0; w < PE_NWAVES; w++) if (!s->wave_name[w][0]) snprintf(s->wave_name[w], sizeof s->wave_name[0], "%s", waves_tag(s->waves[w]));
    load_bank(s, 0);
    select_program(s, 0);
    return s;
}
static void pe_destroy(void *h) {
    pe_t *s = h;
    if (!s) return;
    for (int i = 0; i < MAXV; i++) free(s->v[i].dly);
    free(s);
}

static void set_patch_value(pe_t *s, int idx, int val) {
    if (idx < 0 || idx >= NPATCH) return;
    s->patch[idx] = (uint8_t)clampi(val, PTAB[idx].min, PTAB[idx].max);
}

/* Received controllers that edit the program directly (manual p. 50-51), scaled from 0..127 to the parameter's range. */
static const struct { uint8_t cc, param; } CCMAP[] = {{20, P_OSC1_FREQ}, {21, P_OSC2_FREQ}, {22, P_OSC3_FREQ}, {23, P_OSC4_FREQ},
    {24, P_OSC1_LEVEL}, {25, P_OSC2_LEVEL}, {26, P_OSC3_LEVEL}, {27, P_OSC4_LEVEL}, {28, P_OSC1_SHAPE}, {29, P_OSC2_SHAPE},
    {30, P_OSC3_SHAPE}, {31, P_OSC4_SHAPE}, {40, P_FM_43}, {41, P_FM_34}, {42, P_RM_43}, {43, P_RM_34}, {62, P_NOISE_LEVEL},
    {52, P_LPF_FREQ}, {53, P_LPF_RES}, {54, P_LPF_ENV}, {55, P_FENV_A}, {56, P_FENV_D}, {57, P_FENV_S}, {58, P_FENV_R},
    {59, P_LPF_AUDIOMOD}, {60, P_LPF_SPLIT}, {61, P_LPF_KEY}, {75, P_AENV_A}, {76, P_AENV_D}, {77, P_AENV_S}, {78, P_AENV_R},
    {85, P_FB_FREQ}, {86, P_FB_LEVEL}, {12, P_DIST}, {102, P_DLY1_TIME}, {103, P_DLY2_TIME}, {104, P_DLY3_TIME},
    {105, P_DLY1_LEVEL}, {106, P_DLY2_LEVEL}, {107, P_DLY3_LEVEL}, {108, P_DLY_FB1}, {109, P_DLY_FB2}};

static void pe_midi(void *h, const uint8_t *m, int len) {
    pe_t *s = h;
    if (len < 1) return;
    int st = m[0] & 0xF0;
    if (m[0] == 0xF0) {   /* program / sequencer parameter messages, if the host ever forwards SysEx */
        if (len >= 9 && m[1] == 0x01 && m[2] == 0x20 && m[3] == 0x01) {
            int v = (m[6] & 15) | ((m[7] & 15) << 4);
            if (m[4] == SYX_PARAM) set_patch_value(s, m[5] & 127, v);
            else if (m[4] == SYX_SEQ) set_patch_value(s, NPROG + (m[5] & 63), v);
            s->display_rev++;
        }
        return;
    }
    if (m[0] == 0xFA) { for (int i = 0; i < s->nv; i++) seq_reset(&s->v[i].seq); return; }
    if (len < 2) return;
    int d1 = m[1] & 127, d2 = len > 2 ? m[2] & 127 : 0;
    switch (st) {
    case 0x90: if (d2) { note_on(s, d1, d2); break; } /* fall through */
    case 0x80: note_off(s, d1); break;
    case 0xA0: s->t_press = d2 / 127.0f; break;
    case 0xD0: s->t_press = d1 / 127.0f; break;
    case 0xE0: s->bend = ((d1 | (d2 << 7)) - 8192) / 8192.0f; break;
    case 0xC0: select_program(s, d1); break;
    case 0xB0:
        switch (d1) {
        case 1: s->t_wheel = d2 / 127.0f; break;
        case 2: s->t_breath = d2 / 127.0f; break;
        case 4: s->t_foot = d2 / 127.0f; break;
        case 7: s->cc_vol = d2 / 127.0f; break;
        case 11: s->t_expr = d2 / 127.0f; break;
        case 74: s->t_bright = d2 / 127.0f; break;
        case 32: if (d2 < s->nbanks) { load_bank(s, d2); s->display_rev++; } break;
        case 64:
            s->pedal = d2 >= 64;
            if (!s->pedal) for (int n = 0; n < 128; n++) if (s->deferred[n]) { s->deferred[n] = 0; note_off(s, n); }
            break;
        case 120: case 123: case 125: all_off(s); if (d1 == 123) { s->t_wheel = s->t_breath = s->t_foot = s->t_press = 0; s->bend = 0; s->cc_vol = 1; } break;
        default:
            for (size_t i = 0; i < sizeof CCMAP / sizeof CCMAP[0]; i++)
                if (CCMAP[i].cc == d1) { set_patch_value(s, CCMAP[i].param, (d2 * PTAB[CCMAP[i].param].max + 63) / 127); s->display_rev++; }
        }
        break;
    }
}

/* Denormal floats (a filter or delay tail dying away) are slow on ARM's scalar VFP and on x86 unless flushed to zero. */
#if defined(__arm__) && !defined(__aarch64__)
static unsigned ftz_on(void) { unsigned f; __asm__ volatile("vmrs %0, fpscr" : "=r"(f)); __asm__ volatile("vmsr fpscr, %0" : : "r"(f | (1u << 24))); return f; }
static void ftz_off(unsigned f) { __asm__ volatile("vmsr fpscr, %0" : : "r"(f)); }
#elif defined(__SSE__)
#include <xmmintrin.h>
static unsigned ftz_on(void) { unsigned f = _mm_getcsr(); _mm_setcsr(f | 0x8040); return f; }
static void ftz_off(unsigned f) { _mm_setcsr(f); }
#else
static unsigned ftz_on(void) { return 0; }
static void ftz_off(unsigned f) { (void)f; }
#endif

static void render_float(pe_t *s, float *out, int frames) {
    unsigned fpcr = ftz_on();
    float buf[2 * CTL];
    float sps = steps_per_sec(s);
    int running = s->seq_run == 1 || (s->seq_run == 2 && s->transport);
    voice_t *v0 = &s->v[0];
    if (!trig_auto(P(s, P_TRIGGER))) {
        if (running && !v0->seq.running) { seq_reset(&v0->seq); seq_load(s, v0); v0->seq.running = 1; v0->seq.phase = 1; }
        if (!running && v0->seq.running) { v0->seq.running = 0; if (v0->seq.gate) { v0->seq.gate = 0; voice_trigger(s, v0, 0); } }
    }
    for (int f = 0; f < frames; f += CTL) {
        int n = frames - f < CTL ? frames - f : CTL;
        const float k = 0.05f;   /* fixed controller routes are smoothed (manual p. 33) */
        s->wheel += (s->t_wheel - s->wheel) * k; s->press += (s->t_press - s->press) * k;
        s->breath += (s->t_breath - s->breath) * k; s->foot += (s->t_foot - s->foot) * k;
        s->expr += (s->t_expr - s->expr) * k; s->bright += (s->t_bright - s->bright) * k;
        {
            const float ks = 0.03f;      /* ~5 ms at 8-sample blocks */
            float tc = (float)P(s, P_LPF_FREQ), tr = (float)P(s, P_LPF_RES), td = (float)P(s, P_DIST), tv = (float)P(s, P_VOLUME);
            if (!s->sm_init) { s->sm_cut = tc; s->sm_res = tr; s->sm_dist = td; s->sm_vol = tv; s->sm_am = (float)P(s, P_LPF_AUDIOMOD); s->sm_fb = (float)P(s, P_FB_LEVEL); s->sm_init = 1; }
            {   /* the firmware walks the cutoff to a new setting: about 330 semitones a second, the last few at 82 */
                float dc = tc - s->sm_cut, st = (fabsf(dc) > 7 ? 330 : 82) * DT;
                s->sm_cut += dc > st ? st : dc < -st ? -st : dc;
            }
            s->sm_res += (tr - s->sm_res) * ks;
            s->sm_dist += (td - s->sm_dist) * ks; s->sm_vol += (tv - s->sm_vol) * ks;
            s->sm_am += ((float)P(s, P_LPF_AUDIOMOD) - s->sm_am) * ks; s->sm_fb += ((float)P(s, P_FB_LEVEL) - s->sm_fb) * ks;
        }
        memset(buf, 0, sizeof buf);
        for (int q = 0; q < s->nv; q += 4) {
            voice_t *vs[4] = {0};
            int any = 0;
            for (int i = q; i < q + 4 && i < s->nv; i++) {
                voice_t *v = &s->v[i];
                voice_control(s, v, i, sps);
                if (!v->sounding && !(i == 0 && v->seq.running)) continue;
                vs[i - q] = v; any = 1;
            }
            if (!any) continue;
            group_audio(s, &s->grp[q / 4], vs, buf, n);
            for (int l = 0; l < 4; l++) {
                voice_t *v = vs[l];
                if (v && !v->gated && v->env[1].st == ST_IDLE && v->env[0].st == ST_IDLE && !v->seq.running && P(s, P_VCA_LEVEL) == 0 &&
                    P(s, P_FB_LEVEL) == 0 && v->damt[0] + v->damt[1] + v->damt[2] == 0)
                    v->sounding = 0;
            }
        }
        /* 9 dB of headroom for chords, then the output trim (+6 dB by default); peaks above 0.7 are folded in with a soft knee so a loud
         * program or a chord limits gently instead of clipping hard */
        float g = 0.35f * s->cc_vol * powf(10.0f, (s->trim - 12) * 0.05f);
        for (int i = 0; i < 2 * n; i++) {
            float x = buf[i] * g, a = fabsf(x);
            if (a > 0.7f) { a = 0.7f + 0.3f * ma_tanh((a - 0.7f) * (1.0f / 0.3f)); x = x < 0 ? -a : a; }
            out[2 * f + i] = x;
        }
    }
    ftz_off(fpcr);
}
/* the plugin wrapper takes float (ENGINE_FLOAT); the 16-bit entry stays for the kit's offline tests */
void mpc_engine_float(void *h, const float *in, float *out, int frames) { (void)in; render_float(h, out, frames); }
static void pe_render(void *h, int16_t *out, int frames) {
    float b[256];
    for (int f = 0; f < frames; f += 128) {
        int n = frames - f < 128 ? frames - f : 128;
        render_float(h, b, n);
        for (int i = 0; i < 2 * n; i++) out[2 * f + i] = (int16_t)lrintf(clampf(b[i], -1, 1) * 32767);
    }
}

/* ---------------- parameters ---------------- */
static int find_key(const char *k) {
    for (int i = 0; i < NPATCH; i++) if (!strcmp(PTAB[i].key, k)) return i;
    return -1;
}
static void note_name(int v, char *b, int n) {
    static const char *nm[12] = {"C", "C#", "D", "D#", "E", "F", "F#", "G", "G#", "A", "A#", "B"};
    snprintf(b, (size_t)n, "%s%d", nm[v % 12], v / 12 - 2);
}
static int format_value(const pe_t *s, int i, char *b, int n) {
    int v = s->patch[i];
    const char *f = PTAB[i].fmt;
    if (!strcmp(f, "note")) note_name(v, b, n);
    else if (!strcmp(f, "fbnote")) note_name(v + 24, b, n);
    else if (!strcmp(f, "cents")) snprintf(b, (size_t)n, "%+d", v - 50);
    else if (!strcmp(f, "ashape")) snprintf(b, (size_t)n, "%s", v == 0 ? "Sawtooth" : v == 1 ? "Triangle" : v == 2 ? "Saw-Tri" : "");
    else if (!strcmp(f, "wave")) snprintf(b, (size_t)n, "%d %s", v + 1, s->wave_name[clampi(v, 0, PE_NWAVES - 1)]);
    else if (!strcmp(f, "s99")) snprintf(b, (size_t)n, "%+d", v - 99);
    else if (!strcmp(f, "lfof")) {
        if (v > 150) snprintf(b, (size_t)n, "%s", SYNC_NAMES[v - 151]);
        else { float hz = pe_lfo_hz(v); snprintf(b, (size_t)n, hz < 10 ? "%.2f Hz" : "%.1f Hz", hz); }
    } else if (!strcmp(f, "lfoamt")) snprintf(b, (size_t)n, v > 100 ? "%d Sync" : "%d", v > 100 ? v - 100 : v);
    else if (!strcmp(f, "dest")) snprintf(b, (size_t)n, "%s", DEST_NAMES[clampi(v, 0, 68)]);
    else if (!strcmp(f, "sdest")) snprintf(b, (size_t)n, "%s", DEST_NAMES[clampi(v, 0, 75)]);
    else if (!strcmp(f, "src")) snprintf(b, (size_t)n, "%s", SRC_NAMES[clampi(v, 0, 24)]);
    else if (!strcmp(f, "dtime")) {
        if (v > 150) snprintf(b, (size_t)n, "%s", SYNC_NAMES[v - 151]);
        else snprintf(b, (size_t)n, "%.1f ms", pe_delay_seconds(v) * 1000);
    } else if (!strcmp(f, "glide")) {
        if (v == 0) snprintf(b, (size_t)n, "Off");
        else if (v == 200) snprintf(b, (size_t)n, "Key Off");
        else if (v > 100) snprintf(b, (size_t)n, "Finger %d", v - 99);
        else snprintf(b, (size_t)n, "%d", v);
    } else if (!strcmp(f, "xpose")) { if (!v) snprintf(b, (size_t)n, "Key Off"); else snprintf(b, (size_t)n, "%+d", v - 37); }
    else if (!strcmp(f, "hpf") || !strcmp(f, "dist")) {
        if (v == 0 || v == 100) snprintf(b, (size_t)n, "Off");
        else snprintf(b, (size_t)n, "%s %d", v < 100 ? "Out" : "In", v % 100);
    } else if (!strcmp(f, "tempo")) snprintf(b, (size_t)n, "%d BPM", v);
    else if (!strcmp(f, "onoff")) snprintf(b, (size_t)n, v ? "On" : "Off");
    else if (!strncmp(f, "step", 4)) {
        if (v == 101) snprintf(b, (size_t)n, "Reset");
        else if (v == 102) snprintf(b, (size_t)n, "Rest");
        else snprintf(b, (size_t)n, "%d", v);
    } else snprintf(b, (size_t)n, "%d", v);
    if (!strcmp(f, "ashape") && v >= 3) snprintf(b, (size_t)n, "Pulse %d", v - 3);
    return (int)strlen(b) + 1;
}

static void pe_set_param(void *h, const char *k, const char *val) {
    pe_t *s = h;
    if (!strcmp(k, "state")) {
        /* "PE1 <bank> <prog> <384 hex digits> <name>" */
        int b = 0, p = 0, pos = 0;
        if (sscanf(val, "PE1 %d %d %n", &b, &p, &pos) < 2 || pos <= 0) return;
        const char *hx = val + pos;
        uint8_t tmp[NPATCH];
        for (int i = 0; i < NPATCH; i++) {
            unsigned x;
            if (sscanf(hx + 2 * i, "%2x", &x) != 1) return;
            tmp[i] = (uint8_t)x;
        }
        memcpy(s->patch, tmp, NPATCH);
        patch_clamp(s->patch);
        const char *nm = hx + 2 * NPATCH;
        if (*nm == ' ') nm++;
        snprintf(s->name, sizeof s->name, "%.*s", (int)strcspn(nm, "\n"), nm);
        s->sm_init = 0;
        int q[9];
        const char *ex = strstr(nm, "\n@ ");
        if (ex && sscanf(ex, "\n@ %d %d %d %d %d %d %d %d %d", q, q + 1, q + 2, q + 3, q + 4, q + 5, q + 6, q + 7, q + 8) == 9) {
            s->os = q[0] == 4 ? 4 : q[0] == 1 ? 1 : 2;
            q[1] = clampi(q[1], 1, MAXV);
            if (q[1] != s->nv) { all_off(s); s->nv = q[1]; }
            s->trim = clampi(q[2], 0, 30); s->seq_run = clampi(q[3], 0, 2); s->clock_src = clampi(q[4], 0, 1);
            s->fmodel = clampi(q[5], 0, 1); s->env_depth = clampi(q[6], 40, 170); s->fdrive = clampi(q[7], 0, 100); s->ftune = clampi(q[8], 0, 48);
            cal_update(s);
        }
        if (b >= 0 && b < s->nbanks && b != s->cur_bank) load_bank(s, b);
        s->cur_prog = clampi(p, 0, 127);
        s->browse_page = s->cur_prog / PROG_SLOTS;
        s->display_rev++;
        return;
    }
    int i = find_key(k);
    if (i >= 0) { set_patch_value(s, i, atoi(val)); return; }
    int x = atoi(val);
    if (!strcmp(k, "bank")) { if (x != s->cur_bank && x < s->nbanks) { load_bank(s, x); select_program(s, 0); } }
    else if (!strcmp(k, "program")) { if (x != s->cur_prog) select_program(s, x); }
    else if (!strcmp(k, "browse_bank_index")) { if (x >= 0 && x < s->nbanks && x != s->browse_bank) browse_set(s, x, 0); }
    else if (!strcmp(k, "next_browse_bank") || !strcmp(k, "prev_browse_bank")) {
        if (x) browse_set(s, (s->browse_bank + (k[0] == 'n' ? 1 : s->nbanks - 1)) % s->nbanks, 0);
    } else if (!strncmp(k, "bank_slot_", 10)) {
        int b = (s->browse_bank / BANK_SLOTS) * BANK_SLOTS + atoi(k + 10) - 1;
        if (x && b >= 0 && b < s->nbanks) browse_set(s, b, 0);
    } else if (!strncmp(k, "patch_slot_", 11)) {
        int p = s->browse_page * PROG_SLOTS + atoi(k + 11) - 1;
        if (x && p >= 0 && p < 128) {
            if (s->browse_bank != s->cur_bank) load_bank(s, s->browse_bank);
            select_program(s, p);
        }
    } else if (!strcmp(k, "patch_page_index")) { if (x >= 0 && x < PROG_PAGES) browse_set(s, s->browse_bank, x); }
    else if (!strcmp(k, "patch_page_next") || !strcmp(k, "patch_page_prev")) {
        if (x) browse_set(s, s->browse_bank, (s->browse_page + (k[11] == 'n' ? 1 : PROG_PAGES - 1)) % PROG_PAGES);
    }
    else if (!strcmp(k, "seq_run")) s->seq_run = clampi(x, 0, 2);
    else if (!strcmp(k, "clock_src")) s->clock_src = clampi(x, 0, 1);
    else if (!strcmp(k, "seq_reset")) { if (x) for (int v = 0; v < s->nv; v++) seq_reset(&s->v[v].seq); }
    else if (!strcmp(k, "trim")) s->trim = clampi(x, 0, 30);
    else if (!strcmp(k, "filter_model")) { s->fmodel = clampi(x, 0, 1); cal_update(s); }
    else if (!strcmp(k, "env_depth")) { s->env_depth = clampi(x, 40, 170); cal_update(s); }
    else if (!strcmp(k, "filter_tune")) { s->ftune = clampi(x, 0, 48); cal_update(s); }
    else if (!strcmp(k, "filter_drive")) { s->fdrive = clampi(x, 0, 100); cal_update(s); }
    else if (!strcmp(k, "quality")) s->os = clampi(x, 0, 2) == 0 ? 1 : x == 1 ? 2 : 4;
    else if (!strcmp(k, "voices")) { int n = clampi(x, 1, MAXV); if (n != s->nv) { all_off(s); s->nv = n; } }
    else if (!strcmp(k, "lfo_bpm")) s->host_bpm = (float)atof(val);
    else if (!strcmp(k, "transport")) s->transport = x;
}

static int pe_get_param(void *h, const char *k, char *b, int n) {
    pe_t *s = h;
    if (!strcmp(k, "state")) {
        int o = snprintf(b, (size_t)n, "PE1 %d %d ", s->cur_bank, s->cur_prog);
        for (int i = 0; i < NPATCH && o + 3 < n; i++) o += snprintf(b + o, (size_t)(n - o), "%02x", s->patch[i]);
        if (o < n) o += snprintf(b + o, (size_t)(n - o), " %s", s->name);
        /* the settings outside the program: absent in a Morpho-PE state, which still loads */
        if (o < n) o += snprintf(b + o, (size_t)(n - o), "\n@ %d %d %d %d %d %d %d %d %d", s->os, s->nv, s->trim, s->seq_run, s->clock_src, s->fmodel, s->env_depth, s->fdrive, s->ftune);
        return o + 1;
    }
    if (!strcmp(k, "display_rev")) return snprintf(b, (size_t)n, "%d", s->display_rev) + 1;
    size_t kl = strlen(k);
    if (kl > 8 && !strcmp(k + kl - 8, "_display")) {
        char base[64];
        snprintf(base, sizeof base, "%.*s", (int)(kl - 8), k);
        int i = find_key(base);
        if (i >= 0) return format_value(s, i, b, n);
        if (!strcmp(base, "trim")) return snprintf(b, (size_t)n, "%+d dB", s->trim - 12) + 1;
        if (!strcmp(base, "filter_tune")) return snprintf(b, (size_t)n, "%+d", s->ftune - 24) + 1;
        if (!strcmp(base, "browse_bank_index")) return snprintf(b, (size_t)n, "%d", s->browse_bank + 1) + 1;
        if (!strcmp(base, "patch_page_index")) return snprintf(b, (size_t)n, "%d", s->browse_page + 1) + 1;
        if (!strcmp(base, "bank")) return snprintf(b, (size_t)n, "%d %s", s->cur_bank + 1, s->banks[s->cur_bank].name) + 1;
        if (!strcmp(base, "program")) return snprintf(b, (size_t)n, "%03d %s", s->cur_prog + 1, s->banknames[s->cur_prog]) + 1;
        return 0;
    }
    size_t kl2 = strlen(k);
    if (kl2 > 3 && !strcmp(k + kl2 - 3, "_on")) {          /* the highlight of a tile: the browsed bank, the loaded program */
        if (!strncmp(k, "bank_slot_", 10)) return snprintf(b, (size_t)n, "%d", (s->browse_bank / BANK_SLOTS) * BANK_SLOTS + atoi(k + 10) - 1 == s->browse_bank) + 1;
        if (!strncmp(k, "patch_slot_", 11))
            return snprintf(b, (size_t)n, "%d", s->browse_bank == s->cur_bank && s->browse_page * PROG_SLOTS + atoi(k + 11) - 1 == s->cur_prog) + 1;
    }
    if (!strncmp(k, "bank_slot_", 10)) {
        int bk = (s->browse_bank / BANK_SLOTS) * BANK_SLOTS + atoi(k + 10) - 1;
        return snprintf(b, (size_t)n, "%s", bk >= 0 && bk < s->nbanks ? s->banks[bk].name : "") + 1;
    }
    if (!strncmp(k, "patch_slot_", 11)) {
        int p = s->browse_page * PROG_SLOTS + atoi(k + 11) - 1;
        if (p < 0 || p >= 128) return snprintf(b, (size_t)n, "%s", "") + 1;
        browse_names(s);
        return snprintf(b, (size_t)n, "%03d %s", p + 1, s->browsenames[p]) + 1;
    }
    if (!strcmp(k, "browse_bank_index")) return snprintf(b, (size_t)n, "%d", s->browse_bank) + 1;
    if (!strcmp(k, "browse_bank_name")) return snprintf(b, (size_t)n, "%d %s", s->browse_bank + 1, s->banks[s->browse_bank].name) + 1;
    if (!strcmp(k, "patch_page_index")) return snprintf(b, (size_t)n, "%d", s->browse_page) + 1;
    if (!strcmp(k, "patch_page_text")) return snprintf(b, (size_t)n, "PAGE %d/%d", s->browse_page + 1, PROG_PAGES) + 1;
    if (!strcmp(k, "next_browse_bank") || !strcmp(k, "prev_browse_bank") || !strcmp(k, "patch_page_next") || !strcmp(k, "patch_page_prev")) return snprintf(b, (size_t)n, "0") + 1;
    int i = find_key(k);
    if (i >= 0) return snprintf(b, (size_t)n, "%d", s->patch[i]) + 1;
    if (!strcmp(k, "bank")) return snprintf(b, (size_t)n, "%d", s->cur_bank) + 1;
    if (!strcmp(k, "program")) return snprintf(b, (size_t)n, "%d", s->cur_prog) + 1;
    if (!strcmp(k, "patch_name")) return snprintf(b, (size_t)n, "%s", s->name) + 1;
    if (!strcmp(k, "bank_name")) return snprintf(b, (size_t)n, "%s", s->banks[s->cur_bank].name) + 1;
    if (!strcmp(k, "seq_run")) return snprintf(b, (size_t)n, "%d", s->seq_run) + 1;
    if (!strcmp(k, "clock_src")) return snprintf(b, (size_t)n, "%d", s->clock_src) + 1;
    if (!strcmp(k, "seq_reset")) return snprintf(b, (size_t)n, "0") + 1;
    if (!strcmp(k, "voices")) return snprintf(b, (size_t)n, "%d", s->nv) + 1;
    if (!strcmp(k, "trim")) return snprintf(b, (size_t)n, "%d", s->trim) + 1;
    if (!strcmp(k, "filter_model")) return snprintf(b, (size_t)n, "%d", s->fmodel) + 1;
    if (!strcmp(k, "env_depth")) return snprintf(b, (size_t)n, "%d", s->env_depth) + 1;
    if (!strcmp(k, "filter_tune")) return snprintf(b, (size_t)n, "%d", s->ftune) + 1;
    if (!strcmp(k, "filter_drive")) return snprintf(b, (size_t)n, "%d", s->fdrive) + 1;
    if (!strcmp(k, "quality")) return snprintf(b, (size_t)n, "%d", s->os == 4 ? 2 : s->os == 2 ? 1 : 0) + 1;
    if (!strcmp(k, "status")) {
        int nw = 0;
        if (P(s, P_KEY_XPOSE) == 0 && !(s->seq_run == 1 || (s->seq_run == 2 && s->transport)))
            return snprintf(b, (size_t)n, "Keys off: turn on Seq Run") + 1;     /* the keyboard is off in it */
        for (int w = 0; w < PE_NWAVES; w++) nw += s->wave_from_file[w];
        return (nw ? snprintf(b, (size_t)n, "%d banks, %d waves loaded", s->nbanks, nw)
                   : snprintf(b, (size_t)n, "%d banks, open waves", s->nbanks)) + 1;
    }
    return 0;
}

static const mpc_engine_t ENGINE = {pe_create, pe_destroy, pe_midi, pe_set_param, pe_get_param, pe_render, NULL};
const mpc_engine_t *mpc_engine(void) { return &ENGINE; }
