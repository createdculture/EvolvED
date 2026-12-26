/* Random programs, every quality, model and voice count: output must stay finite and bounded, and a saved state must restore. */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "engine.h"
#include "patch_tab.h"
void mpc_engine_float(void *, const float *, float *, int);
int main(void) {
    const mpc_engine_t *E = mpc_engine(); void *h = E->create(NULL); float o[256], pk = 0; int bad = 0; srand(7); char b[16], st[2048], s2[2048];
    #define S(k, v) (snprintf(b, sizeof b, "%d", (int)(v)), E->set_param(h, k, b))
    for (int t = 0; t < 1500; t++) {
        for (int i = 0; i < NPATCH; i++) if (rand() % 3 == 0) S(PTAB[i].key, PTAB[i].min + rand() % (PTAB[i].max - PTAB[i].min + 1));
        S("quality", rand() % 3); S("voices", 1 + rand() % 8); S("filter_model", rand() % 2); S("env_depth", 40 + rand() % 131);
        S("filter_drive", rand() % 101); S("filter_tune", rand() % 49); S("seq_run", rand() % 3);
        for (int n = 0; n < 4; n++) { uint8_t m[3] = {rand() % 3 ? 0x90 : 0x80, rand() % 128, rand() % 128}; E->midi(h, m, 3); }
        for (int k = 0; k < 20; k++) { mpc_engine_float(h, NULL, o, 128); for (int i = 0; i < 256; i++) { if (!isfinite(o[i]) || fabsf(o[i]) > 1.0001f) bad++; else if (fabsf(o[i]) > pk) pk = fabsf(o[i]); } }
        if (bad) { printf("FAIL at %d\n", t); return 1; }
    }
    E->get_param(h, "state", st, sizeof st);
    void *h2 = E->create(NULL); E->set_param(h2, "state", st); E->get_param(h2, "state", s2, sizeof s2);
    E->destroy(h); E->destroy(h2);
    printf("finite, peak %.3f; state round trip %s\n", pk, strcmp(st, s2) ? "FAIL" : "ok");
    return strcmp(st, s2) != 0;
}
