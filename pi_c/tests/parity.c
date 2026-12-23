/* parity.c - drives the C controllers and reference generator from stdin, for
 * tests/test_c_core.py, which feeds the same inputs to the Python code and compares.
 *
 *   parity [KEY=VALUE ...]          parameters, as in heli_ctl --set
 * stdin, one command per line; each prints one line of results (%.17g):
 *   smc|sta TH W X3 ALPHA R RD RDD RDDD DT   -> u s u_eq u_sw
 *   reset                                     -> ok          (controller states)
 *   center DEG | profile MODE AMP PERIOD | bw W | snap TH    -> ok
 *   ref DT TH                                 -> r rd rdd rddd (TH = nan: no angle)
 */
#include "heli.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

int main(int argc, char **argv)
{
    Config c;
    config_defaults(&c);
    for (int i = 1; i < argc; i++) {
        char kv[256], msg[200];
        snprintf(kv, sizeof kv, "%s", argv[i]);
        char *eq = strchr(kv, '=');
        if (!eq) continue;
        *eq = 0;
        if (config_set(&c, kv, eq + 1, msg, sizeof msg) != 0) {
            fprintf(stderr, "%s\n", msg);
            return 1;
        }
    }
    CtrlState smc_st, sta_st;
    ctrl_reset(&smc_st);
    ctrl_reset(&sta_st);
    RefGen g;
    ref_init(&g, &c);
    char line[512];
    while (fgets(line, sizeof line, stdin)) {
        char cmd[16];
        if (sscanf(line, "%15s", cmd) != 1) continue;
        const char *rest = line + strlen(cmd);
        if (!strcmp(cmd, "smc") || !strcmp(cmd, "sta")) {
            CtrlIn x;
            Ref r;
            double dt;
            sscanf(rest, "%lf %lf %lf %lf %lf %lf %lf %lf %lf", &x.theta, &x.omega, &x.x3, &x.alpha, &r.r, &r.rd,
                   &r.rdd, &r.rddd, &dt);
            CtrlDiag d;
            double u = cmd[1] == 'm' ? smc_update(&c.smc, &c.model, &smc_st, &x, &r, dt, &d)
                                     : sta_update(&c.sta, &c.model, &sta_st, &x, &r, dt, &d);
            printf("%.17g %.17g %.17g %.17g\n", u, d.s, d.u_eq, d.u_sw);
        } else if (!strcmp(cmd, "reset")) {
            ctrl_reset(&smc_st);
            ctrl_reset(&sta_st);
            puts("ok");
        } else if (!strcmp(cmd, "center")) {
            ref_set_center(&g, atof(rest));
            puts("ok");
        } else if (!strcmp(cmd, "profile")) {
            char m[16];
            double amp, per;
            sscanf(rest, "%15s %lf %lf", m, &amp, &per);
            ref_set_profile(&g, !strcmp(m, "square") ? REF_SQUARE : !strcmp(m, "sine") ? REF_SINE : REF_CONST, amp, per);
            puts("ok");
        } else if (!strcmp(cmd, "bw")) {
            ref_set_bw(&g, atof(rest));
            puts("ok");
        } else if (!strcmp(cmd, "snap")) {
            ref_snap(&g, atof(rest));
            puts("ok");
        } else if (!strcmp(cmd, "ref")) {
            double dt, th;
            char ths[64];
            sscanf(rest, "%lf %63s", &dt, ths);
            th = strcmp(ths, "nan") ? atof(ths) : NAN;
            Ref r = ref_update(&g, dt, th);
            printf("%.17g %.17g %.17g %.17g\n", r.r, r.rd, r.rdd, r.rddd);
        }
        fflush(stdout);
    }
    return 0;
}
