/* config.c - parameters: compiled-in defaults, the YAML files of the Python framework,
 * live changes from the console ("set smc.lam 10") and saving.
 *
 * The C controller reads the same files as the Python code: pi/config/default.yaml, then the
 * override given with -c (usually pi/config/local.yaml, where the rig gains are saved).
 * Only the keys in PARAMS below are used; everything else in the files is ignored.
 */
#include "heli.h"

#include <ctype.h>
#include <errno.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>

typedef enum { P_DBL, P_INT, P_BOOL, P_STR, P_SWITCH, P_CTRL } PType;

typedef struct {
    const char *key;      /* full YAML path */
    PType type;
    size_t off;           /* offsetof(Config, field) */
    double lo, hi;        /* clip range for numbers; buffer size for strings */
    const char *help;
} Param;

#define O(f) offsetof(Config, f)
#define S(f) (double)sizeof(((Config *)0)->f)

/* Ranges are the same as the PARAMS tables in pi/heli/controllers (GUI sliders). */
static const Param PARAMS[] = {
    {"model.L", P_DBL, O(model.L), 0.01, 5, "m, pivot to propeller"},
    {"model.J", P_DBL, O(model.J), 1e-4, 10, "kg m^2, inertia about the pivot"},
    {"model.Mg", P_DBL, O(model.Mg), 0, 50, "N m, gravity-moment coefficient"},
    {"model.b", P_DBL, O(model.b), 0, 10, "N m s/rad, viscous friction"},
    {"model.Fmax", P_DBL, O(model.Fmax), 0.01, 100, "N, thrust at u = 1 (esc.us_max)"},
    {"model.tau_m", P_DBL, O(model.tau_m), 0.005, 5, "s, motor time constant"},

    {"link.port", P_STR, O(port), 0, S(port), "serial device of the STM32 link"},
    {"link.baud", P_INT, O(baud), 1200, 4000000, "baud rate (UART_BAUD in main.c)"},
    {"link.timeout_s", P_DBL, O(timeout_s), 0.01, 2, "no STATE packet for this long -> FAULT"},

    {"sensors.imu_processing", P_STR, O(imu_processing), 0, S(imu_processing), "must be external_angle"},
    {"sensors.external_angle.theta_scale_deg", P_DBL, O(theta_scale_deg), 1e-6, 10, "deg per count"},
    {"sensors.external_angle.omega_scale_dps", P_DBL, O(omega_scale_dps), 1e-6, 10, "deg/s per count"},
    {"sensors.external_angle.alpha_scale_dps2", P_DBL, O(alpha_scale_dps2), 1e-6, 100, "deg/s^2 per count"},

    {"esc.us_off", P_INT, O(us_off), 800, 2200, "us, motor stopped / arming pulse"},
    {"esc.us_min", P_INT, O(us_min), 800, 2200, "us at u = 0 (motor just spinning)"},
    {"esc.us_max", P_INT, O(us_max), 800, 2200, "us at u = 1 (<= PWM_MAX_US in main.c)"},

    {"limits.theta_min_deg", P_DBL, O(theta_min_deg), -180, 360, "below -> FAULT while running"},
    {"limits.theta_max_deg", P_DBL, O(theta_max_deg), -180, 360, "above -> FAULT while running"},
    {"limits.u_max", P_DBL, O(u_max), 0, 1, "cap on the controller output"},

    {"reference.bandwidth_rad_s", P_DBL, O(bw), 0.1, 50, "3rd-order prefilter bandwidth"},
    {"reference.liftoff_bandwidth_rad_s", P_DBL, O(liftoff_bw), 0, 50, "prefilter cap until first arrival"},
    {"reference.exact_sine", P_BOOL, O(exact_sine), 0, 1, "sine bypasses the prefilter"},
    {"reference.max_lead_deg", P_DBL, O(max_lead_deg), 0, 180, "governor: r leads theta by at most this"},
    {"reference.default_deg", P_DBL, O(default_deg), -180, 360, "setpoint at start-up"},

    {"controller", P_CTRL, O(controller), 0, 0, "smc | sta | manual"},

    {"controllers.smc.lam", P_DBL, O(smc.lam), 0.2, 20, "surface pole: s = e'' + 2 lam e' + lam^2 e"},
    {"controllers.smc.k", P_DBL, O(smc.k), 0, 500, "switching gain (rad/s^3)"},
    {"controllers.smc.switch", P_SWITCH, O(smc.sw), 0, 0, "sat | tanh | power"},
    {"controllers.smc.phi", P_DBL, O(smc.phi), 0, 100, "boundary layer / scale of s"},
    {"controllers.smc.alpha", P_DBL, O(smc.alpha), 0.05, 1, "power-rate exponent"},
    {"controllers.smc.ki", P_DBL, O(smc.ki), 0, 200, "integral of e in s, keep < 2 lam^3"},
    {"controllers.smc.x3_min", P_DBL, O(smc.x3_min), 0.05, 0.9, "clamp of x3 inside G(x)"},
    {"controllers.smc.acc_meas", P_DBL, O(smc.acc_meas), 0, 1, "weight of the measured theta''"},
    {"controllers.smc.u_lpf_hz", P_DBL, O(smc.u_lpf_hz), 0, 50, "low-pass on u (0 = off)"},
    {"controllers.smc.e_max_deg", P_DBL, O(smc.e_max_deg), 0, 45, "clamp on |e| inside s (0 = off)"},

    {"controllers.sta.lam", P_DBL, O(sta.lam), 0.2, 20, "surface pole"},
    {"controllers.sta.k1", P_DBL, O(sta.k1), 0, 200, "gain on sqrt|s| sgn(s)"},
    {"controllers.sta.k2", P_DBL, O(sta.k2), 0, 2000, "integral gain v' = -k2 sgn(s)"},
    {"controllers.sta.phi", P_DBL, O(sta.phi), 0, 50, "linear zone around s = 0"},
    {"controllers.sta.v_max", P_DBL, O(sta.v_max), 0, 1000, "clamp on v"},
    {"controllers.sta.ki", P_DBL, O(sta.ki), 0, 200, "integral of e in s"},
    {"controllers.sta.x3_min", P_DBL, O(sta.x3_min), 0.05, 0.9, "clamp of x3 inside G(x)"},
    {"controllers.sta.acc_meas", P_DBL, O(sta.acc_meas), 0, 1, "weight of the measured theta''"},
    {"controllers.sta.u_lpf_hz", P_DBL, O(sta.u_lpf_hz), 0, 50, "low-pass on u (0 = off)"},

    {"controllers.manual.u", P_DBL, O(manual_u), 0, 1, "open-loop motor command"},

    {"log.dir", P_STR, O(log_dir), 0, S(log_dir), "CSV log folder (relative to pi_c/)"},
    {"log.auto", P_BOOL, O(log_auto), 0, 1, "log every RUNNING session"},
    {"gui.telemetry_hz", P_DBL, O(telemetry_hz), 1, 200, "UDP sample rate for the GUI bridge"},

    {"sim.rate_hz", P_DBL, O(sim_rate_hz), 10, 1000, "emulated STM32 sample rate"},
    {"sim.realtime", P_BOOL, O(sim_realtime), 0, 1, "false = run as fast as the loop answers"},
    {"sim.arm_time_s", P_DBL, O(sim_arm_time_s), 0, 10, "ESC arming time"},
    {"sim.theta0_deg", P_DBL, O(sim_theta0_deg), -180, 360, "start angle"},
    {"sim.stop_min_deg", P_DBL, O(sim_stop_min_deg), -180, 360, "lower mechanical stop"},
    {"sim.stop_max_deg", P_DBL, O(sim_stop_max_deg), -180, 360, "upper mechanical stop"},
    {"sim.mismatch.J", P_DBL, O(mm_J), 0.1, 10, "true J = model J * this"},
    {"sim.mismatch.b", P_DBL, O(mm_b), 0.1, 10, "true b = model b * this"},
    {"sim.mismatch.Fmax", P_DBL, O(mm_Fmax), 0.1, 10, "true Fmax = model Fmax * this"},
    {"sim.mismatch.tau_m", P_DBL, O(mm_tau_m), 0.1, 10, "true tau_m = model tau_m * this"},
};
#define NPARAMS (sizeof PARAMS / sizeof PARAMS[0])

/* Defaults = pi/config/default.yaml (PR 2). The rig values live in config/local.yaml (-c). */
void config_defaults(Config *c)
{
    memset(c, 0, sizeof *c);
    c->model = (Model){.L = 0.72, .J = 0.0753, .Mg = 1.188, .b = 0.060, .Fmax = 2.8, .tau_m = 0.16};
    snprintf(c->port, sizeof c->port, "/dev/serial0");
    c->baud = 115200;
    c->timeout_s = 0.05;
    snprintf(c->imu_processing, sizeof c->imu_processing, "external_angle");
    c->theta_scale_deg = 0.01;
    c->omega_scale_dps = 0.01;
    c->alpha_scale_dps2 = 0.1;
    c->us_off = 1000;
    c->us_min = 1080;
    c->us_max = 1250;
    c->theta_min_deg = 30;
    c->theta_max_deg = 135;
    c->u_max = 1.0;
    c->bw = 3.0;
    c->liftoff_bw = 2.0;
    c->exact_sine = true;
    c->max_lead_deg = 10;
    c->default_deg = 70;
    c->controller = CTRL_SMC;
    c->smc = (SmcGains){.lam = 5, .k = 100, .phi = 10, .alpha = 0.7, .ki = 15, .x3_min = 0.25,
                        .acc_meas = 0, .u_lpf_hz = 10, .e_max_deg = 0, .sw = SW_SAT};
    c->sta = (StaGains){.lam = 4, .k1 = 20, .k2 = 60, .phi = 2, .v_max = 150, .ki = 10,
                        .x3_min = 0.25, .acc_meas = 0, .u_lpf_hz = 0};
    c->manual_u = 0;
    snprintf(c->log_dir, sizeof c->log_dir, "logs");
    c->log_auto = true;
    c->telemetry_hz = 50;
    c->sim_rate_hz = 100;
    c->sim_realtime = true;
    c->sim_arm_time_s = 2.0;
    c->sim_theta0_deg = 40;
    c->sim_stop_min_deg = 40;
    c->sim_stop_max_deg = 140;
    c->mm_J = 1.10;
    c->mm_b = 1.30;
    c->mm_Fmax = 0.92;
    c->mm_tau_m = 1.15;
}

/* ------------------------------------------------------------------ names */
static const char *CTRL_NAMES[] = {"smc", "sta", "manual"};
static const char *SW_NAMES[] = {"sat", "tanh", "power"};
static const char *MODE_NAMES[] = {"const", "square", "sine"};
static const char *STATE_NAMES[] = {"DISARMED", "ARMING", "ARMED", "RUNNING", "FAULT"};

const char *ctrl_name(int id) { return (id >= 0 && id < CTRL_COUNT) ? CTRL_NAMES[id] : "?"; }
const char *switch_name(int k) { return (k >= 0 && k <= SW_POWER) ? SW_NAMES[k] : "?"; }
const char *mode_name(int m) { return (m >= 0 && m <= REF_SINE) ? MODE_NAMES[m] : "?"; }
const char *state_name(RunState s) { return ((int)s >= 0 && s <= ST_FAULT) ? STATE_NAMES[s] : "?"; }

int ctrl_from_name(const char *s)
{
    for (int i = 0; i < CTRL_COUNT; i++)
        if (strcmp(s, CTRL_NAMES[i]) == 0) return i;
    return -1;
}

static int switch_from_name(const char *s)
{
    for (int i = 0; i <= SW_POWER; i++)
        if (strcmp(s, SW_NAMES[i]) == 0) return i;
    return -1;
}

/* ------------------------------------------------------------------ set / get */
static const Param *find_param(const char *key)
{
    char alt[160];
    for (size_t i = 0; i < NPARAMS; i++)
        if (strcmp(PARAMS[i].key, key) == 0) return &PARAMS[i];
    /* short forms: "smc.lam" -> "controllers.smc.lam" */
    snprintf(alt, sizeof alt, "controllers.%s", key);
    for (size_t i = 0; i < NPARAMS; i++)
        if (strcmp(PARAMS[i].key, alt) == 0) return &PARAMS[i];
    return NULL;
}

static bool parse_bool(const char *v, bool *out)
{
    if (!strcasecmp(v, "true") || !strcasecmp(v, "yes") || !strcasecmp(v, "on") || !strcmp(v, "1")) {
        *out = true;
        return true;
    }
    if (!strcasecmp(v, "false") || !strcasecmp(v, "no") || !strcasecmp(v, "off") || !strcmp(v, "0")) {
        *out = false;
        return true;
    }
    return false;
}

static int apply(Config *c, const Param *p, const char *val, char *msg, size_t msglen)
{
    char *base = (char *)c + p->off;
    char *end;
    switch (p->type) {
    case P_DBL:
    case P_INT: {
        errno = 0;
        double v = strtod(val, &end);
        if (end == val || errno || !isfinite(v)) {
            snprintf(msg, msglen, "%s: not a number: %s", p->key, val);
            return -1;
        }
        v = clampd(v, p->lo, p->hi);
        if (p->type == P_DBL) *(double *)base = v;
        else *(int *)base = (int)lround(v);
        return 0;
    }
    case P_BOOL: {
        bool b;
        if (!parse_bool(val, &b)) {
            snprintf(msg, msglen, "%s: expected true/false: %s", p->key, val);
            return -1;
        }
        *(bool *)base = b;
        return 0;
    }
    case P_STR:
        snprintf(base, (size_t)p->hi, "%s", val);
        return 0;
    case P_SWITCH: {
        int k = switch_from_name(val);
        if (k < 0) {
            snprintf(msg, msglen, "%s: expected sat | tanh | power", p->key);
            return -1;
        }
        *(int *)base = k;
        return 0;
    }
    case P_CTRL: {
        int k = ctrl_from_name(val);
        if (k < 0) {   /* e.g. "pid": the C version has smc, sta and manual */
            snprintf(msg, msglen, "controller %s is not in the C version, using smc", val);
            k = CTRL_SMC;
        }
        *(int *)base = k;
        return 0;
    }
    }
    return -1;
}

int config_set(Config *c, const char *key, const char *val, char *msg, size_t msglen)
{
    const Param *p = find_param(key);
    if (msg && msglen) msg[0] = 0;
    if (!p) {
        if (msg) snprintf(msg, msglen, "unknown parameter %s (try: params)", key);
        return -1;
    }
    char tmp[160];
    return apply(c, p, val, msg ? msg : tmp, msg ? msglen : sizeof tmp);
}

static void format_value(const Config *c, const Param *p, char *out, size_t n)
{
    const char *base = (const char *)c + p->off;
    switch (p->type) {
    case P_DBL: snprintf(out, n, "%.6g", *(const double *)base); break;
    case P_INT: snprintf(out, n, "%d", *(const int *)base); break;
    case P_BOOL: snprintf(out, n, "%s", *(const bool *)base ? "true" : "false"); break;
    case P_STR: snprintf(out, n, "%s", base); break;
    case P_SWITCH: snprintf(out, n, "%s", switch_name(*(const int *)base)); break;
    case P_CTRL: snprintf(out, n, "%s", ctrl_name(*(const int *)base)); break;
    }
}

int config_get(const Config *c, const char *key, char *out, size_t outlen)
{
    const Param *p = find_param(key);
    if (!p) return -1;
    format_value(c, p, out, outlen);
    return 0;
}

void config_print(const Config *c, FILE *f, const char *prefix)
{
    char v[160];
    for (size_t i = 0; i < NPARAMS; i++) {
        const Param *p = &PARAMS[i];
        if (prefix && *prefix && !strstr(p->key, prefix)) continue;
        format_value(c, p, v, sizeof v);
        fprintf(f, "  %-42s %-14s %s\n", p->key, v, p->help);
    }
}

void config_gains_json(const Config *c, int ctrl, char *out, size_t outlen)
{
    char pre[32], v[160];
    size_t n = 0;
    snprintf(pre, sizeof pre, "controllers.%s.", ctrl_name(ctrl));
    n += (size_t)snprintf(out + n, outlen - n, "{");
    bool first = true;
    for (size_t i = 0; i < NPARAMS && n < outlen; i++) {
        const Param *p = &PARAMS[i];
        if (strncmp(p->key, pre, strlen(pre)) != 0) continue;
        format_value(c, p, v, sizeof v);
        bool quote = p->type == P_SWITCH || p->type == P_STR;
        n += (size_t)snprintf(out + n, outlen - n, "%s\"%s\":%s%s%s", first ? "" : ",",
                              p->key + strlen(pre), quote ? "\"" : "", v, quote ? "\"" : "");
        first = false;
    }
    if (n < outlen) snprintf(out + n, outlen - n, "}");
}

/* ------------------------------------------------------------------ YAML subset reader
 * Handles what the files in pi/config and yaml.safe_dump produce for this project: nested block
 * mappings of scalars, "# comments", quoted strings. Lists and flow style are skipped. */
static char *trim(char *s)
{
    while (isspace((unsigned char)*s)) s++;
    char *e = s + strlen(s);
    while (e > s && isspace((unsigned char)e[-1])) *--e = 0;
    return s;
}

static void strip_comment(char *s)
{
    char q = 0;
    for (char *p = s; *p; p++) {
        if (q) {
            if (*p == q) q = 0;
        } else if (*p == '\'' || *p == '"') {
            q = *p;
        } else if (*p == '#' && (p == s || isspace((unsigned char)p[-1]))) {
            *p = 0;
            return;
        }
    }
}

int config_load_yaml(Config *c, const char *path, char *err, size_t errlen)
{
    FILE *f = fopen(path, "r");
    if (!f) {
        if (err) snprintf(err, errlen, "%s: %s", path, strerror(errno));
        return -1;
    }
    struct { int indent; char key[64]; } stack[8];
    int depth = 0, applied = 0;
    char line[512];
    while (fgets(line, sizeof line, f)) {
        strip_comment(line);
        int indent = 0;
        while (line[indent] == ' ') indent++;
        char *s = trim(line);
        if (!*s || *s == '-' || strcmp(s, "---") == 0) continue;
        char *colon = strchr(s, ':');
        if (!colon) continue;
        *colon = 0;
        char *key = trim(s), *val = trim(colon + 1);
        while (depth > 0 && stack[depth - 1].indent >= indent) depth--;
        if (!*val) {                                   /* "section:" opens a nested map */
            if (depth < 8) {
                stack[depth].indent = indent;
                snprintf(stack[depth].key, sizeof stack[depth].key, "%s", key);
                depth++;
            }
            continue;
        }
        size_t vl = strlen(val);
        if (vl >= 2 && (val[0] == '\'' || val[0] == '"') && val[vl - 1] == val[0]) {
            val[vl - 1] = 0;
            val++;
        }
        char full[256] = "";
        size_t n = 0;
        for (int i = 0; i < depth; i++) n += (size_t)snprintf(full + n, sizeof full - n, "%s.", stack[i].key);
        snprintf(full + n, sizeof full - n, "%s", key);
        const Param *p = find_param(full);
        if (!p || strncmp(p->key, full, strlen(full)) != 0) continue;   /* exact keys only here */
        char msg[160];
        if (apply(c, p, val, msg, sizeof msg) == 0) applied++;
        else if (msg[0]) fprintf(stderr, "config %s: %s\n", path, msg);
    }
    fclose(f);
    return applied;
}

/* Writes every parameter as nested YAML; the Python code can read the file with -c too. */
int config_save_yaml(const Config *c, const char *path)
{
    FILE *f = fopen(path, "w");
    if (!f) return -1;
    fprintf(f, "# written by the C controller (pi_c); load with -c\n");
    char prev[8][64];
    int pdepth = 0;
    char v[160];
    for (size_t i = 0; i < NPARAMS; i++) {
        const Param *p = &PARAMS[i];
        char parts[8][64];
        int np = 0;
        char tmp[256];
        snprintf(tmp, sizeof tmp, "%s", p->key);
        for (char *tok = strtok(tmp, "."); tok && np < 8; tok = strtok(NULL, "."))
            snprintf(parts[np++], sizeof parts[0], "%s", tok);
        int same = 0;
        while (same < pdepth && same < np - 1 && strcmp(prev[same], parts[same]) == 0) same++;
        for (int d = same; d < np - 1; d++) {
            fprintf(f, "%*s%s:\n", 2 * d, "", parts[d]);
            snprintf(prev[d], sizeof prev[d], "%s", parts[d]);
        }
        pdepth = np - 1;
        format_value(c, p, v, sizeof v);
        fprintf(f, "%*s%s: %s\n", 2 * (np - 1), "", parts[np - 1], v);
    }
    return fclose(f);
}
