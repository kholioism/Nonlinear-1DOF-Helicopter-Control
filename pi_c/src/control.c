/* control.c - the control thread: one tick per STATE packet, and the run-state machine.
 *
 * Each tick (port of pi/heli/runtime.py, ControlLoop.step):
 *   wait for the next STATE packet (timeout -> link fault)
 *   -> estimator (theta, theta', theta'' from the STM32, motor-speed observer x3)
 *   -> supervisor (state machine below, STM32 fault flags, soft angle limits)
 *   -> reference generator -> controller (smc | sta | manual) -> COMMAND packet
 *   -> log row (to the logger thread) and status snapshot (to the status thread)
 *
 * The STM32 sets the timing: the loop runs once per packet, so Linux jitter delays a tick but
 * never accumulates. This thread runs with SCHED_FIFO priority and is pinned to CPU 3 when it
 * is allowed to (sudo or CAP_SYS_NICE).
 *
 * Run states (the FSA; transitions in brackets):
 *   DISARMED --[arm, IMU ok, angle known]--> ARMING --[STM32 reports ARMED]--> ARMED
 *   ARMED --[start]--> RUNNING --[stop]--> ARMED
 *   ARMING / ARMED / RUNNING --[disarm]--> DISARMED
 *   any armed state --[fault]--> FAULT --[reset]--> DISARMED
 * Faults: no STATE packet for link.timeout_s, STM32 watchdog or angle-limit flag, STM32 disarmed
 * on its own, IMU lost for 10 ticks, angle outside limits.theta_min/max_deg while RUNNING,
 * STM32 not armed 4 s after arm.
 *
 * Only this thread touches the configuration, controllers and reference; other threads send
 * text commands through the cmds ring (see the help text below).
 */
#define _GNU_SOURCE
#include "app.h"

#include <ctype.h>
#include <math.h>
#include <sched.h>
#include <stdarg.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <sys/mman.h>
#include <unistd.h>

#define ARMING_TIMEOUT_S 4.0

typedef struct {
    App *a;
    Config *c;
    RunState state;
    char fault_msg[160];
    bool clear_fault_pending, latch_hint;
    uint16_t seq;
    double sent_at[256];
    uint16_t sent_seq[256];
    bool have_t, have_pkt, logging, gains_dirty;
    uint32_t last_t_us;
    double t, u, rtt_ms, compute_ms, compute_max_ms, arming_since, no_pkt_since, last_no_pkt_msg;
    double dt_hist[200];
    int dt_n, dt_i, imu_bad_ticks, ctrl;
    unsigned long tick;
    CtrlDiag diag;
    Est est;
    RefGen ref;
    Ref r;
    CtrlState cs[CTRL_COUNT];
    StateMsg pkt;
} Ctl;

static const char *HELP[] = {
    "commands:",
    "  arm | start | stop | disarm (or d) | reset        run states",
    "  r <deg>                                            setpoint (0 = hanging, 90 = horizontal)",
    "  mode const|square|sine [amp_deg] [period_s]        reference profile",
    "  bw <rad/s>                                         prefilter bandwidth",
    "  ctrl smc|sta|manual                                select controller (not while running)",
    "  set <param> <value>                                e.g. set smc.lam 10, set model.Fmax 4",
    "  u <0..1>                                           manual throttle (ctrl manual)",
    "  params [filter]                                    list parameters, e.g. params smc",
    "  log start [note] | log stop                        CSV logging (auto while running)",
    "  save [file.yaml]                                   write every parameter (default pi/config/local_c.yaml)",
    "  push <N m> [s]                                     (sim) torque disturbance, 0.3 s by default",
    "  status | quiet | verbose | help | quit",
    NULL,
};

static void say(Ctl *k, const char *fmt, ...) __attribute__((format(printf, 2, 3)));
static void say(Ctl *k, const char *fmt, ...)
{
    char text[180];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(text, sizeof text, fmt, ap);
    va_end(ap);
    app_msg(k->a, "[%7.2f] %s", k->t, text);
    if (k->logging) {
        LogItem it = {.kind = LOG_EVENT, .t = k->t};
        snprintf(it.text, sizeof it.text, "%s", text);
        ring_push(&k->a->logq, &it);
    }
}

static int u_to_us(const Config *c, double u) { return (int)lround(c->us_min + u * (c->us_max - c->us_min)); }

static double us_to_u(const Config *c, int us)
{
    if (us <= c->us_min) return 0.0;
    return fmin(1.0, (double)(us - c->us_min) / (c->us_max - c->us_min));
}

static void log_start(Ctl *k, const char *note)
{
    LogItem it = {.kind = LOG_START, .ctrl = k->ctrl, .t = k->t};
    it.cfg = malloc(sizeof(Config));
    if (!it.cfg) return;
    *it.cfg = *k->c;
    snprintf(it.text, sizeof it.text, "%s", note ? note : "");
    if (!ring_push(&k->a->logq, &it)) {
        free(it.cfg);
        return;
    }
    k->logging = true;
}

static void log_stop(Ctl *k)
{
    if (!k->logging) return;
    LogItem it = {.kind = LOG_STOP};
    ring_push(&k->a->logq, &it);
    k->logging = false;
}

static void leave_running(Ctl *k)
{
    if (k->c->log_auto) log_stop(k);
}

static void fault(Ctl *k, const char *fmt, ...) __attribute__((format(printf, 2, 3)));
static void fault(Ctl *k, const char *fmt, ...)
{
    if (k->state == ST_FAULT) return;
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(k->fault_msg, sizeof k->fault_msg, fmt, ap);
    va_end(ap);
    bool was_running = k->state == ST_RUNNING;
    k->state = ST_FAULT;
    say(k, "FAULT: %s (motor stopped; type reset)", k->fault_msg);
    if (was_running) leave_running(k);
}

static void enter_running(Ctl *k)
{
    ctrl_reset(&k->cs[k->ctrl]);
    ref_snap(&k->ref, k->est.theta);
    k->state = ST_RUNNING;
    if (k->c->log_auto && !k->logging) log_start(k, "");
    char g[512];
    config_gains_json(k->c, k->ctrl, g, sizeof g);
    say(k, "RUNNING %s %s", ctrl_name(k->ctrl), g);
}

/* reference settings that can change live */
static void sync_reference(Ctl *k)
{
    k->ref.wr = k->c->bw;
    k->ref.liftoff_wr = k->c->liftoff_bw;
    k->ref.max_lead = k->c->max_lead_deg * DEG2RAD;
    k->ref.exact_sine = k->c->exact_sine;
}

static void print_lines(Ctl *k, const char *buf)
{
    const char *p = buf;
    while (*p) {
        const char *nl = strchr(p, '\n');
        size_t n = nl ? (size_t)(nl - p) : strlen(p);
        app_msg(k->a, "%.*s", (int)(n < 190 ? n : 190), p);
        p += n + (nl ? 1 : 0);
    }
}

/* ------------------------------------------------------------------ commands */
static void handle(Ctl *k, char *line)
{
    char *tok[8] = {0}, *save = NULL;
    int n = 0;
    char copy[256];
    snprintf(copy, sizeof copy, "%s", line);
    for (char *t = strtok_r(copy, " \t\r\n", &save); t && n < 8; t = strtok_r(NULL, " \t\r\n", &save)) tok[n++] = t;
    if (n == 0) return;
    for (char *p = tok[0]; *p; p++) *p = (char)tolower((unsigned char)*p);
    const char *cmd = tok[0];
    Config *c = k->c;
    RunState st = k->state;
    char msg[200];

    if (!strcmp(cmd, "arm")) {
        if (st != ST_DISARMED) { say(k, "arm ignored: state %s", state_name(st)); return; }
        if (!k->have_pkt) { say(k, "arm ignored: no packets from the STM32 (check wiring, port, firmware)"); return; }
        if (!(k->pkt.flags & SF_IMU_OK)) { say(k, "arm ignored: STM32 reports the IMU is not ok"); return; }
        if (!k->est.valid) { say(k, "arm ignored: no angle from the STM32 yet"); return; }
        if (k->pkt.flags & (SF_WATCHDOG | SF_ANGLE_LIMIT))
            { say(k, "arm ignored: the STM32 has a latched fault (flags 0x%02x); type reset first", k->pkt.flags); return; }
        k->state = ST_ARMING;
        k->arming_since = k->t;
        say(k, "arming ESC (2 s at idle)");
    } else if (!strcmp(cmd, "disarm") || !strcmp(cmd, "d") || !strcmp(cmd, "kill")) {
        if (st == ST_RUNNING) leave_running(k);
        if (st != ST_FAULT) {
            k->state = ST_DISARMED;
            say(k, "disarmed");
        }
    } else if (!strcmp(cmd, "start")) {
        if (st != ST_ARMED) { say(k, "start ignored: arm first (state %s)", state_name(st)); return; }
        enter_running(k);
    } else if (!strcmp(cmd, "stop")) {
        if (st == ST_RUNNING) {
            leave_running(k);
            k->state = ST_ARMED;
            say(k, "stopped (still armed)");
        }
    } else if (!strcmp(cmd, "reset")) {
        if (st == ST_FAULT || st == ST_DISARMED) {   /* DISARMED: clears a latch left on the STM32 */
            k->state = ST_DISARMED;
            k->fault_msg[0] = 0;
            k->clear_fault_pending = true;
            k->latch_hint = false;
            say(k, "fault cleared");
        }
    } else if (!strcmp(cmd, "ctrl") || !strcmp(cmd, "select")) {
        int id = n > 1 ? ctrl_from_name(tok[1]) : -1;
        if (id < 0) { say(k, "usage: ctrl smc|sta|manual"); return; }
        if (st == ST_RUNNING) { say(k, "stop before switching controller"); return; }
        k->ctrl = id;
        c->controller = id;
        say(k, "controller -> %s", ctrl_name(id));
    } else if (!strcmp(cmd, "set")) {
        if (n < 3) { say(k, "usage: set <param> <value>   (params lists them)"); return; }
        if (config_set(c, tok[1], tok[2], msg, sizeof msg) != 0) { say(k, "%s", msg); return; }
        if (msg[0]) say(k, "%s", msg);
        char v[160];
        config_get(c, tok[1], v, sizeof v);
        if (strstr(tok[1], "reference.")) sync_reference(k);
        k->gains_dirty = true;
        say(k, "%s = %s", tok[1], v);
    } else if (!strcmp(cmd, "u")) {
        if (n < 2) { say(k, "usage: u <0..1>"); return; }
        config_set(c, "controllers.manual.u", tok[1], msg, sizeof msg);
        k->gains_dirty = true;
        say(k, "manual u = %.3f", c->manual_u);
    } else if (!strcmp(cmd, "r") || !strcmp(cmd, "ref")) {
        if (n < 2) { say(k, "usage: r <deg>"); return; }
        double deg = atof(tok[1]);
        ref_set_center(&k->ref, deg);
        say(k, "setpoint %.1f deg", deg);
    } else if (!strcmp(cmd, "mode")) {
        int m = n > 1 ? (!strcmp(tok[1], "const") ? REF_CONST : !strcmp(tok[1], "square") ? REF_SQUARE
                         : !strcmp(tok[1], "sine") ? REF_SINE : -1) : -1;
        if (m < 0) { say(k, "usage: mode const|square|sine [amp_deg] [period_s]"); return; }
        ref_set_profile(&k->ref, m, n > 2 ? atof(tok[2]) : NAN, n > 3 ? atof(tok[3]) : NAN);
        say(k, "reference %s, amplitude %.1f deg, period %.1f s", mode_name(m), k->ref.amp * RAD2DEG, k->ref.period);
    } else if (!strcmp(cmd, "bw")) {
        if (n < 2) { say(k, "usage: bw <rad/s>"); return; }
        ref_set_bw(&k->ref, atof(tok[1]));
        c->bw = k->ref.wr;
        say(k, "prefilter bandwidth %.2f rad/s", k->ref.wr);
    } else if (!strcmp(cmd, "params") || !strcmp(cmd, "get")) {
        char *buf = NULL;
        size_t len = 0;
        FILE *f = open_memstream(&buf, &len);
        if (!f) return;
        config_print(c, f, n > 1 ? tok[1] : NULL);
        fclose(f);
        print_lines(k, buf);
        free(buf);
    } else if (!strcmp(cmd, "log")) {
        if (n > 1 && !strcmp(tok[1], "start")) {
            const char *note = strstr(line, "start");
            note = note ? note + 5 : "";
            while (*note == ' ') note++;
            log_stop(k);
            log_start(k, note);
        } else if (n > 1 && !strcmp(tok[1], "stop")) {
            log_stop(k);
        } else {
            say(k, "usage: log start [note] | log stop");
        }
    } else if (!strcmp(cmd, "save")) {
        char path[PATH_MAX + 64];
        if (n > 1) snprintf(path, sizeof path, "%s", tok[1]);
        else snprintf(path, sizeof path, "%s", k->a->save_path);
        if (config_save_yaml(c, path) == 0) say(k, "saved every parameter -> %s (load it with -c)", path);
        else say(k, "save failed: %s", path);
    } else if (!strcmp(cmd, "push") || !strcmp(cmd, "disturb")) {
        if (!k->a->simp) { say(k, "%s only works with --sim", cmd); return; }
        double nm = n > 1 ? atof(tok[1]) : 0.3;
        double secs = !strcmp(cmd, "push") ? (n > 2 ? atof(tok[2]) : 0.3) : 0;
        sim_disturb(k->a->simp, nm, secs);
        say(k, "disturbance %.2f N m%s", nm, secs > 0 ? " (pulse)" : "");
    } else if (!strcmp(cmd, "help") || !strcmp(cmd, "?")) {
        for (int i = 0; HELP[i]; i++) app_msg(k->a, "%s", HELP[i]);
    } else {
        say(k, "unknown command '%s' (type help)", cmd);
    }
}

/* ------------------------------------------------------------------ one tick */
static void send_cmd(Ctl *k, int us)
{
    uint8_t flags = (k->state == ST_ARMING || k->state == ST_ARMED || k->state == ST_RUNNING) ? CF_ARM : 0;
    if (k->clear_fault_pending) flags |= CF_CLEAR_FAULT;
    k->seq++;
    k->sent_at[k->seq & 255] = now_s();
    k->sent_seq[k->seq & 255] = k->seq;
    link_send_command(&k->a->link, k->seq, (uint16_t)us, flags);
}

static void publish(Ctl *k, const Sample *row)
{
    App *a = k->a;
    double mean = 0, mx = 0;
    for (int i = 0; i < k->dt_n; i++) {
        mean += k->dt_hist[i];
        mx = fmax(mx, k->dt_hist[i]);
    }
    mean = k->dt_n ? mean / k->dt_n : 0.01;
    pthread_mutex_lock(&a->status_lock);
    Status *s = &a->status;
    s->state = k->state;
    snprintf(s->fault, sizeof s->fault, "%s", k->fault_msg);
    s->ctrl = k->ctrl;
    s->t = k->t;
    if (row) {
        s->theta = row->theta;
        s->omega = row->omega;
        s->x3 = row->x3;
        s->r = row->r;
        s->u = row->u;
        s->s = row->s;
        s->alpha = row->alpha;
        s->esc_us = row->esc_us;
        s->flags = row->flags;
    }
    s->rate_hz = 1.0 / mean;
    s->dt_max_ms = mx * 1e3;
    s->rtt_ms = k->rtt_ms;
    s->compute_ms = k->compute_ms;
    s->compute_max_ms = k->compute_max_ms;
    s->crc_errors = atomic_load(&a->link.crc_errors);
    s->dropped = atomic_load(&a->link.dropped);
    s->frames = atomic_load(&a->link.frames);
    s->log_dropped = a->logq.dropped;
    s->link_ok = k->have_pkt && now_s() - k->no_pkt_since < 0.5;
    s->logging = k->logging;
    s->ref_mode = k->ref.mode;
    s->ref_deg = k->ref.center * RAD2DEG;
    s->ref_amp_deg = k->ref.amp * RAD2DEG;
    s->ref_period_s = k->ref.period;
    s->ref_bw = k->ref.wr;
    if (k->gains_dirty) {
        for (int i = 0; i < CTRL_COUNT; i++) config_gains_json(k->c, i, s->gains_json[i], sizeof s->gains_json[i]);
        s->model = k->c->model;
        k->gains_dirty = false;
    }
    s->version++;
    pthread_mutex_unlock(&a->status_lock);
}

static void step(Ctl *k)
{
    App *a = k->a;
    Config *c = k->c;
    Cmd cmd;
    while (ring_pop(&a->cmds, &cmd, 0)) handle(k, cmd.line);

    StateMsg pkt;
    if (!link_wait_state(&a->link, &pkt, c->timeout_s)) {
        if (k->state == ST_ARMING || k->state == ST_ARMED || k->state == ST_RUNNING)
            fault(k, "link timeout: no STATE packet for %.0f ms", c->timeout_s * 1e3);
        double now = now_s();
        if (now - k->no_pkt_since > 2.0 && now - k->last_no_pkt_msg > 5.0) {
            say(k, "no packets from the STM32 on %s (wiring, baud, firmware?)", a->sim ? "sim" : c->port);
            k->last_no_pkt_msg = now;
        }
        send_cmd(k, c->us_off);     /* keeps the STM32 watchdog fed while disarmed */
        publish(k, NULL);
        return;
    }
    double t0 = now_s();
    k->no_pkt_since = t0;
    double dt = k->have_t ? (uint32_t)(pkt.t_us - k->last_t_us) * 1e-6 : 0.01;
    dt = clampd(dt, 1e-4, 0.05);
    k->have_t = true;
    k->last_t_us = pkt.t_us;
    k->t += dt;
    k->tick++;
    k->dt_hist[k->dt_i] = dt;
    k->dt_i = (k->dt_i + 1) % 200;
    if (k->dt_n < 200) k->dt_n++;
    if (k->sent_seq[pkt.cmd_seq_echo & 255] == pkt.cmd_seq_echo && k->sent_at[pkt.cmd_seq_echo & 255] > 0) {
        k->rtt_ms = (t0 - k->sent_at[pkt.cmd_seq_echo & 255]) * 1e3;
        k->sent_at[pkt.cmd_seq_echo & 255] = 0;
    }
    k->pkt = pkt;
    k->have_pkt = true;

    bool armed_hw = pkt.flags & SF_ARMED;
    est_update(&k->est, &pkt, c, dt, armed_hw ? us_to_u(c, pkt.esc_us) : 0.0);
    double theta = k->est.valid ? k->est.theta : NAN;

    /* ---- supervision */
    bool latch = pkt.flags & (SF_WATCHDOG | SF_ANGLE_LIMIT);
    if ((pkt.flags & SF_WATCHDOG) && k->state != ST_FAULT && !k->clear_fault_pending && k->state != ST_DISARMED)
        fault(k, "STM32 watchdog tripped (commands stopped arriving)");
    if ((pkt.flags & SF_ANGLE_LIMIT) && k->state != ST_FAULT && !k->clear_fault_pending && k->state != ST_DISARMED)
        fault(k, "STM32 angle limit / IMU fault (motor cut on the STM32)");
    if (latch && k->state == ST_DISARMED && !k->clear_fault_pending && !k->latch_hint) {
        say(k, "the STM32 has a latched fault from an earlier run (flags 0x%02x): type reset", pkt.flags);
        k->latch_hint = true;
    }
    if (k->state == ST_ARMING && armed_hw) {
        k->state = ST_ARMED;
        say(k, "ESC armed (type start)");
    }
    if (k->state == ST_ARMING && k->t - k->arming_since > ARMING_TIMEOUT_S)
        fault(k, "the STM32 did not arm within %.0f s (IMU flag 0x%02x)", ARMING_TIMEOUT_S, pkt.flags);
    if ((k->state == ST_ARMED || k->state == ST_RUNNING) && !armed_hw && k->tick % 10 == 0)
        fault(k, "STM32 disarmed unexpectedly");
    if (!(pkt.flags & SF_IMU_OK)) {
        k->imu_bad_ticks++;
        if ((k->state == ST_ARMING || k->state == ST_ARMED || k->state == ST_RUNNING) && k->imu_bad_ticks > 10)
            fault(k, "IMU lost (STM32 reports IMU not ok)");
    } else {
        k->imu_bad_ticks = 0;
    }
    double th_deg = theta * RAD2DEG;
    if (k->state == ST_RUNNING && !(th_deg >= c->theta_min_deg && th_deg <= c->theta_max_deg))
        fault(k, "angle %.1f deg outside [%g, %g]", th_deg, c->theta_min_deg, c->theta_max_deg);

    /* ---- control */
    int us;
    if (k->state == ST_RUNNING) {
        k->r = ref_update(&k->ref, dt, theta);
        CtrlIn x = {k->est.theta, k->est.omega, k->est.x3, k->est.alpha};
        double u;
        switch (k->ctrl) {
        case CTRL_SMC: u = smc_update(&c->smc, &c->model, &k->cs[CTRL_SMC], &x, &k->r, dt, &k->diag); break;
        case CTRL_STA: u = sta_update(&c->sta, &c->model, &k->cs[CTRL_STA], &x, &k->r, dt, &k->diag); break;
        default:
            u = c->manual_u;
            k->diag = (CtrlDiag){NAN, NAN, NAN, NAN, NAN};
        }
        k->u = fmin(u, c->u_max);
        us = u_to_us(c, k->u);
    } else {
        if (k->est.valid) ref_snap(&k->ref, k->est.theta);
        k->r = k->ref.f;
        k->u = 0.0;
        k->diag = (CtrlDiag){NAN, NAN, NAN, NAN, NAN};
        us = c->us_off;
    }
    send_cmd(k, us);
    if (!latch) k->clear_fault_pending = false;
    k->compute_ms = (now_s() - t0) * 1e3;
    if (k->state == ST_RUNNING) k->compute_max_ms = fmax(k->compute_max_ms, k->compute_ms);

    /* ---- log + telemetry */
    Sample row = {
        .t = k->t, .seq = pkt.seq, .state = k->state, .ctrl = k->ctrl,
        .theta = th_deg, .omega = k->est.omega * RAD2DEG, .x3 = k->est.x3,
        .r = k->r.r * RAD2DEG, .rd = k->r.rd * RAD2DEG, .u = k->u, .esc_us = pkt.esc_us,
        .s = k->diag.s, .u_eq = k->diag.u_eq, .u_sw = k->diag.u_sw,
        .dt_ms = dt * 1e3, .rtt_ms = k->rtt_ms, .flags = pkt.flags, .alpha = k->est.alpha * RAD2DEG,
    };
    if (k->logging) {
        LogItem it = {.kind = LOG_ROW, .row = row};
        ring_push(&a->logq, &it);
    }
    if (a->udp) {
        int every = (int)fmax(1, lround(1.0 / (dt * c->telemetry_hz)));
        if (k->tick % (unsigned long)every == 0) ring_push(&a->telq, &row);
    }
    publish(k, &row);
}

static void realtime_setup(Ctl *k)
{
    char note[160] = "";
    if (sysconf(_SC_NPROCESSORS_ONLN) >= 4) {
        cpu_set_t set;
        CPU_ZERO(&set);
        CPU_SET(3, &set);
        if (pthread_setaffinity_np(pthread_self(), sizeof set, &set) == 0) strcat(note, "pinned to CPU3, ");
    }
    struct sched_param sp = {.sched_priority = 50};
    if (pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp) == 0) {
        strcat(note, "SCHED_FIFO 50");
        mlockall(MCL_CURRENT | MCL_FUTURE);   /* no page faults in the loop */
    } else {
        strcat(note, "normal priority (run with sudo for SCHED_FIFO)");
    }
    say(k, "control thread: %s", note);
}

void *control_thread(void *arg)
{
    App *a = arg;
    Ctl *k = calloc(1, sizeof *k);
    if (!k) {
        a->quit = 1;
        return NULL;
    }
    k->a = a;
    k->c = &a->cfg;
    k->state = ST_DISARMED;
    k->ctrl = a->cfg.controller;
    k->rtt_ms = NAN;
    k->no_pkt_since = now_s();
    k->gains_dirty = true;
    ref_init(&k->ref, k->c);
    for (int i = 0; i < CTRL_COUNT; i++) ctrl_reset(&k->cs[i]);
    realtime_setup(k);
    say(k, "%s, controller %s (type help)", a->sim ? "SIMULATION" : k->c->port, ctrl_name(k->ctrl));
    while (!a->quit) step(k);

    /* shutting down: motor off on the STM32 (ARM low), close the log */
    if (k->state == ST_RUNNING) leave_running(k);
    k->state = ST_DISARMED;
    for (int i = 0; i < 3; i++) send_cmd(k, k->c->us_off);
    log_stop(k);
    publish(k, NULL);
    free(k);
    return NULL;
}
