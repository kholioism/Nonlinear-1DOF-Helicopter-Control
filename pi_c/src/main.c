/* main.c - heli_ctl: the Raspberry Pi controller of the 1-DOF helicopter, in C.
 *
 *   heli_ctl [options]
 *     --sim                 emulated STM32 + plant instead of the UART (no hardware needed)
 *     -c FILE               YAML override, e.g. ../pi/config/local.yaml (your rig gains)
 *     -d FILE               base config (default: <repo>/pi/config/default.yaml)
 *     --port DEV            serial device (default link.port, /dev/serial0)
 *     --set KEY=VALUE       override one parameter, e.g. --set smc.lam=10 (repeatable)
 *     --udp [CMD_PORT TEL_PORT]  UDP commands/telemetry on 127.0.0.1 (default 5600 / 5601)
 *     --quiet               no periodic status line
 *     --fast                (sim) run as fast as the loop answers instead of real time
 *   headless experiment (like python -m heli run):
 *     --run SECONDS [--ctrl smc] [--deg 70] [--mode square --amp 8 --period 8]
 *     --at SECONDS "COMMAND"  run a console command at that time after start (repeatable)
 *
 * Threads: rx, control (SCHED_FIFO), logger, console, status, udp, sim (see app.h).
 * Ctrl-C (SIGINT) or "quit" disarms the STM32 and closes the log before exiting.
 */
#define _GNU_SOURCE
#include "app.h"

#include <errno.h>
#include <libgen.h>
#include <limits.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

static App *g_app;

static void on_signal(int sig)
{
    (void)sig;
    if (g_app) g_app->quit = 1;
}

static bool exists(const char *p)
{
    struct stat st;
    return stat(p, &st) == 0;
}

/* <repo>/pi from the executable's location (pi_c/build/heli_ctl), else from the working dir */
static bool resolve(const char *p, char *out, size_t n)
{
    char tmp[PATH_MAX];
    if (!realpath(p, tmp)) return false;
    snprintf(out, n, "%s", tmp);
    return true;
}

static void find_pi_dir(char *out, size_t n)
{
    char exe[PATH_MAX];
    ssize_t len = readlink("/proc/self/exe", exe, sizeof exe - 1);
    if (len > 0) {
        exe[len] = 0;
        char *d = dirname(exe);                 /* .../pi_c/build */
        char cand[PATH_MAX + 32];
        snprintf(cand, sizeof cand, "%s/../../pi/config/default.yaml", d);
        if (exists(cand)) {
            snprintf(cand, sizeof cand, "%s/../../pi", d);
            if (resolve(cand, out, n)) return;
        }
        snprintf(cand, sizeof cand, "%s/../pi/config/default.yaml", d);
        if (exists(cand)) {
            snprintf(cand, sizeof cand, "%s/../pi", d);
            if (resolve(cand, out, n)) return;
        }
    }
    const char *tries[] = {"pi", "../pi", "../../pi"};
    for (int i = 0; i < 3; i++) {
        char cand[64];
        snprintf(cand, sizeof cand, "%s/config/default.yaml", tries[i]);
        if (exists(cand) && resolve(tries[i], out, n)) return;
    }
    snprintf(out, n, ".");
}

static void sleep_s(double s)
{
    struct timespec ts = {(time_t)s, (long)((s - (long)s) * 1e9)};
    nanosleep(&ts, NULL);
}

static Status snap(App *a)
{
    pthread_mutex_lock(&a->status_lock);
    Status s = a->status;
    pthread_mutex_unlock(&a->status_lock);
    return s;
}

static void usage(void)
{
    puts("usage: heli_ctl [--sim] [-c local.yaml] [-d default.yaml] [--port DEV] [--set KEY=VALUE]...\n"
         "                [--udp [CMD_PORT TEL_PORT]] [--quiet] [--fast]\n"
         "                [--run SECONDS [--ctrl smc|sta|manual] [--deg D] [--mode const|square|sine]\n"
         "                 [--amp A] [--period P] [--at SECONDS \"COMMAND\"]...]\n"
         "Type help at the prompt for the commands.");
}

typedef struct { double t; char cmd[200]; } AtCmd;

int main(int argc, char **argv)
{
    static App app;
    App *a = &app;
    g_app = a;
    const char *over = NULL, *base = NULL, *port = NULL, *ctrl = NULL, *mode = NULL;
    const char *sets[32];
    int nsets = 0;
    AtCmd at[32];
    int nat = 0;
    double run_s = 0, deg = NAN, amp = NAN, period = NAN;
    bool fast = false;
    a->verbose = true;
    a->udp_cmd_port = 5600;
    a->udp_tel_port = 5601;

    for (int i = 1; i < argc; i++) {
        const char *s = argv[i];
        bool more = i + 1 < argc;
        if (!strcmp(s, "--sim")) a->sim = true;
        else if (!strcmp(s, "-c") && more) over = argv[++i];
        else if (!strcmp(s, "-d") && more) base = argv[++i];
        else if (!strcmp(s, "--port") && more) port = argv[++i];
        else if (!strcmp(s, "--set") && more && nsets < 32) sets[nsets++] = argv[++i];
        else if (!strcmp(s, "--udp")) {
            a->udp = true;
            if (i + 2 < argc && argv[i + 1][0] != '-') {
                a->udp_cmd_port = atoi(argv[++i]);
                a->udp_tel_port = atoi(argv[++i]);
            }
        } else if (!strcmp(s, "--quiet")) a->verbose = false;
        else if (!strcmp(s, "--fast")) fast = true;
        else if (!strcmp(s, "--run") && more) run_s = atof(argv[++i]);
        else if (!strcmp(s, "--ctrl") && more) ctrl = argv[++i];
        else if (!strcmp(s, "--deg") && more) deg = atof(argv[++i]);
        else if (!strcmp(s, "--mode") && more) mode = argv[++i];
        else if (!strcmp(s, "--amp") && more) amp = atof(argv[++i]);
        else if (!strcmp(s, "--period") && more) period = atof(argv[++i]);
        else if (!strcmp(s, "--at") && i + 2 < argc && nat < 32) {
            at[nat].t = atof(argv[++i]);
            snprintf(at[nat].cmd, sizeof at[nat].cmd, "%s", argv[++i]);
            nat++;
        } else if (!strcmp(s, "-h") || !strcmp(s, "--help")) {
            usage();
            return 0;
        } else {
            fprintf(stderr, "unknown option %s\n", s);
            usage();
            return 1;
        }
    }

    /* ---- configuration: compiled-in defaults < default.yaml < -c file < --set */
    find_pi_dir(a->pi_dir, sizeof a->pi_dir);
    config_defaults(&a->cfg);
    char path[PATH_MAX + 64], err[PATH_MAX + 200];
    if (base) snprintf(path, sizeof path, "%s", base);
    else snprintf(path, sizeof path, "%s/config/default.yaml", a->pi_dir);
    int nk = config_load_yaml(&a->cfg, path, err, sizeof err);
    if (nk < 0) fprintf(stderr, "note: %s; using compiled-in defaults\n", err);
    else printf("config: %s (%d keys)\n", path, nk);
    if (over) {
        nk = config_load_yaml(&a->cfg, over, err, sizeof err);
        if (nk < 0) {
            fprintf(stderr, "error: %s\n", err);
            return 1;
        }
        printf("config: %s (%d keys)\n", over, nk);
    }
    for (int i = 0; i < nsets; i++) {
        char kv[256], msg[200];
        snprintf(kv, sizeof kv, "%s", sets[i]);
        char *eq = strchr(kv, '=');
        if (!eq) {
            fprintf(stderr, "--set needs KEY=VALUE: %s\n", sets[i]);
            return 1;
        }
        *eq = 0;
        if (config_set(&a->cfg, kv, eq + 1, msg, sizeof msg) != 0) {
            fprintf(stderr, "--set %s\n", msg);
            return 1;
        }
    }
    if (port) snprintf(a->cfg.port, sizeof a->cfg.port, "%s", port);
    if (fast) a->cfg.sim_realtime = false;
    a->realtime = a->sim ? a->cfg.sim_realtime : true;
    if (strcmp(a->cfg.imu_processing, "external_angle") != 0)
        fprintf(stderr, "warning: sensors.imu_processing is %s; the C controller always uses the angle "
                        "computed on the STM32 (external_angle)\n", a->cfg.imu_processing);
    if (a->cfg.us_max > 1350)
        fprintf(stderr, "warning: esc.us_max %d is above PWM_MAX_US 1350 in main.c; the STM32 clamps it\n",
                a->cfg.us_max);
    snprintf(a->save_path, sizeof a->save_path, "%s/config/local_c.yaml", a->pi_dir);

    /* ---- queues */
    if (ring_init(&a->cmds, sizeof(Cmd), 64) || ring_init(&a->logq, sizeof(LogItem), 4096) ||
        ring_init(&a->telq, sizeof(Sample), 512) || ring_init(&a->msgs, sizeof(Msg), 512)) {
        fprintf(stderr, "out of memory\n");
        return 1;
    }
    pthread_mutex_init(&a->status_lock, NULL);
    a->status.rtt_ms = NAN;
    a->status.theta = a->status.r = a->status.s = NAN;

    struct sigaction sa = {0};
    sa.sa_handler = on_signal;
    sigaction(SIGINT, &sa, NULL);
    sigaction(SIGTERM, &sa, NULL);
    signal(SIGPIPE, SIG_IGN);

    /* ---- link: real UART, or a socketpair to the simulated STM32 */
    if (a->sim) {
        int sv[2];
        if (socketpair(AF_UNIX, SOCK_STREAM, 0, sv) != 0) {
            perror("socketpair");
            return 1;
        }
        link_attach_fd(&a->link, sv[0]);
        a->simp = sim_start(a, sv[1]);
        if (!a->simp) {
            fprintf(stderr, "can't start the simulator\n");
            return 1;
        }
    } else if (link_open_serial(&a->link, a->cfg.port, a->cfg.baud, err, sizeof err) != 0) {
        fprintf(stderr, "error: %s\n", err);
        return 1;
    }

    /* ---- threads */
    pthread_create(&a->th_rx, NULL, link_rx_thread, a);
    pthread_create(&a->th_log, NULL, logger_thread, a);
    pthread_create(&a->th_stat, NULL, status_thread, a);
    bool console = run_s <= 0;
    if (console) pthread_create(&a->th_con, NULL, console_thread, a);
    if (a->udp) pthread_create(&a->th_udp, NULL, udp_cmd_thread, a);
    pthread_create(&a->th_ctl, NULL, control_thread, a);

    int rc = 0;
    if (run_s > 0) {   /* headless experiment, driven from here through the command queue */
        char c[200];
        if (ctrl) { snprintf(c, sizeof c, "ctrl %s", ctrl); app_command(a, c); }
        if (!isnan(deg)) { snprintf(c, sizeof c, "r %g", deg); app_command(a, c); }
        if (mode) {
            snprintf(c, sizeof c, "mode %s %g %g", mode, isnan(amp) ? 5.0 : amp, isnan(period) ? 8.0 : period);
            app_command(a, c);
        }
        double t0 = now_s();
        while (!a->quit && snap(a).frames < 5 && now_s() - t0 < 10) sleep_s(0.02);
        app_command(a, "arm");
        t0 = now_s();
        while (!a->quit && snap(a).state != ST_ARMED && snap(a).state != ST_FAULT && now_s() - t0 < 10) sleep_s(0.02);
        if (snap(a).state != ST_ARMED) {
            fprintf(stderr, "did not arm: %s\n", snap(a).fault);
            rc = 2;
        } else {
            app_command(a, "start");
            while (!a->quit && snap(a).state != ST_RUNNING) sleep_s(0.005);
            double ts = snap(a).t;
            int next = 0;
            while (!a->quit) {
                Status s = snap(a);
                if (s.state != ST_RUNNING || s.t - ts >= run_s) break;
                while (next < nat && s.t - ts >= at[next].t) app_command(a, at[next++].cmd);
                sleep_s(0.002);
            }
            if (snap(a).state == ST_FAULT) rc = 2;
            app_command(a, "disarm");
            sleep_s(0.3);
            status_print(a);
        }
        a->quit = 1;
    }

    pthread_join(a->th_ctl, NULL);   /* disarms the STM32 and closes the log */
    a->quit = 1;
    pthread_join(a->th_log, NULL);
    pthread_join(a->th_stat, NULL);
    if (a->udp) pthread_join(a->th_udp, NULL);
    pthread_join(a->th_rx, NULL);
    if (console) pthread_join(a->th_con, NULL);
    if (a->sim) sim_stop(a->simp);
    link_close(&a->link);
    return rc;
}
