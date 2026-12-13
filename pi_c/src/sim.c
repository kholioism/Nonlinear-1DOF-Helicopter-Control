/* sim.c - emulated STM32 + nonlinear plant (C version of SimPlant in pi/heli/plant.py).
 *
 * Runs in its own thread on the other end of a socketpair, so the controller uses exactly the
 * same framing, rx thread and mailbox as with the real UART. Every tick it:
 *   1. applies the COMMAND frames that arrived (arming, watchdog, PWM ceiling as in main.c)
 *   2. integrates the plant one sample (RK4, 4 sub-steps) with mechanical stops
 *   3. sends a STATE frame with theta, theta', theta'' as main.c computes them, plus noise
 *
 *   true plant: J theta'' = L Fmax q^2 - Mg sin(theta) - b theta' + disturbance,  tau_m q' = u - q
 *   with J, b, Fmax, tau_m = model value * sim.mismatch (deliberate model error).
 */
#define _DEFAULT_SOURCE
#include "app.h"

#include <errno.h>
#include <math.h>
#include <poll.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>

struct Sim {
    App *app;
    Config cfg;                          /* snapshot: the physical ESC and sensors don't change with live edits */
    int fd;
    pthread_t th;
    pthread_mutex_t m;
    double dist_nm, dist_until;          /* disturbance torque and when it ends (sim time) */
    /* plant */
    double L, J, Mg, b, Fmax, tau;
    double th_, w, q, stop_min, stop_max, dt, t;
    /* emulated firmware */
    bool armed, fault_wd;
    int arming_ticks, arm_ticks_needed, ticks_since_cmd, watchdog_ticks;
    uint16_t esc_us, seq, last_cmd_seq;
    uint32_t t_us;
    double alpha_f;                      /* main.c theta'' low-pass state, deg/s^2 */
    uint64_t rng;
    uint8_t frame[64];
    size_t flen;
};

/* xorshift64* + Box-Muller: deterministic noise */
static double urand(Sim *s)
{
    s->rng ^= s->rng >> 12;
    s->rng ^= s->rng << 25;
    s->rng ^= s->rng >> 27;
    return ((s->rng * 2685821657736338717ULL) >> 11) * (1.0 / 9007199254740992.0);
}
static double gauss(Sim *s, double sd)
{
    double u1 = urand(s), u2 = urand(s);
    if (u1 < 1e-300) u1 = 1e-300;
    return sd * sqrt(-2 * log(u1)) * cos(2 * M_PI * u2);
}

static double us_to_u(const Config *c, int us)
{
    if (us <= c->us_min) return 0.0;
    return fmin(1.0, (double)(us - c->us_min) / (c->us_max - c->us_min));
}

static double torque(Sim *s)
{
    pthread_mutex_lock(&s->m);
    double d = (s->dist_until <= 0 || s->t < s->dist_until) ? s->dist_nm : 0.0;
    pthread_mutex_unlock(&s->m);
    return d;
}

static void deriv(const Sim *s, double th, double w, double q, double u, double d, double out[3])
{
    out[0] = w;
    out[1] = (s->L * s->Fmax * q * q - s->Mg * sin(th) - s->b * w + d) / s->J;
    out[2] = (u - q) / s->tau;
}

static void physics(Sim *s, double u, double d)
{
    const int n = 4;
    double h = s->dt / n, k1[3], k2[3], k3[3], k4[3];
    for (int i = 0; i < n; i++) {
        double th = s->th_, w = s->w, q = s->q;
        deriv(s, th, w, q, u, d, k1);
        deriv(s, th + h / 2 * k1[0], w + h / 2 * k1[1], q + h / 2 * k1[2], u, d, k2);
        deriv(s, th + h / 2 * k2[0], w + h / 2 * k2[1], q + h / 2 * k2[2], u, d, k3);
        deriv(s, th + h * k3[0], w + h * k3[1], q + h * k3[2], u, d, k4);
        s->th_ += h / 6 * (k1[0] + 2 * k2[0] + 2 * k3[0] + k4[0]);
        s->w += h / 6 * (k1[1] + 2 * k2[1] + 2 * k3[1] + k4[1]);
        s->q += h / 6 * (k1[2] + 2 * k2[2] + 2 * k3[2] + k4[2]);
        if (s->th_ <= s->stop_min && s->w < 0) { s->th_ = s->stop_min; s->w = 0; }  /* inelastic stops */
        if (s->th_ >= s->stop_max && s->w > 0) { s->th_ = s->stop_max; s->w = 0; }
    }
}

/* firmware handle_command() */
static void apply_command(Sim *s, const CommandMsg *c)
{
    const Config *cfg = &s->cfg;
    s->ticks_since_cmd = 0;
    s->last_cmd_seq = c->seq;
    if (c->flags & CF_CLEAR_FAULT) s->fault_wd = false;
    if (!(c->flags & CF_ARM) || s->fault_wd) {
        s->armed = false;
        s->arming_ticks = 0;
        s->esc_us = (uint16_t)cfg->us_off;
        return;
    }
    if (!s->armed) {
        s->arming_ticks++;
        s->esc_us = (uint16_t)cfg->us_off;
        if (s->arming_ticks >= s->arm_ticks_needed) {
            s->armed = true;
            s->arming_ticks = 0;
        }
        return;
    }
    int us = c->esc_us, ceiling = cfg->us_max;     /* PWM_MAX_US: the rig's esc.us_max */
    s->esc_us = (uint16_t)(us < cfg->us_off ? cfg->us_off : us > ceiling ? ceiling : us);
}

static void feed(Sim *s, const uint8_t *buf, size_t n)
{
    for (size_t i = 0; i < n; i++) {
        if (buf[i] != 0) {
            if (s->flen < sizeof s->frame) s->frame[s->flen++] = buf[i];
            continue;
        }
        uint8_t raw[64];
        size_t len = s->flen ? cobs_decode(s->frame, s->flen, raw) : 0;
        s->flen = 0;
        if (len != sizeof(CommandMsg) + 2) continue;
        uint16_t crc = (uint16_t)(raw[len - 2] | (raw[len - 1] << 8));
        if (crc != crc16_ccitt(raw, len - 2) || raw[0] != MSG_COMMAND) continue;
        CommandMsg c;
        memcpy(&c, raw, sizeof c);
        apply_command(s, &c);
    }
}

static void drain(Sim *s, int wait_ms)
{
    uint8_t buf[256];
    struct pollfd p = {.fd = s->fd, .events = POLLIN};
    if (poll(&p, 1, wait_ms) <= 0) return;
    ssize_t n;
    while ((n = recv(s->fd, buf, sizeof buf, MSG_DONTWAIT)) > 0) feed(s, buf, (size_t)n);
}

static int16_t c16(double v)
{
    if (!isfinite(v)) return 0;
    v = round(v);
    return (int16_t)(v > 32767 ? 32767 : v < -32768 ? -32768 : v);
}

static void send_state(Sim *s)
{
    const Config *c = &s->cfg;
    double u_now = s->armed ? us_to_u(c, s->esc_us) : 0.0, d[3];
    deriv(s, s->th_, s->w, s->q, u_now, torque(s), d);
    double wdot = d[1];
    if ((s->th_ <= s->stop_min && wdot < 0) || (s->th_ >= s->stop_max && wdot > 0)) wdot = 0;
    double k = s->dt / (0.08 + s->dt);    /* theta'' as main.c makes it: low-passed derivative */
    s->alpha_f += k * (wdot * RAD2DEG + gauss(s, 15.0) - s->alpha_f);
    bool gyro_only = s->armed && s->esc_us > c->us_off;
    StateMsg m = {0};
    m.type = MSG_STATE;
    m.seq = s->seq;
    m.t_us = s->t_us;
    m.pot_raw = 0;
    m.accel[0] = c16((s->th_ * RAD2DEG + gauss(s, 0.1)) / c->theta_scale_deg);
    m.accel[1] = c16((s->th_ * RAD2DEG + gauss(s, 0.3 + 3.0 * s->q * s->q)) * 100);
    m.accel[2] = c16(s->alpha_f / c->alpha_scale_dps2);
    m.gyro[0] = c16((s->w * RAD2DEG + gauss(s, 0.2)) / c->omega_scale_dps);
    m.gyro[1] = gyro_only ? 0 : 1000;
    m.esc_us = s->esc_us;
    m.flags = (uint8_t)(SF_IMU_OK | (gyro_only ? SF_GYRO_ONLY : 0) | (s->armed ? SF_ARMED : 0) |
                        (s->arming_ticks ? SF_ARMING : 0) | (s->fault_wd ? SF_WATCHDOG : 0));
    m.cmd_seq_echo = s->last_cmd_seq;
    uint8_t raw[sizeof m + 2], enc[sizeof raw + 3];
    memcpy(raw, &m, sizeof m);
    uint16_t crc = crc16_ccitt(raw, sizeof m);
    raw[sizeof m] = (uint8_t)(crc & 0xFF);
    raw[sizeof m + 1] = (uint8_t)(crc >> 8);
    size_t n = cobs_encode(raw, sizeof raw, enc);
    enc[n++] = 0;
    if (send(s->fd, enc, n, MSG_NOSIGNAL) < 0 && errno != EAGAIN) s->app->quit = 1;
}

static void *sim_thread(void *arg)
{
    Sim *s = arg;
    App *a = s->app;
    struct timespec next;
    clock_gettime(CLOCK_MONOTONIC, &next);
    long period_ns = (long)(s->dt * 1e9);
    while (!a->quit) {
        if (a->realtime) {                  /* hold the STM32's 100 Hz clock */
            next.tv_nsec += period_ns;
            while (next.tv_nsec >= 1000000000L) { next.tv_nsec -= 1000000000L; next.tv_sec++; }
            clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next, NULL);
            drain(s, 0);
        } else {                            /* lock-step: wait for the answer, then go on */
            drain(s, 100);
        }
        s->ticks_since_cmd++;               /* firmware watchdog: no command for 100 ms */
        if (s->armed && s->ticks_since_cmd > s->watchdog_ticks) {
            s->fault_wd = true;
            s->armed = false;
            s->esc_us = (uint16_t)s->cfg.us_off;
        }
        physics(s, s->armed ? us_to_u(&s->cfg, s->esc_us) : 0.0, torque(s));
        pthread_mutex_lock(&s->m);
        s->t += s->dt;
        pthread_mutex_unlock(&s->m);
        s->t_us += (uint32_t)lround(s->dt * 1e6);
        s->seq++;
        send_state(s);
    }
    return NULL;
}

Sim *sim_start(App *a, int fd)
{
    Sim *s = calloc(1, sizeof *s);
    if (!s) return NULL;
    s->cfg = a->cfg;
    const Config *c = &s->cfg;
    s->app = a;
    s->fd = fd;
    pthread_mutex_init(&s->m, NULL);
    s->L = c->model.L;
    s->Mg = c->model.Mg;
    s->J = c->model.J * c->mm_J;
    s->b = c->model.b * c->mm_b;
    s->Fmax = c->model.Fmax * c->mm_Fmax;
    s->tau = c->model.tau_m * c->mm_tau_m;
    s->dt = 1.0 / c->sim_rate_hz;
    s->th_ = c->sim_theta0_deg * DEG2RAD;
    s->stop_min = c->sim_stop_min_deg * DEG2RAD;
    s->stop_max = c->sim_stop_max_deg * DEG2RAD;
    s->esc_us = (uint16_t)c->us_off;
    s->arm_ticks_needed = (int)(c->sim_arm_time_s / s->dt);
    s->watchdog_ticks = (int)fmax(1, round(0.1 / s->dt));
    s->rng = 0x9E3779B97F4A7C15ULL;
    if (pthread_create(&s->th, NULL, sim_thread, s) != 0) {
        free(s);
        return NULL;
    }
    return s;
}

void sim_stop(Sim *s)
{
    if (!s) return;
    pthread_join(s->th, NULL);
    close(s->fd);
    pthread_mutex_destroy(&s->m);
    free(s);
}

void sim_disturb(Sim *s, double nm, double seconds)
{
    if (!s) return;
    pthread_mutex_lock(&s->m);
    s->dist_nm = nm;
    s->dist_until = seconds > 0 ? s->t + seconds : 0;
    pthread_mutex_unlock(&s->m);
}
