/* status.c - the status thread: prints messages and a status line, sends UDP telemetry.
 *
 * Terminal: every message from the other threads as it arrives, plus one status line per
 * second (quiet / verbose toggle it).
 * UDP (--udp): one JSON datagram per telemetry sample ({"type":"sample", ...} with the same keys
 * as the CSV) and a status datagram ({"type":"status", ...}) about 2.5 times a second, sent to
 * 127.0.0.1:udp_tel_port for the web GUI bridge.
 */
#define _DEFAULT_SOURCE
#include "app.h"

#include <arpa/inet.h>
#include <math.h>
#include <stdarg.h>
#include <netinet/in.h>
#include <string.h>
#include <sys/socket.h>
#include <unistd.h>

#define KEEP_MSGS 12

typedef struct {
    char *p;
    size_t n, cap;
} Buf;

static void bput(Buf *b, const char *fmt, ...) __attribute__((format(printf, 2, 3)));
static void bput(Buf *b, const char *fmt, ...)
{
    if (b->n >= b->cap) return;
    va_list ap;
    va_start(ap, fmt);
    int w = vsnprintf(b->p + b->n, b->cap - b->n, fmt, ap);
    va_end(ap);
    if (w > 0) b->n = b->n + (size_t)w < b->cap ? b->n + (size_t)w : b->cap;
}

static void bnum(Buf *b, const char *key, double v, bool comma)
{
    if (isfinite(v)) bput(b, "%s\"%s\":%.6g", comma ? "," : "", key, v);
    else bput(b, "%s\"%s\":null", comma ? "," : "", key);
}

static void bstr(Buf *b, const char *s)
{
    bput(b, "\"");
    for (; *s; s++) {
        unsigned char c = (unsigned char)*s;
        if (c == '"' || c == '\\') bput(b, "\\%c", c);
        else if (c < 0x20) bput(b, "\\u%04x", c);
        else bput(b, "%c", c);
    }
    bput(b, "\"");
}

static void sample_json(Buf *b, const Sample *r)
{
    bput(b, "{\"type\":\"sample\",\"t\":%.6g,\"seq\":%u,\"state\":\"%s\",\"ctrl\":\"%s\",\"theta_pot\":null",
         r->t, r->seq, state_name(r->state), ctrl_name(r->ctrl));
    bnum(b, "theta_acc", r->theta, true);
    bnum(b, "theta_abs", r->theta, true);
    bnum(b, "theta", r->theta, true);
    bnum(b, "omega", r->omega, true);
    bnum(b, "x3", r->x3, true);
    bnum(b, "r", r->r, true);
    bnum(b, "rd", r->rd, true);
    bnum(b, "u", r->u, true);
    bput(b, ",\"esc_us\":%u", r->esc_us);
    bnum(b, "s", r->s, true);
    bnum(b, "u_eq", r->u_eq, true);
    bnum(b, "u_sw", r->u_sw, true);
    bnum(b, "dt_ms", r->dt_ms, true);
    bnum(b, "rtt_ms", r->rtt_ms, true);
    bput(b, ",\"flags\":%u", r->flags);
    bnum(b, "alpha", r->alpha, true);
    bput(b, "}");
}

static void status_json(Buf *b, const Status *s, bool sim, char msgs[][200], int nmsg)
{
    bput(b, "{\"type\":\"status\",\"state\":\"%s\",\"fault\":", state_name(s->state));
    bstr(b, s->fault);
    bput(b, ",\"ctrl\":\"%s\",\"gains\":{", ctrl_name(s->ctrl));
    for (int i = 0; i < CTRL_COUNT; i++) bput(b, "%s\"%s\":%s", i ? "," : "", ctrl_name(i), s->gains_json[i]);
    bput(b, "},\"model\":{\"L\":%.6g,\"J\":%.6g,\"Mg\":%.6g,\"b\":%.6g,\"Fmax\":%.6g,\"tau_m\":%.6g}",
         s->model.L, s->model.J, s->model.Mg, s->model.b, s->model.Fmax, s->model.tau_m);
    bnum(b, "rate_hz", s->rate_hz, true);
    bnum(b, "dt_max_ms", s->dt_max_ms, true);
    bnum(b, "rtt_ms", s->rtt_ms, true);
    bnum(b, "compute_ms", s->compute_ms, true);
    bnum(b, "compute_max_ms", s->compute_max_ms, true);
    bput(b, ",\"crc_errors\":%lu,\"dropped\":%lu,\"imu_ok\":%s,\"link_ok\":%s,\"logging\":", s->crc_errors,
         s->dropped, (s->flags & SF_IMU_OK) ? "true" : "false", s->link_ok ? "true" : "false");
    bstr(b, s->log_name);
    bput(b, ",\"ref\":{\"deg\":%.6g,\"mode\":\"%s\",\"amp_deg\":%.6g,\"period_s\":%.6g,\"bandwidth\":%.6g}",
         s->ref_deg, mode_name(s->ref_mode), s->ref_amp_deg, s->ref_period_s, s->ref_bw);
    bput(b, ",\"sim\":%s,\"core\":\"c\",\"messages\":[", sim ? "true" : "false");
    for (int i = 0; i < nmsg; i++) {
        if (i) bput(b, ",");
        bstr(b, msgs[i]);
    }
    bput(b, "]}");
}

static Status snapshot(App *a)
{
    pthread_mutex_lock(&a->status_lock);
    Status s = a->status;
    pthread_mutex_unlock(&a->status_lock);
    return s;
}

void status_print(App *a)
{
    Status s = snapshot(a);
    printf("%-8s %-6s | theta %6.1f  r %6.1f deg | u %.3f  %4u us | s %7.2f | %5.1f Hz  rtt %4.1f ms  "
           "cpu %.3f ms | crc %lu  drop %lu%s%s\n",
           state_name(s.state), ctrl_name(s.ctrl), s.theta, s.r, s.u, s.esc_us, s.s, s.rate_hz, s.rtt_ms,
           s.compute_ms, s.crc_errors, s.dropped, s.log_name[0] ? "  log " : "", s.log_name);
    fflush(stdout);
}

void *status_thread(void *arg)
{
    App *a = arg;
    int fd = -1;
    struct sockaddr_in to = {.sin_family = AF_INET, .sin_port = htons((uint16_t)a->udp_tel_port)};
    to.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    if (a->udp) fd = socket(AF_INET, SOCK_DGRAM, 0);
    static char recent[KEEP_MSGS][200];
    int nrecent = 0;
    double last_line = now_s(), last_status = 0;
    char jbuf[8192];
    Msg m;
    Sample row;
    while (!a->quit) {
        bool got = ring_pop(&a->msgs, &m, 0.05);
        while (got) {
            printf("%s\n", m.text);
            if (nrecent == KEEP_MSGS) {
                memmove(recent[0], recent[1], sizeof recent[0] * (KEEP_MSGS - 1));
                nrecent--;
            }
            snprintf(recent[nrecent++], sizeof recent[0], "%s", m.text);
            got = ring_pop(&a->msgs, &m, 0);
        }
        fflush(stdout);
        double now = now_s();
        if (a->verbose && now - last_line >= 1.0) {
            last_line = now;
            status_print(a);
        }
        if (fd >= 0) {
            while (ring_pop(&a->telq, &row, 0)) {
                Buf b = {jbuf, 0, sizeof jbuf};
                sample_json(&b, &row);
                sendto(fd, b.p, b.n, 0, (struct sockaddr *)&to, sizeof to);
            }
            if (now - last_status >= 0.4) {
                last_status = now;
                Status s = snapshot(a);
                Buf b = {jbuf, 0, sizeof jbuf};
                status_json(&b, &s, a->sim, recent, nrecent);
                sendto(fd, b.p, b.n, 0, (struct sockaddr *)&to, sizeof to);
            }
        }
    }
    while (ring_pop(&a->msgs, &m, 0)) printf("%s\n", m.text);   /* last words */
    fflush(stdout);
    if (fd >= 0) close(fd);
    return NULL;
}
