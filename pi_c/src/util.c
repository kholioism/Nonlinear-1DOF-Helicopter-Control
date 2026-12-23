/* util.c - time, ring buffers and the message / command helpers shared by all threads. */
#include "app.h"

#include <errno.h>
#include <stdarg.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

double now_s(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec + ts.tv_nsec * 1e-9;
}

double clampd(double v, double lo, double hi) { return v < lo ? lo : v > hi ? hi : v; }

/* ------------------------------------------------------------------ ring buffer */
int ring_init(Ring *r, size_t item_size, size_t capacity)
{
    memset(r, 0, sizeof *r);
    r->buf = calloc(capacity, item_size);
    if (!r->buf) return -1;
    r->item = item_size;
    r->cap = capacity;
    pthread_mutex_init(&r->m, NULL);
    /* timed waits use CLOCK_MONOTONIC, so changing the wall clock can't stall a consumer */
    pthread_condattr_t ca;
    pthread_condattr_init(&ca);
    pthread_condattr_setclock(&ca, CLOCK_MONOTONIC);
    pthread_cond_init(&r->cv, &ca);
    pthread_condattr_destroy(&ca);
    return 0;
}

void ring_free(Ring *r)
{
    free(r->buf);
    r->buf = NULL;
    pthread_mutex_destroy(&r->m);
    pthread_cond_destroy(&r->cv);
}

bool ring_push(Ring *r, const void *item)
{
    bool ok = false;
    pthread_mutex_lock(&r->m);
    if (r->count < r->cap) {
        size_t tail = (r->head + r->count) % r->cap;
        memcpy(r->buf + tail * r->item, item, r->item);
        r->count++;
        ok = true;
        pthread_cond_signal(&r->cv);
    } else {
        r->dropped++;
    }
    pthread_mutex_unlock(&r->m);
    return ok;
}

static struct timespec deadline_after(double s)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    long ns = ts.tv_nsec + (long)((s - (long)s) * 1e9);
    ts.tv_sec += (time_t)s + ns / 1000000000L;
    ts.tv_nsec = ns % 1000000000L;
    return ts;
}

bool ring_pop(Ring *r, void *item, double timeout_s)
{
    struct timespec dl = deadline_after(timeout_s);
    pthread_mutex_lock(&r->m);
    while (r->count == 0) {
        if (timeout_s <= 0 || pthread_cond_timedwait(&r->cv, &r->m, &dl) == ETIMEDOUT) break;
    }
    bool ok = r->count > 0;
    if (ok) {
        memcpy(item, r->buf + r->head * r->item, r->item);
        r->head = (r->head + 1) % r->cap;
        r->count--;
    }
    pthread_mutex_unlock(&r->m);
    return ok;
}

/* ------------------------------------------------------------------ messages and commands */
void app_msg(App *a, const char *fmt, ...)
{
    Msg m;
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(m.text, sizeof m.text, fmt, ap);
    va_end(ap);
    ring_push(&a->msgs, &m);
}

void app_command(App *a, const char *line)
{
    Cmd c;
    snprintf(c.line, sizeof c.line, "%s", line);
    if (!ring_push(&a->cmds, &c)) app_msg(a, "command queue full, dropped: %s", line);
}
