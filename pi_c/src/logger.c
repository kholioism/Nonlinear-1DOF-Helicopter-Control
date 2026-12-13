/* logger.c - writes one CSV per run, off the control thread.
 *
 * The control thread only pushes rows into a ring buffer (no file I/O on the real-time path);
 * this thread writes them. Files, in pi/logs/ next to the Python logs (same columns, so
 * pi/tools/plot_log.py and the GUI's log list work unchanged):
 *   <time>_<ctrl>.csv        one row per control tick
 *   <time>_<ctrl>.yaml       every parameter at the start (load it again with -c)
 *   <time>_<ctrl>.events.txt live changes (gains, setpoint, state, faults) with their time
 */
#define _DEFAULT_SOURCE
#include "app.h"

#include <errno.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <time.h>

static void mkdirs(const char *path)
{
    char tmp[512];
    snprintf(tmp, sizeof tmp, "%s", path);
    for (char *p = tmp + 1; *p; p++) {
        if (*p == '/') {
            *p = 0;
            mkdir(tmp, 0755);
            *p = '/';
        }
    }
    mkdir(tmp, 0755);
}

static void num(FILE *f, double v)
{
    if (isfinite(v)) fprintf(f, ",%.6g", v);
    else fputs(",nan", f);
}

void *logger_thread(void *arg)
{
    App *a = arg;
    FILE *csv = NULL, *ev = NULL;
    unsigned rows = 0;
    LogItem it;
    char dir[PATH_MAX + 300];
    for (;;) {
        if (!ring_pop(&a->logq, &it, 0.2)) {   /* quits only once the queue is empty */
            if (csv) fflush(csv);
            if (a->quit) break;
            continue;
        }
        switch (it.kind) {
        case LOG_START: {
            if (csv) fclose(csv);
            if (ev) fclose(ev);
            csv = ev = NULL;
            const char *ld = it.cfg->log_dir;
            if (ld[0] == '/') snprintf(dir, sizeof dir, "%s", ld);
            else snprintf(dir, sizeof dir, "%s/%s", a->pi_dir, ld);
            mkdirs(dir);
            char stamp[32], base[PATH_MAX + 400], path[PATH_MAX + 420];
            time_t now = time(NULL);
            strftime(stamp, sizeof stamp, "%Y%m%d_%H%M%S", localtime(&now));
            snprintf(base, sizeof base, "%s/%s_%s", dir, stamp, ctrl_name(it.ctrl));
            snprintf(path, sizeof path, "%s.csv", base);
            csv = fopen(path, "w");
            if (!csv) {
                app_msg(a, "log: can't open %s: %s", path, strerror(errno));
                free(it.cfg);
                break;
            }
            fputs("t,seq,state,ctrl,theta_pot,theta_acc,theta_abs,theta,omega,x3,r,rd,u,esc_us,"
                  "s,u_eq,u_sw,dt_ms,rtt_ms,flags,alpha\n", csv);
            snprintf(path, sizeof path, "%s.yaml", base);
            config_save_yaml(it.cfg, path);
            snprintf(path, sizeof path, "%s.events.txt", base);
            ev = fopen(path, "w");
            if (ev) fprintf(ev, "# t_s event (C controller)%s%s\n", it.text[0] ? "; note: " : "", it.text);
            free(it.cfg);
            rows = 0;
            app_msg(a, "logging -> %s_%s.csv", stamp, ctrl_name(it.ctrl));
            pthread_mutex_lock(&a->status_lock);
            snprintf(a->status.log_name, sizeof a->status.log_name, "%s_%s.csv", stamp, ctrl_name(it.ctrl));
            pthread_mutex_unlock(&a->status_lock);
            break;
        }
        case LOG_ROW: {
            if (!csv) break;
            const Sample *r = &it.row;
            fprintf(csv, "%.6g,%u,%s,%s,nan", r->t, r->seq, state_name(r->state), ctrl_name(r->ctrl));
            num(csv, r->theta);   /* theta_acc: the STM32's fused angle */
            num(csv, r->theta);   /* theta_abs */
            num(csv, r->theta);
            num(csv, r->omega);
            num(csv, r->x3);
            num(csv, r->r);
            num(csv, r->rd);
            num(csv, r->u);
            fprintf(csv, ",%u", r->esc_us);
            num(csv, r->s);
            num(csv, r->u_eq);
            num(csv, r->u_sw);
            num(csv, r->dt_ms);
            num(csv, r->rtt_ms);
            fprintf(csv, ",%u", r->flags);
            num(csv, r->alpha);
            fputc('\n', csv);
            if (++rows % 100 == 0) fflush(csv);
            break;
        }
        case LOG_EVENT:
            if (ev) {
                fprintf(ev, "%.3f %s\n", it.t, it.text);
                fflush(ev);
            }
            break;
        case LOG_STOP:
            if (csv) {
                fclose(csv);
                app_msg(a, "log closed (%u rows)", rows);
            }
            if (ev) fclose(ev);
            csv = ev = NULL;
            pthread_mutex_lock(&a->status_lock);
            a->status.log_name[0] = 0;
            pthread_mutex_unlock(&a->status_lock);
            break;
        }
    }
    if (csv) fclose(csv);
    if (ev) fclose(ev);
    return NULL;
}
