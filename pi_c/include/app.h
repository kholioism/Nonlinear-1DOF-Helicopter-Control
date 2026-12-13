/* app.h - the threads of the Pi controller and the queues between them.
 *
 *   console / udp ──cmds──►  control  ──logq──►  logger   (CSV files)
 *                              │  ▲
 *                     telq, msgs  │ newest STATE packet (mailbox)
 *                              ▼  │
 *                           status        rx (UART) ◄──► STM32 or sim thread
 *
 * Ring: a fixed-size FIFO protected by a mutex and a condition variable. Producers never
 * block (a full ring drops the item and counts it), so the control thread can't be stalled
 * by a slow consumer such as the SD card or the terminal.
 */
#ifndef APP_H
#define APP_H

#include <limits.h>
#include <pthread.h>
#include <signal.h>
#include <stdatomic.h>

#include "heli.h"

/* ------------------------------------------------------------------ ring buffer */
typedef struct {
    pthread_mutex_t m;
    pthread_cond_t cv;
    unsigned char *buf;
    size_t item, cap, head, count;
    unsigned long dropped;
} Ring;

int ring_init(Ring *r, size_t item_size, size_t capacity);
void ring_free(Ring *r);
bool ring_push(Ring *r, const void *item);            /* false (and dropped++) if full */
bool ring_pop(Ring *r, void *item, double timeout_s); /* false on timeout */

/* ------------------------------------------------------------------ link to the STM32 */
typedef struct {
    int fd;
    pthread_mutex_t wlock;             /* serialises writes */
    pthread_mutex_t m;                 /* protects the mailbox below */
    pthread_cond_t cv;
    StateMsg latest;
    bool have;                         /* latest not yet taken by the control thread */
    atomic_ulong frames, crc_errors, dropped;   /* written by the rx thread, read by others */
} Link;

int link_open_serial(Link *l, const char *port, int baud, char *err, size_t errlen);
void link_attach_fd(Link *l, int fd);
void *link_rx_thread(void *app);
/* waits for the next STATE packet; false on timeout */
bool link_wait_state(Link *l, StateMsg *out, double timeout_s);
void link_send_command(Link *l, uint16_t seq, uint16_t esc_us, uint8_t flags);
void link_close(Link *l);

/* ------------------------------------------------------------------ one row per control tick */
typedef struct {
    double t;
    unsigned seq;
    int state, ctrl;
    double theta, omega, x3, r, rd, u;  /* deg, deg/s, -, deg, deg/s, - */
    unsigned esc_us;
    double s, u_eq, u_sw, dt_ms, rtt_ms;
    unsigned flags;
    double alpha;                       /* measured theta'' deg/s^2 */
} Sample;

enum { LOG_ROW, LOG_START, LOG_STOP, LOG_EVENT };
typedef struct {
    int kind;
    Sample row;
    char text[200];                     /* LOG_EVENT text, LOG_START note */
    double t;
    Config *cfg;                        /* LOG_START: heap copy, freed by the logger */
    int ctrl;
} LogItem;

typedef struct { char text[200]; } Msg;
typedef struct { char line[256]; } Cmd;

/* snapshot the control thread publishes every tick (read by the status thread) */
typedef struct {
    RunState state;
    char fault[160];
    int ctrl;
    double t, theta, omega, x3, r, u, s, alpha;
    unsigned esc_us, flags;
    double rate_hz, dt_max_ms, rtt_ms, compute_ms, compute_max_ms;
    unsigned long crc_errors, dropped, frames, log_dropped;
    bool link_ok, logging;
    char log_name[160];
    int ref_mode;
    double ref_deg, ref_amp_deg, ref_period_s, ref_bw;
    char gains_json[CTRL_COUNT][512];
    Model model;
    unsigned long version;
} Status;

typedef struct Sim Sim;

typedef struct App {
    Config cfg;                        /* owned by the control thread once it runs */
    Link link;
    Ring cmds, logq, telq, msgs;
    pthread_mutex_t status_lock;
    Status status;
    atomic_int quit;                   /* set by Ctrl-C, quit, or the end of a --run */
    atomic_bool verbose;               /* periodic status line (console: quiet / verbose) */
    bool sim, udp, realtime;
    Sim *simp;
    int udp_cmd_port, udp_tel_port;
    char pi_dir[PATH_MAX];             /* <repo>/pi: relative log dirs are resolved here */
    char save_path[PATH_MAX + 32];
    pthread_t th_rx, th_ctl, th_log, th_con, th_stat, th_udp, th_sim;
} App;

/* thread entry points */
void *control_thread(void *app);
void *logger_thread(void *app);
void *console_thread(void *app);
void *udp_cmd_thread(void *app);
void *status_thread(void *app);

/* messages from any thread to the terminal (and the GUI) */
void app_msg(App *a, const char *fmt, ...) __attribute__((format(printf, 2, 3)));
void app_command(App *a, const char *line);   /* queue a text command for the control thread */
void status_print(App *a);                    /* one status line on stdout */

/* simulator (sim.c) */
Sim *sim_start(App *a, int fd);
void sim_stop(Sim *s);
void sim_disturb(Sim *s, double nm, double seconds);   /* seconds <= 0: until changed */

#endif
