/* heli.h - shared types of the Raspberry Pi controller (C version of pi/heli).
 *
 * The Pi side of the 1-DOF helicopter, written in C with POSIX threads:
 *
 *   rx thread       reads the UART, decodes COBS + CRC frames, posts the newest STATE packet
 *   control thread  one tick per STATE packet: estimator -> supervisor -> reference -> SMC -> COMMAND
 *   logger thread   writes CSV rows from a ring buffer, so file I/O never blocks the control tick
 *   console thread  reads commands typed on stdin (arm, start, r 110, set smc.lam 10, ...)
 *   status thread   prints a status line and the control thread's messages; sends UDP telemetry
 *   udp thread      accepts the same text commands over UDP (used by the web GUI bridge)
 *   sim thread      (--sim only) emulates the STM32 firmware and the nonlinear plant
 *
 * Only the control thread changes the controller, reference and state machine. Every other
 * thread talks to it through queues (see queue.h), so no controller state is shared.
 *
 * Angle convention (same as the firmware and the Python code): theta = 0 with the arm hanging
 * straight down, 90 deg = horizontal, increasing as the propeller end rises.
 * Model: J theta'' = L Fmax q^2 - Mg sin(theta) - b theta',   tau_m q' = u - q.
 */
#ifndef HELI_H
#define HELI_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>

#include "protocol.h"   /* firmware/include/protocol.h: the same header the STM32 uses */

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif
#define DEG2RAD (M_PI / 180.0)
#define RAD2DEG (180.0 / M_PI)

/* ------------------------------------------------------------------ run states (FSA) */
typedef enum { ST_DISARMED, ST_ARMING, ST_ARMED, ST_RUNNING, ST_FAULT } RunState;
const char *state_name(RunState s);

/* ------------------------------------------------------------------ controllers */
typedef enum { CTRL_SMC, CTRL_STA, CTRL_MANUAL, CTRL_COUNT } CtrlId;
typedef enum { SW_SAT, SW_TANH, SW_POWER } SwitchKind;
typedef enum { REF_CONST, REF_SQUARE, REF_SINE } RefMode;
const char *ctrl_name(int id);
int ctrl_from_name(const char *s);          /* -1 if unknown */
const char *switch_name(int k);
const char *mode_name(int m);

typedef struct { double L, J, Mg, b, Fmax, tau_m; } Model;

/* first-order SMC, see smc.c */
typedef struct {
    double lam, k, phi, alpha, ki, x3_min, acc_meas, u_lpf_hz, e_max_deg;
    int sw;                                  /* SwitchKind */
} SmcGains;

/* super-twisting SMC, see smc.c */
typedef struct { double lam, k1, k2, phi, v_max, ki, x3_min, acc_meas, u_lpf_hz; } StaGains;

/* ------------------------------------------------------------------ configuration */
typedef struct {
    Model model;
    /* link to the STM32 */
    char port[128];
    int baud;
    double timeout_s;
    /* STATE packet scaling (firmware/src/main.c sends theta, theta', theta'') */
    double theta_scale_deg, omega_scale_dps, alpha_scale_dps2;
    char imu_processing[32];                 /* only external_angle is supported in C */
    /* ESC map: u = 0 -> us_min, u = 1 -> us_max, us_off = stopped / arming */
    int us_off, us_min, us_max;
    /* soft limits on the Pi (the STM32 has its own hard limits) */
    double theta_min_deg, theta_max_deg, u_max;
    /* reference generator */
    double bw, liftoff_bw, max_lead_deg, default_deg;
    bool exact_sine;
    /* controllers */
    int controller;                          /* CtrlId active at start-up */
    SmcGains smc;
    StaGains sta;
    double manual_u;
    /* logging */
    char log_dir[256];
    bool log_auto;
    /* status / GUI */
    double telemetry_hz;
    /* simulator (--sim) */
    double sim_rate_hz, sim_arm_time_s, sim_theta0_deg, sim_stop_min_deg, sim_stop_max_deg;
    bool sim_realtime;
    double mm_J, mm_b, mm_Fmax, mm_tau_m;   /* true plant = model * mismatch */
} Config;

void config_defaults(Config *c);
/* Reads the YAML subset used by the files in pi/config (nested maps of scalars).
   Unknown keys are ignored. Returns the number of keys applied, or -1 if the file can't be read. */
int config_load_yaml(Config *c, const char *path, char *err, size_t errlen);
/* key = full path ("controllers.smc.lam") or a short form ("smc.lam", "model.Fmax").
   Values are clipped to the same ranges as the Python GUI. Returns 0 on success. */
int config_set(Config *c, const char *key, const char *val, char *msg, size_t msglen);
int config_get(const Config *c, const char *key, char *out, size_t outlen);
void config_print(const Config *c, FILE *f, const char *prefix);
int config_save_yaml(const Config *c, const char *path);
/* JSON object {"lam":10,...} with the gains of one controller (for the GUI bridge) */
void config_gains_json(const Config *c, int ctrl, char *out, size_t outlen);

/* ------------------------------------------------------------------ reference generator */
typedef struct { double r, rd, rdd, rddd; } Ref;   /* rad, rad/s, rad/s^2, rad/s^3 */

typedef struct {
    double wr, liftoff_wr, max_lead;
    bool exact_sine, lifting, governing;
    double center, amp, period, t;
    int mode;                                /* RefMode */
    Ref f;                                   /* 3rd-order prefilter state */
} RefGen;

void ref_init(RefGen *g, const Config *c);
void ref_set_center(RefGen *g, double deg);
void ref_set_profile(RefGen *g, int mode, double amp_deg, double period_s);
void ref_set_bw(RefGen *g, double wr);
void ref_snap(RefGen *g, double theta);
Ref ref_update(RefGen *g, double dt, double theta);   /* theta = NAN if unknown */

/* ------------------------------------------------------------------ controllers */
typedef struct { double theta, omega, x3, alpha; } CtrlIn;     /* alpha = NAN if not measured */
typedef struct { double s, u_eq, u_sw, e, v; } CtrlDiag;
typedef struct { double z, u_f, v; bool u_f_init; } CtrlState;

void ctrl_reset(CtrlState *st);
double smc_update(const SmcGains *g, const Model *m, CtrlState *st, const CtrlIn *x,
                  const Ref *r, double dt, CtrlDiag *d);
double sta_update(const StaGains *g, const Model *m, CtrlState *st, const CtrlIn *x,
                  const Ref *r, double dt, CtrlDiag *d);

/* ------------------------------------------------------------------ estimator */
typedef struct {
    double theta, omega, alpha, x3;          /* rad, rad/s, rad/s^2, normalised motor speed */
    bool valid;                              /* an absolute angle has been received */
} Est;
/* converts one STATE packet (external_angle: theta, theta', theta'' computed on the STM32)
   and runs the motor-speed observer x3' = (u_applied - x3) / tau_m */
void est_update(Est *e, const StateMsg *m, const Config *c, double dt, double u_applied);

/* ------------------------------------------------------------------ helpers */
double now_s(void);                          /* CLOCK_MONOTONIC in seconds */
double clampd(double v, double lo, double hi);

#endif
