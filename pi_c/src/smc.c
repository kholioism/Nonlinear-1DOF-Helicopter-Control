/* smc.c - sliding-mode angle controllers (port of pi/heli/controllers/smc.py and sta.py).
 *
 * Implements the derivation in "Advanced Project Closed Loop SMC" (relative degree 3,
 * input-output linearised form). Angle convention: theta = 0 hanging down, 90 deg horizontal.
 *
 *   e  = theta - r
 *   s  = e'' + 2 lam e' + lam^2 e + ki int(e)            (s = (d/dt + lam)^2 e plus integral)
 *   a  = x2' = (L Fmax x3^2 - Mg sin x1 - b x2) / J      (model angular acceleration)
 *   s' = F(x) + G(x) u
 *   F  = -2 L Fmax x3^2/(tau J) - Mg cos(x1) x2/J - b a/J + 2 lam (a - r'') + lam^2 (x2 - r') - r''' + ki e
 *   G  =  2 L Fmax x3 / (tau J)
 *
 * First-order SMC (smc):        u = -F/G - (k/G) f(s),   f = sat(s/phi) | tanh(s/phi) | |s/phi|^alpha sgn(s)
 * Super-twisting SMC (sta):     u = (-F + w)/G,  w = -k1 |s|^(1/2) sgn(s) + v,  v' = -k2 sgn(s)
 *
 * With ki = 0 and phi = 0 the smc law is exactly the report's. Page 10 of the report writes
 * u = +F/G - ...; from s' = F + G u = -k sgn(s) it must be -F/G (page 9 has it right).
 *
 * Practical additions (see README "SMC notes"):
 *   acc_meas  weight of the measured theta'' (from the STM32) against the model a(x)
 *   x3_min    G uses max(x3, x3_min) (G -> 0 at x3 = 0); the motor-drag feed-forward keeps the
 *             true x3, so below x3_min only the feedback shrinks
 *   e_max_deg clamp on |e| inside s: after a big push the arm returns at about lam*e_max/2
 *   u_lpf_hz  first-order low-pass on u
 */
#include "heli.h"

#include <math.h>

void ctrl_reset(CtrlState *st)
{
    st->z = 0.0;
    st->v = 0.0;
    st->u_f = 0.0;
    st->u_f_init = false;
}

static double sgn(double v) { return v > 0 ? 1.0 : v < 0 ? -1.0 : 0.0; }
static double sat1(double v) { return v > 1 ? 1 : v < -1 ? -1 : v; }

static double switch_fn(double s, double phi, int kind, double alpha)
{
    if (kind == SW_POWER) return sgn(s) * pow(phi > 0 ? fabs(s) / phi : fabs(s), alpha);
    if (phi <= 0) return sgn(s);
    if (kind == SW_TANH) return tanh(s / phi);
    return sat1(s / phi);
}

typedef struct { double s, F, G, e; } Terms;

/* Sliding variable s and the s' = F + G u decomposition, shared by smc and sta. */
static Terms terms(const Model *m, double lam, double ki_in, double x3_min, double acc_meas,
                   double e_max_deg, const CtrlState *st, const CtrlIn *x, const Ref *r)
{
    double L = m->L, Fm = m->Fmax, J = m->J, Mg = m->Mg, b = m->b, tau = m->tau_m;
    double th = x->theta, w = x->omega, x3 = x->x3;

    double a = (L * Fm * x3 * x3 - Mg * sin(th) - b * w) / J;
    if (acc_meas > 0 && isfinite(x->alpha))           /* measured theta'' removes the model bias */
        a = acc_meas * x->alpha + (1 - acc_meas) * a;
    double e = th - r->r, ed = w - r->rd, edd = a - r->rdd;
    /* Approach-speed limit: with |e| clamped at e_max, s = e'' + 2 lam e' + lam^2 e_max makes
       e' -> -lam e_max / 2. The integral sees the clamped error too (no wind-up). */
    double e_max = e_max_deg * DEG2RAD;
    bool clamped = e_max > 0 && fabs(e) > e_max;
    if (clamped) e = copysign(e_max, e);
    double ki = fmin(ki_in, 1.9 * lam * lam * lam);   /* Routh: ki < 2 lam^3 */
    Terms t;
    t.s = edd + 2 * lam * ed + lam * lam * e + ki * st->z;
    t.F = -2 * L * Fm * x3 * x3 / (tau * J) - Mg * cos(th) * w / J - b * a / J
          + 2 * lam * (a - r->rdd) + (clamped ? 0.0 : lam * lam * ed) - r->rddd + ki * e;
    double x3c = fmax(x3, x3_min);
    t.G = 2 * L * Fm * x3c / (tau * J);
    /* below x3_min keep the motor-drag feed-forward exact: only the feedback is scaled */
    t.F += 2 * L * Fm * x3 * (x3 - x3c) / (tau * J);
    t.e = e;
    return t;
}

/* clamp to [0, 1], optional low-pass on u, integral anti-windup */
static double finish(CtrlState *st, double u_raw, double e, double dt, double lpf_hz)
{
    double u = clampd(u_raw, 0.0, 1.0);
    if (lpf_hz > 0) {
        if (!st->u_f_init) {
            st->u_f = u;
            st->u_f_init = true;
        }
        st->u_f += (1 - exp(-2 * M_PI * lpf_hz * dt)) * (u - st->u_f);
        u = st->u_f;
    }
    /* stop integrating while saturated (e < 0 means the arm is too low and wants more u) */
    if (!((u_raw >= 1.0 && e < 0) || (u_raw <= 0.0 && e > 0))) st->z += e * dt;
    return u;
}

double smc_update(const SmcGains *g, const Model *m, CtrlState *st, const CtrlIn *x,
                  const Ref *r, double dt, CtrlDiag *d)
{
    Terms t = terms(m, g->lam, g->ki, g->x3_min, g->acc_meas, g->e_max_deg, st, x, r);
    double sw = switch_fn(t.s, g->phi, g->sw, g->alpha);
    double u_eq = -t.F / t.G, u_sw = -g->k * sw / t.G;
    double u = finish(st, u_eq + u_sw, t.e, dt, g->u_lpf_hz);
    if (d) *d = (CtrlDiag){t.s, u_eq, u_sw, t.e, 0.0};
    return u;
}

double sta_update(const StaGains *g, const Model *m, CtrlState *st, const CtrlIn *x,
                  const Ref *r, double dt, CtrlDiag *d)
{
    Terms t = terms(m, g->lam, g->ki, g->x3_min, g->acc_meas, 0.0, st, x, r);
    double sg, root;
    if (g->phi > 0 && fabs(t.s) < g->phi) {   /* linear zone: sqrt|s| would amplify noise */
        sg = t.s / g->phi;
        root = sqrt(g->phi) * sg;               /* continuous with sqrt|s| sgn(s) at |s| = phi */
    } else {
        sg = sgn(t.s);
        root = sqrt(fabs(t.s)) * sg;
    }
    double w_p = -g->k1 * root;
    double u_raw = (-t.F + w_p + st->v) / t.G;
    double dv = -g->k2 * sat1(sg) * dt;         /* anti-windup in the direction v is moving */
    if (!((u_raw >= 1.0 && dv > 0) || (u_raw <= 0.0 && dv < 0)))
        st->v = clampd(st->v + dv, -g->v_max, g->v_max);
    double u = finish(st, u_raw, t.e, dt, g->u_lpf_hz);
    if (d) *d = (CtrlDiag){t.s, -t.F / t.G, (w_p + st->v) / t.G, t.e, st->v};
    return u;
}

/* ------------------------------------------------------------------ estimator */
/* external_angle: the STM32 sends theta (accel[0], 0.01 deg), theta' (gyro[0], 0.01 deg/s) and
   theta'' (accel[2], 0.1 deg/s^2). The motor speed q is not measured: open-loop observer
   q' = (u_applied - q)/tau_m, driven by the pulse the STM32 reports it actually output. */
void est_update(Est *e, const StateMsg *m, const Config *c, double dt, double u_applied)
{
    if (m->flags & SF_IMU_OK) {
        e->theta = m->accel[0] * c->theta_scale_deg * DEG2RAD;
        e->omega = m->gyro[0] * c->omega_scale_dps * DEG2RAD;
        e->alpha = m->accel[2] * c->alpha_scale_dps2 * DEG2RAD;
        e->valid = true;
    } else {                                    /* IMU missing this tick: hold the angle */
        e->omega = 0.0;
        e->alpha = NAN;
    }
    e->x3 += (1 - exp(-dt / c->model.tau_m)) * (u_applied - e->x3);
}
