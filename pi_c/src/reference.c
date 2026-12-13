/* reference.c - setpoint generator (port of pi/heli/reference.py).
 *
 * Profiles const / square / sine around a centre angle, smoothed by a 3rd-order prefilter
 * wr^3/(s + wr)^3, so the SMC gets r with continuous r', r'' and bounded r'''.
 *
 * Practical additions, all tested on the rig (13 Dec):
 *   governor (max_lead_deg)  the prefilter target never leads the measured angle by more than
 *                            max_lead while the arm travels to a new setpoint, so r does not run
 *                            away while the arm still sits on the stop and the motor spins up.
 *   lift-off cap             until the arm first reaches the setpoint after Start, the
 *                            prefilter bandwidth is capped at liftoff_bw.
 *   exact sine               only the centre goes through the prefilter; the sine is added with
 *                            its exact derivatives, which the SMC uses as feed-forward.
 */
#include "heli.h"

#include <math.h>

void ref_init(RefGen *g, const Config *c)
{
    g->wr = c->bw;
    g->liftoff_wr = c->liftoff_bw;
    g->max_lead = c->max_lead_deg * DEG2RAD;
    g->exact_sine = c->exact_sine;
    g->lifting = false;
    g->governing = false;
    g->center = c->default_deg * DEG2RAD;
    g->mode = REF_CONST;
    g->amp = 5.0 * DEG2RAD;
    g->period = 8.0;
    g->t = 0.0;
    g->f = (Ref){g->center, 0, 0, 0};
}

/* exact sine offset and its first three derivatives (zeros unless exact_sine and mode sine) */
static Ref sine_part(const RefGen *g)
{
    if (g->mode != REF_SINE || !g->exact_sine) return (Ref){0, 0, 0, 0};
    double w = 2.0 * M_PI / g->period, sn = sin(w * g->t), cs = cos(w * g->t), a = g->amp;
    return (Ref){a * sn, a * w * cs, -a * w * w * sn, -a * w * w * w * cs};
}

static double target(const RefGen *g)
{
    if (g->mode == REF_SQUARE)
        return g->center + (fmod(g->t, g->period) < g->period / 2 ? g->amp : -g->amp);
    if (g->mode == REF_SINE) return g->center + g->amp * sin(2.0 * M_PI * g->t / g->period);
    return g->center;
}

void ref_set_center(RefGen *g, double deg)
{
    double c = deg * DEG2RAD;
    if (fabs(c - g->center) > 1e-9) g->governing = true;
    g->center = c;
}

/* mode < 0, amp_deg or period_s NAN = keep the current value */
void ref_set_profile(RefGen *g, int mode, double amp_deg, double period_s)
{
    /* hand the current sine offset to the prefilter so r stays continuous */
    Ref sp = sine_part(g);
    g->f.r += sp.r;
    g->f.rd += sp.rd;
    g->f.rdd += sp.rdd;
    g->f.rddd += sp.rddd;
    g->t = 0.0;
    if (mode >= REF_CONST && mode <= REF_SINE) g->mode = mode;
    if (!isnan(amp_deg)) g->amp = amp_deg * DEG2RAD;
    if (!isnan(period_s)) g->period = period_s < 0.5 ? 0.5 : period_s;
}

void ref_set_bw(RefGen *g, double wr) { g->wr = wr < 0.1 ? 0.1 : wr; }

/* start the filter at the measured angle, so a start-up from the stop is smooth */
void ref_snap(RefGen *g, double theta)
{
    g->f = (Ref){theta, 0, 0, 0};
    g->t = 0.0;
    g->lifting = g->liftoff_wr > 0;
    g->governing = true;
}

Ref ref_update(RefGen *g, double dt, double theta)
{
    bool have = !isnan(theta);
    g->t += dt;
    Ref sp = sine_part(g);
    double rc = (g->mode == REF_SINE && g->exact_sine) ? g->center : target(g);
    if (have && g->governing && fabs(theta - sp.r - rc) < 2.0 * DEG2RAD)
        g->governing = false;                          /* arrived: hold without the governor */
    if (g->max_lead > 0 && have && (g->governing || g->mode == REF_SQUARE)) {
        double base = theta - sp.r;                    /* the governor acts on the filtered part */
        rc = fmin(base + g->max_lead, fmax(base - g->max_lead, rc));
    }
    double w = g->wr;
    if (g->lifting) {
        if (have && fabs(theta - target(g)) < 2.0 * DEG2RAD) g->lifting = false;
        else w = fmin(w, g->liftoff_wr);
    }
    /* 3rd-order prefilter, 4 Euler sub-steps per tick (same as the Python code) */
    Ref *r = &g->f;
    const int n = 4;
    double h = dt / n;
    for (int i = 0; i < n; i++) {
        double rddd = w * w * w * (rc - r->r) - 3 * w * w * r->rd - 3 * w * r->rdd;
        r->rdd += h * rddd;
        r->rd += h * r->rdd;
        r->r += h * r->rd;
        r->rddd = rddd;
    }
    return (Ref){r->r + sp.r, r->rd + sp.rd, r->rdd + sp.rdd, r->rddd + sp.rddd};
}
