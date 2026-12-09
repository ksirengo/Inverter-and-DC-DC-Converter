/*
 * ctrl.c - Portable discrete-time control blocks.
 */
#include "ctrl.h"
#include <math.h>

/* ------------------------------------------------------------------------ */
/* PI                                                                        */
/* ------------------------------------------------------------------------ */
void ctrl_pi_init(ctrl_pi_t *pi, float kp, float ki, float ts,
                  float out_min, float out_max)
{
    pi->kp      = kp;
    pi->ki_ts   = ki * ts;
    pi->out_min = out_min;
    pi->out_max = out_max;
    pi->integ   = 0.0f;
}

void ctrl_pi_reset(ctrl_pi_t *pi, float integ0)
{
    pi->integ = ctrl_clamp(integ0, pi->out_min, pi->out_max);
}

RAMFUNC float ctrl_pi_step(ctrl_pi_t *pi, float err)
{
    float p     = pi->kp * err;
    float integ = pi->integ + pi->ki_ts * err;
    float u     = p + integ;

    /* Clamping anti-windup: only accept the integrator update if the output
     * is not saturated, or if the update moves the output out of saturation. */
    if (u > pi->out_max) {
        if (err < 0.0f) {
            pi->integ = integ;
        }
        u = pi->out_max;
    } else if (u < pi->out_min) {
        if (err > 0.0f) {
            pi->integ = integ;
        }
        u = pi->out_min;
    } else {
        pi->integ = integ;
    }
    return u;
}

/* ------------------------------------------------------------------------ */
/* PR                                                                        */
/* ------------------------------------------------------------------------ */
void ctrl_pr_init(ctrl_pr_t *pr, float kp, float kr, float w0, float wc,
                  float ts, float out_min, float out_max)
{
    pr->kp      = kp;
    pr->kr      = kr;
    pr->wc      = wc;
    pr->ts      = ts;
    pr->out_min = out_min;
    pr->out_max = out_max;
    ctrl_pr_retune(pr, w0);
    ctrl_pr_reset(pr);
}

RAMFUNC void ctrl_pr_retune(ctrl_pr_t *pr, float w0)
{
    /* Tustin with frequency prewarping at w0: s = k (z-1)/(z+1). */
    float k  = w0 / tanf(0.5f * w0 * pr->ts);
    float k2 = k * k;
    float w2 = w0 * w0;
    float a0 = k2 + 2.0f * pr->wc * k + w2;

    pr->b0 = (pr->kr * 2.0f * pr->wc * k) / a0;
    pr->b2 = -pr->b0;
    pr->a1 = (2.0f * w2 - 2.0f * k2) / a0;
    pr->a2 = (k2 - 2.0f * pr->wc * k + w2) / a0;
}

/* ------------------------------------------------------------------------ */
/* SOGI                                                                      */
/* ------------------------------------------------------------------------ */
RAMFUNC void ctrl_sogi_retune(ctrl_sogi_t *g, float w, float k, float ts)
{
    /* Tustin, s = K (1 - z^-1)/(1 + z^-1), K = 2/ts.
     * den : K^2 (1-z^-1)^2 + k w K (1-z^-2) + w^2 (1+z^-1)^2 */
    float K  = 2.0f / ts;
    float K2 = K * K;
    float w2 = w * w;
    float a0 = K2 + k * w * K + w2;
    g->a1  = (2.0f * w2 - 2.0f * K2) / a0;
    g->a2  = (K2 - k * w * K + w2) / a0;
    g->bd0 = (k * w * K) / a0;
    g->bq0 = (k * w2) / a0;
}

void ctrl_sogi_init(ctrl_sogi_t *g, float w, float k, float ts)
{
    ctrl_sogi_retune(g, w, k, ts);
    ctrl_sogi_reset(g);
}

void ctrl_sogi_reset(ctrl_sogi_t *g)
{
    g->w1 = g->w2 = 0.0f;
    g->alpha = g->beta = 0.0f;
}

RAMFUNC void ctrl_sogi_step(ctrl_sogi_t *g, float x)
{
    float w0 = x - g->a1 * g->w1 - g->a2 * g->w2;
    g->alpha = g->bd0 * (w0 - g->w2);
    g->beta  = g->bq0 * (w0 + 2.0f * g->w1 + g->w2);
    g->w2 = g->w1;
    g->w1 = w0;
}

void ctrl_pr_reset(ctrl_pr_t *pr)
{
    pr->s1 = 0.0f;
    pr->s2 = 0.0f;
}

RAMFUNC float ctrl_pr_step(ctrl_pr_t *pr, float err)
{
    /* Resonant biquad, DF-II transposed (b1 = 0). */
    float yr = pr->b0 * err + pr->s1;
    pr->s1   = -pr->a1 * yr + pr->s2;
    pr->s2   = pr->b2 * err - pr->a2 * yr;

    return ctrl_clamp(pr->kp * err + yr, pr->out_min, pr->out_max);
}

/* ------------------------------------------------------------------------ */
/* Ramp                                                                      */
/* ------------------------------------------------------------------------ */
void ctrl_ramp_init(ctrl_ramp_t *r, float rate_per_s, float ts, float y0)
{
    r->step_max = rate_per_s * ts;
    r->y        = y0;
}

RAMFUNC float ctrl_ramp_step(ctrl_ramp_t *r, float target)
{
    float d = ctrl_clamp(target - r->y, -r->step_max, r->step_max);
    r->y += d;
    return r->y;
}

/* ------------------------------------------------------------------------ */
/* Phase accumulator                                                         */
/* ------------------------------------------------------------------------ */
void ctrl_phase_init(ctrl_phase_t *p, float freq_hz, float ts)
{
    p->theta  = 0.0f;
    p->dtheta = CTRL_2PI_F * freq_hz * ts;
}

RAMFUNC float ctrl_phase_step(ctrl_phase_t *p)
{
    float th = p->theta + p->dtheta;
    if (th >= CTRL_2PI_F) {
        th -= CTRL_2PI_F;
    }
    p->theta = th;
    return th;
}

/* ------------------------------------------------------------------------ */
/* Low-pass filter                                                           */
/* ------------------------------------------------------------------------ */
void ctrl_lpf_init(ctrl_lpf_t *f, float fc_hz, float ts, float y0)
{
    float a = CTRL_2PI_F * fc_hz * ts;
    f->alpha = (a > 1.0f) ? 1.0f : a;
    f->y     = y0;
}

RAMFUNC float ctrl_lpf_step(ctrl_lpf_t *f, float x)
{
    f->y += f->alpha * (x - f->y);
    return f->y;
}
