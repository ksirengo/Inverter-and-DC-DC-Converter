/*
 * ctrl.h - Portable discrete-time control blocks (no hardware dependencies).
 *
 * Everything here is plain C99 single-precision float, so it runs unchanged
 * on the C28x FPU and on a PC for unit tests and closed-loop simulation.
 */
#ifndef CTRL_H
#define CTRL_H

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Place time-critical code in RAM on the C2000 (copied from flash at boot). */
#if defined(__TI_COMPILER_VERSION__)
#define RAMFUNC __attribute__((ramfunc))
#else
#define RAMFUNC
#endif

#define CTRL_PI_F   3.14159265358979f
#define CTRL_2PI_F  6.28318530717959f

static inline float ctrl_clamp(float x, float lo, float hi)
{
    return (x < lo) ? lo : ((x > hi) ? hi : x);
}

/* ------------------------------------------------------------------------ */
/* PI controller, backward-Euler integrator, clamping anti-windup.           */
/* u = kp*e + ki*integral(e), limited to [out_min, out_max].                 */
/* ------------------------------------------------------------------------ */
typedef struct {
    float kp;       /* proportional gain                                 */
    float ki_ts;    /* integral gain multiplied by the sample time       */
    float out_min;
    float out_max;
    float integ;    /* integrator state                                  */
} ctrl_pi_t;

void  ctrl_pi_init(ctrl_pi_t *pi, float kp, float ki, float ts,
                   float out_min, float out_max);
void  ctrl_pi_reset(ctrl_pi_t *pi, float integ0);
float ctrl_pi_step(ctrl_pi_t *pi, float err);

/* ------------------------------------------------------------------------ */
/* Proportional-resonant controller:                                         */
/*   G(s) = kp + kr * 2*wc*s / (s^2 + 2*wc*s + w0^2)                         */
/* The resonant part is discretized with Tustin, prewarped at w0, and run    */
/* as a direct-form-II-transposed biquad.                                    */
/* ------------------------------------------------------------------------ */
typedef struct {
    float kp;
    float b0, b2;   /* b1 is zero for this structure */
    float a1, a2;
    float s1, s2;   /* DF-II-T states */
    float out_min;
    float out_max;
    float kr, wc, ts;   /* kept for ctrl_pr_retune() */
} ctrl_pr_t;

void  ctrl_pr_init(ctrl_pr_t *pr, float kp, float kr, float w0, float wc,
                   float ts, float out_min, float out_max);
void  ctrl_pr_reset(ctrl_pr_t *pr);
float ctrl_pr_step(ctrl_pr_t *pr, float err);
/* Move the resonance to w0 (e.g. to follow a droop frequency) without
 * resetting the states. Uses tanf(): call at a decimated rate. */
void  ctrl_pr_retune(ctrl_pr_t *pr, float w0);

/* ------------------------------------------------------------------------ */
/* Second-order generalized integrator (SOGI) quadrature generator:          */
/*   alpha/x = k w s / (s^2 + k w s + w^2)     in phase with x at w          */
/*   beta /x = k w^2 / (s^2 + k w s + w^2)     90 deg behind x at w          */
/* Tustin, one shared direct-form-II state chain.                            */
/* ------------------------------------------------------------------------ */
typedef struct {
    float a1, a2;          /* denominator (a0 = 1)                */
    float bd0;             /* alpha numerator: bd0 (1 - z^-2)     */
    float bq0;             /* beta numerator : bq0 (1 + z^-1)^2   */
    float w1, w2;          /* states                              */
    float alpha, beta;     /* outputs                             */
} ctrl_sogi_t;

void ctrl_sogi_init(ctrl_sogi_t *g, float w, float k, float ts);
void ctrl_sogi_retune(ctrl_sogi_t *g, float w, float k, float ts); /* keeps states */
void ctrl_sogi_reset(ctrl_sogi_t *g);
void ctrl_sogi_step(ctrl_sogi_t *g, float x);

/* ------------------------------------------------------------------------ */
/* Rate limiter (soft start of references).                                  */
/* ------------------------------------------------------------------------ */
typedef struct {
    float step_max;  /* max change per sample */
    float y;
} ctrl_ramp_t;

void  ctrl_ramp_init(ctrl_ramp_t *r, float rate_per_s, float ts, float y0);
float ctrl_ramp_step(ctrl_ramp_t *r, float target);

/* ------------------------------------------------------------------------ */
/* Phase accumulator for a sine reference, wrapped to [0, 2*pi).             */
/* ------------------------------------------------------------------------ */
typedef struct {
    float theta;
    float dtheta;
} ctrl_phase_t;

void  ctrl_phase_init(ctrl_phase_t *p, float freq_hz, float ts);
float ctrl_phase_step(ctrl_phase_t *p);
static inline void ctrl_phase_set_freq(ctrl_phase_t *p, float freq_hz, float ts)
{
    p->dtheta = CTRL_2PI_F * freq_hz * ts;
}

/* ------------------------------------------------------------------------ */
/* First-order low-pass filter (forward Euler), used for slow signals such   */
/* as the DC-link voltage feed-forward.                                      */
/* ------------------------------------------------------------------------ */
typedef struct {
    float alpha;
    float y;
} ctrl_lpf_t;

void  ctrl_lpf_init(ctrl_lpf_t *f, float fc_hz, float ts, float y0);
float ctrl_lpf_step(ctrl_lpf_t *f, float x);

#ifdef __cplusplus
}
#endif

#endif /* CTRL_H */
