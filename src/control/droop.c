/*
 * droop.c - P/Q measurement and droop laws (see droop.h).
 */
#include "droop.h"
#include <math.h>

static float maxf(float a, float b) { return (a > b) ? a : b; }

/* False for NaN and +-inf; avoids depending on C99 isfinite() in the
 * C2000 run-time library. */
static bool finitef(float x) { return fabsf(x) <= 3.4e38f; }

RAMFUNC float droop_k_fixed(const droop_cfg_t *c)
{
    if (!(c->s > 0.0f && c->s < 1.0f)) {
        return 0.0f;
    }
    return c->gamma * c->m_hz_per_w / maxf(c->s, 1.0f - c->s);
}

RAMFUNC float droop_k_online(const droop_cfg_t *c, float p_w, float soc)
{
    /* Fail safe to conventional droop on any invalid setting or input. */
    if (!(c->pn_w > 0.0f) || !(c->s > 0.0f && c->s < 1.0f) ||
        !(c->e_rated_wh >= 0.0f) || !(c->m_hz_per_w >= 0.0f) ||
        !(c->gamma_max >= 0.0f) || !(c->rho >= 0.0f && c->rho < 1.0f) ||
        !(c->delta_t_h > 0.0f) || !(c->delta_p_pu > 0.0f) ||
        !finitef(p_w) || !finitef(soc)) {
        return 0.0f;
    }
    float p     = p_w / c->pn_w;
    float t_e_h = c->e_rated_wh * maxf(soc - c->soc_min, 0.0f) / c->pn_w;
    float phi_t = tanhf((t_e_h - c->t_ref_h) / c->delta_t_h);
    float phi_p = tanhf((c->s - p) / c->delta_p_pu);
    float g     = ctrl_clamp(c->gamma_max * phi_t * phi_p,
                             -c->gamma_max, c->gamma_max);
    float k_max = (1.0f - c->rho) * c->m_hz_per_w / maxf(c->s, 1.0f - c->s);
    return g * k_max;
}

RAMFUNC float droop_k(const droop_cfg_t *c, droop_mode_t mode, float p_w, float soc)
{
    switch (mode) {
    case DROOP_SDROOP:        return droop_k_fixed(c);
    case DROOP_SDROOP_ONLINE: return droop_k_online(c, p_w, soc);
    default:                  return 0.0f;
    }
}

RAMFUNC float droop_freq_hz(const droop_cfg_t *c, float p_w, float k)
{
    float p = p_w / c->pn_w;
    return c->f_nom_hz - c->m_hz_per_w * c->pn_w * p
         + k * c->pn_w * p * (p - c->s) * (p - 1.0f);
}

RAMFUNC float droop_amp_pk(const droop_cfg_t *c, float e_nom_pk, float q_var)
{
    return e_nom_pk - c->n_v_per_var * q_var;
}

/* ------------------------------------------------------------------------ */
/* P/Q meter                                                                 */
/* ------------------------------------------------------------------------ */
void droop_pq_init(droop_pq_t *m, float w0, float sogi_k, float c_f,
                   float tau_s, float ts)
{
    m->c_f = c_f;
    m->k   = sogi_k;
    m->ts  = ts;
    ctrl_sogi_init(&m->sv, w0, sogi_k, ts);
    ctrl_sogi_init(&m->si, w0, sogi_k, ts);
    m->w = w0;
    ctrl_lpf_init(&m->pf, 1.0f / (CTRL_2PI_F * tau_s), ts, 0.0f);
    ctrl_lpf_init(&m->qf, 1.0f / (CTRL_2PI_F * tau_s), ts, 0.0f);
    droop_pq_reset(m);
}

void droop_pq_reset(droop_pq_t *m)
{
    ctrl_sogi_reset(&m->sv);
    ctrl_sogi_reset(&m->si);
    m->pf.y = 0.0f;
    m->qf.y = 0.0f;
    m->p_inst = 0.0f;
    m->q_inst = 0.0f;
}

RAMFUNC void droop_pq_retune(droop_pq_t *m, float w)
{
    ctrl_sogi_retune(&m->sv, w, m->k, m->ts);
    ctrl_sogi_retune(&m->si, w, m->k, m->ts);
    m->w = w;
}

RAMFUNC void droop_pq_step(droop_pq_t *m, float v, float i_l)
{
    ctrl_sogi_step(&m->sv, v);
    ctrl_sogi_step(&m->si, i_l);
    float va = m->sv.alpha, vb = m->sv.beta;
    float cw = m->c_f * m->w;
    float ia = m->si.alpha + cw * vb;
    float ib = m->si.beta  - cw * va;
    m->p_inst = 0.5f * (va * ia + vb * ib);
    m->q_inst = 0.5f * (vb * ia - va * ib);
    ctrl_lpf_step(&m->pf, m->p_inst);
    ctrl_lpf_step(&m->qf, m->q_inst);
}

float droop_pq_v_amp(const droop_pq_t *m)
{
    return sqrtf(m->sv.alpha * m->sv.alpha + m->sv.beta * m->sv.beta);
}

float droop_pq_v_phase(const droop_pq_t *m)
{
    /* v_a = A sin(th), v_b = -A cos(th)  ->  th = atan2(v_a, -v_b) */
    float th = atan2f(m->sv.alpha, -m->sv.beta);
    return (th < 0.0f) ? th + CTRL_2PI_F : th;
}
