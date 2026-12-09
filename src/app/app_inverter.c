/*
 * app_inverter.c - Single-phase full-bridge inverter, unipolar SPWM, with
 *                  optional P-f / Q-V droop for parallel operation.
 *
 * Open loop  : v_inv_ref = vref                       (DC-link feed-forward only)
 * Closed loop: iref   = PR(vref - vC) + C*dvref/dt  (outer voltage loop)
 *              v_inv_ref = vC + Kp_i*(iref - iL)        (inner current loop)
 *
 * Modulation: m = v_inv_ref/Vdc, dA = 0.5 + m/2, dB = 0.5 - m/2, so the bridge
 * output vAB = (dA - dB)*Vdc = v_inv_ref and switches at 2*fsw (unipolar).
 *
 * Droop (cmd->droop_mode != DROOP_OFF), see control/droop.h:
 *   every PWM period : SOGI P/Q meter on vC and iL (io = iL - C dvC/dt)
 *   every DROOP_DECIM: f = f_droop(P, k), amplitude = cmd->ref - n*Q,
 *                      k from the mode (0 / fixed / online from emulated SOC),
 *                      PR resonance and SOGIs retuned to f
 *   vref = amplitude * sin(theta),  dtheta/dt = 2*pi*f
 * Start on a live bus: if vC already carries the bus voltage (another board
 * is running), the reference starts at the measured phase and amplitude.
 */
#include "app.h"
#include "../control/ctrl.h"
#include "../control/droop.h"
#include <math.h>

#define INV_W0    (CTRL_2PI_F * INV_F_OUT_HZ)
#define INV_M_MAX (2.0f * (DUTY_MAX - 0.5f))

droop_cfg_t g_droop_cfg;
inv_ctx_t   g_inv;

void inv_droop_cfg_default(droop_cfg_t *cfg, unsigned unit)
{
    static const float s_tab[3] = DROOP_S_TABLE;
    static const float e_tab[3] = DROOP_E_WH_TABLE;
    unsigned i = (unit >= 1U && unit <= 3U) ? unit - 1U : 0U;

    cfg->pn_w        = DROOP_PN_W;
    cfg->f_nom_hz    = INV_F_OUT_HZ;
    cfg->m_hz_per_w  = DROOP_M_HZ_PER_W;
    cfg->n_v_per_var = DROOP_N_V_PER_VAR;
    cfg->s           = s_tab[i];
    cfg->gamma       = DROOP_GAMMA;
    cfg->e_rated_wh  = e_tab[i];
    cfg->soc_min     = DROOP_SOC_MIN;
    cfg->eta         = DROOP_ETA;
    cfg->gamma_max   = DROOP_GAMMA_MAX;
    cfg->rho         = DROOP_RHO;
    cfg->t_ref_h     = DROOP_T_REF_H;
    cfg->delta_t_h   = DROOP_DELTA_T_H;
    cfg->delta_p_pu  = DROOP_DELTA_P_PU;
}

void inv_ctx_init(inv_ctx_t *c, droop_cfg_t *cfg)
{
    c->cfg = cfg;
    ctrl_pr_init(&c->pr, INV_V_KP, INV_V_KR, INV_W0, INV_V_WC_RAD_S, CTRL_TS,
                 -INV_I_REF_MAX_A, INV_I_REF_MAX_A);
    ctrl_ramp_init(&c->amp, INV_SOFTSTART_V_S, CTRL_TS, 0.0f);
    ctrl_phase_init(&c->phase, INV_F_OUT_HZ, CTRL_TS);
    /* DC-link filter well below 2*f_out to reject the 100/120 Hz ripple. */
    ctrl_lpf_init(&c->vdc_lpf, 20.0f, CTRL_TS, INV_VDC_NOM_V);
    droop_pq_init(&c->pq, INV_W0, DROOP_SOGI_K, INV_C_F, DROOP_TAU_PQ_S, CTRL_TS);
    c->f_hz       = INV_F_OUT_HZ;
    c->w          = INV_W0;
    c->w_tuned    = INV_W0;
    c->amp_target = 0.0f;
    c->k          = 0.0f;
    c->soc        = DROOP_SOC0;
    c->soc_set    = -1.0f;
    c->decim      = 0U;
    c->synced     = false;
}

void inv_init(void)
{
    inv_droop_cfg_default(&g_droop_cfg, UNIT_ID);
    inv_ctx_init(&g_inv, &g_droop_cfg);
}

RAMFUNC void inv_step(const app_cmd_t *cmd, const app_meas_t *m,
                      app_out_t *out, app_status_t *st)
{
    inv_ctx_step(&g_inv, cmd, m, out, st);
}

static uint16_t inv_check(const app_meas_t *m, float vdc)
{
    uint16_t f = 0U;
    if ((m->i_l > INV_OCP_A) || (m->i_l < -INV_OCP_A))     { f |= APP_FAULT_OCP; }
    if ((m->v_out > INV_OVP_V) || (m->v_out < -INV_OVP_V)) { f |= APP_FAULT_OVP; }
    if (vdc < INV_VDC_UV_V)                                { f |= APP_FAULT_VIN_UV; }
    if (vdc > INV_VDC_TRIP_V)                              { f |= APP_FAULT_VIN_OV; }
    if (m->hw_fault)                                       { f |= APP_FAULT_DRIVER; }
    return f;
}

static void inv_off(app_out_t *out)
{
    out->pwm_on = false;
    out->duty_a = 0.5f;
    out->duty_b = 0.5f;
}

/* Move PR resonance and SOGIs to w when it has drifted (tanf: decimated). */
RAMFUNC static void inv_retune(inv_ctx_t *c, float w)
{
    if (fabsf(w - c->w_tuned) > 0.01f) {
        ctrl_pr_retune(&c->pr, w);
        droop_pq_retune(&c->pq, w);
        c->w_tuned = w;
    }
}

/* Droop law, run every DROOP_DECIM periods while running. */
RAMFUNC static void inv_droop_update(inv_ctx_t *c, droop_mode_t mode, float e_nom_pk)
{
    const float dt = (float)DROOP_DECIM * CTRL_TS;
    droop_cfg_t *cfg = c->cfg;
    float p = droop_pq_p(&c->pq);
    float q = droop_pq_q(&c->pq);

    /* Emulated battery: positive P discharges. */
    if (cfg->e_rated_wh > 0.0f && cfg->eta > 0.0f) {
        c->soc -= p * dt / (cfg->eta * cfg->e_rated_wh * 3600.0f);
        c->soc  = ctrl_clamp(c->soc, 0.0f, 1.0f);
    }

    if (mode == DROOP_OFF) {
        c->k          = 0.0f;
        c->f_hz       = INV_F_OUT_HZ;
        c->amp_target = e_nom_pk;
    } else {
        c->k    = droop_k(cfg, mode, p, c->soc);
        c->f_hz = ctrl_clamp(droop_freq_hz(cfg, p, c->k),
                             cfg->f_nom_hz - DROOP_F_DEV_MAX_HZ,
                             cfg->f_nom_hz + DROOP_F_DEV_MAX_HZ);
        c->amp_target = droop_amp_pk(cfg, e_nom_pk, q);
    }
    c->w = CTRL_2PI_F * c->f_hz;
    ctrl_phase_set_freq(&c->phase, c->f_hz, CTRL_TS);
    inv_retune(c, c->w);
}

RAMFUNC static void inv_publish(const inv_ctx_t *c, app_status_t *st)
{
    st->p_w   = droop_pq_p(&c->pq);
    st->q_var = droop_pq_q(&c->pq);
    st->f_hz  = c->f_hz;
    st->k     = c->k;
    st->soc   = c->soc;
}

RAMFUNC void inv_ctx_step(inv_ctx_t *c, const app_cmd_t *cmd, const app_meas_t *m,
                          app_out_t *out, app_status_t *st)
{
    float vdc = ctrl_lpf_step(&c->vdc_lpf, m->v_in);
    droop_mode_t mode = (cmd->droop_mode <= (uint16_t)DROOP_SDROOP_ONLINE)
                      ? (droop_mode_t)cmd->droop_mode : DROOP_OFF;

    /* The meter runs in every state: while idle it tracks a live bus for
     * a synchronized start. */
    droop_pq_step(&c->pq, m->v_out, m->i_l);
    if (c->soc_set >= 0.0f) {
        c->soc     = ctrl_clamp(c->soc_set, 0.0f, 1.0f);
        c->soc_set = -1.0f;
    }

    switch (st->state) {
    case APP_STATE_IDLE:
        inv_off(out);
        if (cmd->enable) {
            c->vdc_lpf.y = m->v_in;
            uint16_t f = inv_check(m, m->v_in);
            if (f != 0U) {
                st->fault = f;
                st->state = APP_STATE_FAULT;
            } else {
                float a_bus = droop_pq_v_amp(&c->pq);
                st->fault = 0U;
                c->synced = (mode != DROOP_OFF) &&
                            (a_bus > DROOP_SYNC_MIN_FRAC * cmd->ref);
                if (c->synced) {
                    /* Live bus: continue its sine. The next step advances
                     * theta by one sample, matching the next vC sample. */
                    c->amp.y       = ctrl_clamp(a_bus, 0.0f, cmd->ref);
                    c->phase.theta = droop_pq_v_phase(&c->pq);
                } else {
                    c->amp.y       = 0.0f;
                    c->phase.theta = 0.0f;
                }
                c->f_hz = INV_F_OUT_HZ;
                c->w    = INV_W0;
                ctrl_phase_set_freq(&c->phase, INV_F_OUT_HZ, CTRL_TS);
                inv_retune(c, INV_W0);
                c->pq.pf.y = 0.0f;
                c->pq.qf.y = 0.0f;
                c->amp_target = cmd->ref;
                c->decim = 0U;
                ctrl_pr_reset(&c->pr);
                st->state = APP_STATE_RUN;
            }
        }
        break;

    case APP_STATE_RUN: {
        uint16_t f = inv_check(m, vdc);
        if (f != 0U) {
            st->fault = f;
            st->state = APP_STATE_FAULT;
            inv_off(out);
            break;
        }
        if (!cmd->enable) {
            st->state = APP_STATE_IDLE;
            inv_off(out);
            break;
        }

        if (++c->decim >= DROOP_DECIM) {
            c->decim = 0U;
            inv_droop_update(c, mode, cmd->ref);
        }

        float amp  = ctrl_ramp_step(&c->amp,
                         ctrl_clamp(c->amp_target, 0.0f, 0.95f * INV_M_MAX * vdc));
        float th   = ctrl_phase_step(&c->phase);
        float vref = amp * sinf(th);
        float vinv;

#if (CONTROL_MODE == CTRL_CLOSED_LOOP)
        float iff  = INV_C_F * c->w * amp * cosf(th);   /* C*dvref/dt */
        float iref = ctrl_clamp(ctrl_pr_step(&c->pr, vref - m->v_out) + iff,
                                -INV_I_REF_MAX_A, INV_I_REF_MAX_A);
        vinv = m->v_out + INV_I_KP_OHM * (iref - m->i_l);
#else
        vinv = vref;
#endif

        float mi = ctrl_clamp(vinv / vdc, -INV_M_MAX, INV_M_MAX);
        out->duty_a = 0.5f + 0.5f * mi;
        out->duty_b = 0.5f - 0.5f * mi;
        out->pwm_on = true;
        st->ref_now  = amp;
        st->ref_inst = vref;
        break;
    }

    case APP_STATE_FAULT:
    default:
        inv_off(out);
        if (!cmd->enable) {
            st->state = APP_STATE_IDLE;
        }
        break;
    }
    inv_publish(c, st);
}
