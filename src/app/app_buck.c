/*
 * app_buck.c - Synchronous buck converter, cascaded voltage/current control.
 *
 *   vref --(ramp)--> [PI_v] --iref--> [PI_i] --vL--> duty = (vout + vL)/vin
 *                     ^ vout           ^ iL
 *
 * The inner loop controls the inductor voltage, so with the Vin feed-forward
 * its gain does not depend on the input voltage: Kp_i = wc_i * L.
 * The outer loop sees roughly 1/(sC): Kp_v = wc_v * C.
 *
 * CONTROL_MODE == CTRL_OPEN_LOOP: duty = vref / Vin, no feedback. Use it for
 * the first power-up and to check the sensors (including the current sign)
 * before closing the loops. Protections are active in both modes.
 */
#include "app.h"
#include "../control/ctrl.h"

static ctrl_pi_t   s_pi_v;
static ctrl_pi_t   s_pi_i;
static ctrl_ramp_t s_ramp;
static ctrl_lpf_t  s_vin_lpf;

void buck_init(void)
{
    const float wci  = CTRL_2PI_F * BUCK_I_LOOP_BW_HZ;
    const float wcv  = CTRL_2PI_F * BUCK_V_LOOP_BW_HZ;
    const float kp_i = wci * BUCK_L_H;
    const float kp_v = wcv * BUCK_C_F;

    /* Integral zero one decade below the current-loop crossover and a factor
     * of five below the voltage-loop crossover (faster load-step recovery). */
    ctrl_pi_init(&s_pi_i, kp_i, kp_i * wci / 10.0f, CTRL_TS,
                 -BUCK_VIN_NOM_V, BUCK_VIN_NOM_V);
    ctrl_pi_init(&s_pi_v, kp_v, kp_v * wcv / 5.0f, CTRL_TS,
                 BUCK_I_REF_MIN_A, BUCK_I_REF_MAX_A);
    ctrl_ramp_init(&s_ramp, BUCK_SOFTSTART_V_S, CTRL_TS, 0.0f);
    ctrl_lpf_init(&s_vin_lpf, 500.0f, CTRL_TS, BUCK_VIN_NOM_V);
}

static uint16_t buck_check(const app_meas_t *m)
{
    uint16_t f = 0U;
    if ((m->i_l > BUCK_OCP_A) || (m->i_l < -BUCK_OCP_A)) { f |= APP_FAULT_OCP; }
    if (m->v_out > BUCK_OVP_V)                           { f |= APP_FAULT_OVP; }
    if (m->v_in  < BUCK_VIN_UV_V)                        { f |= APP_FAULT_VIN_UV; }
    if (m->v_in  > BUCK_VIN_TRIP_V)                      { f |= APP_FAULT_VIN_OV; }
    if (m->hw_fault)                                     { f |= APP_FAULT_DRIVER; }
    return f;
}

static void buck_off(app_out_t *out)
{
    out->pwm_on = false;
    out->duty_a = 0.0f;
    out->duty_b = 0.0f;
}

RAMFUNC void buck_step(const app_cmd_t *cmd, const app_meas_t *m,
                       app_out_t *out, app_status_t *st)
{
    float vin = ctrl_lpf_step(&s_vin_lpf, m->v_in);

    switch (st->state) {
    case APP_STATE_IDLE:
        buck_off(out);
        if (cmd->enable) {
            uint16_t f = buck_check(m);
            if (f != 0U) {
                st->fault = f;
                st->state = APP_STATE_FAULT;
            } else {
                st->fault = 0U;
                /* Start the reference from the present output voltage so a
                 * pre-biased output is not discharged. */
                s_ramp.y = (m->v_out > 0.0f) ? m->v_out : 0.0f;
                s_vin_lpf.y = m->v_in;
                ctrl_pi_reset(&s_pi_v, 0.0f);
                ctrl_pi_reset(&s_pi_i, 0.0f);
                st->state = APP_STATE_RUN;
            }
        }
        break;

    case APP_STATE_RUN: {
        uint16_t f = buck_check(m);
        if (f != 0U) {
            st->fault = f;
            st->state = APP_STATE_FAULT;
            buck_off(out);
            break;
        }
        if (!cmd->enable) {
            st->state = APP_STATE_IDLE;
            buck_off(out);
            break;
        }

        float target = ctrl_clamp(cmd->ref, 0.0f, 0.9f * BUCK_OVP_V);
        float vref   = ctrl_ramp_step(&s_ramp, target);

#if (CONTROL_MODE == CTRL_CLOSED_LOOP)
        float iref   = ctrl_pi_step(&s_pi_v, vref - m->v_out);

        /* Limit the inner loop to what the duty range can produce, so its
         * anti-windup works against the real actuator limit. */
        s_pi_i.out_min = DUTY_MIN * vin - m->v_out;
        s_pi_i.out_max = DUTY_MAX * vin - m->v_out;
        float vl = ctrl_pi_step(&s_pi_i, iref - m->i_l);

        out->duty_a = ctrl_clamp((m->v_out + vl) / vin, DUTY_MIN, DUTY_MAX);
#else
        out->duty_a = ctrl_clamp(vref / vin, DUTY_MIN, DUTY_MAX);
#endif
        out->duty_b = 0.0f;
        out->pwm_on = true;
        st->ref_now  = vref;
        st->ref_inst = vref;
        break;
    }

    case APP_STATE_FAULT:
    default:
        buck_off(out);
        if (!cmd->enable) {
            st->state = APP_STATE_IDLE;  /* fault code stays visible */
        }
        break;
    }
}
