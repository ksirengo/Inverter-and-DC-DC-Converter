/*
 * app.h - Hardware-independent application interface.
 *
 * The ISR converts ADC results to physical units (app_meas_t), calls the
 * selected application's step function once per PWM period, and writes the
 * returned duty cycles to the ePWM modules. Applications never touch
 * hardware, so they can be simulated on a PC (see test/).
 */
#ifndef APP_H
#define APP_H

#include <stdbool.h>
#include <stdint.h>
#include "../config.h"
#include "../control/ctrl.h"
#include "../control/droop.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float v_out;  /* CH0: buck output voltage   | inverter capacitor voltage */
    float i_l;    /* CH1: inductor current      | inductor current           */
    float v_in;   /* CH2: buck input voltage    | DC-link voltage            */
    bool  hw_fault; /* gate driver reports a fault (or is not configured)    */
} app_meas_t;

/* Written from the debugger (CCS Expressions window) or a host interface. */
typedef struct {
    bool  enable;  /* 1 = start / run, 0 = stop (also clears a fault)       */
    float ref;     /* buck: Vout [V]   inverter: AC peak voltage [V]        */
                   /* (inverter with droop: no-load peak voltage E_n)       */
    uint16_t droop_mode; /* inverter only: droop_mode_t, 0 = off            */
} app_cmd_t;

typedef struct {
    float duty_a;  /* leg A (EPWM1) duty, 0..1                               */
    float duty_b;  /* leg B (EPWM2) duty, 0..1 (inverter only)               */
    bool  pwm_on;  /* false = all switches forced off via trip zone          */
} app_out_t;

typedef enum {
    APP_STATE_IDLE  = 0,
    APP_STATE_RUN   = 1,
    APP_STATE_FAULT = 2
} app_state_t;

/* Fault bits (latched until enable is cleared) */
#define APP_FAULT_OCP     0x0001U
#define APP_FAULT_OVP     0x0002U
#define APP_FAULT_VIN_UV  0x0004U
#define APP_FAULT_VIN_OV  0x0008U
#define APP_FAULT_DRIVER  0x0010U   /* gate-driver fault pin / setup failed */

typedef struct {
    app_state_t state;
    uint16_t    fault;
    float       ref_now;   /* ramped reference actually applied         */
    float       ref_inst;  /* instantaneous reference (inverter: sine)  */
    /* Inverter droop telemetry (also updated with droop off) */
    float       p_w;       /* filtered output active power              */
    float       q_var;     /* filtered output reactive power            */
    float       f_hz;      /* frequency command                         */
    float       k;         /* s-droop gain in use [Hz/W]                */
    float       soc;       /* emulated battery state of charge, pu      */
} app_status_t;

/* --- Synchronous buck ---------------------------------------------------- */
void buck_init(void);
void buck_step(const app_cmd_t *cmd, const app_meas_t *m,
               app_out_t *out, app_status_t *st);

/* --- Single-phase inverter ----------------------------------------------- */
/* All controller state lives in inv_ctx_t, so several inverters can be
 * simulated in one process (test/sim_parallel.c). The firmware uses one
 * static instance through inv_init() / inv_step(). */
typedef struct {
    ctrl_pr_t    pr;
    ctrl_ramp_t  amp;
    ctrl_phase_t phase;
    ctrl_lpf_t   vdc_lpf;
    droop_pq_t   pq;
    droop_cfg_t *cfg;       /* droop settings (writable at run time)      */
    float        f_hz;      /* frequency command                          */
    float        w;         /* 2*pi*f_hz                                  */
    float        w_tuned;   /* frequency the PR/SOGIs are tuned to        */
    float        amp_target;
    float        k;
    float        soc;       /* emulated battery SOC                       */
    float        soc_set;   /* write 0..1 to load a new SOC, then -1      */
    uint16_t     decim;
    bool         synced;    /* last start was phase-locked to a live bus  */
} inv_ctx_t;

/* Default droop settings for unit 1..3 (from config.h tables). */
void inv_droop_cfg_default(droop_cfg_t *cfg, unsigned unit);

void inv_ctx_init(inv_ctx_t *c, droop_cfg_t *cfg);
void inv_ctx_step(inv_ctx_t *c, const app_cmd_t *cmd, const app_meas_t *m,
                  app_out_t *out, app_status_t *st);

extern droop_cfg_t g_droop_cfg;   /* settings of this board (UNIT_ID)    */
extern inv_ctx_t   g_inv;         /* controller state, for the debugger  */
void inv_init(void);
void inv_step(const app_cmd_t *cmd, const app_meas_t *m,
              app_out_t *out, app_status_t *st);

/* --- Build-time selection ------------------------------------------------ */
#if (APP_SELECT == APP_BUCK)
#define app_init      buck_init
#define app_step      buck_step
#define APP_NUM_LEGS  1U
#define APP_DEFAULT_REF  BUCK_VOUT_REF_V
#else
#define app_init      inv_init
#define app_step      inv_step
#define APP_NUM_LEGS  2U
#define APP_DEFAULT_REF  INV_VAC_PEAK_V
#endif

#ifdef __cplusplus
}
#endif

#endif /* APP_H */
