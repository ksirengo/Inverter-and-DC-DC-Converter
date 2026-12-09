/*
 * droop.h - Single-phase P/Q measurement and P-f / Q-V droop laws
 *           (conventional, s-droop with fixed k, s-droop with online k).
 *
 * Portable C99 float, no hardware or config.h dependency: runs on the C28x
 * and on a PC (unit tests, three-inverter simulation).
 *
 * The laws match the Python reference model
 * (sdroop_3ibr_python/single_phase_3inv_droop, which uses
 * sdroop_3ibr_3Bess_microgrid_003/sdroop.py):
 *
 *   p = P / Pn
 *   f = f_n - m Pn p + k Pn p (p - s)(p - 1)                      P-f
 *   E = E_n - n Q                                                Q-V (peak)
 *
 *   conventional : k = 0
 *   s-droop      : k = gamma m / max(s, 1-s)              (fixed, monotonic)
 *   online k     : T_E   = E_rated [SOC - SOC_min]+ / Pn  (hours)
 *                  gamma = clamp(gmax tanh((T_E-T_ref)/dT) tanh((s-p)/dp), +-gmax)
 *                  k     = gamma (1 - rho) m / max(s, 1-s)
 */
#ifndef DROOP_H
#define DROOP_H

#include <stdbool.h>
#include <stdint.h>
#include "ctrl.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    DROOP_OFF           = 0,  /* fixed frequency and amplitude (original firmware) */
    DROOP_CONVENTIONAL  = 1,  /* linear P-f, Q-V droop                              */
    DROOP_SDROOP        = 2,  /* s-droop, fixed k                                   */
    DROOP_SDROOP_ONLINE = 3   /* s-droop, k scheduled from (emulated) battery SOC   */
} droop_mode_t;

/* Per-inverter droop settings. Writable from the debugger at run time. */
typedef struct {
    float pn_w;          /* rated active power                            */
    float f_nom_hz;      /* no-load frequency                             */
    float m_hz_per_w;    /* linear P-f slope                              */
    float n_v_per_var;   /* Q-V slope, volts PEAK per var                 */
    float s;             /* s-droop shape point, 0 < s < 1                */
    float gamma;         /* fixed-k s-droop: k = gamma*m/max(s,1-s)       */
    /* online k */
    float e_rated_wh;    /* (emulated) battery energy                     */
    float soc_min;       /* usable-energy floor, pu                       */
    float eta;           /* battery -> AC efficiency                      */
    float gamma_max;
    float rho;           /* slope reserve, 0 <= rho < 1                   */
    float t_ref_h;
    float delta_t_h;
    float delta_p_pu;
} droop_cfg_t;

/* Fixed s-droop gain. */
float droop_k_fixed(const droop_cfg_t *c);

/* Online (endurance-scheduled) gain. Invalid settings or inputs fall back
 * to k = 0, i.e. conventional droop. */
float droop_k_online(const droop_cfg_t *c, float p_w, float soc);

/* Gain for a mode (0 for DROOP_OFF / DROOP_CONVENTIONAL). */
float droop_k(const droop_cfg_t *c, droop_mode_t mode, float p_w, float soc);

/* P-f characteristic for a given gain k. */
float droop_freq_hz(const droop_cfg_t *c, float p_w, float k);

/* Q-V characteristic: amplitude [V peak] for a nominal amplitude e_nom_pk. */
float droop_amp_pk(const droop_cfg_t *c, float e_nom_pk, float q_var);

/* ------------------------------------------------------------------------ */
/* Single-phase P/Q meter.                                                   */
/*   SOGIs on the capacitor voltage vC and the inductor current iL give      */
/*   alpha/beta (beta lags by 90 deg). The output current is estimated from  */
/*   the fundamental: io = iL - C dvC/dt, i.e.                               */
/*     io_a = iL_a + C w v_b ,  io_b = iL_b - C w v_a                        */
/*   P = (v_a io_a + v_b io_b)/2 ,  Q = (v_b io_a - v_a io_b)/2               */
/*   (Q > 0 for an inductive load), then first-order low-pass filters.       */
/* ------------------------------------------------------------------------ */
typedef struct {
    ctrl_sogi_t sv, si;
    ctrl_lpf_t  pf, qf;
    float c_f;       /* filter capacitance for the io estimate */
    float w;         /* frequency the SOGIs are tuned to       */
    float k, ts;
    float p_inst, q_inst;
} droop_pq_t;

void droop_pq_init(droop_pq_t *m, float w0, float sogi_k, float c_f,
                   float tau_s, float ts);
void droop_pq_reset(droop_pq_t *m);
void droop_pq_retune(droop_pq_t *m, float w);   /* follow the droop frequency */
void droop_pq_step(droop_pq_t *m, float v, float i_l);
static inline float droop_pq_p(const droop_pq_t *m) { return m->pf.y; }
static inline float droop_pq_q(const droop_pq_t *m) { return m->qf.y; }
/* Amplitude [V peak] and phase [rad, sine reference] of the voltage. */
float droop_pq_v_amp(const droop_pq_t *m);
float droop_pq_v_phase(const droop_pq_t *m);

#ifdef __cplusplus
}
#endif

#endif /* DROOP_H */
