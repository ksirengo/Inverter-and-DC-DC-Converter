/*
 * sim.c - Closed-loop simulation of the application code against averaged
 * power-stage models.
 *
 * Timing matches the firmware: the ADC samples at the start of PWM period k,
 * the ISR computes new duties during period k, and the compare shadow
 * registers load them at the next counter zero, so they act during period
 * k+1 (one period of transport delay). The plant is integrated with RK4 at
 * SUBSTEPS points per PWM period.
 *
 * Build with -DCONTROL_MODE=0 (open loop) or 1 (closed loop).
 * Pass a directory as argv[1] to write CSV waveforms.
 */
#include "test_util.h"
#include "../src/app/app.h"
#include "../src/control/ctrl.h"
#include <string.h>

#define SUBSTEPS 40

static FILE *s_csv = NULL;

/* Plant parameter error: the real L and C relative to the values in
 * config.h that the controller gains are designed for. */
static float s_lscale = 1.0f, s_cscale = 1.0f;

/* ------------------------------------------------------------------------ */
/* Plant: L-C with resistive load. x[0] = iL, x[1] = vC.                     */
/*   L diL/dt = v_bridge - vC ; C dvC/dt = iL - vC/R                         */
/* ------------------------------------------------------------------------ */
typedef struct { float L, C, R; } lc_t;

static void lc_deriv(const lc_t *p, float vb, const double x[2], double dx[2])
{
    dx[0] = (vb - x[1]) / p->L;
    dx[1] = (x[0] - x[1] / p->R) / p->C;
}

static void lc_period(const lc_t *p, float vb, double x[2])
{
    double h = (double)CTRL_TS / SUBSTEPS;
    for (int s = 0; s < SUBSTEPS; s++) {
        double k1[2], k2[2], k3[2], k4[2], t[2];
        lc_deriv(p, vb, x, k1);
        for (int i = 0; i < 2; i++) t[i] = x[i] + 0.5 * h * k1[i];
        lc_deriv(p, vb, t, k2);
        for (int i = 0; i < 2; i++) t[i] = x[i] + 0.5 * h * k2[i];
        lc_deriv(p, vb, t, k3);
        for (int i = 0; i < 2; i++) t[i] = x[i] + h * k3[i];
        lc_deriv(p, vb, t, k4);
        for (int i = 0; i < 2; i++)
            x[i] += h / 6.0 * (k1[i] + 2 * k2[i] + 2 * k3[i] + k4[i]);
    }
}

/* ------------------------------------------------------------------------ */
/* Buck                                                                      */
/* ------------------------------------------------------------------------ */
typedef struct {
    double x[2];
    float  vin, R;
    app_cmd_t    cmd;
    app_status_t st;
    app_out_t    applied;    /* duty acting in the current period */
    float i_peak;
    bool  hw_fault;          /* simulated gate-driver fault pin */
} buck_sim_t;

static void buck_sim_init(buck_sim_t *s, float vin, float R)
{
    memset(s, 0, sizeof(*s));
    s->vin = vin;
    s->R   = R;
    s->cmd.ref = BUCK_VOUT_REF_V;
    buck_init();
}

static void buck_sim_run(buck_sim_t *s, float seconds, float t0)
{
    lc_t p = { BUCK_L_H * s_lscale, BUCK_C_F * s_cscale, s->R };
    int n = (int)(seconds / CTRL_TS);
    for (int k = 0; k < n; k++) {
        app_meas_t m = { (float)s->x[1], (float)s->x[0], s->vin, s->hw_fault };
        app_out_t  next;
        buck_step(&s->cmd, &m, &next, &s->st);

        /* Synchronous buck: switch node averages to d*Vin while switching.
         * With PWM off, the inductor freewheels through the body diodes
         * (approximated: current decays to zero, clamped at 0 V / Vin). */
        if (s->applied.pwm_on) {
            lc_period(&p, s->applied.duty_a * s->vin, s->x);
        } else {
            float vb = (s->x[0] > 0.0) ? -0.7f : ((s->x[0] < 0.0) ? s->vin + 0.7f : (float)s->x[1]);
            double i0 = s->x[0];
            lc_period(&p, vb, s->x);
            if (i0 * s->x[0] < 0.0) s->x[0] = 0.0;
        }
        if (fabs(s->x[0]) > s->i_peak) s->i_peak = (float)fabs(s->x[0]);
        if (s_csv && (k % 10 == 0)) {
            fprintf(s_csv, "%.6f,%.4f,%.4f,%.4f,%.4f,%d\n", t0 + k * CTRL_TS,
                    s->st.ref_now, s->x[1], s->x[0], s->applied.duty_a, s->st.state);
        }
        s->applied = next;
    }
}

static int buck_tests(const char *dir)
{
    char path[512];
    const int closed = (CONTROL_MODE == CTRL_CLOSED_LOOP);
    printf("Buck converter, %s (Vin %.0f V -> %.0f V)\n",
           closed ? "closed loop (cascaded PI)" : "open loop (duty = vref/Vin)",
           BUCK_VIN_NOM_V, BUCK_VOUT_REF_V);
    buck_sim_t s;

    /* 1. Soft start and regulation into 6 ohm (2 A). */
    if (dir) {
        snprintf(path, sizeof path, "%s/buck_%s.csv", dir, closed ? "cl" : "ol");
        s_csv = fopen(path, "w");
    }
    if (s_csv) fprintf(s_csv, "t,vref,vout,il,duty,state\n");
    buck_sim_init(&s, BUCK_VIN_NOM_V, 6.0f);
    buck_sim_run(&s, 0.01f, 0.0f);
    CHECK(s.st.state == APP_STATE_IDLE && s.x[1] < 0.01, "stays off until enabled");
    s.cmd.enable = true;
    buck_sim_run(&s, 0.40f, 0.01f);
    float tss = 0.01f + BUCK_VOUT_REF_V / BUCK_SOFTSTART_V_S;
    CHECK(s.st.state == APP_STATE_RUN, "running after enable");
    CHECK(fabs(s.x[1] - BUCK_VOUT_REF_V) < 0.01 * BUCK_VOUT_REF_V,
          "regulates to %.2f V (soft start ~%.0f ms)", s.x[1], tss * 1e3);
    CHECK(s.i_peak < BUCK_I_REF_MAX_A, "start-up inductor current peak %.2f A", s.i_peak);

    /* 2. Load step 6 ohm -> 3 ohm (2 A -> 4 A). The undershoot is set by the
     * output capacitor and the voltage-loop bandwidth, dV ~ dI/(C*wc_v);
     * require that the loop achieves that estimate. */
    float vmin = 1e9f, t_settle = -1.0f;
    const float dv_est = 2.0f / (BUCK_C_F * CTRL_2PI_F * BUCK_V_LOOP_BW_HZ);
    s.R = 3.0f;
    for (int i = 0; i < 100; i++) {
        buck_sim_run(&s, 0.001f, 0.41f + i * 0.001f);
        if (s.x[1] < vmin) vmin = (float)s.x[1];
        if (fabs(s.x[1] - BUCK_VOUT_REF_V) > 0.01 * BUCK_VOUT_REF_V) t_settle = -1.0f;
        else if (t_settle < 0.0f) t_settle = (i + 1) * 1e-3f;
    }
    CHECK(BUCK_VOUT_REF_V - vmin < dv_est,
          "load step 2->4 A: undershoot %.2f V (C/bandwidth estimate %.2f V)",
          BUCK_VOUT_REF_V - vmin, dv_est);
    CHECK(t_settle > 0.0f && t_settle < 0.02f,
          "load step: back within 1%% after %.1f ms", t_settle * 1e3);

    /* Steady state: no limit cycle / oscillation. */
    float vlo = 1e9f, vhi = -1e9f;
    for (int i = 0; i < 200; i++) {
        buck_sim_run(&s, CTRL_TS, 0.51f + i * CTRL_TS);
        if (s.x[1] < vlo) vlo = (float)s.x[1];
        if (s.x[1] > vhi) vhi = (float)s.x[1];
    }
    CHECK(vhi - vlo < 0.005f, "steady state is quiet (%.2e V p-p over 10 ms)", vhi - vlo);

    /* 3. Input step 24 V -> 18 V. */
    s.vin = 18.0f;
    buck_sim_run(&s, 0.1f, 0.52f);
    CHECK(fabs(s.x[1] - BUCK_VOUT_REF_V) < 0.01 * BUCK_VOUT_REF_V,
          "input step 24->18 V: holds %.2f V", s.x[1]);

    /* 4. Disable: switches off. */
    s.cmd.enable = false;
    buck_sim_run(&s, 0.01f, 0.62f);
    CHECK(s.st.state == APP_STATE_IDLE && !s.applied.pwm_on, "disable turns PWM off");
    if (s_csv) { fclose(s_csv); s_csv = NULL; }

    /* 5. Short circuit at the output trips over-current. */
    buck_sim_init(&s, BUCK_VIN_NOM_V, 6.0f);
    s.cmd.enable = true;
    buck_sim_run(&s, 0.3f, 0.0f);
    s.R = 0.01f;
    s.i_peak = 0.0f;
    buck_sim_run(&s, 0.02f, 0.3f);
    CHECK(s.st.state == APP_STATE_FAULT && (s.st.fault & APP_FAULT_OCP),
          "output short -> OCP fault (fault=0x%04x), peak %.1f A", s.st.fault, s.i_peak);
    CHECK(!s.applied.pwm_on, "PWM is off after the fault");

    /* 6. Fault latches until enable is cleared; restart works after that. */
    s.R = 6.0f;
    buck_sim_run(&s, 0.01f, 0.32f);
    CHECK(s.st.state == APP_STATE_FAULT, "fault stays latched while enable = 1");
    s.cmd.enable = false;
    buck_sim_run(&s, 0.01f, 0.33f);
    s.cmd.enable = true;
    buck_sim_run(&s, 0.4f, 0.34f);
    CHECK(s.st.state == APP_STATE_RUN && fabs(s.x[1] - BUCK_VOUT_REF_V) < 0.12,
          "restart after clearing fault (%.2f V)", s.x[1]);

    /* 7. Gate-driver fault pin trips the converter. */
    buck_sim_init(&s, BUCK_VIN_NOM_V, 6.0f);
    s.cmd.enable = true;
    buck_sim_run(&s, 0.3f, 0.0f);
    s.hw_fault = true;
    buck_sim_run(&s, 0.001f, 0.3f);
    CHECK(s.st.state == APP_STATE_FAULT && (s.st.fault & APP_FAULT_DRIVER) && !s.applied.pwm_on,
          "gate-driver fault -> DRIVER fault, PWM off (fault=0x%04x)", s.st.fault);
    s.cmd.enable = false;
    buck_sim_run(&s, 0.01f, 0.31f);
    s.cmd.enable = true;
    buck_sim_run(&s, 0.01f, 0.32f);
    CHECK(s.st.state == APP_STATE_FAULT, "cannot restart while the driver still reports a fault");

    /* 8. Refuses to start with input under-voltage. */
    buck_sim_init(&s, 10.0f, 6.0f);
    s.cmd.enable = true;
    buck_sim_run(&s, 0.01f, 0.0f);
    CHECK(s.st.state == APP_STATE_FAULT && (s.st.fault & APP_FAULT_VIN_UV),
          "Vin = 10 V -> under-voltage fault, no switching");
    return 0;
}

/* ------------------------------------------------------------------------ */
/* Inverter                                                                  */
/* ------------------------------------------------------------------------ */
typedef struct {
    double x[2];
    float  vdc, R;
    app_cmd_t    cmd;
    app_status_t st;
    app_out_t    applied;
} inv_sim_t;

static void inv_sim_init(inv_sim_t *s, float vdc, float R)
{
    memset(s, 0, sizeof(*s));
    s->vdc = vdc;
    s->R   = R;
    s->cmd.ref = INV_VAC_PEAK_V;
    s->applied.duty_a = s->applied.duty_b = 0.5f;
    inv_init();
}

/* Runs whole output cycles; returns amplitude of the fundamental (Fourier),
 * THD up to the 40th harmonic and the RMS tracking error against the
 * instantaneous reference over the last cycle. */
typedef struct { float fund, thd, err_rms, i_peak; } inv_meas_t;

static inv_meas_t inv_sim_run(inv_sim_t *s, int cycles, float t0)
{
    lc_t p = { INV_L_H * s_lscale, INV_C_F * s_cscale, s->R };
    const int N = (int)(1.0f / (INV_F_OUT_HZ * CTRL_TS) + 0.5f);  /* per cycle */
    static float v[2000], r[2000];
    inv_meas_t res = { 0 };

    for (int c = 0; c < cycles; c++) {
        for (int k = 0; k < N; k++) {
            app_meas_t m = { (float)s->x[1], (float)s->x[0], s->vdc, false };
            app_out_t  next;
            inv_step(&s->cmd, &m, &next, &s->st);
            v[k] = (float)s->x[1];
            r[k] = s->st.ref_inst;

            float vb = s->applied.pwm_on
                     ? (s->applied.duty_a - s->applied.duty_b) * s->vdc : 0.0f;
            if (!s->applied.pwm_on) {   /* bridge off: model as open, iL -> 0 */
                s->x[0] = 0.0;
                vb = (float)s->x[1];
            }
            lc_period(&p, vb, s->x);
            if (fabs(s->x[0]) > res.i_peak) res.i_peak = (float)fabs(s->x[0]);
            if (s_csv && (k % 4 == 0)) {
                fprintf(s_csv, "%.6f,%.4f,%.4f,%.4f,%.4f,%d\n",
                        t0 + (c * N + k) * CTRL_TS, r[k], v[k], s->x[0],
                        s->applied.duty_a, s->st.state);
            }
            s->applied = next;
        }
    }
    /* Fourier analysis of the last cycle. Note the one-sample shift between
     * v[k] (state at start of period) and the reference computed from it. */
    double h2 = 0.0, e2 = 0.0;
    for (int h = 1; h <= 40; h++) {
        double a = 0.0, b = 0.0;
        for (int k = 0; k < N; k++) {
            double th = 2.0 * M_PI * h * k / N;
            a += v[k] * cos(th);
            b += v[k] * sin(th);
        }
        double amp = 2.0 * sqrt(a * a + b * b) / N;
        if (h == 1) res.fund = (float)amp; else h2 += amp * amp;
    }
    for (int k = 0; k < N; k++) e2 += (v[k] - r[k]) * (v[k] - r[k]);
    res.thd     = (float)(sqrt(h2) / res.fund);
    res.err_rms = (float)sqrt(e2 / N);
    return res;
}

static int inv_tests(const char *dir)
{
    char path[512];
    const int closed = (CONTROL_MODE == CTRL_CLOSED_LOOP);
    printf("Inverter, %s (Vdc %.0f V, %.0f V peak, %.0f Hz)\n",
           closed ? "closed loop (PR + inner current P)" : "open loop",
           INV_VDC_NOM_V, INV_VAC_PEAK_V, INV_F_OUT_HZ);
    inv_sim_t s;
    inv_meas_t r;

    if (dir) {
        snprintf(path, sizeof path, "%s/inverter_%s.csv", dir, closed ? "cl" : "ol");
        s_csv = fopen(path, "w");
    }
    if (s_csv) fprintf(s_csv, "t,vref,vout,il,duty_a,state\n");

    /* 1. Soft start into 10 ohm (2.4 A peak). */
    inv_sim_init(&s, INV_VDC_NOM_V, 10.0f);
    s.cmd.enable = true;
    r = inv_sim_run(&s, 50, 0.0f);   /* 1 s: ramp takes 0.5 s */
    CHECK(s.st.state == APP_STATE_RUN, "running after enable");
    float tol = closed ? 0.01f : 0.05f;
    CHECK(fabsf(r.fund - INV_VAC_PEAK_V) < tol * INV_VAC_PEAK_V,
          "fundamental %.2f V peak (target %.1f, tol %.0f%%)", r.fund, INV_VAC_PEAK_V, tol * 100);
    CHECK(r.thd < 0.02f, "THD %.2f%%", r.thd * 100);
    if (closed) {
        CHECK(r.err_rms < 0.03f * INV_VAC_PEAK_V,
              "tracking error %.3f V rms", r.err_rms);
    }

    /* 2. Load step 10 ohm -> 5 ohm. */
    s.R = 5.0f;
    r = inv_sim_run(&s, 25, 1.0f);
    CHECK(fabsf(r.fund - INV_VAC_PEAK_V) < tol * INV_VAC_PEAK_V,
          "after load step 10->5 ohm: %.2f V peak", r.fund);
    CHECK(r.i_peak < INV_OCP_A, "current peak %.2f A below OCP", r.i_peak);

    /* 3. DC-link drop to 5/6 of nominal (48 -> 40 V, 42 -> 35 V). */
    s.vdc = INV_VDC_NOM_V * 5.0f / 6.0f;
    r = inv_sim_run(&s, 25, 1.5f);
    CHECK(fabsf(r.fund - INV_VAC_PEAK_V) < tol * INV_VAC_PEAK_V,
          "after Vdc %.0f->%.0f V: %.2f V peak", INV_VDC_NOM_V, s.vdc, r.fund);
    if (s_csv) { fclose(s_csv); s_csv = NULL; }

    /* 4. Output short. Open loop: the current runs away and trips OCP.
     * Closed loop: the clamped current reference limits the current below
     * the OCP threshold, so the inverter keeps running in current limit. */
    s.R = 0.05f;
    r = inv_sim_run(&s, 5, 2.0f);
    if (closed) {
        CHECK(s.st.state == APP_STATE_RUN && r.i_peak < INV_OCP_A,
              "output short -> current limited to %.2f A peak (ref clamp %.0f A, OCP %.0f A)",
              r.i_peak, INV_I_REF_MAX_A, INV_OCP_A);
        s.cmd.enable = false;
        inv_sim_run(&s, 1, 2.1f);
        CHECK(!s.applied.pwm_on, "bridge off after disable");
    } else {
        CHECK(s.st.state == APP_STATE_FAULT && (s.st.fault & APP_FAULT_OCP),
              "output short -> OCP fault (fault=0x%04x)", s.st.fault);
        CHECK(!s.applied.pwm_on, "bridge off after the fault");
    }

    /* 5. DC-link under-voltage blocks start. */
    inv_sim_init(&s, 20.0f, 10.0f);
    s.cmd.enable = true;
    inv_sim_run(&s, 1, 0.0f);
    CHECK(s.st.state == APP_STATE_FAULT && (s.st.fault & APP_FAULT_VIN_UV),
          "Vdc = 20 V -> under-voltage fault");
    return 0;
}

/* ------------------------------------------------------------------------ */
/* Robustness: +/-50 % L and C error, and light / no load.                   */
/* ------------------------------------------------------------------------ */
/* Allowed steady-state peak-to-peak output ripple in the robustness runs.
 * Open loop at no load: nothing damps the LC in this lossless model, so the
 * step from the minimum duty at start-up (DUTY_MIN * Vin) keeps ringing;
 * require only that it stays within twice that step (no growth). */
static float buck_ripple_limit(int closed, float r_load)
{
    if (closed || r_load < 100.0f) {
        return 0.01f;
    }
    return 2.0f * DUTY_MIN * BUCK_VIN_NOM_V;
}

static void robustness_tests(void)
{
    static const float sc[4][2] = { {0.5f, 0.5f}, {1.5f, 1.5f}, {0.5f, 1.5f}, {1.5f, 0.5f} };
    static const float loads_buck[2] = { 6.0f, 1000.0f };
    static const float loads_inv[2]  = { 10.0f, 1e6f };
    const int closed = (CONTROL_MODE == CTRL_CLOSED_LOOP);

    printf("Robustness (L, C at 50..150 %% of design values; rated and no load)\n");
    for (int i = 0; i < 4; i++) {
        for (int j = 0; j < 2; j++) {
            s_lscale = sc[i][0];
            s_cscale = sc[i][1];

            buck_sim_t b;
            buck_sim_init(&b, BUCK_VIN_NOM_V, loads_buck[j]);
            b.cmd.enable = true;
            buck_sim_run(&b, 0.4f, 0.0f);
            float lo = 1e9f, hi = -1e9f;
            for (int k = 0; k < 400; k++) {
                buck_sim_run(&b, CTRL_TS, 0.0f);
                if (b.x[1] < lo) lo = (float)b.x[1];
                if (b.x[1] > hi) hi = (float)b.x[1];
            }
            CHECK(b.st.state == APP_STATE_RUN && fabsf(0.5f * (lo + hi) - BUCK_VOUT_REF_V) < 0.12f
                  && hi - lo < buck_ripple_limit(closed, loads_buck[j]),
                  "buck L x%.1f C x%.1f R=%4.0f ohm: %.3f V, %.1e V p-p",
                  s_lscale, s_cscale, loads_buck[j], 0.5f * (lo + hi), hi - lo);

            inv_sim_t v;
            inv_sim_init(&v, INV_VDC_NOM_V, loads_inv[j]);
            v.cmd.enable = true;
            inv_meas_t r = inv_sim_run(&v, 60, 0.0f);
            float tol = closed ? 0.02f : 0.06f;
            CHECK(v.st.state == APP_STATE_RUN && fabsf(r.fund - INV_VAC_PEAK_V) < tol * INV_VAC_PEAK_V
                  && r.thd < 0.03f,
                  "inverter L x%.1f C x%.1f R=%s: %.2f V peak, THD %.2f%%",
                  s_lscale, s_cscale, (j == 0) ? "10 ohm" : "open  ", r.fund, r.thd * 100);
        }
    }
    s_lscale = s_cscale = 1.0f;
}

int main(int argc, char **argv)
{
    const char *dir = (argc > 1) ? argv[1] : NULL;
    buck_tests(dir);
    inv_tests(dir);
    robustness_tests();
    return TEST_SUMMARY();
}
