/*
 * Unit tests for the SOGI, the single-phase P/Q meter and the droop laws.
 *
 * Reference values for the droop laws come from the Python model
 * (sdroop_3ibr_python/single_phase_3inv_droop, launchpad_bench_params()):
 * Pn = 50 W, m = 0.004 Hz/W, s = 0.55 / 0.74 / 0.75, gamma = 0.6,
 * E = 35 / 52.5 / 70 Wh, SOC_min = 0.2, gamma_max = 0.4, rho = 0.2,
 * T_ref = 0.42 h, dT = 0.15 h, dp = 0.05.
 */
#include "test_util.h"
#include "../src/control/ctrl.h"
#include "../src/control/droop.h"

#define TS (1.0f / 20000.0f)
#define W0 (CTRL_2PI_F * 50.0f)

static void cfg_unit(droop_cfg_t *c, int unit)
{
    static const float s[3] = { 0.55f, 0.74f, 0.75f };
    static const float e[3] = { 35.0f, 52.5f, 70.0f };
    c->pn_w = 50.0f;  c->f_nom_hz = 50.0f;  c->m_hz_per_w = 0.004f;
    c->n_v_per_var = 0.048f;  c->s = s[unit];  c->gamma = 0.6f;
    c->e_rated_wh = e[unit];  c->soc_min = 0.2f;  c->eta = 0.9604f;
    c->gamma_max = 0.4f;  c->rho = 0.2f;  c->t_ref_h = 0.42f;
    c->delta_t_h = 0.15f;  c->delta_p_pu = 0.05f;
}

static void test_sogi(void)
{
    printf("SOGI quadrature generator\n");
    ctrl_sogi_t g;
    ctrl_sogi_init(&g, W0, 1.41421356f, TS);
    float ea = 0.0f, eb = 0.0f;
    const int N = (int)(0.5f / TS);
    for (int k = 0; k < N; k++) {
        float th = W0 * k * TS;
        ctrl_sogi_step(&g, 24.0f * sinf(th));
        if (k > N - 400) {   /* last cycle */
            float da = fabsf(g.alpha - 24.0f * sinf(th));
            float db = fabsf(g.beta  + 24.0f * cosf(th));
            if (da > ea) ea = da;
            if (db > eb) eb = db;
        }
    }
    CHECK(ea < 0.05f, "alpha tracks the input (max err %.4f V of 24 V)", ea);
    CHECK(eb < 0.05f, "beta = input delayed by 90 deg (max err %.4f V)", eb);

    /* DC offset is rejected in alpha (band-pass) */
    ctrl_sogi_reset(&g);
    for (int k = 0; k < N; k++) ctrl_sogi_step(&g, 1.0f);
    CHECK(fabsf(g.alpha) < 1e-3f, "alpha rejects DC (%.2e)", g.alpha);
}

/* Drive the meter with v = V sin(th), iL = io + C dv/dt, io = I sin(th - phi). */
static void run_meter(droop_pq_t *m, float V, float I, float phi, float c_true,
                      float seconds)
{
    const int N = (int)(seconds / TS);
    for (int k = 0; k < N; k++) {
        float th = W0 * k * TS;
        float v  = V * sinf(th);
        float io = I * sinf(th - phi);
        float il = io + c_true * V * W0 * cosf(th);
        droop_pq_step(m, v, il);
    }
}

static void test_pq(void)
{
    printf("Single-phase P/Q meter\n");
    droop_pq_t m;
    const float V = 24.0f, I = 3.0f, C = 10e-6f;

    droop_pq_init(&m, W0, 1.41421356f, 0.0f, 0.03f, TS);
    run_meter(&m, V, I, 0.0f, 0.0f, 0.5f);
    CHECK(fabsf(droop_pq_p(&m) - 36.0f) < 0.1f && fabsf(droop_pq_q(&m)) < 0.1f,
          "resistive: P = %.3f W (36), Q = %.3f var (0)", droop_pq_p(&m), droop_pq_q(&m));

    droop_pq_reset(&m);
    run_meter(&m, V, I, 0.5f, 0.0f, 0.5f);
    float p_ref = 0.5f * V * I * cosf(0.5f), q_ref = 0.5f * V * I * sinf(0.5f);
    CHECK(fabsf(droop_pq_p(&m) - p_ref) < 0.1f && fabsf(droop_pq_q(&m) - q_ref) < 0.1f,
          "inductive (phi = 0.5 rad): P = %.3f (%.3f), Q = %.3f (%.3f, > 0)",
          droop_pq_p(&m), p_ref, droop_pq_q(&m), q_ref);

    /* iL includes the filter-capacitor current; the meter removes it. */
    droop_pq_init(&m, W0, 1.41421356f, C, 0.03f, TS);
    run_meter(&m, V, I, 0.5f, C, 0.5f);
    CHECK(fabsf(droop_pq_p(&m) - p_ref) < 0.1f && fabsf(droop_pq_q(&m) - q_ref) < 0.1f,
          "capacitor current removed: P = %.3f, Q = %.3f", droop_pq_p(&m), droop_pq_q(&m));

    /* 20 % error in C only shifts Q by dC*w*V^2/2 */
    droop_pq_reset(&m);
    run_meter(&m, V, I, 0.5f, 1.2f * C, 0.5f);
    float dq = 0.2f * C * W0 * V * V / 2.0f;
    CHECK(fabsf(droop_pq_p(&m) - p_ref) < 0.1f && fabsf(droop_pq_q(&m) - (q_ref - dq)) < 0.1f,
          "C +20%%: P unchanged (%.3f), Q off by %.3f var (expected %.3f)",
          droop_pq_p(&m), droop_pq_q(&m) - q_ref, -dq);

    float amp = droop_pq_v_amp(&m), ph = droop_pq_v_phase(&m);
    float th_now = fmodf(W0 * ((int)(0.5f / TS) - 1) * TS, CTRL_2PI_F);
    float dph = fabsf(remainderf(ph - th_now, CTRL_2PI_F));
    CHECK(fabsf(amp - V) < 0.05f && dph < 0.01f,
          "voltage amplitude %.3f V, phase error %.4f rad (for synchronized start)", amp, dph);
}

/* Python reference: f [Hz] for P in {11.69, 25, 36.77} W, units 1..3 */
static void test_laws(void)
{
    printf("Droop laws vs Python reference\n");
    static const float P[3] = { 11.69f, 25.0f, 36.77f };
    static const double f_sd[3][3] = {
        { 49.965598537, 49.967944773, 49.968035329 },
        { 49.902727273, 49.909729730, 49.910000000 },
        { 49.845048785, 49.853065151, 49.853374555 } };
    static const double f_on08[3][3] = {
        { 49.953240000, 49.960183411, 49.961072699 },
        { 49.900000000, 49.904593635, 49.905293554 },
        { 49.852920000, 49.852926288, 49.852988336 } };
    static const double f_on05[3][3] = {
        { 49.947404490, 49.948500218, 49.953240000 },
        { 49.899019231, 49.896864246, 49.900000000 },
        { 49.849207779, 49.852915708, 49.852920000 } };
    static const double k_fixed[3] = { 4.363636364e-03, 3.243243243e-03, 3.2e-03 };

    droop_cfg_t c[3];
    for (int u = 0; u < 3; u++) cfg_unit(&c[u], u);

    double e_conv = 0, e_sd = 0, e_on = 0, e_k = 0;
    for (int u = 0; u < 3; u++) {
        double ek = fabs(droop_k_fixed(&c[u]) - k_fixed[u]);
        if (ek > e_k) e_k = ek;
        for (int j = 0; j < 3; j++) {
            double fc = droop_freq_hz(&c[u], P[j], droop_k(&c[u], DROOP_CONVENTIONAL, P[j], 0.8f));
            double fr = 50.0 - 0.004 * P[j];
            if (fabs(fc - fr) > e_conv) e_conv = fabs(fc - fr);
            double fs = droop_freq_hz(&c[u], P[j], droop_k(&c[u], DROOP_SDROOP, P[j], 0.8f));
            if (fabs(fs - f_sd[j][u]) > e_sd) e_sd = fabs(fs - f_sd[j][u]);
            double f8 = droop_freq_hz(&c[u], P[j], droop_k(&c[u], DROOP_SDROOP_ONLINE, P[j], 0.8f));
            double f5 = droop_freq_hz(&c[u], P[j], droop_k(&c[u], DROOP_SDROOP_ONLINE, P[j], 0.5f));
            if (fabs(f8 - f_on08[j][u]) > e_on) e_on = fabs(f8 - f_on08[j][u]);
            if (fabs(f5 - f_on05[j][u]) > e_on) e_on = fabs(f5 - f_on05[j][u]);
        }
    }
    CHECK(e_k < 1e-8, "fixed k matches (max err %.2e Hz/W)", e_k);
    CHECK(e_conv < 2e-5, "conventional f matches (max err %.2e Hz)", e_conv);
    CHECK(e_sd < 2e-5, "s-droop f matches (max err %.2e Hz)", e_sd);
    CHECK(e_on < 2e-5, "online-k f matches at SOC 0.8 and 0.5 (max err %.2e Hz)", e_on);

    /* End points are shared by all laws: f(0) = f_n, f(Pn) = f_n - m Pn */
    float f0 = droop_freq_hz(&c[0], 0.0f, droop_k_fixed(&c[0]));
    float f1 = droop_freq_hz(&c[0], 50.0f, droop_k_fixed(&c[0]));
    CHECK(fabsf(f0 - 50.0f) < 1e-5f && fabsf(f1 - 49.8f) < 1e-4f,
          "end points f(0) = %.4f, f(Pn) = %.4f", f0, f1);

    /* Monotonic (strictly decreasing) over 0..Pn for every unit and law,
     * online k at SOC from empty to full. */
    int mono = 1;
    for (int u = 0; u < 3; u++) {
        for (int mode = 1; mode <= 3; mode++) {
            for (float soc = 0.0f; soc <= 1.0f; soc += 0.1f) {
                float fprev = 1e9f;
                for (int i = 0; i <= 500; i++) {
                    float p = 0.1f * i;
                    float f = droop_freq_hz(&c[u], p, droop_k(&c[u], (droop_mode_t)mode, p, soc));
                    if (f >= fprev) mono = 0;
                    fprev = f;
                }
            }
        }
    }
    CHECK(mono, "f(P) strictly decreasing on [0, Pn]: all units, laws and SOC");

    /* Fail-safe: invalid settings fall back to conventional droop */
    droop_cfg_t bad = c[0];
    bad.s = 1.5f;
    CHECK(droop_k_online(&bad, 20.0f, 0.8f) == 0.0f && droop_k_fixed(&bad) == 0.0f,
          "s outside (0,1) -> k = 0");
    CHECK(droop_k_online(&c[0], NAN, 0.8f) == 0.0f, "NaN power -> k = 0");

    float a = droop_amp_pk(&c[0], 24.0f, 25.0f);
    CHECK(fabsf(a - 22.8f) < 1e-4f, "Q-V: 5 %% drop at Qn (%.3f V peak)", a);
}

int main(void)
{
    test_sogi();
    test_pq();
    test_laws();
    return TEST_SUMMARY();
}
