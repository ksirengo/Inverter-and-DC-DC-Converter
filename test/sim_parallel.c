/*
 * sim_parallel.c - Three inverter boards in parallel on one AC bus, running
 * the real firmware controller (app_inverter.c, three inv_ctx_t instances).
 *
 * Bench being modelled (3x LAUNCHXL-F280049C + BOOSTXL-DRV8323RS):
 *
 *   board u: bridge --Lf--+-- vC_u --Rc_u--Lc_u--+
 *                         Cf                     |
 *                                                +-- PCC --+-- 10 ohm (from t = 0)
 *   (x3, Lc = 2.2/2.7/3.3 mH, Rc = 0.15/0.2/0.25)  |        +-- 6.8 ohm (t = 2 s)
 *                                                          +-- 6.8 ohm (t = 3 s)
 *                                                          +-- 8.2 ohm + 47 mH
 *
 * Timing as in sim.c: each board samples at the start of a PWM period and its
 * duty acts during the next period. Plant: RK4, SUBSTEPS per period.
 * A board with its bridge off is modelled as open (iL = 0; |vC| < Vdc).
 *
 * Sequence: board 1 black-starts at t = 0, boards 2 and 3 are enabled on the
 * live bus at 0.8 s and 1.0 s (synchronized start), load steps at 2 s, 3 s.
 * Run once per droop mode and compared with the Python EMT model
 * (sdroop_3ibr_python/single_phase_3inv_droop, `python run_comparison.py bench`).
 *
 * Build with -DCONTROL_MODE=1 -DBOARD_SELECT=2. Pass a directory as argv[1]
 * to write CSV waveforms (parallel_<mode>.csv, 1 kHz).
 */
#include "test_util.h"
#include "../src/app/app.h"
#include <string.h>

#define NU        3
#define SUBSTEPS  40
#define NX        (3 * NU + 1)      /* iL, vC, io per board + RL-branch current */

static const double LC_H[NU]  = { 2.2e-3, 2.7e-3, 3.3e-3 };
static const double RC_OHM[NU] = { 0.15, 0.20, 0.25 };
static const double R_BANK[3] = { 10.0, 6.8, 6.8 };
static const double T_BANK[3] = { 0.0, 2.0, 3.0 };
static const double R_RL = 8.2, L_RL = 47e-3;
static const double T_EN[NU]  = { 0.0, 0.8, 1.0 };
static const double T_END = 4.0;
static const double WIN[3][2] = { {1.8, 2.0}, {2.8, 3.0}, {3.8, 4.0} };

typedef struct {
    inv_ctx_t    ctx[NU];
    droop_cfg_t  cfg[NU];
    app_cmd_t    cmd[NU];
    app_status_t st[NU];
    app_out_t    applied[NU];
    double       x[NX];
    double       g_bank;            /* load-bank conductance */
    float        vdc;
} par_t;

typedef struct {
    double p_true[3][NU], p_est[3][NU], q_est[3][NU], f[3][NU], vpcc2[3];
    long   n[3];
    double il_peak[NU], il_peak_start[NU];
    int    fault_any;
    uint16_t fault_bits[NU];
} par_res_t;

static void deriv(const par_t *s, const double *x, const double vb[NU],
                  const bool on[NU], double *dx)
{
    double sum_io = 0.0;
    for (int u = 0; u < NU; u++) sum_io += x[3 * u + 2];
    double i_rl = x[3 * NU];
    double v = (sum_io - i_rl) / s->g_bank;
    for (int u = 0; u < NU; u++) {
        const double *xu = &x[3 * u];
        double *du = &dx[3 * u];
        du[0] = on[u] ? (vb[u] - xu[1]) / INV_L_H : 0.0;
        du[1] = (xu[0] - xu[2]) / INV_C_F;
        du[2] = (xu[1] - RC_OHM[u] * xu[2] - v) / LC_H[u];
    }
    dx[3 * NU] = (v - R_RL * i_rl) / L_RL;
}

static double v_pcc(const par_t *s)
{
    double sum_io = 0.0;
    for (int u = 0; u < NU; u++) sum_io += s->x[3 * u + 2];
    return (sum_io - s->x[3 * NU]) / s->g_bank;
}

static void plant_period(par_t *s)
{
    double vb[NU];
    bool on[NU];
    for (int u = 0; u < NU; u++) {
        on[u] = s->applied[u].pwm_on;
        vb[u] = (s->applied[u].duty_a - s->applied[u].duty_b) * s->vdc;
        if (!on[u]) s->x[3 * u] = 0.0;
    }
    const double h = (double)CTRL_TS / SUBSTEPS;
    double k1[NX], k2[NX], k3[NX], k4[NX], t[NX];
    for (int n = 0; n < SUBSTEPS; n++) {
        deriv(s, s->x, vb, on, k1);
        for (int i = 0; i < NX; i++) t[i] = s->x[i] + 0.5 * h * k1[i];
        deriv(s, t, vb, on, k2);
        for (int i = 0; i < NX; i++) t[i] = s->x[i] + 0.5 * h * k2[i];
        deriv(s, t, vb, on, k3);
        for (int i = 0; i < NX; i++) t[i] = s->x[i] + h * k3[i];
        deriv(s, t, vb, on, k4);
        for (int i = 0; i < NX; i++)
            s->x[i] += h / 6.0 * (k1[i] + 2.0 * k2[i] + 2.0 * k3[i] + k4[i]);
    }
}

static void par_run(droop_mode_t mode, par_res_t *r, FILE *csv)
{
    static par_t s;
    memset(&s, 0, sizeof s);
    memset(r, 0, sizeof *r);
    s.vdc = INV_VDC_NOM_V;
    for (int u = 0; u < NU; u++) {
        inv_droop_cfg_default(&s.cfg[u], (unsigned)(u + 1));
        inv_ctx_init(&s.ctx[u], &s.cfg[u]);
        s.cmd[u].enable     = false;
        s.cmd[u].ref        = INV_VAC_PEAK_V;
        s.cmd[u].droop_mode = (uint16_t)mode;
        s.applied[u].duty_a = s.applied[u].duty_b = 0.5f;
    }
    if (csv) fprintf(csv, "t,P1,P2,P3,Q1,Q2,Q3,f1,f2,f3,k1,k2,k3,vpcc,il1,il2,il3,state1,state2,state3\n");

    const long N = (long)(T_END / CTRL_TS + 0.5);
    for (long k = 0; k < N; k++) {
        double t = k * (double)CTRL_TS;
        s.g_bank = 0.0;
        for (int b = 0; b < 3; b++)
            if (t >= T_BANK[b]) s.g_bank += 1.0 / R_BANK[b];

        app_out_t next[NU];
        for (int u = 0; u < NU; u++) {
            if (t >= T_EN[u]) s.cmd[u].enable = true;
            app_meas_t m = { (float)s.x[3 * u + 1], (float)s.x[3 * u], s.vdc, false };
            inv_ctx_step(&s.ctx[u], &s.cmd[u], &m, &next[u], &s.st[u]);
        }

        /* statistics on the sampled state */
        double v = v_pcc(&s);
        for (int w = 0; w < 3; w++) {
            if (t >= WIN[w][0] && t < WIN[w][1]) {
                for (int u = 0; u < NU; u++) {
                    r->p_true[w][u] += s.x[3 * u + 1] * s.x[3 * u + 2];
                    r->p_est[w][u]  += s.st[u].p_w;
                    r->q_est[w][u]  += s.st[u].q_var;
                    r->f[w][u]      += s.st[u].f_hz;
                }
                r->vpcc2[w] += v * v;
                r->n[w]++;
            }
        }
        for (int u = 0; u < NU; u++) {
            double il = fabs(s.x[3 * u]);
            if (il > r->il_peak[u]) r->il_peak[u] = il;
            if (t >= T_EN[u] && t < T_EN[u] + 0.1 && il > r->il_peak_start[u])
                r->il_peak_start[u] = il;
            if (s.st[u].state == APP_STATE_FAULT) {
                r->fault_any = 1;
                r->fault_bits[u] |= s.st[u].fault;
            }
        }
        if (csv && (k % 20 == 0)) {
            fprintf(csv, "%.5f", t);
            for (int u = 0; u < NU; u++) fprintf(csv, ",%.4f", s.st[u].p_w);
            for (int u = 0; u < NU; u++) fprintf(csv, ",%.4f", s.st[u].q_var);
            for (int u = 0; u < NU; u++) fprintf(csv, ",%.6f", s.st[u].f_hz);
            for (int u = 0; u < NU; u++) fprintf(csv, ",%.6e", s.st[u].k);
            fprintf(csv, ",%.4f", v);
            for (int u = 0; u < NU; u++) fprintf(csv, ",%.4f", s.x[3 * u]);
            for (int u = 0; u < NU; u++) fprintf(csv, ",%d", (int)s.st[u].state);
            fprintf(csv, "\n");
        }

        plant_period(&s);
        for (int u = 0; u < NU; u++) s.applied[u] = next[u];
    }
    for (int w = 0; w < 3; w++) {
        double n = (double)r->n[w];
        for (int u = 0; u < NU; u++) {
            r->p_true[w][u] /= n;
            r->p_est[w][u]  /= n;
            r->q_est[w][u]  /= n;
            r->f[w][u]      /= n;
        }
        r->vpcc2[w] = sqrt(r->vpcc2[w] / n);
    }
}

/* Python EMT model, bench case (results_bench/summary.md): P [W], f [Hz]. */
static const double PY_P[3][3][NU] = {
    { {11.69, 11.69, 11.69}, {24.58, 24.58, 24.58}, {36.77, 36.77, 36.77} },   /* conventional */
    { {11.28, 11.87, 11.90}, {23.64, 25.02, 25.07}, {35.58, 37.34, 37.40} },   /* s-droop      */
    { {10.44, 12.19, 12.42}, {23.75, 24.91, 25.07}, {36.77, 36.77, 36.79} } }; /* online k     */
static const double PY_F[3][3] = {
    { 49.9533, 49.9017, 49.8529 },
    { 49.9673, 49.9096, 49.8504 },
    { 49.9582, 49.9050, 49.8529 } };

int main(int argc, char **argv)
{
    const char *dir = (argc > 1) ? argv[1] : NULL;
    static const char *names[3] = { "conventional", "sdroop", "sdroop_online" };
    static const char *labels[3] = { "conventional droop", "s-droop, fixed k",
                                     "s-droop, online k" };

    printf("Three boards in parallel (%s, Vdc %.0f V, %.0f V peak)\n",
           (CONTROL_MODE == CTRL_CLOSED_LOOP) ? "closed loop" : "open loop",
           INV_VDC_NOM_V, INV_VAC_PEAK_V);

    for (int mi = 0; mi < 3; mi++) {
        droop_mode_t mode = (droop_mode_t)(mi + 1);
        FILE *csv = NULL;
        if (dir) {
            char path[512];
            snprintf(path, sizeof path, "%s/parallel_%s.csv", dir, names[mi]);
            csv = fopen(path, "w");
        }
        par_res_t r;
        par_run(mode, &r, csv);
        if (csv) fclose(csv);

        printf("--- %s ---\n", labels[mi]);
        for (int w = 0; w < 3; w++) {
            printf("  stage %d: P = %6.2f / %6.2f / %6.2f W  (Python %5.2f / %5.2f / %5.2f)"
                   "  f = %.4f Hz (Python %.4f)  Vpcc = %.2f V rms\n", w + 1,
                   r.p_true[w][0], r.p_true[w][1], r.p_true[w][2],
                   PY_P[mi][w][0], PY_P[mi][w][1], PY_P[mi][w][2],
                   r.f[w][0], PY_F[mi][w], r.vpcc2[w]);
        }

        CHECK(!r.fault_any, "no faults (fault bits %04x %04x %04x)",
              r.fault_bits[0], r.fault_bits[1], r.fault_bits[2]);

        double ep = 0.0, ef = 0.0, esync = 0.0, eest = 0.0;
        for (int w = 0; w < 3; w++) {
            for (int u = 0; u < NU; u++) {
                double d = fabs(r.p_true[w][u] - PY_P[mi][w][u]);
                if (d > ep) ep = d;
                d = fabs(r.f[w][u] - PY_F[mi][w]);
                if (d > ef) ef = d;
                d = fabs(r.f[w][u] - r.f[w][0]);
                if (d > esync) esync = d;
                d = fabs(r.p_est[w][u] - r.p_true[w][u]);
                if (d > eest) eest = d;
            }
        }
        CHECK(ep < 0.75, "P per board matches the Python model (max diff %.3f W, 1.5 %% Pn)", ep);
        CHECK(ef < 0.005, "frequency matches the Python model (max diff %.2f mHz)", ef * 1e3);
        CHECK(esync < 1e-4, "boards share one frequency in steady state (spread %.3f mHz)", esync * 1e3);
        CHECK(eest < 0.3, "on-board P estimate (iL - C dvC/dt) within %.3f W of true P", eest);

        double ipk = 0.0, ist = 0.0;
        for (int u = 0; u < NU; u++) {
            if (r.il_peak[u] > ipk) ipk = r.il_peak[u];
            if (u > 0 && r.il_peak_start[u] > ist) ist = r.il_peak_start[u];
        }
        CHECK(ipk < INV_I_REF_MAX_A, "peak inductor current %.2f A < %.0f A clamp", ipk, INV_I_REF_MAX_A);
        CHECK(ist < 3.0, "synchronized start of boards 2, 3 on the live bus: peak %.2f A", ist);

        if (mode == DROOP_CONVENTIONAL) {
            double spread = 0.0;
            for (int u = 1; u < NU; u++) {
                double d = fabs(r.p_true[2][u] - r.p_true[2][0]);
                if (d > spread) spread = d;
            }
            CHECK(spread < 0.1, "conventional: equal P sharing despite unequal lines (spread %.3f W)", spread);
        } else if (mode == DROOP_SDROOP) {
            CHECK(r.p_true[2][1] - r.p_true[2][0] > 1.0 && r.p_true[2][2] - r.p_true[2][0] > 1.0,
                  "s-droop: board 1 (s = 0.55) carries less than boards 2, 3 (%.2f W less)",
                  r.p_true[2][1] - r.p_true[2][0]);
        } else {
            CHECK(r.p_true[0][1] - r.p_true[0][0] > 1.0,
                  "online k, light load: board 1 (lowest endurance) carries %.2f W less",
                  r.p_true[0][1] - r.p_true[0][0]);
            double spread = fabs(r.p_true[2][2] - r.p_true[2][0]);
            CHECK(spread < 0.3, "online k, heavy load (p > s): sharing back to equal (spread %.3f W)", spread);
        }
    }
    return TEST_SUMMARY();
}
