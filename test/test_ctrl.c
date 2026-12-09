/* Unit tests for the control blocks in src/control. */
#include "test_util.h"
#include "../src/control/ctrl.h"

static void test_pi(void)
{
    printf("PI controller\n");
    ctrl_pi_t pi;
    ctrl_pi_init(&pi, 2.0f, 100.0f, 1e-3f, -1.0f, 1.0f);

    float u = ctrl_pi_step(&pi, 0.1f);
    CHECK(fabsf(u - (0.2f + 0.01f)) < 1e-6f, "first step = kp*e + ki*ts*e (%.4f)", u);

    for (int k = 0; k < 10000; k++) {
        u = ctrl_pi_step(&pi, 1.0f);
    }
    CHECK(u == 1.0f, "output clamps at out_max");
    CHECK(pi.integ <= 1.0f + 1e-6f, "integrator does not wind up (%.3f)", pi.integ);

    /* After saturation, a negative error must pull the output off the limit
     * immediately (no wind-up delay). */
    u = ctrl_pi_step(&pi, -0.2f);
    CHECK(u < 1.0f, "leaves saturation on first negative error (%.3f)", u);
}

static void test_pr(void)
{
    printf("PR controller\n");
    const float ts = 1.0f / 20000.0f;
    const float f0 = 50.0f;
    const float w0 = CTRL_2PI_F * f0;
    ctrl_pr_t pr;
    ctrl_pr_init(&pr, 0.0f, 1.0f, w0, 5.0f, ts, -1e9f, 1e9f);

    /* Measure steady-state gain at f0 and at 3*f0 with a sine input. */
    float gain[2];
    float freqs[2] = { f0, 3.0f * f0 };
    for (int n = 0; n < 2; n++) {
        ctrl_pr_reset(&pr);
        float peak = 0.0f;
        int   N    = (int)(4.0f / ts);  /* 4 s, settles (tau = 1/wc = 0.2 s) */
        for (int k = 0; k < N; k++) {
            float y = ctrl_pr_step(&pr, sinf(CTRL_2PI_F * freqs[n] * k * ts));
            if (k > N - (int)(0.1f / ts) && fabsf(y) > peak) {
                peak = fabsf(y);
            }
        }
        gain[n] = peak;
    }
    /* Ideal: kr * 2wc*jw0/(2wc*jw0) = kr = 1 at w0. */
    CHECK(fabsf(gain[0] - 1.0f) < 0.02f, "gain at f0 = kr (%.4f)", gain[0]);
    CHECK(gain[1] < 0.02f, "gain at 3*f0 is small (%.4f)", gain[1]);

    /* No DC gain: constant input decays to zero output. */
    ctrl_pr_reset(&pr);
    float y = 0.0f;
    for (int k = 0; k < (int)(3.0f / ts); k++) {
        y = ctrl_pr_step(&pr, 1.0f);
    }
    CHECK(fabsf(y) < 1e-3f, "zero DC gain (%.2e)", y);
}

static void test_ramp_phase_lpf(void)
{
    printf("Ramp, phase accumulator, LPF\n");
    ctrl_ramp_t r;
    ctrl_ramp_init(&r, 10.0f, 1e-3f, 0.0f);   /* 10 units/s */
    float y = 0.0f;
    for (int k = 0; k < 500; k++) {
        y = ctrl_ramp_step(&r, 100.0f);
    }
    CHECK(fabsf(y - 5.0f) < 1e-3f, "ramp reaches 5.0 after 0.5 s (%.4f)", y);

    ctrl_phase_t p;
    ctrl_phase_init(&p, 50.0f, 1.0f / 20000.0f);
    float th = 0.0f, thmax = 0.0f;
    for (int k = 0; k < 400 * 50; k++) {       /* 50 cycles */
        th = ctrl_phase_step(&p);
        if (th > thmax) { thmax = th; }
    }
    CHECK(thmax < CTRL_2PI_F && th >= 0.0f, "phase stays in [0, 2pi)");
    CHECK(fabsf(sinf(th)) < 1e-3f, "phase after 50 whole cycles ~ 0 (sin = %.2e)", sinf(th));

    ctrl_lpf_t f;
    ctrl_lpf_init(&f, 10.0f, 1e-4f, 0.0f);
    for (int k = 0; k < 10000; k++) {
        y = ctrl_lpf_step(&f, 3.0f);
    }
    CHECK(fabsf(y - 3.0f) < 1e-3f, "LPF converges to input (%.4f)", y);
}

int main(void)
{
    test_pi();
    test_pr();
    test_ramp_phase_lpf();
    return TEST_SUMMARY();
}
