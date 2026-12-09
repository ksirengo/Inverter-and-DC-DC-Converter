/*
 * board_f280049c_drv8323rs.c - LAUNCHXL-F280049C + BOOSTXL-DRV8323RS
 * (BoosterPack site 1). Full pin table and the two required reworks:
 * docs/pinmap_f280049c_drv8323rs.md.
 *
 *   EPWM6A/B  GPIO10 / GPIO11  INHA / INLA  leg A (buck and inverter)
 *   EPWM5A/B  GPIO8  / GPIO9   INHB / INLB  leg B (inverter build only)
 *   GPIO4/5   held low         INHC / INLC  phase C off (Hi-Z in 6x mode)
 *   ADCINA6   CH0  buck Vout | inverter vC  (your sensing, J7.63, site 2)
 *   ADCINC0   CH1  inductor current          (ISENA, DRV8323 amplifier A)
 *   ADCINA9   CH2  Vin / Vdc                 (VSENVM, after rework 1)
 *   ADCINC4        nFAULT, sampled each cycle (low = gate-driver fault)
 *   SPI-A, GPIO23 chip select, GPIO37 ENABLE (rework 2), GPIO59 CAL
 *   GPIO34    LED (LD5)        heartbeat / fault blink
 *                              (LD4 = GPIO23 flickers with SPI traffic)
 *
 * Wire the switch node of leg A (phase A, OUTA) as the buck switch node;
 * for the inverter, the load goes between OUTA and OUTB.
 */
#include "board.h"
#include "drv8323.h"
#include "../config.h"
#include "../control/ctrl.h"
#include "driverlib.h"
#include "device.h"

/* EPWMCLK = SYSCLK = 100 MHz, TBCLK = EPWMCLK (no prescaling). */
#define TBCLK_HZ        DEVICE_SYSCLK_FREQ
#define PWM_TBPRD       ((uint16_t)((float)TBCLK_HZ / (2.0f * PWM_FREQ_HZ) + 0.5f))
#define DEADBAND_COUNTS ((uint16_t)((DEADBAND_NS * (TBCLK_HZ / 1000000U)) / 1000U))

/* ADC: 12-bit, ADCCLK = SYSCLK/2 = 50 MHz, 150 ns acquisition window. */
#define ADC_ACQPS_SYSCLK  15U
#define ADC_V_PER_COUNT   (ADC_VREF_V / ADC_FULL_SCALE)

#define LEG_A_BASE        EPWM6_BASE
#define LEG_B_BASE        EPWM5_BASE

/* nFAULT is open drain with a pull-up to 3.3 V: below 1/3 of full scale
 * counts as asserted. */
#define NFAULT_LOW_COUNTS (ADC_FULL_SCALE / 3U)

/* Current-amplifier offset calibration at start-up: CAL high shorts the
 * amplifier inputs, average this many samples, then let it settle. */
#define CAL_SAMPLES       2048U
#define CAL_SETTLE        200U
#define CAL_OFFSET_TOL_V  0.25f    /* reject an offset this far from VREF/2 */

#define LED_PIN           DEVICE_GPIO_PIN_LED2
#define LED_CFG           DEVICE_GPIO_CFG_LED2

static bool     s_pwm_on = false;
static bool     s_drv_ok = false;
static uint16_t s_cal_n  = 0U;
static uint32_t s_cal_acc = 0U;
static float    s_ch1_offset_v = SENSE_CH1_OFFSET_V;

/* Debugger-visible gate-driver status, refreshed by board_poll(). */
volatile uint16_t g_drv_fault1  = 0U;      /* live FAULT1 register      */
volatile uint16_t g_drv_fault2  = 0U;      /* live FAULT2 register      */
volatile uint16_t g_drv_fault1_last = 0U;  /* last non-zero, kept       */
volatile uint16_t g_drv_fault2_last = 0U;
volatile bool     g_drv_config_ok = false;
volatile float    g_isense_offset_v = SENSE_CH1_OFFSET_V;

/* ------------------------------------------------------------------------ */
static void pwm_init_leg(uint32_t base)
{
    EPWM_setEmulationMode(base, EPWM_EMULATION_FREE_RUN);

    EPWM_setClockPrescaler(base, EPWM_CLOCK_DIVIDER_1, EPWM_HSCLOCK_DIVIDER_1);
    EPWM_setTimeBasePeriod(base, PWM_TBPRD);
    EPWM_setTimeBaseCounter(base, 0U);
    EPWM_setTimeBaseCounterMode(base, EPWM_COUNTER_MODE_UP_DOWN);
    /* Both legs start from zero on the same TBCLKSYNC edge with the same
     * period, so they stay aligned without a sync pulse (EPWM5 and EPWM6
     * both take their sync input from EPWM4 on this device). */
    EPWM_disablePhaseShiftLoad(base);

    EPWM_setCounterCompareShadowLoadMode(base, EPWM_COUNTER_COMPARE_A,
                                         EPWM_COMP_LOAD_ON_CNTR_ZERO);
    EPWM_setCounterCompareValue(base, EPWM_COUNTER_COMPARE_A,
                                (uint16_t)(PWM_TBPRD * (1.0f - DUTY_MIN)));

    /* EPWMxA high while TBCTR > CMPA: duty = (TBPRD - CMPA) / TBPRD. */
    EPWM_setActionQualifierAction(base, EPWM_AQ_OUTPUT_A, EPWM_AQ_OUTPUT_HIGH,
                                  EPWM_AQ_OUTPUT_ON_TIMEBASE_UP_CMPA);
    EPWM_setActionQualifierAction(base, EPWM_AQ_OUTPUT_A, EPWM_AQ_OUTPUT_LOW,
                                  EPWM_AQ_OUTPUT_ON_TIMEBASE_DOWN_CMPA);

    /* Complementary with dead band (the DRV8323 adds its own, too). */
    EPWM_setRisingEdgeDeadBandDelayInput(base, EPWM_DB_INPUT_EPWMA);
    EPWM_setFallingEdgeDeadBandDelayInput(base, EPWM_DB_INPUT_EPWMA);
    EPWM_setDeadBandDelayPolarity(base, EPWM_DB_RED, EPWM_DB_POLARITY_ACTIVE_HIGH);
    EPWM_setDeadBandDelayPolarity(base, EPWM_DB_FED, EPWM_DB_POLARITY_ACTIVE_LOW);
    EPWM_setDeadBandDelayMode(base, EPWM_DB_RED, true);
    EPWM_setDeadBandDelayMode(base, EPWM_DB_FED, true);
    EPWM_setRisingEdgeDelayCount(base, DEADBAND_COUNTS);
    EPWM_setFallingEdgeDelayCount(base, DEADBAND_COUNTS);

    /* One-shot trip forces INHx = INLx = 0: both FETs off. Start tripped. */
    EPWM_setTripZoneAction(base, EPWM_TZ_ACTION_EVENT_TZA, EPWM_TZ_ACTION_LOW);
    EPWM_setTripZoneAction(base, EPWM_TZ_ACTION_EVENT_TZB, EPWM_TZ_ACTION_LOW);
    EPWM_forceTripZoneEvent(base, EPWM_TZ_FORCE_EVENT_OST);
}

static void pwm_init(void)
{
    SysCtl_disablePeripheral(SYSCTL_PERIPH_CLK_TBCLKSYNC);

    pwm_init_leg(LEG_A_BASE);
#if (APP_NUM_LEGS == 2U)
    pwm_init_leg(LEG_B_BASE);
#endif

    EPWM_setADCTriggerSource(LEG_A_BASE, EPWM_SOC_A, EPWM_SOC_TBCTR_ZERO);
    EPWM_setADCTriggerEventPrescale(LEG_A_BASE, EPWM_SOC_A, 1U);
    EPWM_enableADCTrigger(LEG_A_BASE, EPWM_SOC_A);
}

static void gpio_out_low(uint32_t pin, uint32_t cfg)
{
    GPIO_writePin(pin, 0U);
    GPIO_setPinConfig(cfg);
    GPIO_setPadConfig(pin, GPIO_PIN_TYPE_STD);
    GPIO_setDirectionMode(pin, GPIO_DIR_MODE_OUT);
}

static void pwm_gpio_init(void)
{
    /* Phase C inputs low: with INHC = INLC = 0 phase C is high impedance. */
    gpio_out_low(4U, GPIO_4_GPIO4);
    gpio_out_low(5U, GPIO_5_GPIO5);

    GPIO_setPadConfig(10U, GPIO_PIN_TYPE_STD);
    GPIO_setPadConfig(11U, GPIO_PIN_TYPE_STD);
    GPIO_setPinConfig(GPIO_10_EPWM6_A);
    GPIO_setPinConfig(GPIO_11_EPWM6_B);
#if (APP_NUM_LEGS == 2U)
    GPIO_setPadConfig(8U, GPIO_PIN_TYPE_STD);
    GPIO_setPadConfig(9U, GPIO_PIN_TYPE_STD);
    GPIO_setPinConfig(GPIO_8_EPWM5_A);
    GPIO_setPinConfig(GPIO_9_EPWM5_B);
#else
    gpio_out_low(8U, GPIO_8_GPIO8);
    gpio_out_low(9U, GPIO_9_GPIO9);
#endif

    GPIO_setPinConfig(LED_CFG);
    GPIO_setPadConfig(LED_PIN, GPIO_PIN_TYPE_STD);
    GPIO_setDirectionMode(LED_PIN, GPIO_DIR_MODE_OUT);
    GPIO_writePin(LED_PIN, 1U);   /* LED off (active low) */
}

/* ------------------------------------------------------------------------ */
static void adc_power_up(uint32_t base)
{
    ADC_setVREF(base, ADC_REFERENCE_INTERNAL, ADC_REFERENCE_3_3V);
    ADC_setPrescaler(base, ADC_CLK_DIV_2_0);
    ADC_setInterruptPulseMode(base, ADC_PULSE_END_OF_CONV);
    ADC_enableConverter(base);
}

static void adc_init(void)
{
    adc_power_up(ADCA_BASE);
    adc_power_up(ADCC_BASE);
    DEVICE_DELAY_US(1000U);

    /* ADCA: SOC0 = A6 (CH0), SOC1 = A9 (CH2).
     * ADCC: SOC0 = C0 (CH1, current), SOC1 = C4 (nFAULT).
     * Both converters start on the same trigger and run in parallel. */
    ADC_setupSOC(ADCA_BASE, ADC_SOC_NUMBER0, ADC_TRIGGER_EPWM6_SOCA,
                 ADC_CH_ADCIN6, ADC_ACQPS_SYSCLK);
    ADC_setupSOC(ADCA_BASE, ADC_SOC_NUMBER1, ADC_TRIGGER_EPWM6_SOCA,
                 ADC_CH_ADCIN9, ADC_ACQPS_SYSCLK);
    ADC_setupSOC(ADCC_BASE, ADC_SOC_NUMBER0, ADC_TRIGGER_EPWM6_SOCA,
                 ADC_CH_ADCIN0, ADC_ACQPS_SYSCLK);
    ADC_setupSOC(ADCC_BASE, ADC_SOC_NUMBER1, ADC_TRIGGER_EPWM6_SOCA,
                 ADC_CH_ADCIN4, ADC_ACQPS_SYSCLK);

    ADC_setInterruptSource(ADCA_BASE, ADC_INT_NUMBER1, ADC_SOC_NUMBER1);
    ADC_enableInterrupt(ADCA_BASE, ADC_INT_NUMBER1);
    ADC_clearInterruptStatus(ADCA_BASE, ADC_INT_NUMBER1);
}

/* ------------------------------------------------------------------------ */
void board_init(void)
{
    Device_init();        /* watchdog off, PLL to 100 MHz, flash, clocks on */
    Device_initGPIO();
    Interrupt_initModule();
    Interrupt_initVectorTable();

    pwm_gpio_init();
    pwm_init();
    adc_init();

    drv8323_init();
    s_drv_ok = drv8323_configure(DRV_CSA_GAIN);
    g_drv_config_ok = s_drv_ok;

    drv8323_set_cal(true);   /* offset calibration runs in board_read() */
}

void board_start(void (*isr)(void))
{
    Interrupt_register(INT_ADCA1, isr);
    Interrupt_enable(INT_ADCA1);

    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_TBCLKSYNC);

    EINT;
    ERTM;
}

static inline float adc_to_phys(uint16_t counts, float offset_v, float scale)
{
    return ((float)counts * ADC_V_PER_COUNT - offset_v) * scale;
}

/* Returns false until the current-sense offset calibration is finished. */
static bool calibrate(uint16_t isense_counts)
{
    if (s_cal_n < CAL_SAMPLES) {
        s_cal_acc += isense_counts;
        s_cal_n++;
        if (s_cal_n == CAL_SAMPLES) {
            float off = ((float)s_cal_acc / (float)CAL_SAMPLES) * ADC_V_PER_COUNT;
            if ((off > SENSE_CH1_OFFSET_V - CAL_OFFSET_TOL_V) &&
                (off < SENSE_CH1_OFFSET_V + CAL_OFFSET_TOL_V)) {
                s_ch1_offset_v = off;
            } else {
                s_drv_ok = false;   /* amplifier not biased: refuse to run */
            }
            g_isense_offset_v = s_ch1_offset_v;
            drv8323_set_cal(false);
        }
        return false;
    }
    if (s_cal_n < CAL_SAMPLES + CAL_SETTLE) {
        s_cal_n++;
        return false;
    }
    return true;
}

RAMFUNC bool board_read(app_meas_t *m)
{
    uint16_t i_counts = ADC_readResult(ADCCRESULT_BASE, ADC_SOC_NUMBER0);
    uint16_t nfault;

    /* ADCC runs in parallel with ADCA; make sure its last result is in. */
    while (ADC_isBusy(ADCC_BASE)) {
    }
    nfault = ADC_readResult(ADCCRESULT_BASE, ADC_SOC_NUMBER1);

    m->v_out = adc_to_phys(ADC_readResult(ADCARESULT_BASE, ADC_SOC_NUMBER0),
                           SENSE_CH0_OFFSET_V, SENSE_CH0_SCALE);
    m->i_l   = adc_to_phys(i_counts, s_ch1_offset_v, SENSE_CH1_SCALE);
    m->v_in  = adc_to_phys(ADC_readResult(ADCARESULT_BASE, ADC_SOC_NUMBER1),
                           SENSE_CH2_OFFSET_V, SENSE_CH2_SCALE);
    m->hw_fault = (!s_drv_ok) || (nfault < NFAULT_LOW_COUNTS);

    return calibrate(i_counts);
}

static inline uint16_t duty_to_cmpa(float duty)
{
    duty = ctrl_clamp(duty, DUTY_MIN, DUTY_MAX);
    return (uint16_t)((float)PWM_TBPRD * (1.0f - duty));
}

RAMFUNC void board_apply(const app_out_t *out)
{
    if (!out->pwm_on && s_pwm_on) {
        EPWM_forceTripZoneEvent(LEG_A_BASE, EPWM_TZ_FORCE_EVENT_OST);
#if (APP_NUM_LEGS == 2U)
        EPWM_forceTripZoneEvent(LEG_B_BASE, EPWM_TZ_FORCE_EVENT_OST);
#endif
        s_pwm_on = false;
    }

    EPWM_setCounterCompareValue(LEG_A_BASE, EPWM_COUNTER_COMPARE_A,
                                duty_to_cmpa(out->duty_a));
#if (APP_NUM_LEGS == 2U)
    EPWM_setCounterCompareValue(LEG_B_BASE, EPWM_COUNTER_COMPARE_A,
                                duty_to_cmpa(out->duty_b));
#endif

    if (out->pwm_on && !s_pwm_on) {
        EPWM_clearTripZoneFlag(LEG_A_BASE, EPWM_TZ_INTERRUPT | EPWM_TZ_FLAG_OST);
#if (APP_NUM_LEGS == 2U)
        EPWM_clearTripZoneFlag(LEG_B_BASE, EPWM_TZ_INTERRUPT | EPWM_TZ_FLAG_OST);
#endif
        s_pwm_on = true;
    }
}

RAMFUNC void board_isr_ack(void)
{
    ADC_clearInterruptStatus(ADCA_BASE, ADC_INT_NUMBER1);
    Interrupt_clearACKGroup(INTERRUPT_ACK_GROUP1);
}

bool board_adc_overflow(void)
{
    if (ADC_getInterruptOverflowStatus(ADCA_BASE, ADC_INT_NUMBER1)) {
        ADC_clearInterruptOverflowStatus(ADCA_BASE, ADC_INT_NUMBER1);
        ADC_clearInterruptStatus(ADCA_BASE, ADC_INT_NUMBER1);
        return true;
    }
    return false;
}

/* Background: refresh the gate-driver fault registers for the debugger and,
 * while the switches are off, clear latched driver faults so the next start
 * can succeed (the application keeps its own fault latched until
 * g_cmd.enable is set to 0). The control ISR never uses SPI. */
void board_poll(void)
{
    uint16_t f1 = drv8323_read(DRV8323_REG_FAULT1);
    uint16_t f2 = drv8323_read(DRV8323_REG_FAULT2);

    g_drv_fault1 = f1;
    g_drv_fault2 = f2;
    if ((f1 | f2) != 0U) {
        g_drv_fault1_last = f1;
        g_drv_fault2_last = f2;
        if (!s_pwm_on) {
            drv8323_clear_faults();
        }
    }
}

void board_led_toggle(void)
{
    GPIO_togglePin(LED_PIN);
}
