/*
 * board_f28379d.c - LAUNCHXL-F28379D hardware layer (C2000Ware DriverLib),
 * for your own power stage and sensing circuit.
 *
 *   EPWM1A/B  GPIO0 / GPIO1   leg A high / low side (complementary + dead band)
 *   EPWM2A/B  GPIO2 / GPIO3   leg B high / low side (inverter build only)
 *   ADCINA2   CH0             buck Vout     | inverter vC
 *   ADCINA3   CH1             inductor current
 *   ADCINB2   CH2             buck Vin      | inverter Vdc
 *   GPIO31    LED (LD10)      heartbeat / fault blink
 */
#include "board.h"
#include "../config.h"
#include "../control/ctrl.h"
#include "driverlib.h"
#include "device.h"

/* EPWMCLK = SYSCLK / 2 = 100 MHz, TBCLK = EPWMCLK (no prescaling). */
#define TBCLK_HZ        (DEVICE_SYSCLK_FREQ / 2U)
/* Up-down count: f_pwm = TBCLK / (2 * TBPRD). */
#define PWM_TBPRD       ((uint16_t)((float)TBCLK_HZ / (2.0f * PWM_FREQ_HZ) + 0.5f))
#define DEADBAND_COUNTS ((uint16_t)((DEADBAND_NS * (TBCLK_HZ / 1000000U)) / 1000U))

/* ADC: 12-bit, SYSCLK/4 = 50 MHz ADCCLK, 150 ns acquisition window. */
#define ADC_ACQPS_SYSCLK  30U
#define ADC_V_PER_COUNT   (ADC_VREF_V / ADC_FULL_SCALE)

static bool s_pwm_on = false;

/* ------------------------------------------------------------------------ */
static void pwm_init_leg(uint32_t base, bool master)
{
    EPWM_setEmulationMode(base, EPWM_EMULATION_FREE_RUN);

    /* Time base */
    EPWM_setClockPrescaler(base, EPWM_CLOCK_DIVIDER_1, EPWM_HSCLOCK_DIVIDER_1);
    EPWM_setTimeBasePeriod(base, PWM_TBPRD);
    EPWM_setTimeBaseCounter(base, 0U);
    EPWM_setTimeBaseCounterMode(base, EPWM_COUNTER_MODE_UP_DOWN);
    if (master) {
        EPWM_disablePhaseShiftLoad(base);
        EPWM_setSyncOutPulseMode(base, EPWM_SYNC_OUT_PULSE_ON_COUNTER_ZERO);
    } else {
        /* EPWM2 syncs to EPWM1 (default sync chain) with zero phase. */
        EPWM_enablePhaseShiftLoad(base);
        EPWM_setPhaseShift(base, 0U);
        EPWM_setCountModeAfterSync(base, EPWM_COUNT_MODE_UP_AFTER_SYNC);
    }

    /* Compare A, shadowed, loaded at counter zero (valley). Start at the
     * minimum duty: CMPA = TBPRD * (1 - duty). */
    EPWM_setCounterCompareShadowLoadMode(base, EPWM_COUNTER_COMPARE_A,
                                         EPWM_COMP_LOAD_ON_CNTR_ZERO);
    EPWM_setCounterCompareValue(base, EPWM_COUNTER_COMPARE_A,
                                (uint16_t)(PWM_TBPRD * (1.0f - DUTY_MIN)));

    /* Action qualifier: EPWMxA high while TBCTR > CMPA (centred on the
     * period peak), so duty = (TBPRD - CMPA) / TBPRD. */
    EPWM_setActionQualifierAction(base, EPWM_AQ_OUTPUT_A, EPWM_AQ_OUTPUT_HIGH,
                                  EPWM_AQ_OUTPUT_ON_TIMEBASE_UP_CMPA);
    EPWM_setActionQualifierAction(base, EPWM_AQ_OUTPUT_A, EPWM_AQ_OUTPUT_LOW,
                                  EPWM_AQ_OUTPUT_ON_TIMEBASE_DOWN_CMPA);

    /* Dead band: active-high complementary. EPWMxB = inverted EPWMxA with
     * rising-edge delay on A and falling-edge delay on B. */
    EPWM_setRisingEdgeDeadBandDelayInput(base, EPWM_DB_INPUT_EPWMA);
    EPWM_setFallingEdgeDeadBandDelayInput(base, EPWM_DB_INPUT_EPWMA);
    EPWM_setDeadBandDelayPolarity(base, EPWM_DB_RED, EPWM_DB_POLARITY_ACTIVE_HIGH);
    EPWM_setDeadBandDelayPolarity(base, EPWM_DB_FED, EPWM_DB_POLARITY_ACTIVE_LOW);
    EPWM_setDeadBandDelayMode(base, EPWM_DB_RED, true);
    EPWM_setDeadBandDelayMode(base, EPWM_DB_FED, true);
    EPWM_setRisingEdgeDelayCount(base, DEADBAND_COUNTS);
    EPWM_setFallingEdgeDelayCount(base, DEADBAND_COUNTS);

    /* Trip zone: a one-shot trip forces both outputs low (all switches off).
     * Start tripped; board_apply() releases it when the application runs. */
    EPWM_setTripZoneAction(base, EPWM_TZ_ACTION_EVENT_TZA, EPWM_TZ_ACTION_LOW);
    EPWM_setTripZoneAction(base, EPWM_TZ_ACTION_EVENT_TZB, EPWM_TZ_ACTION_LOW);
    EPWM_forceTripZoneEvent(base, EPWM_TZ_FORCE_EVENT_OST);
}

static void pwm_init(void)
{
    SysCtl_setEPWMClockDivider(SYSCTL_EPWMCLK_DIV_2);

    /* Stop all time bases while configuring, then start them together. */
    SysCtl_disablePeripheral(SYSCTL_PERIPH_CLK_TBCLKSYNC);

    pwm_init_leg(EPWM1_BASE, true);
#if (APP_NUM_LEGS == 2U)
    pwm_init_leg(EPWM2_BASE, false);
#endif

    /* EPWM1 starts ADC conversions at every counter zero. */
    EPWM_setADCTriggerSource(EPWM1_BASE, EPWM_SOC_A, EPWM_SOC_TBCTR_ZERO);
    EPWM_setADCTriggerEventPrescale(EPWM1_BASE, EPWM_SOC_A, 1U);
    EPWM_enableADCTrigger(EPWM1_BASE, EPWM_SOC_A);
}

static void pwm_gpio_init(void)
{
    /* Pull-ups disabled; the gate driver must hold its inputs low (gate
     * off) while the MCU is in reset. */
    GPIO_setPadConfig(0U, GPIO_PIN_TYPE_STD);
    GPIO_setPadConfig(1U, GPIO_PIN_TYPE_STD);
    GPIO_setPinConfig(GPIO_0_EPWM1A);
    GPIO_setPinConfig(GPIO_1_EPWM1B);
#if (APP_NUM_LEGS == 2U)
    GPIO_setPadConfig(2U, GPIO_PIN_TYPE_STD);
    GPIO_setPadConfig(3U, GPIO_PIN_TYPE_STD);
    GPIO_setPinConfig(GPIO_2_EPWM2A);
    GPIO_setPinConfig(GPIO_3_EPWM2B);
#endif

    GPIO_setPinConfig(DEVICE_GPIO_CFG_LED1);
    GPIO_setPadConfig(DEVICE_GPIO_PIN_LED1, GPIO_PIN_TYPE_STD);
    GPIO_setDirectionMode(DEVICE_GPIO_PIN_LED1, GPIO_DIR_MODE_OUT);
    GPIO_writePin(DEVICE_GPIO_PIN_LED1, 1U);   /* LED off (active low) */
}

/* ------------------------------------------------------------------------ */
static void adc_power_up(uint32_t base)
{
    ADC_setPrescaler(base, ADC_CLK_DIV_4_0);
    ADC_setMode(base, ADC_RESOLUTION_12BIT, ADC_MODE_SINGLE_ENDED);
    ADC_setInterruptPulseMode(base, ADC_PULSE_END_OF_CONV);
    ADC_enableConverter(base);
}

static void adc_init(void)
{
    adc_power_up(ADCA_BASE);
    adc_power_up(ADCB_BASE);
    DEVICE_DELAY_US(1000U);   /* ADC power-up time */

    /* ADCA: SOC0 = A2 (CH0), SOC1 = A3 (CH1). ADCB: SOC0 = B2 (CH2), which
     * converts in parallel with ADCA SOC0 and is done before ADCA SOC1. */
    ADC_setupSOC(ADCA_BASE, ADC_SOC_NUMBER0, ADC_TRIGGER_EPWM1_SOCA,
                 ADC_CH_ADCIN2, ADC_ACQPS_SYSCLK);
    ADC_setupSOC(ADCA_BASE, ADC_SOC_NUMBER1, ADC_TRIGGER_EPWM1_SOCA,
                 ADC_CH_ADCIN3, ADC_ACQPS_SYSCLK);
    ADC_setupSOC(ADCB_BASE, ADC_SOC_NUMBER0, ADC_TRIGGER_EPWM1_SOCA,
                 ADC_CH_ADCIN2, ADC_ACQPS_SYSCLK);

    /* End of ADCA SOC1 (the last conversion) -> ADCA INT1 -> control ISR. */
    ADC_setInterruptSource(ADCA_BASE, ADC_INT_NUMBER1, ADC_SOC_NUMBER1);
    ADC_enableInterrupt(ADCA_BASE, ADC_INT_NUMBER1);
    ADC_clearInterruptStatus(ADCA_BASE, ADC_INT_NUMBER1);
}

/* ------------------------------------------------------------------------ */
void board_init(void)
{
    Device_init();        /* watchdog off, PLL to 200 MHz, flash, clocks on */
    Device_initGPIO();
    Interrupt_initModule();
    Interrupt_initVectorTable();

    pwm_gpio_init();
    pwm_init();
    adc_init();
}

void board_start(void (*isr)(void))
{
    Interrupt_register(INT_ADCA1, isr);
    Interrupt_enable(INT_ADCA1);

    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_TBCLKSYNC);  /* time bases run */

    EINT;   /* global interrupt enable */
    ERTM;   /* real-time debug: Expressions window updates while running */
}

static inline float adc_to_phys(uint16_t counts, float offset_v, float scale)
{
    return ((float)counts * ADC_V_PER_COUNT - offset_v) * scale;
}

RAMFUNC bool board_read(app_meas_t *m)
{
    m->v_out = adc_to_phys(ADC_readResult(ADCARESULT_BASE, ADC_SOC_NUMBER0),
                           SENSE_CH0_OFFSET_V, SENSE_CH0_SCALE);
    m->i_l   = adc_to_phys(ADC_readResult(ADCARESULT_BASE, ADC_SOC_NUMBER1),
                           SENSE_CH1_OFFSET_V, SENSE_CH1_SCALE);
    m->v_in  = adc_to_phys(ADC_readResult(ADCBRESULT_BASE, ADC_SOC_NUMBER0),
                           SENSE_CH2_OFFSET_V, SENSE_CH2_SCALE);
    m->hw_fault = false;   /* no gate-driver fault input on this board */
    return true;
}

static inline uint16_t duty_to_cmpa(float duty)
{
    duty = ctrl_clamp(duty, DUTY_MIN, DUTY_MAX);
    return (uint16_t)((float)PWM_TBPRD * (1.0f - duty));
}

RAMFUNC void board_apply(const app_out_t *out)
{
    if (!out->pwm_on && s_pwm_on) {
        /* Turn off first: trip takes effect immediately. */
        EPWM_forceTripZoneEvent(EPWM1_BASE, EPWM_TZ_FORCE_EVENT_OST);
#if (APP_NUM_LEGS == 2U)
        EPWM_forceTripZoneEvent(EPWM2_BASE, EPWM_TZ_FORCE_EVENT_OST);
#endif
        s_pwm_on = false;
    }

    /* Shadowed: new compare values act from the next counter zero. */
    EPWM_setCounterCompareValue(EPWM1_BASE, EPWM_COUNTER_COMPARE_A,
                                duty_to_cmpa(out->duty_a));
#if (APP_NUM_LEGS == 2U)
    EPWM_setCounterCompareValue(EPWM2_BASE, EPWM_COUNTER_COMPARE_A,
                                duty_to_cmpa(out->duty_b));
#endif

    if (out->pwm_on && !s_pwm_on) {
        EPWM_clearTripZoneFlag(EPWM1_BASE, EPWM_TZ_INTERRUPT | EPWM_TZ_FLAG_OST);
#if (APP_NUM_LEGS == 2U)
        EPWM_clearTripZoneFlag(EPWM2_BASE, EPWM_TZ_INTERRUPT | EPWM_TZ_FLAG_OST);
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

void board_poll(void)
{
}

void board_led_toggle(void)
{
    GPIO_togglePin(DEVICE_GPIO_PIN_LED1);
}
