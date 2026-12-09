/*
 * drv8323.c - DRV8323RS gate driver over SPI-A on the LAUNCHXL-F280049C.
 *
 * Pins (BOOSTXL-DRV8323RS on BoosterPack site 1, see
 * docs/pinmap_f280049c_drv8323rs.md):
 *   SPI-A CLK  GPIO56 (J1.7)    SIMO GPIO16 (J2.15)    SOMI GPIO17 (J2.14)
 *   nSCS       GPIO23 (J2.12)   chip select driven by firmware (also LED4)
 *   ENABLE     GPIO37 (J1.9)    after the ENABLE rework (EVM J3.9 -> J1.9)
 *   CAL        GPIO59 (J2.11)
 *
 * SPI frame (16 bit, MSB first): bit 15 = 1 read / 0 write, bits 14:11 =
 * address, bits 10:0 = data. The device returns the addressed register's
 * contents in bits 10:0 of the same frame. nSCS must go high between
 * frames.
 */
#include "drv8323.h"
#include "driverlib.h"
#include "device.h"

#define DRV_SPI_BASE     SPIA_BASE
#define DRV_SPI_BITRATE  1000000U    /* 1 MHz, well below the device limit */

#define PIN_NSCS         23U
#define PIN_ENABLE       37U
#define PIN_CAL          59U

static void out_pin(uint32_t pin, uint32_t pin_cfg, uint32_t level)
{
    GPIO_writePin(pin, level);
    GPIO_setPinConfig(pin_cfg);
    GPIO_setPadConfig(pin, GPIO_PIN_TYPE_STD);
    GPIO_setDirectionMode(pin, GPIO_DIR_MODE_OUT);
}

void drv8323_init(void)
{
    /* ENABLE low (sleep) and CAL low until we are ready; nSCS idle high. */
    out_pin(PIN_ENABLE, GPIO_37_GPIO37, 0U);
    out_pin(PIN_CAL,    GPIO_59_GPIO59, 0U);
    out_pin(PIN_NSCS,   GPIO_23_GPIO23, 1U);

    GPIO_setPinConfig(GPIO_56_SPIA_CLK);
    GPIO_setPinConfig(GPIO_16_SPIA_SIMO);
    GPIO_setPinConfig(GPIO_17_SPIA_SOMI);
    GPIO_setPadConfig(17U, GPIO_PIN_TYPE_PULLUP);
    GPIO_setQualificationMode(56U, GPIO_QUAL_ASYNC);
    GPIO_setQualificationMode(16U, GPIO_QUAL_ASYNC);
    GPIO_setQualificationMode(17U, GPIO_QUAL_ASYNC);

    /* Mode: clock idles low, the device samples SDI on the falling edge.
     * If the configuration read-back fails on your hardware, check SCLK and
     * SDI with a scope; SPI_PROT_POL0PHA1 is the other candidate. */
    SPI_disableModule(DRV_SPI_BASE);
    SPI_setConfig(DRV_SPI_BASE, DEVICE_LSPCLK_FREQ, SPI_PROT_POL0PHA0,
                  SPI_MODE_MASTER, DRV_SPI_BITRATE, 16U);
    SPI_disableFIFO(DRV_SPI_BASE);
    SPI_disableLoopback(DRV_SPI_BASE);
    SPI_setEmulationMode(DRV_SPI_BASE, SPI_EMULATION_FREE_RUN);
    SPI_enableModule(DRV_SPI_BASE);

    /* Wake the gate driver; it needs about 1 ms before SPI access. */
    GPIO_writePin(PIN_ENABLE, 1U);
    DEVICE_DELAY_US(2000U);
}

static uint16_t drv8323_xfer(uint16_t word)
{
    uint16_t rx;

    GPIO_writePin(PIN_NSCS, 0U);
    DEVICE_DELAY_US(1U);
    SPI_writeDataBlockingNonFIFO(DRV_SPI_BASE, word);
    rx = SPI_readDataBlockingNonFIFO(DRV_SPI_BASE);
    DEVICE_DELAY_US(1U);
    GPIO_writePin(PIN_NSCS, 1U);
    DEVICE_DELAY_US(1U);   /* nSCS high time between frames */
    return rx;
}

uint16_t drv8323_read(uint16_t addr)
{
    uint16_t word = (uint16_t)(0x8000U | ((addr & 0xFU) << 11));
    return (uint16_t)(drv8323_xfer(word) & DRV8323_DATA_MASK);
}

void drv8323_write(uint16_t addr, uint16_t data)
{
    uint16_t word = (uint16_t)(((addr & 0xFU) << 11) | (data & DRV8323_DATA_MASK));
    (void)drv8323_xfer(word);
}

void drv8323_clear_faults(void)
{
    uint16_t ctrl = drv8323_read(DRV8323_REG_DRIVER_CTRL);
    drv8323_write(DRV8323_REG_DRIVER_CTRL, (uint16_t)(ctrl | DRV8323_CLR_FLT));
}

static uint16_t gain_code(float gain)
{
    if (gain < 7.5f)  { return 0U; }   /* 5 V/V  */
    if (gain < 15.0f) { return 1U; }   /* 10 V/V */
    if (gain < 30.0f) { return 2U; }   /* 20 V/V */
    return 3U;                         /* 40 V/V */
}

bool drv8323_configure(float csa_gain)
{
    const uint16_t ctrl = DRV8323_PWM_MODE_6X;
    const uint16_t csa  = (uint16_t)(DRV8323_VREF_DIV |
                                     DRV8323_CSA_GAIN(gain_code(csa_gain)) |
                                     DRV8323_SEN_LVL_1V);

    drv8323_write(DRV8323_REG_DRIVER_CTRL, ctrl);
    drv8323_write(DRV8323_REG_CSA_CTRL, csa);
    drv8323_clear_faults();          /* CLR_FLT bit clears itself */

    return (drv8323_read(DRV8323_REG_DRIVER_CTRL) == ctrl) &&
           (drv8323_read(DRV8323_REG_CSA_CTRL) == csa);
}

void drv8323_set_cal(bool on)
{
    GPIO_writePin(PIN_CAL, on ? 1U : 0U);
}
