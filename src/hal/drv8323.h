/*
 * drv8323.h - DRV8323RS (SPI variant) gate driver on the BOOSTXL-DRV8323RS.
 *
 * Register map and bit fields follow the DRV8323 datasheet (SPI devices).
 * Verify them against the datasheet revision you have: every value written
 * is read back, and the firmware refuses to switch if they do not match.
 */
#ifndef DRV8323_H
#define DRV8323_H

#include <stdbool.h>
#include <stdint.h>

/* Registers (address in bits 14:11 of the 16-bit SPI word) */
#define DRV8323_REG_FAULT1       0x0U  /* fault status 1 (read only)        */
#define DRV8323_REG_FAULT2       0x1U  /* VGS / status 2 (read only)        */
#define DRV8323_REG_DRIVER_CTRL  0x2U
#define DRV8323_REG_GATE_HS      0x3U
#define DRV8323_REG_GATE_LS      0x4U
#define DRV8323_REG_OCP_CTRL     0x5U
#define DRV8323_REG_CSA_CTRL     0x6U

/* Driver control */
#define DRV8323_PWM_MODE_6X      (0x0U << 5)  /* six independent inputs     */
#define DRV8323_CLR_FLT          (0x1U << 0)  /* clears latched faults      */

/* CSA control */
#define DRV8323_VREF_DIV         (0x1U << 9)  /* bidirectional: VREF/2 bias */
#define DRV8323_CSA_GAIN(code)   (((code) & 0x3U) << 6)  /* 0:5 1:10 2:20 3:40 V/V */
#define DRV8323_SEN_LVL_1V       (0x3U << 0)

#define DRV8323_DATA_MASK        0x07FFU

/* Configure pins and SPI, wake the device (ENABLE high). */
void     drv8323_init(void);

/* Write the operating configuration (6x PWM, current-amplifier gain,
 * bidirectional sensing), clear faults and read everything back.
 * Returns true only if every register reads back as written. */
bool     drv8323_configure(float csa_gain);

uint16_t drv8323_read(uint16_t addr);
void     drv8323_write(uint16_t addr, uint16_t data);
void     drv8323_clear_faults(void);

/* CAL pin: high shorts the current-amplifier inputs (offset calibration). */
void     drv8323_set_cal(bool on);

#endif /* DRV8323_H */
