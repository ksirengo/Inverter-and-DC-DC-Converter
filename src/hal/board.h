/*
 * board.h - Hardware layer interface. One implementation per board:
 *
 *   board_f28379d.c              LAUNCHXL-F28379D, your own power stage
 *   board_f280049c_drv8323rs.c   LAUNCHXL-F280049C + BOOSTXL-DRV8323RS
 *
 * Every board runs the same scheme: one ePWM time base in up-down count
 * mode at PWM_FREQ_HZ triggers the ADC at the counter valley; the end of
 * the last conversion runs the control ISR; compare values are
 * shadow-loaded at the next valley (one period of delay). Gate outputs are
 * forced off through the ePWM trip zone whenever the application is not
 * running.
 */
#ifndef BOARD_H
#define BOARD_H

#include <stdbool.h>
#include <stdint.h>
#include "../app/app.h"

void board_init(void);                     /* clocks, GPIO, ePWM, ADC, PIE,
                                              external drivers                */
void board_start(void (*isr)(void));       /* register ISR, start time base  */

/* Converts the latest ADC results to physical units. Returns false while
 * the board is not ready to run (e.g. sensor offset calibration at boot);
 * the ISR then keeps the gates off and does not run the application. */
bool board_read(app_meas_t *m);

void board_apply(const app_out_t *out);    /* duties + trip-zone gate enable */
void board_isr_ack(void);                  /* clear ADC flag, ack PIE group  */
bool board_adc_overflow(void);             /* ISR did not finish in time     */
void board_poll(void);                     /* background housekeeping, e.g.
                                              gate-driver status over SPI    */
void board_led_toggle(void);

#endif /* BOARD_H */
