/* Board support for the STM32G071C8T6 (bare metal, 16 MHz HSI). */
#ifndef HAL_H
#define HAL_H
#include "stm32g0xx.h"
#include <stdint.h>
#include <stdbool.h>

enum { AD_NTC1, AD_NTC2, AD_NTC3, AD_IOUT, AD_VBUS, AD_VREF, AD_N };

void     hal_init(void);
uint32_t millis(void);
uint32_t micros(void);
void     delay_us(uint32_t us);
void     wdt_kick(void);

void     adc_scan(uint16_t v[AD_N]);
uint32_t adc_mv(uint16_t code, uint16_t vref_code);     /* corrected with the factory VREFINT value */

bool i2c_write(uint8_t addr7, uint8_t reg, const uint8_t *d, int n);
bool i2c_read(uint8_t addr7, uint8_t reg, uint8_t *d, int n);

void uart_puts(const char *s);

/* outputs, all inactive at reset */
void io_out(bool on);           /* load switch */
void io_precharge(bool on);
void io_charge_enable(bool on); /* open drain, active low */
void io_sense_power(bool on);
void io_led_fault(bool on);
void io_led_charge(bool on);
void io_tcpp_vcc(bool on);
void io_tcpp_db(bool on);
bool io_tcpp_fault(void);
bool io_afe_alert(void);
#endif
