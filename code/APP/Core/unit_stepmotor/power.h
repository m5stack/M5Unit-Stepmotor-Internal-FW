#ifndef __POWER_H__
#define __POWER_H__

#include "main.h"

uint8_t iwdg_is_enabled(void);
void encoder_led_power_set(uint8_t enable);
uint8_t encoder_led_power_get(void);
void encoder_led_power_suspend(void);
void encoder_led_power_restore(void);
void i2c_idle_sleep_enter(void);
void Jump_Bootloader(void);

#endif
