/*
 * SPDX-FileCopyrightText: 2024 M5Stack Technology CO LTD
 *
 * SPDX-License-Identifier: MIT
 */

#ifndef __i2c_ex_H
#define __i2c_ex_H

#ifdef __cplusplus

extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "main.h"

#define I2C_TIMEOUT_MS         2000
#define I2C_RECEIVE_BUFFER_LEN 128

typedef enum {
    I2C_SLAVE_STATE_IDLE  = 0,
    I2C_SLAVE_STATE_READ  = 1,
    I2C_SLAVE_STATE_WRITE = 2,
    I2C_SLAVE_STATE_ERROR = 3
} i2c_slave_state_enum_t;

extern volatile uint8_t i2c_slave_state;
extern volatile uint32_t i2c_ex_timeout_start;  // Current transaction only, set on address match.
extern volatile uint32_t i2c_idle_since_ms;     // Sleep eligibility / bus activity.
extern volatile uint8_t i2c_idle_sleep_timeout_s;
extern __IO uint8_t tx_buffer[I2C_RECEIVE_BUFFER_LEN];
extern __IO uint16_t ubReceiveIndex;

// extern volatile uint32_t i2c_timeout_counter;
// extern volatile uint32_t i2c_stop_timeout_flag;
// extern volatile uint32_t i2c_stop_timeout_counter;

extern void i2c1_it_enable(void);
extern void i2c1_it_disable(void);
extern void i2c1_reset(void);
extern void i2c1_set_send_data(uint8_t *tx_ptr, uint16_t len);
extern void set_i2c_slave_address(uint8_t addr);

#ifdef __cplusplus
}
#endif

#endif /*__ i2c_H */
