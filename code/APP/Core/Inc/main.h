/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file           : main.h
 * @brief          : Header for main.c file.
 *                   This file contains the common defines of the application.
 ******************************************************************************
 * @attention
 *
 * Copyright (c) 2024 STMicroelectronics.
 * All rights reserved.
 *
 * This software is licensed under terms that can be found in the LICENSE file
 * in the root directory of this software component.
 * If no LICENSE file comes with this software, it is provided AS-IS.
 *
 ******************************************************************************
 */
/* USER CODE END Header */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stm32g0xx_hal.h"

#include "stm32g0xx_ll_i2c.h"
#include "stm32g0xx_ll_iwdg.h"
#include "stm32g0xx_ll_system.h"
#include "stm32g0xx_ll_gpio.h"
#include "stm32g0xx_ll_exti.h"
#include "stm32g0xx_ll_bus.h"
#include "stm32g0xx_ll_cortex.h"
#include "stm32g0xx_ll_rcc.h"
#include "stm32g0xx_ll_utils.h"
#include "stm32g0xx_ll_pwr.h"
#include "stm32g0xx_ll_dma.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */
typedef union {
    struct {
        uint8_t flash_err : 1;  // flash设置错误
        // uint8_t adc_setup       : 1;  // flash设置错误
        uint8_t rsvd : 7;  // 保留位
    } flags;
    uint8_t value;  // 整体访问接口
} __attribute__((packed)) PeriError_TypeDef;

typedef struct {
    volatile uint16_t led_update : 1;
    volatile uint16_t flash_config_update : 1;     // flash配置更新
    volatile uint16_t i2c_addr_config_update : 1;  // i2c地址配置更新
    volatile uint16_t jump_to_bootloader : 1;      // 跳转到bootloader
    volatile uint16_t stall_release : 1;           // 堵转解除请求
    volatile uint16_t motor_mode_update : 1;
    volatile uint16_t calibration_mode_update : 1;
    volatile uint16_t save_current_angle : 1;
    volatile uint16_t position_pid_update : 1;
    volatile uint16_t encoder_value_update : 1;
    volatile uint16_t reserved : 6;  // reserved
} EventFlags_t;

extern volatile EventFlags_t g_events;
extern volatile PeriError_TypeDef peri_error;

/* USER CODE END ET */

/* Exported constants --------------------------------------------------------*/
/* USER CODE BEGIN EC */

/* USER CODE END EC */

/* Exported macro ------------------------------------------------------------*/
/* USER CODE BEGIN EM */

/* USER CODE END EM */

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */
uint32_t millis(void);
uint32_t micros(void);
extern __IO uint32_t i2c_stop_timeout_delay;
/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define LED_Green_Pin        LL_GPIO_PIN_0
#define LED_Green_GPIO_Port  GPIOB
#define LED_Blue_Pin         LL_GPIO_PIN_1
#define LED_Blue_GPIO_Port   GPIOB
#define ED_A_Pin             LL_GPIO_PIN_8
#define ED_A_GPIO_Port       GPIOA
#define Encoder_EN_Pin       LL_GPIO_PIN_6
#define Encoder_EN_GPIO_Port GPIOC
#define ED_B_Pin             LL_GPIO_PIN_3
#define ED_B_GPIO_Port       GPIOB
#define ED_Z_Pin             LL_GPIO_PIN_4
#define ED_Z_GPIO_Port       GPIOB
#define ED_Z_EXTI_IRQn       EXTI4_15_IRQn

/* USER CODE BEGIN Private defines */
#define FIRMWARE_VERSION 0x01
#define I2C_ADDRESS      0x60
#define FLASH_DATA_SIZE  24

#define APPLICATION_ADDRESS ((uint32_t)0x08002800)
#define BOOTLOADER_ADDRESS  ((uint32_t)0x08000000)
#define BOOTLOADER_VER_ADDR ((uint32_t)0x08002800 - 1)

#define I2C_MAX_ADDR_VALUE 0x77

// #define APPLICATION_ADDRESS (0x08001800)  // APP的起始地址

// #define FLASH_WRITE_BACK          (0xF0)
// #define IAP_UPDATE_REG_ADDR       (0xFD)
// #define FIRMWARE_VERSION_REG_ADDR (0xFE)
// #define I2C_ADDRESS_REG_ADDR      (0xFF)

// Protocol V0.2 register map.
#define I2C_RX_MOTOR_SETTINGS_BASE                 0x00
#define I2C_RX_MOTOR_MODE_ADDR                     0x00
#define I2C_RX_MOTOR_DRIVER_MODE_ADDR              0x01
#define I2C_RX_MOTOR_CALIBRATION_MODE_ADDR         0x02
#define I2C_RX_I2C_IDLE_SLEEP_TIMEOUT_ADDR         0x03
#define I2C_RX_ENCODER_LED_POWER_ADDR              0x04
#define I2C_RX_MOTOR_SAVE_CURRENT_ANGLE_ADDR       0x0A
#define I2C_RX_MOTOR_RELEASE_STALL_PROTECTION_ADDR 0x0B
#define I2C_RX_MOTOR_STATUS_ADDR                   0x0C
#define I2C_RX_MOTOR_ERROR_CODE_ADDR               0x0D
#define I2C_RX_MOTOR_STALL_PROTECTION_ADDR         0x0F
#define I2C_RX_MOTOR_SETTINGS_LIMIT                0x0F

#define I2C_RX_MOTOR_ID_ADDR            0x10
#define I2C_RX_MOTOR_HOMING_ADDR        0x11
#define I2C_RX_MOTOR_HOMING_CANCEL_ADDR 0x12  // W: write 1 to cancel the active homing sequence

#define I2C_RX_MOTOR_SPEED_SET_BASE       0x20
#define I2C_RX_MOTOR_SPEED_SET_RPM_0_ADDR 0x20
#define I2C_RX_MOTOR_SPEED_SET_RPM_1_ADDR 0x21
#define I2C_RX_MOTOR_SPEED_SET_LIMIT      0x21
#define I2C_RX_MOTOR_SPEED_GET_BASE       0x30
#define I2C_RX_MOTOR_SPEED_GET_RPM_0_ADDR 0x30
#define I2C_RX_MOTOR_SPEED_GET_RPM_1_ADDR 0x31
#define I2C_RX_MOTOR_SPEED_GET_LIMIT      0x31
#define I2C_RX_MOTOR_SPEED_LIMIT          0x31

#define I2C_RX_MOTOR_POSITION_SET_BASE         0x40
#define I2C_RX_MOTOR_POSITION_SET_X100_0_ADDR  0x40
#define I2C_RX_MOTOR_POSITION_SET_X100_1_ADDR  0x41
#define I2C_RX_MOTOR_POSITION_SET_X100_2_ADDR  0x42
#define I2C_RX_MOTOR_POSITION_SET_X100_3_ADDR  0x43
#define I2C_RX_MOTOR_POSITION_SET_TURN_0_ADDR  0x44
#define I2C_RX_MOTOR_POSITION_SET_TURN_1_ADDR  0x45
#define I2C_RX_MOTOR_POSITION_SET_TURN_2_ADDR  0x46
#define I2C_RX_MOTOR_POSITION_SET_TURN_3_ADDR  0x47
#define I2C_RX_MOTOR_POSITION_SET_ANGLE_0_ADDR 0x48
#define I2C_RX_MOTOR_POSITION_SET_ANGLE_1_ADDR 0x49
#define I2C_RX_MOTOR_POSITION_SET_RPM_0_ADDR   0x4A
#define I2C_RX_MOTOR_POSITION_SET_RPM_1_ADDR   0x4B
#define I2C_RX_MOTOR_POSITION_SET_LIMIT        0x4B

#define I2C_RX_MOTOR_POSITION_GET_BASE         0x50
#define I2C_RX_MOTOR_POSITION_GET_X100_0_ADDR  0x50
#define I2C_RX_MOTOR_POSITION_GET_X100_1_ADDR  0x51
#define I2C_RX_MOTOR_POSITION_GET_X100_2_ADDR  0x52
#define I2C_RX_MOTOR_POSITION_GET_X100_3_ADDR  0x53
#define I2C_RX_MOTOR_POSITION_GET_TURN_0_ADDR  0x54
#define I2C_RX_MOTOR_POSITION_GET_TURN_1_ADDR  0x55
#define I2C_RX_MOTOR_POSITION_GET_TURN_2_ADDR  0x56
#define I2C_RX_MOTOR_POSITION_GET_TURN_3_ADDR  0x57
#define I2C_RX_MOTOR_POSITION_GET_ANGLE_0_ADDR 0x58
#define I2C_RX_MOTOR_POSITION_GET_ANGLE_1_ADDR 0x59
#define I2C_RX_MOTOR_POSITION_GET_RPM_0_ADDR   0x5A
#define I2C_RX_MOTOR_POSITION_GET_RPM_1_ADDR   0x5B
#define I2C_RX_MOTOR_POSITION_GET_LIMIT        0x5B

#define I2C_RX_MOTOR_POSITION_PID_BASE     0x60
#define I2C_RX_MOTOR_POSITION_PID_P_0_ADDR 0x60
#define I2C_RX_MOTOR_POSITION_PID_P_1_ADDR 0x61
#define I2C_RX_MOTOR_POSITION_PID_P_2_ADDR 0x62
#define I2C_RX_MOTOR_POSITION_PID_P_3_ADDR 0x63
#define I2C_RX_MOTOR_POSITION_PID_I_0_ADDR 0x64
#define I2C_RX_MOTOR_POSITION_PID_I_1_ADDR 0x65
#define I2C_RX_MOTOR_POSITION_PID_I_2_ADDR 0x66
#define I2C_RX_MOTOR_POSITION_PID_I_3_ADDR 0x67
#define I2C_RX_MOTOR_POSITION_PID_D_0_ADDR 0x68
#define I2C_RX_MOTOR_POSITION_PID_D_1_ADDR 0x69
#define I2C_RX_MOTOR_POSITION_PID_D_2_ADDR 0x6A
#define I2C_RX_MOTOR_POSITION_PID_D_3_ADDR 0x6B
#define I2C_RX_MOTOR_POSITION_PID_LIMIT    0x6B
#define I2C_RX_MOTOR_POSITION_LIMIT        0x6B

#define I2C_RX_ENCODER_COUNT_BASE 0x80
#define I2C_RX_ENCODER_0_ADDR     0x80
#define I2C_RX_ENCODER_1_ADDR     0x81
#define I2C_RX_ENCODER_2_ADDR     0x82
#define I2C_RX_ENCODER_3_ADDR     0x83
#define I2C_RX_ENCODER_LIMIT      0x83

#define I2C_RX_LED_SETTINGS_BASE   0x84
#define I2C_RX_LED_GREEN_ADDR      0x84
#define I2C_RX_LED_BLUE_ADDR       0x85
#define I2C_RX_LED_MODE_ADDR       0x86
#define I2C_RX_LED_STATE_HOLD_ADDR 0x87
#define I2C_RX_LED_SETTINGS_LIMIT  0x87

#define I2C_RX_ANGLE_SAVE_READBACK_BASE   0x88
#define I2C_RX_ANGLE_SAVE_READBACK_0_ADDR 0x88
#define I2C_RX_ANGLE_SAVE_READBACK_1_ADDR 0x89
#define I2C_RX_ANGLE_SAVE_READBACK_LIMIT  0x89

#define I2C_RX_UID_BASE    0xE0  // R: 12-byte MCU UID
#define I2C_RX_UID_0_ADDR  0xE0
#define I2C_RX_UID_1_ADDR  0xE1
#define I2C_RX_UID_2_ADDR  0xE2
#define I2C_RX_UID_3_ADDR  0xE3
#define I2C_RX_UID_4_ADDR  0xE4
#define I2C_RX_UID_5_ADDR  0xE5
#define I2C_RX_UID_6_ADDR  0xE6
#define I2C_RX_UID_7_ADDR  0xE7
#define I2C_RX_UID_8_ADDR  0xE8
#define I2C_RX_UID_9_ADDR  0xE9
#define I2C_RX_UID_10_ADDR 0xEA
#define I2C_RX_UID_11_ADDR 0xEB
#define I2C_RX_UID_LIMIT   0xEB

#define I2C_RX_FLASH_WRITEBACK_ADDR    0xF0
#define I2C_BOOTLOADER_VERSION_ADDR    0xFC
#define I2C_RX_JUMP_TO_BOOTLOADER_ADDR 0xFD
#define I2C_RX_FIRMWARE_VERSION_ADDR   0xFE
#define I2C_RX_I2C_ADDR_CMD_ADDR       0xFF
/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
