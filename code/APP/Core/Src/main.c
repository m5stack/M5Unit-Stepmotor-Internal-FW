/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file           : main.c
 * @brief          : Main program body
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
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "i2c.h"
#include "iwdg.h"
#include "tim.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "string.h"
#include "i2c_ex.h"
#include "flash.h"
#include "../unit_stepmotor/pt_task.h"
#include "../unit_stepmotor/stepper.h"
#include "../unit_stepmotor/sys_utils.h"

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

#define I2C_RESPONSE_BUFFER_LEN 16U

_Static_assert((I2C_RX_MOTOR_SETTINGS_LIMIT - I2C_RX_MOTOR_SETTINGS_BASE + 1U) <= I2C_RESPONSE_BUFFER_LEN,
               "I2C motor settings response exceeds the local buffer");
_Static_assert((I2C_RX_MOTOR_POSITION_SET_LIMIT - I2C_RX_MOTOR_POSITION_SET_BASE + 1U) <= I2C_RESPONSE_BUFFER_LEN,
               "I2C position response exceeds the local buffer");
_Static_assert((I2C_RX_UID_LIMIT - I2C_RX_UID_BASE + 1U) <= I2C_RESPONSE_BUFFER_LEN,
               "I2C UID response exceeds the local buffer");

/* ================================================
 * Atom Driver IO测试项操作地址宏定义
 * ================================================ */
#define TEST_MOTOR_SPEED     (0x10) /* 电机调速      */
#define TEST_MOTOR_DIRECTION (0x20) /* 电机转向控制  */
#define TEST_ENCODER_READ    (0x30) /* 编码器读取    */
#define TEST_LED_CONTROL     (0x40) /* LED控制       */
#define TEST_EXIT_TEST       (0x80) /* 退出测试      */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
volatile PeriError_TypeDef peri_error  = {0};
volatile EventFlags_t g_events         = {0};
__IO uint8_t fm_version                = FIRMWARE_VERSION;
volatile uint8_t *p_bootloader_version = (volatile uint8_t *)BOOTLOADER_VER_ADDR;

uint8_t g_uid[12] = {0};  // Unique identifier

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
#include <stdio.h>
#include "pt_task.h"

uint32_t millis(void)
{
    return HAL_GetTick();
}

__STATIC_INLINE uint32_t GXT_SYSTICK_IsActiveCounterFlag(void)
{
    return ((SysTick->CTRL & SysTick_CTRL_COUNTFLAG_Msk) == (SysTick_CTRL_COUNTFLAG_Msk));
}

static uint32_t getCurrentMicros(void)
{
    /* Ensure COUNTFLAG is reset by reading SysTick control and status register */
    GXT_SYSTICK_IsActiveCounterFlag();
    uint32_t m         = HAL_GetTick();
    const uint32_t tms = SysTick->LOAD + 1;
    __IO uint32_t u    = tms - SysTick->VAL;
    if (GXT_SYSTICK_IsActiveCounterFlag()) {
        m = HAL_GetTick();
        u = tms - SysTick->VAL;
    }
    return (m * 1000 + (u * 1000) / tms);
}

// 获取系统时间，单位us
uint32_t micros(void)
{
    return getCurrentMicros();
}

static void store_u16(uint8_t *buf, uint8_t addr, uint16_t value)
{
    buf[addr]     = (uint8_t)(value & 0xFF);
    buf[addr + 1] = (uint8_t)((value >> 8) & 0xFF);
}

static void store_i16(uint8_t *buf, uint8_t addr, int16_t value)
{
    store_u16(buf, addr, (uint16_t)value);
}

static void store_u32(uint8_t *buf, uint8_t addr, uint32_t value)
{
    buf[addr]     = (uint8_t)(value & 0xFF);
    buf[addr + 1] = (uint8_t)((value >> 8) & 0xFF);
    buf[addr + 2] = (uint8_t)((value >> 16) & 0xFF);
    buf[addr + 3] = (uint8_t)((value >> 24) & 0xFF);
}

static void store_i32(uint8_t *buf, uint8_t addr, int32_t value)
{
    store_u32(buf, addr, (uint32_t)value);
}

void Slave_Complete_Callback(uint8_t *rx_data, uint16_t len)
{
    if (len > 1) {
        (void)protocol_enqueue_i2c_write(rx_data, len);
    } else if (len == 1) {
        uint8_t addr                            = rx_data[0];
        uint8_t tx_buf[I2C_RESPONSE_BUFFER_LEN] = {0};

        if (addr <= I2C_RX_MOTOR_SETTINGS_LIMIT) {
            uint8_t tx_len = I2C_RX_MOTOR_SETTINGS_LIMIT - addr + 1;
            for (uint8_t i = 0; i < tx_len; i++) {
                switch ((uint8_t)(addr + i)) {
                    case I2C_RX_MOTOR_MODE_ADDR:
                        tx_buf[i] = motor_data.config.flags.mode;
                        break;
                    case I2C_RX_MOTOR_DRIVER_MODE_ADDR:
                        tx_buf[i] = motor_data.config.flags.driver_mode;
                        break;
                    case I2C_RX_MOTOR_CALIBRATION_MODE_ADDR:
                        tx_buf[i] = motor_data.config.flags.calibration_mode;
                        break;
                    case I2C_RX_I2C_IDLE_SLEEP_TIMEOUT_ADDR:
                        tx_buf[i] = i2c_idle_sleep_timeout_s;
                        break;
                    case I2C_RX_ENCODER_LED_POWER_ADDR:
                        tx_buf[i] = encoder_led_power_get();
                        break;
                    case I2C_RX_MOTOR_STATUS_ADDR:
                        tx_buf[i] = motor_data.state.flags.status;
                        break;
                    case I2C_RX_MOTOR_ERROR_CODE_ADDR:
                        tx_buf[i] = motor_data.state.flags.error_code;
                        break;
                    case I2C_RX_MOTOR_STALL_PROTECTION_ADDR:
                        tx_buf[i] = motor_data.config.flags.stall_protection;
                        break;
                    default:
                        break;
                }
            }
            i2c1_set_send_data(tx_buf, tx_len);
        } else if (addr >= I2C_RX_MOTOR_ID_ADDR && addr <= I2C_RX_MOTOR_HOMING_CANCEL_ADDR) {
            tx_buf[0] = motor_data.motor_id;
            tx_buf[1] = motor_data.homing_enable;
            tx_buf[2] = 0;
            i2c1_set_send_data(&tx_buf[addr - I2C_RX_MOTOR_ID_ADDR], I2C_RX_MOTOR_HOMING_CANCEL_ADDR - addr + 1);
        } else if (addr >= I2C_RX_MOTOR_SPEED_SET_BASE && addr <= I2C_RX_MOTOR_SPEED_SET_LIMIT) {
            store_i16(tx_buf, 0, motor_data.speed_ctrl.rpm_x100_set);
            i2c1_set_send_data(&tx_buf[addr - I2C_RX_MOTOR_SPEED_SET_BASE], I2C_RX_MOTOR_SPEED_SET_LIMIT - addr + 1);
        } else if (addr >= I2C_RX_MOTOR_SPEED_GET_BASE && addr <= I2C_RX_MOTOR_SPEED_GET_LIMIT) {
            store_i16(tx_buf, 0, motor_data.speed_ctrl.rpm_x100_get);
            i2c1_set_send_data(&tx_buf[addr - I2C_RX_MOTOR_SPEED_GET_BASE], I2C_RX_MOTOR_SPEED_GET_LIMIT - addr + 1);
        } else if (addr >= I2C_RX_MOTOR_POSITION_SET_BASE && addr <= I2C_RX_MOTOR_POSITION_SET_LIMIT) {
            store_i32(tx_buf, I2C_RX_MOTOR_POSITION_SET_X100_0_ADDR - I2C_RX_MOTOR_POSITION_SET_BASE,
                      motor_data.position_ctrl.position_x100_set);
            store_i32(tx_buf, I2C_RX_MOTOR_POSITION_SET_TURN_0_ADDR - I2C_RX_MOTOR_POSITION_SET_BASE,
                      motor_data.position_ctrl.turn_set);
            store_u16(tx_buf, I2C_RX_MOTOR_POSITION_SET_ANGLE_0_ADDR - I2C_RX_MOTOR_POSITION_SET_BASE,
                      motor_data.position_ctrl.angle_x100_set);
            store_u16(tx_buf, I2C_RX_MOTOR_POSITION_SET_RPM_0_ADDR - I2C_RX_MOTOR_POSITION_SET_BASE,
                      motor_data.position_ctrl.rpm_x100_set);
            i2c1_set_send_data(&tx_buf[addr - I2C_RX_MOTOR_POSITION_SET_BASE],
                               I2C_RX_MOTOR_POSITION_SET_LIMIT - addr + 1);
        } else if (addr >= I2C_RX_MOTOR_POSITION_GET_BASE && addr <= I2C_RX_MOTOR_POSITION_GET_LIMIT) {
            store_i32(tx_buf, I2C_RX_MOTOR_POSITION_GET_X100_0_ADDR - I2C_RX_MOTOR_POSITION_GET_BASE,
                      motor_data.position_ctrl.position_x100_get);
            store_i32(tx_buf, I2C_RX_MOTOR_POSITION_GET_TURN_0_ADDR - I2C_RX_MOTOR_POSITION_GET_BASE,
                      motor_data.position_ctrl.turn_get);
            store_u16(tx_buf, I2C_RX_MOTOR_POSITION_GET_ANGLE_0_ADDR - I2C_RX_MOTOR_POSITION_GET_BASE,
                      motor_data.position_ctrl.angle_x100_get);
            store_i16(tx_buf, I2C_RX_MOTOR_POSITION_GET_RPM_0_ADDR - I2C_RX_MOTOR_POSITION_GET_BASE,
                      motor_data.position_ctrl.rpm_x100_get);
            i2c1_set_send_data(&tx_buf[addr - I2C_RX_MOTOR_POSITION_GET_BASE],
                               I2C_RX_MOTOR_POSITION_GET_LIMIT - addr + 1);
        } else if (addr >= I2C_RX_MOTOR_POSITION_PID_BASE && addr <= I2C_RX_MOTOR_POSITION_PID_LIMIT) {
            store_u32(tx_buf, I2C_RX_MOTOR_POSITION_PID_P_0_ADDR - I2C_RX_MOTOR_POSITION_PID_BASE,
                      motor_data.position_pid.p_x100000);
            store_u32(tx_buf, I2C_RX_MOTOR_POSITION_PID_I_0_ADDR - I2C_RX_MOTOR_POSITION_PID_BASE,
                      motor_data.position_pid.i_x10000000);
            store_u32(tx_buf, I2C_RX_MOTOR_POSITION_PID_D_0_ADDR - I2C_RX_MOTOR_POSITION_PID_BASE,
                      motor_data.position_pid.d_x100000);
            i2c1_set_send_data(&tx_buf[addr - I2C_RX_MOTOR_POSITION_PID_BASE],
                               I2C_RX_MOTOR_POSITION_PID_LIMIT - addr + 1);
        } else if (addr >= I2C_RX_ENCODER_COUNT_BASE && addr <= I2C_RX_ENCODER_LIMIT) {
            store_i32(tx_buf, 0, motor_data.encoder_count);
            i2c1_set_send_data(&tx_buf[addr - I2C_RX_ENCODER_COUNT_BASE], I2C_RX_ENCODER_LIMIT - addr + 1);
        } else if (addr >= I2C_RX_LED_SETTINGS_BASE && addr <= I2C_RX_LED_SETTINGS_LIMIT) {
            tx_buf[0] = led_data.led_green_level;
            tx_buf[1] = led_data.led_blue_level;
            tx_buf[2] = led_data.led_mode;
            tx_buf[3] = led_data.led_state_hold;
            i2c1_set_send_data(&tx_buf[addr - I2C_RX_LED_SETTINGS_BASE], I2C_RX_LED_SETTINGS_LIMIT - addr + 1);
        } else if (addr >= I2C_RX_ANGLE_SAVE_READBACK_BASE && addr <= I2C_RX_ANGLE_SAVE_READBACK_LIMIT) {
            store_u16(tx_buf, 0, motor_data.saved_angle_x100);
            i2c1_set_send_data(&tx_buf[addr - I2C_RX_ANGLE_SAVE_READBACK_BASE],
                               I2C_RX_ANGLE_SAVE_READBACK_LIMIT - addr + 1);
        } else if (addr >= I2C_RX_UID_BASE && addr <= I2C_RX_UID_LIMIT) {
            uint8_t uid_offset = addr - I2C_RX_UID_BASE;
            uint8_t tx_len     = I2C_RX_UID_LIMIT - addr + 1;
            for (uint8_t i = 0; i < tx_len; i++) {
                tx_buf[i] = g_uid[uid_offset + i];
            }
            i2c1_set_send_data(tx_buf, tx_len);
        } else if (addr >= I2C_BOOTLOADER_VERSION_ADDR && addr <= I2C_RX_I2C_ADDR_CMD_ADDR) {
            tx_buf[I2C_BOOTLOADER_VERSION_ADDR - I2C_BOOTLOADER_VERSION_ADDR]  = *p_bootloader_version;
            tx_buf[I2C_RX_FIRMWARE_VERSION_ADDR - I2C_BOOTLOADER_VERSION_ADDR] = fm_version;
            tx_buf[I2C_RX_I2C_ADDR_CMD_ADDR - I2C_BOOTLOADER_VERSION_ADDR]     = i2c_address[0];
            i2c1_set_send_data(&tx_buf[addr - I2C_BOOTLOADER_VERSION_ADDR], I2C_RX_I2C_ADDR_CMD_ADDR - addr + 1);
        }
    }
}

void read_uid(void)
{
    uint32_t uid0 = HAL_GetUIDw0();
    uint32_t uid1 = HAL_GetUIDw1();
    uint32_t uid2 = HAL_GetUIDw2();

    memcpy(&g_uid[0], &uid0, 4);
    memcpy(&g_uid[4], &uid1, 4);
    memcpy(&g_uid[8], &uid2, 4);
}

void on_stepper_done(void)
{
}
/* USER CODE END 0 */

/**
 * @brief  The application entry point.
 * @retval int
 */
int main(void)
{
    /* USER CODE BEGIN 1 */
    read_uid();
    /* USER CODE END 1 */

    /* MCU Configuration--------------------------------------------------------*/

    /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
    HAL_Init();

    /* USER CODE BEGIN Init */

    /* USER CODE END Init */

    /* Configure the system clock */
    SystemClock_Config();

    /* USER CODE BEGIN SysInit */
    (void)iwdg_ob_program();
    GPIO_LegacyI2CPins_SetHighZ();
    /* USER CODE END SysInit */

    /* Initialize all configured peripherals */
    MX_GPIO_Init();
    MX_TIM3_Init();
    MX_TIM14_Init();
    MX_IWDG_Init();
    MX_TIM1_Init();
    MX_TIM2_Init();
    MX_I2C1_Init();
    /* USER CODE BEGIN 2 */
    init_motor();
    encoder_led_power_restore();
    init_flash_data();
    user_i2c_init();
    i2c1_it_enable();

    HAL_TIM_Encoder_Start(&htim1, TIM_CHANNEL_ALL);
    Stepper_Init();
    Stepper_RegisterDoneCallback(on_stepper_done);
    motor_startup_calibration_request();
    /* USER CODE END 2 */

    /* Infinite loop */
    /* USER CODE BEGIN WHILE */
    while (1) {
        /* USER CODE END WHILE */

        /* USER CODE BEGIN 3 */
        LL_IWDG_ReloadCounter(IWDG);
        main_scheduler(&main_pt);
    }
    /* USER CODE END 3 */
}

/**
 * @brief System Clock Configuration
 * @retval None
 */
void SystemClock_Config(void)
{
    RCC_OscInitTypeDef RCC_OscInitStruct = {0};
    RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

    /** Configure the main internal regulator output voltage
     */
    HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1);

    /** Initializes the RCC Oscillators according to the specified parameters
     * in the RCC_OscInitTypeDef structure.
     */
    RCC_OscInitStruct.OscillatorType      = RCC_OSCILLATORTYPE_HSI | RCC_OSCILLATORTYPE_LSI;
    RCC_OscInitStruct.HSIState            = RCC_HSI_ON;
    RCC_OscInitStruct.HSIDiv              = RCC_HSI_DIV1;
    RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
    RCC_OscInitStruct.LSIState            = RCC_LSI_ON;
    RCC_OscInitStruct.PLL.PLLState        = RCC_PLL_ON;
    RCC_OscInitStruct.PLL.PLLSource       = RCC_PLLSOURCE_HSI;
    RCC_OscInitStruct.PLL.PLLM            = RCC_PLLM_DIV1;
    RCC_OscInitStruct.PLL.PLLN            = 8;
    RCC_OscInitStruct.PLL.PLLP            = RCC_PLLP_DIV2;
    RCC_OscInitStruct.PLL.PLLQ            = RCC_PLLQ_DIV4;
    RCC_OscInitStruct.PLL.PLLR            = RCC_PLLR_DIV2;
    if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) {
        Error_Handler();
    }

    /** Initializes the CPU, AHB and APB buses clocks
     */
    RCC_ClkInitStruct.ClockType      = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_PCLK1;
    RCC_ClkInitStruct.SYSCLKSource   = RCC_SYSCLKSOURCE_PLLCLK;
    RCC_ClkInitStruct.AHBCLKDivider  = RCC_SYSCLK_DIV4;
    RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;

    if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK) {
        Error_Handler();
    }
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
 * @brief  This function is executed in case of error occurrence.
 * @retval None
 */
void Error_Handler(void)
{
    /* USER CODE BEGIN Error_Handler_Debug */
    /* User can add his own implementation to report the HAL error return state */
    __disable_irq();
    while (1) {
    }
    /* USER CODE END Error_Handler_Debug */
}

#ifdef USE_FULL_ASSERT
/**
 * @brief  Reports the name of the source file and the source line number
 *         where the assert_param error has occurred.
 * @param  file: pointer to the source file name
 * @param  line: assert_param error line source number
 * @retval None
 */
void assert_failed(uint8_t *file, uint32_t line)
{
    /* USER CODE BEGIN 6 */
    /* User can add his own implementation to report the file name and line number,
       ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
    /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
