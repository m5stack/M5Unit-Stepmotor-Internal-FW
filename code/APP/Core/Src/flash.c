/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file    flash.c
 * @brief   This file provides code for the configuration
 *          of the flash instances.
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
#include "flash.h"

#include "sys_utils.h"
#include "stepper.h"
#include "i2c.h"
#include "pid.h"

uint8_t flash_data[FLASH_DATA_SIZE] = {0};

// 宏定义提高可维护性
#define MAX_RETRY_COUNT  20    // 单次操作最大重试次数
#define RESET_DELAY_MS   1000  // 复位前延时
#define FLASH_TIMEOUT_MS 100   // FLASH操作超时时间

#define ANGLE_SAVE_PACKAGEHEAD 0x5AA5
#define ANGLE_SAVE_MAX_X100    36000U
#define ANGLE_SAVE_MARKER      0xA55AU

#define FLASH_CONFIG_HEADER_SIZE 8U
#define FLASH_CONFIG_AREA_SIZE   (FLASH_CONFIG_HEADER_SIZE + FLASH_DATA_SIZE)
#define FLASH_ANGLE_SAVE_ADDR    (STM32G0xx_FLASH_PAGE31_STARTADDR + FLASH_CONFIG_AREA_SIZE)

_Static_assert((FLASH_CONFIG_AREA_SIZE % sizeof(uint64_t)) == 0U, "Page 31 config area must be 8-byte aligned");
_Static_assert((FLASH_CONFIG_AREA_SIZE + sizeof(uint64_t)) <= STM32G0xx_PAGE_SIZE,
               "Page 31 config and angle areas overlap the page boundary");

#define FLASH_DATA_MIN_CONFIG_SIZE 7U
#define FLASH_DATA_PID_P_OFFSET    7U
#define FLASH_DATA_PID_I_OFFSET    11U
#define FLASH_DATA_PID_D_OFFSET    15U
#define FLASH_DATA_USED_SIZE       19U

static void system_reset(void);
static HAL_StatusTypeDef flash_recover_lock(void);

static uint64_t flash_pack_saved_angle(uint16_t angle)
{
    return (uint64_t)ANGLE_SAVE_PACKAGEHEAD | ((uint64_t)angle << 16) | ((uint64_t)(uint16_t)~angle << 32) |
           ((uint64_t)ANGLE_SAVE_MARKER << 48);
}

static uint8_t flash_unpack_saved_angle(uint64_t record, uint16_t *angle_x100)
{
    uint16_t head    = (uint16_t)record;
    uint16_t angle   = (uint16_t)(record >> 16);
    uint16_t inverse = (uint16_t)(record >> 32);
    uint16_t marker  = (uint16_t)(record >> 48);

    if (head != ANGLE_SAVE_PACKAGEHEAD || angle > ANGLE_SAVE_MAX_X100 || marker != ANGLE_SAVE_MARKER ||
        inverse != (uint16_t)~angle) {
        return 0;
    }

    *angle_x100 = angle;
    return 1;
}

static uint8_t flash_read_page31_angle(uint16_t *angle_x100)
{
    if (angle_x100 == NULL) {
        return 0;
    }

    return flash_unpack_saved_angle(*(uint64_t *)FLASH_ANGLE_SAVE_ADDR, angle_x100);
}

static void flash_lock_or_reset(void)
{
    uint32_t retry = 0;

    while (HAL_FLASH_Lock() != HAL_OK) {
        if (++retry > MAX_RETRY_COUNT) {
            HAL_NVIC_SystemReset();
        }
    }
}

static uint8_t flash_page31_write_image(const uint8_t *config, uint16_t config_length, uint64_t angle_record)
{
    FLASH_EraseInitTypeDef erase = {
        .TypeErase = FLASH_TYPEERASE_PAGES,
        .Page      = 31,
        .NbPages   = 1,
    };
    uint32_t page_error = 0;
    uint64_t config_header;

    if (config == NULL || config_length == 0U || config_length > FLASH_DATA_SIZE) {
        return 0;
    }
    if (HAL_FLASH_Unlock() != HAL_OK) {
        return 0;
    }
    if (HAL_FLASHEx_Erase(&erase, &page_error) != HAL_OK) {
        flash_lock_or_reset();
        return 0;
    }

    config_header = (uint64_t)EEPPROM_PACKAGEHEAD | ((uint64_t)config_length << 16);
    if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_DOUBLEWORD, STM32G0xx_FLASH_PAGE31_STARTADDR, config_header) != HAL_OK) {
        flash_lock_or_reset();
        return 0;
    }

    for (uint16_t offset = 0; offset < config_length; offset += sizeof(uint64_t)) {
        uint64_t value = 0;

        for (uint8_t byte = 0; byte < sizeof(uint64_t); byte++) {
            uint16_t index = offset + byte;
            uint8_t data   = (index < config_length) ? config[index] : 0xFFU;
            value |= (uint64_t)data << (byte * 8U);
        }
        if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_DOUBLEWORD,
                              STM32G0xx_FLASH_PAGE31_STARTADDR + FLASH_CONFIG_HEADER_SIZE + offset, value) != HAL_OK) {
            flash_lock_or_reset();
            return 0;
        }
    }

    if (angle_record != UINT64_MAX &&
        HAL_FLASH_Program(FLASH_TYPEPROGRAM_DOUBLEWORD, FLASH_ANGLE_SAVE_ADDR, angle_record) != HAL_OK) {
        flash_lock_or_reset();
        return 0;
    }

    if (*(uint16_t *)STM32G0xx_FLASH_PAGE31_STARTADDR != EEPPROM_PACKAGEHEAD ||
        *(uint16_t *)(STM32G0xx_FLASH_PAGE31_STARTADDR + 2U) != config_length) {
        flash_lock_or_reset();
        return 0;
    }
    for (uint16_t i = 0; i < config_length; i++) {
        if (*(uint8_t *)(STM32G0xx_FLASH_PAGE31_STARTADDR + FLASH_CONFIG_HEADER_SIZE + i) != config[i]) {
            flash_lock_or_reset();
            return 0;
        }
    }
    if (angle_record != UINT64_MAX && *(uint64_t *)FLASH_ANGLE_SAVE_ADDR != angle_record) {
        flash_lock_or_reset();
        return 0;
    }

    flash_lock_or_reset();
    return 1;
}

static void flash_store_u32_le(uint8_t *buf, uint8_t offset, uint32_t value)
{
    buf[offset]     = (uint8_t)(value & 0xFFU);
    buf[offset + 1] = (uint8_t)((value >> 8) & 0xFFU);
    buf[offset + 2] = (uint8_t)((value >> 16) & 0xFFU);
    buf[offset + 3] = (uint8_t)((value >> 24) & 0xFFU);
}

static uint32_t flash_load_u32_le(const uint8_t *buf, uint8_t offset)
{
    return (uint32_t)buf[offset] | ((uint32_t)buf[offset + 1] << 8) | ((uint32_t)buf[offset + 2] << 16) |
           ((uint32_t)buf[offset + 3] << 24);
}

static void flash_set_default_position_pid(void)
{
    motor_data.position_pid.p_x100000   = POSITION_PID_P_DEFAULT_X100000;
    motor_data.position_pid.i_x10000000 = POSITION_PID_I_DEFAULT_X10000000;
    motor_data.position_pid.d_x100000   = POSITION_PID_D_DEFAULT_X100000;
}

static void flash_pack_runtime_data(void)
{
    for (uint8_t i = 0; i < FLASH_DATA_SIZE; i++) {
        flash_data[i] = 0;
    }

    flash_data[0] = i2c_address[0];
    flash_data[1] = motor_data.config.flags.mode;
    flash_data[2] = motor_data.motor_id;
    flash_data[3] = motor_data.config.flags.stall_protection;
    flash_data[4] = led_data.led_mode;
    flash_data[5] = motor_data.config.flags.driver_mode;
    flash_data[6] = motor_data.config.flags.calibration_mode;

    flash_store_u32_le(flash_data, FLASH_DATA_PID_P_OFFSET, motor_data.position_pid.p_x100000);
    flash_store_u32_le(flash_data, FLASH_DATA_PID_I_OFFSET, motor_data.position_pid.i_x10000000);
    flash_store_u32_le(flash_data, FLASH_DATA_PID_D_OFFSET, motor_data.position_pid.d_x100000);
}

static void flash_load_position_pid_from_data(uint16_t flash_len)
{
    if (flash_len >= FLASH_DATA_USED_SIZE) {
        motor_data.position_pid.p_x100000   = flash_load_u32_le(flash_data, FLASH_DATA_PID_P_OFFSET);
        motor_data.position_pid.i_x10000000 = flash_load_u32_le(flash_data, FLASH_DATA_PID_I_OFFSET);
        motor_data.position_pid.d_x100000   = flash_load_u32_le(flash_data, FLASH_DATA_PID_D_OFFSET);
    } else {
        flash_set_default_position_pid();
    }
}

// 错误处理统一宏
#define CHECK_AND_RESET(op, err)  \
    do {                          \
        if ((err) != HAL_OK) {    \
            flash_recover_lock(); \
            system_reset();       \
        }                         \
    } while (0)
/*******************************************************************************
 * Function Name  : doseFlashHasPackedMessage
 * Description    : Does flash has packed messages
 * Input          : None
 * Output         :
 * Return         : ture/false
 *******************************************************************************/
bool doseFlashHasPackedMessage(void)
{
    uint16_t length;
    uint16_t getHead;

    /*Is head matched*/
    getHead = (uint16_t)(*(uint16_t *)(STM32G0xx_FLASH_PAGE31_STARTADDR));
    if (EEPPROM_PACKAGEHEAD != getHead) {
        return false;
    }

    /*Is length zero*/
    length = (*(uint16_t *)(STM32G0xx_FLASH_PAGE31_STARTADDR + 2));
    if (0 == length) {
        return false;
    }

    return true;
}
/*******************************************************************************
 * Function Name  : getValuablePackedMessageLengthofFlash
 * Description    : Get valuable packed message length of flash
 * Input          : None
 * Output         :
 * Return         : valuable length
 *******************************************************************************/
uint16_t getValuablePackedMessageLengthofFlash(void)
{
    uint16_t length;

    /*Is head matched*/
    if (EEPPROM_PACKAGEHEAD != (*(uint16_t *)(STM32G0xx_FLASH_PAGE31_STARTADDR))) {
        return 0;
    }

    /*Get length*/
    length = (uint16_t)(*(uint16_t *)(STM32G0xx_FLASH_PAGE31_STARTADDR + 2));

    return length;
}
/*******************************************************************************
 * Function Name  : readPackedMessageFromFlash
 * Description    : Read packed message form flash
 * Input          : buff:point to first location of received buffer.length:Maxmum length of reception
 * Output         :
 * Return         : reception length
 *******************************************************************************/
uint16_t readPackedMessageFromFlash(uint8_t *buff, uint16_t length)
{
    int i;
    uint16_t getLength;

    if (!doseFlashHasPackedMessage()) return 0;

    /*Get valuable length*/
    getLength = getValuablePackedMessageLengthofFlash();

    /*Read out message*/
    for (i = 0; i < MIN(getLength, length); i++) {
        buff[i] = *(uint8_t *)(STM32G0xx_FLASH_PAGE31_STARTADDR + 8 + i);
    }

    return MIN(getLength, length);
}
/*******************************************************************************
 * Function Name  : Flash_eeprom_WriteWithPacked
 * Description    : Write a group of datas to flash.
 * Input          : buff:pointer of first data, length: write length
 * Output         :
 * Return         : true/false
 *******************************************************************************/
bool writeMessageToFlash(uint8_t *buff, uint16_t length)
{
    uint16_t saved_angle;
    uint64_t angle_record = UINT64_MAX;

    if (read_saved_angle_from_flash(&saved_angle)) {
        angle_record = flash_pack_saved_angle(saved_angle);
    }

    return flash_page31_write_image(buff, length, angle_record) != 0U;
}

uint8_t read_saved_angle_from_flash(uint16_t *angle_x100)
{
    return flash_read_page31_angle(angle_x100);
}

uint8_t flash_saved_angle_write_back(void)
{
    uint8_t config_backup[FLASH_DATA_SIZE] = {0};
    uint16_t config_length;
    uint16_t angle = motor_data.saved_angle_x100;
    uint16_t saved_angle;

    if (angle > ANGLE_SAVE_MAX_X100) {
        angle                       = ANGLE_SAVE_MAX_X100;
        motor_data.saved_angle_x100 = angle;
    }

    if (flash_read_page31_angle(&saved_angle) && saved_angle == angle) {
        return 1;
    }

    config_length = readPackedMessageFromFlash(config_backup, FLASH_DATA_SIZE);
    if (config_length == 0U) {
        return 0;
    }

    return flash_page31_write_image(config_backup, config_length, flash_pack_saved_angle(angle));
}

void init_flash_data(void)
{
    uint32_t flash_write_timeout = 0;
    uint16_t flash_len           = readPackedMessageFromFlash(flash_data, FLASH_DATA_SIZE);
    uint8_t config_needs_repair  = 0;

    if (flash_len == 0U) {
        i2c_address[0] = I2C_ADDRESS;
        flash_set_default_position_pid();
        flash_pack_runtime_data();

        // flash 写入失败，flash错误位置1
        while (!writeMessageToFlash(flash_data, FLASH_DATA_SIZE)) {
            flash_write_timeout++;
            if (flash_write_timeout > 20) {
                peri_error.flags.flash_err = 1;
                break;
            }
        }
    } else {
        if (flash_data[0] >= 0x08U && flash_data[0] <= I2C_MAX_ADDR_VALUE) {
            i2c_address[0] = flash_data[0];
        } else {
            i2c_address[0]      = I2C_ADDRESS;
            config_needs_repair = 1;
        }
        if (flash_len >= 2U) {
            if (flash_data[1] >= SPEED_MODE && flash_data[1] <= ENCODER_MODE) {
                motor_data.config.flags.mode = flash_data[1];
            } else {
                config_needs_repair = 1;
            }
        }
        if (flash_len >= 3U) {
            motor_data.motor_id = flash_data[2];
        }
        if (flash_len >= 4U) {
            if (flash_data[3] <= 1U) {
                motor_data.config.flags.stall_protection = flash_data[3];
            } else {
                config_needs_repair = 1;
            }
        }
        if (flash_len >= 5U) {
            if (flash_data[4] <= LED_USER_CONTROL) {
                led_data.led_mode = flash_data[4];
            } else {
                config_needs_repair = 1;
            }
        }
        if (flash_len >= 6U) {
            if (flash_data[5] <= MODE_HALF) {
                motor_data.config.flags.driver_mode = flash_data[5];
            } else {
                config_needs_repair = 1;
            }
        }
        if (flash_len >= 7U) {
            if (flash_data[6] <= MOTOR_CALIBRATION_MEMORY) {
                motor_data.config.flags.calibration_mode = flash_data[6];
            } else {
                config_needs_repair = 1;
            }
        }
        flash_load_position_pid_from_data(flash_len);

        if (flash_len < FLASH_DATA_SIZE || config_needs_repair != 0U) {
            flash_data_write_back();
        }
    }

    uint16_t saved_angle_x100 = 0;
    if (read_saved_angle_from_flash(&saved_angle_x100)) {
        motor_data.saved_angle_x100 = saved_angle_x100;
    } else {
        motor_data.saved_angle_x100 = 0;
    }
}

uint8_t flash_data_write_back(void)
{
    uint32_t flash_write_timeout = 0;

    flash_pack_runtime_data();
    // flash写入失败，返回0，flash错误置1
    while (!writeMessageToFlash(flash_data, FLASH_DATA_SIZE)) {
        flash_write_timeout++;
        if (flash_write_timeout > 20) {
            peri_error.flags.flash_err = 1;
            flash_write_timeout        = 0;
            return 0;
        }
    }
    // write success, return 1
    return 1;
}

// 系统复位函数
static void system_reset(void)
{
    HAL_Delay(RESET_DELAY_MS);
    HAL_NVIC_SystemReset();
}

// FLASH资源恢复函数
static HAL_StatusTypeDef flash_recover_lock(void)
{
    HAL_StatusTypeDef status = HAL_OK;
    uint32_t start_tick      = HAL_GetTick();

    // 优先锁定OB
    while (HAL_FLASH_OB_Lock() != HAL_OK) {
        if (HAL_GetTick() - start_tick > FLASH_TIMEOUT_MS) {
            status = HAL_ERROR;
            break;
        }
    }

    // 然后锁定FLASH
    start_tick = HAL_GetTick();
    while (HAL_FLASH_Lock() != HAL_OK) {
        if (HAL_GetTick() - start_tick > FLASH_TIMEOUT_MS) {
            status = HAL_ERROR;
            break;
        }
    }

    return status;
}

// 带超时的FLASH操作封装
static HAL_StatusTypeDef flash_op_with_timeout(HAL_StatusTypeDef (*op)(void))
{
    uint32_t start_tick = HAL_GetTick();
    HAL_StatusTypeDef status;

    do {
        status = op();
        if (status == HAL_OK) break;
    } while (HAL_GetTick() - start_tick <= FLASH_TIMEOUT_MS);

    return status;
}

// 修改函数签名，接受带参数的函数指针和参数
static HAL_StatusTypeDef flash_op_with_timeout_and_para(HAL_StatusTypeDef (*op)(FLASH_OBProgramInitTypeDef *),
                                                        FLASH_OBProgramInitTypeDef *p_arg)
{
    uint32_t start_tick = HAL_GetTick();
    HAL_StatusTypeDef status;

    do {
        status = op(p_arg);  // 传递参数给函数指针
        if (status == HAL_OK) break;
    } while (HAL_GetTick() - start_tick <= FLASH_TIMEOUT_MS);

    return status;
}

// 优化后的选项字节编程函数
HAL_StatusTypeDef iwdg_ob_program(void)
{
    FLASH_OBProgramInitTypeDef ob_init = {0};
    HAL_StatusTypeDef status;

    // 1. 获取当前OB配置
    HAL_FLASHEx_OBGetConfig(&ob_init);

    // 2. 检查 Stop/Standby 模式下 IWDG 是否都已冻结
    if (!(ob_init.USERConfig & (FLASH_OPTR_IWDG_STOP | FLASH_OPTR_IWDG_STDBY))) {
        return HAL_OK;  // 无需修改直接返回
    }

    // 3. 准备新配置
    ob_init.OptionType = OPTIONBYTE_USER;
    ob_init.USERType   = OB_USER_IWDG_STOP | OB_USER_IWDG_STDBY;
    ob_init.USERConfig = OB_IWDG_STOP_FREEZE | OB_IWDG_STDBY_FREEZE;

    // 4. 执行FLASH操作序列
    do {
        // 4.1 解锁FLASH
        status = flash_op_with_timeout(HAL_FLASH_Unlock);
        CHECK_AND_RESET(HAL_FLASH_Unlock, status);

        // 4.2 解锁OB
        status = flash_op_with_timeout(HAL_FLASH_OB_Unlock);
        CHECK_AND_RESET(HAL_FLASH_OB_Unlock, status);

        // 4.3 编程OB
        status = flash_op_with_timeout_and_para(HAL_FLASHEx_OBProgram, &ob_init);
        CHECK_AND_RESET(HAL_FLASHEx_OBProgram, status);

        // 4.4 启动OB重载
        status = flash_op_with_timeout(HAL_FLASH_OB_Launch);
        CHECK_AND_RESET(HAL_FLASH_OB_Launch, status);

    } while (0);

    // 5. 无论成功与否都尝试恢复锁定
    status = flash_recover_lock();

    return (status == HAL_OK) ? HAL_OK : HAL_ERROR;
}
