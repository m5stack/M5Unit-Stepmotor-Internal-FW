#include "pt_task.h"
#include "i2c.h"
#include "i2c_ex.h"
#include "gpio.h"
#include "pid.h"
#include <math.h>
#include <string.h>
#include "iwdg.h"
#include "flash.h"
#include <stdint.h>
#include <stdbool.h>
#include "stepper.h"

struct pt main_pt;
struct pt i2c_slave_timeout_handle_pt;
struct pt i2c_write_command_handle_pt;
struct pt protocol_event_handle_pt;
struct pt stm_feed_wdt_handle_pt;
struct pt jump_to_bootloader_setter_pt;
struct pt i2c_addr_config_setter_pt;
struct pt flash_config_setter_pt;
struct pt stepper_motor_data_update_pt;
struct pt stepper_motor_control_pt;
struct pt stepper_motor_homing_pt;
struct pt stepper_motor_speed_control_pt;
struct pt stepper_motor_position_control_pt;
struct pt stepper_motor_stall_protection_pt;
struct pt stepper_led_control_pt;
struct pt i2c_idle_sleep_pt;

#define MOTOR_DATA_UPDATE_MS  5U
#define I2C_WRITE_QUEUE_DEPTH 8U
// Half-step seek: 4096 steps/rev at 2 ms/step. Allow 1.25 turns plus scheduling margin.
#define HOMING_TIMEOUT_MS     11000U
#define HOMING_NO_FEEDBACK_MS 1000U
#define HOMING_TRAVEL_COUNTS  (PULSES_PER_REV + PULSES_PER_REV / 4U)
#define STALL_SAMPLE_MS       500U
#define STALL_PROBE_MS        100U
#define STALL_RETRY_MS        3000U
#define STALL_LOCK_MS         20000U

typedef struct {
    uint16_t len;
    uint8_t data[I2C_RECEIVE_BUFFER_LEN];
} I2C_WriteCommand;

typedef enum { HOMING_STATE_IDLE = 0, HOMING_STATE_SEEK_Z, HOMING_STATE_RESTORE_POSITION } HomingState;

static I2C_WriteCommand i2c_write_queue[I2C_WRITE_QUEUE_DEPTH];
static volatile uint8_t i2c_write_queue_head = 0;
static volatile uint8_t i2c_write_queue_tail = 0;
static HomingState homing_state              = HOMING_STATE_IDLE;
static volatile uint8_t queue_overflow;
static uint32_t homing_start_ms, homing_progress_ms;
static int64_t homing_start_count, homing_last_count;

typedef enum { STALL_MONITOR, STALL_WAIT, STALL_PROBE, STALL_LOCKED } StallPhase;
static StallPhase stall_phase;
static void cancel_homing_sequence(void);
static void stop_all_motion(void);
static void release_jam(void);
static uint8_t homing_mode = SPEED_MODE;

static uint8_t i2c_write_queue_next(uint8_t index)
{
    index++;
    return (index >= I2C_WRITE_QUEUE_DEPTH) ? 0U : index;
}

uint8_t protocol_enqueue_i2c_write(const uint8_t *rx_data, uint16_t len)
{
    uint8_t head;
    uint8_t next;

    if (rx_data == NULL || len <= 1U) {
        return 0;
    }
    if (len > I2C_RECEIVE_BUFFER_LEN) {
        len = I2C_RECEIVE_BUFFER_LEN;
    }

    head = i2c_write_queue_head;
    next = i2c_write_queue_next(head);
    // The bus has already ACKed the frame. Never resume an old command after losing a write.
    if (queue_overflow || next == i2c_write_queue_tail) {
        queue_overflow = 1U;
        return 0;
    }

    memcpy(i2c_write_queue[head].data, rx_data, len);
    i2c_write_queue[head].len = len;
    __DMB();
    i2c_write_queue_head = next;
    return 1;
}

static const uint8_t *i2c_write_data_at(const uint8_t *command, uint16_t len, uint8_t address, uint8_t size)
{
    uint16_t start;
    uint16_t offset;

    if (command == NULL || len <= 1U || size == 0U) {
        return NULL;
    }

    start = command[0];
    if ((uint16_t)address < start) {
        return NULL;
    }

    offset = (uint16_t)address - start;
    if ((offset + size) > (len - 1U)) {
        return NULL;
    }

    return &command[1U + offset];
}

static uint16_t i2c_load_u16(const uint8_t *data)
{
    return (uint16_t)data[0] | ((uint16_t)data[1] << 8);
}

static int16_t i2c_load_i16(const uint8_t *data)
{
    return (int16_t)i2c_load_u16(data);
}

static uint32_t i2c_load_u32(const uint8_t *data)
{
    return (uint32_t)data[0] | ((uint32_t)data[1] << 8) | ((uint32_t)data[2] << 16) | ((uint32_t)data[3] << 24);
}

static int32_t i2c_load_i32(const uint8_t *data)
{
    return (int32_t)i2c_load_u32(data);
}

static void process_i2c_write_command(const uint8_t *command, uint16_t len)
{
    const uint8_t *data;
    const uint8_t *turn_data;
    const uint8_t *angle_data;
    uint8_t position_pid_written = 0;

    data = i2c_write_data_at(command, len, I2C_RX_MOTOR_MODE_ADDR, 1);
    if (data != NULL && data[0] >= SPEED_MODE && data[0] <= ENCODER_MODE) {
        motor_data.config.flags.mode = data[0];
        g_events.motor_mode_update   = 1;
    }

    data = i2c_write_data_at(command, len, I2C_RX_MOTOR_DRIVER_MODE_ADDR, 1);
    if (data != NULL && data[0] <= MODE_HALF) {
        motor_data.config.flags.driver_mode = data[0];
    }

    data = i2c_write_data_at(command, len, I2C_RX_MOTOR_CALIBRATION_MODE_ADDR, 1);
    if (data != NULL && data[0] <= MOTOR_CALIBRATION_MEMORY) {
        motor_data.config.flags.calibration_mode = data[0];
        g_events.calibration_mode_update         = 1;
    }

    data = i2c_write_data_at(command, len, I2C_RX_I2C_IDLE_SLEEP_TIMEOUT_ADDR, 1);
    if (data != NULL) {
        i2c_idle_sleep_timeout_s = data[0];
        i2c_idle_since_ms        = HAL_GetTick();
    }

    data = i2c_write_data_at(command, len, I2C_RX_ENCODER_LED_POWER_ADDR, 1);
    if (data != NULL && data[0] <= 1U && motor_data.state.flags.status == STATUS_READY && Stepper_IsBusy() == 0U &&
        homing_state == HOMING_STATE_IDLE && motor_data.homing_enable == 0U &&
        motor_startup_calibration_pending == 0U &&
        (data[0] != 0U || (motor_data.speed_ctrl.rpm_x100_set == 0 && motor_data.position_ctrl.rpm_x100_set == 0U))) {
        if (data[0] == 0U) {
            Stepper_Stop();
        }
        encoder_led_power_set(data[0]);
    }

    data = i2c_write_data_at(command, len, I2C_RX_MOTOR_STALL_PROTECTION_ADDR, 1);
    if (data != NULL) {
        motor_data.config.flags.stall_protection = (data[0] != 0U) ? 1U : 0U;
    }

    data = i2c_write_data_at(command, len, I2C_RX_MOTOR_SAVE_CURRENT_ANGLE_ADDR, 1);
    if (data != NULL && data[0] == 1U) {
        motor_data.saved_angle_x100 = motor_data.position_ctrl.angle_x100_get;
        g_events.save_current_angle = 1;
    }

    data = i2c_write_data_at(command, len, I2C_RX_MOTOR_RELEASE_STALL_PROTECTION_ADDR, 1);
    if (data != NULL && data[0] == 1U && motor_data.state.flags.error_code == ERR_JAM) {
        release_jam();
    }

    data = i2c_write_data_at(command, len, I2C_RX_MOTOR_ID_ADDR, 1);
    if (data != NULL) {
        motor_data.motor_id = data[0];
    }

    data = i2c_write_data_at(command, len, I2C_RX_MOTOR_HOMING_ADDR, 1);
    if (data != NULL && data[0] == 1U && encoder_led_power_get() != 0U &&
        motor_data.state.flags.error_code == ERR_NONE && homing_state == HOMING_STATE_IDLE &&
        motor_data.homing_enable == 0U && motor_data.config.flags.mode != ENCODER_MODE) {
        motor_data.homing_enable   = 1;
        motor_data.homing_finished = 0;
    }

    data = i2c_write_data_at(command, len, I2C_RX_MOTOR_HOMING_CANCEL_ADDR, 1);
    if (data != NULL && data[0] == 1U && (homing_state != HOMING_STATE_IDLE || motor_data.homing_enable)) {
        cancel_homing_sequence();
    }

    data = i2c_write_data_at(command, len, I2C_RX_MOTOR_SPEED_SET_RPM_0_ADDR, 2);
    if (data != NULL) {
        int16_t requested_rpm_x100 = i2c_load_i16(data);
        if (encoder_led_power_get() != 0U || requested_rpm_x100 == 0) {
            motor_data.speed_ctrl.rpm_x100_set = requested_rpm_x100;
        }
    }

    data = i2c_write_data_at(command, len, I2C_RX_MOTOR_POSITION_SET_X100_0_ADDR, 4);
    if (data != NULL) {
        motor_position_set_from_x100(i2c_load_i32(data));
    }

    turn_data  = i2c_write_data_at(command, len, I2C_RX_MOTOR_POSITION_SET_TURN_0_ADDR, 4);
    angle_data = i2c_write_data_at(command, len, I2C_RX_MOTOR_POSITION_SET_ANGLE_0_ADDR, 2);
    if (turn_data != NULL || angle_data != NULL) {
        int32_t turn        = motor_data.position_ctrl.turn_set;
        uint16_t angle_x100 = motor_data.position_ctrl.angle_x100_set;

        if (turn_data != NULL) {
            turn = i2c_load_i32(turn_data);
        }
        if (angle_data != NULL) {
            angle_x100 = i2c_load_u16(angle_data);
        }
        motor_position_set_from_turn_angle(turn, angle_x100);
    }

    data = i2c_write_data_at(command, len, I2C_RX_MOTOR_POSITION_SET_RPM_0_ADDR, 2);
    if (data != NULL) {
        uint16_t requested_rpm_x100 = i2c_load_u16(data);
        if (encoder_led_power_get() != 0U || requested_rpm_x100 == 0U) {
            motor_data.position_ctrl.rpm_x100_set = requested_rpm_x100;
        }
    }

    data = i2c_write_data_at(command, len, I2C_RX_MOTOR_POSITION_PID_P_0_ADDR, 4);
    if (data != NULL) {
        motor_data.position_pid.p_x100000 = i2c_load_u32(data);
        position_pid_written              = 1;
    }
    data = i2c_write_data_at(command, len, I2C_RX_MOTOR_POSITION_PID_I_0_ADDR, 4);
    if (data != NULL) {
        motor_data.position_pid.i_x10000000 = i2c_load_u32(data);
        position_pid_written                = 1;
    }
    data = i2c_write_data_at(command, len, I2C_RX_MOTOR_POSITION_PID_D_0_ADDR, 4);
    if (data != NULL) {
        motor_data.position_pid.d_x100000 = i2c_load_u32(data);
        position_pid_written              = 1;
    }
    if (position_pid_written != 0U) {
        g_events.position_pid_update = 1;
    }

    data = i2c_write_data_at(command, len, I2C_RX_ENCODER_COUNT_BASE, 4);
    if (data != NULL && i2c_load_i32(data) == 0) {
        g_events.encoder_value_update = 1;
    }

    // Keep USER setpoints separate from the live levels used by the system blink effects.
    static uint8_t user_green = LED_OFF, user_blue = LED_OFF;
    bool apply_user_leds = false;
    data                 = i2c_write_data_at(command, len, I2C_RX_LED_MODE_ADDR, 1);
    if (data != NULL && data[0] <= LED_USER_CONTROL && data[0] != led_data.led_mode) {
        led_data.led_mode = data[0];
        apply_user_leds   = (led_data.led_mode == LED_USER_CONTROL);
    }
    if (led_data.led_mode == LED_USER_CONTROL) {
        data = i2c_write_data_at(command, len, I2C_RX_LED_GREEN_ADDR, 1);
        if (data != NULL) {
            user_green      = data[0] ? LED_ON : LED_OFF;
            apply_user_leds = true;
        }
        data = i2c_write_data_at(command, len, I2C_RX_LED_BLUE_ADDR, 1);
        if (data != NULL) {
            user_blue       = data[0] ? LED_ON : LED_OFF;
            apply_user_leds = true;
        }
        if (apply_user_leds) {
            led_data.led_green_level = user_green;
            led_data.led_blue_level  = user_blue;
            led_data.led_update      = 1;
        }
    }

    data = i2c_write_data_at(command, len, I2C_RX_LED_STATE_HOLD_ADDR, 1);
    if (data != NULL && data[0] <= 1U) {
        led_data.led_state_hold = data[0];
    }

    data = i2c_write_data_at(command, len, I2C_RX_FLASH_WRITEBACK_ADDR, 1);
    if (data != NULL && data[0] == 1U) {
        g_events.flash_config_update = 1;
    }

    data = i2c_write_data_at(command, len, I2C_RX_I2C_ADDR_CMD_ADDR, 1);
    if (data != NULL && data[0] >= 0x08U && data[0] <= I2C_MAX_ADDR_VALUE && i2c_address[0] != data[0]) {
        i2c_address[0]                  = data[0];
        g_events.i2c_addr_config_update = 1;
    }

    data = i2c_write_data_at(command, len, I2C_RX_JUMP_TO_BOOTLOADER_ADDR, 1);
    if (data != NULL && data[0] == 1U) {
        g_events.jump_to_bootloader = 1;
    }
}

static PT_THREAD(i2c_write_command_handle(struct pt *pt))
{
    PT_BEGIN(pt);
    while (1) {
        PT_WAIT_UNTIL(pt, queue_overflow || i2c_write_queue_tail != i2c_write_queue_head);

        while (!queue_overflow && i2c_write_queue_tail != i2c_write_queue_head) {
            process_i2c_write_command(i2c_write_queue[i2c_write_queue_tail].data,
                                      i2c_write_queue[i2c_write_queue_tail].len);
            __DMB();
            i2c_write_queue_tail = i2c_write_queue_next(i2c_write_queue_tail);
        }
        if (queue_overflow) {
            // The ISR rejects further frames until the failed batch and its motion requests are invalidated.
            stop_all_motion();
            i2c_write_queue_tail = i2c_write_queue_head;
            __DMB();
            queue_overflow = 0U;
        }

        PT_YIELD(pt);
    }
    PT_END(pt);
}

static PT_THREAD(stm_feed_wdt_handle(struct pt *pt))
{
    PT_BEGIN(pt);

    while (1) {
        PT_TIMER_DELAY(pt, PT_MILLIS_SECOND(10));
        LL_IWDG_ReloadCounter(IWDG);
    }

    PT_END(pt);
}

static PT_THREAD(jump_to_bootloader_setter(struct pt *pt))
{
    PT_BEGIN(pt);
    while (1) {
        PT_WAIT_UNTIL(pt, g_events.jump_to_bootloader == 1);  // 等待设置触发信号
        g_events.jump_to_bootloader = 0;                      // 清除标志

        Jump_Bootloader();

        PT_YIELD(pt);  // 主动让出CPU
    }
    PT_END(pt);
}

static PT_THREAD(i2c_addr_config_setter(struct pt *pt))
{
    PT_BEGIN(pt);
    while (1) {
        PT_WAIT_UNTIL(pt, g_events.i2c_addr_config_update == 1);  // 等待设置触发信号
        g_events.i2c_addr_config_update = 0;                      // 清除标志

        __disable_irq();  // 屏蔽所有中断

        user_i2c_init();

        __enable_irq();  // 打开所有中断
    }
    PT_END(pt);
}

PT_THREAD(flash_config_setter(struct pt *pt))
{
    PT_BEGIN(pt);
    while (1) {
        PT_WAIT_UNTIL(pt, g_events.flash_config_update == 1);  // 等待设置触发信号
        g_events.flash_config_update = 0;                      // 清除标志

        __disable_irq();  // 屏蔽所有中断

        flash_data_write_back();

        __enable_irq();  // 打开所有中断
    }
    PT_END(pt);
}

static PT_THREAD(protocol_event_handle(struct pt *pt))
{
    PT_BEGIN(pt);
    while (1) {
        PT_WAIT_UNTIL(pt, g_events.motor_mode_update || g_events.calibration_mode_update ||
                              g_events.save_current_angle || g_events.position_pid_update ||
                              g_events.encoder_value_update);

        if (g_events.motor_mode_update) {
            g_events.motor_mode_update = 0;
            protocol_apply_motor_mode();
        }
        if (g_events.calibration_mode_update) {
            g_events.calibration_mode_update = 0;
            protocol_apply_calibration_mode();
        }
        if (g_events.save_current_angle) {
            g_events.save_current_angle = 0;
            protocol_save_current_angle_to_flash();
        }
        if (g_events.position_pid_update) {
            g_events.position_pid_update = 0;
            protocol_apply_position_pid();
        }
        if (g_events.encoder_value_update) {
            g_events.encoder_value_update = 0;
            protocol_apply_encoder_value();
        }
        PT_YIELD(pt);
    }
    PT_END(pt);
}

static bool i2c_transfer_timed_out(void)
{
    return (i2c_slave_state != I2C_SLAVE_STATE_IDLE || ubReceiveIndex != 0U) &&
           (uint32_t)(HAL_GetTick() - i2c_ex_timeout_start) >= I2C_TIMEOUT_MS;
}

static PT_THREAD(i2c_slave_timeout_handle(struct pt *pt))
{
    PT_BEGIN(pt);
    while (1) {
        if (i2c_transfer_timed_out()) {
            // A STOP or a fresh address match may have arrived after the first check.
            NVIC_DisableIRQ(I2C1_IRQn);
            if (i2c_transfer_timed_out()) {
                i2c1_reset();  // Clears partial RX/TX state and re-enables I2C1 IRQ.
            } else {
                NVIC_EnableIRQ(I2C1_IRQn);
            }
        }
        PT_YIELD(pt);
    }
    PT_END(pt);
}

static PT_THREAD(motor_data_update_handle(struct pt *pt))
{
    PT_BEGIN(pt);
    while (1) {
        static uint32_t last_tick = 0;
        if (HAL_GetTick() - last_tick >= MOTOR_DATA_UPDATE_MS) {
            last_tick = HAL_GetTick();
            update_motor_data();  // 持续更新电机数据（转速、位置、圈数等）
        }
        PT_YIELD(pt);  // 主动让出CPU
    }
    PT_END(pt);
}

static int64_t position_error_x100 = 0;
static uint32_t last_us_per_step   = 0;
static Stepper_Dir last_direction  = STEPPER_CW;
static uint8_t last_driver_mode    = 0xFF;
static int32_t rpm_x100_speed      = 0;

#define ANGLE_PID_KP                 ((float)POSITION_PID_P_DEFAULT_X100000 / POSITION_PID_P_SCALE)
#define ANGLE_PID_KI                 ((float)POSITION_PID_I_DEFAULT_X10000000 / POSITION_PID_I_SCALE)
#define ANGLE_PID_KD                 ((float)POSITION_PID_D_DEFAULT_X100000 / POSITION_PID_D_SCALE)
#define ANGLE_PID_DT_SEC             0.005f
#define ANGLE_PID_I_LIMIT            200.0f
#define ANGLE_STOP_DEADBAND_X100     80    // 0.80 deg
#define ANGLE_RPM_MIN                1.0f  // fallback minimum command to overcome static friction near target
#define ANGLE_RPM_FILTER_ALPHA       0.1f
#define ANGLE_APPROACH_BAND_CW_X100  1000  // 10.0 deg
#define ANGLE_APPROACH_BAND_CCW_X100 2500  // 25.0 deg
#define ANGLE_APPROACH_SCALE_MIN_CW  0.2f
#define ANGLE_APPROACH_SCALE_MIN_CCW 0.08f
#define STARTUP_CALIBRATION_SPEED_US 4000U

static int64_t abs_i32_to_i64(int32_t value)
{
    return (value < 0) ? -(int64_t)value : (int64_t)value;
}

static int64_t abs_i64(int64_t value)
{
    return (value < 0) ? -value : value;
}

static float get_position_min_rpm(void)
{
    uint16_t min_rpm_x100 = (motor_data.config.flags.driver_mode == MODE_1PHASE) ? RANGE_RPM_X100_MIN_1PHASE
                                                                                 : RANGE_RPM_X100_MIN_2PHASE_HALF;

    return (float)min_rpm_x100 / 100.0f;
}

static PT_THREAD(stepper_motor_control_handle(struct pt *pt))
{
    static uint8_t last_mode = SPEED_MODE;
    PT_BEGIN(pt);
    while (1) {
        PT_TIMER_DELAY(pt, PT_MILLIS_SECOND(5));

        uint8_t current_mode = motor_data.config.flags.mode;
        if (last_mode != current_mode) {
            Stepper_Stop();
            motor_data.state.flags.status =
                (motor_data.state.flags.error_code == ERR_NONE) ? STATUS_READY : STATUS_ERROR;
            rpm_x100_speed   = 0;
            last_us_per_step = 0;
            last_driver_mode = 0xFF;
            if (last_mode != ENCODER_MODE && current_mode != ENCODER_MODE) {
                motor_data.speed_ctrl.rpm_x100_set    = 0;
                motor_data.position_ctrl.rpm_x100_set = 0;
                motor_position_set_from_x100(0);
            }
            last_mode               = current_mode;
            led_data.led_sys_effect = LED_EFFECT_NONE;
            led_data.led_update     = 1;
        }

        if (motor_data.state.flags.error_code == ERR_OVERRANGE) {
            Stepper_Stop();
            led_data.led_sys_effect = LED_EFFECT_ERROR_BLINK;
            led_data.led_update     = 1;
        }

        if (motor_data.state.flags.error_code == ERR_JAM) {
            rpm_x100_speed = 0;
        }

        PT_YIELD(pt);  // 主动让出CPU
    }
    PT_END(pt);
}

static uint32_t angle_x100_to_step_count(uint16_t angle_x100, Stepper_Mode mode)
{
    float pulse_per_rev = (mode == MODE_HALF) ? OUTPUT_PULSES_PER_REV_HALF : OUTPUT_PULSE_PER_REV;

    return (uint32_t)(((float)angle_x100 * pulse_per_rev / 36000.0f) + 0.5f);
}

static void cancel_homing_sequence(void)
{
    Stepper_Stop();
    motor_data.homing_enable              = 0;
    motor_data.homing_finished            = 0;
    motor_startup_calibration_pending     = 0;
    homing_state                          = HOMING_STATE_IDLE;
    motor_data.speed_ctrl.rpm_x100_set    = 0;
    motor_data.position_ctrl.rpm_x100_set = 0;
    motor_data.state.flags.status = (motor_data.state.flags.error_code == ERR_NONE) ? STATUS_READY : STATUS_ERROR;
}

static void stop_all_motion(void)
{
    cancel_homing_sequence();
    rpm_x100_speed = 0;
    stall_phase    = (motor_data.state.flags.error_code == ERR_JAM) ? STALL_LOCKED : STALL_MONITOR;
    led_data.led_sys_effect =
        (motor_data.state.flags.error_code == ERR_NONE) ? LED_EFFECT_NONE : LED_EFFECT_ERROR_BLINK;
    led_data.led_update = 1;
}

static void release_jam(void)
{
    Stepper_Stop();
    stall_phase                       = STALL_MONITOR;
    motor_data.state.flags.error_code = ERR_NONE;
    motor_data.state.flags.status     = STATUS_READY;
    led_data.led_sys_effect           = LED_EFFECT_NONE;
    led_data.led_update               = 1;
}

static void fail_homing(void)
{
    // Missing feedback/index is a latched motion fault, never an automatic retry or a new zero.
    if (motor_data.state.flags.error_code == ERR_NONE) {
        motor_data.state.flags.error_code = ERR_JAM;
    }
    stop_all_motion();
}

static void complete_homing_seek(void)
{
    uint32_t step_count;

    Stepper_Stop();
    Encoder_Reset();
    motor_ctrl_data_reset();
    motor_data.homing_finished = 1;
    motor_data.homing_enable   = 0;

    if (motor_startup_calibration_pending == 0U) {
        homing_state = HOMING_STATE_IDLE;
        return;
    }

    motor_startup_calibration_pending = 0;
    if (motor_data.config.flags.calibration_mode != MOTOR_CALIBRATION_MEMORY || motor_data.saved_angle_x100 == 0U) {
        homing_state = HOMING_STATE_IDLE;
        return;
    }

    step_count = angle_x100_to_step_count(motor_data.saved_angle_x100, MODE_HALF);
    if (step_count == 0U) {
        homing_state = HOMING_STATE_IDLE;
        return;
    }

    Stepper_Move(step_count, STEPPER_CW, STARTUP_CALIBRATION_SPEED_US, MODE_HALF);
    homing_state = HOMING_STATE_RESTORE_POSITION;
}

static PT_THREAD(stepper_motor_homing_handle(struct pt *pt))
{
    PT_BEGIN(pt);
    while (1) {
        PT_TIMER_DELAY(pt, PT_MILLIS_SECOND(5));

        if ((homing_state != HOMING_STATE_IDLE || motor_data.homing_enable) &&
            (motor_data.state.flags.error_code != ERR_NONE || !encoder_led_power_get())) {
            fail_homing();
            goto homing_end;
        }

        if (homing_state != HOMING_STATE_IDLE && motor_data.config.flags.mode != homing_mode) {
            cancel_homing_sequence();
            goto homing_end;
        }

        if (motor_data.config.flags.mode == ENCODER_MODE) {
            if (homing_state != HOMING_STATE_IDLE || motor_data.homing_enable != 0U) {
                cancel_homing_sequence();
            }
            goto homing_end;
        }

        if (homing_state == HOMING_STATE_IDLE) {
            if (motor_data.homing_enable != 0U && motor_data.homing_finished == 0U) {
                homing_mode        = motor_data.config.flags.mode;
                homing_start_count = homing_last_count = Encoder_GetAbsolutePos();
                if (motor_data.state.flags.error_code != ERR_NONE) {
                    fail_homing();
                    goto homing_end;
                }
                homing_start_ms = homing_progress_ms = HAL_GetTick();
                homing_state                         = HOMING_STATE_SEEK_Z;
                Stepper_Homing();
            }
        } else if (homing_state == HOMING_STATE_SEEK_Z) {
            uint32_t now  = HAL_GetTick();
            int64_t count = Encoder_GetAbsolutePos();
            if (count != homing_last_count) {
                homing_last_count  = count;
                homing_progress_ms = now;
            }
            if (motor_data.state.flags.error_code != ERR_NONE || now - homing_start_ms >= HOMING_TIMEOUT_MS ||
                now - homing_progress_ms >= HOMING_NO_FEEDBACK_MS ||
                abs_i64(count - homing_start_count) >= HOMING_TRAVEL_COUNTS) {
                fail_homing();
            } else if (Stepper_HomingIndexSeen()) {
                complete_homing_seek();
            } else if (Stepper_HomingTravelExhausted() || motor_data.state.flags.status != STATUS_HOMING) {
                fail_homing();
            }
        } else if (homing_state == HOMING_STATE_RESTORE_POSITION && motor_data.state.flags.status == STATUS_READY) {
            Stepper_Stop();
            Encoder_Reset();
            motor_ctrl_data_reset();
            homing_state = HOMING_STATE_IDLE;
        }

    homing_end:
        PT_YIELD(pt);  // 主动让出CPU
    }
    PT_END(pt);
}

static PT_THREAD(stepper_motor_speed_control_handle(struct pt *pt))
{
    static Stepper_Dir direction  = STEPPER_CW;
    uint32_t output_pulse_per_rev = OUTPUT_PULSE_PER_REV;

    PT_BEGIN(pt);
    while (1) {
        PT_TIMER_DELAY(pt, PT_MILLIS_SECOND(5));

        if (homing_state != HOMING_STATE_IDLE || motor_data.homing_enable) {
            goto speed_ctrl_end;
        }
        if (motor_data.config.flags.mode != SPEED_MODE) {
            goto speed_ctrl_end;
        }
        if (motor_data.state.flags.error_code == ERR_OVERRANGE || motor_data.state.flags.error_code == ERR_JAM) {
            goto speed_ctrl_end;
        }
        if (motor_data.speed_ctrl.rpm_x100_set == 0 && motor_data.state.flags.status != STATUS_RUNNING &&
            !(TIM2->CR1 & TIM_CR1_CEN)) {
            goto speed_ctrl_end;
        }

        output_pulse_per_rev =
            (motor_data.config.flags.driver_mode == MODE_HALF) ? OUTPUT_PULSES_PER_REV_HALF : OUTPUT_PULSE_PER_REV;
        // 计算每步的速度参数
        bool mode_changed = (motor_data.config.flags.driver_mode != last_driver_mode);
        if ((motor_data.speed_ctrl.rpm_x100_set != 0) &&
            ((motor_data.speed_ctrl.rpm_x100_set != rpm_x100_speed) ||
             (motor_data.state.flags.status != STATUS_RUNNING) || mode_changed)) {
            // 确保速度设置在合理范围内，单相模式下最高 15 RPM，双相和半步模式下最高 18 RPM
            Stepper_CheckRPMSet();
            rpm_x100_speed       = motor_data.speed_ctrl.rpm_x100_set;
            int32_t rpm_to_pulse = (int32_t)(motor_data.speed_ctrl.rpm_x100_set / 100.0 * output_pulse_per_rev);
            direction            = (rpm_to_pulse > 0) ? STEPPER_CW : STEPPER_CCW;

            led_data.led_sys_effect =
                direction ? LED_EFFECT_BLUE_BLINK : LED_EFFECT_GREEN_BLINK;  // 按转动方向选择闪烁的指示灯
            led_data.led_update = 1;                                         // 标记LED状态已更新

            if (rpm_to_pulse < 0) {
                rpm_to_pulse = -rpm_to_pulse;
            }
            // 每步时间 = 1 / (rpm_to_pulse/60) * 1000000（转换为微秒）： 60 * 1000000U / rpm_to_pulse
            uint32_t us_per_step = 60 * 1000000U / rpm_to_pulse;
            if (motor_data.config.flags.driver_mode == MODE_HALF) {
                us_per_step *= 2U;  // Stepper_Run 内部会再 /2，需补偿
            }
            last_driver_mode = motor_data.config.flags.driver_mode;
            Stepper_Run(direction, us_per_step,
                        motor_data.config.flags.driver_mode);  // 速度模式持续运行
        } else if (motor_data.speed_ctrl.rpm_x100_set == 0) {
            led_data.led_sys_effect = LED_EFFECT_NONE;  // 停止时关闭 LED 效果
            led_data.led_update     = 1;                // 标记LED状态已更新

            rpm_x100_speed = 0;
            Stepper_Stop();  // 目标转速为零时停机
            motor_data.state.flags.status = STATUS_READY;
        }

    speed_ctrl_end:
        PT_YIELD(pt);  // 主动让出CPU
    }
    PT_END(pt);
}

static PT_THREAD(stepper_motor_position_control_handle(struct pt *pt))
{
    static Stepper_Dir direction     = STEPPER_CW;
    uint32_t output_pulse_per_rev    = OUTPUT_PULSE_PER_REV;
    static pid_pos_float_t angle_pid = {
        .kp    = ANGLE_PID_KP,
        .ki    = ANGLE_PID_KI,
        .kd    = ANGLE_PID_KD,
        .i_max = ANGLE_PID_I_LIMIT,
        .i_min = -ANGLE_PID_I_LIMIT,
    };
    static float rpm_cmd_filt     = 0.0f;
    static int8_t last_error_sign = 0;
    static uint32_t last_pid_p    = UINT32_MAX;
    static uint32_t last_pid_i    = UINT32_MAX;
    static uint32_t last_pid_d    = UINT32_MAX;

    PT_BEGIN(pt);
    while (1) {
        PT_TIMER_DELAY(pt, PT_MILLIS_SECOND(5));

        if (homing_state != HOMING_STATE_IDLE || motor_data.homing_enable) {
            PIDPosFloatReset(&angle_pid);
            rpm_cmd_filt    = 0.0f;
            last_error_sign = 0;
            goto angle_ctrl_end;
        }
        if (motor_data.config.flags.mode != POSITION_MODE) {
            PIDPosFloatReset(&angle_pid);
            rpm_cmd_filt    = 0.0f;
            last_error_sign = 0;
            goto angle_ctrl_end;
        }
        if (motor_data.state.flags.error_code == ERR_OVERRANGE || motor_data.state.flags.error_code == ERR_JAM) {
            PIDPosFloatReset(&angle_pid);
            rpm_cmd_filt    = 0.0f;
            last_error_sign = 0;
            goto angle_ctrl_end;
        }

        if (motor_data.position_ctrl.rpm_x100_set == 0) {
            rpm_x100_speed = 0;
            Stepper_Stop();
            motor_data.state.flags.status = STATUS_READY;
            PIDPosFloatReset(&angle_pid);
            rpm_cmd_filt    = 0.0f;
            last_error_sign = 0;
            goto angle_ctrl_end;
        }

        uint32_t pid_p = motor_data.position_pid.p_x100000;
        uint32_t pid_i = motor_data.position_pid.i_x10000000;
        uint32_t pid_d = motor_data.position_pid.d_x100000;
        if (motor_position_pid_update_pending || (pid_p != last_pid_p) || (pid_i != last_pid_i) ||
            (pid_d != last_pid_d)) {
            motor_position_pid_update_pending = 0;
            angle_pid.kp                      = (float)pid_p / POSITION_PID_P_SCALE;
            angle_pid.ki                      = (float)pid_i / POSITION_PID_I_SCALE;
            angle_pid.kd                      = (float)pid_d / POSITION_PID_D_SCALE;
            PIDPosFloatReset(&angle_pid);
            rpm_cmd_filt    = 0.0f;
            last_error_sign = 0;
            last_pid_p      = pid_p;
            last_pid_i      = pid_i;
            last_pid_d      = pid_d;
        }

        int64_t target_x100;
        int64_t current_x100;
        motor_position_get_x100_snapshot(&target_x100, &current_x100);
        if (motor_data.state.flags.error_code == ERR_OVERRANGE) {
            Stepper_Stop();
            goto angle_ctrl_end;
        }
        position_error_x100 = target_x100 - current_x100;
        if (abs_i64(position_error_x100) <= ANGLE_STOP_DEADBAND_X100) {
            rpm_x100_speed = 0;
            Stepper_Stop();
            motor_data.state.flags.status = STATUS_READY;
            led_data.led_sys_effect       = LED_EFFECT_NONE;  // 停止时关闭 LED 效果
            led_data.led_update           = 1;                // 标记LED状态已更新
            PIDPosFloatReset(&angle_pid);
            rpm_cmd_filt    = 0.0f;
            last_error_sign = 0;
            goto angle_ctrl_end;
        }

        // 确保速度设置在合理范围内，单相模式下最高 15 RPM，双相和半步模式下最高 18 RPM
        Stepper_CheckRPMSet();

        float error_deg   = (float)position_error_x100 / 100.0f;
        int8_t error_sign = (position_error_x100 > 0) ? 1 : -1;
        if (last_error_sign != 0 && error_sign != last_error_sign) {
            PIDPosFloatReset(&angle_pid);
            rpm_cmd_filt    = 0.0f;
            rpm_x100_speed  = 0;
            last_error_sign = error_sign;
        }
        float rpm_cmd = PIDPosFloatError(&angle_pid, error_deg, ANGLE_PID_DT_SEC);

        float max_rpm        = (float)motor_data.position_ctrl.rpm_x100_set / 100.0f;
        float min_rpm        = get_position_min_rpm();
        float abs_err_deg    = fabsf(error_deg);
        float band_deg       = (error_sign < 0) ? ((float)ANGLE_APPROACH_BAND_CCW_X100 / 100.0f)
                                                : ((float)ANGLE_APPROACH_BAND_CW_X100 / 100.0f);
        float approach_min   = (error_sign < 0) ? ANGLE_APPROACH_SCALE_MIN_CCW : ANGLE_APPROACH_SCALE_MIN_CW;
        float approach_scale = abs_err_deg / band_deg;
        if (approach_scale > 1.0f) {
            approach_scale = 1.0f;
        } else if (approach_scale < approach_min) {
            approach_scale = approach_min;
        }
        float max_rpm_eff = max_rpm * approach_scale;
        if (max_rpm_eff < min_rpm) {
            max_rpm_eff = min_rpm;
        }

        if (rpm_cmd > max_rpm_eff) {
            rpm_cmd = max_rpm_eff;
        } else if (rpm_cmd < -max_rpm_eff) {
            rpm_cmd = -max_rpm_eff;
        }

        rpm_cmd_filt += ANGLE_RPM_FILTER_ALPHA * (rpm_cmd - rpm_cmd_filt);

        direction     = (error_sign >= 0) ? STEPPER_CW : STEPPER_CCW;
        float abs_rpm = fabsf(rpm_cmd_filt);
        if (min_rpm < ANGLE_RPM_MIN) {
            min_rpm = ANGLE_RPM_MIN;
        }
        if (abs_rpm < min_rpm) {
            abs_rpm = min_rpm;
        }
        output_pulse_per_rev =
            (motor_data.config.flags.driver_mode == MODE_HALF) ? OUTPUT_PULSES_PER_REV_HALF : OUTPUT_PULSE_PER_REV;
        int32_t rpm_to_pulse = (int32_t)(abs_rpm * (float)output_pulse_per_rev);
        if (rpm_to_pulse <= 0) {
            rpm_x100_speed = 0;
            Stepper_Stop();
            motor_data.state.flags.status = STATUS_READY;
            led_data.led_sys_effect       = LED_EFFECT_NONE;  // 停止时关闭 LED 效果
            led_data.led_update           = 1;                // 标记LED状态已更新
            goto angle_ctrl_end;
        }
        uint32_t us_per_step = 60 * 1000000U / (uint32_t)rpm_to_pulse;
        if (motor_data.config.flags.driver_mode == MODE_HALF) {
            us_per_step *= 2U;
        }

        if (us_per_step < 1200U) {
            us_per_step = 1200U;
        }
        led_data.led_sys_effect = direction ? LED_EFFECT_BLUE_LIGHT : LED_EFFECT_GREEN_LIGHT;
        led_data.led_update     = 1;

        int32_t rpm_x100_cmd = (direction == STEPPER_CW) ? (int32_t)(abs_rpm * 100.0f) : -(int32_t)(abs_rpm * 100.0f);
        bool speed_changed   = abs_i32_to_i64(rpm_x100_speed - rpm_x100_cmd) > 50;
        bool dir_changed     = (direction != last_direction);
        bool mode_changed    = (motor_data.config.flags.driver_mode != last_driver_mode);
        bool step_changed =
            (last_us_per_step == 0) ||
            (abs_i32_to_i64((int32_t)us_per_step - (int32_t)last_us_per_step) > (int32_t)(last_us_per_step / 20));

        if (speed_changed || dir_changed || mode_changed || step_changed ||
            motor_data.state.flags.status != STATUS_RUNNING) {
            Stepper_Run(direction, (uint32_t)us_per_step, motor_data.config.flags.driver_mode);
            last_us_per_step = us_per_step;
            last_direction   = direction;
            last_driver_mode = motor_data.config.flags.driver_mode;
            rpm_x100_speed   = rpm_x100_cmd;
        }
        last_error_sign = error_sign;

    angle_ctrl_end:
        PT_YIELD(pt);  // 主动让出CPU
    }
    PT_END(pt);
}

static bool stall_motion_requested(void)
{
    if (motor_data.config.flags.mode == SPEED_MODE) {
        return motor_data.speed_ctrl.rpm_x100_set != 0;
    }
    if (motor_data.config.flags.mode == POSITION_MODE && motor_data.position_ctrl.rpm_x100_set != 0U) {
        int64_t target, current;
        motor_position_get_x100_snapshot(&target, &current);
        return abs_i64(target - current) > ANGLE_STOP_DEADBAND_X100;
    }
    return false;
}

static void update_stall_protection(void)
{
    static int64_t last_count, probe_count;
    static uint32_t sample_ms, stalled_ms, retry_ms;
    static bool tracking;
    static uint8_t stalled_mode;
    uint32_t now = HAL_GetTick();

    if (stall_phase != STALL_MONITOR) {
        if (stall_phase == STALL_LOCKED) return;
        if (!motor_data.config.flags.stall_protection || motor_data.config.flags.mode != stalled_mode ||
            !stall_motion_requested() || queue_overflow || now - stalled_ms >= STALL_LOCK_MS) {
            Stepper_Stop();
            stall_phase = STALL_LOCKED;
            return;
        }
        if (stall_phase == STALL_PROBE) {
            if (now - retry_ms < STALL_PROBE_MS) return;
            Stepper_Stop();
            if (abs_i64(Encoder_GetAbsolutePos() - probe_count) > 1) {
                release_jam();
            } else {
                retry_ms    = now;
                stall_phase = STALL_WAIT;
            }
            return;
        }
        if (now - retry_ms < STALL_RETRY_MS) return;
        probe_count = Encoder_GetAbsolutePos();
        Stepper_Dir direction;
        if (stalled_mode == SPEED_MODE) {
            direction = motor_data.speed_ctrl.rpm_x100_set > 0 ? STEPPER_CW : STEPPER_CCW;
        } else {
            int64_t target, current;
            motor_position_get_x100_snapshot(&target, &current);
            direction = target >= current ? STEPPER_CW : STEPPER_CCW;
        }
        uint32_t primask = __get_PRIMASK();
        __disable_irq();
        if (!queue_overflow && i2c_write_queue_tail == i2c_write_queue_head) {
            Stepper_Run(direction, 2000U, motor_data.config.flags.driver_mode);
            motor_data.state.flags.status = STATUS_ERROR;
            retry_ms                      = now;
            stall_phase                   = STALL_PROBE;
        }
        __set_PRIMASK(primask);
        return;
    }

    if (!motor_data.config.flags.stall_protection || motor_data.state.flags.status != STATUS_RUNNING ||
        motor_data.state.flags.error_code != ERR_NONE || homing_state != HOMING_STATE_IDLE ||
        !stall_motion_requested()) {
        tracking = false;
        return;
    }
    if (!tracking) {
        last_count = Encoder_GetAbsolutePos();
        sample_ms = stalled_ms = now;
        tracking               = true;
        return;
    }
    if (now - sample_ms < STALL_SAMPLE_MS) return;
    sample_ms     = now;
    int64_t count = Encoder_GetAbsolutePos();
    if (abs_i64(count - last_count) > 3) {
        stalled_ms = now;
    } else if (now - stalled_ms >= 1000U && motor_data.state.flags.error_code == ERR_NONE) {
        Stepper_Stop();
        motor_data.state.flags.status     = STATUS_ERROR;
        motor_data.state.flags.error_code = ERR_JAM;
        led_data.led_sys_effect           = LED_EFFECT_ERROR_BLINK;
        led_data.led_update               = 1;
        retry_ms                          = now;
        stalled_mode                      = motor_data.config.flags.mode;
        stall_phase                       = STALL_WAIT;
        tracking                          = false;
    }
    last_count = count;
}

static PT_THREAD(stepper_motor_stall_protection_handle(struct pt *pt))
{
    PT_BEGIN(pt);
    while (1) {
        update_stall_protection();
        PT_YIELD(pt);
    }
    PT_END(pt);
}

static PT_THREAD(stepper_led_control_handle(struct pt *pt))
{
    static bool is_error_state = false;
    static uint32_t effect_start_ms;
    PT_BEGIN(pt);
    while (1) {
        // 根据led_data中的设置控制LED灯的状态
        if ((led_data.led_mode == LED_SYSTEM_CONTROL) && ((motor_data.state.flags.status == STATUS_RUNNING) ||
                                                          (led_data.led_sys_effect == LED_EFFECT_ERROR_BLINK))) {
            effect_start_ms = HAL_GetTick();
            PT_WAIT_UNTIL(
                pt, led_data.led_mode != LED_SYSTEM_CONTROL || (uint32_t)(HAL_GetTick() - effect_start_ms) >= 500U);
            if (led_data.led_mode != LED_SYSTEM_CONTROL) {
                continue;  // Apply USER output now; do not finish the previous system effect.
            }
            // 系统控制模式，根据系统状态自动调整LED
            // 按电机状态选择指示灯和闪烁频率，低电平点亮
            if (led_data.led_sys_effect != LED_EFFECT_ERROR_BLINK) {
                is_error_state = false;  // 非错误效果时重置错误状态
            } else {
                is_error_state = true;  // 进入错误状态
            }
            switch (led_data.led_sys_effect) {
                case LED_EFFECT_NONE:
                    led_data.led_blue_level  = 0;
                    led_data.led_green_level = 0;
                    LL_GPIO_SetOutputPin(LED_Green_GPIO_Port, LED_Green_Pin);
                    LL_GPIO_SetOutputPin(LED_Blue_GPIO_Port, LED_Blue_Pin);
                    break;
                case LED_EFFECT_BLUE_BLINK:
                    led_data.led_blue_level  = !led_data.led_blue_level;
                    led_data.led_green_level = 0;
                    LL_GPIO_TogglePin(LED_Blue_GPIO_Port, LED_Blue_Pin);
                    LL_GPIO_SetOutputPin(LED_Green_GPIO_Port, LED_Green_Pin);
                    break;
                case LED_EFFECT_GREEN_BLINK:
                    led_data.led_green_level = !led_data.led_green_level;
                    led_data.led_blue_level  = 0;
                    LL_GPIO_TogglePin(LED_Green_GPIO_Port, LED_Green_Pin);
                    LL_GPIO_SetOutputPin(LED_Blue_GPIO_Port, LED_Blue_Pin);
                    break;
                case LED_EFFECT_BLUE_LIGHT:
                    led_data.led_blue_level  = 1;
                    led_data.led_green_level = 0;
                    LL_GPIO_ResetOutputPin(LED_Blue_GPIO_Port, LED_Blue_Pin);
                    LL_GPIO_SetOutputPin(LED_Green_GPIO_Port, LED_Green_Pin);
                    break;
                case LED_EFFECT_GREEN_LIGHT:
                    led_data.led_green_level = 1;
                    led_data.led_blue_level  = 0;
                    LL_GPIO_ResetOutputPin(LED_Green_GPIO_Port, LED_Green_Pin);
                    LL_GPIO_SetOutputPin(LED_Blue_GPIO_Port, LED_Blue_Pin);
                    break;
                case LED_EFFECT_ERROR_BLINK:
                    if (is_error_state) {
                        led_data.led_blue_level  = 1;
                        led_data.led_green_level = 1;
                    }
                    LL_GPIO_TogglePin(LED_Blue_GPIO_Port, LED_Blue_Pin);
                    LL_GPIO_TogglePin(LED_Green_GPIO_Port, LED_Green_Pin);
                    break;
                default:
                    break;
            }
        } else if ((led_data.led_mode == LED_SYSTEM_CONTROL) && (motor_data.state.flags.status != STATUS_RUNNING)) {
            if (led_data.led_sys_effect == LED_EFFECT_NONE) {
                led_data.led_blue_level  = 0;
                led_data.led_green_level = 0;
                LL_GPIO_SetOutputPin(LED_Green_GPIO_Port, LED_Green_Pin);
                LL_GPIO_SetOutputPin(LED_Blue_GPIO_Port, LED_Blue_Pin);
            }
        } else if (led_data.led_mode == LED_USER_CONTROL) {
            // 用户自定义控制模式，根据led_data中的用户设置调整LED
            if (led_data.led_update) {
                led_data.led_update = 0;  // 清除更新标志
                if (led_data.led_green_level > 0) {
                    LL_GPIO_ResetOutputPin(LED_Green_GPIO_Port, LED_Green_Pin);
                } else {
                    LL_GPIO_SetOutputPin(LED_Green_GPIO_Port, LED_Green_Pin);
                }
                if (led_data.led_blue_level > 0) {
                    LL_GPIO_ResetOutputPin(LED_Blue_GPIO_Port, LED_Blue_Pin);
                } else {
                    LL_GPIO_SetOutputPin(LED_Blue_GPIO_Port, LED_Blue_Pin);
                }
            }
        }

        PT_YIELD(pt);  // 主动让出CPU
    }
    PT_END(pt);
}

static uint8_t i2c_idle_sleep_bus_is_idle(void)
{
    return LL_GPIO_IsInputPinSet(GPIOB, LL_GPIO_PIN_6) && LL_GPIO_IsInputPinSet(GPIOB, LL_GPIO_PIN_7);
}

static uint8_t i2c_idle_sleep_conditions_met(void)
{
    if ((FLASH->OPTR & FLASH_OPTR_IWDG_STOP) != 0U) {
        return 0;
    }
    if (i2c_slave_state != I2C_SLAVE_STATE_IDLE || ubReceiveIndex != 0U) {
        return 0;
    }
    if (queue_overflow || i2c_write_queue_tail != i2c_write_queue_head) {
        return 0;
    }
    if (g_events.flash_config_update || g_events.i2c_addr_config_update || g_events.jump_to_bootloader ||
        g_events.motor_mode_update || g_events.calibration_mode_update || g_events.save_current_angle ||
        g_events.position_pid_update || g_events.encoder_value_update) {
        return 0;
    }
    if (motor_data.state.flags.status != STATUS_READY || motor_data.state.flags.error_code != ERR_NONE ||
        Stepper_IsBusy() != STATUS_READY) {
        return 0;
    }
    if (homing_state != HOMING_STATE_IDLE || motor_data.homing_enable != 0U ||
        motor_startup_calibration_pending != 0U) {
        return 0;
    }
    if (motor_data.config.flags.mode == SPEED_MODE && motor_data.speed_ctrl.rpm_x100_set != 0) {
        return 0;
    }
    if (motor_data.config.flags.mode == POSITION_MODE && motor_data.position_ctrl.rpm_x100_set != 0U) {
        int64_t target_x100;
        int64_t current_x100;

        motor_position_get_x100_snapshot(&target_x100, &current_x100);
        if (abs_i64(target_x100 - current_x100) > ANGLE_STOP_DEADBAND_X100) {
            return 0;
        }
    }
    return i2c_idle_sleep_bus_is_idle();
}

static PT_THREAD(i2c_idle_sleep_handle(struct pt *pt))
{
    PT_BEGIN(pt);
    while (1) {
        PT_TIMER_DELAY(pt, PT_MILLIS_SECOND(20));

        if (i2c_idle_sleep_timeout_s != 0U) {
            if (!i2c_idle_sleep_conditions_met()) {
                i2c_idle_since_ms = HAL_GetTick();
            } else if ((HAL_GetTick() - i2c_idle_since_ms) >= ((uint32_t)i2c_idle_sleep_timeout_s * 1000U)) {
                Stepper_Stop();
                i2c_idle_sleep_enter();
                i2c_idle_since_ms = HAL_GetTick();
            }
        }

        PT_YIELD(pt);
    }
    PT_END(pt);
}

PT_THREAD(main_scheduler(struct pt *pt))
{
    PT_BEGIN(pt);
    while (1) {
        // 按优先级顺序调度
        (void)PT_SCHEDULE(stm_feed_wdt_handle(&stm_feed_wdt_handle_pt));
        (void)PT_SCHEDULE(i2c_write_command_handle(&i2c_write_command_handle_pt));
        (void)PT_SCHEDULE(jump_to_bootloader_setter(&jump_to_bootloader_setter_pt));
        (void)PT_SCHEDULE(i2c_addr_config_setter(&i2c_addr_config_setter_pt));
        (void)PT_SCHEDULE(flash_config_setter(&flash_config_setter_pt));
        (void)PT_SCHEDULE(protocol_event_handle(&protocol_event_handle_pt));
        (void)PT_SCHEDULE(i2c_slave_timeout_handle(&i2c_slave_timeout_handle_pt));
        (void)PT_SCHEDULE(motor_data_update_handle(&stepper_motor_data_update_pt));
        (void)PT_SCHEDULE(stepper_motor_control_handle(&stepper_motor_control_pt));
        (void)PT_SCHEDULE(stepper_motor_homing_handle(&stepper_motor_homing_pt));
        (void)PT_SCHEDULE(stepper_motor_speed_control_handle(&stepper_motor_speed_control_pt));
        (void)PT_SCHEDULE(stepper_motor_position_control_handle(&stepper_motor_position_control_pt));
        (void)PT_SCHEDULE(stepper_motor_stall_protection_handle(&stepper_motor_stall_protection_pt));
        (void)PT_SCHEDULE(stepper_led_control_handle(&stepper_led_control_pt));
        (void)PT_SCHEDULE(i2c_idle_sleep_handle(&i2c_idle_sleep_pt));
    }
    PT_END(pt);
}
