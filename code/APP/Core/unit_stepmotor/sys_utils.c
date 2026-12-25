#include "sys_utils.h"
#include "stepper.h"
#include "flash.h"

volatile led_data_t led_data                       = {0};
volatile motor_data_t motor_data                   = {0};
volatile pid_pos_t pid_angle[4]                    = {0};
volatile uint8_t motor_startup_calibration_pending = 0;
volatile uint8_t motor_position_pid_update_pending = 0;

uint8_t motor_id        = 1;
uint8_t pos_pid_index   = 0;
uint32_t pos_pid_int[3] = {
    POSITION_PID_P_DEFAULT_X100000,
    POSITION_PID_I_DEFAULT_X10000000,
    POSITION_PID_D_DEFAULT_X100000,
};
float pos_pid_float[3] = {
    (float)POSITION_PID_P_DEFAULT_X100000 / POSITION_PID_P_SCALE,
    (float)POSITION_PID_I_DEFAULT_X10000000 / POSITION_PID_I_SCALE,
    (float)POSITION_PID_D_DEFAULT_X100000 / POSITION_PID_D_SCALE,
};

uint32_t pos_pid_low_int[3]  = {1500000, 30, 40000000};
float pos_pid_low_float[3]   = {15.0f, 0.000003f, 400.0f};
uint32_t pos_pid_mid_int[3]  = {1500000, 1, 400000000};
float pos_pid_mid_float[3]   = {15.0f, 0.0000001f, 4000.0f};
uint32_t pos_pid_high_int[3] = {1500000, 1, 800000000};
float pos_pid_high_float[3]  = {15.0f, 0.0000001f, 8000.0f};

static int32_t clamp_legacy_position_x100(int64_t position_x100)
{
    if (position_x100 > POSITION_LEGACY_X100_MAX) return (int32_t)POSITION_LEGACY_X100_MAX;
    if (position_x100 < POSITION_LEGACY_X100_MIN) return (int32_t)POSITION_LEGACY_X100_MIN;
    return (int32_t)position_x100;
}

static int64_t clamp_total_position_x100(int64_t position_x100)
{
    if (position_x100 > POSITION_TOTAL_X100_MAX) return POSITION_TOTAL_X100_MAX;
    if (position_x100 < POSITION_TOTAL_X100_MIN) return POSITION_TOTAL_X100_MIN;
    return position_x100;
}

static int64_t compose_position_x100(int32_t turn, uint16_t angle_x100)
{
    return ((int64_t)turn * POSITION_ANGLE_X100_PER_TURN) + (int64_t)angle_x100;
}

static void split_position_x100(int64_t position_x100, int32_t *turn, uint16_t *angle_x100)
{
    int64_t turn_temp  = position_x100 / POSITION_ANGLE_X100_PER_TURN;
    int64_t angle_temp = position_x100 % POSITION_ANGLE_X100_PER_TURN;

    if (angle_temp < 0) {
        angle_temp += POSITION_ANGLE_X100_PER_TURN;
        turn_temp--;
    }

    *turn       = (int32_t)turn_temp;
    *angle_x100 = (uint16_t)angle_temp;
}

static void store_position_set_x100(int64_t position_x100)
{
    int32_t turn;
    uint16_t angle_x100;
    uint32_t primask;

    position_x100 = clamp_total_position_x100(position_x100);
    split_position_x100(position_x100, &turn, &angle_x100);

    primask = __get_PRIMASK();
    __disable_irq();
    motor_data.position_ctrl.position_x100_set = clamp_legacy_position_x100(position_x100);
    motor_data.position_ctrl.turn_set          = turn;
    motor_data.position_ctrl.angle_x100_set    = angle_x100;
    __set_PRIMASK(primask);
}

void motor_position_set_from_x100(int32_t position_x100)
{
    store_position_set_x100((int64_t)clamp_legacy_position_x100(position_x100));
}

void motor_position_set_from_turn_angle(int32_t turn, uint16_t angle_x100)
{
    if (angle_x100 > POSITION_ANGLE_X100_PER_TURN) {
        angle_x100 = (uint16_t)POSITION_ANGLE_X100_PER_TURN;
    }
    store_position_set_x100(compose_position_x100(turn, angle_x100));
}

void motor_position_update_current_x100(int64_t position_x100)
{
    int32_t turn;
    uint16_t angle_x100;
    uint32_t primask;

    position_x100 = clamp_total_position_x100(position_x100);
    split_position_x100(position_x100, &turn, &angle_x100);

    primask = __get_PRIMASK();
    __disable_irq();
    motor_data.position_ctrl.position_x100_get = clamp_legacy_position_x100(position_x100);
    motor_data.position_ctrl.turn_get          = turn;
    motor_data.position_ctrl.angle_x100_get    = angle_x100;
    __set_PRIMASK(primask);
}

void motor_position_get_x100_snapshot(int64_t *target_x100, int64_t *current_x100)
{
    int32_t turn_set;
    int32_t turn_get;
    uint16_t angle_set;
    uint16_t angle_get;
    uint32_t primask = __get_PRIMASK();

    __disable_irq();
    turn_set  = motor_data.position_ctrl.turn_set;
    turn_get  = motor_data.position_ctrl.turn_get;
    angle_set = motor_data.position_ctrl.angle_x100_set;
    angle_get = motor_data.position_ctrl.angle_x100_get;
    __set_PRIMASK(primask);

    if (target_x100 != NULL) {
        *target_x100 = compose_position_x100(turn_set, angle_set);
    }
    if (current_x100 != NULL) {
        *current_x100 = compose_position_x100(turn_get, angle_get);
    }
}

void init_motor(void)
{
    motor_data.motor_id                      = motor_id;
    motor_data.config.flags.mode             = SPEED_MODE;
    motor_data.config.flags.driver_mode      = MODE_2PHASE;
    motor_data.config.flags.calibration_mode = MOTOR_CALIBRATION_RELATIVE;
    motor_data.config.flags.stall_protection = 0;
    motor_data.config.flags.rsvd             = 0;
    motor_data.homing_enable                 = 0;
    motor_data.homing_finished               = 0;
    motor_startup_calibration_pending        = 0;

    motor_data.state.flags.status     = STATUS_READY;
    motor_data.state.flags.error_code = ERR_NONE;
    motor_data.state.flags.rsvd       = 0;

    // motor_data.rotate_count  = 0;
    motor_data.encoder_count = 0;

    motor_data.speed_ctrl.rpm_x100_set = 0;
    motor_data.speed_ctrl.rpm_x100_get = 0;

    motor_position_set_from_x100(0);
    motor_position_update_current_x100(0);
    motor_data.position_ctrl.rpm_x100_set = 0;
    motor_data.position_ctrl.rpm_x100_get = 0;
    motor_data.saved_angle_x100           = 0;

    motor_data.position_pid.p_x100000   = pos_pid_int[0];
    motor_data.position_pid.i_x10000000 = pos_pid_int[1];
    motor_data.position_pid.d_x100000   = pos_pid_int[2];
}

void motor_startup_calibration_request(void)
{
    if ((motor_data.config.flags.mode == ENCODER_MODE) ||
        (motor_data.config.flags.calibration_mode == MOTOR_CALIBRATION_RELATIVE)) {
        motor_startup_calibration_pending = 0;
        return;
    }

    motor_startup_calibration_pending = 1;
    motor_data.homing_enable          = 1;
    motor_data.homing_finished        = 0;
}

void protocol_apply_motor_mode(void)
{
    if (motor_data.config.flags.mode == ENCODER_MODE) {
        Stepper_Stop();
        motor_data.state.flags.status = (motor_data.state.flags.error_code == ERR_NONE) ? STATUS_READY : STATUS_ERROR;
        motor_data.homing_enable      = 0;
        motor_startup_calibration_pending = 0;
    }
}

void motor_ctrl_data_reset(void)
{
    // motor_data.rotate_count  = 0;
    motor_data.encoder_count = 0;

    motor_data.speed_ctrl.rpm_x100_set = 0;
    motor_data.speed_ctrl.rpm_x100_get = 0;

    motor_position_set_from_x100(0);
    motor_position_update_current_x100(0);
    motor_data.position_ctrl.rpm_x100_set = 0;
    motor_data.position_ctrl.rpm_x100_get = 0;

    motor_data.state.flags.status = STATUS_READY;
}

void protocol_save_current_angle_to_flash(void)
{
    flash_saved_angle_write_back();
}

void protocol_apply_calibration_mode(void)
{
    if (motor_data.config.flags.calibration_mode == MOTOR_CALIBRATION_RELATIVE) {
        motor_startup_calibration_pending = 0;
    }
}

void protocol_apply_position_pid(void)
{
    motor_position_pid_update_pending = 1;
}

void protocol_apply_encoder_value(void)
{
    Encoder_Reset();
}
