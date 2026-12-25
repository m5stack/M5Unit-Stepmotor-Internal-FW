#ifndef __SYS_UTILS_H__
#define __SYS_UTILS_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include "pid.h"

#define POSITION_PID_P_DEFAULT_X100000   40000U
#define POSITION_PID_I_DEFAULT_X10000000 0U
#define POSITION_PID_D_DEFAULT_X100000   2000U
#define POSITION_PID_P_SCALE             100000.0f
#define POSITION_PID_I_SCALE             10000000.0f
#define POSITION_PID_D_SCALE             100000.0f
#define POSITION_LEGACY_X100_MAX         2100000000LL
#define POSITION_LEGACY_X100_MIN         -2100000000LL
#define POSITION_ANGLE_X100_PER_TURN     36000LL
#define POSITION_TOTAL_X100_MAX \
    (((int64_t)INT32_MAX * POSITION_ANGLE_X100_PER_TURN) + (POSITION_ANGLE_X100_PER_TURN - 1LL))
#define POSITION_TOTAL_X100_MIN ((int64_t)INT32_MIN * POSITION_ANGLE_X100_PER_TURN)

typedef enum { LED_SYSTEM_CONTROL = 0, LED_USER_CONTROL = 1 } LED_Mode;
typedef enum { LED_OFF = 0, LED_ON = 1 } LED_State;

typedef enum {
    LED_EFFECT_NONE        = 0,
    LED_EFFECT_BLUE_BLINK  = 1,
    LED_EFFECT_GREEN_BLINK = 2,
    LED_EFFECT_BLUE_LIGHT  = 3,
    LED_EFFECT_GREEN_LIGHT = 4,
    LED_EFFECT_ERROR_BLINK = 5
} LED_SysEffect;

typedef struct {
    uint8_t led_mode;
    uint8_t led_sys_effect;
    uint8_t led_update;
    uint8_t led_green_level;
    uint8_t led_blue_level;
    uint8_t led_state_hold;
} led_data_t;

typedef struct __attribute__((packed)) {
    // int32_t rotate_count;
    int32_t encoder_count;

    struct {
        int32_t position_x100_set;  // Legacy saturated register view
        int32_t position_x100_get;  // Legacy saturated register view
        int32_t turn_set;
        int32_t turn_get;
        uint16_t angle_x100_set;
        uint16_t angle_x100_get;
        uint16_t rpm_x100_set;
        int16_t rpm_x100_get;
    } position_ctrl;

    uint16_t saved_angle_x100;

    struct {
        int16_t rpm_x100_set;
        int16_t rpm_x100_get;
    } speed_ctrl;

    struct {
        uint32_t p_x100000;
        uint32_t i_x10000000;
        uint32_t d_x100000;
    } position_pid;

    uint8_t motor_id;
    union {
        struct {
            uint8_t mode : 2;
            uint8_t driver_mode : 2;
            uint8_t calibration_mode : 2;
            uint8_t stall_protection : 1;
            uint8_t rsvd : 1;
        } flags;
        uint8_t value;
    } config;

    union {
        struct {
            uint8_t status : 3;
            uint8_t error_code : 2;
            uint8_t rsvd : 3;
        } flags;
        uint8_t value;
    } state;

    uint8_t homing_enable;
    uint8_t homing_finished;
    uint8_t rsvd;
} motor_data_t;

extern volatile led_data_t led_data;
extern volatile motor_data_t motor_data;
extern volatile uint8_t motor_startup_calibration_pending;
extern volatile uint8_t motor_position_pid_update_pending;
extern uint8_t motor_id;

void init_motor(void);
void motor_ctrl_data_reset(void);
void motor_startup_calibration_request(void);
void protocol_apply_motor_mode(void);
void motor_position_set_from_x100(int32_t position_x100);
void motor_position_set_from_turn_angle(int32_t turn, uint16_t angle_x100);
void motor_position_update_current_x100(int64_t position_x100);
void motor_position_get_x100_snapshot(int64_t *target_x100, int64_t *current_x100);
void protocol_save_current_angle_to_flash(void);
void protocol_apply_calibration_mode(void);
void protocol_apply_position_pid(void);
void protocol_apply_encoder_value(void);

#ifdef __cplusplus
}
#endif

#endif
