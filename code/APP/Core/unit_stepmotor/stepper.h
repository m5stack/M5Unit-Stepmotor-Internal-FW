#ifndef STEPPER_TIM_H
#define STEPPER_TIM_H

#include "main.h"
#include "sys_utils.h"
#include <stdint.h>

/* ================================================================
 * 配置参数
 * ================================================================ */
/*电机单圈参数*/
#define STEP_ANGLE 11.25f  // 步进电机全步模式步距角（4拍）单位：度
// #define STEP_ANGLE         5.625f                          // 步进电机全步模式步距角（4拍）单位：度
#define STEP_PULSE_PER_REV ((float)(360.0f / STEP_ANGLE))  // 步进电机全步模式一圈所需脉冲数（32）

#define MICRO_STEP_HALF         2                                       // 半步细分器细分数
#define STEP_PULSE_PER_REV_HALF (STEP_PULSE_PER_REV * MICRO_STEP_HALF)  // 半步细分后步进电机一圈所需脉冲数

#define PULSES_PER_REV 200  // 编码器每圈脉冲数（线数 × 4倍频）

#define PULSE_RATIO ((float)(STEP_PULSE_PER_REV / PULSES_PER_REV))  // 步进电机单圈脉冲数与编码器单圈脉冲的比值
#define PULSE_RATIO_HALF \
    ((float)(STEP_PULSE_PER_REV_HALF / PULSES_PER_REV))  // 步进电机单圈脉冲数与编码器单圈脉冲的比值(半步模式)

#define REDUCTION_RATIO 64  // 减速比（28BYJ-48 的减速比为 64）

#define OUTPUT_PULSE_PER_REV (STEP_PULSE_PER_REV * REDUCTION_RATIO)  // 减速后步进电机一圈所需脉冲数

#define OUTPUT_PULSES_PER_REV_HALF \
    (STEP_PULSE_PER_REV_HALF * REDUCTION_RATIO)  // 减速后步进电机一圈所需脉冲数（半步模式）

#define ENCODER_ARR   65535  // TIM1 的 ARR 值
#define Z_VALID_RANGE 10     // Z脉冲校验容差（脉冲数）

#define SAMPLE_MS         300  // 转速计算采样间隔（毫秒），可调整
#define STALL_PROTECT_CNT (6)  // 堵转保护计数阈值（对应5秒）

#define RANGE_RPM_X100_MAX_2PHASE_HALF 1800  // 双相和半步模式最高转速（RPM×100），对应18 RPM
#define RANGE_RPM_X100_MIN_2PHASE_HALF 400   // 双相和半步模式最低转速（RPM×100），对应4 RPM
#define RANGE_RPM_X100_MAX_1PHASE      1500  // 单相最高转速（RPM×100），对应15 RPM
#define RANGE_RPM_X100_MIN_1PHASE      400   // 单相最低转速（RPM×100），对应4 RPM

// /* ================================================================
//  * 校准状态
//  * ================================================================ */
// typedef enum {
//     ENCODER_NOT_CALIBRATED = 0,  // 未校准，等待第一次Z脉冲
//     ENCODER_CALIBRATED     = 1,  // 已校准，正常工作
// } Encoder_CalibState;

/* ----------------------------------------------------------------
 * 方向
 * ---------------------------------------------------------------- */
typedef enum {
    STEPPER_CW  = 0, /* 顺时针 */
    STEPPER_CCW = 1  /* 逆时针 */
} Stepper_Dir;

/* ----------------------------------------------------------------
 * 电机模式
 * ---------------------------------------------------------------- */
typedef enum {
    SPEED_MODE    = 1,
    POSITION_MODE = 2,
    ENCODER_MODE  = 3,
    // ABSOLUTE_SPEED_MODE = 0,  // 绝对速度模式(电机上电后自动回零，通过速度控制转动)
    // ABSOLUTE_POS_MODE   = 1,  // 绝对位置模式(电机上电后自动回零，并可选择是否回到上次断电前的位置)
    // RELATIVE_POS_MODE   = 2,  // 相对位置模式(电机上电位置即零点)
    // ENCODER_MODE        = 3   // 编码器模式
} Stepper_Driver_Mode;

/* ----------------------------------------------------------------
 * 上电校准模式
 * ---------------------------------------------------------------- */
typedef enum {
    MOTOR_CALIBRATION_RELATIVE = 0,
    MOTOR_CALIBRATION_ABSOLUTE = 1,
    MOTOR_CALIBRATION_MEMORY   = 2
} Motor_Calibration_Mode;

/* ----------------------------------------------------------------
 * 励磁模式
 * ---------------------------------------------------------------- */
typedef enum {
    MODE_1PHASE = 0, /* 单相励磁 4拍（低力矩，省电） */
    MODE_2PHASE = 1, /* 双相励磁 4拍（高力矩，推荐使用） */
    MODE_HALF   = 2  /* 半步     8拍（高精度，平稳） */
} Stepper_Mode;

/* ----------------------------------------------------------------
 * 电机状态
 * ---------------------------------------------------------------- */
typedef enum {
    STATUS_READY   = 0,  // 就绪
    STATUS_RUNNING = 1,  // 运行中
    STATUS_HOMING  = 2,  // 回零中
    STATUS_ERROR   = 3   // 错误
} Stepper_Status;

/* ----------------------------------------------------------------
 * 电机错误码
 * ---------------------------------------------------------------- */
typedef enum {
    ERR_NONE      = 0,  // 正常
    ERR_JAM       = 1,  // 堵转
    ERR_OVERRANGE = 2   // 超范围   (统计的圈数超范围)
} Stepper_ErrorCode;

/* ----------------------------------------------------------------
 * 运动完成回调（在中断中被调用，保持简短）
 * ---------------------------------------------------------------- */
typedef void (*Stepper_DoneCallback)(void);

/* ----------------------------------------------------------------
 * 公开接口
 * ---------------------------------------------------------------- */

/**
 * @brief 初始化（须在 MX_TIM2_Init() 之后调用）
 */
void Stepper_Init(void);

/**
 * @brief 注册运动完成回调
 */
void Stepper_RegisterDoneCallback(Stepper_DoneCallback cb);

/**
 * @brief 非阻塞启动运动
 * @param steps     相位步数
 * @param dir       STEPPER_CW / STEPPER_CCW
 * @param speed_us  每步时间间隔（微秒），28BYJ-48 建议 ≥ 1000
 * @param mode      励磁模式
 */
void Stepper_Move(uint32_t steps, Stepper_Dir dir, uint32_t speed_us, Stepper_Mode mode);

void Stepper_Run(Stepper_Dir dir, uint32_t speed_us, Stepper_Mode mode);
void Stepper_Homing(void);
uint8_t Stepper_HomingIndexSeen(void);
uint8_t Stepper_HomingTravelExhausted(void);

/**
 * @brief 运动中途动态修改转速（立即生效）
 * @param speed_us  新的每步间隔（微秒）
 */
void Stepper_SetSpeed(uint32_t speed_us);

/**
 * @brief 立即停止，所有相断电
 */
void Stepper_Stop(void);

/**
 * @brief 查询忙状态
 * @return 1=运动中  0=空闲
 */
uint8_t Stepper_IsBusy(void);

/**
 * @brief  Z 通道脉冲处理函数，在 EXTI 中断里调用
 * @note   自动判断正反转，更新圈数和绝对位置
 */
void Encoder_Z_Handler(void);

/**
 * @brief  获取当前绝对位置（单位：脉冲数）
 * @return 带符号的绝对脉冲数
 */
int64_t Encoder_GetAbsolutePos(void);

/**
 * @brief  获取当前角度
 * @return 角度值（单位：度，可超过360°）
 */
float Encoder_GetAngle(void);

/**
 * @brief  获取当前圈数
 * @return 带符号圈数（正转为正，反转为负）
 */
int32_t Encoder_GetRevolution(void);

/**
 * @brief  获取当前 CNT 原始值
 * @return TIM1 CNT 寄存器值（0 ~ 65535）
 */
uint32_t Encoder_GetRawCount(void);

/**
 * @brief  获取当前转动方向
 * @return  1 = 正转(UP)   0 = 反转(DOWN)
 */
uint8_t Encoder_GetDirection(void);

/**
 * @brief  清零所有计数（回到原点）
 */
void Encoder_Reset(void);

float Encoder_CalcRPM(void);

/**
 * @brief  更新电机数据结构（角度、转速、圈数、编码器计数）
 * @note   需要周期性调用
 */
void update_motor_data(void);

/**
 * @brief  检查并约束速度设置在合理范围内
 */
void Stepper_CheckRPMSet(void);

#endif /* STEPPER_TIM_H */
