#include "stepper.h"
#include "tim.h" /* htim2: CubeMX 生成 */
#include "stm32g0xx_ll_tim.h"

/* ================================================================
 * 相序表
 * bit0=A(CH1)  bit1=B(CH2)  bit2=C(CH3)  bit3=D(CH4)
 * ================================================================ */

/* 单相励磁，4 步 */
static const uint8_t TABLE_1PHASE_CCW[4] = {
    0b0001, /* A   */
    0b0010, /* B   */
    0b0100, /* C   */
    0b1000  /* D   */
};

/* 单相励磁，反向 */
static const uint8_t TABLE_1PHASE_CW[4] = {0b0001, 0b1000, 0b0100, 0b0010};

static const uint8_t TABLE_2PHASE_CCW[4] = {
    0b0011, /* AB  */
    0b0110, /* BC  */
    0b1100, /* CD  */
    0b1001  /* DA  */
};

/* 双相励磁，反向 */
static const uint8_t TABLE_2PHASE_CW[4] = {0b0011, 0b1001, 0b1100, 0b0110};

static const uint8_t TABLE_HALF_CCW[8] = {
    0b0001, /* A   */
    0b0011, /* AB  */
    0b0010, /* B   */
    0b0110, /* BC  */
    0b0100, /* C   */
    0b1100, /* CD  */
    0b1000, /* D   */
    0b1001  /* DA  */
};

/* ================================================================
 * 私有状态（全部 volatile，因为在 ISR 中访问）
 * ================================================================ */
static const uint8_t TABLE_HALF_CW[8] = {0b0001, 0b1001, 0b1000, 0b1100, 0b0100, 0b0110, 0b0010, 0b0011};

static volatile uint32_t s_steps_rem        = 0;
static volatile int8_t s_index              = 0;
static volatile Stepper_Dir s_dir           = STEPPER_CW;
static const uint8_t *s_table               = TABLE_2PHASE_CW;
static volatile uint8_t s_table_size        = 4;
static Stepper_DoneCallback s_done_cb       = NULL;
static volatile uint8_t s_last_phase        = 0;
static volatile uint8_t s_encoder_rpm_reset = 0;

static volatile int32_t s_revolution_Z            = 0;  // 经过Z轴统计的圈数（带方向）
static volatile int32_t s_revolution              = 0;  // 实际的圈数（带方向）
static volatile int64_t s_absolute_pos            = 0;  // 绝对位置（脉冲数）
static volatile int32_t s_encoder_last_raw        = 0;
static volatile uint8_t s_encoder_abs_initialized = 0;

// static volatile Encoder_CalibState s_calib_state = ENCODER_NOT_CALIBRATED;
/* Z 通道基准值（第一次Z脉冲时记录的CNT偏移量）*/
static volatile int32_t s_z_reference   = 0;
static volatile uint8_t s_z_valid_count = 0;  // Z脉冲有效次数（调试用）
static volatile uint8_t s_z_noise_count = 0;  // Z脉冲噪声次数（调试用）

extern TIM_HandleTypeDef htim2; /* CubeMX 生成 */

/* TIM2 forced output: CH1/CH2 (CCMR1) drive A/B; CH3/CH4 (CCMR2) drive C/D.
 * OCxM = 101 forces active and 100 forces inactive, independent of the counter. */
#define OCM_FORCED_ACTIVE   5U /* 0b101 */
#define OCM_FORCED_INACTIVE 4U /* 0b100 */

static void stepper_output_tim2(uint8_t phase)
{
    uint32_t ccmr1 = TIM2->CCMR1;
    uint32_t ccmr2 = TIM2->CCMR2;

    /* Clear the output compare mode bits. */
    ccmr1 &= ~(TIM_CCMR1_OC1M_Msk | TIM_CCMR1_OC2M_Msk);
    ccmr2 &= ~(TIM_CCMR2_OC3M_Msk | TIM_CCMR2_OC4M_Msk);

    /* ---- 写入强制输出模式 ---- */
    /* CH1: A (bit 0), CCMR1[6:4] */
    ccmr1 |= ((phase & 0x01U) ? OCM_FORCED_ACTIVE : OCM_FORCED_INACTIVE) << TIM_CCMR1_OC1M_Pos;

    /* CH2: B (bit 1), CCMR1[14:12] */
    ccmr1 |= ((phase & 0x02U) ? OCM_FORCED_ACTIVE : OCM_FORCED_INACTIVE) << TIM_CCMR1_OC2M_Pos;

    /* CH3: C (bit 2), CCMR2[6:4] */
    ccmr2 |= ((phase & 0x04U) ? OCM_FORCED_ACTIVE : OCM_FORCED_INACTIVE) << TIM_CCMR2_OC3M_Pos;

    /* CH4: D (bit 3), CCMR2[14:12] */
    ccmr2 |= ((phase & 0x08U) ? OCM_FORCED_ACTIVE : OCM_FORCED_INACTIVE) << TIM_CCMR2_OC4M_Pos;

    /* 分别写入两个 32 位寄存器 */
    TIM2->CCMR1 = ccmr1;
    TIM2->CCMR2 = ccmr2;

    if (phase != 0U) {
        s_last_phase = phase;
    }
}

/* ================================================================
 * 私有：推进相位索引
 * ================================================================ */
static inline void advance_index(void)
{
    if (++s_index >= (int8_t)s_table_size) s_index = 0;
}

static void align_index_to_last_phase(void)
{
    if (s_last_phase == 0U) {
        if (s_index >= (int8_t)s_table_size) s_index = 0;
        return;
    }

    for (uint8_t i = 0; i < s_table_size; i++) {
        if (s_table[i] == s_last_phase) {
            s_index = (int8_t)((i + 1U) % s_table_size);
            return;
        }
    }

    s_index = 0;
}

static void select_phase_table(Stepper_Mode mode, Stepper_Dir dir)
{
    /* ================================================================
     * 方向约定修正（硬件实测）
     *
     * 按当前驱动板相序（PA0~PA3 -> A/B/C/D）+ 电机线序（1=V,2=A,3=B,
     * 4=C,5=D）输出时，相序表的实际转向与表名相反：直接输出
     * TABLE_*_CW 时输出轴是逆时针。故在此统一翻转一次，让 STEPPER_CW
     * 真正对应“从输出轴方向看顺时针”，与协议 0x20 / 0x30 的符号一致。
     *
     * 注意：编码器侧（encoder_update_absolute_pos / Encoder_CalcRPM）
     * 的取反本来就是对的，不要跟着一起翻 —— 实测 0xF2 版本两者同时
     * 翻转后，轴的方向对了但 0x30 回读变成负值。
     * ================================================================ */
    dir = (dir == STEPPER_CW) ? STEPPER_CCW : STEPPER_CW;

    switch (mode) {
        case MODE_1PHASE:
            s_table      = (dir == STEPPER_CCW) ? TABLE_1PHASE_CCW : TABLE_1PHASE_CW;
            s_table_size = 4U;
            break;
        case MODE_2PHASE:
            s_table      = (dir == STEPPER_CCW) ? TABLE_2PHASE_CCW : TABLE_2PHASE_CW;
            s_table_size = 4U;
            break;
        case MODE_HALF:
            s_table      = (dir == STEPPER_CCW) ? TABLE_HALF_CCW : TABLE_HALF_CW;
            s_table_size = 8U;
            break;
        default:
            s_table      = TABLE_2PHASE_CW;
            s_table_size = 4U;
            break;
    }
    align_index_to_last_phase();
}
static int64_t encoder_update_absolute_pos(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();

    int32_t raw_cnt = (int32_t)(uint16_t)TIM1->CNT;

    if (s_encoder_abs_initialized == 0U) {
        s_encoder_last_raw        = raw_cnt;
        s_encoder_abs_initialized = 1U;
    } else {
        int32_t diff = raw_cnt - s_encoder_last_raw;

        if (diff > 32767) {
            diff -= 65536;
        } else if (diff < -32767) {
            diff += 65536;
        }

        /* 编码器 A/B 相安装方向使“物理顺时针”时 TIM1 递减，故此处取反，
           使“顺时针 -> 位置增大”。这一处与 select_phase_table() 的相序表
           翻转是配套的，不要跟着一起翻，否则速度回读符号会反。 */
        s_absolute_pos -= (int64_t)diff;
        s_encoder_last_raw = raw_cnt;
    }

    int64_t abs_pos = s_absolute_pos;

    __set_PRIMASK(primask);

    return abs_pos;
}

/* ================================================================
 * Stepper_Init
 * ================================================================ */
void Stepper_Init(void)
{
    /* 停止定时器 */
    __HAL_TIM_DISABLE_IT(&htim2, TIM_IT_UPDATE);
    __HAL_TIM_DISABLE(&htim2);

    /* 复位状态 */
    s_index                       = 0;
    s_steps_rem                   = 0;
    s_dir                         = STEPPER_CW;
    s_table                       = TABLE_2PHASE_CW;
    s_table_size                  = 4;
    s_done_cb                     = NULL;
    s_last_phase                  = 0;
    motor_data.state.flags.status = STATUS_READY; /* Ready */

    s_revolution              = 0;
    s_revolution_Z            = 0;
    s_absolute_pos            = 0;
    s_encoder_last_raw        = (int32_t)(uint16_t)TIM1->CNT;
    s_encoder_abs_initialized = 1U;
    s_encoder_rpm_reset       = 1;
    s_z_valid_count           = 0;
    s_z_noise_count           = 0;

    // s_calib_state = ENCODER_NOT_CALIBRATED;
    s_z_reference = 0;

    /* 确保 CH1~CH4 输出使能，极性为高电平有效 */
    TIM2->CCER |= (TIM_CCER_CC1E | TIM_CCER_CC2E | TIM_CCER_CC3E | TIM_CCER_CC4E);
    TIM2->CCER &= ~(TIM_CCER_CC1P | TIM_CCER_CC2P | TIM_CCER_CC3P | TIM_CCER_CC4P);

    /* 所有相断电 */
    stepper_output_tim2(0x00);

    /* 清除残留中断标志 */
    __HAL_TIM_CLEAR_IT(&htim2, TIM_IT_UPDATE);
}

/* ================================================================
 * Stepper_RegisterDoneCallback
 * ================================================================ */
void Stepper_RegisterDoneCallback(Stepper_DoneCallback cb)
{
    s_done_cb = cb;
}

/* ================================================================
 * Stepper_IsBusy
 * ================================================================ */
uint8_t Stepper_IsBusy(void)
{
    return motor_data.state.flags.status;
}

/* ================================================================
 * Stepper_SetSteps
 * 运动中可调用，立即生效（ISR 中访问，禁止使用 printf 等非重入函数）
 * ================================================================ */
void Stepper_SetSteps(uint32_t new_steps)
{
    __disable_irq();
    s_steps_rem = new_steps;
    __enable_irq();
}

/* ================================================================
 * Stepper_SetSpeed
 * 运动中可调用，下一次 Update 周期立即生效（ARPE=0）
 * ================================================================ */
void Stepper_SetSpeed(uint32_t speed_us)
{
    if (speed_us < 1U) speed_us = 1U;
    /* ARPE=0，ARR 无预装，直接生效 */
    __HAL_TIM_SET_AUTORELOAD(&htim2, speed_us - 1U);
}

/* ================================================================
 * Stepper_Move  ── 非阻塞
 *
 *  调用流程：
 *   1. 立即输出第 1 步相位（无延迟）
 *   2. 启动 TIM2，周期 = speed_us
 *   3. 每次 Update 中断输出下一步，直至步数耗尽
 * ================================================================ */
void Stepper_Move(uint32_t steps, Stepper_Dir dir, uint32_t speed_us, Stepper_Mode mode)
{
    if (motor_data.config.flags.mode == ENCODER_MODE) return;
    if (steps == 0U) return;

    /* ---- 停止当前运动（重入安全） ---- */
    __HAL_TIM_DISABLE_IT(&htim2, TIM_IT_UPDATE);
    __HAL_TIM_DISABLE(&htim2);

    /* ---- 选择相序表---- */
    select_phase_table(mode, dir);
    if (mode == MODE_HALF) {
        speed_us = speed_us / 2U;
    } else if (mode != MODE_1PHASE && mode != MODE_2PHASE) {
        return;
    }

    s_dir                         = dir;
    s_steps_rem                   = steps;
    motor_data.state.flags.status = STATUS_RUNNING; /* Running */

    /* ---- 设置周期 ---- */
    if (speed_us < 1U) speed_us = 1U;
    __HAL_TIM_SET_AUTORELOAD(&htim2, speed_us - 1U);
    __HAL_TIM_SET_COUNTER(&htim2, 0U); /* 计数器清零，防止立即触发 */

    /* ---- 立即输出第 1 步 ---- */
    stepper_output_tim2(s_table[(uint8_t)s_index]);
    advance_index();
    s_steps_rem--;

    if (s_steps_rem == 0U) {
        /* 仅需 1 步，无需启动定时器 */
        motor_data.state.flags.status = STATUS_READY; /* Ready */
        if (s_done_cb) s_done_cb();
        return;
    }

    /* ---- 启动定时器，余下步数交由 ISR 完成 ---- */
    __HAL_TIM_CLEAR_IT(&htim2, TIM_IT_UPDATE);
    __HAL_TIM_ENABLE_IT(&htim2, TIM_IT_UPDATE);
    __HAL_TIM_ENABLE(&htim2);
}

void Stepper_Run(Stepper_Dir dir, uint32_t speed_us, Stepper_Mode mode)
{
    if (motor_data.config.flags.mode == ENCODER_MODE) return;

    uint8_t was_running = ((s_steps_rem == UINT32_MAX) && ((TIM2->CR1 & TIM_CR1_CEN) != 0U)) ? 1U : 0U;

    /* 停止当前运动 */
    __HAL_TIM_DISABLE_IT(&htim2, TIM_IT_UPDATE);
    __HAL_TIM_DISABLE(&htim2);

    /* 选择相序表*/
    select_phase_table(mode, dir);
    if (mode == MODE_HALF) {
        speed_us = speed_us / 2U;
    } else if (mode != MODE_1PHASE && mode != MODE_2PHASE) {
        return;
    }

    s_dir       = dir;
    s_steps_rem = UINT32_MAX; /* 无限步数 */
    // if (s_calib_state == ENCODER_NOT_CALIBRATED && motor_data.homing_enable == 1) {
    if (motor_data.homing_enable == 1) {
        /* 未校准且使能了回零时 */
        motor_data.state.flags.status = STATUS_HOMING; /* Homing */
    } else {
        motor_data.state.flags.status = STATUS_RUNNING; /* Running */
    }

    /* 设置速度 */
    if (speed_us < 1U) speed_us = 1U;
    __HAL_TIM_SET_AUTORELOAD(&htim2, speed_us - 1U);
    __HAL_TIM_SET_COUNTER(&htim2, 0U);
    if (was_running == 0U) {
        /* First step when starting from stopped state. */
        stepper_output_tim2(s_table[(uint8_t)s_index]);
        advance_index();
    }

    /* 启动定时器 */
    __HAL_TIM_CLEAR_IT(&htim2, TIM_IT_UPDATE);
    __HAL_TIM_ENABLE_IT(&htim2, TIM_IT_UPDATE);
    __HAL_TIM_ENABLE(&htim2);
}

/* ================================================================
 * Stepper_Stop  ── 立即停止，断开所有相
 * ================================================================ */
void Stepper_Stop(void)
{
    __HAL_TIM_DISABLE_IT(&htim2, TIM_IT_UPDATE);
    // HAL leaves CEN set when the four forced-output channels are enabled.
    TIM2->CR1 &= ~TIM_CR1_CEN;
    s_steps_rem = 0U;
    // motor_data.state.flags.status = STATUS_READY;
    stepper_output_tim2(0x00U); /* 所有相断电 */
}

static volatile uint8_t homing_index_seen;

uint8_t Stepper_HomingIndexSeen(void)
{
    return homing_index_seen;
}

uint8_t Stepper_HomingTravelExhausted(void)
{
    return s_steps_rem == 0U;
}

void Stepper_Homing(void)
{
    if (motor_data.config.flags.mode == ENCODER_MODE || motor_data.state.flags.error_code != ERR_NONE ||
        !motor_data.homing_enable)
        return;

    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    homing_index_seen = 0;
    // Finite travel even if the cooperative scheduler is delayed. Only a Z edge means success.
    Stepper_Move((uint32_t)(OUTPUT_PULSES_PER_REV_HALF * 1.25f), STEPPER_CW, 4000U, MODE_HALF);
    motor_data.state.flags.status = STATUS_HOMING;
    __set_PRIMASK(primask);
}

/* ================================================================
 * TIM2 Update 中断回调
 *
 * 调用链（HAL）：
 *   TIM2_IRQHandler() -> HAL_TIM_IRQHandler(&htim2)
 *                     -> HAL_TIM_PeriodElapsedCallback() -> 此处
 * ================================================================ */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance != TIM2 || s_steps_rem == 0U) return;

    /* 输出当前相位 */
    stepper_output_tim2(s_table[(uint8_t)s_index]);
    advance_index();

    /* 只有有限步数模式才递减和停机 */
    if (s_steps_rem != UINT32_MAX) {
        if (--s_steps_rem == 0U) {
            __HAL_TIM_DISABLE_IT(htim, TIM_IT_UPDATE);
            __HAL_TIM_DISABLE(htim);
            if (motor_data.state.flags.status == STATUS_HOMING) {
                stepper_output_tim2(0x00U);
                return;  // The homing task handles the missing-index fault.
            }
            if (motor_data.state.flags.error_code == ERR_NONE) motor_data.state.flags.status = STATUS_READY;
            if (s_done_cb) s_done_cb();
        }
    }
    /* s_steps_rem == UINT32_MAX：连续模式，不做任何处理，一直转 */
}

void Encoder_Z_Handler(void)
{
    if (motor_data.homing_enable == 1) {
        if (motor_data.state.flags.status == STATUS_HOMING && s_steps_rem != 0U &&
            motor_data.state.flags.error_code == ERR_NONE) {
            homing_index_seen = 1U;
        }
        return;
    }

    /* 判断方向 */
    uint8_t dir_bit = __HAL_TIM_IS_TIM_COUNTING_DOWN(&htim1);
    // dir_bit = 0：反转
    // dir_bit = 1：正转

    if (dir_bit == 1) {
        s_revolution_Z++;  // 正转，圈数加 1
    } else {
        s_revolution_Z--;  // 反转，圈数减 1
    }
}

void Stall_Protection_Handler(void)
{
    static uint32_t s_stall_protect_cnt = 0;
    static int64_t last_pos             = 0;

    if (motor_data.config.flags.stall_protection == 0) {
        /* 堵转保护未启用，重置计数 */
        s_stall_protect_cnt = 0;
        return;
    }

    if (s_stall_protect_cnt == 0) {
        last_pos = Encoder_GetAbsolutePos();
    } else {
        int64_t current_pos = Encoder_GetAbsolutePos();
        if ((current_pos == last_pos) && (motor_data.state.flags.status == STATUS_RUNNING)) {
            /* 位置未变化，堵转 */
            s_stall_protect_cnt++;
        } else {
            /* 位置有变化，非堵转，重置计数 */
            s_stall_protect_cnt = 0;
            last_pos            = current_pos;  // 更新基准位置
        }
    }

    if (s_stall_protect_cnt >= STALL_PROTECT_CNT) {
        /* 堵转保护 */
        Stepper_Stop();
        motor_data.state.flags.error_code = ERR_JAM;
    }
}

/**
 * @brief 获取绝对位置（单位：脉冲数，带符号）
 * 绝对位置 = 圈数 * PULSES_PER_REV + 单圈内的计数
 */

// int64_t Encoder_GetAbsolutePos_With_NoHoming(void)
int64_t Encoder_GetAbsolutePos(void)
{
    int64_t abs_pos       = encoder_update_absolute_pos();
    int64_t position_x100 = (abs_pos * (int64_t)POSITION_ANGLE_X100_PER_TURN) / (int64_t)PULSES_PER_REV;
    int64_t revolution    = abs_pos / (int64_t)PULSES_PER_REV;

    if (revolution > INT32_MAX) {
        s_revolution = INT32_MAX;
    } else if (revolution < INT32_MIN) {
        s_revolution = INT32_MIN;
    } else {
        s_revolution = (int32_t)revolution;
    }

    if (motor_data.state.flags.error_code != ERR_JAM) {
        if ((position_x100 > POSITION_TOTAL_X100_MAX) || (position_x100 < POSITION_TOTAL_X100_MIN)) {
            motor_data.state.flags.status     = STATUS_ERROR;
            motor_data.state.flags.error_code = ERR_OVERRANGE;
        } else if (motor_data.state.flags.error_code == ERR_OVERRANGE) {
            motor_data.state.flags.error_code = ERR_NONE;
            if (motor_data.state.flags.status == STATUS_ERROR) {
                motor_data.state.flags.status = STATUS_READY;
            }
        }
    }

    return abs_pos;
}

/**
 * @brief 获取角度（单位：度）
 */
float Encoder_GetAngle(void)
{
    return (float)Encoder_GetAbsolutePos() / (float)PULSES_PER_REV * 360.0f;
}

/**
 * @brief 获取圈数
 */
int32_t Encoder_GetRevolution(void)
{
    return s_revolution;
}

/**
 * @brief 获取 TIM1 CNT 原始值
 */
uint32_t Encoder_GetRawCount(void)
{
    return s_absolute_pos;
}

uint32_t Encoder_GetTIM1CNT(void)
{
    return TIM1->CNT;
}

uint8_t Encoder_GetDirection(void)
{
    return (TIM1->CR1 & TIM_CR1_DIR) ? 0 : 1;
    // 0=正转  1=反转... 根据实际定义调整
}

/**
 * @brief 清零所有计数
 */
void Encoder_Reset(void)  // todo: 参数需要全部替换为motor_data结构体内的成员
{
    uint32_t primask = __get_PRIMASK();

    s_absolute_pos = TIM1->CNT;
    if (s_absolute_pos > 32767) {
        s_absolute_pos -= 65536;
    }

    __disable_irq();

    s_revolution              = 0;
    s_absolute_pos            = 0;
    s_encoder_last_raw        = 0;
    s_encoder_abs_initialized = 1U;
    s_encoder_rpm_reset       = 1;
    // s_calib_state  = ENCODER_NOT_CALIBRATED;

    // motor_data.rotate_count  = 0;
    motor_data.encoder_count = 0;

    // LL_TIM_SetCounter(TIM1, 0);
    TIM1->CNT = 0;

    __set_PRIMASK(primask);
}

/* ================================================================
 * 转速计算函数
 * 需要周期性调用，调用间隔允许抖动（使用实际间隔 dt_ms）
 * ================================================================ */
float Encoder_CalcRPM(void)
{
    static int32_t last_count = 0;  // 上次采样的计数值
    static uint32_t last_ms   = 0;  // 上次采样的时间戳(ms)
    static uint8_t first_call = 1;  // 首次调用标志

    /* 关中断保护，防止读取过程中被Z中断修改 */
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    /* Read current encoder counter as signed value. */
    int32_t current_count = TIM1->CNT;

    __set_PRIMASK(primask);

    uint32_t now_ms = HAL_GetTick();

    /* 首次调用，初始化基准值*/
    if (first_call || s_encoder_rpm_reset) {
        last_count          = current_count;
        last_ms             = now_ms;
        first_call          = 0;
        s_encoder_rpm_reset = 0;
        return 0.0f;
    }

    uint32_t dt_ms = now_ms - last_ms;
    if (dt_ms <= 0U) {
        return 0.0f;
    }

    /* Calculate pulse delta. */
    int32_t diff = current_count - last_count;

    /* Handle 16-bit counter rollover. */
    if (diff > 32767)
        diff -= 65536;  // 向下溢出修正
    else if (diff < -32767)
        diff += 65536;  // 向上溢出修正

    /* 更新上次计数值*/
    last_count = current_count;
    last_ms    = now_ms;

    /* 计算转速
     * RPM = (脉冲数 / PPR) / (采样时间s) × 60
     *     = diff * 60 * 1000 / (PPR * dt_ms)
     */
    float rpm = (float)diff * 60.0f * 1000.0f / ((float)PULSES_PER_REV * (float)dt_ms);

    /* 与 encoder_update_absolute_pos() 的取反同一套符号：
       正 RPM = 从输出轴方向看顺时针（协议 0x30） */
    rpm = -rpm;
    return rpm;
    // 正值 = 正转
    // 负值 = 反转
}

void update_motor_data(void)
{
    static uint32_t last_rpm_tick     = 0;
    static uint8_t rpm_sample_started = 0;
    int64_t encoder_count             = Encoder_GetAbsolutePos();
    int64_t position_x100_full = (encoder_count * (int64_t)POSITION_ANGLE_X100_PER_TURN) / (int64_t)PULSES_PER_REV;
    uint32_t now_ms            = HAL_GetTick();
    uint8_t update_rpm         = 0;
    int16_t rpm_x100           = 0;

    motor_position_update_current_x100(position_x100_full);

    if ((rpm_sample_started == 0U) || ((now_ms - last_rpm_tick) >= SAMPLE_MS)) {
        rpm_sample_started = 1U;
        last_rpm_tick      = now_ms;
        rpm_x100           = (int16_t)(Encoder_CalcRPM() * 100.0f);
        update_rpm         = 1U;
    }

    if (update_rpm != 0U) {
        if (motor_data.config.flags.mode == POSITION_MODE) {
            motor_data.position_ctrl.rpm_x100_get = rpm_x100;
        } else {
            motor_data.speed_ctrl.rpm_x100_get = rpm_x100;
        }
    }
    // motor_data.rotate_count  = Encoder_GetRevolution();
    motor_data.encoder_count = (encoder_count > INT32_MAX)   ? INT32_MAX
                               : (encoder_count < INT32_MIN) ? INT32_MIN
                                                             : (int32_t)encoder_count;
}

void Stepper_CheckRPMSet(void)
{
    if (motor_data.config.flags.mode == SPEED_MODE) {
        // 确保速度设置在合理范围内，单相模式下最高 15 RPM，双相和半步模式下最高 18 RPM
        if (motor_data.config.flags.driver_mode == MODE_1PHASE) {
            if (motor_data.speed_ctrl.rpm_x100_set > 0) {
                motor_data.speed_ctrl.rpm_x100_set =
                    CONSTRAIN(motor_data.speed_ctrl.rpm_x100_set, RANGE_RPM_X100_MIN_1PHASE, RANGE_RPM_X100_MAX_1PHASE);
            } else {
                motor_data.speed_ctrl.rpm_x100_set = CONSTRAIN(motor_data.speed_ctrl.rpm_x100_set,
                                                               -RANGE_RPM_X100_MAX_1PHASE, -RANGE_RPM_X100_MIN_1PHASE);
            }
        } else {
            if (motor_data.speed_ctrl.rpm_x100_set > 0) {
                motor_data.speed_ctrl.rpm_x100_set = CONSTRAIN(
                    motor_data.speed_ctrl.rpm_x100_set, RANGE_RPM_X100_MIN_2PHASE_HALF, RANGE_RPM_X100_MAX_2PHASE_HALF);
            } else {
                motor_data.speed_ctrl.rpm_x100_set =
                    CONSTRAIN(motor_data.speed_ctrl.rpm_x100_set, -RANGE_RPM_X100_MAX_2PHASE_HALF,
                              -RANGE_RPM_X100_MIN_2PHASE_HALF);
            }
        }
    } else {
        if (motor_data.config.flags.driver_mode == MODE_1PHASE) {
            motor_data.position_ctrl.rpm_x100_set =
                CONSTRAIN(motor_data.position_ctrl.rpm_x100_set, RANGE_RPM_X100_MIN_1PHASE, RANGE_RPM_X100_MAX_1PHASE);
        } else {
            motor_data.position_ctrl.rpm_x100_set = CONSTRAIN(
                motor_data.position_ctrl.rpm_x100_set, RANGE_RPM_X100_MIN_2PHASE_HALF, RANGE_RPM_X100_MAX_2PHASE_HALF);
        }
    }
}
