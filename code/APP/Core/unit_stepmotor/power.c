#include "main.h"
#include "power.h"
#include "gpio.h"
#include "i2c.h"
#include "sys_utils.h"
#include "stepper.h"
#include "tim.h"

extern TIM_HandleTypeDef htim1;
extern TIM_HandleTypeDef htim2;
extern TIM_HandleTypeDef htim3;
extern TIM_HandleTypeDef htim14;
extern void SystemClock_Config(void);

typedef void (*pFunction)(void);
volatile uint32_t JumpAddress;
volatile pFunction JumpToBootloader;

#define I2C_IDLE_SLEEP_SCL_PIN     LL_GPIO_PIN_6
#define I2C_IDLE_SLEEP_SDA_PIN     LL_GPIO_PIN_7
#define I2C_IDLE_SLEEP_GPIO_PORT   GPIOB
#define I2C_IDLE_SLEEP_Z_EXTI_LINE LL_EXTI_LINE_4

static volatile uint8_t encoder_led_power_enabled = 1U;

static void encoder_led_power_output(uint8_t enable)
{
    if (enable != 0U) {
        LL_GPIO_SetOutputPin(Encoder_EN_GPIO_Port, Encoder_EN_Pin);
    } else {
        LL_GPIO_ResetOutputPin(Encoder_EN_GPIO_Port, Encoder_EN_Pin);
    }
}

void encoder_led_power_set(uint8_t enable)
{
    encoder_led_power_enabled = (enable != 0U) ? 1U : 0U;
    encoder_led_power_output(encoder_led_power_enabled);
}

uint8_t encoder_led_power_get(void)
{
    return encoder_led_power_enabled;
}

void encoder_led_power_suspend(void)
{
    encoder_led_power_output(0U);
}

void encoder_led_power_restore(void)
{
    encoder_led_power_output(encoder_led_power_enabled);
}

/* The phototransistor LED is off during STOP, so the encoder outputs can float.
 * Park the three encoder pins in analog mode to remove the input-buffer
 * leakage; the TIM1 encoder inputs and the Z index input are reconnected on
 * wake. The encoder position is already considered invalid after sleep. */
static void encoder_inputs_suspend(void)
{
    LL_GPIO_SetPinMode(GPIOA, LL_GPIO_PIN_8, LL_GPIO_MODE_ANALOG);
    LL_GPIO_SetPinPull(GPIOA, LL_GPIO_PIN_8, LL_GPIO_PULL_NO);
    LL_GPIO_SetPinMode(GPIOB, LL_GPIO_PIN_3, LL_GPIO_MODE_ANALOG);
    LL_GPIO_SetPinPull(GPIOB, LL_GPIO_PIN_3, LL_GPIO_PULL_NO);
    LL_GPIO_SetPinMode(GPIOB, LL_GPIO_PIN_4, LL_GPIO_MODE_ANALOG);
    LL_GPIO_SetPinPull(GPIOB, LL_GPIO_PIN_4, LL_GPIO_PULL_NO);
}

static void encoder_inputs_restore(void)
{
    /* PA8 = TIM1_CH1 / ED_A, alternate function 2. */
    LL_GPIO_SetPinMode(GPIOA, LL_GPIO_PIN_8, LL_GPIO_MODE_ALTERNATE);
    LL_GPIO_SetPinOutputType(GPIOA, LL_GPIO_PIN_8, LL_GPIO_OUTPUT_PUSHPULL);
    LL_GPIO_SetPinSpeed(GPIOA, LL_GPIO_PIN_8, LL_GPIO_SPEED_FREQ_LOW);
    LL_GPIO_SetPinPull(GPIOA, LL_GPIO_PIN_8, LL_GPIO_PULL_NO);
    LL_GPIO_SetAFPin_8_15(GPIOA, LL_GPIO_PIN_8, LL_GPIO_AF_2);

    /* PB3 = TIM1_CH2 / ED_B, alternate function 1. */
    LL_GPIO_SetPinMode(GPIOB, LL_GPIO_PIN_3, LL_GPIO_MODE_ALTERNATE);
    LL_GPIO_SetPinOutputType(GPIOB, LL_GPIO_PIN_3, LL_GPIO_OUTPUT_PUSHPULL);
    LL_GPIO_SetPinSpeed(GPIOB, LL_GPIO_PIN_3, LL_GPIO_SPEED_FREQ_LOW);
    LL_GPIO_SetPinPull(GPIOB, LL_GPIO_PIN_3, LL_GPIO_PULL_NO);
    LL_GPIO_SetAFPin_0_7(GPIOB, LL_GPIO_PIN_3, LL_GPIO_AF_1);

    /* PB4 = ED_Z index input; its EXTI line is restored separately. */
    LL_GPIO_SetPinMode(GPIOB, LL_GPIO_PIN_4, LL_GPIO_MODE_INPUT);
    LL_GPIO_SetPinPull(GPIOB, LL_GPIO_PIN_4, LL_GPIO_PULL_NO);
}

static uint8_t i2c_idle_sleep_bus_is_idle(void)
{
    return LL_GPIO_IsInputPinSet(I2C_IDLE_SLEEP_GPIO_PORT, I2C_IDLE_SLEEP_SCL_PIN) &&
           LL_GPIO_IsInputPinSet(I2C_IDLE_SLEEP_GPIO_PORT, I2C_IDLE_SLEEP_SDA_PIN);
}

static void i2c_idle_sleep_arm_i2c_wakeup(void)
{
    LL_I2C_EnableIT_ADDR(I2C1);
    LL_I2C_EnableWakeUpFromStop(I2C1);
}

static void i2c_idle_sleep_restore_z_exti(void)
{
    LL_EXTI_InitTypeDef exti_init = {0};

    LL_EXTI_DisableIT_0_31(I2C_IDLE_SLEEP_Z_EXTI_LINE);
    LL_EXTI_ClearRisingFlag_0_31(I2C_IDLE_SLEEP_Z_EXTI_LINE);
    LL_EXTI_ClearFallingFlag_0_31(I2C_IDLE_SLEEP_Z_EXTI_LINE);
    NVIC_ClearPendingIRQ(EXTI4_15_IRQn);

    LL_EXTI_SetEXTISource(LL_EXTI_CONFIG_PORTB, LL_EXTI_CONFIG_LINE4);
    exti_init.Line_0_31   = I2C_IDLE_SLEEP_Z_EXTI_LINE;
    exti_init.LineCommand = ENABLE;
    exti_init.Mode        = LL_EXTI_MODE_IT;
    exti_init.Trigger     = LL_EXTI_TRIGGER_RISING;
    LL_EXTI_Init(&exti_init);
    NVIC_EnableIRQ(EXTI4_15_IRQn);
}

static void i2c_idle_sleep_restore_after_wakeup(void)
{
    i2c_idle_sleep_restore_z_exti();

    i2c1_it_enable();
    NVIC_EnableIRQ(I2C1_IRQn);
    i2c_idle_since_ms = HAL_GetTick();
}

static void led_sleep_prepare(void)
{
    /* LEDs are active-low: high = off, low = on. In USER mode with 0x87=1,
     * keep the user-selected on/off state during I2C idle sleep. */
    if (led_data.led_mode == LED_USER_CONTROL && led_data.led_state_hold != 0U) {
        if (led_data.led_green_level != 0U) {
            LL_GPIO_ResetOutputPin(LED_Green_GPIO_Port, LED_Green_Pin);
        } else {
            LL_GPIO_SetOutputPin(LED_Green_GPIO_Port, LED_Green_Pin);
        }
        if (led_data.led_blue_level != 0U) {
            LL_GPIO_ResetOutputPin(LED_Blue_GPIO_Port, LED_Blue_Pin);
        } else {
            LL_GPIO_SetOutputPin(LED_Blue_GPIO_Port, LED_Blue_Pin);
        }
    } else {
        LL_GPIO_SetOutputPin(LED_Green_GPIO_Port, LED_Green_Pin);
        LL_GPIO_SetOutputPin(LED_Blue_GPIO_Port, LED_Blue_Pin);
    }
}

void i2c_idle_sleep_enter(void)
{
    uint32_t primask;
    uint32_t timeout_ms;

    if (i2c_idle_sleep_timeout_s == 0U) {
        return;
    }

    timeout_ms = (uint32_t)i2c_idle_sleep_timeout_s * 1000U;
    if (i2c_slave_state != I2C_SLAVE_STATE_IDLE || ubReceiveIndex != 0U ||
        (HAL_GetTick() - i2c_idle_since_ms) < timeout_ms) {
        return;
    }

    primask = __get_PRIMASK();
    __disable_irq();

    if (NVIC_GetPendingIRQ(I2C1_IRQn) != 0U) {
        __set_PRIMASK(primask);
        return;
    }

    if (i2c_slave_state != I2C_SLAVE_STATE_IDLE || ubReceiveIndex != 0U ||
        (HAL_GetTick() - i2c_idle_since_ms) < timeout_ms || !i2c_idle_sleep_bus_is_idle()) {
        __set_PRIMASK(primask);
        return;
    }

    NVIC_ClearPendingIRQ(I2C1_IRQn);
    LL_EXTI_DisableIT_0_31(I2C_IDLE_SLEEP_Z_EXTI_LINE);
    LL_EXTI_ClearRisingFlag_0_31(I2C_IDLE_SLEEP_Z_EXTI_LINE);
    LL_EXTI_ClearFallingFlag_0_31(I2C_IDLE_SLEEP_Z_EXTI_LINE);
    NVIC_ClearPendingIRQ(EXTI4_15_IRQn);

    i2c_idle_sleep_arm_i2c_wakeup();
    // LL_RCC_HSI_EnableInStopMode();

    LL_IWDG_ReloadCounter(IWDG);
    __HAL_TIM_CLEAR_IT(&htim2, TIM_IT_UPDATE);
    NVIC_ClearPendingIRQ(TIM2_IRQn);
    HAL_SuspendTick();
    SysTick->VAL = 0U;
    NVIC_ClearPendingIRQ(SysTick_IRQn);

    led_sleep_prepare();
    encoder_led_power_suspend();
    GPIO_UnusedPins_SetHighZ();
    encoder_inputs_suspend();

    __DSB();
    __ISB();
    __set_PRIMASK(primask);
    HAL_PWR_EnterSTOPMode(PWR_LOWPOWERREGULATOR_ON, PWR_STOPENTRY_WFI);

    SystemClock_Config();
    encoder_inputs_restore();
    encoder_led_power_restore();
    LL_IWDG_ReloadCounter(IWDG);
    HAL_ResumeTick();
    i2c_idle_sleep_restore_after_wakeup();
    led_data.led_update = 1U;
}

uint8_t iwdg_is_enabled(void)
{
    // 检查状态寄存器是否配置完成
    if ((IWDG->SR & 0x03) != 0) {  // PVU或RVU为1，配置未完成
        return 0;
    }

    // 检查预分频和重装载值是否非默认值
    if ((IWDG->PR == 0) && (IWDG->RLR == 0xFFF)) {
        return 0;  // 未配置过IWDG
    }
    return 1;
}

static uint8_t Reset_AllPeriph(void)
{
    uint8_t status = HAL_OK;

    // 关闭I2C外设
    LL_I2C_DeInit(I2C1);
    LL_I2C_Disable(I2C1);
    i2c1_it_disable();

    // 关闭TIM外设
    HAL_TIM_Base_Stop(&htim1);
    HAL_TIM_Encoder_Stop(&htim1, TIM_CHANNEL_1);
    HAL_TIM_Encoder_Stop(&htim1, TIM_CHANNEL_2);
    HAL_TIM_Base_Stop(&htim2);
    HAL_TIM_Base_Stop(&htim3);
    HAL_TIM_Base_Stop(&htim14);
    HAL_TIM_Base_DeInit(&htim1);
    HAL_TIM_Base_DeInit(&htim2);
    HAL_TIM_Base_DeInit(&htim3);
    HAL_TIM_Base_DeInit(&htim14);

    // 关闭GPIO外设时钟
    __HAL_RCC_GPIOA_CLK_DISABLE();
    __HAL_RCC_GPIOB_CLK_DISABLE();
    __HAL_RCC_GPIOF_CLK_DISABLE();

    // 关闭外设时钟
    __HAL_RCC_TIM1_CLK_DISABLE();
    __HAL_RCC_TIM2_CLK_DISABLE();
    __HAL_RCC_TIM3_CLK_DISABLE();
    __HAL_RCC_TIM14_CLK_DISABLE();
    __HAL_RCC_I2C1_CLK_DISABLE();

    // 清除系统配置和中断
    SysTick->CTRL = 0;
    SYSCFG->CFGR1 &= SYSCFG_CFGR1_MEM_MODE;
    NVIC->ICER[0] = 0xFFFFFFFF;
    NVIC->ICPR[0] = 0xFFFFFFFF;

    /* Set EXTICRx registers to reset value */
    EXTI->EXTICR[0] = 0;
    EXTI->EXTICR[1] = 0;
    EXTI->EXTICR[2] = 0;
    EXTI->EXTICR[3] = 0;

    /* Set CFGR2 register to reset value: clear SRAM parity error flag */
    SYSCFG->CFGR2 |= (uint32_t)SYSCFG_CFGR2_SRAM_PE;
    status |= HAL_RCC_DeInit();
    __HAL_SYSCFG_CLEAR_FLAG();

    // HAL_DeInit();
    SysTick->CTRL = 0;
    SysTick->LOAD = 0;
    SysTick->VAL  = 0;
    __disable_irq();

    return status;
}

void Jump_Bootloader(void)
{
    uint32_t jump_bootloader_timeout = 0;

    if (((*(__IO uint32_t*)BOOTLOADER_ADDRESS) & 0x2FFE0000) == 0x20000000) {
        while (Reset_AllPeriph() != HAL_OK) {
            jump_bootloader_timeout++;
            if (jump_bootloader_timeout > 20) {
                jump_bootloader_timeout = 0;
                HAL_NVIC_SystemReset();
                HAL_Delay(1000);
            }
        }

        SCB->VTOR = BOOTLOADER_ADDRESS;
        /* Jump to user application */
        JumpAddress      = *(__IO uint32_t*)(BOOTLOADER_ADDRESS + 4);
        JumpToBootloader = (pFunction)JumpAddress;
        /* Initialize user application's Stack Pointer */
        __set_MSP(*(__IO uint32_t*)BOOTLOADER_ADDRESS);
        JumpToBootloader();
    }
}
