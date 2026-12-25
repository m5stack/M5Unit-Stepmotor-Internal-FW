/* Includes ------------------------------------------------------------------*/
#include "i2c_ex.h"
#include <stdio.h>
#include <string.h>
#include "i2c.h"

#define UNUSED(X) (void)X /* To avoid gcc/g++ warnings */

__IO uint8_t aReceiveBuffer[I2C_RECEIVE_BUFFER_LEN];
__IO uint8_t tx_buffer[I2C_RECEIVE_BUFFER_LEN];
__IO uint16_t ubReceiveIndex              = 0;
volatile uint8_t i2c_addr                 = 0;
volatile uint16_t tx_buffer_index         = 0;
volatile uint16_t tx_len                  = 0;
volatile uint8_t i2c_slave_state          = I2C_SLAVE_STATE_IDLE;
volatile uint32_t i2c_ex_timeout_start    = 0;
volatile uint32_t i2c_idle_since_ms       = 0;
volatile uint8_t i2c_idle_sleep_timeout_s = 0;

//__IO uint8_t aReceiveBuffer[I2C_RECEIVE_BUFFER_LEN];
//__IO uint8_t tx_buffer[I2C_RECEIVE_BUFFER_LEN];
//__IO uint16_t ubReceiveIndex = 0;
// uint8_t *pSlaveTransmitBuffer = 0;
// volatile uint8_t i2c_addr = 0;
// volatile uint16_t tx_buffer_index = 0;
// volatile uint16_t tx_len = 0;
// volatile uint8_t i2c_slave_state = I2C_SLAVE_STATE_IDLE;
////volatile uint32_t i2c_timeout_counter = 0;
// volatile uint32_t i2c_stop_timeout_flag = 0;
// volatile uint32_t i2c_stop_timeout_counter = 0;

void set_i2c_slave_address(uint8_t addr)
{
    i2c_addr = (addr << 1);
}

__weak void Slave_Complete_Callback(uint8_t *rx_data, uint16_t len)
{
    /* Prevent unused argument(s) compilation warning */
    UNUSED(rx_data);
    UNUSED(len);
}

void i2c1_it_enable(void)
{
    NVIC_SetPriority(I2C1_IRQn, 1);
    NVIC_EnableIRQ(I2C1_IRQn);
    LL_I2C_Enable(I2C1);

    /* (6) Enable I2C1 address match/error interrupts:
     *  - Enable Address Match Interrupt
     *  - Enable Not acknowledge received interrupt
     *  - Enable Error interrupts
     *  - Enable Stop interrupt
     */
    LL_I2C_EnableIT_ADDR(I2C1);
    LL_I2C_EnableIT_NACK(I2C1);
    LL_I2C_EnableIT_ERR(I2C1);
    LL_I2C_EnableIT_STOP(I2C1);
    LL_I2C_EnableWakeUpFromStop(I2C1);
}

void i2c1_tx_rx_it_enable(void)
{
    LL_I2C_EnableIT_TX(I2C1);
    LL_I2C_EnableIT_RX(I2C1);
}

void i2c1_it_disable(void)
{
    LL_I2C_DisableIT_ADDR(I2C1);
    LL_I2C_DisableIT_TX(I2C1);
    LL_I2C_DisableIT_RX(I2C1);
    LL_I2C_DisableIT_NACK(I2C1);
    LL_I2C_DisableIT_ERR(I2C1);
    LL_I2C_DisableIT_STOP(I2C1);
}

void i2c1_reset(void)
{
    // Discard the entire interrupted transfer before enabling the slave again.
    NVIC_DisableIRQ(I2C1_IRQn);
    LL_I2C_DeInit(I2C1);
    LL_I2C_Disable(I2C1);
    i2c1_it_disable();
    ubReceiveIndex    = 0;
    tx_buffer_index   = 0;
    tx_len            = 0;
    i2c_slave_state   = I2C_SLAVE_STATE_IDLE;
    i2c_idle_since_ms = HAL_GetTick();
    NVIC_ClearPendingIRQ(I2C1_IRQn);
    MX_I2C1_Init();
    user_i2c_init();
    i2c1_it_enable();
}

void Error_Callback(void)
{
    // i2c1_it_enable();
    // LL_I2C_AcknowledgeNextData(I2C1, LL_I2C_NACK);
}

static void i2c1_reset_send_data(void)
{
    tx_buffer_index = 0;
    tx_len          = 0;
}

void i2c1_set_send_data(uint8_t *tx_ptr, uint16_t len)
{
    i2c1_reset_send_data();

    if (len > I2C_RECEIVE_BUFFER_LEN) {
        len = I2C_RECEIVE_BUFFER_LEN;
    }

    if (len == 0 || tx_ptr == NULL) {
        return;
    }
    memcpy((void *)tx_buffer, tx_ptr, len);
    tx_buffer_index = 0;
    tx_len          = len;
}

void Slave_Reception_Callback(void)
{
    if (ubReceiveIndex >= I2C_RECEIVE_BUFFER_LEN) {
        ubReceiveIndex = 0;
    }
    aReceiveBuffer[ubReceiveIndex++] = LL_I2C_ReceiveData8(I2C1);
}

void Slave_Ready_To_Transmit_Callback(void)
{
    uint8_t data = 0;

    if (tx_buffer_index < tx_len) {
        data = tx_buffer[tx_buffer_index];
        tx_buffer_index++;
    }
    /* Send the Byte requested by the Master */
    LL_I2C_TransmitData8(I2C1, data);
}

void I2C1_IRQHandler(void)
{
    /* USER CODE BEGIN I2C1_IRQn 0 */
    /* Check ADDR flag value in ISR register */
    if (LL_I2C_IsActiveFlag_ADDR(I2C1)) {
        /* Verify the Address Match with the OWN Slave address
           过渡期：OA2 上挂的旧地址 0x68 也必须正常应答，否则主机在 0x68
           上会拿到 NACK，等于失联。 */
        uint32_t match_code = LL_I2C_GetAddressMatchCode(I2C1);
        if (match_code == i2c_addr) {
            i2c_ex_timeout_start = HAL_GetTick();
            i2c_idle_since_ms    = i2c_ex_timeout_start;
            /* Verify the transfer direction, a write direction, Slave enters receiver mode */
            if (LL_I2C_GetTransferDirection(I2C1) == LL_I2C_DIRECTION_WRITE) {
                ubReceiveIndex = 0;
                /* Clear ADDR flag value in ISR register */
                LL_I2C_ClearFlag_ADDR(I2C1);

                /* Enable Receive Interrupt */
                LL_I2C_EnableIT_RX(I2C1);

                i2c_slave_state = I2C_SLAVE_STATE_READ;
            }
            /* Verify the transfer direction, a read direction, Slave enters transmitter mode */
            else if (LL_I2C_GetTransferDirection(I2C1) == LL_I2C_DIRECTION_READ) {
                tx_buffer_index = 0;
                /* Clear ADDR flag value in ISR register */
                LL_I2C_ClearFlag_ADDR(I2C1);

                // 准备I2C数据
                if (ubReceiveIndex) {
                    i2c1_reset_send_data();
                    Slave_Complete_Callback((uint8_t *)aReceiveBuffer, ubReceiveIndex);
                    ubReceiveIndex = 0;
                }

                /* Enable Transmit Interrupt */
                LL_I2C_EnableIT_TX(I2C1);

                i2c_slave_state = I2C_SLAVE_STATE_WRITE;
            } else {
                /* Clear ADDR flag value in ISR register */
                LL_I2C_ClearFlag_ADDR(I2C1);
            }
        } else {
            /* Clear ADDR flag value in ISR register */
            LL_I2C_ClearFlag_ADDR(I2C1);
        }
    }
    /* Check NACK flag value in ISR register */
    else if (LL_I2C_IsActiveFlag_NACK(I2C1)) {
        /* End of Transfer */
        LL_I2C_ClearFlag_NACK(I2C1);
        i2c_idle_since_ms = HAL_GetTick();
        i2c_slave_state   = I2C_SLAVE_STATE_IDLE;
    }
    /* Check TXIS flag value in ISR register */
    else if (LL_I2C_IsActiveFlag_TXIS(I2C1)) {
        /* Call function Slave Ready to Transmit Callback */
        Slave_Ready_To_Transmit_Callback();
    }
    /* Check RXNE flag value in ISR register */
    else if (LL_I2C_IsActiveFlag_RXNE(I2C1)) {
        /* Call function Slave Reception Callback */
        Slave_Reception_Callback();
    }
    /* Check STOP flag value in ISR register */
    else if (LL_I2C_IsActiveFlag_STOP(I2C1)) {
        /* End of Transfer */
        LL_I2C_ClearFlag_STOP(I2C1);
        i2c_idle_since_ms = HAL_GetTick();

        /* Check TXE flag value in ISR register */
        if (!LL_I2C_IsActiveFlag_TXE(I2C1)) {
            /* Flush the TXDR register */
            LL_I2C_ClearFlag_TXE(I2C1);
        }

        /* Call function Slave Complete Callback */
        if (ubReceiveIndex) {
            i2c1_reset_send_data();
            Slave_Complete_Callback((uint8_t *)aReceiveBuffer, ubReceiveIndex);
        }
        ubReceiveIndex  = 0;
        i2c_slave_state = I2C_SLAVE_STATE_IDLE;
    }
    /* Check TXE flag value in ISR register */
    else if (!LL_I2C_IsActiveFlag_TXE(I2C1)) {
        /* Flush the TXDR register */
        LL_I2C_ClearFlag_TXE(I2C1);
        /* Do nothing */
        /* This Flag will be set by hardware when the TXDR register is empty */
        /* If needed, use LL_I2C_ClearFlag_TXE() interface to flush the TXDR register  */
    }
    /* USER CODE END I2C1_IRQn 0 */
    if (LL_I2C_IsActiveFlag_BERR(I2C1)) {
        LL_I2C_ClearFlag_BERR(I2C1);
        i2c1_reset();
    }
    if (LL_I2C_IsActiveFlag_ARLO(I2C1)) {
        LL_I2C_ClearFlag_ARLO(I2C1);
        i2c1_reset();
    }
    /* USER CODE BEGIN I2C1_IRQn 1 */
    /* USER CODE END I2C1_IRQn 1 */
}
