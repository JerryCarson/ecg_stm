#include "main.h"
#include "adc_handler.h"
#include <stdbool.h>

uint32_t DMAINT_DUR = 0;
uint32_t DRDYINT_DUR = 0;

adc_context adc1_ctx =
    {
        .dma_ctx.dma = DMA1,
        .dma_ctx.dmamux_ch = DMAMUX1_Channel2,
        .dma_ctx.RX_transfer_err = DMA_ISR_TEIF2,
        .dma_ctx.RX_transfer_cplt = DMA_ISR_TCIF2,
        .dma_ctx.RX_half_transfer_cplt = DMA_ISR_HTIF2,
        .dma_ctx.TX_transfer_err = DMA_ISR_TEIF3,
        .dma_ctx.TX_transfer_cplt = DMA_ISR_TCIF3,
        .dma_ctx.TX_half_transfer_cplt = DMA_ISR_HTIF3,
        .dma_ctx.rx_channel = DMA1_Channel2,
        .dma_ctx.tx_channel = DMA1_Channel3,
        .dma_ctx.rx_buffer = ADC1_rxbuf,
        .dma_ctx.tx_buffer = ADC1_txbuf,

        .drdy_irq = EXTI1_IRQn,

        .spi = SPI1,

        .start_port = START_1_GPIO_Port,
        .start_pin = START_1_Pin,

        .errs.DMA_Still_active = 0,
        .errs.DMA_Transfer_error = 0,
        .errs.DMA_Overrun = 0,
        .errs.SPI_Busy = 0,
        .errs.Samples_RB_overflow = 0,
        .errs.USB_Queue_full = 0,
        .errs.RX_Transfer_not_complete = 0,

        .data_type = DATA_SPI_1,
        .uplink_stream = &EXT_ADC1_Stream,

        .flags.ht_events = 0,
        .flags.tc_events = 0,
        .flags.ht_consumed = 0,
        .flags.tc_consumed = 0,

        .dmamux.EXTI_ID = 1,
        .dmamux.periph_ID = 11,

        .hw_streaming = false,
        .config2_active = 0x00U

};

adc_context adc2_ctx =
    {
        .dma_ctx.dma = DMA2,
        .dma_ctx.dmamux_ch = DMAMUX1_Channel9, // DMA2_Channel2 (SPI2_TX) mux; on G431 the same register was DMAMUX1_Channel7
        .dma_ctx.RX_transfer_err = DMA_ISR_TEIF1,
        .dma_ctx.RX_transfer_cplt = DMA_ISR_TCIF1,
        .dma_ctx.RX_half_transfer_cplt = DMA_ISR_HTIF1,
        .dma_ctx.TX_transfer_err = DMA_ISR_TEIF2,
        .dma_ctx.TX_transfer_cplt = DMA_ISR_TCIF2,
        .dma_ctx.TX_half_transfer_cplt = DMA_ISR_HTIF2,
        .dma_ctx.rx_channel = DMA2_Channel1,
        .dma_ctx.tx_channel = DMA2_Channel2,
        .dma_ctx.rx_buffer = ADC2_rxbuf,
        .dma_ctx.tx_buffer = ADC2_txbuf,

        .drdy_irq = EXTI9_5_IRQn,

        .spi = SPI2,

        .start_port = START_2_GPIO_Port,
        .start_pin = START_2_Pin,

        .errs.DMA_Still_active = 0,
        .errs.DMA_Transfer_error = 0,
        .errs.DMA_Overrun = 0,
        .errs.SPI_Busy = 0,
        .errs.Samples_RB_overflow = 0,
        .errs.USB_Queue_full = 0,
        .errs.RX_Transfer_not_complete = 0,

        .data_type = DATA_SPI_2,
        .uplink_stream = &EXT_ADC2_Stream,

        .flags.ht_events = 0,
        .flags.tc_events = 0,
        .flags.ht_consumed = 0,
        .flags.tc_consumed = 0,

        .dmamux.EXTI_ID = 9,
        .dmamux.periph_ID = 13,

        .hw_streaming = false,
        .config2_active = 0x00U

};

static const uint16_t ADC_setup_regs[] =
    {
        // 0x0260U,
        0x0358U,
        0x0400U,
        0x0500U,
        0x0614U,
        0x0708U,
        0x0800U,
        // 0x0908U
};

/**
 * @brief Stop the hardware-synchronized SPI-DMA capture in a safe way.
 * @details Disables new DMAMUX sync events and SPI DMA requests, waits for any
 *          in-flight 3-byte burst to finish, disables DMA channels and drains the
 *          SPI RX FIFO. After this call the SPI can be used in polling mode.
 * @note The SPI frame alignment may be broken if a burst was interrupted inside
 *       a frame; always follow with ADC_SendFrameReset_3Wire() or
 *       ADC_SendResetPattern() before issuing register commands.
 */
void ADC_DMA_Stop(adc_context *ctx)
{
    ctx->dma_ctx.dmamux_ch->CCR &= ~DMAMUX_CxCR_SE;
    __DSB();
    ctx->spi->CR2 &= ~(SPI_CR2_TXDMAEN | SPI_CR2_RXDMAEN);
    while (ctx->spi->SR & SPI_SR_BSY)
    {
    }
    ctx->dma_ctx.rx_channel->CCR &= ~DMA_CCR_EN;
    ctx->dma_ctx.tx_channel->CCR &= ~DMA_CCR_EN;
    __DSB();
    // Let any stray request that slipped through finish and drain the RX FIFO
    while (ctx->spi->SR & SPI_SR_BSY)
    {
    }
    while (ctx->spi->SR & SPI_SR_RXNE)
    {
        (void)ctx->spi->DR;
    }
}

/**
 * @brief Re-arm DMA channels and enable hardware-synchronized capture.
 * @details Resets the TX/RX DMA pointers (RX ring starts at buffer[0], TX burst
 *          is 3 bytes), clears stale DMA flags/ready flags, reprograms DMAMUX
 *          (this also resets its internal sync request counter) and re-enables
 *          the SPI DMA requests.
 */
void ADC_DMA_Restart(adc_context *ctx)
{
    ctx->dma_ctx.tx_channel->CPAR = (uint32_t)&ctx->spi->DR;
    ctx->dma_ctx.tx_channel->CMAR = (uint32_t)ctx->dma_ctx.tx_buffer;
    ctx->dma_ctx.tx_channel->CNDTR = 3U;
    ctx->dma_ctx.rx_channel->CPAR = (uint32_t)&ctx->spi->DR;
    ctx->dma_ctx.rx_channel->CMAR = (uint32_t)ctx->dma_ctx.rx_buffer;
    ctx->dma_ctx.rx_channel->CNDTR = BUFSIZE;

    const uint32_t flags_mask = ctx->dma_ctx.RX_transfer_cplt |
                                ctx->dma_ctx.RX_half_transfer_cplt |
                                ctx->dma_ctx.RX_transfer_err |
                                ctx->dma_ctx.TX_transfer_cplt |
                                ctx->dma_ctx.TX_half_transfer_cplt |
                                ctx->dma_ctx.TX_transfer_err;
    ctx->dma_ctx.dma->IFCR = flags_mask;
    ctx->flags.ht_events = 0;
    ctx->flags.tc_events = 0;
    ctx->flags.ht_consumed = 0;
    ctx->flags.tc_consumed = 0;

    __DSB();
    ctx->dma_ctx.rx_channel->CCR |= DMA_CCR_EN;
    ctx->dma_ctx.tx_channel->CCR |= DMA_CCR_EN;
    __DSB();
    ctx->dma_ctx.dmamux_ch->CCR = (ctx->dmamux.periph_ID << DMAMUX_CxCR_DMAREQ_ID_Pos) |
                                  (ctx->dmamux.EXTI_ID << DMAMUX_CxCR_SYNC_ID_Pos) |
                                  (2U << DMAMUX_CxCR_SPOL_Pos) |
                                  (2U << DMAMUX_CxCR_NBREQ_Pos) |
                                  DMAMUX_CxCR_SE;
    __DSB();
    ctx->spi->CR2 |= (SPI_CR2_TXDMAEN | SPI_CR2_RXDMAEN);
}

/**
 * @brief 3-wire SPI frame reset (SBAS946 8.5.9.1).
 * @details Sends 63 consecutive ones followed by one zero (64 SCLK). The 65th
 *          SCLK starts a new SPI frame. Restores frame synchronization after an
 *          interrupted DMA burst without resetting the ADC registers.
 * @note SPI must be in polling mode (DMA requests disabled).
 */
void ADC_SendFrameReset_3Wire(adc_context *ctx)
{
    while (ctx->spi->SR & SPI_SR_BSY)
    {
    }
    while (ctx->spi->SR & SPI_SR_RXNE)
    {
        (void)ctx->spi->DR;
    }

    for (uint8_t i = 0; i < 7U; i++)
    {
        while (!(ctx->spi->SR & SPI_SR_TXE))
        {
        }
        *(__IO uint8_t *)&ctx->spi->DR = 0xFFU;
    }
    while (!(ctx->spi->SR & SPI_SR_TXE))
    {
    }
    *(__IO uint8_t *)&ctx->spi->DR = 0xFEU; // 7 ones + 0: total 63 ones then one zero

    while (ctx->spi->SR & SPI_SR_BSY)
    {
    }
    for (uint32_t i = 0; i < 1700U; i++)
    {
        __NOP();
    }
    while (ctx->spi->SR & SPI_SR_RXNE)
    {
        (void)ctx->spi->DR;
    }
}

/**
 * @brief Reset ADS127L11 by SPI input pattern (SBAS946 8.4.5.3, Pattern 1).
 * @details Sends 1023 consecutive ones + one zero. This pattern resets the ADC in
 *          both 3- and 4-wire modes. After the reset the ADC samples the CS pin:
 *          CS held low (no-CS hardware wiring) selects 3-wire SPI mode, and the
 *          SCLK frame counter is aligned to the next frame.
 * @note SPI must be in polling mode (DMA requests disabled).
 */
static void ADC_SendResetPattern(adc_context *ctx)
{
    while (ctx->spi->SR & SPI_SR_BSY)
    {
    }

    while (ctx->spi->SR & SPI_SR_RXNE)
    {
        (void)ctx->spi->DR;
    }

    for (uint16_t i = 0; i < 127U; i++)
    {
        while (!(ctx->spi->SR & SPI_SR_TXE))
        {
        }
        *(__IO uint8_t *)&ctx->spi->DR = 0xFFU;
    }

    while (!(ctx->spi->SR & SPI_SR_TXE))
    {
    }
    *(__IO uint8_t *)&ctx->spi->DR = 0xFEU; // 7 ones + 0: total 1023 ones then one zero

    while (ctx->spi->SR & SPI_SR_BSY)
    {
    }

    for (uint32_t i = 0; i < 1700U; i++)
    {
        __NOP();
    }

    while (ctx->spi->SR & SPI_SR_RXNE)
    {
        (void)ctx->spi->DR;
    }
}

/**
 * @brief Select 3-wire SPI mode and align frames at startup.
 * @details The ADS127L11 enters 3-wire mode only if CS is LOW when the SPI /
 *          power-on reset finishes (SBAS946 8.5.9). At MCU power-up PC4/PC6 are
 *          high-impedance until MX_GPIO_Init drives them low, so the ADC may
 *          come up in 4-wire mode and ignore all commands while CS is held LOW
 *          (register reads return zeros). Sending the 1023-ones + 0 reset
 *          pattern in polling mode resets the ADC, re-samples CS = LOW and
 *          selects 3-wire mode, leaving the ADC in its reset configuration
 *          (start/stop mode, no conversions while START is LOW).
 * @note Call after ADS127L11_HardwareSync_Init(), once SPI is configured.
 */
void ADC_Init3Wire(adc_context *ctx)
{
    ADC_DMA_Stop(ctx);
    ADC_SendResetPattern(ctx);
    ADC_DMA_Restart(ctx);
}

/**
 * @brief Остановить поток с внешнего АЦП: перевести ADS127L11 в режим start/stop.
 * @details В synchronized-режиме (CONFIG2 = 0x14) АЦП преобразует непрерывно и
 *          не реагирует на пин START, поэтому одного START = LOW недостаточно.
 *          Записывает CONFIG2 = 0x04 (SPEED_MODE=1 — low-speed, START_MODE=00b —
 *          start/stop), после чего при START = LOW DRDY перестаёт идти и поток
 *          останавливается. DMA остаётся вооружённым: после START = HIGH
 *          (команды READ_*) преобразования и поток возобновляются.
 * @note Перед вызовом пин START должен быть переведён в LOW.
 */
void ADC_StopStream(adc_context *ctx)
{
    ADC_DMA_Stop(ctx);
    ADC_SendFrameReset_3Wire(ctx);
    ADC_SendCommand(ctx, 0x06U, 0x04U); // CONFIG2: low-speed + start/stop
    ADC_DMA_Restart(ctx);
}

void ADC_setup(adc_context *ctx)
{
    ADC_DMA_Stop(ctx);

    // Full SPI reset pattern: brings the ADC into 3-wire mode (CS is low) and
    // aligns frames even if the previous DMA burst was cut in the middle.
    ADC_SendResetPattern(ctx);

    for (uint16_t i = 0; i < sizeof(ADC_setup_regs) / sizeof(*ADC_setup_regs); i++)
    {
        const uint8_t reg = (uint8_t)((ADC_setup_regs[i] >> 8) & 0xFFU);
        const uint8_t val = (uint8_t)(ADC_setup_regs[i] & 0xFFU);
        ADC_SendCommand(ctx, reg, val);
        if (reg == 0x06U)
        {
            ctx->config2_active = val; /* запоминаем рабочий CONFIG2 для повторного старта */
        }
    }

    while (ctx->spi->SR & SPI_SR_BSY)
    {
    }
    while (ctx->spi->SR & SPI_SR_RXNE)
    {
        (void)ctx->spi->DR;
    }

    ADC_DMA_Restart(ctx);
}

RAMFUNC void ADC_ProcessReady(adc_context *ctx)
{
    uint32_t ht = ctx->flags.ht_events;
    uint32_t ht_done = ctx->flags.ht_consumed;
    if (ht != ht_done)
    {
        uint32_t pending = ht - ht_done;
        if (pending > 1U)
        {
            ctx->errs.DMA_Overrun += pending - 1U;
        }
        ctx->flags.ht_consumed = ht;
        process_dma_chunk(ctx, &ctx->dma_ctx.rx_buffer[0], HALF_BUFSIZE);
    }

    uint32_t tc = ctx->flags.tc_events;
    uint32_t tc_done = ctx->flags.tc_consumed;
    if (tc != tc_done)
    {
        uint32_t pending = tc - tc_done;
        if (pending > 1U)
        {
            ctx->errs.DMA_Overrun += pending - 1U;
        }
        ctx->flags.tc_consumed = tc;
        process_dma_chunk(ctx, &ctx->dma_ctx.rx_buffer[BUFSIZE / 2], HALF_BUFSIZE);
    }
}

void ADC_SendCommand(adc_context *ctx, uint8_t cmd, uint8_t data)
{
    // ctx->dma_ctx.rx_channel->CCR &= ~DMA_CCR_EN;
    // ctx->dma_ctx.tx_channel->CCR &= ~DMA_CCR_EN;

    while (ctx->spi->SR & SPI_SR_BSY)
        ;

    while (ctx->spi->SR & SPI_SR_RXNE)
    {
        (void)ctx->spi->DR;
    }

    while (!(ctx->spi->SR & SPI_SR_TXE))
        ;
    *(__IO uint8_t *)&ctx->spi->DR = 0x00;

    // for (size_t i = 0; i < 200; i++)
    // {
    //     __NOP();
    // }

    while (!(ctx->spi->SR & SPI_SR_TXE))
        ;
    *(__IO uint8_t *)&ctx->spi->DR = cmd + 0x80U; // Отправляем первый байт (Команда)

    // for (size_t i = 0; i < 200; i++)
    // {
    //     __NOP();
    // }

    // Ждем готовности для следующего байта
    while (!(ctx->spi->SR & SPI_SR_TXE))
        ;
    *(__IO uint8_t *)&ctx->spi->DR = data; // Отправляем второй байт (Данные/байт-заполнитель)

    // Ждем окончания всей транзакции перед тем как идти дальше
    while (ctx->spi->SR & SPI_SR_BSY)
        ;

    for (size_t i = 0; i < 200; i++)
    {
        __NOP();
    }
    // ctx->dma_ctx.rx_channel->CCR |= DMA_CCR_EN;
    // ctx->dma_ctx.tx_channel->CCR |= DMA_CCR_EN;
}
