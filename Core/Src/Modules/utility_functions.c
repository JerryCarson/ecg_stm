#include "utility_functions.h"

/** @brief Перевести внешний ADC в состояние «поток включён/выключен».
 *  @details Фактическое включение потока = START + режим АЦП:
 *           - включение: вернуть рабочий CONFIG2 (config2_active), затем START = HIGH;
 *             ADC_StopStream() при выключении записал CONFIG2 = 0x04 (low-speed +
 *             start/stop), поэтому без возврата CONFIG2 АЦП стартовал бы на пониженной
 *             скорости (50 kSPS вместо рабочей);
 *           - выключение: START = LOW + ADC_StopStream() (перевод АЦП в
 *             start/stop, CONFIG2 = 0x04): в synchronized-режиме одного
 *             уровня START недостаточно.
 *           DMA при этом остаётся вооружённым — поток режет сам АЦП,
 *           переставая генерировать DRDY (синхрособытия DMAMUX).
 */
static void set_ext_adc_streaming(adc_context *ctx, bool on)
{
    if (on)
    {
        ADC_DMA_Stop(ctx);
        ADC_SendFrameReset_3Wire(ctx);
        ADC_SendCommand(ctx, 0x06U, ctx->config2_active);
        ADC_DMA_Restart(ctx);
        ctx->start_port->BSRR = ctx->start_pin;
        ctx->hw_streaming = (bool)true;
    }
    else
    {
        ctx->start_port->BSRR = (uint32_t)ctx->start_pin << 16U; // Pull START LOW
        ADC_StopStream(ctx);
        ctx->hw_streaming = (bool)false;
    }
}

/**
 * @brief Согласователь аналогового тракта: приводит железо к запрошенному состоянию.
 * @details Единственная точка, где применяются acq_request/dac_request,
 *          записанные обработчиками команд. Вызывается в главном цикле;
 *          тяжёлые операции (SPI-сессия ADC_StopStream, старт/стоп TIM/DAC)
 *          выполняются только при смене состояния — повторный вызов без
 *          изменений ничего не делает.
 */
void analog_reconcile(void)
{
    /* --- DAC: ортогональная подсистема, независимая от режима сбора --- */
    if (dac_request != analog_status.dac_running)
    {
        if (dac_request)
        {
            if (HAL_DAC_Start_DMA(&hdac1, DAC_CHANNEL_1, (const uint32_t *)(void *)sine_wave,
                                  SINE_WAVE_SAMPLES, DAC_ALIGN_12B_R) != HAL_OK)
            {
                Error_Handler();
            }
            if (HAL_TIM_Base_Start(&htim6) != HAL_OK)
            {
                Error_Handler();
            }
            analog_status.dac_running = (bool)true;
        }
        else
        {
            if (HAL_TIM_Base_Stop(&htim6) != HAL_OK)
            {
                Error_Handler();
            }
            if (HAL_DAC_Stop_DMA(&hdac1, DAC_CHANNEL_1) != HAL_OK)
            {
                Error_Handler();
            }
            analog_status.dac_running = (bool)false;
        }
    }

    /* --- Внутренний ADC (ЭКГ): фактическое включение = таймер TIM7.
           Гейтить пакеты в ADC-колбэках не нужно — нет таймера, нет и конверсий. --- */
    const bool ecg_on = (acq_request == ACQ_MODE_ECG) || ecg_request;
    if (ecg_on != analog_status.ecg_running)
    {
        if (ecg_on)
        {
            if (HAL_TIM_Base_Start(&htim7) != HAL_OK)
            {
                Error_Handler();
            }
            analog_status.ecg_running = (bool)true;
        }
        else
        {
            if (HAL_TIM_Base_Stop(&htim7) != HAL_OK)
            {
                Error_Handler();
            }
            analog_status.ecg_running = (bool)false;
        }
    }

    /* --- Внешние ADC: фактическое включение = START + режим АЦП --- */
    const bool ext1_on = (acq_request == ACQ_MODE_EXT_I) || (acq_request == ACQ_MODE_EXT_BOTH);
    const bool ext2_on = (acq_request == ACQ_MODE_EXT_II) || (acq_request == ACQ_MODE_EXT_BOTH);

    if (ext1_on != adc1_ctx.hw_streaming)
    {
        set_ext_adc_streaming(&adc1_ctx, ext1_on);
    }
    if (ext2_on != adc2_ctx.hw_streaming)
    {
        set_ext_adc_streaming(&adc2_ctx, ext2_on);
    }

    /* --- Факт приведён в соответствие с запросом --- */
    acq_active = acq_request;

    /* При полном останове сбрасываем накопленные пакеты, чтобы поток прекратился сразу */
    if (acq_active == ACQ_MODE_OFF)
    {
        EXT_ADC1_Stream.queueHead = 0U;
        EXT_ADC1_Stream.queueTail = 0U;
        EXT_ADC2_Stream.queueHead = 0U;
        EXT_ADC2_Stream.queueTail = 0U;
    }
}

Uplink_Packet create_packet(StreamDataType t, uint16_t len)
{
    Uplink_Packet s = {
        .fields.header = 0xAA,
        .fields.dataType = t,
        .fields.lenMSB = (uint8_t)(((len) >> 8) & 0xFF),
        .fields.lenLSB = (uint8_t)(len & 0xFF)};
    return s;
}

void GenerateSineWave(uint16_t *array)
{
    for (uint16_t i = 0U; i < SINE_WAVE_SAMPLES; i++)
    {
        // Phase starts at -pi/2 so the table spans exactly 0..DAC_RESOLUTION (0..VREF).
        const double pi = 3.14159265358979323846;
        double angle = (2.0 * pi * (double)i) / (double)SINE_WAVE_SAMPLES - (pi / 2.0);

        double sine = sin(angle);

        // shift from [-1,1] to [0,1]
        // sine = (sine + 1.25) / 2.28;
        sine = (sine + 1.0) / 2.0;

        // scale to DAC range (round to nearest code)
        array[i] = (uint16_t)(sine * DAC_RESOLUTION + 0.5);
    }
}

void ADS127L11_HardwareSync_Init(adc_context *ctx)
{
    ctx->dma_ctx.rx_channel->CCR &= ~DMA_CCR_EN;
    ctx->dma_ctx.tx_channel->CCR &= ~DMA_CCR_EN;
    ctx->spi->CR1 &= ~SPI_CR1_SPE;
    // 3. SPI1 - Настройка Master Mode 1 и FIFO
    ctx->spi->CR1 = SPI_CR1_MSTR | SPI_CR1_SSM | SPI_CR1_SSI;
    ctx->spi->CR1 |= SPI_CR1_CPHA;

    // DS = 7 (8-bit), FRXTH = 1 (8-bit threshold), TXDMAEN/RXDMAEN
    ctx->spi->CR2 = (7 << SPI_CR2_DS_Pos) | SPI_CR2_FRXTH | SPI_CR2_TXDMAEN | SPI_CR2_RXDMAEN;
    ctx->spi->CR1 &= ~(SPI_CR1_BR_Msk);
    ctx->spi->CR1 |= (3 << SPI_CR1_BR_Pos);
    ctx->spi->CR1 |= SPI_CR1_SPE;

    // 4. DMA1 Channel 2 (TX - Управляется DMAMUX)
    ctx->dma_ctx.tx_channel->CPAR = (uint32_t)&ctx->spi->DR;
    ctx->dma_ctx.tx_channel->CMAR = (uint32_t)ctx->dma_ctx.tx_buffer;
    ctx->dma_ctx.tx_channel->CNDTR = 3;
    ctx->dma_ctx.tx_channel->CCR = DMA_CCR_DIR | DMA_CCR_MINC | DMA_CCR_CIRC;

    // 5. DMAMUX1 Channel 2 (связан с DMA1 Channel 3)
    ctx->dma_ctx.dmamux_ch->CCR = (ctx->dmamux.periph_ID << DMAMUX_CxCR_DMAREQ_ID_Pos) | // SPI1_TX
                                  (ctx->dmamux.EXTI_ID << DMAMUX_CxCR_SYNC_ID_Pos) |     // EXTI10
                                  (2 << DMAMUX_CxCR_SPOL_Pos) |                          // Falling Edge
                                  (2 << DMAMUX_CxCR_NBREQ_Pos) |                         // 3 requests
                                  DMAMUX_CxCR_SE;                                        // Sync Enable

    // 6. DMA1 Channel 1 (RX)
    ctx->dma_ctx.rx_channel->CPAR = (uint32_t)&ctx->spi->DR;
    ctx->dma_ctx.rx_channel->CMAR = (uint32_t)ctx->dma_ctx.rx_buffer;
    ctx->dma_ctx.rx_channel->CNDTR = BUFSIZE;
    ctx->dma_ctx.rx_channel->CCR = DMA_CCR_MINC | DMA_CCR_CIRC | DMA_CCR_TCIE | DMA_CCR_HTIE;

    // Активация каналов
    ctx->dma_ctx.tx_channel->CCR |= DMA_CCR_EN;
    ctx->dma_ctx.rx_channel->CCR |= DMA_CCR_EN;
}