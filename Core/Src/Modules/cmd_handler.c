#include "cmd_handler.h"
#include "adc_handler.h"
#include "usbd_cdc_if.h"
#include "uplink_buffer.h"
#include "utility_functions.h"

const CommandEntry cmd_table[] = {
    {RESET_LATCHES, enable_dac_and_ecg},
    {STOP_ALL_ANALOG, stop_all},
    {EXT_ADC_RST_CFG, EXT_ADC_RST_RECONFIG},
    {EN_DAC, enable_internal_DAC},
    {READ_ALL_CHANNELS, enable_both_external_ADC},
    {READ_I_CH_ONLY, enable_external_ADC_I},
    {READ_II_CH_ONLY, enable_external_ADC_II},
    {READ_ECG_ONLY, read_ecg_only},
    {IGNORE_LO_DISRUPT, ignore_LO_disrupt},
    {DISIGNORE_LO_DISRUPT, disignore_LO_disrupt},
    {TEST_SEND_SPI_DATA, test_send_spi_data},
    {EXT_ADC_TM_REQUEST, ext_adc_TM_request},
    {CONFIG_EXT_ADC_I, config_ext_adc_I},
    {CONFIG_EXT_ADC_II, config_ext_adc_II},
    {FRAME_RESET, ADC_FrameReset_3Wire},
    {TOGGLE_A2, toggle_a2},
    {TOGGLE_A3, toggle_a3},
    {SWITCH_TM_REQUEST, switches_TM_request},
    {ERRORS_TM_REQUEST, errors_TM_request},
    {ANALOG_STATUS_TM_REQUEST, analog_status_TM_request}};

#define CONF_REGS_AMOUNT 13
#define FIRST_CONF_REG_ADDR 0x03U
uint8_t ext_adc_configs[CONF_REGS_AMOUNT] = {0};

static void disable_IRQs(adc_context *ctx)
{
    NVIC_DisableIRQ(ctx->drdy_irq);
}

static void enable_IRQs(adc_context *ctx)
{
    NVIC_EnableIRQ(ctx->drdy_irq);
}

void ADC_FrameReset_3Wire(void)
{
    ADC_DMA_Stop(&adc1_ctx);
    ADC_SendFrameReset_3Wire(&adc1_ctx);
    ADC_DMA_Restart(&adc1_ctx);
}

void toggle_a2(void)
{
    HAL_GPIO_TogglePin(SWITCH_A2_GPIO_Port, SWITCH_A2_Pin);
}

void toggle_a3(void)
{
    HAL_GPIO_TogglePin(SWITCH_A3_GPIO_Port, SWITCH_A3_Pin);
}

#define SWITCH_TM_PAYLOAD_LEN 2U
#define ERRORS_TM_PAYLOAD_LEN 40U // 10 x uint32 little-endian
#define ANALOG_STATUS_PAYLOAD_LEN 6U

static void finalize_packet_crc(Uplink_Packet *pkt, uint16_t payload_len)
{
    CRC->CR |= CRC_CR_RESET;
    while ((CRC->CR & CRC_CR_RESET) != 0U)
    {
    };
    for (uint8_t i = 0U; i < HEADER_SIZE; i++)
    {
        *(__IO uint8_t *)&CRC->DR = pkt->raw[i];
    }
    for (uint16_t i = 0U; i < payload_len; i++)
    {
        *(__IO uint8_t *)&CRC->DR = pkt->fields.payload[i];
    }
    pkt->raw[HEADER_SIZE + payload_len] = (uint8_t)CRC->DR;
}

static void put_u32_le(uint8_t *dst, uint32_t value)
{
    dst[0] = (uint8_t)(value & 0xFFU);
    dst[1] = (uint8_t)((value >> 8U) & 0xFFU);
    dst[2] = (uint8_t)((value >> 16U) & 0xFFU);
    dst[3] = (uint8_t)((value >> 24U) & 0xFFU);
}

void switches_TM_request(void)
{
    Uplink_Packet pkt = create_packet(DATA_TM_SWITCHES, SWITCH_TM_PAYLOAD_LEN);
    pkt.fields.payload[0] = (SWITCH_A2_GPIO_Port->ODR & SWITCH_A2_Pin) ? 1U : 0U;
    pkt.fields.payload[1] = (SWITCH_A3_GPIO_Port->ODR & SWITCH_A3_Pin) ? 1U : 0U;

    finalize_packet_crc(&pkt, SWITCH_TM_PAYLOAD_LEN);
    pushPacket(&EXT_ADC1_Stream, &pkt);
}

void errors_TM_request(void)
{
    static Uplink_Packet pkt;
    pkt = create_packet(DATA_TM_ERRORS, ERRORS_TM_PAYLOAD_LEN);

    Uplink_ErrorCounters counters;
    Uplink_GetErrorCounters(&counters);

    uint32_t values[ERRORS_TM_PAYLOAD_LEN / 4U];
    values[0] = HAL_GetTick();
    values[1] = adc1_ctx.errs.USB_Queue_full;
    values[2] = adc2_ctx.errs.USB_Queue_full;
    values[3] = adc1_ctx.errs.DMA_Overrun;
    values[4] = adc2_ctx.errs.DMA_Overrun;
    values[5] = adc1_ctx.errs.DMA_Transfer_error;
    values[6] = adc2_ctx.errs.DMA_Transfer_error;
    values[7] = counters.cdc_tx_errors;
    values[8] = counters.push_queue_full;
    values[9] = counters.mps_errors;

    for (uint32_t i = 0U; i < ERRORS_TM_PAYLOAD_LEN / 4U; i++)
    {
        put_u32_le(&pkt.fields.payload[i * 4U], values[i]);
    }

    finalize_packet_crc(&pkt, ERRORS_TM_PAYLOAD_LEN);
    pushPacket(&DIAG_Stream, &pkt);
}

void analog_status_TM_request(void)
{
    Uplink_Packet pkt = create_packet(DATA_TM_ANALOG_STATUS, ANALOG_STATUS_PAYLOAD_LEN);
    pkt.fields.payload[0] = (uint8_t)acq_active;
    pkt.fields.payload[1] = analog_status.dac_running ? 1U : 0U;
    pkt.fields.payload[2] = analog_status.ecg_running ? 1U : 0U;
    pkt.fields.payload[3] = analog_status.lo_disrupt_ignored ? 1U : 0U;
    pkt.fields.payload[4] = (SWITCH_A2_GPIO_Port->ODR & SWITCH_A2_Pin) ? 1U : 0U;
    pkt.fields.payload[5] = (SWITCH_A3_GPIO_Port->ODR & SWITCH_A3_Pin) ? 1U : 0U;

    finalize_packet_crc(&pkt, ANALOG_STATUS_PAYLOAD_LEN);
    pushPacket(&DIAG_Stream, &pkt);
}

static uint8_t ADC_ReadRegisterBlocking(adc_context *ctx, uint8_t reg_addr)
{
    uint8_t reg_value = 0;

    while (ctx->spi->SR & SPI_SR_BSY)
        ;
    // 1. Приостанавливаем DMA, чтобы избежать конфликта за регистр DR [5, 6]
    // ctx->dma_ctx.rx_channel->CCR &= ~DMA_CCR_EN; // Отключаем TX
    // ctx->dma_ctx.tx_channel->CCR &= ~DMA_CCR_EN; // Отключаем RX

    // 2. Очищаем мусор из FIFO SPI [7]
    while (ctx->spi->SR & SPI_SR_RXNE)
    {
        (void)ctx->spi->DR;
    }

    // // 3. Ждем готовности АЦП (спад DRDY на PA0) [8]
    // while (GPIOA->IDR & GPIO_IDR_ID0)
    //     ; // Ждем HIGH (если вдруг еще не поднялся)
    // while (!(GPIOA->IDR & GPIO_IDR_ID0))
    //     ; // Ждем спада в LOW

    while (!(ctx->spi->SR & SPI_SR_TXE))
        ;
    *(__IO uint8_t *)&ctx->spi->DR = 0x00;

    while (ctx->spi->SR & SPI_SR_RXNE)
    {
        (void)ctx->spi->DR;
    }

    while (!(ctx->spi->SR & SPI_SR_TXE))
        ;
    *(__IO uint8_t *)&ctx->spi->DR = (0x40 | (reg_addr & 0x0F));

    while (ctx->spi->SR & SPI_SR_RXNE)
    {
        (void)ctx->spi->DR;
    }

    while (!(ctx->spi->SR & SPI_SR_TXE))
        ;
    *(__IO uint8_t *)&ctx->spi->DR = 0x00;

    while (ctx->spi->SR & SPI_SR_RXNE)
    {
        (void)ctx->spi->DR;
    }

    // Ждем окончания транзакции [9]
    while (!(ctx->spi->SR & SPI_SR_TXE))
        ;
    while (ctx->spi->SR & SPI_SR_BSY)
        ;

    // Очищаем FIFO от пришедшего в ответ сэмпла (он нам не нужен)
    while (ctx->spi->SR & SPI_SR_RXNE)
    {
        (void)ctx->spi->DR;
    }

    for (size_t i = 0; i < 20; i++)
    {
        __NOP();
    }
    // 6. КАДР 2: Отправляем dummy-байты, чтобы "вытолкнуть" данные из АЦП [10]
    // *(__IO uint16_t *)&ctx->spi->DR = 0x0000;

    while (!(ctx->spi->SR & SPI_SR_TXE))
        ;
    *(__IO uint8_t *)&ctx->spi->DR = 0x00;

    while (!(ctx->spi->SR & SPI_SR_RXNE))
        ;

    uint8_t rx_data = *(__IO uint8_t *)&ctx->spi->DR;
    reg_value = (uint8_t)(rx_data & 0xFF);

    while (!(ctx->spi->SR & SPI_SR_TXE))
        ;
    *(__IO uint8_t *)&ctx->spi->DR = 0x00;

    while (!(ctx->spi->SR & SPI_SR_RXNE))
        ;

    while (ctx->spi->SR & SPI_SR_RXNE)
    {
        (void)ctx->spi->DR;
    }
    // for (size_t i = 0; i < 20; i++)
    // {
    //     __NOP();
    // }
    while (!(ctx->spi->SR & SPI_SR_TXE))
        ;
    *(__IO uint8_t *)&ctx->spi->DR = 0x00;

    while (!(ctx->spi->SR & SPI_SR_RXNE))
        ;

    while (ctx->spi->SR & SPI_SR_RXNE)
    {
        (void)ctx->spi->DR;
    }
    // rx_data = *(__IO uint8_t *)&ctx->spi->DR;
    // reg_value = (uint8_t)(rx_data & 0xFF);

    // 8. Возвращаем систему в автоматический режим
    // ctx->dma_ctx.rx_channel->CCR |= DMA_CCR_EN;
    // ctx->dma_ctx.tx_channel->CCR |= DMA_CCR_EN;

    return reg_value;
}

void config_ext_adc_I()
{
    adc_context *ctx = &adc1_ctx;
    ADC_DMA_Stop(ctx);
    ADC_SendFrameReset_3Wire(ctx);
    for (size_t i = 0; i < CONF_REGS_AMOUNT; i++)
    {
        if (ext_adc_configs[i] != 0xFF)
        {
            ADC_SendCommand(ctx, i + FIRST_CONF_REG_ADDR, ext_adc_configs[i]);
            if ((i + FIRST_CONF_REG_ADDR) == 0x06U)
            {
                ctx->config2_active = ext_adc_configs[i]; /* запомнить рабочий CONFIG2 */
            }
        }
    }

    ADC_DMA_Restart(ctx);
}

void config_ext_adc_II() // TODO дописать как в I
{
    adc_context *ctx = &adc2_ctx;
    ADC_DMA_Stop(ctx);
    ADC_SendFrameReset_3Wire(ctx);
    for (size_t i = 0; i < CONF_REGS_AMOUNT; i++)
    {
        if (ext_adc_configs[i] != 0xFF)
        {
            ADC_SendCommand(ctx, i + FIRST_CONF_REG_ADDR, ext_adc_configs[i]);
            if ((i + FIRST_CONF_REG_ADDR) == 0x06U)
            {
                ctx->config2_active = ext_adc_configs[i]; /* запомнить рабочий CONFIG2 */
            }
        }
    }

    ADC_DMA_Restart(ctx);
}

void ext_adc_TM_request(void)
{
    ADC_DMA_Stop(&adc1_ctx);
    ADC_SendFrameReset_3Wire(&adc1_ctx);

    Uplink_Packet pkt = create_packet(DATA_TM_I_ADC, (uint16_t)ADC_TM_REGS);
    CRC->CR |= CRC_CR_RESET;
    while ((CRC->CR & CRC_CR_RESET) != 0U)
    {
    };
    *(__IO uint8_t *)&CRC->DR = (uint8_t)pkt.raw[0];
    *(__IO uint8_t *)&CRC->DR = (uint8_t)pkt.raw[1];
    *(__IO uint8_t *)&CRC->DR = (uint8_t)pkt.raw[2];
    *(__IO uint8_t *)&CRC->DR = (uint8_t)pkt.raw[3];
    for (uint8_t i = 0U; i < ADC_TM_REGS; i++)
    {
        adc_telemetry.adc1_reg_data[i] = ADC_ReadRegisterBlocking(&adc1_ctx, i);
        *(__IO uint8_t *)&CRC->DR = adc_telemetry.adc1_reg_data[i];
        pkt.fields.payload[i] = adc_telemetry.adc1_reg_data[i];
        // adc_telemetry.adc2_reg_data[i] = ADC_ReadRegisterBlocking(&adc2_ctx, i); //TODO вернуть
    }
    pkt.raw[HEADER_SIZE+ADC_TM_REGS] = (uint8_t)CRC->DR;
    // (void)memcpy(&pkt.data, adc_telemetry.adc1_reg_data, ADC_TM_REGS);
    pushPacket(&EXT_ADC1_Stream, &pkt);

    ADC_DMA_Restart(&adc1_ctx);

    //=================================================================================================
    ADC_DMA_Stop(&adc2_ctx);
    ADC_SendFrameReset_3Wire(&adc2_ctx);

    Uplink_Packet pkt1 = create_packet(DATA_TM_II_ADC, (uint16_t)ADC_TM_REGS);
    CRC->CR |= CRC_CR_RESET;
    while ((CRC->CR & CRC_CR_RESET) != 0U)
    {
    };
    *(__IO uint8_t *)&CRC->DR = (uint8_t)pkt1.raw[0];
    *(__IO uint8_t *)&CRC->DR = (uint8_t)pkt1.raw[1];
    *(__IO uint8_t *)&CRC->DR = (uint8_t)pkt1.raw[2];
    *(__IO uint8_t *)&CRC->DR = (uint8_t)pkt1.raw[3];
    for (uint8_t i = 0U; i < ADC_TM_REGS; i++)
    {
        adc_telemetry.adc2_reg_data[i] = ADC_ReadRegisterBlocking(&adc2_ctx, i);
        *(__IO uint8_t *)&CRC->DR = adc_telemetry.adc2_reg_data[i];
        pkt1.fields.payload[i] = adc_telemetry.adc2_reg_data[i];
        // adc_telemetry.adc2_reg_data[i] = ADC_ReadRegisterBlocking(&adc2_ctx, i); //TODO вернуть
    }
    pkt1.raw[HEADER_SIZE + ADC_TM_REGS] = (uint8_t)CRC->DR;
    // (void)memcpy(&pkt1.data, adc_telemetry.adc1_reg_data, ADC_TM_REGS);
    pushPacket(&EXT_ADC2_Stream, &pkt1);

    ADC_DMA_Restart(&adc2_ctx);

    usb_ready = true;

    // packet = create_packet(DATA_TM_II_ADC, (uint16_t)ADC_TM_REGS);
    // (void)memcpy(&packet.data, adc_telemetry.adc2_reg_data, ADC_TM_REGS);
    // pushPacket(&EXT_ADC2_Stream, &packet);
}

void enable_dac_and_ecg(void)
{
    /* Бывшая RESET_LATCHES: в старом коде снимала все защёлки, что фактически
       включало DAC и внутренний ADC (внешние не стартовали — START никто не
       поднимал). В новой модели «включить всё» = DAC + ЭКГ. */
    acq_request = ACQ_MODE_ECG;
    dac_request = (bool)true;
    ecg_request = (bool)false; /* ЭКГ ведёт acq_request, отдельный флаг не нужен */
    analog_status.lo_disrupt_ignored = (bool)false; /* как в старом reset_latches() */
}

void EXT_ADC_RST_RECONFIG(void)
{
    ADC_setup(&adc1_ctx);
    ADC_setup(&adc2_ctx);

    /* После ADC_setup() оба АЦП в synchronized-режиме (CONFIG2 = 0x14) и
       преобразуют непрерывно независимо от START — так же вёл себя старый код.
       Фиксируем факт и запрашиваем режим EXT_BOTH, чтобы analog_reconcile()
       не гасил поток, который команда только что запустила. */
    adc1_ctx.hw_streaming = (bool)true;
    adc2_ctx.hw_streaming = (bool)true;
    acq_request = ACQ_MODE_EXT_BOTH;
}

void set_analog_state(uint8_t mask)
{
    dac_request = (mask & AQ_DAC) != 0U;
    ecg_request = (mask & AQ_ECG) != 0U;
    if ((mask & AQ_EXT1) && (mask & AQ_EXT2))
        acq_request = ACQ_MODE_EXT_BOTH;
    else if (mask & AQ_EXT1)
        acq_request = ACQ_MODE_EXT_I;
    else if (mask & AQ_EXT2)
        acq_request = ACQ_MODE_EXT_II;
    else
        acq_request = ACQ_MODE_OFF;
}

void stop_all(void)
{
    /* Команда только выражает намерение; железо переводит analog_reconcile()
       в главном цикле: START в LOW, ADC_StopStream() (CONFIG2 = 0x04),
       остановка TIM7/TIM6 и сброс очередей пакетов. */
    acq_request = ACQ_MODE_OFF;
    dac_request = (bool)false;
    ecg_request = (bool)false;
}

void enable_internal_DAC(void)
{
    dac_request = (bool)true;
}

void enable_both_external_ADC(void)
{
    acq_request = ACQ_MODE_EXT_BOTH;
}

void enable_external_ADC_I(void)
{
    acq_request = ACQ_MODE_EXT_I;
}

void enable_external_ADC_II(void)
{
    acq_request = ACQ_MODE_EXT_II;
}

void read_ecg_only(void)
{
    acq_request = ACQ_MODE_ECG;
}

void ignore_LO_disrupt(void)
{
    analog_status.lo_disrupt_ignored = (bool)true;
}

void disignore_LO_disrupt(void)
{
    analog_status.lo_disrupt_ignored = (bool)false;
}

void test_send_spi_data(void)
{
    // const uint8_t SPI_Request_loc[3] = {0xAAU, 0xBBU, 0xCCU};
    // volatile uint8_t SPI_Answer_loc[3] = {0U, 0U, 0U};

    // adc_context *ctx = &adc2_ctx; // Example: using ADC1 context for this test
}

void process_command(const uint8_t *payload, uint16_t len) //-V2506
{
    if (len == 0U)
    {
        return;
    }

    uint8_t cmd = payload[0];
    if ((cmd == CONFIG_EXT_ADC_I) && (len == CONF_REGS_AMOUNT + 1))
    {
        memmove(ext_adc_configs, &payload[1], CONF_REGS_AMOUNT);
    } // TODO Дописать для ADC2

    if ((cmd == CONFIG_EXT_ADC_II) && (len == CONF_REGS_AMOUNT + 1))
    {
        memmove(ext_adc_configs, &payload[1], CONF_REGS_AMOUNT);
    } // TODO Дописать для ADC2

    /* Команда с данными: SET_ANALOG_STATE, payload = [19][mask] */
    if ((cmd == SET_ANALOG_STATE) && (len == 2U))
    {
        set_analog_state(payload[1]);
        return;
    }

    for (uint32_t i = 0U; i < sizeof(cmd_table) / sizeof(*cmd_table); i++)
    {
        if (cmd_table[i].cmd_id == cmd)
        {
            cmd_table[i].handler();
            return;
        }
    }

    // unknown command → optionally send error
}