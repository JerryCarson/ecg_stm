/**
 * @file adc_handler.h
 * @brief Обработчик взаимодействия с внешними 24-битными АЦП ADS127L21 через SPI с использованием DMA.
 *
 * Данный модуль реализует:
 * - Обработку прерываний DRDY от АЦП;
 * - Работа с кольцевым буфером для хранения данных;
 * - Настройку и работу DMA для SPI с низкой задержкой;
 * - Логику формирования батчей данных для передачи по USB.
 *
 * Рассчитан на высокую скорость и низкую задержку.
 *
 * @addtogroup EXTERNAL_ADC_HANDLING Обработчик данных от внешнего ADC
 * @{
 */

#ifndef ADC_HANDLER_H
#define ADC_HANDLER_H

#include <stdbool.h>
#include "main.h"
#include "uplink_buffer.h"

typedef struct DMA_context
{
   DMA_TypeDef *dma;                  /**< Адрес периферии DMA */
   DMAMUX_Channel_TypeDef *dmamux_ch; /**/
   uint32_t RX_transfer_err;          /**< Флаг Transfer Error для канала RX*/
   uint32_t RX_transfer_cplt;         /**< Флаг Transfer Complete для канала RX*/
   uint32_t RX_half_transfer_cplt;    /**< Флаг Half Transfer Complete для канала RX*/
   uint32_t TX_transfer_err;          /**< Флаг Transfer Error для канала TX*/
   uint32_t TX_transfer_cplt;         /**< Флаг Transfer Complete для канала TX*/
   uint32_t TX_half_transfer_cplt;    /**< Флаг Half Transfer Complete для канала TX*/
   DMA_Channel_TypeDef *rx_channel;   /**< Адрес RX DMA-канала */
   DMA_Channel_TypeDef *tx_channel;   /**< Адрес TX DMA-канала */
   uint8_t *rx_buffer;
   uint8_t *tx_buffer;
} DMA_context;

typedef struct err_counters
{
   volatile uint32_t DMA_Still_active;         /**/
   volatile uint32_t DMA_Transfer_error;       /**/
   volatile uint32_t DMA_Overrun;              /**< Пропущенные события HT/TC (половина буфера перезаписана) */
   volatile uint32_t SPI_Busy;                 /**/
   volatile uint32_t Samples_RB_overflow;      /**/
   volatile uint32_t USB_Queue_full;           /**/
   volatile uint32_t RX_Transfer_not_complete; /**/
} err_counters;

typedef struct ADC_flags
{
   volatile uint32_t ht_events; /**< Счётчик событий Half Transfer (инкремент в ISR) */
   volatile uint32_t tc_events; /**< Счётчик событий Transfer Complete (инкремент в ISR) */
   uint32_t ht_consumed;        /**< Сколько событий HT уже обработано (главный цикл) */
   uint32_t tc_consumed;        /**< Сколько событий TC уже обработано (главный цикл) */
} ADC_flags;

typedef struct DMAMUX_ctx
{
   uint8_t periph_ID;
   uint8_t EXTI_ID;
} DMAMUX_ctx;

/**
 * @brief Структура контекста для обработки прерываний по DRDY и по окончанию приема по DMA.
 * Содержит адреса регистров, указатели и переменные для конкретного SPI и DMA канала,
 * которые используются при работе с конкретным внешним ADC.
 */
typedef struct adc_context
{
   DMA_context dma_ctx;              /**/
   IRQn_Type drdy_irq;               /**/
   SPI_TypeDef *spi;                 /**< Адрес периферии SPI */
   GPIO_TypeDef *start_port;         /**< Адрес порта, на котором находится пин START */
   uint16_t start_pin;               /**< Адрес пина START */
   err_counters errs;                /**/
   StreamDataType data_type;         /**< Тип данных, привязанный к контексту, необходим для маркировки пакета данных при отправке на ПК */
   Uplink_USB_Stream *uplink_stream; /**< Указатель на буфер, из которого данные отправляются на ПК */
   ADC_flags flags;
   DMAMUX_ctx dmamux;
   bool hw_streaming; /**< Факт: АЦП преобразует (генерит DRDY). Трогают analog_reconcile() и EXT_ADC_RST_RECONFIG() */
   uint8_t config2_active; /**< Рабочий CONFIG2 (до записи 0x04 в ADC_StopStream). Его возвращает set_ext_adc_streaming(on) */
} adc_context;

/** @brief Контекст для обработки прерываний от I ADC */
extern adc_context adc1_ctx;

/** @brief Контекст для обработки прерываний от II ADC */
extern adc_context adc2_ctx;

/**
 * @brief Настраивает регистры внешнего ADC
 * @param ctx Указатель на контекст @ref adc_context конкретного ADC.
 */
void ADC_setup(adc_context *ctx);

// RAMFUNC FORCE_INLINE void process_dma_chunk1(adc_context *ctx, uint8_t *src, uint32_t bytes_count)
// {
//    Uplink_USB_Stream *stream = ctx->uplink_stream;

//    uint8_t head = stream->queueHead;
//    uint8_t next = (uint8_t)((head + 1U) & (stream->queueSize - 1U));

//    if (next == stream->queueTail)
//    {
//       ctx->errs.USB_Queue_full++;
//       return;
//    }

//    Uplink_Packet *qPacket = &(stream->packetQueue[head]);
//    qPacket->dataType = ctx->data_type;
//    qPacket->length = (uint16_t)(bytes_count); // Ровно 3 байта на сэмпл

//    uint8_t *dst = qPacket->data;

//    memcpy(dst, src, bytes_count);

//    // Двигаем голову очереди пакетов
//    __atomic_store_n(&stream->queueHead, next, __ATOMIC_RELEASE);
// }

RAMFUNC FORCE_INLINE void process_dma_chunk(adc_context *ctx, uint8_t *src, uint32_t bytes_count)
{
   Uplink_USB_Stream *stream = ctx->uplink_stream;
   uint32_t offset = 0;

   // Считываем текущую голову один раз перед циклом
   uint8_t head = stream->queueHead;

   while (offset < bytes_count)
   {
      // Вычисляем размер текущего подпакета (обычно USB_CDC_DATA_SIZE, либо остаток, если данные не кратны)
      uint32_t chunk_size = bytes_count - offset;
      if (chunk_size > USB_CDC_DATA_SIZE)
      {
         chunk_size = USB_CDC_DATA_SIZE;
      }

      uint8_t next = (uint8_t)((head + 1U) & (stream->queueSize - 1U));

      // Проверяем, есть ли место в очереди для ОДНОГО следующего пакета.
      // Используем атомарное чтение tail, так как он изменяется в другом потоке/прерывании (USB)
      if (next == __atomic_load_n(&stream->queueTail, __ATOMIC_ACQUIRE))
      {
         ctx->errs.USB_Queue_full++;
         // Если очередь заполнилась, прерываем обработку текущего DMA-чанка.
         // Оставшаяся часть данных в этой половине буфера будет потеряна.
         break;
      }

      Uplink_Packet *pkt = &(stream->packetQueue[head]);
      pkt->fields.header = 0xAA;
      pkt->fields.dataType = ctx->data_type;
      pkt->fields.lenMSB = (chunk_size >> 8U);
      pkt->fields.lenLSB = (chunk_size & 0xFFU);

      // Копируем кусочек данных со смещением offset во внутренний буфер пакета
      // memcpy(pkt->data, src + offset, chunk_size);
      CRC->CR |= CRC_CR_RESET;
      while ((CRC->CR & CRC_CR_RESET) != 0U)
      {
      };
      *(__IO uint8_t *)&CRC->DR = (uint8_t)pkt->raw[0];
      *(__IO uint8_t *)&CRC->DR = (uint8_t)pkt->raw[1];
      *(__IO uint8_t *)&CRC->DR = (uint8_t)pkt->raw[2];
      *(__IO uint8_t *)&CRC->DR = (uint8_t)pkt->raw[3];
      for (uint32_t i = 0; i < chunk_size; i++)
      {
         uint8_t byte = src[offset + i];
         pkt->fields.payload[i] = byte;
         *(__IO uint8_t *)&CRC->DR = byte; // Сразу "кормим" его аппаратному CRC
      }
      pkt->fields.crc = (uint8_t)CRC->DR;

      // Двигаем голову очереди атомарно для каждого успешно сформированного пакета.
      // Это позволяет USB-драйверу начать отправку пакета сразу, не дожидаясь окончания всего цикла.
      __atomic_store_n(&stream->queueHead, next, __ATOMIC_RELEASE);

      // Переходим к следующему элементу очереди и смещаем указатель в буфере DMA
      head = next;
      offset += chunk_size;
   }
}

void ADC_SendCommand(adc_context *ctx, uint8_t cmd, uint8_t data);
void ADC_Init3Wire(adc_context *ctx);
void ADC_StopStream(adc_context *ctx);
void ADC_DMA_Stop(adc_context *ctx);
void ADC_DMA_Restart(adc_context *ctx);
void ADC_SendFrameReset_3Wire(adc_context *ctx);

/**
 * @brief Обработать готовые половины кольцевого RX DMA.
 * @details Вызывается из главного цикла. Сравнивает счётчики событий HT/TC,
 *          выставленные в DMA ISR, и обрабатывает новые половины буфера.
 *          Если событий накопилось больше одного, считает пропущенные в
 *          @ref err_counters.DMA_Overrun (данные перезаписаны DMA).
 * @param ctx Указатель на контекст @ref adc_context.
 */
RAMFUNC void ADC_ProcessReady(adc_context *ctx);

/** @} */
#endif /* ADC_HANDLER_H */