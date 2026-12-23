/**
 * @file uplink_buffer.h
 * @brief Структура кольцевого буфера для передачи данных на ПК через USB CDC
 * @addtogroup UPLINK_BUFFER Структура кольцевого буфера для передачи данных на ПК через USB CDC
 * @{
 */

#ifndef UPLINK_BUFFER_H
#define UPLINK_BUFFER_H

#include "main.h"
#include "usbd_cdc_if.h"

#define SIZEOF_UPLINK_BUF (USB_CDC_DATA_SIZE + HEADER_SIZE + CRC_SIZE)

_Static_assert(SIZEOF_UPLINK_BUF <= MAX_USB_PACKET_SIZE,
               "MAX_QUEUE must be power of two");

// _Static_assert(MAX_PACKET_SIZE >= ECG_BUF_SIZE / 2U,
//                "Too large ECG_BUF_SIZE"); //TODO перепроверить и выяснить нужно ли

/**
 * @brief Структура пакета данных для отправки на ПК.
 * @details Содержит метаданные (тип данных, длина полезной нагрузки) и саму
 *          полезную нагрузку. Типы данных определяются перечислением
 *          @ref StreamDataType. Максимальный размер полезной нагрузки задаётся
 *          макросом @ref USB_CDC_DATA_SIZE.
 * @note Все поля структуры должны быть корректно инициализированы перед
 *       передачей в @ref pushPacket.
 */
typedef struct Uplink_Packet1
{
    StreamDataType dataType;         /**< Тип данных в пакете */
    uint16_t length;                 /**< Длина полезной нагрузки в байтах. */
    uint8_t data[USB_CDC_DATA_SIZE]; /**< Массив полезной нагрузки. */
    uint8_t CRC8;
} Uplink_Packet1;

typedef union Uplink_Packet
{
    struct __attribute__((packed)) fields
    {
        uint8_t header;
        uint8_t dataType;
        uint8_t lenMSB;
        uint8_t lenLSB;
        uint8_t payload[USB_CDC_DATA_SIZE];
        uint8_t crc;
    } fields;
    uint8_t raw[HEADER_SIZE + USB_CDC_DATA_SIZE + CRC_SIZE];
} Uplink_Packet;

#define EXT_ADC1_QUEUE_SIZE 16
#define EXT_ADC2_QUEUE_SIZE 16
#define INT_ADC_QUEUE_SIZE 2
#define DIAG_QUEUE_SIZE 16

_Static_assert((EXT_ADC1_QUEUE_SIZE & (EXT_ADC1_QUEUE_SIZE - 1U)) == 0U,
               "EXT_ADC1_QUEUE_SIZE must be power of two");
_Static_assert((EXT_ADC2_QUEUE_SIZE & (EXT_ADC2_QUEUE_SIZE - 1U)) == 0U,
               "EXT_ADC2_QUEUE_SIZE must be power of two");
_Static_assert((INT_ADC_QUEUE_SIZE & (INT_ADC_QUEUE_SIZE - 1U)) == 0U,
               "INT_ADC_QUEUE_SIZE must be power of two");
_Static_assert((DIAG_QUEUE_SIZE & (DIAG_QUEUE_SIZE - 1U)) == 0U,
               "DIAG_QUEUE_SIZE must be power of two");

extern Uplink_Packet EXT_ADC1_Queue[EXT_ADC1_QUEUE_SIZE];
extern Uplink_Packet EXT_ADC2_Queue[EXT_ADC2_QUEUE_SIZE];
extern Uplink_Packet INT_ADC_Queue[INT_ADC_QUEUE_SIZE];
extern Uplink_Packet DIAG_Queue[DIAG_QUEUE_SIZE];

/** @brief Счётчики ошибок отправки/очередей, не привязанные к конкретному ADC. */
typedef struct Uplink_ErrorCounters
{
    uint32_t cdc_tx_errors;    /**< CDC_Transmit_FS вернул ошибку (пакет остался в очереди) */
    uint32_t mps_errors;       /**< Пакет не влезает в USB_CDC_DATA_SIZE и был отброшен */
    uint32_t push_queue_full;  /**< pushPacket(): очередь была полна, пакет отброшен */
} Uplink_ErrorCounters;

/** @brief Заполнить структуру текущими значениями счётчиков ошибок uplink. */
void Uplink_GetErrorCounters(Uplink_ErrorCounters *out);

/** @brief Структура очереди пакетов для передачи по USB. */
typedef struct Uplink_USB_Stream
{
    Uplink_Packet *packetQueue; /**< Указатель на массив пакетов */
    const uint8_t queueSize;    /**< Максимальное кол-во пакетов */
    volatile uint8_t queueHead;
    volatile uint8_t queueTail;
} Uplink_USB_Stream;

/**
 * @brief Добавляет пакет в кольцевой буфер.
 * @param[in] stream Указатель на очередь пакетов.
 * @param[in] packet Указатель на добавляемый пакет.
 * @note Функция атомарна относительно прерываний (использует критическую секцию).
 *       Вызывается как из контекста прерывания так и из контекста основного цикла.
 *       Реентрантность соблюдена.
 * @warning Если очередь полна, пакет будет молча отброшен. Вызывающий код должен
 *          контролировать заполненность буфера или обрабатывать потерю данных.
 */
RAMFUNC void pushPacket(Uplink_USB_Stream *stream, Uplink_Packet *packet);

/**
 * @brief Возвращает указатель на пакет в хвосте очереди без изменения индексов.
 * @param[in] stream Указатель на очередь пакетов.
 * @return Указатель на следующий пакет для отправки.
 * @retval NULL Если очередь пуста.
 */
RAMFUNC Uplink_Packet *peekPacket(Uplink_USB_Stream *stream);

/**
 * @brief Удаляет пакет из хвоста очереди (продвигает индекс чтения).
 * @param[in] stream Указатель на очередь пакетов.
 * @note Функция атомарна относительно прерываний. Должна вызываться только
 *       после успешной отправки пакета, полученного через @ref peekPacket
 *       или для удаления из очереди слишком длинного пакета.
 */
RAMFUNC void consumePacket(Uplink_USB_Stream *stream);

/**
 * @brief Формирование и отправка пакетов в исходящий поток (MCU → PC).
 * @details Извлекает пакет из очереди, формирует кадр с заголовком и CRC-8,
 *          вычисляет контрольную сумму аппаратным блоком CRC и передаёт
 *          через @ref CDC_Transmit_FS(). При @c USBD_OK пакет помечается как обработанный.
 * @param[in] stream Указатель на структуру исходящего потока. Не должен быть @c NULL.
 * @note Сбрасывает конфигурацию CRC при каждом вызове. Не гарантирует
 *       успешную отправку, если USB-стек занят (требует внешней проверки статуса).
 */
RAMFUNC void stream_data_uplink(Uplink_USB_Stream *stream);

/** @brief Очередь пакетов для I ADC */
extern Uplink_USB_Stream EXT_ADC1_Stream;

/** @brief Очередь пакетов для II ADC */
extern Uplink_USB_Stream EXT_ADC2_Stream;

/** @brief Очередь пакетов для сигнала ECG */
extern Uplink_USB_Stream INT_ADC_Stream;

/** @brief Небольшая приоритетная очередь диагностических пакетов (телеметрия ошибок и т.п.) */
extern Uplink_USB_Stream DIAG_Stream;

/** @} */
#endif
