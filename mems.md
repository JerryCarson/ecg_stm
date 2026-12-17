# Распределение памяти на рабочей версии с CS (старая логика)

## Буфер сэмплов

Сюда попадают сэмплы по срабатыванию прерывания `DMA RX CPLT` при помощи:
```C
RAMFUNC FORCE_INLINE bool adc_push(AdcRingBuffer_t *rb, volatile uint8_t *data) //-V2506
```

### Структура сэмпла
```C
#define ADC_BYTES_PER_SAMPLE 3U

typedef struct AdcSample_t
{
   uint8_t data[ADC_BYTES_PER_SAMPLE]; /**< Массив для хранения сэмпла */
} AdcSample_t;
```
### Структура буфера сэмплов
```C
#define ADC_BUFFER_ELEMENTS 512U

typedef struct AdcRingBuffer_t
{
   AdcSample_t buffer[ADC_BUFFER_ELEMENTS]; /**< Массив кольцевого буфера */
   volatile uint32_t head;                  /**< Указывает индекс головы буфера */
   volatile uint32_t tail;                  /**< Указывает индекс хвоста буфера */
} AdcRingBuffer_t;
```
### Буферы в коде
```C
AdcRingBuffer_t adc1_buf;
AdcRingBuffer_t adc2_buf;
```
## Буфер сформированных пакетов

### Сборка пакета
По достижению количества элементов `ADC_BATCH_SIZE` = 42:
```C
#define MAX_PACKET_SIZE 150
#define ADC_BATCH_SIZE (uint8_t)((MAX_PACKET_SIZE - 5) / 3) // Send 42 pairs per USB packet
```
в прерывании поднимается флаг:
```C
ctx->batch.size++;
if (ctx->batch.size >= ADC_BATCH_SIZE)
{
   ctx->batch.IsReady = (bool)true;
   ctx->batch.size = 0U;
}
```
в цикле `main`:
```C
processAdcBatches(&adc1_ctx);
processAdcBatches(&adc2_ctx);
```
```C
void processAdcBatches(adc_context *ctx)
{
    if (ctx->batch.IsReady)
    {
        ctx->batch.IsReady = (bool)false;
        ....
        pushPacket(ctx->uplink_stream, &packet);
    }
}
```
формируется пакет `StreamPacket_t`:
```C
#define MAX_PACKET_SIZE 150

typedef struct StreamPacket_t
{
    StreamDataType dataType;       /**< Тип данных в пакете */
    uint16_t length;               /**< Длина полезной нагрузки в байтах. */
    uint8_t data[MAX_PACKET_SIZE]; /**< Массив полезной нагрузки. */
} StreamPacket_t;
```
и отправляется в очередь на отправку:
```C
#define MAX_QUEUE 2U

typedef struct Uplink_USB_Stream
{
    StreamPacket_t packetQueue[MAX_QUEUE]; /**< Массив пакетов данных */
    volatile uint8_t queueHead;            /**< Индекс записи (следующая свободная ячейка) */
    volatile uint8_t queueTail;            /**< Индекс чтения (следующий байт для отправки) */
} Uplink_USB_Stream;
```
```c
Uplink_USB_Stream EXT_ADC1_Stream;
Uplink_USB_Stream EXT_ADC2_Stream;
Uplink_USB_Stream INT_ADC_Stream;
```
### Отправка пакета

В цикле `main`:

```c
stream_data_uplink(&EXT_ADC1_Stream);
stream_data_uplink(&EXT_ADC2_Stream);
stream_data_uplink(&INT_ADC_Stream);
```
Формирует `static uint8_t buf[MAX_PACKET_SIZE + HEADER_SIZE + CRC_SIZE]` и передает на отправку в `CDC_Transmit_FS(buf, (uint16_t)(pkt->length + HEADER_SIZE + CRC_SIZE))`.

# Распределение памяти при новой логике

## Единый буфер
Переход на работу с `union`:

```c
#define HEADER_SIZE          4U
#define CRC_SIZE             1U
#define USB_CDC_DATA_SIZE    507U 
#define SAMPLES_PER_BATCH    (USB_CDC_DATA_SIZE / 3U) // 169 сэмплов

/* Размер очереди должен быть степенью двойки! */
#define MAX_QUEUE            4U   // Доступные индексы: 0, 1, 2, 3
#define QUEUE_MASK           (MAX_QUEUE - 1U) // Маска для быстрого перехода: 0x03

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
```
Кольцевой буфер (можно интегрировать в структуру `adc_context`):
```c
typedef struct Uplink_queue
{
    Uplink_Packet usb_packets[MAX_QUEUE]; /**< Кольцевой массив пакетов-объединений */
    volatile uint8_t head;                /**< Индекс пакета, в который пишет DMA (Producer) [9] */
    volatile uint8_t tail;                /**< Индекс пакета для отправки в USB (Consumer) [9] */
    volatile uint16_t sample_cnt;         /**< Текущий сэмпл в активном пакете */
} Uplink_queue;
```
## Запись в буфер
Запись происходит в прерывании по `DMA RX CPLT`.

### Прерывание DRDY (data ready)
Проверяется наличие места в кольцевом буфере. При наличии места запускается транзакция.
```c
RAMFUNC FORCE_INLINE void ADC_DRDY_ISR(adc_context *ctx)
{
    ctx->flags.drdy_is_low = true;

    // Вычисляем индекс следующего пакета в очереди
    uint8_t next_head = (ctx->head + 1U) & QUEUE_MASK;

    // Защита от переполнения: если следующий пакет еще не отправлен (head догнал tail)
    if ((next_head == ctx->tail) && (ctx->sample_cnt == 0U))
    {
        ctx->errs.samples_rb_overflow++; // Фиксируем аппаратную потерю данных
        return;
    }

    // Рассчитываем точный адрес для записи текущего 3-байтового сэмпла
    uint32_t rx_destination = (uint32_t)&(ctx->usb_packets[ctx->head].fields.payload[ctx->sample_cnt * 3U]);

    // Запуск транзакции
    SPI_DMA_TX_RX_byte_array_isr(ctx, SPI_DUMMY_TX, rx_destination);
}
```
### Прерывание DMA RX CPLT

