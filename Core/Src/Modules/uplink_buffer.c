#include "uplink_buffer.h"
Uplink_Packet EXT_ADC1_Queue[EXT_ADC1_QUEUE_SIZE];
Uplink_Packet EXT_ADC2_Queue[EXT_ADC2_QUEUE_SIZE];
Uplink_Packet INT_ADC_Queue[INT_ADC_QUEUE_SIZE];
Uplink_Packet DIAG_Queue[DIAG_QUEUE_SIZE];

Uplink_USB_Stream EXT_ADC1_Stream = {.packetQueue = EXT_ADC1_Queue,
                                     .queueSize = EXT_ADC1_QUEUE_SIZE,
                                     .queueHead = 0,
                                     .queueTail = 0};
Uplink_USB_Stream EXT_ADC2_Stream = {.packetQueue = EXT_ADC2_Queue,
                                     .queueSize = EXT_ADC2_QUEUE_SIZE,
                                     .queueHead = 0,
                                     .queueTail = 0};
Uplink_USB_Stream INT_ADC_Stream = {.packetQueue = INT_ADC_Queue,
                                    .queueSize = INT_ADC_QUEUE_SIZE,
                                    .queueHead = 0,
                                    .queueTail = 0};
Uplink_USB_Stream DIAG_Stream = {.packetQueue = DIAG_Queue,
                                 .queueSize = DIAG_QUEUE_SIZE,
                                 .queueHead = 0,
                                 .queueTail = 0};

static uint32_t push_queue_full_errors = 0;
static inline bool queueFull(Uplink_USB_Stream *stream)
{
    // errs++;
    return ((stream->queueHead + 1U) & (stream->queueSize - 1U)) ==
           __atomic_load_n(&stream->queueTail, __ATOMIC_ACQUIRE);
}

static inline bool queueEmpty(Uplink_USB_Stream *stream)
{
    const uint32_t head = (uint32_t)__atomic_load_n(&(stream->queueHead), __ATOMIC_ACQUIRE);
    const uint32_t tail = (uint32_t)__atomic_load_n(&(stream->queueTail), __ATOMIC_ACQUIRE);
    return head == tail;
}

RAMFUNC Uplink_Packet *peekPacket(Uplink_USB_Stream *stream) //-V2506
{
    if (queueEmpty(stream))
    {
        return NULL;
    }

    return &(stream->packetQueue[stream->queueTail]);
}

RAMFUNC void consumePacket(Uplink_USB_Stream *stream)
{
    if (!queueEmpty(stream))
    {
        const uint8_t next = (uint8_t)((stream->queueTail + 1U) & (stream->queueSize - 1U));
        __atomic_store_n(&stream->queueTail, next, __ATOMIC_RELEASE);
    }
}

RAMFUNC void pushPacket(Uplink_USB_Stream *stream, Uplink_Packet *packet)
{
    if (queueFull(stream))
    {
        ++push_queue_full_errors;
        return;
    }

    const uint8_t idx = stream->queueHead;
    Uplink_Packet *qPacket = &(stream->packetQueue[idx]);
    qPacket->fields.header = CMD_HEADER;
    qPacket->fields.dataType = packet->fields.dataType;
    qPacket->fields.lenMSB = packet->fields.lenMSB;
    qPacket->fields.lenLSB = packet->fields.lenLSB;
    qPacket->fields.crc = packet->fields.crc;
    uint16_t len = (uint16_t)((packet->fields.lenMSB << 8) | (packet->fields.lenLSB & 0xFF));
    (void)memcpy(qPacket->fields.payload, packet->fields.payload, len+1);

    // Публикуем слот только после заполнения: потребитель (главный цикл)
    // может опередить ISR и отправить недописанный пакет с битой CRC
    __atomic_store_n(&stream->queueHead, (uint8_t)((idx + 1U) & (stream->queueSize - 1U)), __ATOMIC_RELEASE);
}
static uint32_t CDC_TX_errors;
static uint32_t errors_mps = 0;
static uint8_t cdc_tx_buf[SIZEOF_UPLINK_BUF];

void Uplink_GetErrorCounters(Uplink_ErrorCounters *out)
{
    if (out == NULL)
    {
        return;
    }
    out->cdc_tx_errors = CDC_TX_errors;
    out->mps_errors = errors_mps;
    out->push_queue_full = push_queue_full_errors;
}

RAMFUNC void stream_data_uplink(Uplink_USB_Stream *stream)
{
    Uplink_Packet *pkt = peekPacket(stream);
    __DMB();

    if ((pkt != NULL) && usb_ready)
    {
        uint16_t len = (uint16_t)((pkt->fields.lenMSB << 8) | (pkt->fields.lenLSB & 0xFF));
        if (len > USB_CDC_DATA_SIZE)
        {
            ++errors_mps;
            consumePacket(stream);
            return;
        }
        usb_ready = false;

        // USB читает память до окончания передачи, поэтому отправляем копию:
        // слот очереди можно безопасно освободить сразу после запуска передачи.
        uint16_t total = (uint16_t)(len + HEADER_SIZE + CRC_SIZE);
        memcpy(cdc_tx_buf, pkt->raw, total);

        if (CDC_Transmit_FS(cdc_tx_buf, total) == USBD_OK)
        {
            consumePacket(stream);
        }
        else
        {
            usb_ready = true;
            ++CDC_TX_errors;
        }
    }
}