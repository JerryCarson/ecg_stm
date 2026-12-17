#include "uplink_buffer.h"
Uplink_Packet EXT_ADC1_Queue[EXT_ADC1_QUEUE_SIZE];
Uplink_Packet EXT_ADC2_Queue[EXT_ADC2_QUEUE_SIZE];
Uplink_Packet INT_ADC_Queue[INT_ADC_QUEUE_SIZE];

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

static uint32_t errs = 0;
static inline bool queueFull(Uplink_USB_Stream *stream)
{
    // errs++;
    return ((stream->queueHead + 1U) & (stream->queueSize - 1U)) == stream->queueTail;
}

static inline bool queueEmpty(Uplink_USB_Stream *stream)
{
    const uint32_t head = (uint32_t)__atomic_load_n(&(stream->queueHead), __ATOMIC_RELAXED);
    const uint32_t tail = (uint32_t)__atomic_load_n(&(stream->queueTail), __ATOMIC_RELAXED);
    return head == tail; // TODO проверить работоспособность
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
    // __disable_irq();
    if (!queueEmpty(stream))
    {
        stream->queueTail = (uint8_t)((stream->queueTail + 1U) & (stream->queueSize - 1U));
    }
    // __enable_irq();
}

RAMFUNC void pushPacket(Uplink_USB_Stream *stream, Uplink_Packet *packet)
{
    bool full;
    uint8_t idx;
    // __disable_irq();
    full = queueFull(stream);
    if (!full)
    {
        idx = stream->queueHead;
        stream->queueHead = (uint8_t)((stream->queueHead + 1U) & (stream->queueSize - 1U));
    }
    else
    {
        ++errs;
    }
    // __enable_irq();

    if (!full)
    {
        Uplink_Packet *qPacket = &(stream->packetQueue[idx]);
        qPacket->fields.header = CMD_HEADER;
        qPacket->fields.dataType = packet->fields.dataType;
        qPacket->fields.lenMSB = packet->fields.lenMSB;
        qPacket->fields.lenLSB = packet->fields.lenLSB;
        qPacket->fields.crc = packet->fields.crc;
        uint16_t len = (uint16_t)((packet->fields.lenMSB << 8) | (packet->fields.lenLSB & 0xFF));
        (void)memcpy(qPacket->fields.payload, packet->fields.payload, len+1);
    }
}
static uint32_t CDC_TX_errors;
static uint32_t errors_mps = 0;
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
        // static uint8_t buf[USB_CDC_DATA_SIZE + HEADER_SIZE + CRC_SIZE];
        // buf[0] = (uint8_t)pkt->raw[0];
        // buf[1] = (uint8_t)pkt->raw[1];
        // buf[2] = (uint8_t)pkt->raw[2];
        // buf[3] = (uint8_t)pkt->raw[3];
        // for (size_t i = 0U; i < len; i++)
        // {
        //     buf[HEADER_SIZE + i] = pkt->fields.payload[i];
        // }

        // buf[HEADER_SIZE + len] = pkt->fields.crc;

        if (CDC_Transmit_FS(pkt->raw, (uint16_t)(len + HEADER_SIZE + CRC_SIZE)) == USBD_OK)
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