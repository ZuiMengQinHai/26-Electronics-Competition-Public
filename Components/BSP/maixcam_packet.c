#include "maixcam_packet.h"

#include <string.h>

static uint8_t parser_buffer[MAIXCAM_PACKET_SIZE];
static uint8_t parser_index = 0U;

static uint16_t MaixCam_ReadLE16(const uint8_t *data)
{
    return (uint16_t)data[0]
         | ((uint16_t)data[1] << 8);
}

static uint32_t MaixCam_ReadLE32(const uint8_t *data)
{
    return (uint32_t)data[0]
         | ((uint32_t)data[1] << 8)
         | ((uint32_t)data[2] << 16)
         | ((uint32_t)data[3] << 24);
}

uint16_t maixcam_crc16_ccitt_false(
    const uint8_t *data,
    uint16_t length)
{
    uint16_t crc = 0xFFFFU;
    uint16_t i;
    uint8_t bit;

    if (data == 0)
    {
        return crc;
    }

    for (i = 0U; i < length; i++)
    {
        crc ^= (uint16_t)data[i] << 8;

        for (bit = 0U; bit < 8U; bit++)
        {
            if ((crc & 0x8000U) != 0U)
            {
                crc = (uint16_t)((crc << 1) ^ 0x1021U);
            }
            else
            {
                crc <<= 1;
            }
        }
    }

    return crc;
}

void maixcam_parser_reset(void)
{
    parser_index = 0U;
}

static void MaixCam_ResyncAfterInvalidFrame(void)
{
    uint8_t i;
    uint8_t remaining;

    /*
     * Preserve a possible sync header already present inside the rejected
     * candidate. This recovers quickly after a dropped byte.
     */
    for (i = 1U; i < (MAIXCAM_PACKET_SIZE - 1U); i++)
    {
        if ((parser_buffer[i] == MAIXCAM_PACKET_SYNC0)
            && (parser_buffer[i + 1U] == MAIXCAM_PACKET_SYNC1))
        {
            remaining = (uint8_t)(MAIXCAM_PACKET_SIZE - i);
            memmove(parser_buffer, &parser_buffer[i], remaining);
            parser_index = remaining;
            return;
        }
    }

    if (parser_buffer[MAIXCAM_PACKET_SIZE - 1U]
        == MAIXCAM_PACKET_SYNC0)
    {
        parser_buffer[0] = MAIXCAM_PACKET_SYNC0;
        parser_index = 1U;
    }
    else
    {
        parser_index = 0U;
    }
}

static void MaixCam_DecodePacket(MaixCam_Packet_t *packet)
{
    packet->flags = parser_buffer[5];
    packet->sequence = MaixCam_ReadLE32(&parser_buffer[6]);
    packet->camera_timestamp_ms = MaixCam_ReadLE32(&parser_buffer[10]);

    packet->raw_position_0p01mm =
        (int16_t)MaixCam_ReadLE16(&parser_buffer[14]);
    packet->filtered_position_0p01mm =
        (int16_t)MaixCam_ReadLE16(&parser_buffer[16]);
    packet->predicted_position_0p01mm =
        (int16_t)MaixCam_ReadLE16(&parser_buffer[18]);
    packet->velocity_0p1mm_s =
        (int32_t)MaixCam_ReadLE32(&parser_buffer[20]);

    packet->confidence = MaixCam_ReadLE16(&parser_buffer[24]);
    packet->fps_x100 = MaixCam_ReadLE16(&parser_buffer[26]);
    packet->vision_latency_us = MaixCam_ReadLE16(&parser_buffer[28]);
    packet->lost_frames = parser_buffer[30];
    packet->reserved = parser_buffer[31];
}

MaixCam_ParseResult_t maixcam_parser_push_byte(
    uint8_t data,
    MaixCam_Packet_t *packet)
{
    uint16_t calculated_crc;
    uint16_t received_crc;

    if (packet == 0)
    {
        return MAIXCAM_PARSE_FORMAT_ERROR;
    }

    if (parser_index == 0U)
    {
        if (data == MAIXCAM_PACKET_SYNC0)
        {
            parser_buffer[0] = data;
            parser_index = 1U;
        }

        return MAIXCAM_PARSE_NONE;
    }

    if (parser_index == 1U)
    {
        if (data == MAIXCAM_PACKET_SYNC1)
        {
            parser_buffer[1] = data;
            parser_index = 2U;
        }
        else if (data == MAIXCAM_PACKET_SYNC0)
        {
            parser_buffer[0] = data;
            parser_index = 1U;
        }
        else
        {
            parser_index = 0U;
        }

        return MAIXCAM_PARSE_NONE;
    }

    parser_buffer[parser_index] = data;
    parser_index++;

    if (parser_index < MAIXCAM_PACKET_SIZE)
    {
        return MAIXCAM_PARSE_NONE;
    }

    if ((parser_buffer[2] != MAIXCAM_PACKET_VERSION)
        || (parser_buffer[3] != MAIXCAM_PACKET_TYPE_POSITION)
        || (parser_buffer[4] != MAIXCAM_PACKET_PAYLOAD_SIZE))
    {
        MaixCam_ResyncAfterInvalidFrame();
        return MAIXCAM_PARSE_FORMAT_ERROR;
    }

    calculated_crc =
        maixcam_crc16_ccitt_false(parser_buffer, 32U);
    received_crc = MaixCam_ReadLE16(&parser_buffer[32]);

    if (calculated_crc != received_crc)
    {
        MaixCam_ResyncAfterInvalidFrame();
        return MAIXCAM_PARSE_CRC_ERROR;
    }

    MaixCam_DecodePacket(packet);
    parser_index = 0U;

    return MAIXCAM_PARSE_VALID_PACKET;
}
