#ifndef __MAIXCAM_PACKET_H
#define __MAIXCAM_PACKET_H

#include <stdint.h>

#define MAIXCAM_PACKET_SIZE              34U
#define MAIXCAM_PACKET_SYNC0             0xA5U
#define MAIXCAM_PACKET_SYNC1             0x5AU
#define MAIXCAM_PACKET_VERSION           1U
#define MAIXCAM_PACKET_TYPE_POSITION     1U
#define MAIXCAM_PACKET_PAYLOAD_SIZE      26U

#define MAIXCAM_FLAG_MEASUREMENT_VALID   (1U << 0)
#define MAIXCAM_FLAG_TRACKING_VALID      (1U << 1)
#define MAIXCAM_FLAG_HIGHLIGHT_RECOVERY  (1U << 2)
#define MAIXCAM_FLAG_MORPH_RECOVERY      (1U << 3)

typedef struct
{
    uint8_t flags;
    uint32_t sequence;
    uint32_t camera_timestamp_ms;

    int16_t raw_position_0p01mm;
    int16_t filtered_position_0p01mm;
    int16_t predicted_position_0p01mm;
    int32_t velocity_0p1mm_s;

    uint16_t confidence;
    uint16_t fps_x100;
    uint16_t vision_latency_us;
    uint8_t lost_frames;
    uint8_t reserved;
} MaixCam_Packet_t;

typedef enum
{
    MAIXCAM_PARSE_NONE = 0,
    MAIXCAM_PARSE_VALID_PACKET,
    MAIXCAM_PARSE_CRC_ERROR,
    MAIXCAM_PARSE_FORMAT_ERROR
} MaixCam_ParseResult_t;

void maixcam_parser_reset(void);

MaixCam_ParseResult_t maixcam_parser_push_byte(
    uint8_t data,
    MaixCam_Packet_t *packet);

uint16_t maixcam_crc16_ccitt_false(
    const uint8_t *data,
    uint16_t length);

#endif
