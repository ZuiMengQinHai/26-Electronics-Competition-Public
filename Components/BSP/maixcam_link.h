#ifndef __MAIXCAM_LINK_H
#define __MAIXCAM_LINK_H

#include "main.h"
#include "maixcam_packet.h"
#include <stdint.h>
#include <stdbool.h>

#define MAIXCAM_DATA_TIMEOUT_MS           100U

typedef struct
{
    uint32_t sequence;
    uint32_t camera_timestamp_ms;
    uint32_t local_rx_time_ms;

    float raw_position_cm;
    float filtered_position_cm;
    float predicted_position_cm;
    float velocity_cm_s;

    uint16_t confidence;
    uint16_t fps_x100;
    uint16_t vision_latency_us;
    uint8_t flags;
    uint8_t lost_frames;
} MaixCam_ControlSample_t;

typedef struct
{
    uint32_t valid_packet_count;
    uint32_t crc_error_count;
    uint32_t format_error_count;
    uint32_t duplicate_packet_count;
    uint32_t sequence_gap_count;
    uint32_t camera_restart_count;
    uint32_t uart_error_count;
    uint32_t uart_error_flags;
    uint32_t ring_overflow_count;
    uint32_t dma_event_count;
} MaixCam_LinkStats_t;

HAL_StatusTypeDef MaixCam_LinkStart(void);
void MaixCam_LinkProcess(void);

bool MaixCam_GetLatest(MaixCam_ControlSample_t *sample,
                       uint32_t now_ms);

/*
 * Returns the latest predicted position relative to the calibrated zero point.
 * Unit: cm. False means missing, invalid, stale, or overflowed data.
 */
bool MaixCam_GetDeviationCm(float *deviation_cm);

void MaixCam_GetStats(MaixCam_LinkStats_t *stats);
void MaixCam_RequestRestart(void);

#endif
