#include "maixcam_link.h"
#include "usart.h"
#include "maixcam_packet.h"
#include "BSP_USART.h"

#include <limits.h>

#define MAIXCAM_DMA_RX_SIZE       256U

/* Must be a power of two. */
#define MAIXCAM_SW_RING_SIZE      512U
#define MAIXCAM_SW_RING_MASK      (MAIXCAM_SW_RING_SIZE - 1U)
#define MAIXCAM_RESTART_RETRY_MS  10U

static uint8_t dma_rx_buffer[MAIXCAM_DMA_RX_SIZE];
static uint8_t sw_rx_ring[MAIXCAM_SW_RING_SIZE];
static volatile uint16_t sw_ring_head = 0U;
static volatile uint16_t sw_ring_tail = 0U;
static uint16_t dma_old_pos = 0U;

static volatile uint8_t uart_restart_pending = 0U;
static volatile uint8_t software_overflow = 0U;
static volatile uint8_t sample_available = 0U;

static volatile uint32_t uart_error_flags = 0U;
static volatile uint32_t uart_error_count = 0U;
static volatile uint32_t ring_overflow_count = 0U;
static volatile uint32_t dma_event_count = 0U;

static uint32_t valid_packet_count = 0U;
static uint32_t crc_error_count = 0U;
static uint32_t format_error_count = 0U;
static uint32_t duplicate_packet_count = 0U;
static uint32_t sequence_gap_count = 0U;
static uint32_t camera_restart_count = 0U;

static uint8_t sequence_initialized = 0U;
static uint32_t last_sequence = 0U;
static uint32_t last_camera_timestamp = 0U;
static uint32_t last_restart_attempt_ms = 0U;

static MaixCam_ControlSample_t sample_slots[2];
static volatile uint8_t active_sample_index = 0U;

static void MaixCam_RingPutFromISR(uint8_t data)
{
    uint16_t head = sw_ring_head;
    uint16_t next =
        (uint16_t)((head + 1U) & MAIXCAM_SW_RING_MASK);

    if (next == sw_ring_tail)
    {
        ring_overflow_count++;
        software_overflow = 1U;
        sample_available = 0U;
        return;
    }

    sw_rx_ring[head] = data;
    __DMB();
    sw_ring_head = next;
}

static bool MaixCam_RingGet(uint8_t *data)
{
    uint16_t tail = sw_ring_tail;
    uint16_t head = sw_ring_head;

    if (tail == head)
    {
        return false;
    }

    __DMB();
    *data = sw_rx_ring[tail];
    sw_ring_tail =
        (uint16_t)((tail + 1U) & MAIXCAM_SW_RING_MASK);

    return true;
}

static void MaixCam_ResetReceiveState(void)
{
    dma_old_pos = 0U;
    sw_ring_head = 0U;
    sw_ring_tail = 0U;

    software_overflow = 0U;
    sequence_initialized = 0U;
    maixcam_parser_reset();
}

static HAL_StatusTypeDef MaixCam_StartDma(void)
{
    HAL_StatusTypeDef status;

    status = HAL_UARTEx_ReceiveToIdle_DMA(
        &huart2,
        dma_rx_buffer,
        MAIXCAM_DMA_RX_SIZE);

    if (status == HAL_OK)
    {
        /*
         * IDLE is expected after each 34-byte frame. DMA transfer-complete
         * remains enabled to guarantee circular-buffer wrap handling.
         */
        __HAL_DMA_DISABLE_IT(huart2.hdmarx, DMA_IT_HT);
    }

    return status;
}

HAL_StatusTypeDef MaixCam_LinkStart(void)
{
    HAL_StatusTypeDef status;

    sample_available = 0U;
    uart_restart_pending = 0U;
    MaixCam_ResetReceiveState();

    status = MaixCam_StartDma();

    if (status != HAL_OK)
    {
        uart_restart_pending = 1U;
    }

    return status;
}

static void MaixCam_QueueDmaRange(
    uint16_t begin,
    uint16_t end)
{
    uint16_t i;

    for (i = begin; i < end; i++)
    {
        MaixCam_RingPutFromISR(dma_rx_buffer[i]);
    }
}

void HAL_UARTEx_RxEventCallback(
    UART_HandleTypeDef *huart,
    uint16_t size)
{
    if (huart->Instance != USART2)
    {
        return;
    }

    dma_event_count++;

    if (size > MAIXCAM_DMA_RX_SIZE)
    {
        sample_available = 0U;
        uart_restart_pending = 1U;
        return;
    }

    if (size == MAIXCAM_DMA_RX_SIZE)
    {
        if (dma_old_pos < MAIXCAM_DMA_RX_SIZE)
        {
            MaixCam_QueueDmaRange(
                dma_old_pos,
                MAIXCAM_DMA_RX_SIZE);
        }

        dma_old_pos = 0U;
        return;
    }

    if (size > dma_old_pos)
    {
        MaixCam_QueueDmaRange(dma_old_pos, size);
    }
    else if (size < dma_old_pos)
    {
        MaixCam_QueueDmaRange(
            dma_old_pos,
            MAIXCAM_DMA_RX_SIZE);
        MaixCam_QueueDmaRange(0U, size);
    }
    else
    {
        /* Duplicate IDLE/TC position: no new byte to enqueue. */
    }

    dma_old_pos = size;
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1)
    {
        /*
         * An overrun error terminates HAL's interrupt transaction and leaves
         * RxState READY. Non-blocking noise/frame errors may leave the newly
         * armed receive active, so do not disturb it in that case.
         */
        if (huart->RxState == HAL_UART_STATE_READY)
        {
            __HAL_UART_CLEAR_OREFLAG(huart);
            (void)HAL_UART_Receive_IT(&huart1, &rx1_buf, 1U);
        }
        return;
    }

    if (huart->Instance != USART2)
    {
        return;
    }

    uart_error_flags |= HAL_UART_GetError(huart);
    uart_error_count++;

    sample_available = 0U;
    uart_restart_pending = 1U;
}

void MaixCam_RequestRestart(void)
{
    sample_available = 0U;
    uart_restart_pending = 1U;
}

static void MaixCam_TryRestart(void)
{
    HAL_StatusTypeDef status;
    uint32_t now_ms;

    if (uart_restart_pending == 0U)
    {
        return;
    }

    if (huart2.RxState != HAL_UART_STATE_READY)
    {
        return;
    }

    now_ms = HAL_GetTick();

    if ((uint32_t)(now_ms - last_restart_attempt_ms)
        < MAIXCAM_RESTART_RETRY_MS)
    {
        return;
    }

    last_restart_attempt_ms = now_ms;

    __HAL_UART_CLEAR_OREFLAG(&huart2);
    MaixCam_ResetReceiveState();
    status = MaixCam_StartDma();

    if (status == HAL_OK)
    {
        uart_restart_pending = 0U;
    }
}

static void MaixCam_PublishSample(
    const MaixCam_Packet_t *packet)
{
    MaixCam_ControlSample_t *destination;
    uint8_t next_index;

    next_index = (uint8_t)(active_sample_index ^ 1U);
    destination = &sample_slots[next_index];

    destination->sequence = packet->sequence;
    destination->camera_timestamp_ms =
        packet->camera_timestamp_ms;
    destination->local_rx_time_ms = HAL_GetTick();

    destination->raw_position_cm =
        (float)packet->raw_position_0p01mm * 0.001f;
    destination->filtered_position_cm =
        (float)packet->filtered_position_0p01mm * 0.001f;
    destination->predicted_position_cm =
        (float)packet->predicted_position_0p01mm * 0.001f;
    destination->velocity_cm_s =
        (float)packet->velocity_0p1mm_s * 0.01f;

    destination->confidence = packet->confidence;
    destination->fps_x100 = packet->fps_x100;
    destination->vision_latency_us =
        packet->vision_latency_us;
    destination->flags = packet->flags;
    destination->lost_frames = packet->lost_frames;

    __DMB();
    active_sample_index = next_index;
    software_overflow = 0U;
    sample_available = 1U;
}

static bool MaixCam_IsPacketUsable(
    const MaixCam_Packet_t *packet)
{
    if ((packet->flags & MAIXCAM_FLAG_TRACKING_VALID) == 0U)
    {
        return false;
    }

    if (packet->lost_frames > 3U)
    {
        return false;
    }

    if (packet->predicted_position_0p01mm == INT16_MIN)
    {
        return false;
    }

    return true;
}

static bool MaixCam_IsNewSequence(
    const MaixCam_Packet_t *packet)
{
    uint32_t delta;
    uint8_t timestamp_backstep;

    if (sequence_initialized == 0U)
    {
        sequence_initialized = 1U;
        last_sequence = packet->sequence;
        last_camera_timestamp = packet->camera_timestamp_ms;
        return true;
    }

    delta = packet->sequence - last_sequence;

    if (delta == 0U)
    {
        duplicate_packet_count++;
        return false;
    }

    timestamp_backstep =
        (packet->camera_timestamp_ms < last_camera_timestamp)
        ? 1U : 0U;

    /*
     * UINT32_MAX -> 0 is naturally delta 1. A large backward sequence delta
     * or a timestamp backstep is treated as a restarted camera session.
     */
    if ((delta >= 0x80000000UL)
        || (timestamp_backstep != 0U && delta != 1U))
    {
        camera_restart_count++;
        sample_available = 0U;
    }
    else if (delta > 1U)
    {
        sequence_gap_count += (delta - 1U);
    }

    last_sequence = packet->sequence;
    last_camera_timestamp = packet->camera_timestamp_ms;
    return true;
}

void MaixCam_LinkProcess(void)
{
    uint8_t data;
    MaixCam_Packet_t packet;
    MaixCam_ParseResult_t parse_result;

    MaixCam_TryRestart();

    while (MaixCam_RingGet(&data))
    {
        parse_result =
            maixcam_parser_push_byte(data, &packet);

        if (parse_result == MAIXCAM_PARSE_VALID_PACKET)
        {
            valid_packet_count++;

            if (MaixCam_IsNewSequence(&packet))
            {
                if (MaixCam_IsPacketUsable(&packet))
                {
                    MaixCam_PublishSample(&packet);
                }
                else
                {
                    /*
                     * A new, CRC-valid packet explicitly reports that the
                     * prediction is unusable. Do not keep an older sample
                     * alive until the generic 100 ms timeout.
                     */
                    sample_available = 0U;
                }
            }
        }
        else if (parse_result == MAIXCAM_PARSE_CRC_ERROR)
        {
            crc_error_count++;
        }
        else if (parse_result == MAIXCAM_PARSE_FORMAT_ERROR)
        {
            format_error_count++;
        }
        else
        {
            /* A complete candidate frame is not available yet. */
        }
    }
}

bool MaixCam_GetLatest(
    MaixCam_ControlSample_t *sample,
    uint32_t now_ms)
{
    uint8_t index;

    if ((sample == 0) || (sample_available == 0U))
    {
        return false;
    }

    index = active_sample_index;

    __DMB();
    *sample = sample_slots[index];

    if ((uint32_t)(now_ms - sample->local_rx_time_ms)
        > MAIXCAM_DATA_TIMEOUT_MS)
    {
        return false;
    }

    if ((sample->flags & MAIXCAM_FLAG_TRACKING_VALID) == 0U)
    {
        return false;
    }

    if (sample->lost_frames > 3U)
    {
        return false;
    }

    if (software_overflow != 0U)
    {
        return false;
    }

    return true;
}

bool MaixCam_GetDeviationCm(float *deviation_cm)
{
    MaixCam_ControlSample_t sample;

    if (deviation_cm == 0)
    {
        return false;
    }

    if (!MaixCam_GetLatest(&sample, HAL_GetTick()))
    {
        return false;
    }

    *deviation_cm = sample.predicted_position_cm;
    return true;
}

void MaixCam_GetStats(MaixCam_LinkStats_t *stats)
{
    if (stats == 0)
    {
        return;
    }

    stats->valid_packet_count = valid_packet_count;
    stats->crc_error_count = crc_error_count;
    stats->format_error_count = format_error_count;
    stats->duplicate_packet_count = duplicate_packet_count;
    stats->sequence_gap_count = sequence_gap_count;
    stats->camera_restart_count = camera_restart_count;
    stats->uart_error_count = uart_error_count;
    stats->uart_error_flags = uart_error_flags;
    stats->ring_overflow_count = ring_overflow_count;
    stats->dma_event_count = dma_event_count;
}
