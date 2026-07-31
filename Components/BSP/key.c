/**
 * @file    key.c
 * @brief   Task selection buttons, rotary encoder, and task status display
 *
 * Hardware:
 *   K4 (PD11)      - rotary encoder button, selects Balance or RunMode
 *   K3 (PB0)       - confirms the pending value of the selected setting
 *   TIM4 (PD12/13) - rotary encoder, changes the pending value by one step
 */

#include "key.h"
#include "control.h"
#include "maixcam_link.h"
#include "OLED.h"
#include "speed_profile.h"
#include "task.h"
#include "tim.h"
#include <stdio.h>

#define KEY_SCAN_INTERVAL_MS  10U
#define KEY_DEBOUNCE_COUNT     3U
#define ENCODER_DIVIDER        2
#define RUN_MODE_MIN           1U
#define RUN_MODE_MAX           5U

typedef enum
{
    TASK_SETTING_BALANCE = 0,
    TASK_SETTING_RUN_MODE
} TaskSetting_t;

static uint32_t last_scan_tick = 0U;
static int32_t last_encoder_count = 0;
static int32_t encoder_remainder = 0;
static uint8_t k4_last_stable = 1U;
static uint8_t k4_debounce_count = 0U;
static uint8_t k3_last_stable = 1U;
static uint8_t k3_debounce_count = 0U;
static TaskSetting_t selected_setting = TASK_SETTING_BALANCE;
static uint8_t pending_balance_flag = 0U;
static uint8_t pending_run_mode = 1U;
static uint8_t run_mode_confirmed = 1U;

static uint8_t Key_DebouncedPress(GPIO_TypeDef *port,
                                  uint16_t pin,
                                  uint8_t *last_stable,
                                  uint8_t *debounce_count)
{
    uint8_t raw;

    raw = (HAL_GPIO_ReadPin(port, pin) == GPIO_PIN_SET) ? 1U : 0U;
    if (raw == *last_stable)
    {
        *debounce_count = 0U;
        return 0U;
    }

    (*debounce_count)++;
    if (*debounce_count < KEY_DEBOUNCE_COUNT)
    {
        return 0U;
    }

    *last_stable = raw;
    *debounce_count = 0U;
    return (raw == 0U) ? 1U : 0U;
}

static void Key_ChangePendingValue(int32_t steps)
{
    int32_t next_mode;

    if (selected_setting == TASK_SETTING_BALANCE)
    {
        if (steps > 0)
        {
            pending_balance_flag = 1U;
        }
        else if (steps < 0)
        {
            pending_balance_flag = 0U;
        }
        return;
    }

    next_mode = (int32_t)pending_run_mode + steps;
    if (next_mode < (int32_t)RUN_MODE_MIN)
    {
        next_mode = (int32_t)RUN_MODE_MIN;
    }
    else if (next_mode > (int32_t)RUN_MODE_MAX)
    {
        next_mode = (int32_t)RUN_MODE_MAX;
    }

    pending_run_mode = (uint8_t)next_mode;
    run_mode_confirmed = (pending_run_mode == run_mode) ? 1U : 0U;
}

static void Key_ConfirmSelectedValue(void)
{
    SpeedProfileId_t profile_id;

    if (selected_setting == TASK_SETTING_BALANCE)
    {
        balance_flag = pending_balance_flag;
    }
    else
    {
        if (pending_run_mode == 2U)
        {
            /*
             * 任务2不驱动小车。仅在底盘速度状态机空闲时，
             * 才允许进入任务2，避免行驶中切换任务。
             */
            if ((speed_state == MOTION_IDLE) &&
                (run_request == 0U))
            {
                task2_start_auto();
                run_mode = pending_run_mode;
                start_flag = 1U;
                run_mode_confirmed = 1U;
            }
            return;
        }

        profile_id =
            (pending_run_mode == 1U) ?
            SPEED_PROFILE_HIGH :
            SPEED_PROFILE_LOW;

        /*
         * 先选择本次任务使用的速度模式，再发出运行请求。
         * Motion_ProfileSelect会拒绝运行过程中的模式切换。
         */
        if (Motion_ProfileSelect(profile_id) != 0U)
        {
            run_mode = pending_run_mode;
            run_request = 1U;
            start_flag = 1U;
            run_mode_confirmed = 1U;
        }
    }
}

void Key_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull = GPIO_PULLUP;

    GPIO_InitStruct.Pin = K4_Pin;
    HAL_GPIO_Init(K4_GPIO_Port, &GPIO_InitStruct);

    GPIO_InitStruct.Pin = K3_Pin;
    HAL_GPIO_Init(K3_GPIO_Port, &GPIO_InitStruct);

    HAL_TIM_Encoder_Start(&htim4, TIM_CHANNEL_ALL);
    last_encoder_count = (int32_t)__HAL_TIM_GET_COUNTER(&htim4);

    pending_balance_flag = balance_flag;
    if ((run_mode >= RUN_MODE_MIN) &&
        (run_mode <= RUN_MODE_MAX))
    {
        pending_run_mode = run_mode;
        run_mode_confirmed = 1U;
    }
    else
    {
        pending_run_mode = RUN_MODE_MIN;
        run_mode_confirmed = 0U;
    }
}

void Key_Scan(void)
{
    uint32_t now;
    int32_t encoder_count;
    int32_t delta;
    int32_t steps;

    now = HAL_GetTick();
    if ((now - last_scan_tick) < KEY_SCAN_INTERVAL_MS)
    {
        return;
    }
    last_scan_tick = now;

    if (Key_DebouncedPress(K4_GPIO_Port,
                           K4_Pin,
                           &k4_last_stable,
                           &k4_debounce_count) != 0U)
    {
        selected_setting =
            (selected_setting == TASK_SETTING_BALANCE) ?
            TASK_SETTING_RUN_MODE : TASK_SETTING_BALANCE;
    }

    if (Key_DebouncedPress(K3_GPIO_Port,
                           K3_Pin,
                           &k3_last_stable,
                           &k3_debounce_count) != 0U)
    {
        Key_ConfirmSelectedValue();
    }

    encoder_count = (int32_t)__HAL_TIM_GET_COUNTER(&htim4);
    delta = encoder_count - last_encoder_count;
    last_encoder_count = encoder_count;

    if (delta > 32768)
    {
        delta -= 65536;
    }
    else if (delta < -32768)
    {
        delta += 65536;
    }

    encoder_remainder += delta;
    steps = encoder_remainder / ENCODER_DIVIDER;
    encoder_remainder %= ENCODER_DIVIDER;

    if (steps != 0)
    {
        Key_ChangePendingValue(steps);
    }
}

void Key_ShowUI(void)
{
    MaixCam_ControlSample_t camera_sample;
    char text[22];
    uint8_t camera_valid;

    camera_valid = MaixCam_GetLatest(&camera_sample, HAL_GetTick()) ? 1U : 0U;

    OLED_Clear();

    snprintf(text,
             sizeof(text),
             "%cBal:%s New:%s",
             (selected_setting == TASK_SETTING_BALANCE) ? '>' : ' ',
             (balance_flag != 0U) ? "ON" : "OFF",
             (pending_balance_flag != 0U) ? "ON" : "OFF");
    OLED_ShowString(0, 0, text, OLED_6X8);

    if (camera_valid != 0U)
    {
        snprintf(text,
                 sizeof(text),
                 "Err:%+.2f V:%+.2f",
                 (double)camera_sample.predicted_position_cm,
                 (double)camera_sample.velocity_cm_s);
//		printf("t");
    }
    else
    {
        snprintf(text, sizeof(text), "Err:-- V:--");
//		printf("f");
    }
    OLED_ShowString(0, 16, text, OLED_6X8);

    snprintf(text,
             sizeof(text),
             "%cRunMode:%u New:%u",
             (selected_setting == TASK_SETTING_RUN_MODE) ? '>' : ' ',
             (unsigned int)run_mode,
             (unsigned int)pending_run_mode);
    OLED_ShowString(0, 32, text, OLED_6X8);

    snprintf(text,
             sizeof(text),
             "Mode confirmed:%s",
             (run_mode_confirmed != 0U) ? "YES" : "NO");
    OLED_ShowString(0, 48, text, OLED_6X8);

    snprintf(text,
             sizeof(text),
             "Cnt:%lu",
             (unsigned long)encoder_total_count);
    OLED_ShowString(0, 56, text, OLED_6X8);
}
