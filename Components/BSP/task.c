#include "task.h"
#include "line_sensor.h"
#include "pid.h"
#include "control.h"
#include "usart.h"

uint8_t shine_flag;
volatile uint8_t balance_flag = 0U;
volatile uint8_t run_mode = 0U;

typedef enum
{
	TASK2_WAIT_ZERO = 0,
	TASK2_MOVE_TO_POSITIVE,
	TASK2_MOVE_TO_NEGATIVE,
	TASK2_COMPLETE
} Task2State_t;

static volatile Task2State_t task2_state = TASK2_WAIT_ZERO;
static volatile uint8_t task2_manual_target_active = 0U;

//void task2(void)
//{
//	float position_cm;

//	/*
//	 * A target received from USART1 owns the ball controller until task 2
//	 * is explicitly started again from the key interface.
//	 */
//	if (task2_manual_target_active != 0U)
//	{
//		return;
//	}

//	switch (task2_state)
//	{
//		case TASK2_WAIT_ZERO:
//			BallControl_SetTargetCm(0.0f);
//			if (BallControl_IsTargetStable() != 0U)
//			{
//				BallControl_SetTargetCm(7.0f);
//				task2_state = TASK2_MOVE_TO_POSITIVE;
//			}
//			break;

//		case TASK2_MOVE_TO_POSITIVE:
//			if ((BallControl_GetState(&position_cm, 0) != 0U) &&
//				(position_cm >= 4.0f))
//			{
//				BallControl_SetTargetCm(-5.5f);
//				task2_state = TASK2_MOVE_TO_NEGATIVE;
//			}
//			break;

//		case TASK2_MOVE_TO_NEGATIVE:
//			if ((BallControl_GetState(&position_cm, 0) != 0U) &&
//				(position_cm >= -6.0f) &&
//				(position_cm <= -4.0f))
//			{
//				/*
//				* -5.5 cm只作为负向移动阶段的引导目标。
//				* 进入最终停止范围后，将正式目标切换为-5.0 cm。
//				*/
//				BallControl_SetTargetCm(-5.0f);
//			}
//			break;
//		default:
//			break;
//	}
//}

void task2(void)
{
    float position_cm;

    /*
     * 串口手动设置目标后，由串口接管控制。
     */
    if (task2_manual_target_active != 0U)
    {
        return;
    }

    switch (task2_state)
    {
        case TASK2_WAIT_ZERO:
            BallControl_SetTargetCm(0.0f);

            if (BallControl_IsTargetStable() != 0U)
            {
                BallControl_SetTargetCm(7.0f);
                task2_state = TASK2_MOVE_TO_POSITIVE;
            }
            break;

        case TASK2_MOVE_TO_POSITIVE:
            if ((BallControl_GetState(&position_cm, 0) != 0U) &&
                (position_cm >= 4.0f))
            {
                /*
                 * -5.5 cm只用于提供负方向移动驱动力。
                 */
                BallControl_SetTargetRangeCm(-6.6f, -6.0f, -4.0f);
                task2_state = TASK2_MOVE_TO_NEGATIVE;
            }
            break;

        case TASK2_MOVE_TO_NEGATIVE:
            /*
             * Keep running the normal controller.  In this final stage,
             * control.c uses -6 cm through -4 cm as the target range and
             * still applies its velocity and confirmation-time checks.
             */
            if (BallControl_IsTargetStable() != 0U)
            {
                task2_state = TASK2_COMPLETE;
            }
            break;

        case TASK2_COMPLETE:
            /*
             * Keep balance control enabled and retain the beam command that
             * held the ball when the final target range became stable.
             */
            break;

        default:
            break;
    }
}

void task2_reset(void)
{
	task2_state = TASK2_WAIT_ZERO;

	/*
	 * This function is called on every TIM6 period outside automatic task 2.
	 * Do not overwrite a target entered from the serial control panel.
	 */
	if (task2_manual_target_active == 0U)
	{
		BallControl_SetTargetCm(0.0f);
	}
}

void task2_set_manual_target(float target_cm)
{
	/*
	 * Set ownership first. TIM6 has a higher interrupt priority than
	 * USART1, so a possible preemption cannot overwrite the new target.
	 */
	task2_manual_target_active = 1U;
	BallControl_SetTargetCm(target_cm);
}

void task2_start_auto(void)
{
	task2_manual_target_active = 0U;
	task2_state = TASK2_WAIT_ZERO;
	BallControl_SetTargetCm(0.0f);
}



