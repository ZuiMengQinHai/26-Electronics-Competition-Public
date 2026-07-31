#include "speed_profile.h"
#include "pid.h"
#include "control.h"
#include "motor_func.h"
#include <stdlib.h>


#define CONTROL_TS       0.015f
#define STOP_SPEED_THRESHOLD	36.0f

static const SpeedProfileConfig_t speed_profile_table[SPEED_PROFILE_COUNT] =
{
	/* 任务1：高速巡线 */
	{
		1500.0f,	/* cruise_speed */
		2.0f,		/* accel_time_s */
		1.0f		/* decel_time_s */
	},
	/* 任务3、任务4、任务5：低速巡线 */
	{
		1100.0f,		/* cruise_speed */
		5.0f,		/* accel_time_s */
		5.0f		/* decel_time_s */
	}
};

volatile MotionState_t speed_state = MOTION_IDLE;	//表示当前车处在一个什么样的状态
volatile uint8_t run_request = 0;  // K3/串口只修改这个请求
float profile_speed;           // 梯形规划输出
uint8_t stop_stable_count = 0;
static volatile SpeedProfileId_t selected_profile = SPEED_PROFILE_HIGH;
static const SpeedProfileConfig_t *active_profile;
static float speed_step_up;
static float speed_step_down;


uint8_t Motion_ProfileSelect(SpeedProfileId_t profile_id)
{
	if (profile_id >= SPEED_PROFILE_COUNT)
	{
		return 0U;
	}

	/* 速度模式只允许在任务开始前选择。 */
	if ((speed_state != MOTION_IDLE) || (run_request != 0U))
	{
		return 0U;
	}

	selected_profile = profile_id;
	return 1U;
}



void Motion_ProfileUpdate(void)
{
	switch(speed_state)
	{
		case MOTION_IDLE:
			profile_speed = 0.0f;
			if (run_request)
			{
				active_profile = &speed_profile_table[selected_profile];
				speed_step_up =
					active_profile->cruise_speed *
					CONTROL_TS /
					active_profile->accel_time_s;
				speed_step_down =
					active_profile->cruise_speed *
					CONTROL_TS /
					active_profile->decel_time_s;
				stop_stable_count = 0U;

				set_PWM(0,0);
				HAL_GPIO_WritePin(STBY_GPIO_Port, STBY_Pin, GPIO_PIN_SET);
				start_flag = 1;
				speed_state = MOTION_ACCEL;
			}
			break;
		
		case MOTION_ACCEL:
			if (!run_request)
			{
				speed_state = MOTION_DECEL;
			}
			else
			{
				profile_speed += speed_step_up;
				if (profile_speed >= active_profile->cruise_speed)
				{
					profile_speed = active_profile->cruise_speed;
					speed_state = MOTION_CRUISE;
				}
			}
			break;
		
		case MOTION_CRUISE:
			profile_speed = active_profile->cruise_speed;

			if (!run_request)
			{
				speed_state = MOTION_DECEL;
			}
			break;
			
		case MOTION_DECEL:
			if (run_request)
			{
				// 从当前速度平滑恢复加速
				speed_state = MOTION_ACCEL;
			}
			else
			{
				profile_speed -= speed_step_down;

				if (profile_speed < 0.0f)
				{
					profile_speed = 0.0f;
				}

				/*
				* profile_speed 到零后，不要马上关闭驱动。
				* 等实际轮速也足够低并持续若干周期。
				*/
				if ((profile_speed == 0.0f) &&
					(abs(encoder_tim2) < STOP_SPEED_THRESHOLD) &&
					(abs(encoder_tim4) < STOP_SPEED_THRESHOLD))
				{
					stop_stable_count++;

					if (stop_stable_count >= 5)
					{
						set_PWM(0, 0);
						HAL_GPIO_WritePin(STBY_GPIO_Port, STBY_Pin, GPIO_PIN_RESET);

						ResetMotorPID();
						ResetLinePID();

						start_flag = 0;
						stop_stable_count = 0;
						speed_state = MOTION_IDLE;
					}
				}
				else
				{
					stop_stable_count = 0;
				}
			}
			break;	
	}
	target_speed = (int16_t)profile_speed;
}


static void PID_ResetState(struct Pid_t *pid, float target)
{
    float current_error;

    pid->Target = target;
    pid->Out = 0.0f;
    pid->ErrorInt = 0.0f;

    current_error = pid->Target - pid->Actual;

    /*
     * 两个历史误差设成相同值：
     * 下次执行 PID_normal() 时，微分项初始为零，
     * 避免刚启动时出现 Kd 冲击。
     */
    pid->Error0 = current_error;
    pid->Error1 = current_error;
}

void ResetMotorPID(void)
{
    /*
     * Actual 不主动清零。
     * encoder_tim2、encoder_tim4 已经是当前实际测量值，
     * 保留它们可以避免控制器误以为车辆已经完全静止。
     */
    PID_ResetState(&pid_motor_left,  0.0f);
    PID_ResetState(&pid_motor_right, 0.0f);
}

void ResetLinePID(void)
{
    /*
     * 巡线目标始终为 0，即希望线路偏差为 0。
     * Actual 应保留当前 line_bias 测量值。
     */
    PID_ResetState(&pid_line, 0.0f);
}




