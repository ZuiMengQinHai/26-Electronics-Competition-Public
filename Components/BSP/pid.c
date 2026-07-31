#include "pid.h"
#include <math.h>

#define PID_ANGLE_I_SPEED_MIN_CM_S        0.30f
#define PID_ANGLE_I_SPEED_MAX_CM_S        1.20f
#define PID_ANGLE_I_ENABLE_DELAY_MS       75U
#define PID_ANGLE_I_DISABLE_DELAY_MS      30U
#define PID_ANGLE_I_ERROR_EXIT_FACTOR     1.25f

#define EPSILON 1e-5f //定义一个极小值，用于0比较

/*
 * Simple ball controller integral strategy:
 * - unwind the integral while the ball speed is too high;
 * - resume integration only after the speed falls below a lower threshold;
 * - hold the integral between the two thresholds to avoid rapid switching.
 */
#define PID_SIMPLE_I_SPEED_MAX_CM_S          0.60f
#define PID_SIMPLE_BREAKAWAY_SPEED_CM_S      0.30f
#define PID_SIMPLE_I_ERROR_DEADBAND_CM       0.95f
#define PID_SIMPLE_I_MOVING_UNWIND_STEP       0.27f
#define PID_SIMPLE_I_REVERSE_UNWIND_STEP      0.50f

typedef struct
{
	uint8_t integral_enabled;
	uint8_t stable_timer_running;
	uint8_t unstable_timer_running;
	uint8_t target_initialized;
	uint32_t stable_start_ms;
	uint32_t unstable_start_ms;
	float last_target;
} PID_AngleIntegralGate_t;

static PID_AngleIntegralGate_t pid_angle_integral_gate;

/*
 * Move the integral contribution Ki*ErrorInt toward zero by a bounded
 * amount. Limiting the contribution rather than ErrorInt makes the ramp
 * independent of the selected Ki value.
 */
static void PID_SimpleUnwindIntegral(struct Pid_t *p,
									 float max_output_step)
{
	float integral_out;

	if ((p == 0) ||
		(fabsf(p->Ki) <= EPSILON) ||
		(max_output_step <= 0.0f))
	{
		return;
	}

	integral_out = p->Ki * p->ErrorInt;

	if (integral_out > max_output_step)
	{
		integral_out -= max_output_step;
	}
	else if (integral_out < -max_output_step)
	{
		integral_out += max_output_step;
	}
	else
	{
		integral_out = 0.0f;
	}

	p->ErrorInt = integral_out / p->Ki;
}

static float PID_AngleIntegralSpeedLimit(float error_abs,
										float integral_limit)
{
	float ratio;

	if (integral_limit <= EPSILON)
	{
		return PID_ANGLE_I_SPEED_MIN_CM_S;
	}

	ratio = error_abs / integral_limit;
	if (ratio > 1.0f)
	{
		ratio = 1.0f;
	}

	return PID_ANGLE_I_SPEED_MIN_CM_S +
		   (PID_ANGLE_I_SPEED_MAX_CM_S -
			PID_ANGLE_I_SPEED_MIN_CM_S) * ratio;
}

void PID_angle_ResetIntegralState(struct Pid_t *p)
{
	if (p != 0)
	{
		p->ErrorInt = 0.0f;
	}

	pid_angle_integral_gate.integral_enabled = 0U;
	pid_angle_integral_gate.stable_timer_running = 0U;
	pid_angle_integral_gate.unstable_timer_running = 0U;
	pid_angle_integral_gate.target_initialized = 0U;
	pid_angle_integral_gate.stable_start_ms = 0U;
	pid_angle_integral_gate.unstable_start_ms = 0U;
	pid_angle_integral_gate.last_target = 0.0f;
}

//常规pid算法，并不添加一些措施，最后的输出结果会反馈到结构体的out中
void PID_normal(struct Pid_t *p)
{
	p->Error1 = p->Error0;
	p->Error0 = p->Target - p->Actual;
	
	if(p->Ki > EPSILON)
	{
		p->ErrorInt += p->Error0;
	}
	else
	{
		p->ErrorInt = 0;
	}
	
	if (p->Ki * p->ErrorInt > 1000)
	{
		p->ErrorInt = 1000 / p->Ki;
	}
	if (p->Ki * p->ErrorInt < -1000)
	{
		p->ErrorInt = -1000 / p->Ki;
	}
	
	p->Out = p->Kp * p->Error0
		   + p->Ki * p->ErrorInt
		   + p->Kd * (p->Error0 - p->Error1);
	
	if(p->Out > p->OutMax) {p->Out = p->OutMax;}
	if(p->Out < p->OutMin) {p->Out = p->OutMin;}
}

//带策略的pid算法（用于角度环控制），即当误差小于一个值后，才加入积分量，确保在转向任务的后期，转向依然快速且精准（不出现震荡）
void PID_Ki_limit(struct Pid_t *p, float integral_limit)
{
	p->Error1 = p->Error0;
	p->Error0 = p->Target - p->Actual;
	
	if (fabs(p->Error0) < integral_limit)
	{
		if(p->Ki > EPSILON)
		{
			p->ErrorInt += p->Error0;
			if (p->Ki * p->ErrorInt > 400)
			{
				p->ErrorInt = 400 / p->Ki;
			}
			if (p->Ki * p->ErrorInt < -400)
			{
				p->ErrorInt = -400 / p->Ki;
			}
		}
		else
		{
			p->ErrorInt = 0;
		}
	}
	else
	{
		p->ErrorInt = 0;
	}
	
	p->Out = p->Kp * p->Error0
		   + p->Ki * p->ErrorInt
		   + p->Kd * (p->Error0 - p->Error1);
	
	if(p->Out > p->OutMax) {p->Out = p->OutMax;}
	if(p->Out < p->OutMin) {p->Out = p->OutMin;}
}

void PID_angle(struct Pid_t *p,
			   float integral_limit,
			   float distance_error,
			   float speed_error,
			   uint32_t now_ms,
			   float actuator_limit)
{
	float p_param = distance_error;
	float d_param = speed_error;
	float error_abs = fabs(p_param);
	float speed_abs = fabs(d_param);
	float speed_limit;
	float non_integral_out;
	uint8_t stable_condition;
	uint8_t immediate_exit;
	uint8_t allow_integral_update;

	non_integral_out =
		p->Kp * p_param +
		p->Kd * d_param;

	/*
	 * A target change starts a fresh 150 ms stability observation window.
	 */
	if ((pid_angle_integral_gate.target_initialized != 0U) &&
		(fabs(p->Target -
			  pid_angle_integral_gate.last_target) > EPSILON))
	{
		PID_angle_ResetIntegralState(p);
	}
	pid_angle_integral_gate.last_target = p->Target;
	pid_angle_integral_gate.target_initialized = 1U;

	speed_limit =
		PID_AngleIntegralSpeedLimit(error_abs, integral_limit);

	stable_condition =
		((error_abs < integral_limit) &&
		 (speed_abs < speed_limit))
		? 1U : 0U;
	allow_integral_update = 0U;

	/*
	 * Clear the integral immediately when it is disabled, the ball is well
	 * outside the integral area, or P+D alone reaches the actuator limit.
	 */
	immediate_exit =
		((p->Ki <= EPSILON) ||
		 (integral_limit <= EPSILON) ||
		 (error_abs >=
		  integral_limit * PID_ANGLE_I_ERROR_EXIT_FACTOR) ||
		 ((actuator_limit > EPSILON) &&
		  (fabs(non_integral_out) >= actuator_limit)))
		? 1U : 0U;

	if (immediate_exit != 0U)
	{
		PID_angle_ResetIntegralState(p);
		pid_angle_integral_gate.last_target = p->Target;
		pid_angle_integral_gate.target_initialized = 1U;
	}
	else if (pid_angle_integral_gate.integral_enabled == 0U)
	{
		pid_angle_integral_gate.unstable_timer_running = 0U;

		if (stable_condition == 0U)
		{
			pid_angle_integral_gate.stable_timer_running = 0U;
		}
		else
		{
			if (pid_angle_integral_gate.stable_timer_running == 0U)
			{
				pid_angle_integral_gate.stable_timer_running = 1U;
				pid_angle_integral_gate.stable_start_ms = now_ms;
			}

			if ((uint32_t)(now_ms -
				 pid_angle_integral_gate.stable_start_ms) >=
				PID_ANGLE_I_ENABLE_DELAY_MS)
			{
				pid_angle_integral_gate.integral_enabled = 1U;
				pid_angle_integral_gate.stable_timer_running = 0U;
				allow_integral_update = 1U;
			}
		}
	}
	else
	{
		pid_angle_integral_gate.stable_timer_running = 0U;

		if (stable_condition != 0U)
		{
			pid_angle_integral_gate.unstable_timer_running = 0U;
			allow_integral_update = 1U;
		}
		else
		{
			if (pid_angle_integral_gate.unstable_timer_running == 0U)
			{
				pid_angle_integral_gate.unstable_timer_running = 1U;
				pid_angle_integral_gate.unstable_start_ms = now_ms;
			}

			if ((uint32_t)(now_ms -
				 pid_angle_integral_gate.unstable_start_ms) >=
				PID_ANGLE_I_DISABLE_DELAY_MS)
			{
				PID_angle_ResetIntegralState(p);
				pid_angle_integral_gate.last_target = p->Target;
				pid_angle_integral_gate.target_initialized = 1U;
			}
		}
	}

	if (allow_integral_update != 0U)
	{
		p->ErrorInt += p_param;
		if (p->Ki * p->ErrorInt > 80)
		{
			p->ErrorInt = 80 / p->Ki;
		}
		if (p->Ki * p->ErrorInt < -80)
		{
			p->ErrorInt = -80 / p->Ki;
		}
	}
	else if (pid_angle_integral_gate.integral_enabled == 0U)
	{
		p->ErrorInt = 0.0f;
	}

	p->Out = non_integral_out +
			 p->Ki * p->ErrorInt;

	/*
	 * Integral action must not be the reason the real actuator limit is
	 * exceeded. Remove it immediately and retain the original P+D command.
	 */
//	if ((actuator_limit > EPSILON) &&
//		(fabs(p->Out) >= actuator_limit) &&
//		(fabs(non_integral_out) < actuator_limit))
//	{
//		PID_angle_ResetIntegralState(p);
//		pid_angle_integral_gate.last_target = p->Target;
//		pid_angle_integral_gate.target_initialized = 1U;
//		p->Out = non_integral_out;
//	}

	if(p->Out > p->OutMax) {p->Out = p->OutMax;}
	if(p->Out < p->OutMin) {p->Out = p->OutMin;}
}

void PID_angle_simple(struct Pid_t *p,
                      float position_error,
                      float velocity_error,
                      float integral_zone,
                      float integral_out_limit)
{
    float pd_out;
    float ball_velocity;
    float ball_speed_abs;
    float candidate_integral;
    float candidate_i_out;
    float candidate_out;
    uint8_t allow_integral;

    if (p == 0)
    {
        return;
    }

    /* 保存误差，便于调试观察 */
    p->Error1 = p->Error0;
    p->Error0 = position_error;
    ball_velocity = -velocity_error;
    ball_speed_abs = fabsf(ball_velocity);

    /* 比例项和速度反馈项 */
    pd_out =
        p->Kp * position_error +
        p->Kd * velocity_error;

    allow_integral = 0U;

    /*
     * High-speed region: unwind the integral gradually. If the stored
     * integral points opposite to the current error, use the existing
     * reverse unwind step; otherwise use the existing moving unwind step.
     */
    if (ball_speed_abs > PID_SIMPLE_I_SPEED_MAX_CM_S)
    {
        if (((p->Ki * p->ErrorInt) * position_error) < 0.0f)
        {
            PID_SimpleUnwindIntegral(
                p,
                PID_SIMPLE_I_REVERSE_UNWIND_STEP);
        }
        else
        {
            PID_SimpleUnwindIntegral(
                p,
                PID_SIMPLE_I_MOVING_UNWIND_STEP);
        }
    }
    /*
     * Low-speed region: resume normal integration while the position error
     * is inside the integral zone but outside the deadband. Between the
     * high- and low-speed thresholds ErrorInt is intentionally held.
     */
    else if ((p->Ki > EPSILON) &&
             (fabsf(position_error) < integral_zone) &&
             (fabsf(position_error) >
              PID_SIMPLE_I_ERROR_DEADBAND_CM) &&
             (ball_speed_abs <
              PID_SIMPLE_BREAKAWAY_SPEED_CM_S))
    {
        candidate_integral =
            p->ErrorInt + position_error;

        /*
         * 积分限幅：
         * 限制的是最终积分输出Ki*ErrorInt。
         */
        candidate_i_out =
            p->Ki * candidate_integral;

        if (candidate_i_out > integral_out_limit)
        {
            candidate_i_out = integral_out_limit;
            candidate_integral =
                integral_out_limit / p->Ki;
        }
        else if (candidate_i_out < -integral_out_limit)
        {
            candidate_i_out = -integral_out_limit;
            candidate_integral =
                -integral_out_limit / p->Ki;
        }

        candidate_out = pd_out + candidate_i_out;

        /*
         * 基本抗积分饱和：
         * 1. 输出没有饱和，可以正常积分；
         * 2. 输出上饱和时，只允许负误差减小积分；
         * 3. 输出下饱和时，只允许正误差减小负积分。
         */
        if (((candidate_out <= p->OutMax) &&
             (candidate_out >= p->OutMin)) ||
            ((candidate_out > p->OutMax) &&
             (position_error < 0.0f)) ||
            ((candidate_out < p->OutMin) &&
             (position_error > 0.0f)))
        {
            allow_integral = 1U;
        }

        if (allow_integral != 0U)
        {
            p->ErrorInt = candidate_integral;
        }
    }

    /* PID最终输出 */
    p->Out =
        pd_out +
        p->Ki * p->ErrorInt;

    /* 最终执行器输出限幅 */
    if (p->Out > p->OutMax)
    {
        p->Out = p->OutMax;
    }
    else if (p->Out < p->OutMin)
    {
        p->Out = p->OutMin;
    }
}




