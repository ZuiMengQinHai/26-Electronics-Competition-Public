 #include "control.h"
 #include "tim.h"
 #include "pid.h"
 #include "motor_func.h"
 #include "BSP_USART.h"
 #include "line_sensor.h"
 #include "task.h"
 #include "speed_profile.h"
 #include "maixcam_link.h"
 #include <stdio.h>
 #include <math.h>
 

#define STOP_POINT_MIN_COUNT       3U
#define STOP_POINT_CONFIRM_COUNT   2U

static uint8_t stop_point_confirm_count = 0;
static uint8_t stop_point_latched = 0;
static uint8_t stop_detection_armed = 0;
int16_t encoder_tim2;
int16_t encoder_tim4;
uint8_t count_check = 0;
uint8_t count_test = 0;
int16_t target_speed = 0;
uint8_t count_first = 1;
uint16_t count_error_correction = 0;
uint8_t start_flag = 0;
uint8_t stop_count;
volatile uint32_t encoder_total_count = 0;
float keep_balance = 20;

MaixCam_ControlSample_t camera_local;			//用于存放摄像机数据，便于后续显示
float ball_target_position_cm = 0.0f;	/* 钢球目标位置，摄像头中心为0 cm */
static float held_beam_angle_deg = 0.0f;		/* 当前保持的带符号步进电机脉冲命令 */
static uint8_t camera_sequence_initialized = 0U;/* 用于判断摄像头是否产生了新帧 */
static uint32_t last_camera_sequence = 0U;
static float last_camera_position_cm = 0.0f;	/* 最近一次控制所使用的摄像头数据 */
static float last_camera_velocity_cm_s = 0.0f;
static uint8_t camera_control_valid = 0U;		/* 摄像头控制状态 */
static uint8_t ball_target_reached = 0U;
static float ball_target_reference_cm = 0.0f;
static uint8_t ball_target_range_enabled = 0U;
static float ball_target_range_minimum_cm = 0.0f;
static float ball_target_range_maximum_cm = 0.0f;
static uint8_t ball_target_confirm_timing = 0U;
static uint32_t ball_target_condition_start_ms = 0U;

#define BALL_TARGET_POSITION_TOLERANCE_CM  0.9f
#define BALL_TARGET_SPEED_TOLERANCE_CM_S   0.4f
#define BALL_TARGET_CONFIRM_TIME_MS        90U
#define BALL_TARGET_RELEASE_TOLERANCE_CM   1.1f

/* Signed pulse-command limit: +/-150 pulses. */
float ball_max_control_pulse_count = 200.0f;
static float ball_motor_direction_sign = 1.0f;

float accel_feedforward_pulse = 0;
float turn_feedforward_pulse = 0;

#define BALL_POSITION_LPF_ALPHA  0.85f
#define BALL_VELOCITY_LPF_ALPHA  0.85f

static uint8_t ball_camera_lpf_initialized = 0U;
static float ball_filtered_position_cm = 0.0f;
static float ball_filtered_velocity_cm_s = 0.0f;

typedef struct
{
	uint32_t command_id;
	uint32_t camera_sequence;
	float target_pulse_count;
	uint8_t camera_valid;
} BallMotorCommand_t;

static BallMotorCommand_t ball_motor_commands[2];
static volatile uint8_t ball_motor_active_index = 0U;
static uint32_t ball_motor_next_command_id = 0U;
static uint32_t ball_motor_last_sent_id = 0U;

static void BallControl_Update(void);
static float BallControl_Clamp(float value, float minimum, float maximum);
static void BallControl_ResetPid(void);


struct Pid_t pid_motor_left = {
	.Target = 0,
	.Kp = 0.35,//0.4,
	.Ki = 0.185,//0.2,
	.Kd = 0.052,//0.15,
	.OutMax = 1000,
	.OutMin = -1000,
};
struct Pid_t pid_motor_right = {
	.Target = 0,
	.Kp = 0.32,//0.39,
	.Ki = 0.19,//0.2,
	.Kd = 0.065,//0.16,
	.OutMax = 1000,
	.OutMin = -1000,
};

struct Pid_t pid_line = {
	.Target = 0,
	.Kp = 40,
	.Ki = 2,
	.Kd = 9,
	.OutMax = 1000,
	.OutMin = -1000,
};

struct Pid_t pid_angle = {
	.Target = 0,
	.Kp = 12.7,//13.5
	.Ki = 0.15,//0.26、0.1
	.Kd = 9.2,//9.2
	//行驶参数和不行驶控制车子的参数是不一致的，不行驶时的参数：12、0.14、8.2；行驶时：13.5、0.26、13.2
	.OutMax = 200,
	.OutMin = -200,
};


/* 重写 HAL 库的定时器周期溢出回调函数 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    /* 判断是否是 TIM6 触发的中断 */
    if (htim->Instance == TIM6)
    {
		//当灯正常闪烁时，程序才在正常工作（暂时无法工作）
		if(shine_flag == 1){
			count_check ++;
			HAL_GPIO_WritePin(RED_GPIO_Port, RED_Pin, GPIO_PIN_RESET);
			HAL_GPIO_WritePin(GREEN_GPIO_Port, GREEN_Pin, GPIO_PIN_RESET);
			HAL_GPIO_WritePin(BLUE_GPIO_Port, BLUE_Pin, GPIO_PIN_RESET);
			if (count_check >= 25){
				count_check = 0;
				shine_flag = 0;
			}
		}
		else{
			HAL_GPIO_WritePin(RED_GPIO_Port, RED_Pin, GPIO_PIN_SET);
			HAL_GPIO_WritePin(GREEN_GPIO_Port, GREEN_Pin, GPIO_PIN_SET);
			HAL_GPIO_WritePin(BLUE_GPIO_Port, BLUE_Pin, GPIO_PIN_SET);
		}
		
		//用于确保主循环中，不会出现太多的
		showtime_limit();
		
		//该定时器中断，用于读取编码器接口的内容，然后做pid控制，后续还会添加检测光电传感器位置即偏差的内容和转动目标角度的内容
		//读编码器
		encoder_tim2 = (int16_t)__HAL_TIM_GET_COUNTER(&htim3);
		encoder_tim4 = (int16_t)__HAL_TIM_GET_COUNTER(&htim8);  
		__HAL_TIM_SET_COUNTER(&htim3, 0);
		__HAL_TIM_SET_COUNTER(&htim8, 0);
		pid_motor_left.Actual = encoder_tim2;
		pid_motor_right.Actual = encoder_tim4;
		//读角度
		
		
		//读光电传感器
		get_line_state();
		stop_count = Line_GetActiveCount();
		StopPoint_Update(stop_count);
		pid_line.Actual = line_bias_turn_calculate();
		
		
		//用于任务控制的部分内容
		if (start_flag == 1U)
		{
			switch (run_mode)
			{
				case 1U:
					/* 任务1：高速巡线 */
					Motion_ProfileUpdate();
					pid_control_line();
					break;

				case 2U:
					/* 任务2：小车不行驶，仅执行钢球控制任务。 */
					task2();
					break;

				case 3U:
				case 4U:
				case 5U:
					/* 任务3、任务4、任务5：共用低速巡线。 */
					Motion_ProfileUpdate();
					pid_control_line();
					//check_turn(pid_motor_left.Target, pid_motor_right.Target);
					if (speed_state == MOTION_ACCEL){
						accel_feedforward_pulse = 50;
					}
					else if (speed_state == MOTION_DECEL){
						accel_feedforward_pulse = -50;
					}
					else{accel_feedforward_pulse = 0;}
					break;

				default:
					break;
			}
		}
		
		//测试获取摄像头串口数据是否成功
		//camera_control_valid = MaixCam_GetLatest(&camera_local, HAL_GetTick());
		if (!((start_flag == 1U) && (run_mode == 2U)))
		{
			task2_reset();
		}
		BallControl_Update();
	} 
}


void test_set_PWM(int16_t target_speed_left, int16_t target_speed_right, int16_t target_speed_set)
{
	pid_motor_left.Target = target_speed_left;
	pid_motor_right.Target = target_speed_right;
	target_speed = target_speed_set;
}


void showtime_limit()
{
	if (count_test == 0){
		count_test = 1;
	}else{
		count_test = 0;
	}
}

void pid_control_line()
{
	PID_Ki_limit(&pid_line, 20);
	pid_motor_left.Target = target_speed - pid_line.Out;
	pid_motor_right.Target = target_speed + pid_line.Out;
	PID_normal(&pid_motor_left);
	PID_normal(&pid_motor_right);
	set_PWM((int16_t)pid_motor_left.Out, (int16_t)pid_motor_right.Out);	
}



void reset_all(void)
{
	// 停止电机并禁用驱动
	test_set_PWM(0, 0, 0);
	HAL_GPIO_WritePin(STBY_GPIO_Port, STBY_Pin, GPIO_PIN_RESET);

	// task.c 状态机变量

	// control.c 变量
	count_first = 1;
	count_error_correction = 0;
	start_flag = 0;
	count_check = 0;
	count_test = 0;
	encoder_tim2 = 0;
	encoder_tim4 = 0;
	pid_angle.Target = 0;

	// pid_motor_left
	pid_motor_left.Actual = 0;
	pid_motor_left.ErrorInt = 0;
	pid_motor_left.Error0 = 0;
	pid_motor_left.Error1 = 0;
	pid_motor_left.Out = 0;

	// pid_motor_right
	pid_motor_right.Actual = 0;
	pid_motor_right.ErrorInt = 0;
	pid_motor_right.Error0 = 0;
	pid_motor_right.Error1 = 0;
	pid_motor_right.Out = 0;

	// pid_angle
	pid_angle.Actual = 0;
	PID_angle_ResetIntegralState(&pid_angle);
	pid_angle.Error0 = 0;
	pid_angle.Error1 = 0;
	pid_angle.Out = 0;
	ball_target_reached = 0U;
	ball_target_reference_cm = ball_target_position_cm;
	ball_target_confirm_timing = 0U;
	ball_target_condition_start_ms = 0U;
	ball_camera_lpf_initialized = 0U;

	// pid_line
	pid_line.Actual = 0;
	pid_line.ErrorInt = 0;
	pid_line.Error0 = 0;
	pid_line.Error1 = 0;
	pid_line.Out = 0;

	// line_sensor.c
	last_line_bias = 0;
	memset(line_state, 0, sizeof(line_state));
}

static void StopPoint_Update(uint8_t active_count)
{
    static uint32_t left_total_count = 0;
    static uint32_t right_total_count = 0;
    static uint8_t counting_active = 0;
    static uint8_t distance_stop_latched = 0;
    const uint32_t stop_trigger_count = 1560000UL;//告诉模式为1560000UL
    int32_t left_delta;
    int32_t right_delta;

    /* 停车条件已改为编码器累计值，不再使用光电点数。 */
    (void)active_count;

    /*
     * K3先置位run_request，随后Motion_ProfileUpdate才会将
     * MOTION_IDLE切换为MOTION_ACCEL。在这里为新一轮运行清零。
     */
    if (speed_state == MOTION_IDLE)
    {
        if (run_request != 0U)
        {
            left_total_count = 0;
            right_total_count = 0;
            encoder_total_count = 0;
            distance_stop_latched = 0;
            counting_active = 1;
        }
        else
        {
            counting_active = 0;
        }
        return;
    }

    /* 系统复位后不再累计静止时的编码器噪声。 */
    if (start_flag == 0U)
    {
        left_total_count = 0;
        right_total_count = 0;
        encoder_total_count = 0;
        distance_stop_latched = 0;
        counting_active = 0;
        return;
    }

    if (counting_active == 0U)
    {
        left_total_count = 0;
        right_total_count = 0;
        encoder_total_count = 0;
        distance_stop_latched = 0;
        counting_active = 1;
    }

    /* 分别取左右编码器本周期增量的绝对值。 */
    left_delta = (int32_t)encoder_tim2;
    right_delta = (int32_t)encoder_tim4;

    if (left_delta < 0)
    {
        left_delta = -left_delta;
    }
    if (right_delta < 0)
    {
        right_delta = -right_delta;
    }

    left_total_count += (uint32_t)left_delta;
    right_total_count += (uint32_t)right_delta;

    /* 左右轮累计值的平均数作为车辆中心行驶计数。 */
    encoder_total_count =
        (uint32_t)(((uint64_t)left_total_count + right_total_count) / 2U);

    /*
     * 达到15.6万计数后仅触发一次停止请求，原有梯形速度
     * 状态机将run_request == 0转换为MOTION_DECEL。
     */
    if ((distance_stop_latched == 0U) &&
        ((speed_state == MOTION_ACCEL) ||
         (speed_state == MOTION_CRUISE)) &&
        (encoder_total_count >= stop_trigger_count))
    {
        distance_stop_latched = 1;
        run_request = 0U;
    }
}


static void BallControl_Update(void)
{
    MaixCam_ControlSample_t camera;
	BallMotorCommand_t *command;
	uint8_t next_index;
	uint8_t need_safe_command;
	uint8_t target_reached_now;
	uint8_t position_in_target_range;
	uint32_t now_ms;
	float position_error_cm;
	float velocity_error_cm_s;
	float target_pulse_command;

	now_ms = HAL_GetTick();

	/*
	 * Only publish one neutral command when normal control becomes invalid.
	 * This avoids sending the same zero-degree command every TIM6 period.
	 */
	need_safe_command =
		((camera_control_valid != 0U) ||
		 (camera_sequence_initialized != 0U) ||
		 (held_beam_angle_deg != 0.0f))
		? 1U : 0U;

	if ((balance_flag == 0U) ||
		(!MaixCam_GetLatest(&camera, now_ms)))
	{
		camera_control_valid = 0U;
		camera_sequence_initialized = 0U;
		held_beam_angle_deg = 0.0f;
		ball_target_reached = 0U;
		ball_target_reference_cm = ball_target_position_cm;
		ball_target_confirm_timing = 0U;
		ball_target_condition_start_ms = 0U;
		ball_camera_lpf_initialized = 0U;
		BallControl_ResetPid();

		if (need_safe_command != 0U)
		{
			next_index =
				(uint8_t)(ball_motor_active_index ^ 1U);
			command = &ball_motor_commands[next_index];

			ball_motor_next_command_id++;
			command->command_id = ball_motor_next_command_id;
			command->camera_sequence = last_camera_sequence;
			command->target_pulse_count = 0.0f;
			command->camera_valid = 0U;

			__DMB();
			ball_motor_active_index = next_index;
		}

		return;
	}

	/* Keep a diagnostic copy, but calculate from this local snapshot. */
	camera_local = camera;
	camera_control_valid = 1U;

	/* Recalculate the controller only when a new vision frame arrives. */
	if (camera_sequence_initialized != 0U)
	{
		if (camera.sequence == last_camera_sequence)
		{
			return;
		}
	}
	else
	{
		camera_sequence_initialized = 1U;
	}

	last_camera_sequence = camera.sequence;
	if (ball_camera_lpf_initialized == 0U)
	{
		ball_camera_lpf_initialized = 1U;
		ball_filtered_position_cm =
			camera.predicted_position_cm;
		ball_filtered_velocity_cm_s =
			camera.velocity_cm_s;
	}
	else
	{
		ball_filtered_position_cm +=
			BALL_POSITION_LPF_ALPHA *
			(camera.predicted_position_cm -
			ball_filtered_position_cm);

		ball_filtered_velocity_cm_s +=
			BALL_VELOCITY_LPF_ALPHA *
			(camera.velocity_cm_s -
			ball_filtered_velocity_cm_s);
	}
	
	last_camera_position_cm = camera.predicted_position_cm;
	last_camera_velocity_cm_s = camera.velocity_cm_s;

	position_error_cm =
		ball_target_position_cm -
		ball_filtered_position_cm;
	velocity_error_cm_s =
		-ball_filtered_velocity_cm_s;
	target_reached_now = 0U;
	if (ball_target_range_enabled != 0U)
	{
		position_in_target_range =
			((ball_filtered_position_cm >= ball_target_range_minimum_cm) &&
			 (ball_filtered_position_cm <= ball_target_range_maximum_cm))
			? 1U : 0U;
	}
	else
	{
		position_in_target_range =
			((position_error_cm > -BALL_TARGET_POSITION_TOLERANCE_CM) &&
			 (position_error_cm <  BALL_TARGET_POSITION_TOLERANCE_CM))
			? 1U : 0U;
	}

	/*
	 * A changed target releases the previous reached latch and requires a
	 * fresh approach to the new target.
	 */
	if ((ball_target_position_cm != ball_target_reference_cm))
	{
		ball_target_reached = 0U;
		ball_target_reference_cm = ball_target_position_cm;
		ball_target_confirm_timing = 0U;
		ball_target_condition_start_ms = 0U;
		BallControl_ResetPid();
	}

	if ((ball_target_reached != 0U) &&
		(((ball_target_range_enabled != 0U) &&
		  ((ball_filtered_position_cm < ball_target_range_minimum_cm) ||
		   (ball_filtered_position_cm > ball_target_range_maximum_cm))) ||
		 ((ball_target_range_enabled == 0U) &&
		  ((position_error_cm > BALL_TARGET_RELEASE_TOLERANCE_CM) ||
		   (position_error_cm < -BALL_TARGET_RELEASE_TOLERANCE_CM)))))
	{
		ball_target_reached = 0U;
		ball_target_confirm_timing = 0U;
		ball_target_condition_start_ms = 0U;
		BallControl_ResetPid();
	}

	/* Target and Actual are retained for observation in the debugger. */
	pid_angle.Target = ball_target_position_cm;
	pid_angle.Actual = ball_filtered_position_cm;

	if ((ball_target_reached == 0U) &&
		(position_in_target_range != 0U) &&
		(ball_filtered_velocity_cm_s > -BALL_TARGET_SPEED_TOLERANCE_CM_S) &&
		(ball_filtered_velocity_cm_s <  BALL_TARGET_SPEED_TOLERANCE_CM_S))
	{
		if (ball_target_confirm_timing == 0U)
		{
			ball_target_confirm_timing = 1U;
			ball_target_condition_start_ms = now_ms;
		}
		else if ((uint32_t)(now_ms -
				 ball_target_condition_start_ms) >=
				 BALL_TARGET_CONFIRM_TIME_MS)
		{
			ball_target_reached = 1U;
			target_reached_now = 1U;
			ball_target_confirm_timing = 0U;
			BallControl_ResetPid();
		}
	}
	else if (ball_target_reached == 0U)
	{
		ball_target_confirm_timing = 0U;
		ball_target_condition_start_ms = 0U;
	}

	/*
	 * Keep the motor at the neutral command after reaching the target.
	 * Publish zero once on the transition, then stop recalculating PID.
	 */
	if ((ball_target_reached != 0U) &&
		(target_reached_now == 0U))
	{
		return;
	}

	/*
	 * Reuse the existing position/velocity PID function without changing
	 * Kp, Ki, Kd, OutMax, or OutMin.
	 */
	if (ball_target_reached == 0U)
	{
//		PID_angle(&pid_angle,
//				  1.8f,
//				  position_error_cm,
//				  velocity_error_cm_s,
//				  now_ms,
//				  ball_max_control_pulse_count);
		PID_angle_simple(&pid_angle,
                     position_error_cm,
                     velocity_error_cm_s,
                     6.0f,     /* 积分作用范围：±1.8 cm */
                     120.0f);   /* 积分项输出限幅：±45 */

		target_pulse_command =
			ball_motor_direction_sign * pid_angle.Out + keep_balance;// + accel_feedforward_pulse;//turn_feedforward_pulse;
		target_pulse_command =
			BallControl_Clamp(target_pulse_command,
							  -ball_max_control_pulse_count,
							   ball_max_control_pulse_count);
		held_beam_angle_deg = target_pulse_command;
	}

	/*
	 * Publish the complete calculation into the inactive slot, then switch
	 * the active index. The main loop therefore sees one coherent command.
	 */
	next_index =
		(uint8_t)(ball_motor_active_index ^ 1U);
	command = &ball_motor_commands[next_index];

	ball_motor_next_command_id++;
	command->command_id = ball_motor_next_command_id;
	command->camera_sequence = camera.sequence;
	command->target_pulse_count = held_beam_angle_deg;
	command->camera_valid = 1U;

	__DMB();
	ball_motor_active_index = next_index;
}

static float BallControl_Clamp(float value, float minimum, float maximum)
{
    if (value > maximum){return maximum;}
    if (value < minimum){return minimum;}
	return value;
}

static void BallControl_ResetPid(void)
{
    PID_angle_ResetIntegralState(&pid_angle);
    pid_angle.Error0 = 0.0f;
    pid_angle.Error1 = 0.0f;
    pid_angle.Out = 0.0f;
}

void BallControl_SetTargetCm(float target_cm)
{
	if (ball_target_range_enabled != 0U)
	{
		ball_target_range_enabled = 0U;
		ball_target_reached = 0U;
		ball_target_confirm_timing = 0U;
		ball_target_condition_start_ms = 0U;
		BallControl_ResetPid();
	}

	if (ball_target_position_cm != target_cm)
	{
		ball_target_position_cm = target_cm;
	}
}

void BallControl_SetTargetRangeCm(float target_cm,
								  float minimum_cm,
								  float maximum_cm)
{
	float temporary_cm;
	uint8_t configuration_changed;

	if (minimum_cm > maximum_cm)
	{
		temporary_cm = minimum_cm;
		minimum_cm = maximum_cm;
		maximum_cm = temporary_cm;
	}

	configuration_changed =
		((ball_target_range_enabled == 0U) ||
		 (ball_target_position_cm != target_cm) ||
		 (ball_target_range_minimum_cm != minimum_cm) ||
		 (ball_target_range_maximum_cm != maximum_cm))
		? 1U : 0U;

	ball_target_position_cm = target_cm;
	ball_target_range_minimum_cm = minimum_cm;
	ball_target_range_maximum_cm = maximum_cm;
	ball_target_range_enabled = 1U;

	if (configuration_changed != 0U)
	{
		ball_target_reached = 0U;
		ball_target_confirm_timing = 0U;
		ball_target_condition_start_ms = 0U;
		BallControl_ResetPid();
	}
}

uint8_t BallControl_IsTargetStable(void)
{
	return ball_target_reached;
}

uint8_t BallControl_GetState(float *position_cm, float *velocity_cm_s)
{
	if (camera_control_valid == 0U)
	{
		return 0U;
	}

	if (position_cm != 0)
	{
		*position_cm = last_camera_position_cm;
	}
	if (velocity_cm_s != 0)
	{
		*velocity_cm_s = last_camera_velocity_cm_s;
	}

	return 1U;
}

void BallControl_MotorService(void)
{
	BallMotorCommand_t local_command;
	uint8_t index_before;
	uint8_t index_after;

	/*
	 * Copy one complete active slot. If TIM6 publishes while the copy is in
	 * progress, repeat the copy before constructing the UART4 packet.
	 */
	do
	{
		index_before = ball_motor_active_index;
		__DMB();
		local_command = ball_motor_commands[index_before];
		__DMB();
		index_after = ball_motor_active_index;
	}
	while (index_before != index_after);

	if ((local_command.command_id == 0U) ||
		(local_command.command_id == ball_motor_last_sent_id))
	{
		return;
	}

	ball_motor_last_sent_id = local_command.command_id;

	/*
	 * target_angle is the existing interface name; its value is already a
	 * signed pulse command in the range -80 to 80, with no angle conversion.
	 */
	set_step_motor_angle(local_command.target_pulse_count);
}

void check_turn(float target_left, float target_right)
{
    float speed_difference;

    speed_difference = target_left - target_right;

    /* 手动取得浮点数绝对值，避免使用只适用于int的abs() */
    if (speed_difference < 0.0f)
    {
        speed_difference = -speed_difference;
    }

    /* 使用浮点除法，差速800对应12个前馈脉冲 */
    turn_feedforward_pulse =
        speed_difference / 800.0f * 12.0f;
}

//void pid_control_white()
//{
//	PID_Ki_limit(&pid_angle, 0.3);
//	pid_motor_left.Target = target_speed + pid_angle.Out;
//	pid_motor_right.Target = target_speed - pid_angle.Out;
//	PID_normal(&pid_motor_left);
//	PID_normal(&pid_motor_right);
//	set_PWM((int16_t)pid_motor_left.Out, (int16_t)pid_motor_right.Out);
//}

//void pid_control_turn()
//{
//	pid_motor_left.Target = target_speed;
//	pid_motor_right.Target = -target_speed;
//	PID_normal(&pid_motor_left);
//	PID_normal(&pid_motor_right);
//	set_PWM((int16_t)pid_motor_left.Out, (int16_t)pid_motor_right.Out);	
//}





