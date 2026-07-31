#ifndef __CONTROL_H
#define __CONTROL_H

#include "main.h"
#include "maixcam_link.h"

extern int16_t encoder_tim2;
extern int16_t encoder_tim4;
extern struct Pid_t pid_motor_left;
extern struct Pid_t pid_motor_right;
extern struct Pid_t pid_angle;
extern struct Pid_t pid_line;
extern int16_t target_speed;
extern uint8_t count_check;
extern uint8_t count_test;
extern uint16_t count_error_correction;
extern uint8_t start_flag;
extern volatile uint32_t encoder_total_count;
extern MaixCam_ControlSample_t camera_local;
extern float ball_max_control_pulse_count;
extern float ball_target_position_cm;

void test_set_PWM(int16_t target_speed_left, int16_t target_speed_right, int16_t target_speed_set);
void target_angle_pid_calculate(float target_angle);
void normal_work(void);
void showtime_limit(void);
void pid_control_line(void);
void pid_control_white(void);
void pid_control_turn(void);
int myabs(int a);
float angle_normalization(float angle);
void reset_all(void);
void BallControl_MotorService(void);
void BallControl_SetTargetCm(float target_cm);
void BallControl_SetTargetRangeCm(float target_cm,
                                  float minimum_cm,
                                  float maximum_cm);
uint8_t BallControl_IsTargetStable(void);
uint8_t BallControl_GetState(float *position_cm, float *velocity_cm_s);
static void StopPoint_Update(uint8_t active_count);
void check_turn(float target_left, float target_right);


#endif
