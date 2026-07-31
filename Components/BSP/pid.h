#ifndef __PID_H
#define __PID_H

#include "main.h"

struct Pid_t
{
	float Target;
	float Actual;
	float Out;
	
	float Kp;
	float Ki;
	float Kd;
	
	float Error0;
	float Error1;
	float ErrorInt;
	
	float OutMax;
	float OutMin;
};


void PID_normal(struct Pid_t *p);
void PID_Ki_limit(struct Pid_t *p, float integral_limit);
void PID_angle(struct Pid_t *p,
			   float integral_limit,
			   float distance_error,
			   float speed_error,
			   uint32_t now_ms,
			   float actuator_limit);
void PID_angle_simple(struct Pid_t *p,
                      float position_error,
                      float velocity_error,
                      float integral_zone,
                      float integral_out_limit);
void PID_angle_ResetIntegralState(struct Pid_t *p);


#endif
