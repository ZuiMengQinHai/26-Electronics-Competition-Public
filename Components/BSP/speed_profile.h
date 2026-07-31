#ifndef __SPEED_PROFILE_H
#define __SPEED_PROFILE_H

#include "main.h"

typedef enum
{
    MOTION_IDLE,       // 静止、驱动关闭
    MOTION_ACCEL,      // 梯形加速段
    MOTION_CRUISE,     // 匀速段
    MOTION_DECEL       // 梯形减速段
} MotionState_t;

typedef enum
{
    SPEED_PROFILE_HIGH = 0,
    SPEED_PROFILE_LOW,
    SPEED_PROFILE_COUNT
} SpeedProfileId_t;

typedef struct
{
    float cruise_speed;
    float accel_time_s;
    float decel_time_s;
} SpeedProfileConfig_t;


extern volatile uint8_t run_request;
extern volatile MotionState_t speed_state;

void ResetMotorPID(void);
void ResetLinePID(void);
uint8_t Motion_ProfileSelect(SpeedProfileId_t profile_id);
void Motion_ProfileUpdate(void);


#endif 
