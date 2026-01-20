#ifndef __CHASSIS_H__
#define __CHASSIS_H__
#include "main.h"

#define Chassis_Delay			0.005				    //s
#define Chassis_Task_Delay	    Chassis_Delay * 1000    //ms

#ifdef __cplusplus
extern "C" {
#endif

void Chassis_Init(void);
void Chassis_movement(void);
void mecanum_forward_kinematics(
    float w1, float w2, float w3, float w4,
    float r, float Lx, float Ly,
    float* vx, float* vy, float* wz);
float ramp(float target, float *current, float step);
float Yaw_update(float YAW,float Current_Yaw,float Last_Yaw);
float NormalizeAngle180(float angle_deg);
#ifdef __cplusplus
};
#endif

#endif
