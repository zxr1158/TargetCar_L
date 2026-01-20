#ifndef	__PID_H__
#define	__PID_H__

#include "main.h"


typedef struct
{
	float Kp, Ki, Kd;
	float last_error;
	float integral;
	
	int32_t target_data;
	int32_t max_data;
}PIDController;

typedef struct {
    float kp;
    float ki;
    float kd;
    float err;
    float err_last;
    float integral;
} PID_t;


void Modify_PID_K_T(PID_t *target_pid, float Kp, float Ki, float Kd);
PIDController Creat_PID(void);
void Modify_PID_K(PIDController *target_pid, float Kp, float Ki, float Kd);
int32_t PID_Calculate(PIDController *target_pid, float detected_data, float dt);
float PID_Update(PID_t *pid, float target, float measure, float dt);

#endif
