#include "Chassis.h"
#include "Motor.h"
#include "IBUS.h"
#include "PID.h"
#include "ins_task.h"
#include "stdio.h"
#include "FreeRTOS.h"
#include "arm_math.h"
#include <stdint.h>
#define RUN_TIME 1620U
#define RUN_TIME_5 1070U
extern Remote_a8x remote;
extern PIDController pid_Lf, pid_Rf, pid_Lb, pid_Rb;
extern INS_t INS;
DJMotor_Current motor_current;
static float chassis_vx, chassis_vy,chassis_vR;
extern PID_t PID_MY;
float vitual_yaw;
uint32_t Crazy_FLag;
uint8_t Rote_ZFlag,Rote_FFlag;
uint32_t Running_Time;
extern float X_v,Y_v,Z_w;
float MY_yaw;
float Current_x=0.0f;
/**
* @brief	Chassis_Init()
* @param	void
* @retval	void
* @details	初始化底盘
**/
void Chassis_Init()
{
	//大疆电机初始化
    DJMotor_Init();
}


/**
* @brief	Rotation_Matrix()
* @param	void
* @retval	void
* @details	旋转矩阵映射Vx, Vy
**/
void Rotation_Matrix()
{
	if(fabs(remote.x) < 0.1) remote.x = 0;
	if(fabs(remote.y) < 0.1) remote.y = 0;
	if(fabs(remote.r) < 0.15) remote.r = 0;
	chassis_vx = ramp(remote.x,&Current_x, 0.001f);
	chassis_vy = remote.y ;
	chassis_vR = remote.r ;
}
void Rotation_Matrix_1()
{
	if(fabs(remote.x) < 0.1) remote.x = 0;
	if(fabs(remote.y) < 0.1) remote.y = 0;
	static float cos_theta, sin_theta;
	cos_theta = cosf(MY_yaw * PI / 180.0f);
	sin_theta = sinf(MY_yaw * PI / 180.0f);
	chassis_vx = remote.x * cos_theta - remote.y * sin_theta;
	chassis_vy = remote.x * sin_theta + remote.y * cos_theta;
	
}
void Rotation_Matrix_2(float target)
{   if(fabs(remote.r) < 0.15) remote.r = 0;
	else if(remote.r > 0.15f) remote.r = 0.1f;
	else if(remote.r < -0.15f) remote.r = -0.1f;
	chassis_vx = ramp(target,&Current_x, 0.001f);
	chassis_vy = 0.0f;
	chassis_vR = remote.r;
}
/**
* @brief	MecanumCalculate()
* @param	void
* @retval	void
* @details	解算四个电机的目标电流值, 发送给pid.target_data
**/
void MecanumCalculate()
{   
	motor_current.lf = (chassis_vx + chassis_vy) * DJMotor_MaxCurrent + chassis_vR  * DJMotor_MaxRotate;//2
	motor_current.rf = (chassis_vx - chassis_vy) * DJMotor_MaxCurrent - chassis_vR * DJMotor_MaxRotate;//1
	motor_current.lb = (chassis_vx- chassis_vy) * DJMotor_MaxCurrent +  chassis_vR  * DJMotor_MaxRotate;//4
	motor_current.rb = (chassis_vx+ chassis_vy) * DJMotor_MaxCurrent -  chassis_vR * DJMotor_MaxRotate;//3
	
	pid_Lf.target_data = motor_current.lf;
	pid_Rf.target_data = motor_current.rf;
	pid_Lb.target_data = motor_current.lb;
	pid_Rb.target_data = motor_current.rb;
}

void MecanumCalculate_1(float target)
{   float G_z=0.0f;
	if(Z_w>=0.1f)
	G_z =Z_w;
	else G_z=0.0f;
	if(fabs(target)<=0.05f)
	target=0.0f;
	float out= PID_Update(&PID_MY, target, G_z*0.01 , TIM2_Detect_Time);//PID错误
	motor_current.lf = (chassis_vx + chassis_vy) * DJMotor_MaxCurrent*0.7f + out * DJMotor_MaxRotate;//2
	motor_current.rf = (chassis_vx - chassis_vy) * DJMotor_MaxCurrent*0.7f - out * DJMotor_MaxRotate;//1
	motor_current.lb = (chassis_vx - chassis_vy) * DJMotor_MaxCurrent*0.7f+ out * DJMotor_MaxRotate;//4
	motor_current.rb = (chassis_vx + chassis_vy) * DJMotor_MaxCurrent*0.7f - out * DJMotor_MaxRotate;//3
	
	pid_Lf.target_data = motor_current.lf;
	pid_Rf.target_data = motor_current.rf;
	pid_Lb.target_data = motor_current.lb;
	pid_Rb.target_data = motor_current.rb;
}




void MecanumCalculate_Rote()
{
	motor_current.lf = 0.2f * DJMotor_MaxRotate;
	motor_current.rf = -0.2f * DJMotor_MaxRotate;
	motor_current.lb = 0.2f * DJMotor_MaxRotate;
	motor_current.rb = -0.2f * DJMotor_MaxRotate;
	
	pid_Lf.target_data = motor_current.lf;
	pid_Rf.target_data = motor_current.rf;
	pid_Lb.target_data = motor_current.lb;
	pid_Rb.target_data = motor_current.rb;
}

/**
* @brief	Chassis_movement()
* @param	void
* @retval	void
* @details	底盘移动控制, 当remote.swa为Remote_On时开启, 为Remote_Off时停止
**/
void Chassis_movement()
{
    if(remote.swa == Remote_On&&remote.swc == Remote_half)
    {
		Rotation_Matrix();
		MecanumCalculate();
		DJMotor_Control();
		Running_Time=0;
    }
    else if(remote.swa == Remote_Off||Crazy_FLag==20U)
    {
        DJMotor_Stop();
		Running_Time=0;
    }
	else if(remote.swc == Remote_Off&&remote.swa == Remote_On)
	{  
		
	if(remote.vra>=0.05){
	chassis_vx=0.0f;
	chassis_vy=0.0f;
	MecanumCalculate_1(remote.vra);
	DJMotor_Control();
	Running_Time=0;}

	
	else {
if(Running_Time<RUN_TIME)
	   {
		Rotation_Matrix_2(0.1f);
		}
		else if(Running_Time>=RUN_TIME&&Running_Time<RUN_TIME+10U)
		{
       	Rotation_Matrix_2(0.0f);
		}
		else if(Running_Time>=RUN_TIME+10U&&Running_Time<2*RUN_TIME+10U)
		{
		Rotation_Matrix_2(-0.1f);}
		else if(Running_Time>=2*RUN_TIME+10U&&Running_Time<2*RUN_TIME+20U)
		{
	   	Rotation_Matrix_2(0.0f);
		}
	    MecanumCalculate();
		DJMotor_Control();
		if(Running_Time>=2*RUN_TIME+20U)
		{Running_Time=0U;}
        Running_Time++;
	}
	
	}
	else if(remote.swc == Remote_On&&remote.swa == Remote_On)
	{  if(Running_Time<RUN_TIME_5)
	   {
		Rotation_Matrix_2(0.1f);
		}
		else if(Running_Time>=RUN_TIME_5&&Running_Time<RUN_TIME_5+10U)
		{
       	Rotation_Matrix_2(0.0f);
		}
		else if(Running_Time>=RUN_TIME_5+10U&&Running_Time<2*RUN_TIME_5+10U)
		{
		Rotation_Matrix_2(-0.1f);}
		else if(Running_Time>=2*RUN_TIME_5+10U&&Running_Time<2*RUN_TIME_5+20U)
		{
	   	Rotation_Matrix_2(0.0f);
		}
	    MecanumCalculate();
		DJMotor_Control();
		if(Running_Time>=2*RUN_TIME_5+20U)
		{Running_Time=0U;}
        Running_Time++;
		}
}


void mecanum_forward_kinematics(
    float w1, float w2, float w3, float w4,
    float r, float Lx, float Ly,
    float* vx, float* vy, float* wz)
{
    float R = Lx + Ly;

    *vx = r * (w1 - w2 - w3 + w4) ;
    *vy = r * (w1 + w2 - w3 - w4) ;
    *wz = r * (w1 +w2 + w3 + w4) / (48.0f * R);
}//旋转速度计算

float ramp(float target, float *current, float step)
{  if(target==0.0f)
	{
	*current=target;
	return target;
	}
    else if (target > *current + step)
    {*current=*current + step;
	return *current;}
    else if (target < *current - step)
	{*current = *current - step;
    return *current;}
	else 
	return target;
}

float Yaw_update(float YAW,float Current_Yaw,float Last_Yaw)
{
	float Yaw_diff = Current_Yaw - Last_Yaw;
	if (Yaw_diff > 180.0f)
	{
		YAW -= (360.0f - Yaw_diff);
	}
	else if (Yaw_diff < -180.0f)
	{
		YAW += (360.0f + Yaw_diff);
	}
	else
	{
		YAW += Yaw_diff;
	}
	return YAW;
}

float NormalizeAngle180(float angle_deg)
{
    while (angle_deg > 180.0f)
        angle_deg -= 360.0f;
    while (angle_deg < -180.0f)
        angle_deg += 360.0f;
    return angle_deg;
}



