#ifndef	__MOTOR_H__
#define	__MOTOR_H__


#include "main.h"


//电机最大速度电流
#define DJMotor_MaxCurrent	20000
//电机最大旋转电流
#define DJMotor_MaxRotate	20000
#define TIM2_Detect_Time    0.005f

#ifdef __cplusplus
extern "C" {
#endif

//四电机电流结构体
typedef struct
{
	float lf;
	float rf;
	float lb;
	float rb;
}DJMotor_Current;

//电机反馈值结构体

void DJMotor_Init(void);
void DJMotor_Control(void);
void DJMotor_Stop(void);
void CONTRO(void);
void FDCAN_Motor_SendCurrent(int32_t motor1, int32_t motor2, int32_t motor3, int32_t motor4);

#ifdef __cplusplus
};
#endif

#endif
