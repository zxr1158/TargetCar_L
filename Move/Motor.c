#include "Motor.h"
#include "fdcan.h"
#include "PID.h"
#include "stdio.h"
#include "string.h"
#include "Init.h"

PID_t PID_MY;
PIDController pid_Lf, pid_Rf, pid_Lb, pid_Rb;
extern DJMotor_Feedback Lf_data, Rf_data, Lb_data, Rb_data;
extern DJMotor_Current motor_current;
/**
* @brief:       DJMotor_Init()
* @param:       void
* @retval:      void
* @details:    	初始化电机, 包含FDCAN初始化, TIM2初始化, 以及电机PID初始化
**/

int16_t abs16(int16_t x)
{
    if (x == INT16_MIN)   // -32768
        return INT16_MAX; // 32767，避免溢出
    return x < 0 ? -x : x;
}

void FDCAN_Motor_SendCurrent(int32_t motor1, int32_t motor2, int32_t motor3, int32_t motor4);



void DJMotor_Init()
{

	//配置PID, 选择最大值为PID允许的max_data
	pid_Lf = Creat_PID();
	pid_Lf.max_data = DJMotor_MaxCurrent > DJMotor_MaxRotate ? DJMotor_MaxCurrent : DJMotor_MaxRotate;
	
	pid_Rf = Creat_PID();
	pid_Rf.max_data = DJMotor_MaxCurrent > DJMotor_MaxRotate ? DJMotor_MaxCurrent : DJMotor_MaxRotate;
	
	pid_Lb = Creat_PID();
	pid_Lb.max_data = DJMotor_MaxCurrent > DJMotor_MaxRotate ? DJMotor_MaxCurrent : DJMotor_MaxRotate;
	
	pid_Rb = Creat_PID();
	pid_Rb.max_data = DJMotor_MaxCurrent > DJMotor_MaxRotate ? DJMotor_MaxCurrent : DJMotor_MaxRotate;
	
	//配置PID参数
	Modify_PID_K(&pid_Lf, 1.70f, 0.0f, 0.0015f);
	Modify_PID_K(&pid_Rf, 1.70f, 0.0f, 0.0015f);
	Modify_PID_K(&pid_Lb, 1.70f, 0.0f, 0.0015f);
	Modify_PID_K(&pid_Rb, 1.70f, 0.0f, 0.0015f);
	Modify_PID_K_T(&PID_MY, 1.0f,0.0f,0.003f);
}


/**
* @brief:       DJMotor_Control()
* @param:       void
* @retval:      void
* @details:    	控制电机转速, 转速rpm为反馈值, 目标电流target_data为目标, 解算实际电流actual_current
**/
void DJMotor_Control()
{
	int32_t actual_current1, actual_current2, actual_current3, actual_current4;
if (abs16(Lf_data.rpm)<=5) Lf_data.rpm=0;
if (abs16(Rf_data.rpm)<=5) Rf_data.rpm=0;
if (abs16(Lb_data.rpm)<=5) Lb_data.rpm=0;
if (abs16(Rb_data.rpm)<=5) Rb_data.rpm=0;
				
	
	actual_current1 = PID_Calculate(&pid_Lf,  Lf_data.rpm, TIM2_Detect_Time);
	actual_current2 = PID_Calculate(&pid_Rf, -Rf_data.rpm, TIM2_Detect_Time);
	actual_current3 = PID_Calculate(&pid_Lb,  Lb_data.rpm, TIM2_Detect_Time);
	actual_current4 = PID_Calculate(&pid_Rb, -Rb_data.rpm, TIM2_Detect_Time);

	FDCAN_Motor_SendCurrent(actual_current1, -actual_current2, actual_current3, -actual_current4);

	// printf("%d,%d,%d,%d\n", actual_current1, actual_current2, actual_current3, actual_current4);
}

void CONTRO(void){
FDCAN_Motor_SendCurrent(motor_current.lf, -motor_current.rf, motor_current.lb, -motor_current.rb);
}

/**
* @brief:       DJMotor_Stop()
* @param:       void
* @retval:      void
* @details:    	控制电机停止
**/
void DJMotor_Stop()
{
	FDCAN_Motor_SendCurrent(0, 0, 0, 0);
}

void FDCAN_Motor_SendCurrent(int32_t motor1, int32_t motor2, int32_t motor3, int32_t motor4)
{
	uint8_t tx_data[8];
	
    tx_data[0] = motor1 >> 8;
    tx_data[1] = motor1;
    tx_data[2] = motor2 >> 8;
    tx_data[3] = motor2;
	tx_data[4] = motor3 >> 8;
    tx_data[5] = motor3;
    tx_data[6] = motor4 >> 8;
    tx_data[7] = motor4;
	
	FDCAN_TxHeaderTypeDef tx_header;
	
	tx_header.Identifier = 0x200;
	tx_header.FDFormat = FDCAN_CLASSIC_CAN;
	tx_header.IdType = FDCAN_STANDARD_ID;
	tx_header.TxFrameType = FDCAN_DATA_FRAME;
	tx_header.DataLength = FDCAN_DLC_BYTES_8;
	tx_header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
	tx_header.BitRateSwitch = FDCAN_BRS_OFF;
	tx_header.MessageMarker = 0;
	tx_header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
	
	HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &tx_header, tx_data);
}
