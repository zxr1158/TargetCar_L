//
// Created by noe on 25-8-3.
//

#include "Init.h"
#include "Robot.h"
#include "fdcan.h"
#include <cstdint>
#include "bsp_usart.h"
#include "IBUS.h"
Robot robot;
DJMotor_Feedback* motor_this;
DJMotor_Feedback Lf_data, Rf_data, Lb_data, Rb_data;
/**
 * @brief CAN1回调函数
 *
 * @param CAN_RxMessage CAN1收到的消息
 */
void can1_callback(CanRxBuffer *CAN_RxMessage)
{ 
    switch (CAN_RxMessage->header.Identifier)
    {
       case 0x201:
			motor_this = &Lf_data;
			break;
		case 0x202:
			motor_this = &Rf_data;
			break;
		case 0x203:
			motor_this = &Lb_data;
			break;
		case 0x204:
			motor_this = &Rb_data;
			break;
    }
    motor_this -> angle = ((CAN_RxMessage->data[0] << 8) | CAN_RxMessage->data[1]) * 360.0f / 8191.0f;
	motor_this -> rpm = (CAN_RxMessage->data[2] << 8) | CAN_RxMessage->data[3];
}
/**
 * @brief CAN2回调函数
 *
 * @param CAN_RxMessage CAN2收到的消息
 */
void can2_callback(CanRxBuffer *CAN_RxMessage)
{
}
/**
 * @brief CAN3回调函数
 *
 * @param CAN_RxMessage CAN3收到的消息
 */
void can3_callback(CanRxBuffer *CAN_RxMessage)
{
    switch (CAN_RxMessage->header.Identifier)
    {
        case (0x12)://01
        {
            robot.gimbal_.motor_yaw_.CanRxCpltCallback(CAN_RxMessage->data);
            break;
        }
        case (0x11)://02
        {
            robot.gimbal_.motor_pitch_.CanRxCpltCallback(CAN_RxMessage->data);
            break;
        }
        case (0x100)://03
        {
            // 超级电容控制器
            robot.supercap_.CanRxCpltCallback(CAN_RxMessage->data);
            break;
        }
        default:
            break;
    }
}

void uart1_callback(uint8_t *buffer, uint16_t length){
Remote_IBUS_to_RC(buffer);
memset(buffer, 0, length);
}
void Init()
{
   // CAN1 初始化，控制底盘
   can_init(&hfdcan1,can1_callback);
   // CAN2 初始化，与上板通讯
   //can_init(&hfdcan2,can2_callback);
   // CAN3 初始化，控制云台
   //can_init(&hfdcan3,can3_callback);
   uart_init(&huart1, uart1_callback, UART_BUFFER_SIZE);
   robot.Init();
}
