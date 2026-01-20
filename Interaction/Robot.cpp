/**
 * @file Robot.cpp
 * @author noe (noneofever@gmail.com)
 * @brief 
 * @version 0.1
 * @date 2025-08-04
 * 
 * @copyright Copyright (c) 2025
 * 
 */
#include "Robot.h"
#include "cmsis_os2.h"

// app
#include "app_chassis.h"
#include "alg_math.h"
// module
#include "dvc_mcu_comm.h"
#include "debug_tools.h"
#include "Init.h"
#include "Motor.h"
#include "Chassis.h"
#include "FREERTOS.h"
#include "main.h"
// bsp
#include "usart.h"
#include "bsp_dwt.h"
#include "IBUS.h"
#include "stm32h7xx_hal_uart.h"
#include <cmath>
extern DJMotor_Current motor_current;
extern Remote_a8x remote;
extern float MY_yaw;
extern DJMotor_Feedback Lf_data, Rf_data, Lb_data, Rb_data;
extern float X_v,Y_v,Z_w;
void Robot::Init()
{
    dwt_init(480);
    //imu_.Init();
    DJMotor_Init();
    osDelay(pdMS_TO_TICKS(5000));// 10s时间等待陀螺仪收敛数据
    virtual_yaw_angle_ = 0.0f;
    virtual_pitch_angle_ = 0.0f;

    static const osThreadAttr_t kRobotTaskAttr = {
        .name = "robot_task",
        .stack_size = 768,
        .priority = (osPriority_t) osPriorityNormal
    };
    osThreadNew(Robot::TaskEntry, this, &kRobotTaskAttr);
}

void Robot::TaskEntry(void *argument)
{
    Robot *self = static_cast<Robot *>(argument);
    self->Task();
}

void Robot::Task()
{

    for (;;)
    {   
        Chassis_movement();
        //  debug_tools_.VofaSendFloat(remote.vra);
        //  debug_tools_.VofaSendFloat(Z_w);
        //  debug_tools_.VofaSendTail();
        
        osDelay(5);// 1khz
    }
}
