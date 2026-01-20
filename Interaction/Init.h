//
// Created by noe on 25-8-3.
//

#ifndef INIT_H
#define INIT_H

#ifdef __cplusplus
extern "C" {
#endif
#include "stm32h7xx_hal.h"
typedef struct
{
	int16_t angle;
	int16_t rpm;
}DJMotor_Feedback;

void Init();
#ifdef __cplusplus
};
#endif

#endif //INIT_H
