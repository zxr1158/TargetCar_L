#ifndef	__IBUS_H__
#define	__IBUS_H__
#include "main.h"
#define Remote_On	2000
#define Remote_Off	1000
#define Remote_half 1500
#ifdef __cplusplus
extern "C" {
#endif
typedef struct
{
	float x;
	float y;
	float r;

	uint16_t swa;
	uint16_t swc;
	float vra;
}Remote_a8x;
void Remote_IBUS_to_RC(uint8_t* array);  // C函数声明

#ifdef __cplusplus
}
#endif

#endif
