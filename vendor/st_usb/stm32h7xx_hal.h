#pragma once

// CarlOSC uses the PCD driver and supplies the board clocks and time base.
#define HAL_PCD_MODULE_ENABLED
#define USE_HAL_PCD_REGISTER_CALLBACKS 0U
#define USE_RTOS 0U
#define assert_param(expression) ((void)0)
#include "stm32h7xx_hal_pcd.h"

#ifdef __cplusplus
extern "C" {
#endif
uint32_t HAL_GetTick(void);
uint32_t HAL_RCC_GetHCLKFreq(void);
void HAL_Delay(uint32_t ms);
void HAL_USB_Timeout(void);
#ifdef __cplusplus
}
#endif
