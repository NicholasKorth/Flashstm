/*
 * system_stm32g4xx.c
 *
 * Placeholder. Copy this file from:
 * Drivers/CMSIS/Device/ST/STM32G4xx/Source/Templates/system_stm32g4xx.c
 */
#include "stm32g4xx.h"

void SystemInit(void)
{
  /* FPU settings ------------------------------------------------------------*/
  #if (__FPU_PRESENT == 1) && (__FPU_USED == 1)
    SCB->CPACR |= ((3UL << 10*2)|(3UL << 11*2));  /* set CP10 and CP11 Full Access */
  #endif
}
