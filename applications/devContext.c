
#include <string.h>
#include <stdio.h>
#include <rtthread.h>
#include <rtdevice.h>
#include <board.h>

#include "devContext.h"
#include "devID.h"

devContext_t devContext;

static void devCode(char* UDID){
    rt_uint32_t udid[3] = {0,};
    
    udid[0] = HAL_GetUIDw0();
    udid[1] = HAL_GetUIDw1();
    udid[2] = HAL_GetUIDw2();

    //rt_strncpy(UDID,devIDEncode(udid,12),15);
    sprintf(UDID,"%08X%08X%08X",udid[0],udid[1],udid[2]);
}

static void sysClock(void){
    devContext.sysClock = HAL_RCC_GetSysClockFreq();
    devContext.HCLK = HAL_RCC_GetHCLKFreq();
    devContext.PCLK1 = HAL_RCC_GetPCLK1Freq();
    devContext.PCLK2 = HAL_RCC_GetPCLK2Freq();
}

void devContextInit(void){
    rt_memset(&devContext,0,sizeof(devContext));
    
    devCode(devContext.code);
    sysClock();
    
    rt_kprintf("device code: %s\r\n",devContext.code);
    rt_kprintf("sysClock = %uHz,HCLK = %uHz,PCLK1 = %uHz,PCLK2 = %uHz\r\n",devContext.sysClock,devContext.HCLK,devContext.PCLK1,devContext.PCLK2);
}

//devContext_t devContextGet(void){
//    return devContext;
//}

devContext_t* devContextGet(void){
    return &devContext;
}








