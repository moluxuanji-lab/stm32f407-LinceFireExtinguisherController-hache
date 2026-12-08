
#include <rtthread.h>
#include <rtdevice.h>
#include <board.h>
#include "devDriDin.h"

enum{
    ioDin01 = 0,
    ioDin02,
    ioDin03,
    ioDin04,
    ioDin05,
    relay1,
    pressure1,
    relay2,
    pressure2,
    ioDin06,
    ioDin07,
    ioMax
};

typedef struct{
    rt_base_t pin;
    rt_uint8_t mode;
    FlagStatus sta;
}gpioConf_t;

/*
A_OR_B          PA15     A/B carriage
RST-FIRE        PC13
MCU_KEY1-1      PD2
MCU_KEY1-2      PD3
MCU_KEY2        PD4
*/

static const gpioConf_t userGpioList[ioMax] = {
    [ioDin01]   ={GET_PIN(A,15),PIN_MODE_INPUT,SET},                        //null，（未使用）
    [ioDin02]   ={GET_PIN(C,13),PIN_MODE_INPUT_PULLUP,RESET},               //RST-FIRE
    [ioDin03]   ={GET_PIN(D,2),PIN_MODE_INPUT,RESET},                       //KEY1-1,(未使用)
    [ioDin04]   ={GET_PIN(D,3),PIN_MODE_INPUT,RESET},                       //KEY1-2，（复位）
    [ioDin05]   ={GET_PIN(D,4),PIN_MODE_INPUT,RESET},                       //KEY2，（紧急启动）
    [relay1]    ={GET_PIN(E,1),PIN_MODE_INPUT,RESET},                       //ACT1
    [pressure1] ={GET_PIN(D,13),PIN_MODE_INPUT,RESET},                      //YALI1
    [relay2]    ={GET_PIN(B,7),PIN_MODE_INPUT,RESET},                       //ACT3
    [pressure2] ={GET_PIN(B,8),PIN_MODE_INPUT,RESET},                       //YALI3
    [ioDin06]   ={GET_PIN(D,12),PIN_MODE_INPUT,RESET},                      //ACT4,(确认按钮)
    [ioDin07]   ={GET_PIN(E,0),PIN_MODE_INPUT,RESET},                       //YALI4,(取消按钮)
		
};

void devDinInit(void){
    rt_uint8_t idx = 0;
    for(idx=0; idx<ioMax; idx++){
        rt_pin_mode(userGpioList[idx].pin, userGpioList[idx].mode);
    }
}

FlagStatus devDinRead(rt_uint8_t chx){
    FlagStatus ret = RESET;
  
    if(chx < ioMax){
        if(userGpioList[chx].sta == rt_pin_read(userGpioList[chx].pin)){
            ret = SET;
        }else{
            ret = RESET;
        }
    }
    
    return ret;
}

FlagStatus feEmergencyButtonRead(void){
    return devDinRead(ioDin05);
}

FlagStatus sysResetButtonRead(void){
    return devDinRead(ioDin02)||devDinRead(ioDin04);
}

uint8_t feCarriageRead(void){
    return devDinRead(ioDin01);
}

uint8_t sureKeyRead(void){
    return devDinRead(ioDin06);
}

uint8_t cancelKeyRead(void){
    return devDinRead(ioDin07);
}

uint8_t feCarriageSelRead(void){
    uint8_t ret = 0;
    return ret;
}

FlagStatus feGasCylinderPressureRead(uint8_t chn){
    FlagStatus status = RESET;
    
    switch(chn){
    case 0:
        status = devDinRead(pressure1);
        break;
    case 1:
        status = devDinRead(pressure2);
        break;
    default:
        status = RESET;
    }
    
    return status;
}

FlagStatus feGasCylinderRelayRead(uint8_t chn){
    FlagStatus status = RESET;
    
    switch(chn){
    case 0:
        status = devDinRead(relay1);
        break;
    case 1:
        status = devDinRead(relay2);
        break;
    default:
        status = RESET;
    }
    
    return status;
}
