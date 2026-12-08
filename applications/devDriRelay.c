
#include <rtthread.h>
#include <rtdevice.h>
#include <board.h>
#include "devDriRelay.h"

typedef struct{
    rt_base_t pin;
    rt_uint8_t mode;
    rt_uint8_t status;
}gpioConf_t;
         
static const gpioConf_t userGpioList[ioMax] = {
    [ioRelay01]   ={GET_PIN(C,7),PIN_MODE_OUTPUT,PIN_LOW},  //PC7£ºDCF4£¬±äÁ÷¹ñ1¸ÖÆ¿
    [ioRelay02]   ={GET_PIN(C,9),PIN_MODE_OUTPUT,PIN_LOW},  //PC9£ºDCF2£¬±äÁ÷¹ñ2¸ÖÆ¿
    [ioRelay03]   ={GET_PIN(C,8),PIN_MODE_OUTPUT,PIN_LOW},  //PC8£ºDCF3£¬±¨¾¯Æ÷
    [ioRelay04]   ={GET_PIN(A,8),PIN_MODE_OUTPUT,PIN_LOW},  //PA8£ºDCF1£¬Î´½Ó
    [ioRelay05]   ={GET_PIN(C,6),PIN_MODE_OUTPUT,PIN_LOW},  //PC6£º±¨¾¯Éù£¬Ô¤Áô
    [ioRelay06]   ={GET_PIN(D,15),PIN_MODE_OUTPUT,PIN_LOW}  //PD15£º±¨¾¯µÆ£¬Ô¤Áô
};

void devRelayInit(void){
    rt_uint8_t idx = 0;
    for(idx=0; idx<ioMax; idx++){
        rt_pin_mode(userGpioList[idx].pin, userGpioList[idx].mode);
        rt_pin_write(userGpioList[idx].pin, userGpioList[idx].status);
    }
}

void devRelaySet(rt_uint8_t chx,rt_uint8_t sta){
    if(chx < ioMax){
        rt_pin_write(userGpioList[chx].pin,sta);
    }
}
