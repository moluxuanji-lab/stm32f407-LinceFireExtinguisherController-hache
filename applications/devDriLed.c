
#include <rtthread.h>
#include <rtdevice.h>
#include <board.h>
#include "devDriLed.h"

typedef struct{
    rt_base_t pin;
    rt_uint8_t mode;
    rt_uint8_t status;
}gpioConf_t;


static const gpioConf_t userGpioList[ledMax] = {
    [devLed]    ={GET_PIN(B,6),PIN_MODE_OUTPUT,PIN_LOW},//{GET_PIN(A,6),PIN_MODE_OUTPUT,PIN_LOW},//
    [errLed]    ={GET_PIN(E,2),PIN_MODE_OUTPUT,PIN_LOW},
    [dataLed]   ={GET_PIN(E,3),PIN_MODE_OUTPUT,PIN_LOW},
    [usbLed]    ={GET_PIN(E,4),PIN_MODE_OUTPUT,PIN_LOW},//{GET_PIN(A,6),PIN_MODE_OUTPUT,PIN_LOW},//
    [fireLed]   ={GET_PIN(E,5),PIN_MODE_OUTPUT,PIN_LOW},
    [actLed]    ={GET_PIN(E,6),PIN_MODE_OUTPUT,PIN_LOW},
};

static struct{
    rt_timer_t timerLed;
    rt_uint32_t onTime;
    rt_uint32_t offTime;
    rt_uint32_t count;
    FlagStatus staOn;
}devLedContext[ledMax];

static void devLedSet(rt_uint8_t chx,FlagStatus sta);

 /* 定时器超时函数 */
static void timerLedIsp(void *parameter){
    //rt_timer_stop(timer1);
    rt_uint8_t idx = 0;
    
    for(idx=0; idx<ledMax; idx++){
        if(devLedContext[idx].count < devLedContext[idx].onTime){
            //on
            devLedSet(idx,SET);
            devLedContext[idx].count++;
        }else if(devLedContext[idx].count < (devLedContext[idx].onTime+devLedContext[idx].offTime)){
            //off
            devLedSet(idx,RESET);
            devLedContext[idx].count++;
        }else{
            devLedContext[idx].count = 0x00;
        }
    }
}

void devLedConf(rt_uint8_t chx,rt_uint32_t onTime,rt_uint32_t offTime){
    if(chx < ledMax){
        if(0x00 != (onTime + offTime)){
            onTime = onTime/10 + (0x00==onTime%10 ? 0:1);
            offTime = offTime/10 + (0x00==offTime%10 ? 0:1);
            
            devLedContext[chx].onTime = onTime;
            devLedContext[chx].offTime = offTime;
            devLedContext[chx].count = devLedContext[0].count;
        }
    }
}

static void devLedSet(rt_uint8_t chx,FlagStatus sta){
    if(chx < ledMax){
        if(RESET == devLedContext[chx].staOn){
            //pin low == on
            if(RESET == sta){
                rt_pin_write(userGpioList[chx].pin,PIN_HIGH);
            }else{
                rt_pin_write(userGpioList[chx].pin,PIN_LOW);
            }
        }else{
            //pin high == on
            if(RESET != sta){
                rt_pin_write(userGpioList[chx].pin,PIN_HIGH);
            }else{
                rt_pin_write(userGpioList[chx].pin,PIN_LOW);
            }
        }
    }
}

void devLedInit(void){
    rt_uint8_t idx = 0;
    rt_memset(&devLedContext,0,sizeof(devLedContext));

    for(idx=0; idx<ledMax; idx++){
        rt_pin_mode(userGpioList[idx].pin, userGpioList[idx].mode);
        rt_pin_write(userGpioList[idx].pin, userGpioList[idx].status);
    }
    
    for(idx=0; idx<ledMax; idx++){
        devLedContext[idx].staOn = SET;
        devLedConf(devLed+idx,0,1000);
    }
    
     /* 创建定时器  周期定时器 */
    devLedContext[idx].timerLed = rt_timer_create("timerLED", timerLedIsp,
                             RT_NULL, 10,
                             RT_TIMER_FLAG_PERIODIC);
    /* 启动定时器  */
    if (devLedContext[idx].timerLed != RT_NULL){
        rt_timer_start(devLedContext[idx].timerLed);
    }
}
