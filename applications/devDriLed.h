
#ifndef __DEV_DRI_LED_H
#define __DEV_DRI_LED_H


enum{
    devLed = 0,
    errLed,
    dataLed,
    usbLed,
    fireLed,
    actLed,
    ledMax
};

void devLedInit(void);
void devLedConf(rt_uint8_t chx,rt_uint32_t onTime,rt_uint32_t offTime);

#endif

