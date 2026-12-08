
#ifndef __DEV_RTC_H
#define __DEV_RTC_H

#include <board.h>

void devRTCInit(void);
int devRTCSet(rt_uint16_t y,rt_uint8_t m,rt_uint8_t d,rt_uint8_t hour,rt_uint8_t min,rt_uint8_t sec);
#endif
