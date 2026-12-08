
#ifndef __DEV_DRI_RELAY_H__
#define __DEV_DRI_RELAY_H__

/* chx = 0~2,sta = PIN_LOW/PIN_HIGH*/
void devRelaySet(rt_uint8_t chx,rt_uint8_t sta);
void devRelayInit(void);

enum{
    ioRelay01 = 0,
    ioRelay02,
    ioRelay03,
    ioRelay04,
    ioRelay05,
    ioRelay06,
    ioMax
};

#endif

