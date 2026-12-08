

#ifndef __DEV_ETH_H
#define __DEV_ETH_H


typedef struct{
    FlagStatus sendError;
    FlagStatus rcvError;
}devETH_t;

typedef void (* eNetRcvDecode_f)(void* buff,uint16_t len,uint8_t chn);

void devETHInit(eNetRcvDecode_f tcpRcvDecode,eNetRcvDecode_f multicastRcvDecode,rt_uint8_t carSel);
devETH_t* devETHGet(void);
int8_t devMulticastSend(uint8_t chn,void* buff,uint16_t len);
void ethIPConfig(uint8_t caSel);

#endif
