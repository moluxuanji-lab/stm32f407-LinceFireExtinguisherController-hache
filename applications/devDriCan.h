
#ifndef __DEV_DRI_CAN_H
#define __DEV_DRI_CAN_H

typedef void (* canDecodeHandler_t)(void*,uint16_t);

int devCanInit(canDecodeHandler_t cnaDecodeHandler);
rt_err_t devCanBaudConf(enum CANBAUD baud);
rt_err_t devCanSend(void* buf,rt_uint8_t len);

//int devCan2Init(void);
//rt_err_t devCan2BaudConf(enum CANBAUD baud);
//rt_err_t devCan2Send(void* buf,rt_uint8_t len);

#endif
