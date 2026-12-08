
#ifndef __DEV_WK2168_H
#define __DEV_WK2168_H

typedef void (* wk2168Decode_f)(uint8_t chipx,uint8_t chx,void* rcvBuff,uint16_t len);
typedef struct{
    wk2168Decode_f wk2168Decode;
}devWk2168Handler_t;

void devWk2168Init(devWk2168Handler_t);
void wk2168Write(uint8_t chipx,uint8_t chx,void* sendbuf,uint16_t len);
uint16_t wk2168RcvComplete(uint8_t chipx,uint8_t portx);
uint16_t wk2168Read(uint8_t chipx,uint8_t portx,void* rcvBuff,uint16_t len);

#endif
