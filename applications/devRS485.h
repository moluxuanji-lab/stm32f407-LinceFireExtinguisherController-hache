
#ifndef __DEV_RS485_H
#define __DEV_RS485_H


void devRS485Init(void);
uint16_t devRS485Read(uint8_t portx,uint8_t* buff,uint16_t len,uint16_t msTimeout);
void devRS485Write(uint8_t portx,void* buff,uint16_t len);

#endif
