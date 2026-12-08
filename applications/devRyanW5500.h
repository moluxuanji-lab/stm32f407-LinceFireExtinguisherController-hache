
#ifndef __DEV_RYAN_W5500_H
#define __DEV_RYAN_W5500_H

#include "devETH.h"

//#define USE_W5500 true
#define USE_W5500 true


#if (false != USE_W5500)
//do not use w5500
void devRyanW5500Init(eNetRcvDecode_f multicastRcvDecode,rt_uint8_t ipSel);
void w5500Static(char* ip_addr, char* gw_addr, char* nm_addr);
void devRyanW5500Multicast(void);
void devRyanW5500MulSend(void* buff,rt_uint16_t len);

#define devW5500Init(a,b)       devRyanW5500Init(a,b)
#define devW5500Static(a,b,c)   w5500Static(a,b,c)
#define devW5500Multicast()     devRyanW5500Multicast()
#define devW5500MulSend(a,b)    devRyanW5500MulSend(a,b)

#else
//do not use w5500
#define devW5500Init(a,b)
#define devW5500Static(a,b,c)
#define devW5500Multicast() 
#define devW5500MulSend(a,b)

#endif



#endif
