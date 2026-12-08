
#include <rtthread.h>
#include <rtdevice.h>
#include <board.h>
#include "devWk2168.h"

static void wk2168Decode(uint8_t chipx,uint8_t chx,void* rcvBuff,uint16_t len);
static void wk2168RcvBuffCls(uint8_t portx);

#define BUFF_SIZE   512
typedef struct{
    MODBUS_HANDLE modbusHandler;
    uint8_t pTxBuff[BUFF_SIZE];
    uint8_t pRxBuff[BUFF_SIZE];
    uint16_t rcvPosi;
}devRS485Handler_t;

devRS485Handler_t devRS485Handler[8];

void devRS485Init(void){
    devWk2168Handler_t devWk2168Handler = {wk2168Decode};
    devWk2168Init(devWk2168Handler);
}

void devRS485Write(uint8_t portx,void* buff,uint16_t len){
    if(portx < 4){
        wk2168Write(0,portx,buff,len);
    }else if(portx < 8){
        wk2168Write(1,portx,buff,len);
    }
}

uint16_t devRS485Read(uint8_t portx,uint8_t* buff,uint16_t len,uint16_t msTimeout){
    uint32_t times = 0;
    uint16_t retLen = 0;
    
    if(portx < 0x08){
        while(1){
            if(0x00 < devRS485Handler[portx].rcvPosi){
                retLen = len;
                if(devRS485Handler[portx].rcvPosi < retLen){
                    retLen = devRS485Handler[portx].rcvPosi;
                }
                rt_memcpy(buff,devRS485Handler[portx].pRxBuff,retLen);
                wk2168RcvBuffCls(portx);
                break;
            }else if(times < msTimeout){
                times += 10;
                rt_thread_mdelay(10);
            }else{
                break;
            }
        }
    }
    
    return retLen;
}
 
static void wk2168Decode(uint8_t chipx,uint8_t chx,void* rcvBuff,uint16_t len){
    if(chipx<0x02 && chx<0x04){
        uint8_t chn = chipx*2+chx;
        
        if(BUFF_SIZE > (devRS485Handler[chn].rcvPosi+len)){
            rt_memcpy(devRS485Handler[chn].pRxBuff+devRS485Handler[chn].rcvPosi,(uint8_t *)rcvBuff,len);
            devRS485Handler[chn].rcvPosi += len;
        }
    }
}

static void wk2168RcvBuffCls(uint8_t portx){
    if(portx<0x08){
        rt_memset(devRS485Handler[portx].pRxBuff,0,sizeof(devRS485Handler[portx].pRxBuff));
        devRS485Handler[portx].rcvPosi = 0;
    }
}
