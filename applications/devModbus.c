
#include <rtthread.h>
#include <rtdevice.h>
#include <board.h>
#include "devWk2168.h"
#include "modbusRTU.h"

static void wk2168Decode(uint8_t chipx,uint8_t chx,void* rcvBuff,uint16_t len);
static bool devWk2168WriteCh0(uint8_t *pDataBuff, uint16_t DataLen);
static bool devWk2168WriteCh1(uint8_t *pDataBuff, uint16_t DataLen);
static bool devWk2168WriteCh2(uint8_t *pDataBuff, uint16_t DataLen);
static bool devWk2168WriteCh3(uint8_t *pDataBuff, uint16_t DataLen);
static bool devWk2168WriteCh4(uint8_t *pDataBuff, uint16_t DataLen);
static bool devWk2168WriteCh5(uint8_t *pDataBuff, uint16_t DataLen);
static bool devWk2168WriteCh6(uint8_t *pDataBuff, uint16_t DataLen);
static bool devWk2168WriteCh7(uint8_t *pDataBuff, uint16_t DataLen);
static int devWk2168Read0(uint8_t **pDataBuff, uint8_t ByteTimeOut, uint16_t msTimeout, uint16_t *pReceiveDelay);
static int devWk2168Read1(uint8_t **pDataBuff, uint8_t ByteTimeOut, uint16_t msTimeout, uint16_t *pReceiveDelay);
static int devWk2168Read2(uint8_t **pDataBuff, uint8_t ByteTimeOut, uint16_t msTimeout, uint16_t *pReceiveDelay);
static int devWk2168Read3(uint8_t **pDataBuff, uint8_t ByteTimeOut, uint16_t msTimeout, uint16_t *pReceiveDelay);
static int devWk2168Read4(uint8_t **pDataBuff, uint8_t ByteTimeOut, uint16_t msTimeout, uint16_t *pReceiveDelay);
static int devWk2168Read5(uint8_t **pDataBuff, uint8_t ByteTimeOut, uint16_t msTimeout, uint16_t *pReceiveDelay);
static int devWk2168Read6(uint8_t **pDataBuff, uint8_t ByteTimeOut, uint16_t msTimeout, uint16_t *pReceiveDelay);
static int devWk2168Read7(uint8_t **pDataBuff, uint8_t ByteTimeOut, uint16_t msTimeout, uint16_t *pReceiveDelay);
static uint16_t devWk2168Read(uint8_t chipx,uint8_t chx,uint8_t** buff,uint16_t msTimeout);
static void wk2168Delayms(uint8_t msTimeout);
static void wk2168RcvBuffCls0(void);
static void wk2168RcvBuffCls1(void);
static void wk2168RcvBuffCls2(void);
static void wk2168RcvBuffCls3(void);
static void wk2168RcvBuffCls4(void);
static void wk2168RcvBuffCls5(void);
static void wk2168RcvBuffCls6(void);
static void wk2168RcvBuffCls7(void);

#define BUFF_SIZE   512
typedef struct{
    MODBUS_HANDLE modbusHandler;
    uint8_t pTxBuff[BUFF_SIZE];
    uint8_t pRxBuff[BUFF_SIZE];
    uint16_t rcvPosi;
}devModbusHandler_t;

devModbusHandler_t devModbusHandler[8];
bool (*devWk2168WriteList[8])(uint8_t *pDataBuff, uint16_t DataLen) = {
    devWk2168WriteCh0,
    devWk2168WriteCh1,
    devWk2168WriteCh2,
    devWk2168WriteCh3,
    devWk2168WriteCh4,
    devWk2168WriteCh5,
    devWk2168WriteCh6,
    devWk2168WriteCh7
};
int (*devWk2168ReadList[8])(uint8_t **pDataBuff, uint8_t ByteTimeOut, uint16_t msTimeout, uint16_t *pReceiveDelay) = {
    devWk2168Read0,
    devWk2168Read1,
    devWk2168Read2,
    devWk2168Read3,
    devWk2168Read4,
    devWk2168Read5,
    devWk2168Read6,
    devWk2168Read7
};
void (*wk2168RcvBuffClsList[8])(void) = {
    wk2168RcvBuffCls0,
    wk2168RcvBuffCls1,
    wk2168RcvBuffCls2,
    wk2168RcvBuffCls3,
    wk2168RcvBuffCls4,
    wk2168RcvBuffCls5,
    wk2168RcvBuffCls6,
    wk2168RcvBuffCls7
};

void devModbusInit(void){
     uint8_t chx = 0;
     
    devWk2168Handler_t devWk2168Handler = {wk2168Decode};
    
    devWk2168Init(devWk2168Handler);
    for(chx=0; chx<8; chx++){
        MODBUS_Init(&(devModbusHandler[chx].modbusHandler),devModbusHandler[chx].pTxBuff,BUFF_SIZE,0,1000, 
				devWk2168WriteList[chx],
				devWk2168ReadList[chx],
				wk2168RcvBuffClsList[chx],
				wk2168Delayms);
    }
}

MODBUS_HANDLE* devModbus(uint8_t portx){
    if(portx < 0x08){
        return &(devModbusHandler[portx].modbusHandler);
    }else{
        return &(devModbusHandler[0].modbusHandler);
    }   
}

static void wk2168Decode(uint8_t chipx,uint8_t chx,void* rcvBuff,uint16_t len){
    if(chipx<0x02 && chx<0x04){
        uint8_t chn = chipx*2+chx;
        
        if(BUFF_SIZE > (devModbusHandler[chn].rcvPosi+len)){
            rt_memcpy(devModbusHandler[chn].pRxBuff+devModbusHandler[chn].rcvPosi,(uint8_t *)rcvBuff,len);
            devModbusHandler[chn].rcvPosi += len;
        }
    }
}

static void wk2168Delayms(uint8_t msTimeout){
    rt_thread_mdelay(msTimeout);
}

static void wk2168RcvBuffCls(uint8_t chipx,uint8_t chx){
    if(chipx<0x02 && chx<0x04){
        uint8_t chn = chipx*2+chx;
        
        rt_memset(devModbusHandler[chn].pRxBuff,0,sizeof(devModbusHandler[chn].pRxBuff));
        devModbusHandler[chn].rcvPosi = 0;
    }
}

static void wk2168RcvBuffCls0(void){
    wk2168RcvBuffCls(0,0);
}
static void wk2168RcvBuffCls1(void){
    wk2168RcvBuffCls(0,1);
}
static void wk2168RcvBuffCls2(void){
    wk2168RcvBuffCls(0,2);
}
static void wk2168RcvBuffCls3(void){
    wk2168RcvBuffCls(0,3);
}
static void wk2168RcvBuffCls4(void){
    wk2168RcvBuffCls(1,0);
}
static void wk2168RcvBuffCls5(void){
    wk2168RcvBuffCls(1,1);
}
static void wk2168RcvBuffCls6(void){
    wk2168RcvBuffCls(1,2);
}
static void wk2168RcvBuffCls7(void){
    wk2168RcvBuffCls(1,3);
}

static bool devWk2168WriteCh0(uint8_t *pDataBuff, uint16_t DataLen){
    wk2168Write(0,0,pDataBuff,DataLen);
    return true;
}
static bool devWk2168WriteCh1(uint8_t *pDataBuff, uint16_t DataLen){
    wk2168Write(0,1,pDataBuff,DataLen);
    return true;
}
static bool devWk2168WriteCh2(uint8_t *pDataBuff, uint16_t DataLen){
    wk2168Write(0,2,pDataBuff,DataLen);
    return true;
}
static bool devWk2168WriteCh3(uint8_t *pDataBuff, uint16_t DataLen){
    wk2168Write(0,3,pDataBuff,DataLen);
    return true;
}
static bool devWk2168WriteCh4(uint8_t *pDataBuff, uint16_t DataLen){
    wk2168Write(1,0,pDataBuff,DataLen);
    return true;
}
static bool devWk2168WriteCh5(uint8_t *pDataBuff, uint16_t DataLen){
    wk2168Write(1,1,pDataBuff,DataLen);
    return true;
}
static bool devWk2168WriteCh6(uint8_t *pDataBuff, uint16_t DataLen){
    wk2168Write(1,2,pDataBuff,DataLen);
    return true;
}
static bool devWk2168WriteCh7(uint8_t *pDataBuff, uint16_t DataLen){
    wk2168Write(1,3,pDataBuff,DataLen);
    return true;
}
static int devWk2168Read0(uint8_t **pDataBuff, uint8_t ByteTimeOut, uint16_t msTimeout, uint16_t *pReceiveDelay){
    return devWk2168Read(0,0,pDataBuff,msTimeout);
}
static int devWk2168Read1(uint8_t **pDataBuff, uint8_t ByteTimeOut, uint16_t msTimeout, uint16_t *pReceiveDelay){
    return devWk2168Read(0,1,pDataBuff,msTimeout);
}
static int devWk2168Read2(uint8_t **pDataBuff, uint8_t ByteTimeOut, uint16_t msTimeout, uint16_t *pReceiveDelay){
    return devWk2168Read(0,2,pDataBuff,msTimeout);
}
static int devWk2168Read3(uint8_t **pDataBuff, uint8_t ByteTimeOut, uint16_t msTimeout, uint16_t *pReceiveDelay){
    return devWk2168Read(0,3,pDataBuff,msTimeout);
}
static int devWk2168Read4(uint8_t **pDataBuff, uint8_t ByteTimeOut, uint16_t msTimeout, uint16_t *pReceiveDelay){
    return devWk2168Read(1,0,pDataBuff,msTimeout);
}
static int devWk2168Read5(uint8_t **pDataBuff, uint8_t ByteTimeOut, uint16_t msTimeout, uint16_t *pReceiveDelay){
    return devWk2168Read(1,1,pDataBuff,msTimeout);
}
static int devWk2168Read6(uint8_t **pDataBuff, uint8_t ByteTimeOut, uint16_t msTimeout, uint16_t *pReceiveDelay){
    return devWk2168Read(1,2,pDataBuff,msTimeout);
}
static int devWk2168Read7(uint8_t **pDataBuff, uint8_t ByteTimeOut, uint16_t msTimeout, uint16_t *pReceiveDelay){
    return devWk2168Read(1,3,pDataBuff,msTimeout);
}

static uint16_t devWk2168Read(uint8_t chipx,uint8_t chx,uint8_t** buff,uint16_t msTimeout){
    uint16_t len = 0;
    uint16_t times = 0;
    
    if(chipx<0x02 && chx<0x04){
        uint8_t chn = chipx*2+chx;
        
        while(1){
            if(0x00 < devModbusHandler[chn].rcvPosi){
                *buff = devModbusHandler[chn].pRxBuff;
                len = devModbusHandler[chn].rcvPosi;
                break;
            }else if(times < msTimeout){
                times++;
                rt_thread_mdelay(1);
            }else{
                break;
            }
        }
    }
    
    return len;
}






