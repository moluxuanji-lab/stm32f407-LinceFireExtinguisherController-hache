#include <rtthread.h>
#include <rtdevice.h>
#include "drv_spi.h"
#include "spi_wk2168.h"
#include "devWk2168.h"

enum{
    ioWKRst0 = 0,
    ioWKRst1,
    ioWKIrq0,
    ioWKIrq1,
    ioMax
};

typedef struct{
    rt_base_t pin;
    rt_uint8_t mode;
    rt_uint8_t status;
}gpioConf_t;

static const gpioConf_t userGpioList[ioMax] = {
    [ioWKRst0]   ={GET_PIN(D,8),PIN_MODE_OUTPUT,PIN_HIGH},
    [ioWKRst1]   ={GET_PIN(B,14),PIN_MODE_OUTPUT,PIN_HIGH},
    [ioWKIrq0]   ={GET_PIN(D,9),PIN_MODE_INPUT},
    [ioWKIrq1]   ={GET_PIN(B,15),PIN_MODE_INPUT}
};

#define wk2168SpiFreqMax (10 * 1000 * 1000)
#define wk2168UartBaud  115200

typedef struct{
    struct rt_spi_device *device;
    uint32_t wk2168SpiFreq;
    GPIO_TypeDef* CSPort;
    uint16_t CSPin;
    char spiName[8];
    char spiNum[8];
    uint32_t msLastRcvInt;
    uint8_t cntRcvLast[4];
    uint8_t completeRcv[4];
    wk2168Handler_t wk2168Handler;
    wk2168Decode_f wk2168Decode;
}devWk2168Context_t;

static devWk2168Context_t devWk2168Context[2] = {
    {NULL,wk2168SpiFreqMax,GPIOD,GPIO_PIN_10,"spi3","spi30"},
    {NULL,wk2168SpiFreqMax,GPIOD,GPIO_PIN_11,"spi3","spi31"}
};

static rt_thread_t devMonitor;

static void rtThreadDevMonitor(void *parameter);
static void wk2168Reset(void);
static void wk2168ResetChip(uint8_t chipx);
static void wk2168IOInit(void);
static void wk2168IntIsp_0(void* para);
static void wk2168IntIsp_1(void* para);

void devWk2168Init(devWk2168Handler_t devWk2168Handler){
    uint8_t idx = 0,port = 0;
    
    __HAL_RCC_GPIOD_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    
    wk2168IOInit();
    wk2168Reset();
//    rt_pin_write(userGpioList[ioWKRst0].pin,PIN_HIGH);
//    rt_pin_write(userGpioList[ioWKRst1].pin,PIN_HIGH);
    
    for(idx=0; idx<2; idx++){
        rt_hw_spi_device_attach(devWk2168Context[idx].spiName,devWk2168Context[idx].spiNum, devWk2168Context[idx].CSPort, devWk2168Context[idx].CSPin);
        
        devWk2168Context[idx].device = (void *)rt_device_find(devWk2168Context[idx].spiNum);
        if (devWk2168Context[idx].device == NULL){
            rt_kprintf("You should attach [%s] into SPI bus firstly.", devWk2168Context[idx].spiName);
            break;
        }
        
        struct rt_spi_configuration cfg = {
            .data_width = 8,
            .mode = RT_SPI_MODE_0 | RT_SPI_MSB, //  SPI Compatible Modes 0
            .max_hz = devWk2168Context[idx].wk2168SpiFreq       // SPI Interface with Clock Speeds Up to 40 MHz
        };
        rt_spi_configure(devWk2168Context[idx].device, &cfg);
        
        if (rt_device_open((rt_device_t)devWk2168Context[idx].device, RT_DEVICE_OFLAG_RDWR) != RT_EOK){
            rt_kprintf("open wk2168 SPI device %s error.", devWk2168Context[idx].spiName);
            break;
        }
        
        devWk2168Context[idx].wk2168Decode = devWk2168Handler.wk2168Decode;
        devWk2168Context[idx].wk2168Handler.device = devWk2168Context[idx].device;
        devWk2168Context[idx].wk2168Handler.baudrate = wk2168UartBaud;
        devWk2168Context[idx].wk2168Handler.FWMEn = RESET;
        for(port=0; port<4; port++){
            devWk2168Context[idx].wk2168Handler.port = port;
            devWk2168Context[idx].wk2168Handler.baudrate = 115200;
            wk2168Init(devWk2168Context[idx].wk2168Handler);
            wk2168SetBaud(devWk2168Context[idx].wk2168Handler);
        }
    }
    
    devMonitor  = rt_thread_create("devMonitor", rtThreadDevMonitor, NULL, 1024, 10, 1);
    if(devMonitor == RT_NULL){
        rt_kprintf("rt_thread_create failed controllerContext.devMonitor...\n");
    }
    rt_thread_startup(devMonitor);
}

static void rtThreadDevMonitor(void *parameter){
    //uint32_t count = 0;
    devWk2168Context[0x00].msLastRcvInt = 0;
    devWk2168Context[0x01].msLastRcvInt = 0;
    
    while(1){
        uint8_t chipx = 0;
        uint8_t portx = 0;
        
        for(chipx=0; chipx<2; chipx++){
            wk2168CntRcvRead(devWk2168Context[chipx].wk2168Handler);
            for(portx=0; portx<4; portx++){
                uint16_t cntRcvCur = 0;

                devWk2168Context[chipx].wk2168Handler.port = portx;
                cntRcvCur = wk2168CntRcvRead(devWk2168Context[chipx].wk2168Handler);
                if(0x00<devWk2168Context[chipx].cntRcvLast[portx] && cntRcvCur<=devWk2168Context[chipx].cntRcvLast[portx]){
                    uint8_t siz = 0xFF;
                    int readLen = 0;
                    uint8_t rcvBuff[260] = {0,};
                    
                    //rt_kprintf("[%u %u %u %u]\r\n",chipx,portx,cntRcvCur,devWk2168Context[chipx].cntRcvLast[portx]);
                    devWk2168Context[chipx].cntRcvLast[portx] = 0;
                    devWk2168Context[chipx].completeRcv[portx] = cntRcvCur;
                    
                    rt_memset(rcvBuff,0,sizeof(rcvBuff));
                    devWk2168Context[chipx].wk2168Handler.port = portx;
                    readLen = wk2168BuffRead(devWk2168Context[chipx].wk2168Handler,rcvBuff,siz);
                    if(0x00<readLen && NULL!=devWk2168Context[chipx].wk2168Decode){
                        devWk2168Context[chipx].wk2168Decode(chipx,portx,rcvBuff,readLen);
                        //rt_kprintf("[wkDet:%u]%s\r\n",readLen,(char *)rcvBuff);
                    }
                }else{
                    devWk2168Context[chipx].cntRcvLast[portx] = cntRcvCur;
                }
            }
        }
        rt_thread_mdelay(10);
    }
}

static void wk2168IntIsp(uint8_t chipx){
    uint8_t idx = 0;
    
    if(0x00 != chipx){
        idx = 1;
    }
    if(0x00 == devWk2168Context[idx].msLastRcvInt){
        rt_thread_resume(devMonitor);
    }
    devWk2168Context[idx].msLastRcvInt = rt_tick_get_millisecond();
}

static void wk2168IntIsp_0(void* para){
    if(PIN_LOW == rt_pin_read(userGpioList[ioWKIrq0].pin)){
        wk2168IntIsp(0);
    }
}

static void wk2168IntIsp_1(void* para){
    if(PIN_LOW == rt_pin_read(userGpioList[ioWKIrq1].pin)){
        wk2168IntIsp(1);
    }
}

static void wk2168IOInit(void){
    rt_uint8_t idx = 0;
    
    for(idx=0; idx<ioMax; idx++){
        rt_pin_mode(userGpioList[idx].pin, userGpioList[idx].mode);
        rt_pin_write(userGpioList[idx].pin, userGpioList[idx].status);
    }
    
//    /* 绑定中断，下降沿模式，回调函数名为 wk2168IntIsp_0 */ /* 使能中断 */
//    rt_pin_attach_irq(userGpioList[ioWKIrq0].pin, PIN_IRQ_MODE_FALLING, wk2168IntIsp_0, RT_NULL);
//    rt_pin_irq_enable(userGpioList[ioWKIrq0].pin, PIN_IRQ_ENABLE);
//    /* 绑定中断，下降沿模式，回调函数名为 wk2168IntIsp_1 */ /* 使能中断 */
//    rt_pin_attach_irq(userGpioList[ioWKIrq1].pin, PIN_IRQ_MODE_FALLING, wk2168IntIsp_1, RT_NULL);
//    rt_pin_irq_enable(userGpioList[ioWKIrq1].pin, PIN_IRQ_ENABLE);
}

static  void wk2168ResetChip(uint8_t chipx){
    if(0x02 > chipx){
        rt_pin_write(userGpioList[ioWKRst0 + chipx].pin,PIN_LOW);
        rt_thread_mdelay(50);
        rt_pin_write(userGpioList[ioWKRst0 + chipx].pin,PIN_HIGH);
    }
}

static  void wk2168Reset(void){
    rt_pin_write(userGpioList[ioWKRst0].pin,PIN_LOW);
    rt_pin_write(userGpioList[ioWKRst1].pin,PIN_LOW);
    rt_thread_mdelay(50);
    rt_pin_write(userGpioList[ioWKRst0].pin,PIN_HIGH);
    rt_pin_write(userGpioList[ioWKRst1].pin,PIN_HIGH);
    rt_thread_mdelay(50);
}

void wk2168Write(uint8_t chipx,uint8_t chx,void* sendbuf,uint16_t len){
    if(chipx<0x02 && chx<0x04){
        devWk2168Context[chipx].wk2168Handler.port = chx;
        wk2168Send(devWk2168Context[chipx].wk2168Handler,(uint8_t *)sendbuf,len);
    }
}

uint16_t wk2168Read(uint8_t chipx,uint8_t portx,void* rcvBuff,uint16_t len){
    uint16_t retLen  = 0;
    
    if(chipx<0x02 && portx<0x04){
        uint16_t readLen  = 0;
        
        devWk2168Context[chipx].wk2168Handler.port = portx;
        readLen = wk2168BuffRead(devWk2168Context[chipx].wk2168Handler,rcvBuff,len);
        if(0x00<readLen && NULL!=devWk2168Context[chipx].wk2168Decode){
            //devWk2168Context[0].wk2168Decode(0,0,rcvBuff,readLen);
            rt_kprintf("[wkrcv:%u]%s\r\n",readLen,(char *)rcvBuff);
            retLen = readLen;
        }
    }
    
    return retLen;
}

uint16_t wk2168RcvComplete(uint8_t chipx,uint8_t portx){
    uint16_t retLen  = 0;
    
    if(chipx<0x02 && portx<0x04){
        retLen = devWk2168Context[chipx].completeRcv[portx];
    }
    
    return retLen;
}
