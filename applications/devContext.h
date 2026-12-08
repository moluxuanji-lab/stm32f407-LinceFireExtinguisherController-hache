
#ifndef __DEV_CONTEXT
#define __DEV_CONTEXT

typedef struct{
    char code[28];
    rt_uint32_t sysClock;
    rt_uint32_t HCLK;
    rt_uint32_t PCLK1;
    rt_uint32_t PCLK2;
    
    rt_int32_t temp;
    rt_uint32_t MOSStat;
    rt_uint32_t MOSEn;
    rt_uint32_t RelayStat;
    rt_uint32_t RelayEn;
    rt_uint32_t DinStat;
    rt_uint32_t DinEn;
    rt_uint8_t rs485En;
    rt_uint8_t rs232En;
    rt_uint8_t usbEn;
    rt_uint8_t AOEn;
    rt_uint8_t AOSel;
    rt_uint8_t can1En;
    rt_uint8_t can2En;
    rt_uint8_t AinEn;
    rt_uint16_t Ain0;
    rt_uint16_t Ain1;
    rt_uint16_t Ain2;
    rt_uint16_t Ain3;
    rt_uint16_t AO1;
    rt_uint16_t AO2;
}devContext_t;

typedef union{
    uint32_t bit0 :1;
    uint32_t bit1 :1;
    uint32_t bit2 :1;
    uint32_t bit3 :1;
    uint32_t bit4 :1;
    uint32_t bit5 :1;
    uint32_t bit6 :1;
    uint32_t bit7 :1;
    uint32_t bit8 :1;
    uint32_t bit9 :1;
    uint32_t bit10:1;
    uint32_t bit11:1;
    uint32_t bit12:1;
    uint32_t bit13:1;
    uint32_t bit14:1;
    uint32_t bit15:1;
    uint32_t bit16:1;
    uint32_t bit17:1;
    uint32_t bit18:1;
    uint32_t bit19:1;
    uint32_t bit20:1;
    uint32_t bit21:1;
    uint32_t bit22:1;
    uint32_t bit23:1;
    uint32_t bit24:1;
    uint32_t bit25:1;
    uint32_t bit26:1;
    uint32_t bit27:1;
    uint32_t bit28:1;
    uint32_t bit29:1;
    uint32_t bit30:1;
    uint32_t bit31:1;
    uint32_t world;
    uint32_t byte0:8;
    uint32_t byte1:8;
    uint32_t byte2:8;
    uint32_t byte3:8;
}uint32_s;

typedef union{
    uint16_t bit0 :1;
    uint16_t bit1 :1;
    uint16_t bit2 :1;
    uint16_t bit3 :1;
    uint16_t bit4 :1;
    uint16_t bit5 :1;
    uint16_t bit6 :1;
    uint16_t bit7 :1;
    uint16_t bit8 :1;
    uint16_t bit9 :1;
    uint16_t bit10:1;
    uint16_t bit11:1;
    uint16_t bit12:1;
    uint16_t bit13:1;
    uint16_t bit14:1;
    uint16_t bit15:1;
    uint16_t hWorld;
    uint16_t byteL: 8;
    uint16_t byteH: 8;
}uint16_s;

typedef union{
    uint8_t bit0 :1;
    uint8_t bit1 :1;
    uint8_t bit2 :1;
    uint8_t bit3 :1;
    uint8_t bit4 :1;
    uint8_t bit5 :1;
    uint8_t bit6 :1;
    uint8_t bit7 :1;
    uint8_t byte;
}uint8_s;

void devContextInit(void);
devContext_t* devContextGet(void);


#endif
