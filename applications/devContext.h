
#ifndef __DEV_CONTEXT
#define __DEV_CONTEXT

typedef struct{
    char code[28];
    rt_uint32_t sysClock;
    rt_uint32_t HCLK;
    rt_uint32_t PCLK1;
    rt_uint32_t PCLK2;
}devContext_t;

void devContextInit(void);
devContext_t* devContextGet(void);

#endif
