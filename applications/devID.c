
#include <rtthread.h>
#include <rtdevice.h>
#include "devID.h"

//#define charSum 94
//char codeList[charSum] = "0123456789abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ`~!@#$%^&*()_+-=,./<>?;':\"[]\\{}|";
#define charSum 86
char codeList[charSum] = "@#$%&*()+-=/<>?!;:[]\\{}|0123456789abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ";

char* devIDEncode(void* buf,rt_uint16_t len){
    static char code[32];
    rt_uint16_t idx = 0;
    rt_uint32_t* pData = (rt_uint32_t *)buf;
    
    rt_memset(code,0,sizeof(code));
    len = (len+3)/4;
    if(len>6){
        len = 6;
    }
    
    for(idx=0; idx<len; idx++){
        rt_memcpy(code+5*idx,devIDu32Encode(*(pData + idx)),5);
    }
    
    return code;
}

char* devIDu32Encode(rt_uint32_t dat){
    static char code[6];
    
    rt_memset(code,0,sizeof(code));
    code[4] = codeList[dat%charSum];
    dat /= charSum;
    code[3] = codeList[dat%charSum];
    dat /= charSum;
    code[2] = codeList[dat%charSum];
    dat /= charSum;
    code[1] = codeList[dat%charSum];
    dat /= charSum;
    code[0] = codeList[dat%charSum];
    
    return code;
}




