
#include <rtthread.h>
#include <rtdevice.h>
#include <board.h>
#include <dfs.h>
#include "spi_flash_sfud.h"

#define LIST_SEC_SIZE       4096
#define LIST_LOG_SIZE       256
#define LIST_LOG_BUF_SIZE   (LIST_LOG_SIZE - sizeof(listDataHead_t))
#define LIST_START_ADDR     0x2000
#define LIST_SUM            (1024+32)
#define LIST_MAX            (LIST_SUM - 1)
#define DATA_HEAD           0x55

typedef struct{
    rt_uint8_t head;
    rt_uint8_t check;
    rt_uint16_t listNum;
    rt_uint32_t serialNum;
}listDataHead_t;

typedef struct{
    listDataHead_t dataHead;
    rt_uint8_t buf[LIST_LOG_BUF_SIZE];
}listData_t;

struct{
    listDataHead_t head;
    listDataHead_t end;
    listDataHead_t read;
    sfud_flash* sfud_dev;
}listContext;

static rt_uint16_t listRemainder(void);
static rt_uint8_t checkXor(void* pBuf,rt_uint16_t len);
static rt_int8_t listCheck(listData_t listData);
static listDataHead_t posiMove(listDataHead_t listHead);
static listDataHead_t posiMoveX(listDataHead_t listHead, rt_int16_t dt);


void logListInit(void){
    rt_uint16_t idx = 0;
    listData_t listTmp;
    listDataHead_t head,end;
    
    rt_memset(&listContext,0,sizeof(listContext));
    // 获取 sfud_dev
    listContext.sfud_dev =  rt_sfud_flash_find(FLASH_SPI_NUM); 
    // sfud_dev = rt_sfud_flash_find_by_dev_name("W25Q128");
    
    //查找环形存储区的数据记录
    rt_memset(&head,0,sizeof(head));
    rt_memset(&end,0,sizeof(end));
    for(idx=0; idx<LIST_SUM; idx++){
        rt_uint32_t addr = LIST_START_ADDR + idx*LIST_LOG_SIZE;
        
        rt_memset(&listTmp,0,sizeof(listTmp));
        if(SFUD_SUCCESS == sfud_read(listContext.sfud_dev, addr, sizeof(listTmp), (rt_uint8_t *)&listTmp)){
            if(0x00 == listCheck(listTmp)){
                if(listTmp.dataHead.serialNum >= head.serialNum){
                    head = listTmp.dataHead;
                    listContext.head = posiMove(head);
                    if(end.serialNum==0){
                        end = listTmp.dataHead;
                        listContext.end = end;
                    }
                }
                if(listTmp.dataHead.serialNum < end.serialNum){
                    end = listTmp.dataHead;
                    listContext.end = end;
                }
            }
        }
    }
}

static rt_int8_t listCheck(listData_t listData){
    rt_int8_t ret = -1;
    
    if(listData.dataHead.head != DATA_HEAD){
        return ret;
    }
    
    if(0x00 != checkXor(&listData,sizeof(listData))){
        return ret;
    }
    
    if(listData.dataHead.listNum > listData.dataHead.serialNum){
        return ret;
    }
    
    ret = 0x00;
    
    return ret;
}

static rt_uint8_t checkXor(void* pBuf,rt_uint16_t len){
    rt_uint8_t* pData = (rt_uint8_t *)pBuf;
    rt_uint8_t check = DATA_HEAD;
    
    while(0x00 < len){
        len--;
        check ^= *(pData+len);
    }
    
    return check;
}

static listDataHead_t posiMoveX(listDataHead_t listHead, rt_int16_t dt){
    if(LIST_MAX >= listHead.listNum){
        listHead.listNum = (listHead.listNum + LIST_SUM + dt)%LIST_SUM;
        listHead.serialNum += dt;
    }
    
    return listHead;
}

static listDataHead_t posiMove(listDataHead_t listHead){
    return posiMoveX(listHead, 1);
}

static rt_uint16_t listRemainder(void){
    rt_uint16_t remainder = 0;
    
    remainder = (listContext.end.listNum + LIST_MAX - listContext.head.listNum)%LIST_SUM;
    return remainder;
}

rt_int8_t logListDelete(void){
    rt_int8_t ret = 0;
    rt_uint8_t idx = 0;
    rt_uint8_t k = 0;
    
    if(LIST_SEC_SIZE >= LIST_LOG_SIZE){
        k = LIST_SEC_SIZE/LIST_LOG_SIZE;
    }else{
        k = 1;
    }
        
    for(idx=0; idx<k; idx++){
        if(LIST_MAX != listRemainder()){
            listContext.end = posiMove(listContext.end);
            if(0x00 == (listContext.end.listNum%k)){
                //对齐LIST_SEC_SIZE，LIST_LOG_SIZE的k倍
                break;
            }
        }else{
            ret = -1;
            break;
        }
    }
    
    return ret;
}

rt_int8_t logListAdd(void* buf, rt_uint16_t len){
    rt_int8_t* pBuf = (rt_int8_t *)buf;
    rt_uint32_t addr = LIST_START_ADDR + listContext.head.listNum * LIST_LOG_SIZE;
    rt_int8_t ret = -1;
    listData_t listDataTmp;
    
//    if(0x00 == listRemainder()){
//        logListDelete();
//    }
    if(LIST_LOG_BUF_SIZE < len){
        len = LIST_LOG_BUF_SIZE;
    }
    
    if(0x00 == addr%LIST_SEC_SIZE){
        // 擦除从 addr 开始的 LIST_SEC_SIZE 字节
        sfud_erase(listContext.sfud_dev, addr, 2*LIST_SEC_SIZE);
    }
    
    rt_memset(&listDataTmp,0xff,sizeof(listDataTmp));
    listDataTmp.dataHead = listContext.head;
    listDataTmp.dataHead.head = DATA_HEAD;
    rt_memcpy(listDataTmp.buf,pBuf,len);
    listDataTmp.dataHead.check = 0x00;
    listDataTmp.dataHead.check = checkXor(&listDataTmp,sizeof(listDataTmp));
    
    // 将数据 len 字节的 data 从 addr 开始写入 flash
    if(SFUD_SUCCESS == sfud_write(listContext.sfud_dev, addr, sizeof(listDataTmp),(rt_uint8_t *)&listDataTmp)){ 
        ret = 0x00;
    }
    listContext.head = posiMove(listContext.head);
    
    return ret;
}

rt_int8_t logListRead(rt_uint16_t posi, void* buf, rt_uint16_t len){
    rt_int8_t* pBuf = (rt_int8_t *)buf;
    rt_int8_t ret = -1;
    rt_uint16_t remainer = listRemainder();

    if(LIST_MAX > posi){
        listData_t listTmp;
        rt_uint32_t addr =  0x00;
        
        listTmp.dataHead = posiMoveX(listContext.head,-1 + (-1*posi));
        addr = LIST_START_ADDR + listTmp.dataHead.listNum* LIST_LOG_SIZE;
        if(LIST_LOG_BUF_SIZE < len){
            len = LIST_LOG_BUF_SIZE;
        }
        
        // 将数据len字节的数据从addr读出来 
        rt_memset(&listTmp,0,sizeof(listTmp));
        if(SFUD_SUCCESS == sfud_read(listContext.sfud_dev, addr, sizeof(listTmp), (rt_uint8_t *)&listTmp)){
            if(0x00 == listCheck(listTmp)){
                rt_memcpy(pBuf,listTmp.buf,len);
                ret = 0;
            }
        }
    }
    
    return ret;
}



