
#include <rtthread.h>
#include <rtdevice.h>
#include <dfs.h>

#include "devUdis.h"
//#define TEST_FN     "/test_usbh.c"
static char test_data[120], buffer[120];

void readwrite(const char* filename){
    int fd;
    int index, length;
    char fileName[32];
    static rt_uint32_t idx = 0;
    
    {
        //time_t now;
        /* 获取时间 */
        //now = time(RT_NULL);
        //rt_kprintf("%s\n", ctime(&now));
        rt_memset(fileName,0x00,sizeof(fileName));
        rt_sprintf(fileName,"/%08u.txt",idx++);
    }
    
    fd = open(fileName, O_WRONLY | O_CREAT | O_APPEND, 0);
    if (fd < 0)
    {
        rt_kprintf("open file for write failed\n");
        return;
    }
    
    for (index = 0; index < sizeof(test_data); index ++)
    {
        test_data[index] = 'o';
    }
    
    length = write(fd, test_data, sizeof(test_data));
    if (length != sizeof(test_data))
    {
        rt_kprintf("write data failed\n");
        close(fd);
        return;
    }
    
    close(fd);
    
    fd = open(fileName, O_RDONLY, 0);
    if (fd < 0)
    {
        rt_kprintf("check: open file for read failed\n");
        return;
    }
    
    length = read(fd, buffer, sizeof(buffer));
    if (length != sizeof(buffer))
    {
        rt_kprintf("check: read file failed\n");
        close(fd);
        return;
    }
    
    for (index = 0; index < sizeof(test_data); index ++)
    {
        if (test_data[index] != buffer[index])
        {
            rt_kprintf("check: check data failed at %d\n", index);
            close(fd);
            return;
        }
    }
    
    rt_kprintf("usb host read/write udisk successful\r\n");
    
    close(fd);
}

MSH_CMD_EXPORT(readwrite, usb host read write test);


struct{
    int fd;
}fileContext;


rt_base_t fileOpen(char* fileName){
    rt_base_t ret = -1;
    
    if(NULL != fileName){
        fileContext.fd = open(fileName, O_WRONLY | O_CREAT | O_APPEND, 0);
        if (fileContext.fd < 0){
            rt_kprintf("open file for write failed\n");
            ret = -1;
        }else{
            ret = 0;
        }
    }
    
    return ret;
}

rt_base_t fileWrite(void* buf,rt_uint16_t len){
    rt_uint8_t* pBuf = (rt_uint8_t *)buf;
    rt_uint16_t length = 0;
    rt_base_t ret = -1;
    
    if(NULL !=fileContext.fd){
        length = write(fileContext.fd, pBuf, len);
        if (length != len){
            rt_kprintf("write data failed\n");
            ret = -1;
        }else{
            ret = 0;
        }
    }
    
    return ret;
}

void fileClose(void){
    if(0x00 <= fileContext.fd){
        close(fileContext.fd);
    }
}
//rt_base_t fileRead(void* buf,rt_uint16_t len){
//    
//    length = read(fd, buffer, sizeof(buffer));
//    if (length != sizeof(buffer))
//    {
//        rt_kprintf("check: read file failed\n");
//        close(fd);
//        return;
//    }
//    
//}
