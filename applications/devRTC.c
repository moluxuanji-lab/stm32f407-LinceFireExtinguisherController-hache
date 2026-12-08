
#include <rtdevice.h>
#include "devRTC.h"

void devRTCInit(void){
    rt_device_t dev = RT_NULL;
    /*寻找设备*/
    dev = rt_device_find("rtc");
    if (!dev){
      rt_kprintf("find rtc failed!");
      return;
    }
    /*初始化RTC设备*/
    if(rt_device_open(dev, 0) != RT_EOK){
      rt_kprintf("open rtc failed!");
      return;
    }
    time_t t = time(NULL);
    if(t < 1000){
        devRTCSet(2000,1,1,0,0,0);
        rt_kprintf("set date&time\r\n");
    }
}

int devRTCSet(rt_uint16_t y,rt_uint8_t m,rt_uint8_t d,rt_uint8_t hour,rt_uint8_t min,rt_uint8_t sec){
    rt_err_t ret = RT_EOK;
     /* 设置日期 */
    ret = set_date(y, m, d);
    if (ret != RT_EOK){
        rt_kprintf("set RTC date failed\n");
        return ret;
    }
    /* 设置时间 */
    ret = set_time(hour,min,sec);
    if (ret != RT_EOK){
        rt_kprintf("set RTC time failed\n");
        return ret;
    }

    return ret;
}
