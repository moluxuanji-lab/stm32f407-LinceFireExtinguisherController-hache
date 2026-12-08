
#include <rtthread.h>
#include <rtdevice.h>

#define RTC_NAME       "rtc"

int devRTCInit(rt_uint16_t y,rt_uint8_t m,rt_uint8_t d,rt_uint8_t hour,rt_uint8_t min,rt_uint8_t sec){
    rt_err_t ret = RT_EOK;
    rt_device_t device = RT_NULL;

    /*寻找设备*/
    device = rt_device_find(RTC_NAME);
    if (!device){
      rt_kprintf("find %s failed!", RTC_NAME);
      return RT_ERROR;
    }

    /*初始化RTC设备*/
    if(rt_device_open(device, 0) != RT_EOK){
      rt_kprintf("open %s failed!", RTC_NAME);
      return RT_ERROR;
    }
    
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

    

    /* 获取时间 */
//    now = time(RT_NULL);
//    rt_kprintf("%s\n", ctime(&now));

    return ret;
}

