

#include <rtthread.h>
#include <rtdevice.h>
#include <math.h>

#ifdef RT_USING_ADC

#define ADC_DEV_NAME        "adc1"      /* ADC 设备名称 */
#define REFER_VOLTAGE       330         /* 参考电压 3.3V,数据精度乘以100保留2位小数*/
#define CONVERT_BITS        (1 << 12)   /* 转换位数为12位 */
#define ADC_CHL_SUM         5
#define ADC_VALUE_LEN       10

static const uint8_t  adcChlList[ADC_CHL_SUM] = {3,14,15,8,10};
struct{
    rt_adc_device_t devAdc;
    rt_uint16_t adValue[ADC_CHL_SUM][ADC_VALUE_LEN];
    rt_uint32_t adSum[ADC_CHL_SUM];
    rt_uint8_t posi;
}adcContext;

 /* 定时器 1 超时函数 */
static void timerAdcIsp(void *parameter)
{
    //rt_timer_stop(timer1);
    uint8_t idx=0;
    
    for(idx=0; idx<ADC_CHL_SUM; idx++){
        rt_uint16_t value = 0;
        
        rt_adc_enable(adcContext.devAdc, adcChlList[idx]);
        
        adcContext.adSum[idx] -= adcContext.adValue[idx][adcContext.posi];
        value = rt_adc_read(adcContext.devAdc, adcChlList[idx]); 
        //value = rt_adc_voltage(adcContext.devAdc, adcChlList[idx]); 
        
        
        adcContext.adValue[idx][adcContext.posi] = value;
        adcContext.adSum[idx] += adcContext.adValue[idx][adcContext.posi];
    }
    
    adcContext.posi = (adcContext.posi + 1)%ADC_VALUE_LEN;
//    for(idx=0; idx<ADC_CHL_SUM; idx++){
//        rt_adc_enable(adcContext.devAdc, adcChlList[idx]);
//    }
}

rt_uint16_t devAdcRead(rt_uint8_t chl){
    rt_uint16_t adRet = 0;
    
    if(chl < ADC_CHL_SUM){
        adRet = adcContext.adSum[chl]/ADC_VALUE_LEN;
    }
    
    return adRet;
}

rt_uint16_t devVoltageRead(rt_uint8_t chl){
    rt_uint16_t adRet = 0;
    
    adRet = 32*330*devAdcRead(chl)/4095;
    
    return adRet;
}

int devAdcInit(void){
    //rt_adc_device_t adc_dev;
    //rt_uint32_t value, vol;
    rt_err_t ret = RT_EOK;
    static rt_timer_t timerADC;
    uint8_t idx = 0;

    /* 查找设备 */
    adcContext.devAdc = (rt_adc_device_t)rt_device_find(ADC_DEV_NAME);
    if (adcContext.devAdc == RT_NULL)
    {
        rt_kprintf("adc sample run failed! can't find %s device!\n", ADC_DEV_NAME);
        return RT_ERROR;
    }

    /* 使能设备 */
    for(idx=0; idx<ADC_CHL_SUM; idx++){
        ret = rt_adc_enable(adcContext.devAdc, adcChlList[idx]);
    }
    
     /* 创建定时器  周期定时器 */
    timerADC = rt_timer_create("timerADC", timerAdcIsp,
                             RT_NULL, 50,
                             RT_TIMER_FLAG_PERIODIC);
    /* 启动定时器  */
    if (timerADC != RT_NULL) rt_timer_start(timerADC);

    /* 读取采样值 */
    //value = rt_adc_read(adc_dev, ADC_DEV_CHANNEL);
    //rt_kprintf("the value is :%d \n", value);

    /* 关闭通道 */
    //ret = rt_adc_disable(adcContext.devAdc, ADC_DEV_CHANNEL);

    return ret;
}
/* 导出到 msh 命令列表中 */
//MSH_CMD_EXPORT(adc_vol_sample, adc voltage convert sample);
#endif
