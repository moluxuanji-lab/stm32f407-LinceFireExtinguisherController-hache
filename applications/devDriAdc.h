
#ifndef __USER_DRI_ADC_H
#define __USER_DRI_ADC_H

int devAdcInit(void);
rt_uint16_t devAdcRead(rt_uint8_t chl);
rt_uint16_t devVoltageRead(rt_uint8_t chl);

#endif

