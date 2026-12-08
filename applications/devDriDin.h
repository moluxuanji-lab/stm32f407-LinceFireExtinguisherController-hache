
#ifndef __DEV_DRI_DIN_H__
#define __DEV_DRI_DIN_H__


void devDinInit(void);
/* chx = 0~11,return = PIN_LOW/PIN_HIGH*/
FlagStatus devDinRead(rt_uint8_t chx);

FlagStatus sysResetButtonRead(void);
FlagStatus feEmergencyButtonRead(void);
uint8_t feCarriageSelRead(void);
uint8_t feCarriageRead(void);
uint8_t sureKeyRead(void);
uint8_t cancelKeyRead(void);
FlagStatus feGasCylinderRelayRead(uint8_t chn);
FlagStatus feGasCylinderPressureRead(uint8_t chn);

#endif

