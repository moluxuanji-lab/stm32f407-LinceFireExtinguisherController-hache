#ifndef __DEV_SENSOR_H
#define __DEV_SENSOR_H

#include <rtdef.h>

typedef struct{
    uint8_t giveAlarm:1;
    uint8_t earlyWarning:1;
    uint8_t fault:1;
    uint8_t mute:1;
    uint8_t faultType:1;
    uint8_t faultCode:1;
    uint8_t faultSend:1;
    uint8_t noResponse:1;
}sensorStatus_t;

typedef struct {
    struct{
        uint8_t subType:1;
        uint8_t loop:1;
        uint8_t resB:1;
        uint8_t loopUnit:1;
        uint8_t resA:4;
    }addr0;
    uint8_t addr1;
    uint8_t type;
    sensorStatus_t status;
    uint8_t smoke;
    uint8_t temp;
    uint8_t ppm;
} stEvent_t;

typedef struct{
    uint8_t flag;
    uint8_t loop1SensorSum;//L1S
    uint8_t loop1ModuleSum;//L1M
    uint8_t loop2SensorSum;//L2S
    uint8_t loop2ModuleSum;//L2M
    uint8_t end;
}stSearch_t;

typedef void (* bkSensorHandler_f)(void*);
void devSensorInit(bkSensorHandler_f);

void devSensorResearch(void);
void devSensorMask(uint16_t mask);

#endif
