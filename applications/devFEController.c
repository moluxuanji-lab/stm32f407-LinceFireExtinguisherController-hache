/*
 * Change Logs:
 * Date         Author      Notes
 * 2023-12-26   tudou      first version
 * 2024-02-28   tudou      define DEVICE_SEL_NUM 0/1/2/3/
 * 2024-03-20   tudou      protorcol v1.2
*/

//fe -> Fire extinguishing

#include <board.h>

#include "devContext.h"
#include "devDriLed.h"
#include "devDriRelay.h"
#include "devDriDin.h"
#include "devRTC.h"
#include "devUdis.h"
#include "devLogFlash.h"
#include "devETH.h"
#include "devFEController.h"
#include "devSensor.h"
#include "devTRDP.h"
#include "devTool.h"

#define SOFT_VER    0x0101 
#define GAS_CYLINDER_SUM    2

#define DBG_TAG     "controller"
#define DBG_LVL     DBG_INFO
#include <rtdbg.h>

typedef enum{
    feModeManual= 0x00,
    feModeAuto,
    feModeMax
}feMode_e;

typedef enum{
    feCarriageSelNone = 0x00,
    feCarriageSelMine,
    feCarriageSelOther,
    feCarriageSelAll,
    feCarriageSelMax
}feCarriageSel_e;

typedef struct{
    FlagStatus valveAction;
    FlagStatus valveRelay;
    FlagStatus pressure;
    FlagStatus valveStatus;
    FlagStatus executeTrig;
    uint8_t executeResult;
    uint32_t readySeconds;
    uint32_t trigSeconds;
    uint32_t offSeconds;
    uint32_t valveFeedbackSec;
    uint32_t pressureFeedbackSec;
}feGasCylinder_t;

struct{
    feMode_e feMode;
    FlagStatus feEmergencyButton;
    FlagStatus sysResetButton; 
    FlagStatus feSiren;
    FlagStatus feWarningLight;
    FlagStatus multicastSendError;
    FlagStatus multicastRcvError;
    FlagStatus giveAlarm;
    FlagStatus feAction;
    FlagStatus feMasterCmd[2];
    FlagStatus feCancel[2];
    uint8_t feFaultCode;
    uint8_t feExecuteReason;
    feGasCylinder_t feGasCylinder[GAS_CYLINDER_SUM];
    stEvent_t stSensorStatus[12+1];
    stSearch_t stSearch;
    uint32_t multicastRcvTime;
    uint32_t keySensorStatus;
    uint32_t keyGasCylinder;
    uint32_t keyTrainCtrl;
    uint16_t sensorMask;
    FlagStatus sysSureButton;
    FlagStatus sysCancelButton;
    uint8_t alarmBuzzer;
    uint8_t lastLed[2];
    uint8_t sureLed[2];
    uint8_t actingTime[2];
    uint8_t sureAct[2];
    uint8_t arrAction[2];
    struct{
        tp tp[4];
    }aux;
}controllerContext;

typedef struct{
    uint8_t bit0CabSensor  :1;
    uint8_t bit1LFSensor   :1;
    uint8_t bit2RFSensor   :1;
    uint8_t bit3LBSensor   :1;
    uint8_t bit4RBSensorI  :1;
    uint8_t bit5Conv1Senor1    :1;
    uint8_t bit6Conv1Senor2    :1;
    uint8_t bit7Conv2Senor1    :1;
}sensorsLBit_t;
typedef struct{
    uint8_t bit8Conv2Senor2    :1;
    uint8_t bit9LowVoltSensor  :1;
    uint8_t bit10BMSSensor1    :1;
    uint8_t bit11BMSSensor2    :1;
    uint8_t bit12TempCableSensor:1;
    uint8_t res:3; 
}sensorsHBit_t;

typedef struct{
    uint8_t usLifeSn;
    
    uint8_t sensorTemp[12];
    
    uint8_t sensorSmoke[12];
    
    feCarriageSel_e usCabFireSwSt;//司机室灭火开关状态 0：不灭火；3：整车灭火
    
    struct{
        uint8_t xCarIsoAeraSwSt :1;//车厢灭火开关状态 0：未动作；1：灭火
        uint8_t xFCUModeAuto    :1;//自动模式/手动模式 0：手动模式；1：自动模式
        uint8_t xPutOutFireAct  :1;//传感器报警启动灭火 0：正常；1：报警，弹窗提示信号，FCU执行灭火的传感器报警的汇总
        uint8_t xSureBtnSt      :1;//灭火确认按钮状态
        uint8_t res:4;
    }structData;
    
    sensorsLBit_t sensorLMask;//屏蔽
    sensorsHBit_t sensorHMask;
    
    struct{
        uint8_t xConv1OutFireAct     :1;//主变流柜1灭火执行状态 0：未执行 1：正在执行（低压电气柜电磁阀动作）
        uint8_t xConv2OutFireAct     :1;//主变流柜2灭火执行状态 0：未执行 1：正在执行（主变流柜1电磁阀动作）
        uint8_t res1                 :2;
        uint8_t xConv1BottlePrsOk    :1;//主变流柜1气瓶压力状态 0：压力不足，1：压力正常（压力不足：压力开关低于1.2MPa闭合，压力正常：大于1.2MPa断开）
        uint8_t xConv2BottlePrsOk    :1;//主变流柜2气瓶压力状态 0：压力不足，1：压力正常（压力不足：压力开关低于1.2MPa闭合，压力正常：大于1.2MPa断开）
        uint8_t res2                 :1;
    }fireStatus;
    
    uint8_t feExecuteReason;
    
    sensorsLBit_t alarmLSensor;
    sensorsHBit_t alarmHSensor;
    
    sensorsLBit_t faultLSensor;
    sensorsHBit_t faultHSensor;
    
    struct{
        uint8_t fireConverter1  :1;//主变流柜1灭火故障 0：正常；1：故障
        uint8_t fireConverter2  :1;//主变流柜2灭火故障 0：正常；1：故障
        uint8_t res1            :2;
        uint8_t valveConverter1 :1;//主变流柜1电磁阀故障 0：正常；1：故障
        uint8_t valveConverter2 :1;//主变流柜2电磁阀故障 0：正常；1：故障
        uint8_t res2            :1;
    }faultDevice;
    
    uint8_t actingTime[2];
    uint8_t resA[20];
    
    uint16_t softVer;
    
    union{
        uint32_t crc32;
        uint16_t res;
        uint16_t crc16;
    }checkSum;
    
}dataSend_t;

typedef struct{
    uint8_t usLifeSn;
    struct{
        uint8_t year;
        uint8_t month;
        uint8_t day;
        uint8_t hour;
        uint8_t minute;
        uint8_t seconds;
    }datetime;
    struct{
        uint8_t actionConverter1    :1;
        uint8_t actionConverter2    :1;
        uint8_t actionElectical     :1;
        uint8_t actionBattery       :1;
        uint8_t res                 :4;
    }feAction;
    struct{
        uint8_t feActionAll :1;
        uint8_t feCancel    :1;
        uint8_t feReset     :1;
        uint8_t feAutoMode  :1;
        uint8_t feManualMode:1;
        uint8_t res         :3;
    }ccuCmd;
    sensorsLBit_t sensorLMask;
    sensorsHBit_t sensorHMask;
    uint8_t res[17];
    uint32_t crc;
}dataRcv_t;

static uint8_t first = 0;
static void rtThreadDevMonitor(void *parameter);
static void rtThreadUsbMonitor(void *parameter);
static void devTimerIsp(void *parameter);

static void eNetMulticastRcvHandler(void* buff,uint16_t len);
static void bkSensorHandler(void*);
static void feDatetimeUpdate(uint8_t* datetime,uint8_t len);
static void feStatusCls(void);
static void feFaultEncode(void);
static void feGasCylinderStatus(void);
static void feSensorStatus(FlagStatus flag);
static void feMasterCtrlStatus(void);
uint32_t memoryKeyEncode(void* mem,uint16_t len);
static void feGasCylinderExecute(uint8_t chn,uint32_t start,uint32_t end);
static void feValveExecute(void);
static void feStatusUpdate(void);
static FlagStatus feGasCylinerSensorGiveAlarm(uint8_t chn);
static void _dataSend(void);

void devInit(void){
    rt_memset(&controllerContext,0,sizeof(controllerContext));
    
    devContextInit();
    devDinInit();
    devRTCInit();
    devRelayInit();
    devLedInit();
    devTrdpInit(eNetMulticastRcvHandler);
    logListInit();
    devSensorInit(bkSensorHandler);

    rt_thread_t devMonitor  = rt_thread_create("devMonitor", rtThreadDevMonitor, NULL, 2048, 5, 5);
    if(devMonitor == RT_NULL){
        rt_kprintf("rt_thread_create failed controllerContext.devMonitor...\n");
    }else{
        rt_thread_startup(devMonitor);
    }
    rt_thread_t usbMonitor  = rt_thread_create("usbMonitor", rtThreadUsbMonitor, NULL, 2048, 5, 10);
    if(usbMonitor == RT_NULL){
        rt_kprintf("rt_thread_create failed controllerContext.usbMonitor...\n");
    }else{
        rt_thread_startup(usbMonitor);
    }
}

static  void rtThreadDevMonitor(void *parameter){
    rt_timer_t devTimer;
    uint8_t idx = 0;
    devControllerLog("power on, device start");
    
    devLedConf(devLed,50,950);
    devTimer = rt_timer_create("devTimer", devTimerIsp,RT_NULL, 10,RT_TIMER_FLAG_PERIODIC);
    if (devTimer != RT_NULL){
        rt_timer_start(devTimer);
    }
    
    /*
     * 传感器状态初始化
    */
    for(idx=0; idx<13; idx++){
        controllerContext.stSensorStatus[idx].ppm = 0xFF;
        controllerContext.stSensorStatus[idx].temp = 0xFF;
        controllerContext.stSensorStatus[idx].smoke = 0xFF;
        controllerContext.stSensorStatus[idx].status.noResponse = SET;
    }
    
    while(1){
        static uint8_t trdpCycle = 0;
        uint32_t memKey = 0;
        
        if(0==trdpCycle++%5){
            _dataSend();
        }
        
        rt_thread_mdelay(100);
        feStatusUpdate();
        
        //feGasCylinder status change
        memKey = memoryKeyEncode(controllerContext.feGasCylinder,GAS_CYLINDER_SUM*sizeof(feGasCylinder_t));
        if(memKey != controllerContext.keyGasCylinder){
            controllerContext.keyGasCylinder = memKey;
            feGasCylinderStatus();
            feSensorStatus(SET);
        }else{
            //stSensorStatus status change
            memKey = memoryKeyEncode(controllerContext.stSensorStatus,13*sizeof(stEvent_t));
            if(memKey != controllerContext.keySensorStatus){
                controllerContext.keySensorStatus = memKey;
                feSensorStatus(RESET);
            }
        }
        
        feValveExecute();
    }
}

static void _dataSend(void){
    dataSend_t dataSend ={0};
    static uint8_t usLifeSn = 0x00;
    uint8_t idx = 0;
    uint8_t dataTmpL = 0x00, dataTmpH = 0x00;
    uint32_t times = rt_tick_get_millisecond();
    
    dataSend.usLifeSn = usLifeSn++%256;
    for(idx=0; idx<12; idx++){
        dataSend.sensorTemp[idx] = controllerContext.stSensorStatus[idx].temp;
        dataSend.sensorSmoke[idx] = controllerContext.stSensorStatus[idx].smoke;
    }
//    dataSend.sensorTemp[5] = (uint8_t)controllerContext.stSensorStatus[7].temp;
//    dataSend.sensorSmoke[5] = controllerContext.stSensorStatus[7].smoke;
//    dataSend.sensorTemp[6] = (uint8_t)controllerContext.stSensorStatus[8].temp;
//    dataSend.sensorSmoke[6] = controllerContext.stSensorStatus[8].smoke;
//    dataSend.sensorTemp[7] = (uint8_t)controllerContext.stSensorStatus[5].temp;
//    dataSend.sensorSmoke[7] = controllerContext.stSensorStatus[5].smoke;
//    dataSend.sensorTemp[8] = (uint8_t)controllerContext.stSensorStatus[6].temp;
//    dataSend.sensorSmoke[8] = controllerContext.stSensorStatus[6].smoke;
    // 显示：“灭火紧急按钮动作”
    
//    TP(controllerContext.feEmergencyButton, &controllerContext.aux.tp[0], times, 1);
//    if(controllerContext.feEmergencyButton && !once){
//        dataSend.usCabFireSwSt = feCarriageSelAll;
//        once = 1;
//    }
//    else dataSend.usCabFireSwSt = feCarriageSelNone;
    // 显示：“灭火启动”
    static uint8_t send = 0;
    send = (send+1)%2;
    TP(controllerContext.feAction, &controllerContext.aux.tp[1], times, 30000);
    if(1==send)
        dataSend.structData.xCarIsoAeraSwSt = controllerContext.feAction;
    else dataSend.structData.xCarIsoAeraSwSt = 0;
    //确定指示灯
    dataSend.structData.xPutOutFireAct = 0x00!=(controllerContext.sureLed[0] |controllerContext.sureLed[1]);
    dataSend.structData.xFCUModeAuto = controllerContext.feMode;
    
    // 显示：“灭火确认按钮动作”
//    TP(controllerContext.sureAct[0], &controllerContext.aux.tp[2], times, 4);
//    uint8_t act1 = controllerContext.sureAct[0] && 0==controllerContext.arrAction[0] &&
//                                    controllerContext.aux.tp[2].Q;
//    
//    TP(controllerContext.sureAct[1], &controllerContext.aux.tp[3], times, 4);
//    uint8_t act2 = controllerContext.sureAct[1] && 0==controllerContext.arrAction[1] &&
//                                    controllerContext.aux.tp[3].Q;
//    dataSend.structData.xSureBtnSt = act1!=0 || act2!=0;
    
    dataTmpL = controllerContext.sensorMask%0x100;
    dataSend.sensorLMask = *(sensorsLBit_t *)&dataTmpL;
    dataTmpH = controllerContext.sensorMask/0x100;
    dataSend.sensorHMask = *(sensorsHBit_t *)&dataTmpH;
//    dataSend.sensorLMask.bit5Conv1Senor1 = (dataTmpL>>7)&0x01;
//    dataSend.sensorLMask.bit6Conv1Senor2 = (dataTmpH>>0)&0x01;
//    dataSend.sensorLMask.bit7Conv2Senor1 = (dataTmpL>>5)&0x01;
//    dataSend.sensorHMask.bit8Conv2Senor2 = (dataTmpL>>6)&0x01;
    dataSend.fireStatus.xConv1OutFireAct = controllerContext.feGasCylinder[0].valveStatus;
    dataSend.fireStatus.xConv2OutFireAct = controllerContext.feGasCylinder[1].valveStatus;
        
    dataSend.fireStatus.xConv1BottlePrsOk = (controllerContext.feGasCylinder[0].pressure+1)%2;
    dataSend.fireStatus.xConv2BottlePrsOk = (controllerContext.feGasCylinder[1].pressure+1)%2;
        
    dataSend.feExecuteReason = controllerContext.feExecuteReason;
    
    dataSend.alarmLSensor.bit0CabSensor = controllerContext.stSensorStatus[0].status.giveAlarm;
    dataSend.alarmLSensor.bit1LFSensor = controllerContext.stSensorStatus[1].status.giveAlarm;
    dataSend.alarmLSensor.bit2RFSensor = controllerContext.stSensorStatus[2].status.giveAlarm;
    dataSend.alarmLSensor.bit3LBSensor = controllerContext.stSensorStatus[3].status.giveAlarm;
    dataSend.alarmLSensor.bit4RBSensorI = controllerContext.stSensorStatus[4].status.giveAlarm;
    dataSend.alarmLSensor.bit5Conv1Senor1 = controllerContext.stSensorStatus[5].status.giveAlarm;
    dataSend.alarmLSensor.bit6Conv1Senor2 = controllerContext.stSensorStatus[6].status.giveAlarm;
    dataSend.alarmLSensor.bit7Conv2Senor1 = controllerContext.stSensorStatus[7].status.giveAlarm;
    dataSend.alarmHSensor.bit8Conv2Senor2 = controllerContext.stSensorStatus[8].status.giveAlarm;
    dataSend.alarmHSensor.bit9LowVoltSensor = controllerContext.stSensorStatus[9].status.giveAlarm;
    dataSend.alarmHSensor.bit10BMSSensor1 = controllerContext.stSensorStatus[10].status.giveAlarm;
    dataSend.alarmHSensor.bit11BMSSensor2 = controllerContext.stSensorStatus[11].status.giveAlarm;
    dataSend.alarmHSensor.bit12TempCableSensor = controllerContext.stSensorStatus[12].status.giveAlarm;
    if(first<255){
        first++;
        rt_memset(&dataSend.faultLSensor,0,sizeof(dataSend.faultLSensor));
        rt_memset(&dataSend.faultHSensor,0,sizeof(dataSend.faultHSensor));
    }
    else {
        dataSend.faultLSensor.bit0CabSensor = controllerContext.stSensorStatus[0].status.noResponse;
        dataSend.faultLSensor.bit1LFSensor = controllerContext.stSensorStatus[1].status.noResponse;
        dataSend.faultLSensor.bit2RFSensor = controllerContext.stSensorStatus[2].status.noResponse;
        dataSend.faultLSensor.bit3LBSensor = controllerContext.stSensorStatus[3].status.noResponse;
        dataSend.faultLSensor.bit4RBSensorI = 0;
        dataSend.faultLSensor.bit5Conv1Senor1 = controllerContext.stSensorStatus[5].status.noResponse;
        dataSend.faultLSensor.bit6Conv1Senor2 = controllerContext.stSensorStatus[6].status.noResponse;
        dataSend.faultLSensor.bit7Conv2Senor1 = controllerContext.stSensorStatus[7].status.noResponse;
        dataSend.faultHSensor.bit8Conv2Senor2 = controllerContext.stSensorStatus[8].status.noResponse;
        dataSend.faultHSensor.bit9LowVoltSensor = 0;
        dataSend.faultHSensor.bit10BMSSensor1 = 0;
        dataSend.faultHSensor.bit11BMSSensor2 = 0;
        dataSend.faultHSensor.bit12TempCableSensor = controllerContext.stSensorStatus[12].status.noResponse;
    }    
    dataSend.faultDevice.fireConverter1 = controllerContext.feGasCylinder[0].executeResult/0x04;
    dataSend.faultDevice.fireConverter2 = controllerContext.feGasCylinder[1].executeResult/0x04;
        
    dataSend.faultDevice.valveConverter1 = (0x03 == controllerContext.feGasCylinder[0].executeResult) ? 1:0;
    dataSend.faultDevice.valveConverter2 = (0x03 == controllerContext.feGasCylinder[1].executeResult) ? 1:0;
    
    dataSend.actingTime[1] = controllerContext.actingTime[0];
    dataSend.actingTime[0] = controllerContext.actingTime[1];
    
    
    dataSend.softVer = (SOFT_VER>>8) + 0x0100*(SOFT_VER & 0x0FF);
    devTrdpSend(0,&dataSend,sizeof(dataSend));
}
/* Update Leds and Buttons Status
*/

static void feStatusUpdate(void){
    static FlagStatus trdpError = SET;
    static uint8_t feError = RESET;
    uint32_t times = rt_tick_get_millisecond();
    uint32_t multicastTimesDeta = 0;
    uint8_t idx = 0;
    
    /*set data led 通信灯*/
    if(controllerContext.multicastRcvTime < times){
        multicastTimesDeta = times-controllerContext.multicastRcvTime;
    }
    if(10000 < multicastTimesDeta){
        controllerContext.multicastRcvError = SET;
        controllerContext.multicastSendError = SET;
        if(RESET == trdpError){
            devLedConf(dataLed,0,1000);
            trdpError = SET;
        }
    }else{
        controllerContext.multicastRcvError = RESET;
        controllerContext.multicastSendError = RESET;
        if(RESET != trdpError){
            devLedConf(dataLed,50,950);
            trdpError = RESET;
        }
    }
    
    /*set error led 故障灯*/
    if(feError != controllerContext.feFaultCode){
        feError = controllerContext.feFaultCode;
        if(RESET != feError){
            devLedConf(errLed,1000,0);
        }else{
            devLedConf(errLed,0,1000);
        }
    }
    
    /*set giveAlarm led 火警灯
     * 哈车无 5号、10号、11号烟雾传感器
    */
    
    for(idx=0; idx<13; idx++){
        char writeBuf[64];
        if(idx==4 || idx==9 || idx==10 || idx==11)
            continue;
        if(RESET != controllerContext.stSensorStatus[idx].status.giveAlarm){
            if(controllerContext.giveAlarm == RESET){
                controllerContext.giveAlarm = SET;
                devLedConf(fireLed,1000,0);
                rt_memset(writeBuf,0,sizeof(writeBuf));
                sprintf(writeBuf,"giveAlarm start, sensor address:0x%02x",idx);
                devControllerLog(writeBuf);
                feSensorStatus(SET);//增加报警记录
            }
        }
    }
    
    /*set Fire extinguishing led 灭火灯*/
    for(idx=0; idx<GAS_CYLINDER_SUM; idx++){
        if(RESET != controllerContext.feGasCylinder[idx].valveAction){
            if(RESET == controllerContext.feAction){
                controllerContext.feAction = SET;
            }
            if(0==controllerContext.arrAction[idx]) controllerContext.arrAction[idx] = 1;
        }
    }
    
    //clear status
    if(RESET != controllerContext.sysResetButton){
        controllerContext.sysResetButton = RESET;
        feStatusCls();
    }
    
    //encode faults
    feFaultEncode();
}

/* 与灭火气瓶关联的传感器报警状态判断
*/
static FlagStatus feGasCylinerSensorGiveAlarm(uint8_t chn){
    FlagStatus retStatus = RESET;
    
    uint8_t sensorList[4][2] = {{0x07,0x08},{0x05,0x06},{0x0A,0x0B},{0x09,0x09}};
    
    if(chn < 2){
        FlagStatus sensorAStatus = (0x00==controllerContext.stSensorStatus[sensorList[chn][0]].status.giveAlarm ? RESET:SET);
        FlagStatus sensorBStatus = (0x00==controllerContext.stSensorStatus[sensorList[chn][1]].status.giveAlarm ? RESET:SET);
        if(RESET!=sensorAStatus && RESET!=sensorBStatus){
            retStatus = SET;
        }
    }
    return retStatus;
}

/* 电磁阀执行逻辑
 * 哈车共有2个气瓶对应2个电磁阀，分别是变流柜1、变流柜2
 * 每个电磁阀定义一个通道idx
*/
static void feValveExecute(void){
    uint32_t times = rt_tick_get_millisecond();
    uint8_t idx = 0;
    
    uint8_t timeout = 30;
    /*fe action*/
    for(idx=0; idx<2; idx++){
        uint8_t chnList[2] = {0x00,0x01};
        
        /* 如果紧急按钮触发则2个气瓶都动作 */
        if(RESET!=controllerContext.feEmergencyButton){
            controllerContext.feEmergencyButton = RESET;
            controllerContext.feExecuteReason = 0x01;
            devLedConf(actLed,1000,0);
            controllerContext.alarmBuzzer = 1;
            feGasCylinderExecute(0,times,times+30000);
            feGasCylinderExecute(1,times,times+30000);
            devControllerLog("feEmergencyButton SET\r\n");
        }

       /* 上位机网络命令触发 */
        else if(controllerContext.feMasterCmd[idx]!=RESET)
        {
            /*fe action every GasCylinder*/
            
            //action command from master/other
            controllerContext.feMasterCmd[idx]=RESET;
            devLedConf(actLed,1000,0);
            controllerContext.alarmBuzzer = 1;
            feGasCylinderExecute(idx,times,times+30000);
            controllerContext.feExecuteReason = 0x08;
        }
        
        /* 传感器触发 */
        else if(RESET!=feGasCylinerSensorGiveAlarm(idx)) //满足一组传感器报警条件
        {
                if(!controllerContext.lastLed[idx]){
                    controllerContext.lastLed[idx] = 1;
                    controllerContext.sureLed[idx] = 1;
                }
                if(controllerContext.feMode == feModeAuto) //自动模式
                {
                    uint32_t readySeconds = controllerContext.feGasCylinder[idx].readySeconds;
                    if((RESET != controllerContext.feCancel[idx]) || (RESET != controllerContext.sysCancelButton)){
                        //cancel
                        devLedConf(actLed,0,1000);
                        controllerContext.alarmBuzzer = 0;
                        controllerContext.feGasCylinder[idx].valveAction = RESET;
                        controllerContext.sureLed[idx] = 0;
                        rt_kprintf("action cancel gasCylinder:%u\r\n",idx);
                    }else if((0x00 == readySeconds) /*&& (silenceSecodes+30000)< times*/){
                        //准备启动，灭火指示灯闪烁
                        controllerContext.feGasCylinder[idx].readySeconds = times;
                        devLedConf(actLed,500,500);
                        controllerContext.alarmBuzzer = 1;
                        rt_kprintf("trig gasCylinder:%u\r\n",idx);
                    }else if(((readySeconds+30000) < times) || (RESET != controllerContext.sysSureButton)){//&& (readySeconds+30000+2000) > times
                        if(controllerContext.feGasCylinder[idx].executeTrig == RESET){
                            feGasCylinderExecute(idx,times,times+30000);
                            devLedConf(actLed,1000,0);
                            controllerContext.sureLed[idx] = 0;
                            controllerContext.alarmBuzzer = 1;
                            if((RESET != controllerContext.sysSureButton)) controllerContext.sureAct[idx] = 1;
                            controllerContext.feExecuteReason = 0x10;
                        }
                    }
                    
                    if(0x00 == readySeconds) timeout = 30;
                    if(readySeconds + 30000 - times>0 && controllerContext.sureLed[idx]){
                        uint32_t tmp = ((readySeconds + 30000 - times)/1000)%256;
                        timeout = *(uint8_t *)&tmp;
                    }
                    else{
                        timeout = 0;
                    }
                    
                    controllerContext.actingTime[idx] = timeout;
                }
                else if(controllerContext.feMode == feModeManual) //手动模式
                {
                    if(RESET != controllerContext.sysSureButton)//手动模式下按下确认按钮，执行灭火
                    {
                           if(controllerContext.feGasCylinder[idx].executeTrig == RESET)
                           {
                            feGasCylinderExecute(idx,times,times+30000);
                            devLedConf(actLed,1000,0);
                            controllerContext.sureLed[idx] = 0;
                            controllerContext.alarmBuzzer = 1;
                            controllerContext.feExecuteReason = 0x10;
                            controllerContext.sureAct[idx] = 1;
                           }
                    }
                }
            }else {
            //none Alarm ,RESET ==giveAlarm
              }
            
        static uint8_t giveAlarm = 0;
        if(controllerContext.giveAlarm && !giveAlarm) controllerContext.alarmBuzzer = 1;
        giveAlarm = controllerContext.giveAlarm;
        uint8_t mask = (controllerContext.sensorMask>>13)&&0x01?1:0;
        uint8_t alarm = controllerContext.alarmBuzzer && !mask;
        if(alarm) devRelaySet(ioRelay03,SET);
        else devRelaySet(ioRelay03,RESET);
              
        //set valve to reset if times > offtimes (30000ms)
        if(0x00<controllerContext.feGasCylinder[idx].trigSeconds 
        && controllerContext.feGasCylinder[idx].offSeconds<times 
        && controllerContext.feGasCylinder[idx].trigSeconds<controllerContext.feGasCylinder[idx].offSeconds){
            controllerContext.feGasCylinder[idx].valveAction = RESET; //关闭电磁阀，取消气瓶释放
        }

        //valve execute 
        if(controllerContext.feGasCylinder[idx].valveAction != controllerContext.feGasCylinder[idx].valveRelay){
            controllerContext.feGasCylinder[idx].valveRelay = controllerContext.feGasCylinder[idx].valveAction;
            devRelaySet(chnList[idx],controllerContext.feGasCylinder[idx].valveAction);
        }
                
        //check execute result
        if(RESET!=controllerContext.feGasCylinder[idx].valveRelay){
            if(controllerContext.feGasCylinder[idx].pressureFeedbackSec < times){
                if(RESET!=controllerContext.feGasCylinder[idx].valveStatus){
                    if(RESET!=controllerContext.feGasCylinder[idx].pressure){
                        //execute successful
                        controllerContext.feGasCylinder[idx].executeResult = 0x02;
                    }else{
                        //execute error
                        controllerContext.feGasCylinder[idx].executeResult = 0x04;
                    }
                }else{
                    //execute fail
                    controllerContext.feGasCylinder[idx].executeResult = 0x03;//fail
                }
            }else if(controllerContext.feGasCylinder[idx].valveFeedbackSec < times){
                //execute fail
                if(RESET==controllerContext.feGasCylinder[idx].valveStatus){
                    controllerContext.feGasCylinder[idx].executeResult = 0x03;
                }
            }else{
                // executing
                controllerContext.feGasCylinder[idx].executeResult = 0x01;
            }
        }
    }
}


static void feGasCylinderExecute(uint8_t chn,uint32_t start,uint32_t end){
    uint8_t idx=0;
    
    if(chn < 4){
        idx = chn;
        controllerContext.feGasCylinder[idx].trigSeconds = start;
        controllerContext.feGasCylinder[idx].offSeconds = end;
        controllerContext.feGasCylinder[idx].valveFeedbackSec = start+300;
        controllerContext.feGasCylinder[idx].pressureFeedbackSec = start+10000;
        controllerContext.feGasCylinder[idx].valveAction = SET;
        controllerContext.feGasCylinder[idx].executeTrig = SET;
    }
}

static void devTimerIsp(void *parameter){
    static uint32_t count = 0;
    static uint8_t feEmergencyButtonCount = 0;
    static uint8_t sysResetButtonCount = 0;
    static uint8_t sysSureKeyCount = 0;
    static uint16_t sysCancelKeyCount = 0;
    uint32_t times = rt_tick_get_millisecond();
    uint8_t idx = 0;
    uint16_t button_delay=50;
    
    count++;
    
    /*read feEmergencyButton*/
    if(RESET == feEmergencyButtonRead()){
        feEmergencyButtonCount = 0;
    }else{
        if(feEmergencyButtonCount < 10){
            feEmergencyButtonCount++;
        }else{
            controllerContext.feEmergencyButton = SET;
        }
    }
    
    /*read sysResetButton*/
    if(RESET == sysResetButtonRead()){
        sysResetButtonCount = 0;
    }else{
        if(sysResetButtonCount < 50){
            sysResetButtonCount++;
        }else{
            controllerContext.sysResetButton = SET;
        }
    }
    
    /*read sureKeyButton*/
    if(RESET == sureKeyRead()){
        sysSureKeyCount = 0;
    }else{
        if(sysSureKeyCount < 50){
            sysSureKeyCount++;
        }else{
            controllerContext.sysSureButton = SET;
        }
    }
    
    /*read cancelKeyButton*/
    if(controllerContext.feMode == feModeManual)
    {
        button_delay=300;
    }
    else
    {
        button_delay=50;
    }
    if(RESET == cancelKeyRead()){
        sysCancelKeyCount = 0;
    }else{
        if(sysCancelKeyCount < button_delay){
            sysCancelKeyCount++;
        }else{
            controllerContext.sysCancelButton = SET;
        }
    }
    
    /*read read gas pressures/valve status*/
    for(idx=0; idx<GAS_CYLINDER_SUM; idx++){
        controllerContext.feGasCylinder[idx].pressure = feGasCylinderPressureRead(idx);
        controllerContext.feGasCylinder[idx].valveStatus = feGasCylinderRelayRead(idx);
    }
}

static void rtThreadUsbMonitor(void *parameter){
    rt_thread_mdelay(5000);
    
    while(1){
        struct statfs buf;

        if(0x00 == statfs("/", &buf) && log_export_is_enabled()){
            char fileName[32];
            static rt_uint32_t idx = 0;
            
            devLedConf(usbLed,100,100);
            rt_memset(fileName,0,sizeof(fileName));
            rt_snprintf(fileName,sizeof(fileName),"/%s.txt",devContextGet()->code);
            
            if(0x00 == fileOpen(fileName)){
                
                rt_kprintf("file open: %s\r\n",fileName);
                for(idx=0; idx<1024; idx++){
                    char log[256];
                    
                    rt_memset(log,0,sizeof(log));
                    if(0x00 == logListRead(idx,log,sizeof(log))){
                        uint16_t d = 256;
                        while(1){
                            if(log[d]>=32&&log[d]<127){
                                break;
                            }
                            if(log[d]=='\r'&&log[d]=='\n'){
                                break;
                            }
                            log[d] = '\0';
                            d--;
                        }
                        if(0x00 != fileWrite(log,rt_strlen(log))){
                            rt_kprintf("file write error: %u\r\n",idx);
                            break;
                        }
                    }else{
                        //rt_kprintf("file read error: %u\r\n",idx);
                        //break;
                    }
                    rt_thread_mdelay(10);
                }
            }
            fileClose();
            
            devLedConf(usbLed,1000,0);
            rt_thread_mdelay(3000);
            devLedConf(usbLed,0,1000);
            while(1){
                if(0x00 != statfs("/", &buf)){
                    break;
                }else{
                    rt_thread_mdelay(3000);
                }
            }
        }else{
            devLedConf(usbLed,0,1000);
            rt_thread_mdelay(3000);
        }
    }
}


rt_uint32_t buffCheck(void*buf, rt_uint16_t len){
    rt_uint16_t idx = 0;
    rt_uint8_t x = 0;
    rt_uint8_t sum = 0;
    rt_uint16_t sumB = 0;
    rt_uint32_t check = 0;
    
    for(idx=0; idx<len; idx++){
        x ^= *(rt_uint8_t *) buf; 
        sum += *(rt_uint8_t *) buf;
        sumB += ((idx+1)**(rt_uint8_t *) buf)%0xFF;
    }
    
    check = x+sum*0x100+sumB*0x10000;
    
    return check;
}



static void bkSensorHandler(void* pData){
    stEvent_t* pStEvent = (stEvent_t *)pData;
    stSearch_t* pStSearch = (stSearch_t *)pData;
    
    if(0xFF == pStSearch->flag){
        if(pStSearch->loop1ModuleSum<0x08 && pStSearch->loop1SensorSum<0x0F){
            controllerContext.stSearch = *pStSearch;
        }
    }else{
        if(0x02 == pStEvent->type){
            if(0x00<pStEvent->addr1 && 12>=pStEvent->addr1){
                uint8_t posi = pStEvent->addr1-1;
                controllerContext.stSensorStatus[posi] = *pStEvent;
                
            }else{
                rt_kprintf("sensor address error\r\n");
            }
        }else if(0xC2 == pStEvent->type){
            if(0x01 == pStEvent->addr1){
                uint8_t posi = 12;
                controllerContext.stSensorStatus[posi] = *pStEvent;
            }else{
                rt_kprintf("sensor address error\r\n");
            }
        }
    }
}

/* 传感器屏蔽
*/
static uint16_t __devSsensorMask(uint16_t sensorMask,uint16_t mask){
    static uint16_t maskBack = 0;
    uint16_t newBits = mask & ~maskBack; // 找出 mask 中新置位的位
    sensorMask ^= newBits; // 翻转这些位
    maskBack = mask; // 更新 maskBack
    return sensorMask;
}

/* 上位机TRDP数据解析
*/

static void eNetMulticastRcvPrint(void* pData, uint16_t len) {
    if (len > 0) {
        uint16_t idx = 0;
        uint8_t* pTmp = (uint8_t *)pData;
        
        LOG_D("Multicast receive:");
        for (idx = 0; idx < len; idx++) {
            LOG_D(" %02X",*(pTmp + idx));
        }
    }
}

static void eNetMulticastRcvHandler(void* buff, uint16_t len) {
    dataRcv_t *pRcv = (dataRcv_t *)buff;
    //data from train controller
    static struct {
        uint8_t feActionAll :1;
        uint8_t feCancel    :1;
        uint8_t feReset     :1;
        uint8_t feAutoMode  :1;
        uint8_t feManualMode:1;
        uint8_t res         :3;
    } ccuCmdBak;
    
    static struct {
        uint8_t actionConverter1    :1;
        uint8_t actionConverter2    :1;
        uint8_t actionElectical     :1;
        uint8_t actionBattery       :1;
        uint8_t res                 :4;
    } feActionBak;
    
    uint32_t keyTemp = 0;
    uint16_t dataTmp = 0;
    
    feDatetimeUpdate((uint8_t *)&(pRcv->datetime), 6);
    
    eNetMulticastRcvPrint(buff,len);
    
    if(ccuCmdBak.feAutoMode!=pRcv->ccuCmd.feAutoMode){
        if(0x00==ccuCmdBak.feAutoMode && 0x00!=pRcv->ccuCmd.feAutoMode){
            controllerContext.feMode = feModeAuto;
            devControllerLog("feMode change\r\n");
        }
        ccuCmdBak.feAutoMode = pRcv->ccuCmd.feAutoMode;
    }
    
    if(ccuCmdBak.feManualMode!=pRcv->ccuCmd.feManualMode){
        if(0x00==ccuCmdBak.feManualMode && 0x00!=pRcv->ccuCmd.feManualMode){
            controllerContext.feMode = feModeManual;
            devControllerLog("feMode change\r\n");
        }
        ccuCmdBak.feManualMode = pRcv->ccuCmd.feManualMode;
    }
    
    if(ccuCmdBak.feReset!=pRcv->ccuCmd.feReset){
        if(0x00==ccuCmdBak.feReset && 0x00!=pRcv->ccuCmd.feReset){
            controllerContext.sysResetButton = SET;
            devControllerLog("system reset from master\r\n");
        }
        ccuCmdBak.feReset = pRcv->ccuCmd.feReset;
    }
    
    if(feActionBak.actionConverter1!=pRcv->feAction.actionConverter1){
        if(0x00==feActionBak.actionConverter1 && 0x00!=pRcv->feAction.actionConverter1){
            controllerContext.feMasterCmd[0] = SET;
        }
        feActionBak.actionConverter1 = pRcv->feAction.actionConverter1;
    }
    if(feActionBak.actionConverter2!=pRcv->feAction.actionConverter2){
        if(0x00==feActionBak.actionConverter2 && 0x00!=pRcv->feAction.actionConverter2){
            controllerContext.feMasterCmd[1] = SET;
        }
        feActionBak.actionConverter2 = pRcv->feAction.actionConverter2;
    }
    
    if(ccuCmdBak.feActionAll!=pRcv->ccuCmd.feActionAll){
        if(0x00==ccuCmdBak.feActionAll && 0x00!=pRcv->ccuCmd.feActionAll){
            controllerContext.feMasterCmd[0] = SET;
            controllerContext.feMasterCmd[1] = SET;
        }
        ccuCmdBak.feActionAll = pRcv->ccuCmd.feActionAll;
    }
    
    if(ccuCmdBak.feCancel!=pRcv->ccuCmd.feCancel){
        if(0x00==ccuCmdBak.feCancel && 0x00!=pRcv->ccuCmd.feCancel){
            controllerContext.feCancel[0] = SET;
            controllerContext.feCancel[1] = SET;
        }
        ccuCmdBak.feCancel = pRcv->ccuCmd.feCancel;
    }
    
    //master cmd start/cancel
    keyTemp = memoryKeyEncode((uint8_t*)(controllerContext.feMasterCmd), 4);
    if(keyTemp != controllerContext.keyTrainCtrl){
        controllerContext.keyTrainCtrl = keyTemp;
        feMasterCtrlStatus();
    }
    
    /* 上位机屏蔽传感器 数据接收处理
    */
    *(uint8_t *)&dataTmp = *(uint8_t *)&(pRcv->sensorLMask);
    *(1 + (uint8_t *)&dataTmp) = *(uint8_t *)&(pRcv->sensorHMask);
//        *(uint8_t *)&dataTmp &= 0x1F;
//        *(1 + (uint8_t *)&dataTmp) &= 0xFE;
//        *(uint8_t *)&dataTmp |= (pRcv->sensorLMask.bit5Conv1Senor1)<<7;
//        *(uint8_t *)&dataTmp |= (pRcv->sensorHMask.bit8Conv2Senor2)<<0;
//        *(1 + (uint8_t *)&dataTmp) |= (pRcv->sensorLMask.bit6Conv1Senor2)<<5;
//        *(1 + (uint8_t *)&dataTmp) |= (pRcv->sensorLMask.bit7Conv2Senor1)<<6;
    
    controllerContext.sensorMask = __devSsensorMask(controllerContext.sensorMask,dataTmp);
    devSensorMask(controllerContext.sensorMask);
    controllerContext.multicastRcvTime = rt_tick_get_millisecond();
}

//static bool timeNeedUpdate(struct tm timeCur, struct tm timeUpdate){
//    bool ret = false;
//    
//    if (timeUpdate.tm_year > 2000 && timeUpdate.tm_year < 2100
//        && timeUpdate.tm_mon > 0 && timeUpdate.tm_mon <= 12
//        && timeUpdate.tm_mday > 0 && timeUpdate.tm_mday <= 31
//        && timeUpdate.tm_hour < 24 && timeUpdate.tm_min < 60 && timeUpdate.tm_sec < 60) {
//        
//        if (timeCur.tm_mday != timeUpdate.tm_mday || 
//          (timeCur.tm_year+1900) != timeUpdate.tm_year || 
//           timeCur.tm_hour != timeUpdate.tm_hour || timeCur.tm_min != timeUpdate.tm_min) {
//            ret = true;
//        }
//        if((timeUpdate.tm_sec + 5) < timeCur.tm_sec || (timeCur.tm_sec + 5) < timeUpdate.tm_sec){
//            ret = true;
//        }

//    }
//    
//    return ret;
//}

//static void feDatetimeUpdate(uint8_t* datetime, uint8_t len) {
//    time_t secondsMine = 0;
//    static rt_uint32_t update10Seconds = 0;
//    struct tm timeUpdate;
//    
//    secondsMine = time(NULL);

//    rt_memset(&timeUpdate, 0, sizeof(timeUpdate));
//    timeUpdate.tm_year = 2000 + datetime[0];
//    timeUpdate.tm_mon = datetime[1];
//    timeUpdate.tm_mday = datetime[2];
//    timeUpdate.tm_hour = datetime[3];
//    timeUpdate.tm_min = datetime[4];
//    timeUpdate.tm_sec = datetime[5];
//    
//    if(false != timeNeedUpdate(*localtime(&secondsMine),timeUpdate)){
//        struct tm *tm_now = localtime(&secondsMine);
//        rt_uint32_t cur10Senconds = rt_tick_get_millisecond()/1000/10;
//        if (update10Seconds != cur10Senconds) {
//            update10Seconds = cur10Senconds;
//            devRTCSet(timeUpdate.tm_year,timeUpdate.tm_mon,timeUpdate.tm_mday,timeUpdate.tm_hour,timeUpdate.tm_min,timeUpdate.tm_sec);
//            rt_kprintf("[config time from master %u:%02u:%02u %02u:%02u:%02u]\r\n",
//                timeUpdate.tm_year,timeUpdate.tm_mon,timeUpdate.tm_mday,timeUpdate.tm_hour,timeUpdate.tm_min,timeUpdate.tm_sec);
//   
//        }
//    }
//}
static bool timeNeedUpdate1(time_t timeCur, time_t timeUpdate){
    bool ret = false;
    const uint8_t internalSeconds = 30;
    
    
    
    if((timeCur + internalSeconds) < timeUpdate || (timeUpdate + internalSeconds) < timeCur)
    {
        ret = true;
    }
    
    return ret;
}


static void feDatetimeUpdate(uint8_t* datetime,uint8_t len){
    time_t secondsMine = 0;
    static rt_uint32_t update10Seconds = 0;
    struct tm timeUpdate;
    struct tm * p_timeCur;
    time_t secondsUpdate = 0;
    
    secondsMine = time(NULL);

    rt_memset(&timeUpdate,0,sizeof(timeUpdate));
    timeUpdate.tm_year = 2000+datetime[0];
    timeUpdate.tm_mon = datetime[1];
    timeUpdate.tm_mday = datetime[2];
    timeUpdate.tm_hour = datetime[3];
    timeUpdate.tm_min = datetime[4];
    timeUpdate.tm_sec = datetime[5];
    
    if (!(timeUpdate.tm_year > 2000 && timeUpdate.tm_year < 2100
        && timeUpdate.tm_mon > 0 && timeUpdate.tm_mon <= 12
        && timeUpdate.tm_mday > 0 && timeUpdate.tm_mday <= 31
        && timeUpdate.tm_hour < 24 && timeUpdate.tm_min < 60 && timeUpdate.tm_sec < 60)) {
        return;
    }
    
    secondsUpdate = mktime(&timeUpdate);
    
    p_timeCur = localtime(&secondsMine);
    p_timeCur->tm_year += 1900;
    p_timeCur->tm_mon += 1;
    
    secondsMine = mktime(p_timeCur);
    
//    if(false != timeNeedUpdate(*localtime(&secondsMine),timeUpdate)){
    if(false != timeNeedUpdate1(secondsMine, secondsUpdate)){
        rt_uint32_t cur10Senconds = rt_tick_get_millisecond()/1000/10;
        if(update10Seconds != cur10Senconds){
            update10Seconds = cur10Senconds;
            devRTCSet(timeUpdate.tm_year,timeUpdate.tm_mon,timeUpdate.tm_mday,timeUpdate.tm_hour,timeUpdate.tm_min,timeUpdate.tm_sec);
            rt_kprintf("[config time from master %u:%02u:%02u %02u:%02u:%02u]\r\n",
                timeUpdate.tm_year,timeUpdate.tm_mon,timeUpdate.tm_mday,timeUpdate.tm_hour,timeUpdate.tm_min,timeUpdate.tm_sec);
        }
    }
}
static void feFaultEncode(void){
    uint8_t idx = 0;
    uint32_t fault_new = 0;
    static uint32_t fault_old = 0;
    uint8_t sensorSum = 13;
    uint8_t fault = controllerContext.feFaultCode;
    
    if(RESET != controllerContext.stSearch.end){
        fault &= ~(0x01<<1);
        if(controllerContext.stSearch.loop1SensorSum<sensorSum || 0x01>controllerContext.stSearch.loop1ModuleSum){
            //fault |= (0x01<<1);
        }
        
        for(idx=0; idx<sensorSum; idx++){
            if (idx==4 || idx==9 || idx==10 || idx==11 || idx==12)
                continue;
            if(RESET != controllerContext.stSensorStatus[idx].status.noResponse){
                fault |= (0x01<<1);
//                char log[64] = "";
//                rt_sprintf(log, "FireExtinguisher Fault Code:0x%d(sensor[%d])\r\n", idx+1,idx+1);
//                devControllerLog(log);
                break;
            }
        }
        
        for(idx=0; idx<sensorSum; idx++){
            if (idx==4 || idx==9 || idx==10 || idx==11)
                continue;
            uint32_t mask = (0x01<<idx);
            if(RESET != controllerContext.stSensorStatus[idx].status.noResponse){
                fault_new |= mask;
            } else {
                fault_new &= ~mask;
            }
            if((fault_old & mask) != (fault_new & mask)){
                if(fault_new & mask) {
                    char log[64] = "";
                    rt_sprintf(log, "FireExtinguisher Fault Code:0x%d(sensor[%d])\r\n", idx+1,idx+1);
                    devControllerLog(log);
                }
                fault_old &= ~mask;
                fault_old |= (fault_new & mask);
            }
        }
    }
    
    fault &= ~(0x01<<3);
    for(idx=0; idx<2; idx++){
        if(RESET != controllerContext.feGasCylinder[idx].pressure){
            fault |= (0x01<<3);
            char log[64] = "";
            rt_sprintf(log, "FireExtinguisher Fault Code:0x%d(pressure[%d])\r\n", idx+10,idx+1);
            devControllerLog(log);
            break;
        }
    }
    fault &= ~(0x01<<4);
    for(idx=0; idx<2; idx++){
        if(controllerContext.feGasCylinder[idx].valveRelay != controllerContext.feGasCylinder[idx].valveStatus){
            fault |= (0x01<<4);
            char log[64] = "";
            rt_sprintf(log, "FireExtinguisher Fault Code:0x%d(valve[%d])\r\n", idx+10, idx+1);
            devControllerLog(log);
            break;
        }
    }
    
    controllerContext.feFaultCode = fault;
}

static void feStatusCls(void){
    uint8_t idx = 0;
    first = 0;
    devSensorResearch();
    for(idx=0; idx<2; idx++){
        controllerContext.lastLed[idx] = 0;
        controllerContext.sureLed[idx] = 0;
        controllerContext.sureAct[idx] = 0;
        controllerContext.arrAction[idx] = 0;
    }
    
    controllerContext.feEmergencyButton = RESET;
    controllerContext.feAction = RESET;
    controllerContext.feFaultCode = 0x00;
    controllerContext.feSiren = RESET;
    controllerContext.feWarningLight = RESET;
    controllerContext.giveAlarm = RESET;
    controllerContext.sysCancelButton = RESET;
    controllerContext.sysSureButton = RESET ;
    controllerContext.alarmBuzzer = 0;
    for(idx=0; idx<2; idx++){
        rt_memset(&(controllerContext.feGasCylinder[idx]),0,sizeof(feGasCylinder_t));
        controllerContext.feMasterCmd[idx] = RESET;
        controllerContext.feCancel[idx] = RESET;
        devRelaySet(idx,RESET);
    }
    for(idx=0; idx<9; idx++){
        *(uint8_t*)&(controllerContext.stSensorStatus[idx].status) = 0x00;
        controllerContext.stSensorStatus[idx].ppm = 0xFF;
        controllerContext.stSensorStatus[idx].smoke = 0xFF;
        controllerContext.stSensorStatus[idx].temp = 0xFF;
        controllerContext.stSensorStatus[idx].status.noResponse = SET;
    }
    devLedConf(fireLed,0,1000);
    devLedConf(actLed,0,1000);
    rt_kprintf("reset button pressed\r\n");
    devControllerLog("reset button pressed\r\n");
}

static void feGasCylinderStatus(void){
    char* log = NULL;
    uint8_t size = 200;
    
    log = rt_malloc(size);
    if(NULL != log){
        rt_memset(log,0,size);
        
        snprintf(log,size,"gasCylinder Status:\r\n[%X: %X %X %X]\r\n[%X: %X %X %X]\r\n[%X %X %X %X]\r\n",
        0,controllerContext.feGasCylinder[0].valveRelay,controllerContext.feGasCylinder[0].valveStatus,controllerContext.feGasCylinder[0].pressure,
        1,controllerContext.feGasCylinder[1].valveRelay,controllerContext.feGasCylinder[1].valveStatus,controllerContext.feGasCylinder[1].pressure,
        controllerContext.feMode,controllerContext.feEmergencyButton,controllerContext.feCancel[0],controllerContext.feCancel[1]);
        rt_kprintf("%s",log);
        devControllerLog(log);
        rt_free(log);
    }
}

static void sensorXStatus(uint8_t sensorNum,char* buff){
    uint8_t idx = sensorNum;
    
    sprintf(buff,"[%02X: %02X %02X %02X %02X %02X]\r\n",
            controllerContext.stSensorStatus[idx].addr1,
            controllerContext.stSensorStatus[idx].type,
            *(uint8_t *)&(controllerContext.stSensorStatus[idx].status),
            controllerContext.stSensorStatus[idx].temp,
            controllerContext.stSensorStatus[idx].smoke,
            controllerContext.stSensorStatus[idx].ppm);
}

static void feSensorStatus(FlagStatus flag){
    uint8_t idx = 0;
    char* log = NULL;
    uint8_t size = 200;
    
    log = rt_malloc(size);
    if(NULL != log){
        rt_memset(log,0,size);
        for(idx=0; idx<6; idx++){
            sensorXStatus(idx,log+idx*22);
        }
        rt_kprintf("%s",log);
        if(flag != RESET){
            devControllerLog(log);
        }
        
        rt_memset(log,0,size);
        for(idx=0; idx<7; idx++){
            sensorXStatus(6+idx,log+idx*22);
        }
        rt_kprintf("%s",log);
        if(flag != RESET){
            devControllerLog(log);
        }
        
        rt_free(log);
    }
}

static void feMasterCtrlStatus(void) {
    char* log = NULL;
    uint8_t size = 32;
    
    log = rt_malloc(size);
    if (NULL != log) {
        rt_memset(log,0,size);
        snprintf(log,size,"trainCtrlSet:0x%04x\r\nmaster cancel:0x%04x",*(uint16_t *)(controllerContext.feMasterCmd),*(uint16_t *)(controllerContext.feCancel));
        rt_kprintf("%s",log);
        devControllerLog(log);

        rt_free(log);
    }
}

rt_int8_t devControllerLog(char* log) {
    static rt_uint32_t num = 0;
    rt_int8_t ret = -1;
    char logString[256];
    time_t now;
    char timeStr[40];
    uint8_t idx = 0;
    
    now = time(RT_NULL);
    rt_memset(timeStr,0,sizeof(timeStr));
    strftime(timeStr, sizeof(timeStr), "%Y-%m-%d %H:%M:%S", localtime(&now));
    
    rt_memset(logString,0,sizeof(logString));
    rt_snprintf(logString,sizeof(logString),"\r\n[%4u] ",num++);
    strcat(logString,timeStr);
    strcat(logString,"\r\n");
    memcpy(logString+rt_strlen(logString),log,sizeof(logString) - rt_strlen(logString));
    for(idx=0; idx<8; idx++){
        if(0x00 ==(ret = logListAdd(logString, rt_strlen(logString)))){
            break;
        }
    }
//    rt_kprintf("log write try times: %u\r\n",idx);
    
    return ret;
}

uint32_t memoryKeyEncode(void* mem, uint16_t len) {
    uint32_t key = 0x00;
    uint16_t idx = 0;
    uint8_t* pKey = (uint8_t *)&key; 
    
    for (idx = 0; idx < len; idx++){
        *(pKey + idx%4) += *(idx+(uint8_t *)mem);
    }
    
    return key;
}
