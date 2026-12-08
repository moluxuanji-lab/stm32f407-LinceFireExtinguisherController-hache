
/*
 * Change Logs:
 * Date         Author      Notes
 * 2023-12-26   tudou      first version
 * 2024-02-28   tudou      define DEVICE_SEL_NUM 0/1/2/3/
 * 2024-03-20   tudou      protorcol v1.2
*/

//fe -> Fire extinguishing

#include <rtthread.h>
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

typedef enum{
    devCarriageNumA = 0x00,
    devCarriageNumB,
    devCarriageNumC,
    devCarriageNumD,
    devCarriageNumMax
}devCarriageSel_e;
#define DEVICE_CARRIAGE_NUM  devCarriageNumA

//software version 0x0100 = 1.0.0
#define SOFT_VER    0x0100 
#define GAS_CYLINDER_SUM    2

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
    uint32_t silenceSeconds;  //新增静默时间，当触发后取消
}feGasCylinder_t;

typedef struct{
    feMode_e feMode;
    uint8_t carriageNum;
    feCarriageSel_e feCarriageSel;
    feCarriageSel_e feOtherCarriageSel;
    feCarriageSel_e feCarriageSelPre;
    FlagStatus feEmergencyButton;
    FlagStatus sysResetButton; 
    FlagStatus feSiren;
    FlagStatus feWarningLight;
    FlagStatus multicastSendError;
    FlagStatus multicastRcvError;
    FlagStatus giveAlarm;
    FlagStatus feAction;
    FlagStatus feMasterCmd[4];
    FlagStatus feCancel[4];
    uint8_t feFaultCode;
    uint8_t powerFaultCode;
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
}devStatus_t;

struct{
    rt_thread_t devMonitor;
    rt_thread_t usbMonitor;
    devStatus_t devStatus;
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
static uint8_t once = 0;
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
static uint8_t sensorStatusMap(sensorStatus_t status);
uint32_t memoryKeyEncode(void* mem,uint16_t len);
static void feGasCylinderExecute(uint8_t chn,uint32_t start,uint32_t end);
static void feValveExecute(void);
static void feStatusUpdate(void);
static FlagStatus feGasCylinerSensorGiveAlarm(uint8_t chn);
static void _dataSend(void);

void devInit(void){
    time_t t = time(NULL);
    rt_memset(&controllerContext,0,sizeof(controllerContext));
    controllerContext.devStatus.carriageNum = DEVICE_CARRIAGE_NUM;//feCarriageRead();
    
    devContextInit();
    devDinInit();
    
    devRelayInit();
    devLedInit();
    devTrdpInit(eNetMulticastRcvHandler,DEVICE_CARRIAGE_NUM);
    logListInit();
    devSensorInit(bkSensorHandler);

    if(t < 1000){
        devRTCInit(2024,1,1,0,0,0);
        rt_kprintf("set date&time\r\n");
    }

    controllerContext.devMonitor  = rt_thread_create("devMonitor", rtThreadDevMonitor, NULL, 2048, 5, 5);
    if(controllerContext.devMonitor == RT_NULL){
        rt_kprintf("rt_thread_create failed controllerContext.devMonitor...\n");
    }else{
        rt_thread_startup(controllerContext.devMonitor);
    }
    controllerContext.usbMonitor  = rt_thread_create("usbMonitor", rtThreadUsbMonitor, NULL, 2048, 5, 10);
    if(controllerContext.usbMonitor == RT_NULL){
        rt_kprintf("rt_thread_create failed controllerContext.usbMonitor...\n");
    }else{
        rt_thread_startup(controllerContext.usbMonitor);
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
        controllerContext.devStatus.stSensorStatus[idx].ppm = 0xFF;
        controllerContext.devStatus.stSensorStatus[idx].temp = 0xFF;
        controllerContext.devStatus.stSensorStatus[idx].smoke = 0xFF;
        if((devCarriageNumB==controllerContext.devStatus.carriageNum) && (idx==0x0A || idx==0x0B)){  //B车没有11、12号传感器
            controllerContext.devStatus.stSensorStatus[idx].status.noResponse = RESET;
        }else{
            controllerContext.devStatus.stSensorStatus[idx].status.noResponse = SET;
        }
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
        memKey = memoryKeyEncode(controllerContext.devStatus.feGasCylinder,GAS_CYLINDER_SUM*sizeof(feGasCylinder_t));
        if(memKey != controllerContext.devStatus.keyGasCylinder){
            controllerContext.devStatus.keyGasCylinder = memKey;
            feGasCylinderStatus();
            feSensorStatus(SET);
        }else{
            //stSensorStatus status change
            memKey = memoryKeyEncode(controllerContext.devStatus.stSensorStatus,13*sizeof(stEvent_t));
            if(memKey != controllerContext.devStatus.keySensorStatus){
                controllerContext.devStatus.keySensorStatus = memKey;
                feSensorStatus(RESET);
            }
        }
        
        feValveExecute();
        //rt_kprintf("[button:0x%02x,Fault:0x%02x]\r\n",controllerContext.devStatus.feCarriageSel,controllerContext.devStatus.feFaultCode);
    }
}

static void _dataSend(void){
    dataSend_t dataSend ={0,};
    static uint8_t usLifeSn = 0x00;
    uint8_t idx = 0;
    uint8_t dataTmp = 0x00;
    uint32_t times = rt_tick_get_millisecond();
    
    dataSend.usLifeSn = usLifeSn++%256;
    for(idx=0; idx<12; idx++){
        int8_t temp = controllerContext.devStatus.stSensorStatus[idx].temp;
        dataSend.sensorTemp[idx] = temp;
        dataSend.sensorSmoke[idx] = controllerContext.devStatus.stSensorStatus[idx].smoke;
    }
    
    // 显示：“灭火紧急按钮动作”
    
//    TP(controllerContext.devStatus.feEmergencyButton, &controllerContext.devStatus.aux.tp[0], times, 1);
//    if(controllerContext.devStatus.feEmergencyButton && !once){
//        dataSend.usCabFireSwSt = feCarriageSelAll;
//        once = 1;
//    }
//    else dataSend.usCabFireSwSt = feCarriageSelNone;
    // 显示：“灭火启动”
    static uint8_t send = 0;
    send = (send+1)%2;
    TP(controllerContext.devStatus.feAction, &controllerContext.devStatus.aux.tp[1], times, 30000);
    if(1==send)
        dataSend.structData.xCarIsoAeraSwSt = controllerContext.devStatus.feAction;
    else dataSend.structData.xCarIsoAeraSwSt = 0;
    //确定指示灯
    dataSend.structData.xPutOutFireAct = 0x00!=(controllerContext.devStatus.sureLed[0] |controllerContext.devStatus.sureLed[1]);
    dataSend.structData.xFCUModeAuto = controllerContext.devStatus.feMode;
    
    // 显示：“灭火确认按钮动作”
//    TP(controllerContext.devStatus.sureAct[0], &controllerContext.devStatus.aux.tp[2], times, 4);
//    uint8_t act1 = controllerContext.devStatus.sureAct[0] && 0==controllerContext.devStatus.arrAction[0] &&
//                                    controllerContext.devStatus.aux.tp[2].Q;
//    
//    TP(controllerContext.devStatus.sureAct[1], &controllerContext.devStatus.aux.tp[3], times, 4);
//    uint8_t act2 = controllerContext.devStatus.sureAct[1] && 0==controllerContext.devStatus.arrAction[1] &&
//                                    controllerContext.devStatus.aux.tp[3].Q;
//    dataSend.structData.xSureBtnSt = act1!=0 || act2!=0;
    
    dataTmp = controllerContext.devStatus.sensorMask%0x100;
    dataSend.sensorLMask = *(sensorsLBit_t *)&dataTmp;
    dataTmp = controllerContext.devStatus.sensorMask/0x100;
    dataSend.sensorHMask = *(sensorsHBit_t *)&dataTmp;
        
    dataSend.fireStatus.xConv1OutFireAct = controllerContext.devStatus.feGasCylinder[0].valveStatus;
    dataSend.fireStatus.xConv2OutFireAct = controllerContext.devStatus.feGasCylinder[1].valveStatus;
        
    dataSend.fireStatus.xConv1BottlePrsOk = (controllerContext.devStatus.feGasCylinder[0].pressure+1)%2;
    dataSend.fireStatus.xConv2BottlePrsOk = (controllerContext.devStatus.feGasCylinder[1].pressure+1)%2;
        
    dataSend.feExecuteReason = controllerContext.devStatus.feExecuteReason;
    
    dataSend.alarmLSensor.bit0CabSensor = controllerContext.devStatus.stSensorStatus[0].status.giveAlarm;
    dataSend.alarmLSensor.bit1LFSensor = controllerContext.devStatus.stSensorStatus[1].status.giveAlarm;
    dataSend.alarmLSensor.bit2RFSensor = controllerContext.devStatus.stSensorStatus[2].status.giveAlarm;
    dataSend.alarmLSensor.bit3LBSensor = controllerContext.devStatus.stSensorStatus[3].status.giveAlarm;
    dataSend.alarmLSensor.bit4RBSensorI = controllerContext.devStatus.stSensorStatus[4].status.giveAlarm;
    dataSend.alarmLSensor.bit5Conv1Senor1 = controllerContext.devStatus.stSensorStatus[5].status.giveAlarm;
    dataSend.alarmLSensor.bit6Conv1Senor2 = controllerContext.devStatus.stSensorStatus[6].status.giveAlarm;
    dataSend.alarmLSensor.bit7Conv2Senor1 = controllerContext.devStatus.stSensorStatus[7].status.giveAlarm;
    dataSend.alarmHSensor.bit8Conv2Senor2 = controllerContext.devStatus.stSensorStatus[8].status.giveAlarm;
    dataSend.alarmHSensor.bit9LowVoltSensor = controllerContext.devStatus.stSensorStatus[9].status.giveAlarm;
    dataSend.alarmHSensor.bit10BMSSensor1 = controllerContext.devStatus.stSensorStatus[10].status.giveAlarm;
    dataSend.alarmHSensor.bit11BMSSensor2 = controllerContext.devStatus.stSensorStatus[11].status.giveAlarm;
    dataSend.alarmHSensor.bit12TempCableSensor = controllerContext.devStatus.stSensorStatus[12].status.giveAlarm;
    if(first<255){
        first++;
        rt_memset(&dataSend.faultLSensor,0,sizeof(dataSend.faultLSensor));
        rt_memset(&dataSend.faultHSensor,0,sizeof(dataSend.faultHSensor));
    }
    else {
        dataSend.faultLSensor.bit0CabSensor = controllerContext.devStatus.stSensorStatus[0].status.noResponse;
        dataSend.faultLSensor.bit1LFSensor = controllerContext.devStatus.stSensorStatus[1].status.noResponse;
        dataSend.faultLSensor.bit2RFSensor = controllerContext.devStatus.stSensorStatus[2].status.noResponse;
        dataSend.faultLSensor.bit3LBSensor = controllerContext.devStatus.stSensorStatus[3].status.noResponse;
        dataSend.faultLSensor.bit4RBSensorI = 0;
        dataSend.faultLSensor.bit5Conv1Senor1 = controllerContext.devStatus.stSensorStatus[5].status.noResponse;
        dataSend.faultLSensor.bit6Conv1Senor2 = controllerContext.devStatus.stSensorStatus[6].status.noResponse;
        dataSend.faultLSensor.bit7Conv2Senor1 = controllerContext.devStatus.stSensorStatus[7].status.noResponse;
        dataSend.faultHSensor.bit8Conv2Senor2 = controllerContext.devStatus.stSensorStatus[8].status.noResponse;
        dataSend.faultHSensor.bit9LowVoltSensor = 0;
        dataSend.faultHSensor.bit10BMSSensor1 = 0;
        dataSend.faultHSensor.bit11BMSSensor2 = 0;
        dataSend.faultHSensor.bit12TempCableSensor = controllerContext.devStatus.stSensorStatus[12].status.noResponse;
    }    
    dataSend.faultDevice.fireConverter1 = controllerContext.devStatus.feGasCylinder[0].executeResult/0x04;
    dataSend.faultDevice.fireConverter2 = controllerContext.devStatus.feGasCylinder[1].executeResult/0x04;
        
    dataSend.faultDevice.valveConverter1 = (0x03 == controllerContext.devStatus.feGasCylinder[0].executeResult) ? 1:0;
    dataSend.faultDevice.valveConverter2 = (0x03 == controllerContext.devStatus.feGasCylinder[1].executeResult) ? 1:0;
    
    dataSend.actingTime[1] = controllerContext.devStatus.actingTime[0];
    dataSend.actingTime[0] = controllerContext.devStatus.actingTime[1];
    
    
    dataSend.softVer = (SOFT_VER>>8) + 0x0100*(SOFT_VER & 0x0FF);
    devTrdpSend(controllerContext.devStatus.carriageNum,0,&dataSend,sizeof(dataSend));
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
    if(controllerContext.devStatus.multicastRcvTime < times){
        multicastTimesDeta = times-controllerContext.devStatus.multicastRcvTime;
    }
    //RESET!=devETHGet()->rcvError || RESET!=devETHGet()->sendError || 
    if(10000 < multicastTimesDeta){
        controllerContext.devStatus.multicastRcvError = SET;
        controllerContext.devStatus.multicastSendError = SET;
        if(RESET == trdpError){
            devLedConf(dataLed,0,1000);
            trdpError = SET;
        }
    }else{
        controllerContext.devStatus.multicastRcvError = RESET;
        controllerContext.devStatus.multicastSendError = RESET;
        if(RESET != trdpError){
            devLedConf(dataLed,50,950);
            trdpError = RESET;
        }
    }
    
    /*set error led 故障灯*/
    if(feError != controllerContext.devStatus.feFaultCode){
        feError = controllerContext.devStatus.feFaultCode;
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
        if(RESET != controllerContext.devStatus.stSensorStatus[idx].status.giveAlarm){
            if(controllerContext.devStatus.giveAlarm == RESET){
                controllerContext.devStatus.giveAlarm = SET;
                devLedConf(fireLed,1000,0);
                rt_memset(writeBuf,0,sizeof(writeBuf));
                sprintf(writeBuf,"giveAlarm start, sensor address:0x%02x",idx);
                devControllerLog(writeBuf);
            }
        }
    }
    
    /*set Fire extinguishing led 灭火灯*/
    for(idx=0; idx<GAS_CYLINDER_SUM; idx++){
        if(RESET != controllerContext.devStatus.feGasCylinder[idx].valveAction){
            if(RESET == controllerContext.devStatus.feAction){
                controllerContext.devStatus.feAction = SET;
            }
            if(0==controllerContext.devStatus.arrAction[idx]) controllerContext.devStatus.arrAction[idx] = 1;
        }
    }
    
    //clear status
    if(RESET != controllerContext.devStatus.sysResetButton){
        controllerContext.devStatus.sysResetButton = RESET;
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
        FlagStatus sensorAStatus = (0x00==controllerContext.devStatus.stSensorStatus[sensorList[chn][0]].status.giveAlarm ? RESET:SET);
        FlagStatus sensorBStatus = (0x00==controllerContext.devStatus.stSensorStatus[sensorList[chn][1]].status.giveAlarm ? RESET:SET);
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
        if(RESET!=controllerContext.devStatus.feEmergencyButton){
            controllerContext.devStatus.feEmergencyButton = RESET;
            controllerContext.devStatus.feExecuteReason = 0x01;
            devLedConf(actLed,1000,0);
            controllerContext.devStatus.alarmBuzzer = 1;
            feGasCylinderExecute(0,times,times+30000);
            feGasCylinderExecute(1,times,times+30000);
            devControllerLog("feEmergencyButton SET\r\n");
        }

       /* 上位机网络命令触发 */
        else if(controllerContext.devStatus.feMasterCmd[idx]!=RESET)
        {
            /*fe action every GasCylinder*/
            
            //action command from master/other
            controllerContext.devStatus.feMasterCmd[idx]=RESET;
            devLedConf(actLed,1000,0);
            controllerContext.devStatus.alarmBuzzer = 1;
            feGasCylinderExecute(idx,times,times+30000);
            controllerContext.devStatus.feExecuteReason = 0x08;
        }
        
        /* 传感器触发 */
        else if(RESET!=feGasCylinerSensorGiveAlarm(idx)) //满足一组传感器报警条件
        {
                if(!controllerContext.devStatus.lastLed[idx]){
                    controllerContext.devStatus.lastLed[idx] = 1;
                    controllerContext.devStatus.sureLed[idx] = 1;
                }
                if(controllerContext.devStatus.feMode == feModeAuto) //自动模式
                {
                    uint32_t readySeconds = controllerContext.devStatus.feGasCylinder[idx].readySeconds;
                    if((RESET != controllerContext.devStatus.feCancel[idx]) || (RESET != controllerContext.devStatus.sysCancelButton)){
                        //cancel
                        devLedConf(actLed,0,1000);
                        controllerContext.devStatus.alarmBuzzer = 0;
                        controllerContext.devStatus.feGasCylinder[idx].valveAction = RESET;
                        controllerContext.devStatus.sureLed[idx] = 0;
                        rt_kprintf("action cancel gasCylinder:%u\r\n",idx);
                    }else if((0x00 == readySeconds) /*&& (silenceSecodes+30000)< times*/){
                        //准备启动，灭火指示灯闪烁
                        controllerContext.devStatus.feGasCylinder[idx].readySeconds = times;
                        devLedConf(actLed,500,500);
                        controllerContext.devStatus.alarmBuzzer = 1;
                        rt_kprintf("trig gasCylinder:%u\r\n",idx);
                    }else if(((readySeconds+30000) < times) || (RESET != controllerContext.devStatus.sysSureButton)){//&& (readySeconds+30000+2000) > times
                        if(controllerContext.devStatus.feGasCylinder[idx].executeTrig == RESET){
                            feGasCylinderExecute(idx,times,times+30000);
                            devLedConf(actLed,1000,0);
                            controllerContext.devStatus.sureLed[idx] = 0;
                            controllerContext.devStatus.alarmBuzzer = 1;
                            if((RESET != controllerContext.devStatus.sysSureButton)) controllerContext.devStatus.sureAct[idx] = 1;
                            controllerContext.devStatus.feExecuteReason = 0x10;
                        }
                    }
                    
                    if(0x00 == readySeconds) timeout = 30;
                    if(readySeconds + 30000 - times>0 && controllerContext.devStatus.sureLed[idx]){
                        uint32_t tmp = ((readySeconds + 30000 - times)/1000)%256;
                        timeout = *(uint8_t *)&tmp;
                    }
                    else{
                        timeout = 0;
                    }
                    
                    controllerContext.devStatus.actingTime[idx] = timeout;
                }
                else if(controllerContext.devStatus.feMode == feModeManual) //手动模式
                {
                    if(RESET != controllerContext.devStatus.sysSureButton)//手动模式下按下确认按钮，执行灭火
                    {
                           if(controllerContext.devStatus.feGasCylinder[idx].executeTrig == RESET)
                           {
                            feGasCylinderExecute(idx,times,times+30000);
                            devLedConf(actLed,1000,0);
                            controllerContext.devStatus.sureLed[idx] = 0;
                            controllerContext.devStatus.alarmBuzzer = 1;
                            controllerContext.devStatus.feExecuteReason = 0x10;
                            controllerContext.devStatus.sureAct[idx] = 1;
                           }
                    }
//                    else if(RESET != controllerContext.devStatus.sysCancelButton)
//                    {
//                        devLedConf(fireLed,0,1000);
//                        controllerContext.devStatus.sureLed[idx] = 0;
//                        controllerContext.devStatus.alarmBuzzer = 0;
//                        feStatusCls();
//                    }
                }
            }else {
            //none Alarm ,RESET ==giveAlarm
              }
            
        static uint8_t giveAlarm = 0;
        if(controllerContext.devStatus.giveAlarm && !giveAlarm) controllerContext.devStatus.alarmBuzzer = 1;
        giveAlarm = controllerContext.devStatus.giveAlarm;
        uint8_t mask = (controllerContext.devStatus.sensorMask>>13)&&0x01?1:0;
        uint8_t alarm = controllerContext.devStatus.alarmBuzzer && !mask;
        if(alarm) devRelaySet(ioRelay03,SET);
        else devRelaySet(ioRelay03,RESET);
              
        //set valve to reset if times > offtimes (30000ms)
        if(0x00<controllerContext.devStatus.feGasCylinder[idx].trigSeconds 
        && controllerContext.devStatus.feGasCylinder[idx].offSeconds<times 
        && controllerContext.devStatus.feGasCylinder[idx].trigSeconds<controllerContext.devStatus.feGasCylinder[idx].offSeconds){
            controllerContext.devStatus.feGasCylinder[idx].valveAction = RESET; //关闭电磁阀，取消气瓶释放
        }

        //valve execute 
        if(controllerContext.devStatus.feGasCylinder[idx].valveAction != controllerContext.devStatus.feGasCylinder[idx].valveRelay){
            controllerContext.devStatus.feGasCylinder[idx].valveRelay = controllerContext.devStatus.feGasCylinder[idx].valveAction;
            devRelaySet(chnList[idx],controllerContext.devStatus.feGasCylinder[idx].valveAction);
        }
                
        //check execute result
        if(RESET!=controllerContext.devStatus.feGasCylinder[idx].valveRelay){
            if(controllerContext.devStatus.feGasCylinder[idx].pressureFeedbackSec < times){
                if(RESET!=controllerContext.devStatus.feGasCylinder[idx].valveStatus){
                    if(RESET!=controllerContext.devStatus.feGasCylinder[idx].pressure){
                        //execute successful
                        controllerContext.devStatus.feGasCylinder[idx].executeResult = 0x02;
                    }else{
                        //execute error
                        controllerContext.devStatus.feGasCylinder[idx].executeResult = 0x04;
                    }
                }else{
                    //execute fail
                    controllerContext.devStatus.feGasCylinder[idx].executeResult = 0x03;//fail
                }
            }else if(controllerContext.devStatus.feGasCylinder[idx].valveFeedbackSec < times){
                //execute fail
                if(RESET==controllerContext.devStatus.feGasCylinder[idx].valveStatus){
                    controllerContext.devStatus.feGasCylinder[idx].executeResult = 0x03;
                }
            }else{
                // executing
                controllerContext.devStatus.feGasCylinder[idx].executeResult = 0x01;
            }
        }
    }
}


static void feGasCylinderExecute(uint8_t chn,uint32_t start,uint32_t end){
    uint8_t idx=0;
    
    if(chn < 4){
        idx = chn;
        controllerContext.devStatus.feGasCylinder[idx].trigSeconds = start;
        controllerContext.devStatus.feGasCylinder[idx].offSeconds = end;
        controllerContext.devStatus.feGasCylinder[idx].valveFeedbackSec = start+300;
        controllerContext.devStatus.feGasCylinder[idx].pressureFeedbackSec = start+10000;
        controllerContext.devStatus.feGasCylinder[idx].valveAction = SET;
        controllerContext.devStatus.feGasCylinder[idx].executeTrig = SET;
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
            controllerContext.devStatus.feEmergencyButton = SET;
        }
    }
    
    /*read sysResetButton*/
    if(RESET == sysResetButtonRead()){
        sysResetButtonCount = 0;
    }else{
        if(sysResetButtonCount < 50){
            sysResetButtonCount++;
        }else{
            controllerContext.devStatus.sysResetButton = SET;
        }
    }
    
    /*read sureKeyButton*/
    if(RESET == sureKeyRead()){
        sysSureKeyCount = 0;
    }else{
        if(sysSureKeyCount < 50){
            sysSureKeyCount++;
        }else{
            controllerContext.devStatus.sysSureButton = SET;
        }
    }
    
    /*read cancelKeyButton*/
    if(controllerContext.devStatus.feMode == feModeManual)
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
            controllerContext.devStatus.sysCancelButton = SET;
        }
    }
    
    /*read read gas pressures/valve status*/
    for(idx=0; idx<GAS_CYLINDER_SUM; idx++){
        controllerContext.devStatus.feGasCylinder[idx].pressure = feGasCylinderPressureRead(idx);
        controllerContext.devStatus.feGasCylinder[idx].valveStatus = feGasCylinderRelayRead(idx);
    }
}

static void rtThreadUsbMonitor(void *parameter){
    rt_thread_mdelay(5000);
    
    while(1){
        struct statfs buf;

        if(0x00 == statfs("/", &buf)){
            char fileName[32];
            static rt_uint32_t idx = 0;
            
            devLedConf(usbLed,100,100);
            rt_memset(fileName,0,sizeof(fileName));
            rt_snprintf(fileName,sizeof(fileName),"/%s.txt",devContextGet()->code);
            
            if(0x00 == fileOpen(fileName)){
                //rt_uint32_t count = 0;
                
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
            controllerContext.devStatus.stSearch = *pStSearch;
        }
    }else{
        if(0x02 == pStEvent->type){
            if(0x00<pStEvent->addr1 && 12>=pStEvent->addr1){
                uint8_t posi = pStEvent->addr1-1;
                uint8_t posiShieldList[2] = {0x0A,0x0B};
                
                if(devCarriageNumA==controllerContext.devStatus.carriageNum || (posi!=posiShieldList[0] && posi!=posiShieldList[1])){
                    controllerContext.devStatus.stSensorStatus[posi] = *pStEvent;
                }
            }else{
                rt_kprintf("sensor address error\r\n");
            }
        }else if(0xC2 == pStEvent->type){
            if(0x01 == pStEvent->addr1){
                uint8_t posi = 12;
                controllerContext.devStatus.stSensorStatus[posi] = *pStEvent;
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

static void eNetMulticastRcvPrint(void* pData,uint16_t len){
    if(len > 0){
        uint16_t idx = 0;
        uint8_t* pTmp = (uint8_t *)pData;
        
        rt_kprintf("Multicast receive:\r\n");
        for(idx=0; idx<len; idx++){
            rt_kprintf(" %02X",*(pTmp+idx));
        }
        rt_kprintf("\r\n");
    }
}

static void eNetMulticastRcvHandler(void* buff,uint16_t len){
    dataRcv_t *pRcv = (dataRcv_t *)buff;
    uint8_t	sur_cancel_KetSta = feCarriageSelRead();
    //data from train controller
    if(0x01==0x01){
        static struct{
            uint8_t feActionAll :1;
            uint8_t feCancel    :1;
            uint8_t feReset     :1;
            uint8_t feAutoMode  :1;
            uint8_t feManualMode:1;
            uint8_t res         :3;
        }ccuCmdBak;
        static struct{
            uint8_t actionConverter1    :1;
            uint8_t actionConverter2    :1;
            uint8_t actionElectical     :1;
            uint8_t actionBattery       :1;
            uint8_t res                 :4;
        }feActionBak;
        uint32_t keyTemp = 0;
        uint16_t dataTmp = 0;
        
        //feDatetimeUpdate((uint8_t *)&(pRcv->datetime),6);
        
        eNetMulticastRcvPrint(buff,len);
        
        if(ccuCmdBak.feAutoMode!=pRcv->ccuCmd.feAutoMode){
            if(0x00==ccuCmdBak.feAutoMode && 0x00!=pRcv->ccuCmd.feAutoMode){
                controllerContext.devStatus.feMode = feModeAuto;
                devControllerLog("feMode change\r\n");
            }
            ccuCmdBak.feAutoMode = pRcv->ccuCmd.feAutoMode;
        }
        
        if(ccuCmdBak.feManualMode!=pRcv->ccuCmd.feManualMode){
            if(0x00==ccuCmdBak.feManualMode && 0x00!=pRcv->ccuCmd.feManualMode){
                controllerContext.devStatus.feMode = feModeManual;
                devControllerLog("feMode change\r\n");
            }
            ccuCmdBak.feManualMode = pRcv->ccuCmd.feManualMode;
        }
        
        if(ccuCmdBak.feReset!=pRcv->ccuCmd.feReset){
            if(0x00==ccuCmdBak.feReset && 0x00!=pRcv->ccuCmd.feReset){
                controllerContext.devStatus.sysResetButton = SET;
                devControllerLog("system reset from master\r\n");
            }
            ccuCmdBak.feReset = pRcv->ccuCmd.feReset;
        }
        
        if(feActionBak.actionConverter1!=pRcv->feAction.actionConverter1){
            if(0x00==feActionBak.actionConverter1 && 0x00!=pRcv->feAction.actionConverter1){
                controllerContext.devStatus.feMasterCmd[0] = SET;
            }
            feActionBak.actionConverter1 = pRcv->feAction.actionConverter1;
        }
        if(feActionBak.actionConverter2!=pRcv->feAction.actionConverter2){
            if(0x00==feActionBak.actionConverter2 && 0x00!=pRcv->feAction.actionConverter2){
                controllerContext.devStatus.feMasterCmd[1] = SET;
            }
            feActionBak.actionConverter2 = pRcv->feAction.actionConverter2;
        }
        if(feActionBak.actionElectical!=pRcv->feAction.actionElectical){
            if(0x00==feActionBak.actionElectical && 0x00!=pRcv->feAction.actionElectical){
                controllerContext.devStatus.feMasterCmd[2] = SET;
            }
            feActionBak.actionElectical = pRcv->feAction.actionElectical;
        }
        if(feActionBak.actionBattery!=pRcv->feAction.actionBattery){
            if(0x00==feActionBak.actionBattery && 0x00!=pRcv->feAction.actionBattery){
                controllerContext.devStatus.feMasterCmd[3] = SET;
            }
            feActionBak.actionBattery = pRcv->feAction.actionBattery;
        }
        
        if(ccuCmdBak.feActionAll!=pRcv->ccuCmd.feActionAll){
            if(0x00==ccuCmdBak.feActionAll && 0x00!=pRcv->ccuCmd.feActionAll){
                controllerContext.devStatus.feMasterCmd[0] = SET;
                controllerContext.devStatus.feMasterCmd[1] = SET;
                controllerContext.devStatus.feMasterCmd[2] = SET;
                controllerContext.devStatus.feMasterCmd[3] = SET;
            }
            ccuCmdBak.feActionAll = pRcv->ccuCmd.feActionAll;
        }
        
        if(ccuCmdBak.feCancel!=pRcv->ccuCmd.feCancel){
            if(0x00==ccuCmdBak.feCancel && 0x00!=pRcv->ccuCmd.feCancel){
                controllerContext.devStatus.feCancel[0] = SET;
                controllerContext.devStatus.feCancel[1] = SET;
                controllerContext.devStatus.feCancel[2] = SET;
                controllerContext.devStatus.feCancel[3] = SET;
            }
            ccuCmdBak.feCancel = pRcv->ccuCmd.feCancel;
        }
        
//        switch (sur_cancel_KetSta){
//					case 0:
//								break;
//					case 1:
//                controllerContext.devStatus.feMasterCmd[0] = SET;
//								/*2024.09.28去掉气瓶2
//                controllerContext.devStatus.feMasterCmd[1] = SET;
//								*/
//                controllerContext.devStatus.feMasterCmd[2] = SET;
//								/*2024.09.28去掉气瓶4
//                controllerContext.devStatus.feMasterCmd[3] = SET;
//								*/
//								ccuCmdBak.feActionAll = pRcv->ccuCmd.feActionAll;
//								break;
//					case 2:
//                controllerContext.devStatus.feCancel[0] = SET;
//								/*2024.09.28去掉气瓶2
//                controllerContext.devStatus.feCancel[1] = SET;
//								*/
//                controllerContext.devStatus.feCancel[2] = SET;
//								/*2024.09.28去掉气瓶4
//                controllerContext.devStatus.feCancel[3] = SET;
//								*/
//								ccuCmdBak.feCancel = pRcv->ccuCmd.feCancel;
//								break;
//					case 3:
//								break;
//        }
        
        //master cmd start/cancel
        keyTemp = memoryKeyEncode((uint8_t*)(controllerContext.devStatus.feMasterCmd),8);
        if(keyTemp != controllerContext.devStatus.keyTrainCtrl){
            controllerContext.devStatus.keyTrainCtrl = keyTemp;
            feMasterCtrlStatus();
        }
        
        /* 上位机屏蔽传感器 数据接收处理
        */
        *(uint8_t *)&dataTmp = *(uint8_t *)&(pRcv->sensorLMask);
        *(1 + (uint8_t *)&dataTmp) = *(uint8_t *)&(pRcv->sensorHMask);
        
        controllerContext.devStatus.sensorMask = __devSsensorMask(controllerContext.devStatus.sensorMask,dataTmp);
        devSensorMask(controllerContext.devStatus.sensorMask);
        controllerContext.devStatus.multicastRcvTime = rt_tick_get_millisecond();
    }
}

static bool timeNeedUpdate(struct tm timeCur,struct tm timeUpdate){
    bool ret = false;
    
    if(timeUpdate.tm_year>2023 && timeUpdate.tm_year<2100
    && timeUpdate.tm_mon>0x00 && timeUpdate.tm_mon<=12
    && timeUpdate.tm_mday>0x00 && timeUpdate.tm_mday<=31
    && timeUpdate.tm_hour<24 && timeUpdate.tm_min<60 && timeUpdate.tm_sec<60){
        if(timeCur.tm_yday!=timeUpdate.tm_yday || timeCur.tm_year!=timeUpdate.tm_year || timeCur.tm_hour!=timeUpdate.tm_hour || timeCur.tm_min!=timeUpdate.tm_min){
            ret = true;
        }
        if((timeUpdate.tm_sec+5)<timeCur.tm_sec || (timeCur.tm_sec+5)<timeUpdate.tm_sec){
            ret = true;
        }
    }
    
    return ret;
}

static void feDatetimeUpdate(uint8_t* datetime,uint8_t len){
    time_t secondsMine = 0;
    static rt_uint32_t update10Seconds = 0;
    struct tm timeUpdate;
    
    secondsMine = time(NULL);

    rt_memset(&timeUpdate,0,sizeof(timeUpdate));
    timeUpdate.tm_year = 2000+datetime[0];
    timeUpdate.tm_mon = datetime[1];
    timeUpdate.tm_mday = datetime[2];
    timeUpdate.tm_hour = datetime[3];
    timeUpdate.tm_min = datetime[4];
    timeUpdate.tm_sec = datetime[5];
    
    if(false != timeNeedUpdate(*localtime(&secondsMine),timeUpdate)){
        rt_uint32_t cur10Senconds = rt_tick_get_millisecond()/1000/10;
        if(update10Seconds != cur10Senconds){
            update10Seconds = cur10Senconds;
            devRTCInit(timeUpdate.tm_year,timeUpdate.tm_mon,timeUpdate.tm_mday,timeUpdate.tm_hour,timeUpdate.tm_min,timeUpdate.tm_sec);
            rt_kprintf("[config time from master %u:%02u:%02u %02u:%02u:%02u]\r\n",
                timeUpdate.tm_year,timeUpdate.tm_mon,timeUpdate.tm_mday,timeUpdate.tm_hour,timeUpdate.tm_min,timeUpdate.tm_sec);
        }
    }
}

static void feFaultEncode(void){
    uint8_t idx = 0;
    
    uint8_t sensorSum = 13;
    uint8_t fault = controllerContext.devStatus.feFaultCode;
    
    if(devCarriageNumA==controllerContext.devStatus.carriageNum){ //哈车是8+1个传感器
        sensorSum = 13;
    }else{
        sensorSum = 10;
    }
    
    if(RESET != controllerContext.devStatus.stSearch.end){
        fault &= ~(0x01<<1);
        if(controllerContext.devStatus.stSearch.loop1SensorSum<sensorSum || 0x01>controllerContext.devStatus.stSearch.loop1ModuleSum){
            //fault |= (0x01<<1);
        }
        
        for(idx=0; idx<sensorSum; idx++){
            if (idx==4 || idx==9 || idx==10 || idx==11)
                continue;
            if(RESET != controllerContext.devStatus.stSensorStatus[idx].status.noResponse){
                fault |= (0x01<<1);
                break;
            }
        }
    }
    
    fault &= ~(0x01<<3);
    for(idx=0; idx<2; idx++){
        if(RESET != controllerContext.devStatus.feGasCylinder[idx].pressure){
            fault |= (0x01<<3);
            break;
        }
    }
    fault &= ~(0x01<<4);
    for(idx=0; idx<2; idx++){
        if(controllerContext.devStatus.feGasCylinder[idx].valveRelay != controllerContext.devStatus.feGasCylinder[idx].valveStatus){
            fault |= (0x01<<4);
            break;
        }
    }
    
    controllerContext.devStatus.feFaultCode = fault;
}

static void feStatusCls(void){
    uint8_t idx = 0;
    first = 0;
    once = 0;
    devSensorResearch();
    for(idx=0; idx<2; idx++){
        controllerContext.devStatus.lastLed[idx] = 0;
        controllerContext.devStatus.sureLed[idx] = 0;
        controllerContext.devStatus.sureAct[idx] = 0;
        controllerContext.devStatus.arrAction[idx] = 0;
    }
    
    controllerContext.devStatus.feEmergencyButton = RESET;
    controllerContext.devStatus.feAction = RESET;
    controllerContext.devStatus.feFaultCode = 0x00;
    controllerContext.devStatus.feSiren = RESET;
    controllerContext.devStatus.feWarningLight = RESET;
    controllerContext.devStatus.giveAlarm = RESET;
    controllerContext.devStatus.sysCancelButton = RESET;
    controllerContext.devStatus.sysSureButton = RESET ;
    controllerContext.devStatus.alarmBuzzer = 0;
    for(idx=0; idx<5; idx++){
        controllerContext.devStatus.feMasterCmd[idx] = RESET;
    }
    for(idx=0; idx<4; idx++){
        rt_memset(&(controllerContext.devStatus.feGasCylinder[idx]),0,sizeof(feGasCylinder_t));
        controllerContext.devStatus.feCancel[idx] = RESET;
        devRelaySet(idx,RESET);
    }
    for(idx=0; idx<9; idx++){
        *(uint8_t*)&(controllerContext.devStatus.stSensorStatus[idx].status) = 0x00;
        controllerContext.devStatus.stSensorStatus[idx].ppm = 0xFF;
        controllerContext.devStatus.stSensorStatus[idx].smoke = 0xFF;
        controllerContext.devStatus.stSensorStatus[idx].temp = 0xFF;
        if((devCarriageNumB==controllerContext.devStatus.carriageNum) && (idx==0x0A || idx==0x0B)){
            controllerContext.devStatus.stSensorStatus[idx].status.noResponse = RESET;
        }else{
            controllerContext.devStatus.stSensorStatus[idx].status.noResponse = SET;
        }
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
        
        snprintf(log,size,"gasCylinder Status:\r\n[%X: %X %X %X]\r\n[%X: %X %X %X]\r\n[%X: %X %X %X]\r\n[%X: %X %X %X]\r\n[%X %X %X %X]\r\n[%X %X %X %X]\r\n",
        0,controllerContext.devStatus.feGasCylinder[0].valveRelay,controllerContext.devStatus.feGasCylinder[0].valveStatus,controllerContext.devStatus.feGasCylinder[0].pressure,
        1,controllerContext.devStatus.feGasCylinder[1].valveRelay,controllerContext.devStatus.feGasCylinder[1].valveStatus,controllerContext.devStatus.feGasCylinder[1].pressure,
        2,controllerContext.devStatus.feGasCylinder[2].valveRelay,controllerContext.devStatus.feGasCylinder[2].valveStatus,controllerContext.devStatus.feGasCylinder[2].pressure,
        3,controllerContext.devStatus.feGasCylinder[3].valveRelay,controllerContext.devStatus.feGasCylinder[3].valveStatus,controllerContext.devStatus.feGasCylinder[3].pressure,
        controllerContext.devStatus.feMode,controllerContext.devStatus.feCarriageSel,controllerContext.devStatus.feOtherCarriageSel,controllerContext.devStatus.feEmergencyButton,
        controllerContext.devStatus.feCancel[0],controllerContext.devStatus.feCancel[1],controllerContext.devStatus.feCancel[2],controllerContext.devStatus.feCancel[3]);
        rt_kprintf("%s",log);
        devControllerLog(log);
        rt_free(log);
    }
}

static void sensorXStatus(uint8_t sensorNum,char* buff){
    uint8_t idx = sensorNum;
    
    sprintf(buff,"[%02X: %02X %02X %02X %02X %02X]\r\n",
            controllerContext.devStatus.stSensorStatus[idx].addr1,
            controllerContext.devStatus.stSensorStatus[idx].type,
            *(uint8_t *)&(controllerContext.devStatus.stSensorStatus[idx].status),
            controllerContext.devStatus.stSensorStatus[idx].temp,
            controllerContext.devStatus.stSensorStatus[idx].smoke,
            controllerContext.devStatus.stSensorStatus[idx].ppm);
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

static void feMasterCtrlStatus(void){
    char* log = NULL;
    uint8_t size = 64;
    
    log = rt_malloc(size);
    if(NULL != log){
        rt_memset(log,0,size);
        snprintf(log,size,"trainCtrlSet:0x%08x\r\nmaster cancel:0x%08x",*(uint32_t *)(controllerContext.devStatus.feMasterCmd),*(uint32_t *)(controllerContext.devStatus.feCancel));
        rt_kprintf("%s",log);
        devControllerLog(log);

        rt_free(log);
    }
}

static uint8_t sensorStatusMap(sensorStatus_t status){
    uint8_t statusRet = 0x00;
    
    if(0x00 != status.mute){
        statusRet = 0xFF;
    }else if(0x00 != status.noResponse){
        statusRet = 0x02;
    }else if(0x00 != status.giveAlarm){
        statusRet = 0x01;
    }else{
        statusRet = 0x00;
    }
    
    return statusRet;
}

rt_int8_t devControllerLog(char* log ){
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
    //strcat(logString,ctime(&now));
    strcat(logString,timeStr);
    strcat(logString,"\r\n");
    //strcat(logString,log);
    memcpy(logString+rt_strlen(logString),log,sizeof(logString) - rt_strlen(logString));
    for(idx=0; idx<8; idx++){
        if(0x00 ==(ret = logListAdd(logString, rt_strlen(logString)))){
            break;
        }
    }
    rt_kprintf("log write try times: %u\r\n",idx);
    
    return ret;
}

uint32_t memoryKeyEncode(void* mem,uint16_t len){
    uint32_t key = 0x00;
    uint16_t idx = 0;
    uint8_t* pKey = (uint8_t *)&key; 
    
    for(idx=0; idx<len; idx++){
        *(pKey + idx%4) += *(idx+(uint8_t *)mem);
    }
    
    return key;
}


