#include <board.h>
#include "devRS485.h"
#include "devModbus.h"
#include "devSensor.h"
#include "devFEController.h"

//st -> smoke + temperature
//bk -> bo kang

#define SENSOR_DEBUG    0x00 // 调试标志，0x00表示关闭调试信息

// Modbus协议帧头结构体
typedef struct{
    uint8_t addr; // 设备地址
    uint8_t cmd;  // 功能码
    uint8_t sub;  // 子命令码
    uint8_t num;  // 数据包编号
}frameHead_t;

// 传感器寄存器映射结构体
typedef struct{
    uint8_t type;        // 传感器类型代码
    uint8_t cfg;         // 配置状态
    // 阈值寄存器区域
    uint8_t valueSmokeEarlyWarning;
    uint8_t valueSmokeGiveAlarm;
    uint8_t valueTempEarlyWarning;
    uint8_t valueTempGiveAlarm;
    uint8_t valueGasEarlyWarning;
    uint8_t valueGasGiveAlarm;
    uint16_t zmx[8];     // 校准参数区
    uint16_t res[4];     // 保留寄存器区
}sensorHoleReg_t;

// 传感器上下文结构体
struct {
    uint8_t bkNum;                   // 当前事件包编号
    bkSensorHandler_f bkSensorHandler; // 事件/搜索回调函数
    stSearch_t stSearch;             // 传感器搜索状态信息
    
    // 预警阈值配置
    uint8_t valueSmokeEarlyWarning; // 烟雾早警阈值 (THD0~THD5)
    uint8_t valueSmokeGiveAlarm;    // 烟雾报警阈值
    uint8_t valueTempEarlyWarning;  // 温度早警阈值
    uint8_t valueTempGiveAlarm;     // 温度报警阈值
    uint8_t valueGasEarlyWarning;   // 气体早警阈值
    uint8_t valueGasGiveAlarm;      // 气体报警阈值
    
    uint16_t sensorExistent;        // 存在传感器位图（bitmask）
    uint16_t sensorMask;            // 传感器屏蔽位图（bitmask）
    FlagStatus needSearch;          // 重新搜索标志位 (SET/RESET)
}devSensorContext;

static void rtThreadSensorMonitor(void *parameter);
static void valueGiveWarningSet(void);
static void sensorSearch(void);

// 初始化传感器模块
void devSensorInit(bkSensorHandler_f bkSensorHandler){
    rt_memset(&devSensorContext,0,sizeof(devSensorContext));// 清空上下文
     // 设置默认阈值
    devSensorContext.valueGasEarlyWarning = 0x00;
    devSensorContext.valueGasGiveAlarm = 0x00;
    devSensorContext.valueSmokeEarlyWarning = 00;
    devSensorContext.valueSmokeGiveAlarm = 00;
    devSensorContext.valueTempEarlyWarning = 115;
    devSensorContext.valueTempGiveAlarm = 115;
    
    devModbusInit();// 初始化Modbus协议栈
    devSensorContext.bkSensorHandler = bkSensorHandler;// 设置事件回调函数
    rt_thread_t sensorMonitor = rt_thread_create("sensorMonitor", rtThreadSensorMonitor, NULL, 2048, 5, 5);
    if(sensorMonitor == RT_NULL){
        rt_kprintf("rt_thread_create failed devSensorContext.sensorMonitor...\n");
    }else{
        rt_thread_startup(sensorMonitor);
    }
}

// 触发传感器重新搜索
void devSensorResearch(void){
    devSensorContext.needSearch = SET;
}

// 设置传感器掩码
void devSensorMask(uint16_t mask){
    devSensorContext.sensorMask = mask;
}

// 调试函数，打印接收到的Modbus数据
static void sensorDebug(void* buff,uint16_t len){
    if(0x00 != SENSOR_DEBUG){
        uint8_t i = 0;
        rt_kprintf("modbusRcv:\r\n[");
        for(i=0; i<len; i++){
            rt_kprintf("%02x ",((uint8_t *)buff)[i]);
        }
        rt_kprintf("]");
    }
}

// 传感器监控线程
static  void rtThreadSensorMonitor(void *parameter){
    const uint16_t buffSize = 512; // 缓冲区大小
    uint8_t* pBuf = NULL;
    
    pBuf = rt_malloc(buffSize); // 动态分配缓冲区
    if (pBuf == NULL) {
        rt_kprintf("rtThreadSensorMonitor malloc fail\r\n");
        while (1) {
            rt_thread_mdelay(10000); // 如果分配失败，进入死循环
        }
    }

    devSensorContext.needSearch = SET; // 设置搜索标志
    while(1){
        uint8_t idx = 0;
        
        // 如果需要搜索传感器
        if(RESET != devSensorContext.needSearch){
            rt_memset(pBuf, 0, buffSize); // 清空缓冲区
            devControllerLog("bokang sensor search start\r\n"); // 记录日志
            devSensorContext.bkNum = 0x01; // 初始化事件包编号
            sensorSearch(); // 搜索传感器
            valueGiveWarningSet(); // 设置警告阈值
            devSensorContext.needSearch = RESET; // 清除搜索标志
            rt_sprintf((char *)pBuf, "bokang sensor search over, sensor:%u,module:%u\r\n", 
                    devSensorContext.stSearch.loop1SensorSum, devSensorContext.stSearch.loop1ModuleSum);
            devControllerLog((char *)pBuf); // 记录日志
            rt_kprintf("%s", (char *)pBuf); // 打印日志
        }
        
        // 遍历所有传感器（8+1个）
        for(idx=0; idx<13; idx++){
            uint16_t retLen = 0;
            uint16_t setBit = 0x01;
            
            // 如果需要重新搜索，跳出循环
            if(RESET != devSensorContext.needSearch){
                break;
            }
            
            // 如果传感器不存在
            if(0x00 == (devSensorContext.sensorExistent & (setBit<<idx))){
                stEvent_t* pEvent = (stEvent_t *)pBuf;
                rt_memset(pBuf,0xFF,buffSize);
                pEvent->addr1 = idx+1;
                pEvent->type = 0x02;
                *((uint8_t *)&((pEvent)->status)) = 0x80;
                devSensorContext.bkSensorHandler(pEvent);
                continue;
            }
            
            // 读取传感器状态
            rt_memset(pBuf,0,buffSize);
            if(12 == idx){
                if(MRTU_OK == stStatusRead(devModbus(0),0x01,0x01,0x11,0x01,pBuf,&retLen)){	
                    //read module 0x01
                    sensorDebug(pBuf,retLen);
                }
            } else if(idx < 4){
                if(MRTU_OK == stStatusRead(devModbus(0),0x01,0x01,0x10,idx+1,pBuf,&retLen)){	
                    //read sensor smoke-temperature 0x01~0x0C
                    sensorDebug(pBuf,retLen);
                }
            }else{
                if(MRTU_OK == stStatusRead(devModbus(0),0x01,0x01,0x12,idx+1,pBuf,&retLen)){	
                    //read sensor smoke-temperature 0x01~0x0C
                    sensorDebug(pBuf,retLen);
                }
            }
            rt_thread_mdelay(1000);
            
            if(RESET != devSensorContext.needSearch){
                rt_thread_mdelay(1000);
                break;
            }
            rt_memset(pBuf,0,buffSize);
            if(MRTU_OK == stEventRead(devModbus(0),0x01,devSensorContext.bkNum,pBuf,&retLen)){	
                //read sensor events
                sensorDebug(pBuf,retLen);
                devSensorContext.bkNum = ((frameHead_t *)pBuf)->num;
                
                if(NULL != devSensorContext.bkSensorHandler){
                    uint8_t i = 0;
                    uint8_t eventSum = ((frameHead_t *)pBuf)->num;
                    stEvent_t* pEvent = (stEvent_t *)(pBuf+4);
                    
                    if(0x33 > eventSum){
                        for(i=0; i<eventSum; i++){
                            uint8_t type = (pEvent + i)->type;
                            uint8_t posi;
                            if(0x02==type) posi = (pEvent + i)->addr1 - 1;
                            else posi = 12 + (pEvent + i)->addr1 - 1;
                            if(posi > 12){
                                //error address
                                continue;
                            }
                            if(RESET != (pEvent + i)->status.noResponse){
                                // 如果传感器无响应，填充无效数据
                                (pEvent + i)->ppm = 0xFF;
                                (pEvent + i)->smoke = 0xFF;
                                (pEvent + i)->temp = 0xFF;
                            }
                            if(type==0x02 && 0x00==(devSensorContext.sensorExistent & (setBit<<posi))){
                                // 如果传感器不存在，标记为无响应
                                *((uint8_t *)&((pEvent + i)->status)) = 0x00;
                                (pEvent + i)->status.noResponse = 1;
                                (pEvent + i)->ppm = 0xFF;//20240422
                                (pEvent + i)->smoke = 0xFF;
                                (pEvent + i)->temp = 0xFF;
                            }else if(0x00!=(devSensorContext.sensorMask & (setBit<<posi))){
                                // 如果传感器被屏蔽，标记为静音
                                *((uint8_t *)&((pEvent + i)->status)) = 0x00;
                                (pEvent + i)->status.mute = 1;
                                (pEvent + i)->ppm = 0xFF;//20240422
                                (pEvent + i)->smoke = 0xFF;
                                (pEvent + i)->temp = 0xFF;
                            }
                            devSensorContext.bkSensorHandler(pEvent + i);
                        }
                    }
                }
            }
            rt_thread_mdelay(1000);
        }
    }
}

// 设置警告阈值
static void valueGiveWarningSet(void){
    uint8_t buf[64];
    uint16_t retLen = 0;
    uint16_t* pHoldReg = (uint16_t *)buf;
    sensorHoleReg_t* pSensorHoleReg = (sensorHoleReg_t *)buf;
    FlagStatus needSet = RESET;
    
    rt_memset(buf,0,sizeof(buf));
    // 进入入回路卡编程模式
    if(MRTU_OK == stSenserCommand(devModbus(0),0x01,0x38,0x00,buf,&retLen)){
        uint8_t idx = 0;
        const uint8_t readRegSize = 4;
        const uint8_t sensorRegSize = 16;
        uint16_t baseAddr;
        sensorDebug(buf,retLen);
        // 读取并更新传感器阈值
        do{
            needSet = RESET;
            for(idx=0; idx<12; ){
                if(idx < 4) baseAddr = 0x0000u;
                else baseAddr = 0x1400u;
                rt_thread_mdelay(300);
                if(MRTU_OK == MODBUS_HOST_ReadMultReg(devModbus(0),HOLD_REG,0x01,(1+idx)*sensorRegSize + baseAddr,readRegSize,pHoldReg)){
                    sensorDebug(buf,2*readRegSize);
                    if(pSensorHoleReg->valueGasEarlyWarning!=devSensorContext.valueGasEarlyWarning || pSensorHoleReg->valueGasGiveAlarm!=devSensorContext.valueGasGiveAlarm
                    || pSensorHoleReg->valueSmokeEarlyWarning!=devSensorContext.valueSmokeEarlyWarning || pSensorHoleReg->valueSmokeGiveAlarm!=devSensorContext.valueSmokeGiveAlarm
                    || pSensorHoleReg->valueTempEarlyWarning!=devSensorContext.valueTempEarlyWarning || pSensorHoleReg->valueTempGiveAlarm!=devSensorContext.valueTempGiveAlarm){
                        needSet = SET;
                        // 更新本地阈值
                        pSensorHoleReg->valueGasEarlyWarning = devSensorContext.valueGasEarlyWarning;
                        pSensorHoleReg->valueGasGiveAlarm = devSensorContext.valueGasGiveAlarm;
                        pSensorHoleReg->valueSmokeEarlyWarning = devSensorContext.valueSmokeEarlyWarning;
                        pSensorHoleReg->valueSmokeGiveAlarm = devSensorContext.valueSmokeGiveAlarm;
                        pSensorHoleReg->valueTempEarlyWarning = devSensorContext.valueTempEarlyWarning;
                        pSensorHoleReg->valueTempGiveAlarm = devSensorContext.valueTempGiveAlarm;
                        rt_thread_mdelay(300);
                        MODBUS_HOST_WriteMultReg(devModbus(0),0x01,(1+idx)*sensorRegSize+baseAddr,readRegSize,pHoldReg);
                    }else{
                        uint16_t setBit = 0x01;
                        if(0x02 == pSensorHoleReg->type){
                            devSensorContext.sensorExistent |=(setBit<<idx);// 标记传感器存在
                        }else{
                            devSensorContext.sensorExistent &= ~(setBit<<idx);// 标记传感器不存在
                        }
                    }
                    
                    idx++;
                }
            }
        }while(needSet != RESET);
        devSensorContext.sensorExistent |=(0x01u<<12);// 标记模块存在
        
         // 退出回路卡编程模式
        if(MRTU_OK == stSenserCommand(devModbus(0),0x01,0x30,0x00,buf,&retLen)){
            sensorDebug(buf,retLen);
        }
    }
}

// 搜索传感器
static void sensorSearch(void){
    uint8_t pBuf[64];
    uint16_t retLen = 0;
    
    // 发送初始化命令
    if(MRTU_OK == stSenserCommand(devModbus(0),0x01,0x00,0x00,pBuf,&retLen)){
        sensorDebug(pBuf,retLen);
    }
    
    // 发送搜索命令
    rt_memset(pBuf,0,sizeof(pBuf));
    if(MRTU_OK == stSenserCommand(devModbus(0),0x01,0x20,0x00,pBuf,&retLen)){
        sensorDebug(pBuf,retLen);
    }
    
    // 读取搜索状态，直到搜索完成
    do{
        rt_thread_mdelay(1000);
        rt_memset(pBuf,0,sizeof(pBuf));
        if(MRTU_OK == stEventRead(devModbus(0),0x01,devSensorContext.bkNum,pBuf,&retLen)){
            sensorDebug(pBuf,retLen);
            devSensorContext.bkNum = ((frameHead_t *)pBuf)->num;// 更新事件包编号
            
            if(NULL != devSensorContext.bkSensorHandler){
                uint8_t eventSum = ((frameHead_t *)pBuf)->num;// 获取事件数量
                stSearch_t* pSearch = (stSearch_t *)(pBuf+3);// 获取搜索结果
                
                if(0xFF == eventSum){
                    devSensorContext.stSearch = *pSearch; // 保存搜索结果
                    devSensorContext.bkSensorHandler(pSearch);// 调用回调函数
                }
            }
        }
    }while(0x00 == devSensorContext.stSearch.end); // 直到搜索完成
    // 发送结束命令
    if(MRTU_OK == stSenserCommand(devModbus(0),0x01,0x00,0x00,pBuf,&retLen)){
        sensorDebug(pBuf,retLen);
    }
}
