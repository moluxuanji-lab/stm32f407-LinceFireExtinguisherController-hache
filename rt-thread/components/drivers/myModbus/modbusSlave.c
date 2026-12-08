/*************************************************************************************************************
 * 文件名:			MODBUS_SLAVE.c
 * 功能:			MODBUS_SLAVE 子机通信处理
 * 作者:			cp1300@139.com
 * 创建时间:		2015-02-01
 * 最后修改时间:	2014-02-01
 * 详细:			MODBUS RTU 子机通信处理
					2017-03-24:底层通信解耦，全部使用回调
					2018-01-27：增加底层读写寄存器回调
*************************************************************************************************************/
#include <stdbool.h>
#include <rtthread.h>
#include <rtservice.h>
#include "modbusRTU.h"
#include "modbusSlave.h"

#if(MODBUS_RTU_SLAVE)	//支持从机
//调试开关
#define MODBUS_SLAVE_DBUG	0
#if MODBUS_SLAVE_DBUG
	#include "system.h"
	#define slave_debug(format,...)	uart_printf(format,##__VA_ARGS__)
#else
	#define slave_debug(format,...)	/\
/
#endif	//MODBUS_SLAVE_DBUG


/*************************************************************************************************************************
* 函数			:	void MODBUS_SLAVE_Init(MODBUS_HANDLE *pHandle, uint8_t SlaveAddr,
						MRTU_UNUS *pSingleRegReadWriteCallBack(uint16_t RegAddr,uint16_t *pRegData,READ_REG_TYPE RegType, bool isReadReg))
* 功能			:	从机模式初始化
* 参数			:	pHandle:MODBUS句柄;SlaveAddr：从机地址
					pSingleRegReadWriteCallBack:单个从机寄存器读写回调函数(RegAddr:寄存器地址；pRegData：输入输出寄存器值；RegType：寄存器类型；isReadReg读取还是写入)
* 返回			:	无
* 依赖			:	底层通信驱动
* 作者			:	cp1300@139.com
* 时间			:	2014-11-17
* 最后修改时间 	: 	2017-03-23
* 说明			: 	2017-03-23：增加回调，抛离底层依赖
					2018-01-27：增加底层读写寄存器回调
*************************************************************************************************************************/
void MODBUS_SLAVE_Init(MODBUS_HANDLE *pHandle, uint8_t SlaveAddr,
	MRTU_UNUS (*pSingleRegReadWriteCallBack)(uint16_t RegAddr,uint16_t *pRegData,READ_REG_TYPE RegType, bool isReadReg))
{
	MODBUS_SLAVE_SetAddr(pHandle, SlaveAddr);								//设置通信监听地址
	pHandle->pSingleRegReadWriteCallBack = pSingleRegReadWriteCallBack;		//单个寄存器读写回调函数
}



/*************************************************************************************************************************
* 函数			:	void MODBUS_SLAVE_SetAddr(MODBUS_HANDLE *pHandle, uint8_t SlaveAddr)
* 功能			:	设置从机通信地址
* 参数			:	pHandle：句柄；SlaveAddr：从机地址
* 返回			:	无
* 依赖			:	底层通信驱动
* 作者			:	cp1300@139.com
* 时间			:	2014-11-17
* 最后修改时间 	: 	2017-03-23
* 说明			: 	2017-03-23：增加回调，抛离底层依赖
*************************************************************************************************************************/
void MODBUS_SLAVE_SetAddr(MODBUS_HANDLE *pHandle, uint8_t SlaveAddr)
{
	pHandle->SlaveAddr = SlaveAddr;	//设置从机通信地址
}



/*************************************************************************************************************************
* 函数			:	bool MODBUS_SLAVE_Handle(MODBUS_HANDLE *pHandle, uint8_t *pRxData, uint16_t DataLen)
* 功能			:	MODBUS 从机通信处理
* 参数			:	pHandle：句柄；pRxData：接收数据缓冲区；DataLen：接收数据长度
* 返回			:	true:数据包有效；FALSE:无效
* 依赖			:	底层通信驱动
* 作者			:	cp1300@139.com
* 时间			:	2014-11-17
* 最后修改时间 	: 	2017-03-23
* 说明			: 	2016-02-19:增加写入的保持寄存器地址记录
					2017-03-23：增加回调，抛离底层依赖
*************************************************************************************************************************/
bool MODBUS_SLAVE_Handle(MODBUS_HANDLE *pHandle, uint8_t *pRxData, uint16_t DataLen)
{
	MRTU_SLAVE_INFO FrameInfo;			//MODBUS读写信息
	uint8_t Fun;
	bool Status = true;
	uint8_t i;

	if(MODBUS_SLAVE_FramesUnpack(pHandle, pHandle->SlaveAddr, pRxData, DataLen, &Fun) == MRTU_OK)
	{
		switch(Fun)
		{
			case MRTU_FUN_READ_HOLD:	//读保持寄存器
			{
				MODBUS_SLAVE_ReadUnpack(pHandle, pRxData, &FrameInfo);	//解析读取
				//如果是广播地址则忽略
				if(FrameInfo.SlaveAddr == MODBUS_BROAD_ADDR)			
				{
					slave_debug("广播地址不响应(读取保持寄范围%d~%d)!\r\n",FrameInfo.StartReg, FrameInfo.StartReg + FrameInfo.RegNum);
					break;
				}
				//返回保持寄存器
				MODBUS_SLAVE_ReturnReadReg(pHandle, HOLD_REG, FrameInfo.SlaveAddr, FrameInfo.StartReg, FrameInfo.RegNum);
			}break;
			
			case MRTU_FUN_READ_INPUT:	//读输入寄存器
			{
				MODBUS_SLAVE_ReadUnpack(pHandle, pRxData, &FrameInfo);			//解析读取
				if(FrameInfo.SlaveAddr == MODBUS_BROAD_ADDR)					//如果是广播地址则忽略
				{
					slave_debug("广播地址不响应(读取输入寄范围%d~%d)!\r\n",FrameInfo.StartReg, FrameInfo.StartReg + FrameInfo.RegNum);
					break;	//广播地址不响应
				}
				//返回输入寄存器
				MODBUS_SLAVE_ReturnReadReg(pHandle, INPUT_REG, FrameInfo.SlaveAddr, FrameInfo.StartReg, FrameInfo.RegNum);
			}break;
			
			case MRTU_FUN_WRITE:												//写单个保持寄存器
			{
				uint16_t RegData;
				MRTU_UNUS Unus;
				
				MODBUS_SLAVE_WriteOneUnpack(pHandle, pRxData, &FrameInfo, &RegData);//解析要写入的寄存器
				
				//循环写入要返回的数据
				for(i = 0;i < 1;i ++)
				{
					Unus = pHandle->pSingleRegReadWriteCallBack(FrameInfo.StartReg+i,&RegData, HOLD_REG, false);				//调用回调，写入数据
					switch(Unus)
					{
						case MRTU_NOT_UNUS	: break;//无异常
						default:					//有异常则返回对应的异常码，并退出通信
						{
							if(FrameInfo.SlaveAddr == MODBUS_BROAD_ADDR)			//如果是广播地址则忽略
							{
								slave_debug("广播地址不响应(写入寄存器%d)!\r\n",FrameInfo.StartReg);
								break;	//广播地址不响应
							}
							MODBUS_SLAVE_RetrunUnu(pHandle, FrameInfo.SlaveAddr,  HOLD_REG, Unus);								//返回异常码
							switch (Unus)
							{
								default: return false;					//错误
							}
						}
					}
				}
				if(FrameInfo.SlaveAddr == MODBUS_BROAD_ADDR)			//如果是广播地址则忽略
				{
					slave_debug("广播地址不响应(写入寄存器%d)!\r\n",FrameInfo.StartReg);
				}
				else MODBUS_SLAVE_ReturnWriteOneHoldReg(pHandle, FrameInfo.SlaveAddr, FrameInfo.StartReg, RegData);
			}break;
			case MRTU_FUN_MWRITE:						//写多个保持寄存器
			{
				uint8_t *pRegBuff;
				uint16_t RegData;
				MRTU_UNUS Unus;
				uint8_t i;
				
				MODBUS_SLAVE_WriteMultUnpack(pHandle, pRxData, &FrameInfo, &pRegBuff);	//解析要写入的寄存器
				//循环写入要返回的数据
				for(i = 0;i < FrameInfo.RegNum;i ++)
				{
					//一个一个的读取寄存器的值
					RegData = pRegBuff[2*i];
					RegData <<= 8;
					RegData |= pRegBuff[2*i+1];
					Unus = pHandle->pSingleRegReadWriteCallBack(FrameInfo.StartReg+i,&RegData, HOLD_REG, false);				//调用回调，写入数据
					switch(Unus)
					{
						case MRTU_NOT_UNUS	: break;//无异常
						default:					//有异常则返回对应的异常码，并退出通信
						{
							if(FrameInfo.SlaveAddr == MODBUS_BROAD_ADDR)			//如果是广播地址则忽略
							{
								slave_debug("广播地址不响应(写入寄存器%d)!\r\n",FrameInfo.StartReg);
								break;	//广播地址不响应
							}
							MODBUS_SLAVE_RetrunUnu(pHandle, FrameInfo.SlaveAddr,  HOLD_REG, Unus);								//返回异常码
							switch (Unus)
							{
								default: return false;					//错误
							}
						}
					}
				}

				if(FrameInfo.SlaveAddr == MODBUS_BROAD_ADDR)			//如果是广播地址则忽略
				{
					slave_debug("广播地址不响应(写入寄存器%d)!\r\n",FrameInfo.StartReg);
				}
				else MODBUS_SLAVE_ReturnWriteMultHoldReg(pHandle, FrameInfo.SlaveAddr, FrameInfo.StartReg,FrameInfo.RegNum);	
			}break;
			
			default: Status = false; break;				//其它命令,不返回
		}
	}
	else
	{
		 Status = false; 
	}
	
	return Status;
}
#endif
