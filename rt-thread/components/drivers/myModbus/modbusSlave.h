/*************************************************************************************************************
 * 文件名:			MODBUS_SLAVE.h
 * 功能:			MODBUS_SLAVE 子机通信处理
 * 作者:			cp1300@139.com
 * 创建时间:		2015-02-01
 * 最后修改时间:	2014-02-01
 * 详细:			MODBUS RTU 子机通信处理
					2018-01-27：增加底层读写寄存器回调
*************************************************************************************************************/
#ifndef _MODBUS_SLAVE_H_
#define _MODBUS_SLAVE_H_


#if(MODBUS_RTU_SLAVE)	//支持从机

//初始化
void MODBUS_SLAVE_Init(MODBUS_HANDLE *pHandle, uint8_t SlaveAddr,													//从机模式初始化
	MRTU_UNUS (*pSingleRegReadWriteCallBack)(uint16_t RegAddr,uint16_t *pRegData,READ_REG_TYPE RegType, bool isReadReg));	//单个从机寄存器读写回调函数(RegAddr:寄存器地址；pRegData：输入输出寄存器值；RegType：寄存器类型；isReadReg读取还是写入));
void MODBUS_SLAVE_SetAddr(MODBUS_HANDLE *pHandle, uint8_t SlaveAddr);												//设置从机通信地址
bool MODBUS_SLAVE_Handle(MODBUS_HANDLE *pHandle, uint8_t *pRxData, uint16_t DataLen);										//MODBUS 从机通信处理

#endif	//#if(MODBUS_RTU_SLAVE)	//支持从机
#endif /*_MODBUS_SLAVE_H_*/
