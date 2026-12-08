
#ifndef __DEV_MODBUS_H
#define __DEV_MODBUS_H

#include "modbusRTU.h"

void devModbusInit(void);
MODBUS_HANDLE* devModbus(uint8_t portx);

/*
MRTU_ERROR MODBUS_HOST_ReadOneReg(MODBUS_HANDLE *pHandle, READ_REG_TYPE RegType, uint8_t SlaveAddr, uint16_t RegAddr, uint16_t *pRegData);					//主机读取从机指定单个寄存器
MRTU_ERROR MODBUS_HOST_ReadMultReg(MODBUS_HANDLE *pHandle, READ_REG_TYPE RegType, uint8_t SlaveAddr, uint16_t RegAddr, uint16_t RegNum, uint16_t pRegData[]);	//主机读取从机多个指定寄存器
MRTU_ERROR MODBUS_HOST_WriteOneReg(MODBUS_HANDLE *pHandle,uint8_t SlaveAddr, uint16_t RegAddr, uint16_t RegData);											//主机写从机单个保持寄存器
MRTU_ERROR MODBUS_HOST_WriteMultReg(MODBUS_HANDLE *pHandle,uint8_t SlaveAddr, uint16_t RegAddr, uint16_t RegNum, uint16_t pRegData[]);	
*/

#endif
