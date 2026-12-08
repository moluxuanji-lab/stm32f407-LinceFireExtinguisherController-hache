/*************************************************************************************************************
 * 文件名:		MODBUS_RTU.c
 * 功能:		MODBUS_RTU通信协议层
 * 作者:		cp1300@139.com
 * 创建时间:	2014-03-24
 * 最后修改时间:2015-07-02
 * 详细:		MODBUS RTU通信协议层
				2015-04-27：添加发送延时，防止通信帧结束时产生干扰
				2015-05-20：修复当接收字节小于2的时候进行CRC校验出现异常
				2016-04-11：增加初始化标记，当没有初始化时，直接退出modbus，增加内存检测，如果内存指针为空，则退出
				2017-03-06：增加底层接口支持，并且去掉了溢出检测
				2017-03-23：修改名称错误，应为为modbus,增加所有接口回调模式，完全与底层通信解耦，移植性能更强
				2018-01-27：增加延时接口
*************************************************************************************************************/
#include <stdbool.h>
#include <rtthread.h>
#include <rtservice.h>
#include "modbusRTU.h"
#include "modbusSlave.h"


//调试开关
#define MODBUS_RTU_DBUG	 	0
#if MODBUS_RTU_DBUG
	#define modbus_debug(format,...)	uart_printf(format,##__VA_ARGS__)
#else
	#define modbus_debug(format,...)	/\
/

#endif	//MODBUS_RTU_DBUG





/*************************************************************************************************************************
* 函数			:	bool MODBUS_Init(MODBUS_HANDLE *pHandle,uint8_t *pTxBuff, uint16_t TxBuffSize, uint16_t TxByteTimeUs, uint16_t RxTimeOutMs, 
						bool (* pSendData)(uint8_t *pDataBuff, uint16_t DataLen),
						int (* pReadData)(uint8_t **pDataBuff, uint8_t ByteTimeOut, uint16_t TimeOut, uint16_t *pReceiveDelay),
						void (*pClearRxData)(void),
						void (*pDelayMS)(uint8_t ms))
* 功能			:	MODBUS 初始化
* 参数			:	pHandle:当前初始化的MODBUS句柄,pTxBuff:发送缓冲区指针;TxBuffSize:发送缓冲区大小;
					TxByteTimeUs:发送1个字节的时间（用于RS485收发切换，特别是发送后的切换延时）延时大小为0-65535(us);RxTimeOutMs:接收超时,单位ms,pReceiveDelay:返回接收延时，单位ms
					pSendCallBack：发送回调函数（pDataBuff：发送数据缓冲区，DataLen：发送数据长度）
					pReadCallBack：接收数据回调函数，会等待直到数据被写入到接收缓冲区（pDataBuff:接收数据缓冲区，ByteTimeOut：等待的字节超时时间，单位ms,TimeOut:数据包超时时间，单位ms）
					pClearRxData:清除接收数据缓冲区回调函数
					pDelayMS:系统ms延时接口
* 返回			:	false:初始化失败;true:初始化成功
* 依赖			:	底层回调接口
* 作者			:	cp1300@139.com
* 时间			:	2014-09-25
* 最后修改时间 	: 	2017-03-23
* 说明			: 	发送缓冲区必须大于最大数据包大小,否则会出现内存溢出
					2017-03-23：增加回调，抛离底层依赖
					2018-01-27:增加延时回调
*************************************************************************************************************************/
bool MODBUS_Init(MODBUS_HANDLE *pHandle,uint8_t *pTxBuff, uint16_t TxBuffSize, uint16_t TxByteTimeUs, uint16_t RxTimeOutMs, 
				bool (* pSendData)(uint8_t *pDataBuff, uint16_t DataLen),
				int (* pReadData)(uint8_t **pDataBuff, uint8_t ByteTimeOut, uint16_t TimeOut, uint16_t *pReceiveDelay),
				void (*pClearRxData)(void),
				void (*pDelayMS)(uint8_t ms))
{		
	pHandle->ID = 0;
	if(pHandle == NULL) return false;
	pHandle->WriteRegCnt = 0;													//写入寄存器次数
	pHandle->ReadRegCnt = 0;													//读取寄存器次数
	pHandle->ReturnTimeMs = 0;													//数据返回时间
	pHandle->pTxBuff = pTxBuff;													//发送缓冲区
	pHandle->TxBuffSize = TxBuffSize;											//发送缓冲区大小
	pHandle->RxTimeOutMs = RxTimeOutMs;											//接收超时时间
	if(pHandle->RxTimeOutMs < 20) pHandle->RxTimeOutMs = 20;					//限制最小为20ms
	pHandle->SlaveAddr = 0;														//从机地址无效 
	pHandle->TxByteTimeUs = TxByteTimeUs;										//发送1个字节的时间（用于RS485收发切换，特别是发送后的切换延时）
	pHandle->pSendData = pSendData;												//发送回调函数
	pHandle->pReadData = pReadData;												//接收回调函数
	pHandle->pClearRxData = pClearRxData;										//清除接收回调函数
	pHandle->pDelayMS = pDelayMS;												//系统毫秒延时接口
	pHandle->pSingleRegReadWriteCallBack = NULL;								//初始化设置从机单寄存器读写回调函数为空
	if((pHandle->pSendData==NULL) || (pHandle->pClearRxData==NULL) || (pHandle->pDelayMS == NULL))	
		return false;															//底层通信接口没有实现，返回初始化失败
	pHandle->ID = MODBUS_INIT_ID;												//modbus初始化标记
	
	return true;
}




#if(MODBUS_RTU_HOST) //开启主机模式
/*************************************************************************************************************************
* 函数			:	MRTU_ERROR MODBUS_HOST_ReadOneReg(MODBUS_HANDLE *pHandle, READ_REG_TYPE RegType, uint8_t SlaveAddr, uint16_t RegAddr, uint16_t *pRegData)
* 功能			:	主机读取从机一个指定寄存器
* 参数			:	pHandle:MODBUS句柄;RegType:读取的寄存器类型;SlaveAddr:从机地址;RegAddr:需读取的寄存器地址;pRegData:寄存器的值
* 返回			:	MRTU_ERROR:通信状态
* 依赖			:	底层通信驱动
* 作者			:	cp1300@139.com
* 时间			:	2014-03-24
* 最后修改时间 	: 	2017-03-23
* 说明			: 	MOUEBUS RTU读取数据,读取一个寄存器
					输入输出的数据都为小端模式
					2017-03-23：增加回调，抛离底层依赖
*************************************************************************************************************************/
MRTU_ERROR MODBUS_HOST_ReadOneReg(MODBUS_HANDLE *pHandle, READ_REG_TYPE RegType, uint8_t SlaveAddr, uint16_t RegAddr, uint16_t *pRegData)
{
	MRTU_READ_FRAME *pFrame;						//发送数据帧格式
	MRTU_RETURN_FRAME *pReFrame;					//返回数据帧格式
	MRTU_UNU_FRAME	*pUnuFrame;						//返回的异常数据帧格式
	uint16_t crc16;
	uint32_t TimeDelay = 0;								//用于计算数据接收延时
	int len;
	uint8_t *pRxBuff;									//接收数据缓冲区指针
	
	if(pHandle == NULL) return MRTU_HANDLE_ERROR;	//句柄无效
	if((pHandle->ID != MODBUS_INIT_ID)||(pHandle->pTxBuff==NULL)) return MRTU_HANDLE_ERROR;	//2016-04-11增加防止modbus未初始化异常
	if(pHandle->TxBuffSize < 8) return MRTU_OVER_ERROR;	//检查发送缓冲区
	pFrame = (MRTU_READ_FRAME *)pHandle->pTxBuff;
	//数据结构填充
	pFrame->addr = SlaveAddr;						//从机地址
	pFrame->fun = (uint8_t)RegType;						//功能码,读取
	pFrame->StartReg = SWAP16(RegAddr);				//寄存器起始地址
 	pFrame->RegNum = SWAP16(1);						//需要读取的寄存器数量,1	
	crc16 = MODBUS_CRC16(pHandle->pTxBuff, 6);		//计算CRC16
	pFrame->CRC16 = crc16;							//crc16

#if MODBUS_RTU_DBUG
	{
		uint16_t i;
		
		modbus_debug("\r\n<- MODBUS RTU TXD(%dB)(CRC:0x%04X):\r\n",8,crc16);
		for(i = 0;i < 8;i ++)
		{
			modbus_debug("0x%02X ",pHandle->pTxBuff[i]);
		}
		modbus_debug("\r\n");
	}
#endif	//MODBUS_RTU_DBUG
	
	pHandle->pSendData(pHandle->pTxBuff, 6+2);		//发送数据
	TimeDelay = 8*pHandle->TxByteTimeUs;			//计算发送所需时间，进行延时
	TimeDelay/=1000;								//转换为ms
	TimeDelay += (0x00==TimeDelay%1000 ? 0:1);
	pHandle->pDelayMS(TimeDelay);					//等待发送完毕，防止通信帧结束时产生干扰
	pHandle->pClearRxData();						//清除接收缓冲区
	//等待数据返回
	len = pHandle->pReadData(&pRxBuff, 10, pHandle->RxTimeOutMs, &pHandle->ReturnTimeMs);	//接收数据
	if(len <= 0) 									//没有接收到数据
	{	
		modbus_debug("接收超时(%dms)!\r\n",pHandle->RxTimeOutMs);	//接收数据超时
		pHandle->ReturnTimeMs = 0xffff;				//接收时间无效
		return MRTU_TIME_OUT;						//返回超时
	}

#if MODBUS_RTU_DBUG
	{
		uint16_t i;
		
		modbus_debug("\r\n-> MODBUS RTU RXD(%dB)(ping:%dms):\r\n",len,pHandle->ReturnTimeMs);
		for(i = 0;i < len;i ++)
		{
			modbus_debug("0x%02X ", pRxBuff[i]);
		}
		modbus_debug("\r\n");
	}
#endif	//MODBUS_RTU_DBUG
	if(len < MODBUS_MIN_RX_BYTE)
	{
		modbus_debug("返回数据长度错误\r\n");
		return MRTU_LEN_ERROR;
	}
	pReFrame = (MRTU_RETURN_FRAME *)pRxBuff;
	//检查地址
	if(pReFrame->addr != SlaveAddr)
	{
		modbus_debug("地址错误,目标地址为:0x%02X,返回地址为:0x%02X\r\n",SlaveAddr, pReFrame->addr);
		return MRTU_ADDR_ERROR;
	}
	//对接受的数据进行CRC校验
	crc16 = MODBUS_CRC16(pRxBuff, len-2);					//计算CRC16
	if((pRxBuff[len-1] != (crc16 >> 8)) || (pRxBuff[len-2] != (crc16 & 0xff)))
	{
		modbus_debug("CRC校验错误,计算CRC为:0x%04X,返回CRC为:0x%04X\r\n",crc16,(uint16_t)(pRxBuff[len-2]<<8)|pRxBuff[len-1]);
		return MRTU_CRC_ERROR;								//返回CRC校验错误
	}
	//返回的功能码不一致
	if(pReFrame->fun != (uint8_t)RegType)
	{
		pUnuFrame = (MRTU_UNU_FRAME *)pRxBuff;				//异常数据帧
		if(pUnuFrame->ErrorFun == ((uint8_t)RegType|0x80))		//返回有异常
		{
			modbus_debug("返回异常,异常码%d\r\n", pUnuFrame->unu);
			switch(pUnuFrame->unu)
			{
				case 1: return MRTU_UNUS1_ERROR;			//异常码1
				case 2: return MRTU_UNUS2_ERROR;			//异常码2
				case 3: return MRTU_UNUS3_ERROR;			//异常码3
				case 4: return MRTU_UNUS4_ERROR;			//异常码4
				case 5: return MRTU_UNUS5_ERROR;			//异常码5
				case 6: return MRTU_UNUS6_ERROR;			//异常码6
				default: return MRTU_OTHER_ERROR;
			}
		}
		else
		{
			modbus_debug("返回错误,返回功能码为0x%02X\r\n", pReFrame->fun);
			return MRTU_FUNR_ERROR;
		}
	}
	//判断数据长度
	if(pReFrame->DataLen != 2)
	{
		modbus_debug("返回数据长度错误,读取%d个寄存器,共%dB,只返回了%dB\r\n",1, 1*2, pReFrame->DataLen);
		return MRTU_LEN_ERROR;				//返回数据长度错误
	}
	//获取返回的寄存器的值
	*pRegData = pReFrame->DataBuff[0];
	*pRegData <<= 8;
	*pRegData |= pReFrame->DataBuff[1];
	pHandle->ReadRegCnt ++;					//读取寄存器次数增加
	
	return MRTU_OK;							//返回成功 
}




/*************************************************************************************************************************
* 函数			:	MRTU_ERROR MODBUS_HOST_ReadMultReg(MODBUS_HANDLE *pHandle, READ_REG_TYPE RegType, uint8_t SlaveAddr, uint16_t RegAddr, uint8_t RegNum, uint16_t pRegData[])
* 功能			:	主机读取从机指定多个连续寄存器
* 参数			:	pHandle:MODBUS句柄;RegType:读取的寄存器类型;SlaveAddr:从机地址;RegAddr:需读取的寄存器地址;RegNum:寄存器数量;pRegData:返回寄存器的值,至少为RegNum的2倍
					返回的寄存器的值按照循序存放在pRegData中
* 返回			:	MRTU_ERROR:通信状态
* 依赖			:	底层通信驱动
* 作者			:	cp1300@139.com
* 时间			:	2014-03-24
* 最后修改时间 	: 	2017-03-23
* 说明			: 	MOUEBUS RTU读取数据,读取一个寄存器
					输入输出的数据都为小端模式
					2017-03-23：增加回调，抛离底层依赖
*************************************************************************************************************************/
MRTU_ERROR MODBUS_HOST_ReadMultReg(MODBUS_HANDLE *pHandle, READ_REG_TYPE RegType, uint8_t SlaveAddr, uint16_t RegAddr, uint16_t RegNum, uint16_t pRegData[])
{
	MRTU_READ_FRAME *pFrame;		//发送数据帧格式
	MRTU_RETURN_FRAME *pReFrame;	//返回数据帧格式
	MRTU_UNU_FRAME	*pUnuFrame;		//返回的异常数据帧格式
	uint16_t crc16;
	uint32_t TimeDelay = 0;				//用于计算数据接收延时
	int len;
	uint8_t *pRxBuff;					//接收数据缓冲区指针
	uint8_t i;

	
	if(pHandle == NULL) return MRTU_HANDLE_ERROR;		//句柄无效
	if((pHandle->ID != MODBUS_INIT_ID)||(pHandle->pTxBuff==NULL)) return MRTU_HANDLE_ERROR;	//2016-04-11增加防止modbus未初始化异常
	if(pHandle->TxBuffSize < 8) return MRTU_OVER_ERROR;	//检查发送缓冲区
	pFrame = (MRTU_READ_FRAME *)pHandle->pTxBuff;
	//数据结构填充
	pFrame->addr = SlaveAddr;							//从机地址
	pFrame->fun = (uint8_t)RegType;							//功能码,读取
	pFrame->StartReg = SWAP16(RegAddr);					//寄存器起始地址
	if((RegNum > 127) || (RegNum == 0))	return MRTU_REGN_ERROR;	//寄存器数量错误
	pFrame->RegNum = SWAP16(RegNum);					//需要读取的寄存器数量
	crc16 = MODBUS_CRC16(pHandle->pTxBuff, 6);			//计算CRC16
	pFrame->CRC16 = crc16;								//crc16

#if MODBUS_RTU_DBUG
	{
		uint16_t i;
		
		modbus_debug("\r\n<- MODBUS RTU TXD(%dB)(CRC:0x%04X):\r\n",8,crc16);
		for(i = 0;i < 8;i ++)
		{
			modbus_debug("0x%02X ",pHandle->pTxBuff[i]);
		}
		modbus_debug("\r\n");
	}
#endif	//MODBUS_RTU_DBUG
	
	pHandle->pSendData(pHandle->pTxBuff, 6+2);			//发送数据
	TimeDelay = 8*pHandle->TxByteTimeUs;				//计算发送所需时间，进行延时
	TimeDelay/=1000;									//转换为ms
	TimeDelay += (0x00==TimeDelay%1000 ? 0:1);
	pHandle->pDelayMS(TimeDelay);						//等待发送完毕，防止通信帧结束时产生干扰
	pHandle->pClearRxData();							//清除接收缓冲区
	//等待数据返回
	len = pHandle->pReadData(&pRxBuff, 10, pHandle->RxTimeOutMs, &pHandle->ReturnTimeMs);	//接收数据
	if(len <= 0)										//没有接收到数据
	{	
		modbus_debug("接收超时(%dms)!\r\n",pHandle->RxTimeOutMs);
		pHandle->ReturnTimeMs = 0xffff;					//接收时间无效
		return MRTU_TIME_OUT;							//返回超时
	}
	
#if MODBUS_RTU_DBUG
	{
		uint16_t i;
		
		modbus_debug("\r\n-> MODBUS RTU RXD(%dB)(ping:%dms):\r\n",len,pHandle->ReturnTimeMs);
		for(i = 0;i < len;i ++)
		{
			modbus_debug("0x%02X ", pRxBuff[i]);
		}
		modbus_debug("\r\n");
	}
#endif	//MODBUS_RTU_DBUG
	
	if(len < MODBUS_MIN_RX_BYTE)
	{
		modbus_debug("返回数据长度错误\r\n");
		return MRTU_LEN_ERROR;
	}
	
	pReFrame = (MRTU_RETURN_FRAME *)pRxBuff;
	//检查地址
	if(pReFrame->addr != SlaveAddr)
	{
		modbus_debug("地址错误,目标地址为:0x%02X,返回地址为:0x%02X\r\n",SlaveAddr, pReFrame->addr);
		return MRTU_ADDR_ERROR;
	}
	//对接受的数据进行CRC校验
	crc16 = MODBUS_CRC16(pRxBuff, len-2);//计算CRC16
	if((pRxBuff[len-1] != (crc16 >> 8)) || (pRxBuff[len-2] != (crc16 & 0xff)))
	{
		modbus_debug("CRC校验错误,计算CRC为:0x%04X,返回CRC为:0x%04X\r\n",crc16,(uint16_t)(pRxBuff[len-2]<<8)|pRxBuff[len-1]);
		return MRTU_CRC_ERROR;								//返回CRC校验错误
	}
	//返回的功能码不一致
	if(pReFrame->fun != (uint8_t)RegType)
	{
		pUnuFrame = (MRTU_UNU_FRAME *)pRxBuff;				//异常数据帧
		if(pUnuFrame->ErrorFun == ((uint8_t)RegType|0x80))		//返回有异常
		{
			modbus_debug("返回异常,异常码%d\r\n", pUnuFrame->unu);
			switch(pUnuFrame->unu)
			{
				case 1: return MRTU_UNUS1_ERROR;			//异常码1
				case 2: return MRTU_UNUS2_ERROR;			//异常码2
				case 3: return MRTU_UNUS3_ERROR;			//异常码3
				case 4: return MRTU_UNUS4_ERROR;			//异常码4
				case 5: return MRTU_UNUS5_ERROR;			//异常码5
				case 6: return MRTU_UNUS6_ERROR;			//异常码6
				default: return MRTU_OTHER_ERROR;
			}
		}
		else
		{
			modbus_debug("返回错误,返回功能码为0x%02X\r\n", pReFrame->fun);
			return MRTU_FUNR_ERROR;
		}
	}
	//判断数据长度
	if(pReFrame->DataLen != (RegNum*2))
	{
		modbus_debug("返回数据长度错误,读取%d个寄存器,共%dB,只返回了%dB\r\n",RegNum, RegNum*2, pReFrame->DataLen);
		return MRTU_LEN_ERROR;								//返回数据长度错误
	}
	//获取返回的寄存器的值
	for(i = 0;i < RegNum;i ++)
	{
		pRegData[i] = pReFrame->DataBuff[i*2];
		pRegData[i] <<= 8;
		pRegData[i] |= pReFrame->DataBuff[i*2+1];
	}
	pHandle->ReadRegCnt ++;									//读取寄存器次数增加
	
	return MRTU_OK;											//返回成功 
}






/*************************************************************************************************************************
* 函数			:	MRTU_ERROR MODBUS_HOST_WriteReg(MODBUS_HANDLE *pHandle,uint8_t SlaveAddr, uint16_t RegAddr, uint16_t RegData)
* 功能			:	主机写从机一个指定寄存器
* 参数			:	pHandle:MODBUS句柄;SlaveAddr:从机地址;RegAddr:写寄存器地址;RegData:寄存器的值
* 返回			:	MRTU_ERROR:通信状态
* 依赖			:	底层通信驱动
* 作者			:	cp1300@139.com
* 时间			:	2014-03-24
* 最后修改时间 	: 	2017-03-23
* 说明			: 	MOUEBUS RTU写从机一个保持寄存器
					输入输出的数据都为小端模式
					预置单个寄存器的发送与接收数据包格式完全一致,理论上发送与接收的数据都应该一致
					2017-03-23：增加回调，抛离底层依赖
*************************************************************************************************************************/
MRTU_ERROR MODBUS_HOST_WriteOneReg(MODBUS_HANDLE *pHandle,uint8_t SlaveAddr, uint16_t RegAddr, uint16_t RegData)
{
	MRTU_WRITE_FRAME *pFrame, *pReFrame;			//发送数据帧格式
	MRTU_UNU_FRAME	*pUnuFrame;						//返回的异常数据帧格式
	uint16_t crc16;
	uint32_t TimeDelay = 0;								//用于计算数据接收延时
	int len;
	uint8_t *pRxBuff;									//接收数据缓冲区指针

	
	if(pHandle == NULL) return MRTU_HANDLE_ERROR;	//句柄无效
	if((pHandle->ID != MODBUS_INIT_ID)||(pHandle->pTxBuff==NULL)) return MRTU_HANDLE_ERROR;	//2016-04-11增加防止modbus未初始化异常
	if(pHandle->TxBuffSize < 8) return MRTU_OVER_ERROR;	//检查发送缓冲区
	pFrame = (MRTU_WRITE_FRAME *)pHandle->pTxBuff;
	//数据结构填充
	pFrame->addr = SlaveAddr;						//从机地址
	pFrame->fun = (uint8_t)MRTU_FUN_WRITE;				//功能码,预置单个寄存器
	pFrame->StartReg = SWAP16(RegAddr);				//寄存器起始地址
	pFrame->RegData = SWAP16(RegData);				//写入寄存器内容
	pFrame->crc16 = MODBUS_CRC16(pHandle->pTxBuff, 6);	//计算CRC16

#if MODBUS_RTU_DBUG
	{
		uint16_t i;
		
		modbus_debug("\r\n<- MODBUS RTU TXD(%dB)(CRC:0x%04X):\r\n",8,crc16);
		for(i = 0;i < 8;i ++)
		{
			modbus_debug("0x%02X ",pHandle->pTxBuff[i]);
		}
		modbus_debug("\r\n");
	}
#endif	//MODBUS_RTU_DBUG
	
	pHandle->pSendData(pHandle->pTxBuff, 6+2);		//发送数据
	TimeDelay = 8*pHandle->TxByteTimeUs;				//计算发送所需时间，进行延时
	TimeDelay/=1000;								//转换为ms
	TimeDelay += (0x00==TimeDelay%1000 ? 0:1);
	pHandle->pDelayMS(TimeDelay);						//等待发送完毕，防止通信帧结束时产生干扰
	pHandle->pClearRxData();						//清除接收缓冲区
	//等待数据返回
	len = pHandle->pReadData(&pRxBuff, 10, pHandle->RxTimeOutMs, &pHandle->ReturnTimeMs);	//接收数据
	if(len <= 0) 	//没有接收到数据
	{	
		modbus_debug("接收超时(%dms)!\r\n",pHandle->RxTimeOutMs);	//接收数据超时
		pHandle->ReturnTimeMs = 0xffff;				//接收数据超时
		return MRTU_TIME_OUT;						//返回超时
	}
	pHandle->ReturnTimeMs = TimeDelay*10;			//数据返回时间
	
#if MODBUS_RTU_DBUG
	{
		uint16_t i;
		
		modbus_debug("\r\n-> MODBUS RTU RXD(%dB)(ping:%dms):\r\n",len,pHandle->ReturnTimeMs);
		for(i = 0;i < len;i ++)
		{
			modbus_debug("0x%02X ", pRxBuff[i]);
		}
		modbus_debug("\r\n");
	}
#endif	//MODBUS_RTU_DBUG
	if(len < MODBUS_MIN_RX_BYTE)
	{
		modbus_debug("返回数据长度错误\r\n");
		return MRTU_LEN_ERROR;
	}
	
	pReFrame = (MRTU_WRITE_FRAME *)pRxBuff;
	//检查地址
	if(pReFrame->addr != SlaveAddr)
	{
		modbus_debug("地址错误,目标地址为:0x%02X,返回地址为:0x%02X\r\n",SlaveAddr, pReFrame->addr);
		return MRTU_ADDR_ERROR;
	}
	//对接受的数据进行CRC校验
	crc16 = MODBUS_CRC16(pRxBuff, len-2);//计算CRC16
	if((pRxBuff[len-1] != (crc16 >> 8)) || (pRxBuff[len-2] != (crc16 & 0xff)))
	{
		modbus_debug("CRC校验错误,计算CRC为:0x%04X,返回CRC为:0x%04X\r\n",crc16,(uint16_t)(pRxBuff[len-2]<<8)|pRxBuff[len-1]);
		return MRTU_CRC_ERROR;				//返回CRC校验错误
	}
	//返回的功能码不一致
	if(pReFrame->fun != (uint8_t)MRTU_FUN_WRITE)
	{
		pUnuFrame = (MRTU_UNU_FRAME *)pRxBuff;				//异常数据帧
		if(pUnuFrame->ErrorFun == ((uint8_t)MRTU_FUN_WRITE|0x80))//返回有异常
		{
			modbus_debug("返回异常,异常码%d\r\n", pUnuFrame->unu);
			switch(pUnuFrame->unu)
			{
				case 1: return MRTU_UNUS1_ERROR;			//异常码1
				case 2: return MRTU_UNUS2_ERROR;			//异常码2
				case 3: return MRTU_UNUS3_ERROR;			//异常码3
				case 4: return MRTU_UNUS4_ERROR;			//异常码4
				case 5: return MRTU_UNUS5_ERROR;			//异常码5
				case 6: return MRTU_UNUS6_ERROR;			//异常码6
				default: return MRTU_OTHER_ERROR;
			}
		}
		else
		{
			modbus_debug("返回错误,返回功能码为0x%02X\r\n", pReFrame->fun);
			return MRTU_FUNR_ERROR;
		}
	}
	//判断数据是否写入
	if(SWAP16(pReFrame->StartReg) != RegAddr)				//返回的寄存器地址不一致
	{
		modbus_debug("返回寄存器地址错误,写入寄存器%d,返回寄存器%d\r\n",RegAddr, pReFrame->StartReg);
		return MRTU_REG_ERROR;								//返回寄存器错误
	}
	if(SWAP16(pReFrame->RegData) != RegData)
	{
		modbus_debug("数据写入错误,写入值:0x%04X,返回了:0x%04X\r\n",RegData, pReFrame->RegData);
		return MRTU_WRITE_ERROR;							//写入数据错误
	}
	pHandle->WriteRegCnt ++;								//主机写入寄存器次数增加

	return MRTU_OK;											//返回成功 
}




/*************************************************************************************************************************
* 函数			:	MRTU_ERROR MODBUS_HOST_WriteMultReg(MODBUS_HANDLE *pHandle,uint8_t SlaveAddr, uint16_t RegAddr, uint8_t RegNum, uint16_t pRegData[])
* 功能			:	主机写从机多个指定寄存器
* 参数			:	pHandle:MODBUS句柄;SlaveAddr:从机地址;RegAddr:写寄存器地址;RegNum:寄存器数量, pRegData:需要写入的寄存器的值
					写入寄存器的值按照循序排列,使用小端格式,大小必须为RegNum*2
* 返回			:	MRTU_ERROR:通信状态
* 依赖			:	底层通信驱动
* 作者			:	cp1300@139.com
* 时间			:	2014-03-24
* 最后修改时间 	: 	2017-03-23
* 说明			: 	MOUEBUS RTU写从机一个保持寄存器
					输入输出的数据都为小端模式
					返回数据寄存器位置与寄存器数量
					2017-03-23：增加回调，抛离底层依赖
*************************************************************************************************************************/
MRTU_ERROR MODBUS_HOST_WriteMultReg(MODBUS_HANDLE *pHandle,uint8_t SlaveAddr, uint16_t RegAddr, uint16_t RegNum, uint16_t pRegData[])
{
	MRTU_WRITE_MULT_FRAME *pFrame;					//发送数据帧格式
	MRTU_WRIT_EMULT_RFRAME *pReFrame;				//返回数据帧格式
	MRTU_UNU_FRAME	*pUnuFrame;						//返回的异常数据帧格式
	uint16_t crc16;
	uint32_t TimeDelay = 0;								//用于计算数据接收延时
	int len;
	uint8_t *pRxBuff;									//接收数据缓冲区指针
	uint8_t i;
	
	if(pHandle == NULL) return MRTU_HANDLE_ERROR;	//句柄无效
	if((pHandle->ID != MODBUS_INIT_ID)||(pHandle->pTxBuff==NULL)) return MRTU_HANDLE_ERROR;	//2016-04-11增加防止modbus未初始化异常
	if(pHandle->TxBuffSize < 7+2*RegNum+2) return MRTU_OVER_ERROR;	//检查发送缓冲区
	pFrame = (MRTU_WRITE_MULT_FRAME *)pHandle->pTxBuff;
	//数据结构填充
	pFrame->addr = SlaveAddr;						//从机地址
	pFrame->fun = (uint8_t)MRTU_FUN_MWRITE;				//功能码,预置多个寄存器
	pFrame->StartReg = SWAP16(RegAddr);				//寄存器起始地址
	if((RegNum > 127) || (RegNum == 0))	return MRTU_REGN_ERROR;	//寄存器数量错误
	pFrame->RegNum = SWAP16(RegNum);				//写入寄存器数量
	pFrame->DataLen = 2*RegNum;						//数据长度
	//循环写入数据
	for(i = 0;i < RegNum;i ++)
	{
		pFrame->DataBuff[2*i] = pRegData[i]>>8;		//高位
		pFrame->DataBuff[2*i+1] = pRegData[i]&0xff;	//低位
	}
	crc16 = MODBUS_CRC16(pHandle->pTxBuff, 7+pFrame->DataLen);	//计算CRC16,高低位对调过
	pFrame->DataBuff[pFrame->DataLen] = crc16&0xff;	//高位
	pFrame->DataBuff[pFrame->DataLen+1]=crc16>>8;	//低位
	
#if MODBUS_RTU_DBUG
	{
		uint16_t i;
		
		modbus_debug("\r\n<- MODBUS RTU TXD(%dB)(CRC:0x%04X):\r\n",7+pFrame->DataLen+2,crc16);
		for(i = 0;i < 7+pFrame->DataLen+2;i ++)
		{
			modbus_debug("0x%02X ",pHandle->pTxBuff[i]);
		}
		modbus_debug("\r\n");
	}
#endif	//MODBUS_RTU_DBUG
	
	pHandle->pSendData(pHandle->pTxBuff, 7+pFrame->DataLen+2);								//发送数据
	TimeDelay = 8*pHandle->TxByteTimeUs;			//计算发送所需时间，进行延时
	TimeDelay/=1000;								//转换为ms
	TimeDelay += (0x00==TimeDelay%1000 ? 0:1);
	pHandle->pDelayMS(TimeDelay);					//等待发送完毕，防止通信帧结束时产生干扰
	pHandle->pClearRxData();						//清除接收缓冲区
	//等待数据返回
	len = pHandle->pReadData(&pRxBuff, 10, pHandle->RxTimeOutMs, &pHandle->ReturnTimeMs);	//接收数据
	if(len <= 0) 									//没有接收到数据						//没有接收到数据
	{	
		modbus_debug("接收超时(%dms)!\r\n",pHandle->RxTimeOutMs);							//接收数据超时
		pHandle->ReturnTimeMs = 0xffff;				//接收数据超时
		return MRTU_TIME_OUT;						//返回超时
	}
	pHandle->ReturnTimeMs = TimeDelay*10;			//数据返回时间
	
#if MODBUS_RTU_DBUG
	{
		uint16_t i;
		
		modbus_debug("\r\n-> MODBUS RTU RXD(%dB)(ping:%dms):\r\n",len,pHandle->ReturnTimeMs);
		for(i = 0;i < len;i ++)
		{
			modbus_debug("0x%02X ", pRxBuff[i]);
		}
		modbus_debug("\r\n");
	}
#endif	//MODBUS_RTU_DBUG
	if(len < MODBUS_MIN_RX_BYTE)
	{
		modbus_debug("返回数据长度错误\r\n");
		return MRTU_LEN_ERROR;
	}
	
	pReFrame = (MRTU_WRIT_EMULT_RFRAME *)pRxBuff;
	//检查地址
	if(pReFrame->addr != SlaveAddr)
	{
		modbus_debug("地址错误,目标地址为:0x%02X,返回地址为:0x%02X\r\n",SlaveAddr, pReFrame->addr);
		return MRTU_ADDR_ERROR;
	}
	//对接受的数据进行CRC校验
	crc16 = MODBUS_CRC16(pRxBuff, len-2);//计算CRC16
	if((pRxBuff[len-1] != (crc16 >> 8)) || (pRxBuff[len-2] != (crc16 & 0xff)))
	{
		modbus_debug("CRC校验错误,计算CRC为:0x%04X,返回CRC为:0x%04X\r\n",crc16,(uint16_t)(pRxBuff[len-2]<<8)|pRxBuff[len-1]);
		return MRTU_CRC_ERROR;								//返回CRC校验错误
	}
	//返回的功能码不一致
	if(pReFrame->fun != (uint8_t)MRTU_FUN_MWRITE)
	{
		pUnuFrame = (MRTU_UNU_FRAME *)pRxBuff;				//异常数据帧
		if(pUnuFrame->ErrorFun == ((uint8_t)MRTU_FUN_MWRITE|0x80))//返回有异常
		{
			modbus_debug("返回异常,异常码%d\r\n", pUnuFrame->unu);
			switch(pUnuFrame->unu)
			{
				case 1: return MRTU_UNUS1_ERROR;			//异常码1
				case 2: return MRTU_UNUS2_ERROR;			//异常码2
				case 3: return MRTU_UNUS3_ERROR;			//异常码3
				case 4: return MRTU_UNUS4_ERROR;			//异常码4
				case 5: return MRTU_UNUS5_ERROR;			//异常码5
				case 6: return MRTU_UNUS6_ERROR;			//异常码6
				default: return MRTU_OTHER_ERROR;
			}
		}
		else
		{
			modbus_debug("返回错误,返回功能码为0x%02X\r\n", pReFrame->fun);
			return MRTU_FUNR_ERROR;
		}
	}
	//判断数据是否写入
	if(SWAP16(pReFrame->StartReg) != RegAddr)				//返回的寄存器地址不一致
	{
		modbus_debug("返回寄存器地址错误,写入寄存器%d,返回寄存器%d\r\n",RegAddr, pReFrame->StartReg);
		return MRTU_REG_ERROR;								//返回寄存器错误
	}
	if(SWAP16(pReFrame->RegNum) != RegNum)
	{
		modbus_debug("写入寄存器数量错误,写入%d个寄存器,返回%d个寄存器\r\n",RegNum, pReFrame->RegNum);
		return MRTU_WRITE_ERROR;							//写入数据错误
	}
	pHandle->WriteRegCnt ++;								//主机写入寄存器次数增加

	return MRTU_OK;											//返回成功 
}
#endif //MODBUS_RTU_HOST



#if(MODBUS_RTU_SLAVE) //开启从机模式
/*************************************************************************************************************************
* 函数			:	bool MODBUS_SLAVE_RetrunUnu(MODBUS_HANDLE *pHandle,uint8_t SlaveAddr, uint8_t Fun, MRTU_UNUS Unus)
* 功能			:	从机返回异常编码
* 参数			:	pHandle:MODBUS句柄;SlaveAddr:从机地址;Fun:来自主机的功能码;Unus:异常码,见MRTU_UNUS
* 返回			:	true:发送成功;false:发送失败
* 依赖			:	底层通信驱动
* 作者			:	cp1300@139.com
* 时间			:	2014-03-24
* 最后修改时间 	: 	2017-03-23
* 说明			: 	从机返回异常码给主机,异常码见:MRTU_UNUS
					MRTU_UNUS1	异常码1,无效的操作码
					MRTU_UNUS2	异常码2,无效的数据地址
					MRTU_UNUS3	异常码3,无效的数据值
					MRTU_UNUS4	异常码4,无效操作
					MRTU_UNUS5	异常码5
					MRTU_UNUS6	异常码6
					2017-03-23：增加回调，抛离底层依赖
*************************************************************************************************************************/
bool MODBUS_SLAVE_RetrunUnu(MODBUS_HANDLE *pHandle,uint8_t SlaveAddr, uint8_t Fun, MRTU_UNUS Unus)
{
	MRTU_UNU_FRAME *pFrame;									//返回异常数据包
	uint16_t crc16;
	
	if(pHandle == NULL) return false;						//句柄无效
	if((pHandle->ID != MODBUS_INIT_ID)||(pHandle->pTxBuff==NULL)) return false;	//2016-04-11增加防止modbus未初始化异常
	if(pHandle->TxBuffSize < 5) return false;				//检查发送缓冲区
	//数据结构填充
	pFrame = (MRTU_UNU_FRAME *)pHandle->pTxBuff;
	pFrame->addr = SlaveAddr;								//从机地址
	pFrame->ErrorFun = (uint8_t)Fun|0x80;						//功能码+0x80,出现异常
	pFrame->unu = (uint8_t)Unus;									//异常编码
	crc16 = MODBUS_CRC16(pHandle->pTxBuff, 3);				//计算CRC16,高低位对调过
	pFrame->crc16H = crc16 & 0xff;
	pFrame->crc16L = crc16>>8;
#if MODBUS_RTU_DBUG
	{
		uint16_t i;
		
		modbus_debug("\r\n<- MODBUS RTU TXD(%dB)(CRC:0x%04X):\r\n",5, crc16);
		for(i = 0;i < 5;i ++)
		{
			modbus_debug("0x%02X ",pHandle->pTxBuff[i]);
		}
		modbus_debug("\r\n");
	}
#endif	//MODBUS_RTU_DBUG
	
	pHandle->pSendData(pHandle->pTxBuff, 5);				//发送数据
	
	return true;
}


/*************************************************************************************************************************
* 函数			:	MRTU_ERROR MODBUS_SLAVE_FramesUnpack(MODBUS_HANDLE *pHandle,uint8_t SlaveAddr,uint8_t *pRxBuff, uint16_t DataLen, uint8_t *pFun)
* 功能			:	从机模式接收数据拆包
* 参数			:	pHandle:MODBUS句柄;SlaveAddr:从机地址;pRxBuff:接收数据缓冲区;DataLen:接收数据长度;pFun:来自主机的功能码
* 返回			:	MRTU_ERROR:状态,只有MRTU_OK:才是有效数据包
* 依赖			:	底层通信驱动
* 作者			:	cp1300@139.com
* 时间			:	2014-03-24
* 最后修改时间 	: 	2017-03-24
* 说明			: 	需要等数据接收完毕后拆包
					0:为广播地址
					2017-03-23：增加回调，抛离底层依赖
*************************************************************************************************************************/
MRTU_ERROR MODBUS_SLAVE_FramesUnpack(MODBUS_HANDLE *pHandle,uint8_t SlaveAddr,uint8_t *pRxBuff, uint16_t DataLen, uint8_t *pFun)
{
	uint16_t crc16;
	MRTU_READ_FRAME *pReadFrame;						//来自主机的读取数据帧格式
	MRTU_WRITE_MULT_FRAME *pWriteMultFrame;				//来自主机的写多个保持寄存器

	*pFun = 0xff;										//功能码无效
	if((pRxBuff[0] != SlaveAddr) && (pRxBuff[0] != MODBUS_BROAD_ADDR))
	{
		modbus_debug("地址不符,丢弃;目标地址:0x%02X;本机地址:0x%02X;\r\n", pRxBuff[0], SlaveAddr);
		return MRTU_ADDR_ERROR;
	}
	if(DataLen < MODBUS_MIN_RX_BYTE) return MRTU_LEN_ERROR;
	//对接受的数据进行CRC校验
	crc16 = MODBUS_CRC16(pRxBuff, DataLen-2);			//计算CRC16	
	
#if MODBUS_RTU_DBUG
	{
		uint16_t i;
		
		modbus_debug("\r\n-> MODBUS RTU RXD(%dB)(CRC:0x%04X):\r\n",DataLen,crc16);
		for(i = 0;i < DataLen;i ++)
		{
			modbus_debug("0x%02X ",pRxBuff[i]);
		}
		modbus_debug("\r\n");
	}
#endif	//MODBUS_RTU_DBUG
	
	pHandle->RxDataLen = DataLen;						//记录接受数据的长度
	if((pRxBuff[DataLen-1] == (crc16 >> 8)) && (pRxBuff[DataLen-2] == (crc16 & 0xff)))
	{
		//判断功能码
		switch(pRxBuff[1])
		{
			case MRTU_FUN_READ_HOLD		:				//0x03读保持寄存器,可读写寄存器为保持寄存器
			case MRTU_FUN_READ_INPUT	:				//0x04读输入寄存器,为只读寄存器	
			{
				pReadFrame = (MRTU_READ_FRAME *)pRxBuff;
				if((SWAP16(pReadFrame->RegNum) > 127) || (SWAP16(pReadFrame->RegNum) == 0))	
				{
					modbus_debug("读取寄存器数量错误,读取寄存器数量为:%d\r\n", SWAP16(pReadFrame->RegNum));
					if(pRxBuff[0] != MODBUS_BROAD_ADDR)	//非广播地址才返回
					{
						MODBUS_SLAVE_RetrunUnu(pHandle, pRxBuff[0], pRxBuff[1], MRTU_UNUS2);	//返回异常2
					}
					return MRTU_REGN_ERROR;				//寄存器数量错误
				}
				pHandle->ReadRegCnt ++;					//读取寄存器次数增加
			}break;
			case MRTU_FUN_WRITE	:pHandle->WriteRegCnt ++;break;		//0x06写单个保持寄存器
			case MRTU_FUN_MWRITE		:				//0x10写多个保持寄存器
			{
				pWriteMultFrame = (MRTU_WRITE_MULT_FRAME *)pRxBuff;
				if((SWAP16(pWriteMultFrame->RegNum) > 127) || (SWAP16(pWriteMultFrame->RegNum) == 0))	
				{
					modbus_debug("写寄存器数量错误,读取寄存器数量为:%d\r\n", SWAP16(pWriteMultFrame->RegNum));
					if(pRxBuff[0] != MODBUS_BROAD_ADDR)	//非广播地址才返回
					{
						MODBUS_SLAVE_RetrunUnu(pHandle, pRxBuff[0], pRxBuff[1], MRTU_UNUS2);	//返回异常2
					}
					return MRTU_REGN_ERROR;				//寄存器数量错误
				}
				else if(pWriteMultFrame->DataLen != (2*SWAP16(pWriteMultFrame->RegNum)))
				{
					modbus_debug("写寄存器数据长度错误,需要写入%d个寄存器,长度为:%dB,收到数据长度为:%dB\r\n", pWriteMultFrame->RegNum, 2*pWriteMultFrame->RegNum, pWriteMultFrame->DataLen);
					if(pRxBuff[0] != MODBUS_BROAD_ADDR)	//非广播地址才返回
					{
						MODBUS_SLAVE_RetrunUnu(pHandle, pRxBuff[0], pRxBuff[1], MRTU_UNUS3);	//返回异常3
					}
					return MRTU_REGN_ERROR;				//寄存器数量错误
				}
				pHandle->WriteRegCnt ++;				//主机写入寄存器次数增加
			}break;
			default:									//不支持的功能码,返回异常1
			{
				modbus_debug("不支持的操作码:0x%02X\r\n", pRxBuff[1]);
				if(pRxBuff[0] != MODBUS_BROAD_ADDR)		//非广播地址才返回
				{
					MODBUS_SLAVE_RetrunUnu(pHandle, pRxBuff[0], pRxBuff[1], MRTU_UNUS1);	//返回异常1
				}
				return MRTU_FUNR_ERROR;
			}
		}
		
		*pFun = pRxBuff[1];								//返回功能码
		return MRTU_OK;									//返回成功
	}
	else
	{
		modbus_debug("CRC校验错误,计算CRC为:0x%04X,返回CRC为:0x%04X\r\n",crc16,(uint16_t)(pRxBuff[DataLen-2]<<8)|pRxBuff[DataLen-1]);
		return MRTU_CRC_ERROR;							//返回CRC校验错误
	}
}






/*************************************************************************************************************************
* 函数			:	MRTU_ERROR MODBUS_SLAVE_ReturnReadReg(MODBUS_HANDLE *pHandle, READ_REG_TYPE RegType, uint8_t SlaveAddr, uint16_t RegAddr, uint8_t RegNum)
* 功能			:	从机返回主机读取的寄存器
* 参数			:	pHandle:MODBUS句柄;RegType:要读取的寄存器类型;SlaveAddr:从机地址;RegAddr:需读取的寄存器地址;RegNum:寄存器数量;
					返回的寄存器的值按照循序存放在pRegData中
* 返回			:	MRTU_ERROR:通信状态
* 依赖			:	底层通信驱动
* 作者			:	cp1300@139.com
* 时间			:	2014-03-24
* 最后修改时间 	: 	2017-03-23
* 说明			: 	MOUEBUS RTU主机读取从机的指定寄存器,可以为保持寄存器,也可以为输入寄存器,可以一次读取多个
					输入输出的数据都为小端模式
					注意:如果直接使用数据帧的寄存器数量以及地址,必须高地位交换
					2017-03-23：增加回调，抛离底层依赖
					2018-01-27：增加底层读写寄存器回调
*************************************************************************************************************************/
MRTU_ERROR MODBUS_SLAVE_ReturnReadReg(MODBUS_HANDLE *pHandle, READ_REG_TYPE RegType, uint8_t SlaveAddr, uint16_t RegAddr, uint8_t RegNum)
{
	MRTU_RETURN_FRAME *pFrame;		//返回数据帧格式
	uint16_t crc16;
	uint8_t i;
	uint16_t data;
	MRTU_UNUS Unus;
	
	if(pHandle == NULL) return MRTU_HANDLE_ERROR;	//句柄无效
	if((pHandle->ID != MODBUS_INIT_ID)||(pHandle->pTxBuff==NULL)) return MRTU_HANDLE_ERROR;	//2016-04-11增加防止modbus未初始化异常
	if((RegType != INPUT_REG) && (RegType != HOLD_REG)) return MRTU_FUNR_ERROR;				//寄存器类型错误
	if((RegNum > 127) || (RegNum == 0))	return MRTU_REGN_ERROR;								//寄存器数量错误
	if(pHandle->TxBuffSize < (3+2*RegNum+2)) return MRTU_OVER_ERROR;						//检查发送缓冲区
	pFrame = (MRTU_RETURN_FRAME *)pHandle->pTxBuff;
	//数据结构填充
	pFrame->addr = SlaveAddr;						//从机地址
	pFrame->fun = RegType;							//功能码,读取
	pFrame->DataLen = 2*RegNum;						//数据长度
	//循环写入要返回的数据
	for(i = 0;i < RegNum;i ++)
	{
		Unus = pHandle->pSingleRegReadWriteCallBack(RegAddr+i,&data,RegType,true);				//调用回调，读取数据
		switch(Unus)
		{
			case MRTU_NOT_UNUS	: break;//无异常
			default:					//有异常则返回对应的异常码，并退出通信
			{
				MODBUS_SLAVE_RetrunUnu(pHandle, SlaveAddr,  RegType, Unus);						//返回异常码
				switch (Unus)
				{
					case MRTU_UNUS1	:	return MRTU_UNUS1_ERROR;	//异常码1,无效的操作码
					case MRTU_UNUS2	:	return MRTU_UNUS2_ERROR;	//异常码2,无效的数据地址
					case MRTU_UNUS3	:	return MRTU_UNUS3_ERROR;	//异常码3,无效的数据值
					case MRTU_UNUS4	:	return MRTU_UNUS4_ERROR;	//异常码4,无效操作
					case MRTU_UNUS5	:	return MRTU_UNUS5_ERROR;	//异常码5
					case MRTU_UNUS6	:	return MRTU_UNUS6_ERROR;	//异常码6
					default: return MRTU_OTHER_ERROR;				//其它错误
				}
			}
		}
		
		pFrame->DataBuff[2*i] = data>>8;			//数据高位
		pFrame->DataBuff[2*i+1] = data&0xff;		//数据低位
	}
	crc16 = MODBUS_CRC16(pHandle->pTxBuff, 3+pFrame->DataLen);//计算CRC16
	pFrame->DataBuff[pFrame->DataLen] = crc16&0xff;	//数据发送交换过
	pFrame->DataBuff[pFrame->DataLen+1] = crc16>>8;	//数据发送交换过

#if MODBUS_RTU_DBUG
	{
		uint16_t i;
		
		modbus_debug("\r\n<- MODBUS RTU TXD(%dB)(CRC:0x%04X):\r\n",3+pFrame->DataLen+2,crc16);
		for(i = 0;i < 3+pFrame->DataLen+2;i ++)
		{
			modbus_debug("0x%02X ",pHandle->pTxBuff[i]);
		}
		modbus_debug("\r\n");
	}
#endif	//MODBUS_RTU_DBUG
	
	pHandle->pSendData(pHandle->pTxBuff, 3+pFrame->DataLen+2);	//发送数据

	return MRTU_OK;									//返回成功 
}










/*************************************************************************************************************************
* 函数			:	MRTU_ERROR MODBUS_SLAVE_ReturnWriteOneHoldReg(MODBUS_HANDLE *pHandle,uint8_t SlaveAddr, uint16_t RegAddr, uint16_t RegData)
* 功能			:	从机返回主机预置单个保持寄存器
* 参数			:	pHandle:MODBUS句柄;Fun:读取的功能码;SlaveAddr:从机地址;RegAddr:需读取的寄存器地址;RegData:返回寄存器的值
* 返回			:	MRTU_ERROR:通信状态
* 依赖			:	底层通信驱动
* 作者			:	cp1300@139.com
* 时间			:	2014-03-24
* 最后修改时间 	: 	2017-03-23
* 说明			: 	MOUEBUS RTU主机写单个寄存器成功后返回
					输入输出的数据都为小端模式
					注意:如果直接使用数据帧的寄存器数量以及地址,必须高地位交换
					2017-03-23：增加回调，抛离底层依赖
*************************************************************************************************************************/
MRTU_ERROR MODBUS_SLAVE_ReturnWriteOneHoldReg(MODBUS_HANDLE *pHandle,uint8_t SlaveAddr, uint16_t RegAddr, uint16_t RegData)
{
	MRTU_WRITE_FRAME *pFrame;						//返回数据帧格式
	
	if(pHandle == NULL) return MRTU_HANDLE_ERROR;	//句柄无效
	if((pHandle->ID != MODBUS_INIT_ID)||(pHandle->pTxBuff==NULL)) return MRTU_HANDLE_ERROR;	//2016-04-11增加防止modbus未初始化异常
	if(pHandle->TxBuffSize < 6) return MRTU_OVER_ERROR;	//检查发送缓冲区
	pFrame = (MRTU_WRITE_FRAME *)pHandle->pTxBuff;
	//数据结构填充
	pFrame->addr = SlaveAddr;						//从机地址
	pFrame->fun = MRTU_FUN_WRITE;					//功能码,预置单个寄存器
	pFrame->StartReg = SWAP16(RegAddr);				//寄存器地址
	pFrame->RegData = SWAP16(RegData);				//寄存器的值
	pFrame->crc16 = MODBUS_CRC16(pHandle->pTxBuff, 6);//计算CRC16

#if MODBUS_RTU_DBUG
	{
		uint16_t i;
		
		modbus_debug("\r\n<- MODBUS RTU TXD(%dB)(CRC:0x%04X):\r\n",8,pFrame->crc16);
		for(i = 0;i < 8;i ++)
		{
			modbus_debug("0x%02X ",pHandle->pTxBuff[i]);
		}
		modbus_debug("\r\n");
	}
#endif	//MODBUS_RTU_DBUG
	
	pHandle->pSendData(pHandle->pTxBuff, 8);		//发送数据

	return MRTU_OK;									//返回成功 
}







/*************************************************************************************************************************
* 函数			:	MRTU_ERROR MODBUS_SLAVE_ReturnWriteMultHoldReg(MODBUS_HANDLE *pHandle, uint8_t SlaveAddr, uint16_t RegAddr, uint8_t RegNum)
* 功能			:	从机返回主机预置多个保持寄存器
* 参数			:	pHandle:MODBUS句柄;SlaveAddr:从机地址;RegAddr:需读取的寄存器地址;RegNum:需要读取的寄存器数量
* 返回			:	MRTU_ERROR:通信状态
* 依赖			:	底层通信驱动
* 作者			:	cp1300@139.com
* 时间			:	2014-03-24
* 最后修改时间 	:	2017-03-23
* 说明			: 	MOUEBUS RTU主机写单个寄存器成功后返回
					输入输出的数据都为小端模式
					注意:如果直接使用数据帧的寄存器数量以及地址,必须高地位交换
					2017-03-23：增加回调，抛离底层依赖
*************************************************************************************************************************/
MRTU_ERROR MODBUS_SLAVE_ReturnWriteMultHoldReg(MODBUS_HANDLE *pHandle, uint8_t SlaveAddr, uint16_t RegAddr, uint16_t RegNum)
{
	MRTU_WRIT_EMULT_RFRAME *pFrame;					//返回数据帧格式

	if(pHandle == NULL) return MRTU_HANDLE_ERROR;	//句柄无效
	if((pHandle->ID != MODBUS_INIT_ID)||(pHandle->pTxBuff==NULL)) return MRTU_HANDLE_ERROR;	//2016-04-11增加防止modbus未初始化异常
	if((RegNum > 127) || (RegNum == 0))	return MRTU_REGN_ERROR;	//寄存器数量错误
	if(pHandle->TxBuffSize < 8) return MRTU_OVER_ERROR;			//检查发送缓冲区
	pFrame = (MRTU_WRIT_EMULT_RFRAME *)pHandle->pTxBuff;
	//数据结构填充
	pFrame->addr = SlaveAddr;						//从机地址
	pFrame->fun = MRTU_FUN_MWRITE;					//功能码,预置多个寄存器
	pFrame->StartReg = SWAP16(RegAddr);				//寄存器起始地址
	pFrame->RegNum = SWAP16(RegNum);				//寄存器数量
	pFrame->crc16 = MODBUS_CRC16(pHandle->pTxBuff, 6);	//计算CRC16
#if MODBUS_RTU_DBUG
	{
		uint16_t i;
		
		modbus_debug("\r\n<- MODBUS RTU TXD(%dB)(CRC:0x%04X):\r\n",8,pFrame->crc16);
		for(i = 0;i < 8;i ++)
		{
			modbus_debug("0x%02X ",pHandle->pTxBuff[i]);
		}
		modbus_debug("\r\n");
	}
#endif	//MODBUS_RTU_DBUG
	
	pHandle->pSendData(pHandle->pTxBuff, 8);	//发送数据

	return MRTU_OK;								//返回成功 
}




/*************************************************************************************************************************
* 函数			:	void MODBUS_SLAVE_ReadUnpack(MODBUS_HANDLE *pHandle, uint8_t *pRxBuff, MRTU_SLAVE_INFO *pFrameInfo)
* 功能			:	解析来自主机的读取寄存器命令
* 参数			:	pHandle:MODBUS句柄;pRxBuff:接收缓冲区，长度不进行验证；pFrameInfo:解析的信息结构
* 返回			:	MRTU_ERROR:通信状态
* 依赖			:	底层通信驱动
* 作者			:	cp1300@139.com
* 时间			:	2014-11-17
* 最后修改时间 	: 	2017-03-23
* 说明			: 	用于将MODBUS的大端模式解析为小端模式
					支持 MRTU_FUN_READ_HOLD,MRTU_FUN_READ_INPUT 命令解析
					不进行接收数据长度验证，这个会在调用次函数前进行验证的
					2017-03-23：增加回调，抛离底层依赖
*************************************************************************************************************************/
void MODBUS_SLAVE_ReadUnpack(MODBUS_HANDLE *pHandle, uint8_t *pRxBuff, MRTU_SLAVE_INFO *pFrameInfo)
{
	MRTU_READ_FRAME *pReadRegFrame;							//主机读取从机数据帧
	
	pReadRegFrame = (MRTU_READ_FRAME *)pRxBuff;
	pFrameInfo->SlaveAddr = pReadRegFrame->addr;			//从机地址
	pFrameInfo->fun = pReadRegFrame->fun;					//功能码
	pFrameInfo->StartReg = SWAP16(pReadRegFrame->StartReg);	//寄存器起始地址
	pFrameInfo->RegNum = SWAP16(pReadRegFrame->RegNum);		//寄存器数量
}




/*************************************************************************************************************************
* 函数			:	void MODBUS_SLAVE_WriteOneUnpack(MODBUS_HANDLE *pHandle, uint8_t *pRxBuff, MRTU_SLAVE_INFO *pFrameInfo, uint16_t *pData)
* 功能			:	解析来自主机的预置单个寄存器命令
* 参数			:	pHandle:MODBUS句柄;pRxBuff:接收缓冲区，长度不进行验证；pFrameInfo:解析的信息结构;pData:需要写入从机的值
* 返回			:	MRTU_ERROR:通信状态
* 依赖			:	底层通信驱动
* 作者			:	cp1300@139.com
* 时间			:	2014-11-17
* 最后修改时间 	: 	2014-11-17
* 说明			: 	用于将MODBUS的大端模式解析为小端模式
					支持 MRTU_FUN_WRITE 命令解析
					不进行接收数据长度验证，这个会在调用次函数前进行验证的
					2017-03-23：增加回调，抛离底层依赖
*************************************************************************************************************************/
void MODBUS_SLAVE_WriteOneUnpack(MODBUS_HANDLE *pHandle, uint8_t *pRxBuff, MRTU_SLAVE_INFO *pFrameInfo, uint16_t *pData)
{
	MRTU_WRITE_FRAME *pWriteRegFrame;							//主机预置单个保持寄存器
	
	pWriteRegFrame = (MRTU_WRITE_FRAME *)pRxBuff;
	pFrameInfo->SlaveAddr = pWriteRegFrame->addr;				//从机地址
	pFrameInfo->fun = pWriteRegFrame->fun;						//功能码
	pFrameInfo->StartReg = SWAP16(pWriteRegFrame->StartReg);	//寄存器起始地址
	pFrameInfo->RegNum = 1;										//寄存器数量
	*pData = SWAP16(pWriteRegFrame->RegData);					//需要写入的寄存器的值
}




/*************************************************************************************************************************
* 函数			:	void MODBUS_SLAVE_WriteMultUnpack(MODBUS_HANDLE *pHandle, uint8_t *pRxBuff, MRTU_SLAVE_INFO *pFrameInfo, uint8_t **pDataBuff)
* 功能			:	解析来自主机的预置多个寄存器命令
* 参数			:	pHandle:MODBUS句柄;pRxBuff:接收缓冲区，长度不进行验证;pFrameInfo:解析的信息结构;pDataBuff:原始的写入数据区（高低位交换过）
* 返回			:	MRTU_ERROR:通信状态
* 依赖			:	底层通信驱动
* 作者			:	cp1300@139.com
* 时间			:	2014-11-17
* 最后修改时间 	: 	2017-03-23
* 说明			: 	用于将MODBUS的大端模式解析为小端模式
					支持 MRTU_FUN_MWRITE 命令解析
					不进行接收数据长度验证，这个会在调用次函数前进行验证的
					2017-03-23：增加回调，抛离底层依赖
					2018-01-28：修改直接返回延时的数据包指针，降低内存消耗
*************************************************************************************************************************/
void MODBUS_SLAVE_WriteMultUnpack(MODBUS_HANDLE *pHandle, uint8_t *pRxBuff, MRTU_SLAVE_INFO *pFrameInfo, uint8_t **pDataBuff)
{
	MRTU_WRITE_MULT_FRAME *pWriteMultRegFrame;						//主机预置多个保持寄存器
	uint8_t MaxRegCnt;
	//uint8_t i;
	
	pWriteMultRegFrame = (MRTU_WRITE_MULT_FRAME *)pRxBuff;
	pFrameInfo->SlaveAddr = pWriteMultRegFrame->addr;				//从机地址
	pFrameInfo->fun = pWriteMultRegFrame->fun;						//功能码
	pFrameInfo->StartReg = SWAP16(pWriteMultRegFrame->StartReg);	//寄存器起始地址
	pFrameInfo->RegNum = SWAP16(pWriteMultRegFrame->RegNum);		//寄存器数量
	//需要写入的寄存器的值
	MaxRegCnt = (pHandle->RxDataLen-8)/2;								//计算理论最大写入的寄存器数量
	if(pFrameInfo->RegNum > MaxRegCnt) pFrameInfo->RegNum = MaxRegCnt;	//限制寄存器数量不能超过系统支持的数量
	*pDataBuff = pWriteMultRegFrame->DataBuff;							//直接返回指针
	
	/*for(i = 0;i < pFrameInfo->RegNum;i ++)
	{
		pDataBuff[i] = pWriteMultRegFrame->DataBuff[2*i];
		pDataBuff[i] <<= 8;
		pDataBuff[i] |= pWriteMultRegFrame->DataBuff[2*i+1];
	}*/	
	
}
#endif //MODBUS_RTU_SLAVE



 /*******************************************************************************
 *函数名称：CRC16
 *函数功能：CRC16效验函数
 *参数说明：*p效验帧的指针   帧长 datalen ，除了校验位
 *返 回 值：效验字
 *注意事项：多项式码0xA001,输出结果为大端模式
 *******************************************************************************/
uint16_t MODBUS_CRC16(unsigned char *p, unsigned short datalen)
{
    unsigned char CRC16Lo,CRC16Hi,CL,CH,SaveHi,SaveLo;
    unsigned short i,Flag;

    CRC16Lo = 0xFF;     CRC16Hi = 0xFF;
    CL = 0x01;          CH = 0xA0;
    for(i = 0;i < datalen; i++)
    {
        CRC16Lo ^= *(p+i);                  //每一个数据与CRC寄存器进行异或
        for(Flag = 0; Flag < 8; Flag++)
        {
            SaveHi = CRC16Hi;  SaveLo = CRC16Lo;
            CRC16Hi >>= 1; CRC16Lo >>= 1;   //高位右移一位，低位右移一位
            if((SaveHi & 0x01) == 0x01)     //如果高位字节最后一位为1
            CRC16Lo  |=0x80 ;     			//则低位字节右移后前面补1否则自动补0
            if((SaveLo & 0x01) == 0x01)     //如果LSB为1，则与多项式码进行异或
            { CRC16Hi ^= CH;  CRC16Lo ^= CL; }
        }
    }
    return (unsigned short)(CRC16Hi<<8)|CRC16Lo;
}


/*
//MODBUS CRC16计算
//结果为大端模式
BIG_U16 MODBUS_CRC16( uint8_t * pucFrame, uint16_t usLen )
{
	static const uint8_t aucCRCHi[] = {
    0x00, 0xC1, 0x81, 0x40, 0x01, 0xC0, 0x80, 0x41, 0x01, 0xC0, 0x80, 0x41,
    0x00, 0xC1, 0x81, 0x40, 0x01, 0xC0, 0x80, 0x41, 0x00, 0xC1, 0x81, 0x40,
    0x00, 0xC1, 0x81, 0x40, 0x01, 0xC0, 0x80, 0x41, 0x01, 0xC0, 0x80, 0x41,
    0x00, 0xC1, 0x81, 0x40, 0x00, 0xC1, 0x81, 0x40, 0x01, 0xC0, 0x80, 0x41,
    0x00, 0xC1, 0x81, 0x40, 0x01, 0xC0, 0x80, 0x41, 0x01, 0xC0, 0x80, 0x41,
    0x00, 0xC1, 0x81, 0x40, 0x01, 0xC0, 0x80, 0x41, 0x00, 0xC1, 0x81, 0x40,
    0x00, 0xC1, 0x81, 0x40, 0x01, 0xC0, 0x80, 0x41, 0x00, 0xC1, 0x81, 0x40,
    0x01, 0xC0, 0x80, 0x41, 0x01, 0xC0, 0x80, 0x41, 0x00, 0xC1, 0x81, 0x40,
    0x00, 0xC1, 0x81, 0x40, 0x01, 0xC0, 0x80, 0x41, 0x01, 0xC0, 0x80, 0x41,
    0x00, 0xC1, 0x81, 0x40, 0x01, 0xC0, 0x80, 0x41, 0x00, 0xC1, 0x81, 0x40,
    0x00, 0xC1, 0x81, 0x40, 0x01, 0xC0, 0x80, 0x41, 0x01, 0xC0, 0x80, 0x41,
    0x00, 0xC1, 0x81, 0x40, 0x00, 0xC1, 0x81, 0x40, 0x01, 0xC0, 0x80, 0x41, 
    0x00, 0xC1, 0x81, 0x40, 0x01, 0xC0, 0x80, 0x41, 0x01, 0xC0, 0x80, 0x41,
    0x00, 0xC1, 0x81, 0x40, 0x00, 0xC1, 0x81, 0x40, 0x01, 0xC0, 0x80, 0x41, 
    0x01, 0xC0, 0x80, 0x41, 0x00, 0xC1, 0x81, 0x40, 0x01, 0xC0, 0x80, 0x41,
    0x00, 0xC1, 0x81, 0x40, 0x00, 0xC1, 0x81, 0x40, 0x01, 0xC0, 0x80, 0x41,
    0x00, 0xC1, 0x81, 0x40, 0x01, 0xC0, 0x80, 0x41, 0x01, 0xC0, 0x80, 0x41, 
    0x00, 0xC1, 0x81, 0x40, 0x01, 0xC0, 0x80, 0x41, 0x00, 0xC1, 0x81, 0x40,
    0x00, 0xC1, 0x81, 0x40, 0x01, 0xC0, 0x80, 0x41, 0x01, 0xC0, 0x80, 0x41,
    0x00, 0xC1, 0x81, 0x40, 0x00, 0xC1, 0x81, 0x40, 0x01, 0xC0, 0x80, 0x41,
    0x00, 0xC1, 0x81, 0x40, 0x01, 0xC0, 0x80, 0x41, 0x01, 0xC0, 0x80, 0x41,
    0x00, 0xC1, 0x81, 0x40
	};

	static const uint8_t aucCRCLo[] = {
    0x00, 0xC0, 0xC1, 0x01, 0xC3, 0x03, 0x02, 0xC2, 0xC6, 0x06, 0x07, 0xC7,
    0x05, 0xC5, 0xC4, 0x04, 0xCC, 0x0C, 0x0D, 0xCD, 0x0F, 0xCF, 0xCE, 0x0E,
    0x0A, 0xCA, 0xCB, 0x0B, 0xC9, 0x09, 0x08, 0xC8, 0xD8, 0x18, 0x19, 0xD9,
    0x1B, 0xDB, 0xDA, 0x1A, 0x1E, 0xDE, 0xDF, 0x1F, 0xDD, 0x1D, 0x1C, 0xDC,
    0x14, 0xD4, 0xD5, 0x15, 0xD7, 0x17, 0x16, 0xD6, 0xD2, 0x12, 0x13, 0xD3,
    0x11, 0xD1, 0xD0, 0x10, 0xF0, 0x30, 0x31, 0xF1, 0x33, 0xF3, 0xF2, 0x32,
    0x36, 0xF6, 0xF7, 0x37, 0xF5, 0x35, 0x34, 0xF4, 0x3C, 0xFC, 0xFD, 0x3D,
    0xFF, 0x3F, 0x3E, 0xFE, 0xFA, 0x3A, 0x3B, 0xFB, 0x39, 0xF9, 0xF8, 0x38, 
    0x28, 0xE8, 0xE9, 0x29, 0xEB, 0x2B, 0x2A, 0xEA, 0xEE, 0x2E, 0x2F, 0xEF,
    0x2D, 0xED, 0xEC, 0x2C, 0xE4, 0x24, 0x25, 0xE5, 0x27, 0xE7, 0xE6, 0x26,
    0x22, 0xE2, 0xE3, 0x23, 0xE1, 0x21, 0x20, 0xE0, 0xA0, 0x60, 0x61, 0xA1,
    0x63, 0xA3, 0xA2, 0x62, 0x66, 0xA6, 0xA7, 0x67, 0xA5, 0x65, 0x64, 0xA4,
    0x6C, 0xAC, 0xAD, 0x6D, 0xAF, 0x6F, 0x6E, 0xAE, 0xAA, 0x6A, 0x6B, 0xAB, 
    0x69, 0xA9, 0xA8, 0x68, 0x78, 0xB8, 0xB9, 0x79, 0xBB, 0x7B, 0x7A, 0xBA,
    0xBE, 0x7E, 0x7F, 0xBF, 0x7D, 0xBD, 0xBC, 0x7C, 0xB4, 0x74, 0x75, 0xB5,
    0x77, 0xB7, 0xB6, 0x76, 0x72, 0xB2, 0xB3, 0x73, 0xB1, 0x71, 0x70, 0xB0,
    0x50, 0x90, 0x91, 0x51, 0x93, 0x53, 0x52, 0x92, 0x96, 0x56, 0x57, 0x97,
    0x55, 0x95, 0x94, 0x54, 0x9C, 0x5C, 0x5D, 0x9D, 0x5F, 0x9F, 0x9E, 0x5E,
    0x5A, 0x9A, 0x9B, 0x5B, 0x99, 0x59, 0x58, 0x98, 0x88, 0x48, 0x49, 0x89,
    0x4B, 0x8B, 0x8A, 0x4A, 0x4E, 0x8E, 0x8F, 0x4F, 0x8D, 0x4D, 0x4C, 0x8C,
    0x44, 0x84, 0x85, 0x45, 0x87, 0x47, 0x46, 0x86, 0x82, 0x42, 0x43, 0x83,
    0x41, 0x81, 0x80, 0x40
	};

    uint8_t           ucCRCHi = 0xFF;
    uint8_t           ucCRCLo = 0xFF;
    int             iIndex;
	

    while( usLen-- )
    {
        iIndex = ucCRCLo ^ *( pucFrame++ );
        ucCRCLo = ( uint8_t )( ucCRCHi ^ aucCRCHi[iIndex] );
        ucCRCHi = aucCRCLo[iIndex];
    }
    return ( uint16_t )( ucCRCHi << 8 | ucCRCLo );
}

*/


/*************************************************************************************************************************
* 函数	:	void MODBUS_32TO16(uint16_t *Out16H, uint16_t *Out16L, uint32_t In32)
* 功能	:	将32bit数据拆分为高低16位,并且使用大端模式,兼容MODBUS
* 参数	:	Out16H:拆分的高16位,大端模式;Out16L:拆分的低16位,大端模式;In32:需要拆分的数据,小端模式,兼容STM32
* 返回	:	无
* 依赖	:	无
* 作者	:	cp1300@139.com
* 时间	:	2014-05-27
* 最后修改时间 : 2014-05-27
* 说明	: 	将STM32 32位数据拆分为兼容MODBUS 大端模式
*************************************************************************************************************************/
void MODBUS_32TO16(uint16_t *Out16H, uint16_t *Out16L, uint32_t In32)
{
	*Out16H = SWAP16(In32 >> 16);
	*Out16L = SWAP16(In32 & 0xffff);
}


/*************************************************************************************************************************
* 函数	:	uint32_t MODBUS_16TO32(uint16_t In16H, uint16_t In16L)
* 功能	:	将MODBUS高低16位转换为小端模式的32位数
* 参数	:	In16H:大端模式的高16位数;In16L:大端模式的低16位数
* 返回	:	32bit的整形数据
* 依赖	:	无
* 作者	:	cp1300@139.com
* 时间	:	2014-05-27
* 最后修改时间 : 2014-05-27
* 说明	: 	将MODBUS的2个16bit寄存器组成一个兼容STM32的32bit整形数
*************************************************************************************************************************/
uint32_t MODBUS_16TO32(uint16_t In16H, uint16_t In16L)
{
	uint32_t temp;
	
	temp = SWAP16(In16H);
	temp <<= 16;
	temp |= SWAP16(In16L);
	
	return temp;
}

uint16_t stEventRead(MODBUS_HANDLE *pHandle,uint8_t SlaveAddr,uint8_t Num, void *pRegData,uint16_t* retLen){
	MRTU_SENSOR_FRAME *pFrame;						//发送数据帧格式
	MRTU_SENSOR_RETURN_FRAME *pReFrame;					//返回数据帧格式
	MRTU_UNU_FRAME	*pUnuFrame;						//返回的异常数据帧格式
	uint16_t crc16;
	uint32_t TimeDelay = 0;								//用于计算数据接收延时
	int len;
	uint8_t *pRxBuff;									//接收数据缓冲区指针
	
	if(pHandle == NULL) return MRTU_HANDLE_ERROR;	//句柄无效
	if((pHandle->ID != MODBUS_INIT_ID)||(pHandle->pTxBuff==NULL)) return MRTU_HANDLE_ERROR;	//2016-04-11增加防止modbus未初始化异常
	if(pHandle->TxBuffSize < 8) return MRTU_OVER_ERROR;	//检查发送缓冲区
	pFrame = (MRTU_SENSOR_FRAME *)pHandle->pTxBuff;
	//数据结构填充
	pFrame->addr = SlaveAddr;           //从机地址
	pFrame->fun = MRTU_FUN_SENSOR;     //功能码,读取
	pFrame->Sub = 0x10; //寄存器起始地址
 	pFrame->Num = Num;						//需要读取的寄存器数量,1	
	crc16 = MODBUS_CRC16(pHandle->pTxBuff, 4);		//计算CRC16
	pFrame->CRC16 = crc16;							//crc16

#if MODBUS_RTU_DBUG
	{
		uint16_t i;
		
		modbus_debug("\r\n<- MODBUS RTU TXD(%dB)(CRC:0x%04X):\r\n",8,crc16);
		for(i = 0;i < 8;i ++)
		{
			modbus_debug("0x%02X ",pHandle->pTxBuff[i]);
		}
		modbus_debug("\r\n");
	}
#endif	//MODBUS_RTU_DBUG
	
	pHandle->pSendData(pHandle->pTxBuff, 4+2);		//发送数据
	TimeDelay = 8*pHandle->TxByteTimeUs;			//计算发送所需时间，进行延时
	TimeDelay/=1000;								//转换为ms
	TimeDelay += (0x00==TimeDelay%1000 ? 0:1);
	pHandle->pDelayMS(TimeDelay);					//等待发送完毕，防止通信帧结束时产生干扰
	pHandle->pClearRxData();						//清除接收缓冲区
	//等待数据返回
	len = pHandle->pReadData(&pRxBuff, 10, pHandle->RxTimeOutMs, &pHandle->ReturnTimeMs);	//接收数据
	if(len <= 0) 									//没有接收到数据
	{	
		modbus_debug("接收超时(%dms)!\r\n",pHandle->RxTimeOutMs);	//接收数据超时
		pHandle->ReturnTimeMs = 0xffff;				//接收时间无效
		return MRTU_TIME_OUT;						//返回超时
	}

#if MODBUS_RTU_DBUG
	{
		uint16_t i;
		
		modbus_debug("\r\n-> MODBUS RTU RXD(%dB)(ping:%dms):\r\n",len,pHandle->ReturnTimeMs);
		for(i = 0;i < len;i ++)
		{
			modbus_debug("0x%02X ", pRxBuff[i]);
		}
		modbus_debug("\r\n");
	}
#endif	//MODBUS_RTU_DBUG
	if(len < MODBUS_MIN_RX_BYTE)
	{
		modbus_debug("返回数据长度错误\r\n");
		return MRTU_LEN_ERROR;
	}
	pReFrame = (MRTU_SENSOR_RETURN_FRAME *)pRxBuff;
	//检查地址
	if(pReFrame->addr != SlaveAddr)
	{
		modbus_debug("地址错误,目标地址为:0x%02X,返回地址为:0x%02X\r\n",SlaveAddr, pReFrame->addr);
		return MRTU_ADDR_ERROR;
	}
	//对接受的数据进行CRC校验
	crc16 = MODBUS_CRC16(pRxBuff, len-2);					//计算CRC16
	if((pRxBuff[len-1] != (crc16 >> 8)) || (pRxBuff[len-2] != (crc16 & 0xff)))
	{
		modbus_debug("CRC校验错误,计算CRC为:0x%04X,返回CRC为:0x%04X\r\n",crc16,(uint16_t)(pRxBuff[len-2]<<8)|pRxBuff[len-1]);
		return MRTU_CRC_ERROR;								//返回CRC校验错误
	}
	//返回的功能码不一致
	if(pReFrame->fun != (uint8_t)MRTU_FUN_SENSOR)
	{
		pUnuFrame = (MRTU_UNU_FRAME *)pRxBuff;				//异常数据帧
		if(pUnuFrame->ErrorFun == ((uint8_t)MRTU_FUN_SENSOR|0x80))		//返回有异常
		{
			modbus_debug("返回异常,异常码%d\r\n", pUnuFrame->unu);
			switch(pUnuFrame->unu)
			{
				case 1: return MRTU_UNUS1_ERROR;			//异常码1
				case 2: return MRTU_UNUS2_ERROR;			//异常码2
				case 3: return MRTU_UNUS3_ERROR;			//异常码3
				case 4: return MRTU_UNUS4_ERROR;			//异常码4
				case 5: return MRTU_UNUS5_ERROR;			//异常码5
				case 6: return MRTU_UNUS6_ERROR;			//异常码6
				default: return MRTU_OTHER_ERROR;
			}
		}
		else
		{
			modbus_debug("返回错误,返回功能码为0x%02X\r\n", pReFrame->fun);
			return MRTU_FUNR_ERROR;
		}
	}
	//判断数据长度
	if(pReFrame->sub != 0x10)
	{
		modbus_debug("返回数据SUB错误\r\n");
		return MRTU_UNUS5_ERROR;    //返回数据长度错误
	}
	//获取返回的寄存器的值
    {
        uint8_t idx = 0;
        for(idx=0; idx<len; idx++){
            *(idx + (uint8_t *)pRegData) =pRxBuff[idx];
        }
        *retLen = len;
    }
	pHandle->ReadRegCnt ++;     //读取寄存器次数增加
	
	return MRTU_OK;             //返回成功 
}

uint16_t stStatusRead(MODBUS_HANDLE *pHandle,uint8_t SlaveAddr,uint8_t Num,uint8_t data0,uint8_t sensorAddr,void *pRegData,uint16_t* retLen){
	MRTU_ST_STATUS_FRAME *pFrame;						//发送数据帧格式
	MRTU_SENSOR_RETURN_FRAME *pReFrame;					//返回数据帧格式
	MRTU_UNU_FRAME	*pUnuFrame;						//返回的异常数据帧格式
	uint16_t crc16;
	uint32_t TimeDelay = 0;								//用于计算数据接收延时
	int len;
	uint8_t *pRxBuff;									//接收数据缓冲区指针
	
	if(pHandle == NULL) return MRTU_HANDLE_ERROR;	//句柄无效
	if((pHandle->ID != MODBUS_INIT_ID)||(pHandle->pTxBuff==NULL)) return MRTU_HANDLE_ERROR;	//2016-04-11增加防止modbus未初始化异常
	if(pHandle->TxBuffSize < 8) return MRTU_OVER_ERROR;	//检查发送缓冲区
	pFrame = (MRTU_ST_STATUS_FRAME *)pHandle->pTxBuff;
	//数据结构填充
	pFrame->addr = SlaveAddr;           //从机地址
	pFrame->fun = MRTU_FUN_SENSOR;      //功能码,读取
	pFrame->Sub = 0x90;                 //寄存器起始地址
 	pFrame->Num = Num;                  //需要读取的寄存器数量,1	
    pFrame->cmd = 0x38;                 //读状态
    pFrame->data0 = data0;
    pFrame->data1 = sensorAddr;
	crc16 = MODBUS_CRC16(pHandle->pTxBuff, 7);		//计算CRC16
	pFrame->CRC16 = crc16;							//crc16

#if MODBUS_RTU_DBUG
	{
		uint16_t i;
		
		modbus_debug("\r\n<- MODBUS RTU TXD(%dB)(CRC:0x%04X):\r\n",8,crc16);
		for(i = 0;i < 8;i ++)
		{
			modbus_debug("0x%02X ",pHandle->pTxBuff[i]);
		}
		modbus_debug("\r\n");
	}
#endif	//MODBUS_RTU_DBUG
	
	pHandle->pSendData(pHandle->pTxBuff, 7+2);		//发送数据
	TimeDelay = 8*pHandle->TxByteTimeUs;			//计算发送所需时间，进行延时
	TimeDelay/=1000;								//转换为ms
	TimeDelay += (0x00==TimeDelay%1000 ? 0:1);
	pHandle->pDelayMS(TimeDelay);					//等待发送完毕，防止通信帧结束时产生干扰
	pHandle->pClearRxData();						//清除接收缓冲区
	//等待数据返回
	len = pHandle->pReadData(&pRxBuff, 10, pHandle->RxTimeOutMs, &pHandle->ReturnTimeMs);	//接收数据
	if(len <= 0) 									//没有接收到数据
	{	
		modbus_debug("接收超时(%dms)!\r\n",pHandle->RxTimeOutMs);	//接收数据超时
		pHandle->ReturnTimeMs = 0xffff;				//接收时间无效
		return MRTU_TIME_OUT;						//返回超时
	}

#if MODBUS_RTU_DBUG
	{
		uint16_t i;
		
		modbus_debug("\r\n-> MODBUS RTU RXD(%dB)(ping:%dms):\r\n",len,pHandle->ReturnTimeMs);
		for(i = 0;i < len;i ++)
		{
			modbus_debug("0x%02X ", pRxBuff[i]);
		}
		modbus_debug("\r\n");
	}
#endif	//MODBUS_RTU_DBUG
	if(len < MODBUS_MIN_RX_BYTE)
	{
		modbus_debug("返回数据长度错误\r\n");
		return MRTU_LEN_ERROR;
	}
	pReFrame = (MRTU_SENSOR_RETURN_FRAME *)pRxBuff;
	//检查地址
	if(pReFrame->addr != SlaveAddr)
	{
		modbus_debug("地址错误,目标地址为:0x%02X,返回地址为:0x%02X\r\n",SlaveAddr, pReFrame->addr);
		return MRTU_ADDR_ERROR;
	}
	//对接受的数据进行CRC校验
	crc16 = MODBUS_CRC16(pRxBuff, len-2);					//计算CRC16
	if((pRxBuff[len-1] != (crc16 >> 8)) || (pRxBuff[len-2] != (crc16 & 0xff)))
	{
		modbus_debug("CRC校验错误,计算CRC为:0x%04X,返回CRC为:0x%04X\r\n",crc16,(uint16_t)(pRxBuff[len-2]<<8)|pRxBuff[len-1]);
		return MRTU_CRC_ERROR;								//返回CRC校验错误
	}
	//返回的功能码不一致
	if(pReFrame->fun != (uint8_t)MRTU_FUN_SENSOR)
	{
		pUnuFrame = (MRTU_UNU_FRAME *)pRxBuff;				//异常数据帧
		if(pUnuFrame->ErrorFun == ((uint8_t)MRTU_FUN_SENSOR|0x80))		//返回有异常
		{
			modbus_debug("返回异常,异常码%d\r\n", pUnuFrame->unu);
			switch(pUnuFrame->unu)
			{
				case 1: return MRTU_UNUS1_ERROR;			//异常码1
				case 2: return MRTU_UNUS2_ERROR;			//异常码2
				case 3: return MRTU_UNUS3_ERROR;			//异常码3
				case 4: return MRTU_UNUS4_ERROR;			//异常码4
				case 5: return MRTU_UNUS5_ERROR;			//异常码5
				case 6: return MRTU_UNUS6_ERROR;			//异常码6
				default: return MRTU_OTHER_ERROR;
			}
		}
		else
		{
			modbus_debug("返回错误,返回功能码为0x%02X\r\n", pReFrame->fun);
			return MRTU_FUNR_ERROR;
		}
	}
	//判断数据长度
	if(pReFrame->sub != 0x90)
	{
		modbus_debug("返回数据SUB错误\r\n");
		return MRTU_UNUS5_ERROR;    //返回数据长度错误
	}
	//获取返回的寄存器的值
    {
        uint8_t idx = 0;
        for(idx=0; idx<len; idx++){
            *(idx + (uint8_t *)pRegData) =pRxBuff[idx];
        }
        *retLen = len;
    }
	pHandle->ReadRegCnt ++;     //读取寄存器次数增加
	
	return MRTU_OK;             //返回成功 
}


uint16_t stSenserCommand(MODBUS_HANDLE *pHandle,uint8_t SlaveAddr,uint8_t subCmd,uint8_t subData,void *pRegData,uint16_t* retLen){
	MRTU_SENSOR_FRAME *pFrame;						//发送数据帧格式
	MRTU_SENSOR_RETURN_FRAME *pReFrame;					//返回数据帧格式
	MRTU_UNU_FRAME	*pUnuFrame;						//返回的异常数据帧格式
	uint16_t crc16;
	uint32_t TimeDelay = 0;								//用于计算数据接收延时
	int len;
	uint8_t *pRxBuff;									//接收数据缓冲区指针
	
	if(pHandle == NULL) return MRTU_HANDLE_ERROR;	//句柄无效
	if((pHandle->ID != MODBUS_INIT_ID)||(pHandle->pTxBuff==NULL)) return MRTU_HANDLE_ERROR;	//2016-04-11增加防止modbus未初始化异常
	if(pHandle->TxBuffSize < 8) return MRTU_OVER_ERROR;	//检查发送缓冲区
	pFrame = (MRTU_SENSOR_FRAME *)pHandle->pTxBuff;
	//数据结构填充
	pFrame->addr = SlaveAddr;           //从机地址
	pFrame->fun = MRTU_FUN_SENSOR;      //功能码,读取
	pFrame->Sub = subCmd;                 //寄存器起始地址
 	pFrame->Num = subData;                  //需要读取的寄存器数量,1	
	crc16 = MODBUS_CRC16(pHandle->pTxBuff, 4);		//计算CRC16
	pFrame->CRC16 = crc16;							//crc16

#if MODBUS_RTU_DBUG
	{
		uint16_t i;
		
		modbus_debug("\r\n<- MODBUS RTU TXD(%dB)(CRC:0x%04X):\r\n",8,crc16);
		for(i = 0;i < 8;i ++)
		{
			modbus_debug("0x%02X ",pHandle->pTxBuff[i]);
		}
		modbus_debug("\r\n");
	}
#endif	//MODBUS_RTU_DBUG
	
	pHandle->pSendData(pHandle->pTxBuff, 4+2);		//发送数据
	TimeDelay = 8*pHandle->TxByteTimeUs;			//计算发送所需时间，进行延时
	TimeDelay/=1000;								//转换为ms
	TimeDelay += (0x00==TimeDelay%1000 ? 0:1);
	pHandle->pDelayMS(TimeDelay);					//等待发送完毕，防止通信帧结束时产生干扰
	pHandle->pClearRxData();						//清除接收缓冲区
	//等待数据返回
	len = pHandle->pReadData(&pRxBuff, 10, pHandle->RxTimeOutMs, &pHandle->ReturnTimeMs);	//接收数据
	if(len <= 0) 									//没有接收到数据
	{	
		modbus_debug("接收超时(%dms)!\r\n",pHandle->RxTimeOutMs);	//接收数据超时
		pHandle->ReturnTimeMs = 0xffff;				//接收时间无效
		return MRTU_TIME_OUT;						//返回超时
	}

#if MODBUS_RTU_DBUG
	{
		uint16_t i;
		
		modbus_debug("\r\n-> MODBUS RTU RXD(%dB)(ping:%dms):\r\n",len,pHandle->ReturnTimeMs);
		for(i = 0;i < len;i ++)
		{
			modbus_debug("0x%02X ", pRxBuff[i]);
		}
		modbus_debug("\r\n");
	}
#endif	//MODBUS_RTU_DBUG
	if(len < MODBUS_MIN_RX_BYTE)
	{
		modbus_debug("返回数据长度错误\r\n");
		return MRTU_LEN_ERROR;
	}
	pReFrame = (MRTU_SENSOR_RETURN_FRAME *)pRxBuff;
	//检查地址
	if(pReFrame->addr != SlaveAddr)
	{
		modbus_debug("地址错误,目标地址为:0x%02X,返回地址为:0x%02X\r\n",SlaveAddr, pReFrame->addr);
		return MRTU_ADDR_ERROR;
	}
	//对接受的数据进行CRC校验
	crc16 = MODBUS_CRC16(pRxBuff, len-2);					//计算CRC16
	if((pRxBuff[len-1] != (crc16 >> 8)) || (pRxBuff[len-2] != (crc16 & 0xff)))
	{
		modbus_debug("CRC校验错误,计算CRC为:0x%04X,返回CRC为:0x%04X\r\n",crc16,(uint16_t)(pRxBuff[len-2]<<8)|pRxBuff[len-1]);
		return MRTU_CRC_ERROR;								//返回CRC校验错误
	}
	//返回的功能码不一致
	if(pReFrame->fun != (uint8_t)MRTU_FUN_SENSOR)
	{
		pUnuFrame = (MRTU_UNU_FRAME *)pRxBuff;				//异常数据帧
		if(pUnuFrame->ErrorFun == ((uint8_t)MRTU_FUN_SENSOR|0x80))		//返回有异常
		{
			modbus_debug("返回异常,异常码%d\r\n", pUnuFrame->unu);
			switch(pUnuFrame->unu)
			{
				case 1: return MRTU_UNUS1_ERROR;			//异常码1
				case 2: return MRTU_UNUS2_ERROR;			//异常码2
				case 3: return MRTU_UNUS3_ERROR;			//异常码3
				case 4: return MRTU_UNUS4_ERROR;			//异常码4
				case 5: return MRTU_UNUS5_ERROR;			//异常码5
				case 6: return MRTU_UNUS6_ERROR;			//异常码6
				default: return MRTU_OTHER_ERROR;
			}
		}
		else
		{
			modbus_debug("返回错误,返回功能码为0x%02X\r\n", pReFrame->fun);
			return MRTU_FUNR_ERROR;
		}
	}
	//判断数据长度
	if(pReFrame->sub != subCmd)
	{
		modbus_debug("返回数据SUB错误\r\n");
		return MRTU_UNUS5_ERROR;    //返回数据长度错误
	}
	//获取返回的寄存器的值
    {
        uint8_t idx = 0;
        for(idx=0; idx<len; idx++){
            *(idx + (uint8_t *)pRegData) =pRxBuff[idx];
        }
        *retLen = len;
    }
	pHandle->ReadRegCnt ++;     //读取寄存器次数增加
	
	return MRTU_OK;             //返回成功 
}


