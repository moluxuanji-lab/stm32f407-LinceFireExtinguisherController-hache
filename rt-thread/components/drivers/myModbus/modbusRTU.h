/*************************************************************************************************************
 * 文件名:		MODBUS_RTU.c
 * 功能:		MODBUS_RTU通信协议层
 * 作者:		cp1300@139.com
 * 创建时间:	2014-03-24
 * 最后修改时间:2015-07-02
 * 详细:		MODBUS RTU通信协议层
				2015-04-27：添加发送延时，防止通信帧结束时产生干扰
				2017-03-23：增加回调，抛离底层依赖
				2018-01-28：修改直接返回延时的数据包指针，降低内存消耗
*************************************************************************************************************/
#ifndef _MODBUS_RTU_H_
#define _MODBUS_RTU_H_
#include <stdbool.h>


/***********************配置相关************************/
#define MODBUS_RTU_HOST     1       //1:开启主机模式;0:关闭主机模式
#define MODBUS_RTU_SLAVE    1       //1:开启从机模式;0:关闭从机模式
#define MODBUS_BROAD_ADDR   255     //广播地址,不带返回
#define MODBUS_MIN_RX_BYTE  4       //定义最少接收字符数量建议设置为4
/*********************************************************/


//16位整形数高低对调
#define SWAP16(x)   ((uint16_t)(((x & 0xff00) >> 8) | ((x & 0xff) << 8)))

	
//支持的功能码
#define MRTU_FUN_READ_HOLD		0x03			//读保持寄存器,可读写寄存器为保持寄存器
#define MRTU_FUN_READ_INPUT		0x04			//读输入寄存器,为只读寄存器
#define MRTU_FUN_WRITE			0x06			//写单个保持寄存器
#define MRTU_FUN_MWRITE			0x10			//写多个保持寄存器
#define MRTU_FUN_SENSOR         0x43


//大端数据标记
#define BIG_U16		uint16_t							//16位整形数,需要转换为大端模式,兼容modubus


//读取寄存器类型选择
typedef enum
{
	HOLD_REG 	= 	MRTU_FUN_READ_HOLD,			//保持寄存器
	INPUT_REG	=	MRTU_FUN_READ_INPUT,		//输入寄存器
} READ_REG_TYPE;


//数据读取 主机数据帧,主机读取从机的数据帧
typedef __packed struct
{
	uint8_t	addr;				//地址 address
	uint8_t	fun;				//功能码 function
	BIG_U16	StartReg;		//数据起始地址
	BIG_U16	RegNum;			//需要读取的寄存器个数
	BIG_U16	CRC16;			//CRC16
} MRTU_READ_FRAME;			//MODBUS RTU master Read Reg Frame

//自定义
//数据读取 传感器数据帧,主机读取从机的数据帧
typedef __packed struct
{
	uint8_t	addr;       //地址 address
	uint8_t	fun;        //功能码 function
	uint8_t	Sub;        //数据起始地址
	uint8_t	Num;        //需要读取的寄存器个数
	BIG_U16	CRC16;      //CRC16
} MRTU_SENSOR_FRAME;    //MODBUS RTU master Read Reg Frame

//自定义
//数据读取 传感器状态帧,主机读取从机的数据帧
typedef __packed struct
{
	uint8_t	addr;				//地址 address
	uint8_t	fun;				//功能码 function
	uint8_t	Sub;		//数据起始地址
	uint8_t	Num;			//需要读取的寄存器个数
    uint8_t cmd;
    uint8_t data0;
    uint8_t data1;
	BIG_U16	CRC16;			//CRC16
} MRTU_ST_STATUS_FRAME;			//MODBUS RTU master Read Reg Frame

//预置单个保持寄存器,主机写从机单个寄存器的数据帧
//从机返回数据帧与主机预置单个寄存器数据帧一样
typedef __packed struct
{
	uint8_t	addr;				//地址 address
	uint8_t	fun;				//功能码 function
	BIG_U16	StartReg;		//数据起始地址
	BIG_U16	RegData;		//数据值
	BIG_U16 crc16;			//CRC校验值
} MRTU_WRITE_FRAME;			//MODBUS RTU master Write Reg Frame





//预置多个保持寄存器,主机写从机多个寄存器的数据帧
typedef __packed struct
{
	uint8_t	addr;				//地址 address
	uint8_t	fun;				//功能码 function
	BIG_U16	StartReg;		//数据起始地址
	BIG_U16	RegNum;			//寄存器数量
	uint8_t	DataLen;			//数据长度
	uint8_t	DataBuff[2];		//寄存器的值	
} MRTU_WRITE_MULT_FRAME;			


//预置多个保持寄存器后返回数据帧,从机返回主机的数据帧
typedef __packed struct
{
	uint8_t	addr;				//地址 address
	uint8_t	fun;				//功能码 function
	BIG_U16	StartReg;		//数据起始地址
	BIG_U16	RegNum;			//寄存器数量
	BIG_U16 crc16;			//CRC校验值
} MRTU_WRIT_EMULT_RFRAME;			


//读取从机返回数据帧格式,从机返回给主机的数据帧
typedef __packed struct
{
	uint8_t	addr;				//地址 address
	uint8_t	fun;				//功能码 function
	uint8_t	DataLen;			//数据长度
	uint8_t	DataBuff[2];		//数据区,CRC16放在最后结尾处
	//MRTU_REG16	CRC16;	//CRC16
} MRTU_RETURN_FRAME;	//MODBUS RTU master Read Reg Frame

//读取从机返回数据帧格式,从机返回给主机的数据帧
typedef __packed struct
{
	uint8_t	addr;				//地址 address
	uint8_t	fun;				//功能码 function
	uint8_t	sub;			//数据长度
	uint8_t	Num;		//数据区,CRC16放在最后结尾处
	//MRTU_REG16	CRC16;	//CRC16
} MRTU_SENSOR_RETURN_FRAME;	//MODBUS RTU master Read Reg Frame


//从机返回的异常数据帧,从机返回的异常数据帧
typedef __packed struct
{
	uint8_t	addr;				//地址 address
	uint8_t	ErrorFun;			//错误功能码 function+0x80
	uint8_t	unu;				//异常码
	uint8_t	crc16H;				//CRC16放在最后结尾处
	uint8_t	crc16L;				//CRC16放在最后结尾处
} MRTU_UNU_FRAME;	


//从机数据包解析后的相关信息
typedef struct
{
	uint8_t	SlaveAddr;	//主机发送的从机地址
	uint8_t 	RegNum;		//主机需要读取从机的寄存器数量
	uint8_t	fun;		//主机发送给从机的功能码
	uint16_t StartReg;	//主机需要读写的从机寄存器地址
} MRTU_SLAVE_INFO;


//异常码定义
typedef enum
{
	MRTU_NOT_UNUS	=	0x00,	//无异常
	MRTU_UNUS1		=	0x01,	//异常码1,无效的操作码
	MRTU_UNUS2		=	0x02,	//异常码2,无效的数据地址
	MRTU_UNUS3		=	0x03,	//异常码3,无效的数据值
	MRTU_UNUS4		=	0x04,	//异常码4,无效操作
	MRTU_UNUS5		=	0x05,	//异常码5
	MRTU_UNUS6		=	0x06,	//异常码6
} MRTU_UNUS;


//错误状态
typedef enum
{
	MRTU_OK 				= 	0,		//OK
	MRTU_TIME_OUT 			= 	1,		//超时
	MRTU_OVER_ERROR 		= 	2,		//溢出，缓冲区大小不足
	MRTU_CRC_ERROR			=	3,		//CRC错误
	MRTU_ADDR_ERROR			=	4,		//地址错误,返回地址不一致
	MRTU_REG_ERROR			=	5,		//寄存器地址错误,返回寄存器地址不一致
	MRTU_FUNR_ERROR			=	6,		//功能码错误,返回功能码不一致或者不支持的功能码
	MRTU_HANDLE_ERROR		=	7,		//句柄错误,句柄为空
	MRTU_REGN_ERROR			=	8,		//寄存器数量错误
	MRTU_LEN_ERROR			=	9,		//返回数据长度错误
	MRTU_WRITE_ERROR		=	10,		//写寄存器错误,写入与读取不一致
	MRTU_UNUS1_ERROR		=	0x81,	//异常码1,无效的操作码
	MRTU_UNUS2_ERROR		=	0x82,	//异常码2,无效的数据地址
	MRTU_UNUS3_ERROR		=	0x83,	//异常码3,无效的数据值
	MRTU_UNUS4_ERROR		=	0x84,	//异常码4,无效操作
	MRTU_UNUS5_ERROR		=	0x85,	//异常码5
	MRTU_UNUS6_ERROR		=	0x86,	//异常码6
	MRTU_OTHER_ERROR = 0xff
} MRTU_ERROR;


//MODBUS句柄结构
typedef struct
{
	bool (* pSendData)(uint8_t *pDataBuff, uint16_t DataLen);			//发送回调指针,	发送数据回调函数
	int (* pReadData)(uint8_t **pDataBuff, uint8_t ByteTimeOut, uint16_t TimeOut, uint16_t *pReceiveDelay);	//读取数据回调指针，>0返回接收到的数据长度，否则失败
	void (*pClearRxData)(void);								//清除接收数据缓冲区
	void (*pDelayMS)(uint8_t ms);								//延时接口
	MRTU_UNUS (*pSingleRegReadWriteCallBack)(uint16_t RegAddr,uint16_t *pRegData,READ_REG_TYPE RegType, bool isReadReg);	//单个从机寄存器读写回调函数(RegAddr:寄存器地址；pRegData：输入输出寄存器值；RegType：寄存器类型；isReadReg读取还是写入)
	uint8_t *pTxBuff;											//发送缓冲区
	uint32_t	WriteRegCnt;										//写入寄存器次数
	uint32_t ReadRegCnt;											//读取寄存器次数
	uint32_t ID;													//标记ID，如果标记不合法，则认为没有初始化，直接退出
	uint16_t TxBuffSize;											//发送缓冲区大小
	uint16_t RxTimeOutMs;										//通信接收超时的时间,单位ms
	uint16_t ReturnTimeMs;										//数据返回时间,单位ms,用于记录从机返回数据的延时时间，只在主机模式下有效
	uint16_t TxByteTimeUs;										//发送1个字节的时间，单位us（用于RS485收发切换，特别是发送后的切换延时）
	uint16_t RxDataLen;											//记录当前接收的数据长度-从机模式下放置写入或读取超过内存限制的数据
	uint8_t	SlaveAddr;											//从机地址,只对从机有效
} MODBUS_HANDLE;

#define MODBUS_INIT_ID	0x128497AC							//MODBUS初始化标记


//初始化MODBUS
bool MODBUS_Init(MODBUS_HANDLE *pHandle,uint8_t *pTxBuff, uint16_t TxBuffSize, uint16_t TxByteTimeUs, uint16_t RxTimeOutMs, 
				bool (* pSendData)(uint8_t *pDataBuff, uint16_t DataLen),
				int (* pReadData)(uint8_t **pDataBuff, uint8_t ByteTimeOut, uint16_t TimeOut, uint16_t *pReceiveDelay),
				void (*pClearRxData)(void),
				void (*pDelayMS)(uint8_t ms));								//延时接口
#if(MODBUS_RTU_HOST) //开启主机模式
MRTU_ERROR MODBUS_HOST_ReadOneReg(MODBUS_HANDLE *pHandle, READ_REG_TYPE RegType, uint8_t SlaveAddr, uint16_t RegAddr, uint16_t *pRegData);					//主机读取从机指定单个寄存器
MRTU_ERROR MODBUS_HOST_ReadMultReg(MODBUS_HANDLE *pHandle, READ_REG_TYPE RegType, uint8_t SlaveAddr, uint16_t RegAddr, uint16_t RegNum, uint16_t pRegData[]);	//主机读取从机多个指定寄存器
MRTU_ERROR MODBUS_HOST_WriteOneReg(MODBUS_HANDLE *pHandle,uint8_t SlaveAddr, uint16_t RegAddr, uint16_t RegData);											//主机写从机单个保持寄存器
MRTU_ERROR MODBUS_HOST_WriteMultReg(MODBUS_HANDLE *pHandle,uint8_t SlaveAddr, uint16_t RegAddr, uint16_t RegNum, uint16_t pRegData[]);							//主机写从机单个保持寄存器
#endif


#if(MODBUS_RTU_SLAVE) //开启从机模式
MRTU_ERROR MODBUS_SLAVE_FramesUnpack(MODBUS_HANDLE *pHandle,uint8_t SlaveAddr,uint8_t *pRxBuff, uint16_t DataLen, uint8_t *pFun);								//从机解析数据包
bool MODBUS_SLAVE_RetrunUnu(MODBUS_HANDLE *pHandle,uint8_t SlaveAddr, uint8_t Fun, MRTU_UNUS Unus);													//从机返回异常码
MRTU_ERROR MODBUS_SLAVE_ReturnReadReg(MODBUS_HANDLE *pHandle, READ_REG_TYPE RegType, uint8_t SlaveAddr, uint16_t RegAddr, uint8_t RegNum);					//从机返回主机读取的寄存器
MRTU_ERROR MODBUS_SLAVE_ReturnWriteOneHoldReg(MODBUS_HANDLE *pHandle,uint8_t SlaveAddr, uint16_t RegAddr, uint16_t RegData);								//从机返回主机写入单个寄存器命令
MRTU_ERROR MODBUS_SLAVE_ReturnWriteMultHoldReg(MODBUS_HANDLE *pHandle, uint8_t SlaveAddr, uint16_t RegAddr, uint16_t RegNum);								//从机返回主机写多个寄存器命令
void MODBUS_SLAVE_ReadUnpack(MODBUS_HANDLE *pHandle, uint8_t *pRxBuff, MRTU_SLAVE_INFO *pFrameInfo);												//从机解析主机读取命令
void MODBUS_SLAVE_WriteOneUnpack(MODBUS_HANDLE *pHandle, uint8_t *pRxBuff, MRTU_SLAVE_INFO *pFrameInfo, uint16_t *pData);								//从机解析主机写单个寄存器命令
void MODBUS_SLAVE_WriteMultUnpack(MODBUS_HANDLE *pHandle, uint8_t *pRxBuff, MRTU_SLAVE_INFO *pFrameInfo, uint8_t **pDataBuff);						//从机解析主机多个寄存器命令
#endif


uint16_t MODBUS_CRC16(unsigned char *p, unsigned short datalen);				//crc计算
void MODBUS_32TO16(uint16_t *Out16H, uint16_t *Out16L, uint32_t In32);					//将32bit数据拆分为高低16位,并且使用大端模式,兼容MODBUS
uint32_t MODBUS_16TO32(uint16_t In16H, uint16_t In16L);								//将MODBUS高低16位转换为小端模式的32位数

uint16_t stStatusRead(MODBUS_HANDLE *pHandle,uint8_t SlaveAddr,uint8_t Num,uint8_t data0,uint8_t sensorAddr,void *pRegData,uint16_t* retLen);
uint16_t stEventRead(MODBUS_HANDLE *pHandle,uint8_t SlaveAddr,uint8_t Num, void *pRegData,uint16_t* retLen);
uint16_t stSenserCommand(MODBUS_HANDLE *pHandle,uint8_t SlaveAddr,uint8_t subCmd,uint8_t subData,void *pRegData,uint16_t* retLen);	
#endif /*_MODBUS_RTU_H_*/
