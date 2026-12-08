#include <math.h>
#include <stdint.h>
#include <rtdevice.h>
#include "drv_spi.h"
#include "spi_wk2168.h"

static void WkWriteGReg(wk2168Handler_t wk2168Handle,unsigned char greg,unsigned char dat);
static uint8_t WkReadGReg(wk2168Handler_t wk2168Handle,unsigned char greg);
static void WkWriteSReg(wk2168Handler_t wk2168Handle,uint8_t sreg,uint8_t dat);
static uint8_t WkReadSReg(wk2168Handler_t wk2168Handle,uint8_t sreg);
static void WkWriteSFifo(wk2168Handler_t wk2168Handle,uint8_t *dat,int num);
static void WkReadSFifo(wk2168Handler_t wk2168Handle,uint8_t *rec,int num);
static void wk2168RS485Conf(wk2168Handler_t wk2168Handle);
static void wk2168RTSCTSConf(wk2168Handler_t wk2168Handle);

/***************************WkWriteGReg***********************************/
//函数功能：写全局寄存器函数（前提是该寄存器可写，
//某些寄存器如果你写1，可能会自动置1，具体见数据手册)
//参数：
//      greg:为全局寄存器的地址
//      dat:为写入寄存器的数据
//***********************************************************************/
static void WkWriteGReg(wk2168Handler_t wk2168Handle,unsigned char greg,unsigned char dat){
    uint8_t cmd = 0;
    
    cmd=0|greg;
    rt_spi_send_then_send(wk2168Handle.device,&cmd,1,&dat,1);
}
/****************************WkReadGReg***********************************/
//函数功能：读全局寄存器
//参数：
//      greg:为全局寄存器的地址
//      rec:返回的寄存器值
//***********************************************************************/
static uint8_t WkReadGReg(wk2168Handler_t wk2168Handle,unsigned char greg){
    uint8_t cmd = 0,rec = 0;
    
    cmd=0x40|greg;
    rt_spi_send_then_recv(wk2168Handle.device,&cmd,1,&rec,1);
    return rec;
}

/**************************WkWriteSReg***********************************/
//函数功能:
//参数：port:为子串口
//      sreg:为子串口寄存器
//      dat:为写入寄存器的数据
//注意：在子串口被打通的情况下，向FDAT写入的数据会通过TX引脚输出
//**********************************************************************/
static void WkWriteSReg(wk2168Handler_t wk2168Handle,uint8_t sreg,uint8_t dat){
    uint8_t cmd = 0;
    uint8_t port = wk2168Handle.port;
    
    cmd = ((port)<<4)|sreg;
    rt_spi_send_then_send(wk2168Handle.device,&cmd,1,&dat,1);
}

/**************************WkReadSReg***********************************/
//函数功能：读子串口寄存器
//参数：port为子串口端口号
//      sreg:为子串口寄存器地址
//      rec:返回的寄存器值
//**********************************************************************/
static uint8_t WkReadSReg(wk2168Handler_t wk2168Handle,uint8_t sreg){
    uint8_t cmd = 0,rec = 0;
    uint8_t port = wk2168Handle.port;
    
    cmd=0x40|((port)<<4)|sreg;
    rt_spi_send_then_recv(wk2168Handle.device,&cmd,1,&rec,1);
    return rec;
}
/************************WkWriteSFifo***********************************/
//函数功能:向子串口fifo写入需要发送的数据
//参数：port:为子串口
//      *dat:写入数据
//      num：为写入数据的个数，单次不超过256
//注意：通过该方式写入的数据，被直接写入子串口的缓存FIFO，然后被发送
//*********************************************************************/
static void WkWriteSFifo(wk2168Handler_t wk2168Handle,uint8_t *dat,int num){	 
    uint8_t cmd;
    uint8_t port = wk2168Handle.port;
    //uint8_t len = (uint8_t)(num  &0x00FF);
    
    cmd=0x80|((port)<<4);
    if(num>0){
        rt_spi_send_then_send(wk2168Handle.device,&cmd,1,dat,num);
    }
}

/************************WkReadSFifo***********************************/
//函数功能:从子串口的fifo中读出接收到的数据
//参数：port:为子串口
//      *rec：接收到的数据
//      num：读出的数据个数。
//注意：通过该方式读出子串口缓存中的数据。单次不能超过256
//*********************************************************************/
static void WkReadSFifo(wk2168Handler_t wk2168Handle,uint8_t *rec,int num){
    uint8_t cmd;
    uint8_t port = wk2168Handle.port;
    
    cmd=0xc0|((port)<<4);
    if(num>0){
        rt_spi_send_then_recv(wk2168Handle.device,&cmd,1,rec,num);
    }
}


/*******WkInit*******************************************/
//函数功能：初始化子串口
/*******************************************************/
void wk2168Init(wk2168Handler_t wk2168Handle){
    uint8_t gena,grst,gier,sier,scr;
    uint8_t port = wk2168Handle.port;
    
    //硬件流控制
   // wk2168RTSCTSConf(wk2168Handle);
    
    //使能子串口时钟
    gena=WkReadGReg(wk2168Handle,WK2XXX_GENA);
    gena=gena|(1<<(port));
    WkWriteGReg(wk2168Handle,WK2XXX_GENA,gena);
    //rt_kprintf("WK2XXX_GENA:%02x->%02x\r\n",gena,WkReadGReg(wk2168Handle,WK2XXX_GENA));
    //软件复位子串口
    grst=WkReadGReg(wk2168Handle,WK2XXX_GRST);
    grst=grst|(1<<(port));
    WkWriteGReg(wk2168Handle,WK2XXX_GRST,grst);
    //使能串口总中断
    gier=WkReadGReg(wk2168Handle,WK2XXX_GIER);
    gier=gier|(1<<(port));
    WkWriteGReg(wk2168Handle,WK2XXX_GIER,gier);
    //rt_kprintf("WK2XXX_GIER:%02x->%02x\r\n",gier,WkReadGReg(wk2168Handle,WK2XXX_GIER));
    //使能子串口接收触点中断和超时中断
    sier=WkReadSReg(wk2168Handle,WK2XXX_SIER); 
    sier |= WK2XXX_RFTRIG_IEN;//|WK2XXX_RXOUT_IEN;
    WkWriteSReg(wk2168Handle,WK2XXX_SIER,sier);
    //rt_kprintf("WK2XXX_SIER:%02x->%02x\r\n",sier,WkReadGReg(wk2168Handle,WK2XXX_SIER));
    //初始化FIFO和设置固定中断触点
    WkWriteSReg(wk2168Handle,WK2XXX_FCR,0XFF);
    //rt_kprintf("WK2XXX_FCR:%02x->%02x\r\n",0xFF,WkReadGReg(wk2168Handle,WK2XXX_FCR));
    //设置任意中断触点，如果下面的设置有效，
    //那么上面FCR寄存器中断的固定中断触点将失效
    WkWriteSReg(wk2168Handle,WK2XXX_SPAGE,1);//切换到page1
    WkWriteSReg(wk2168Handle,WK2XXX_RFTL,0X02);//设置接收触点为2个字节
    WkWriteSReg(wk2168Handle,WK2XXX_TFTL,0XFF);//设置发送触点为255个字节
    WkWriteSReg(wk2168Handle,WK2XXX_SPAGE,0);//切换到page0 
    //使能子串口的发送和接收使能
    scr = WkReadSReg(wk2168Handle,WK2XXX_SCR); 
    scr |= WK2XXX_TXEN|WK2XXX_RXEN;
    WkWriteSReg(wk2168Handle,WK2XXX_SCR,scr);
    //rt_kprintf("WK2XXX_SCR:%02x->%02x\r\n",scr,WkReadGReg(wk2168Handle,WK2XXX_SCR));
    
    //使能子串口RS485 RTS
    wk2168RS485Conf(wk2168Handle);
}

/******************************Wk_DeInit*******************************************/
//函数功能：初始化子串口
/*********************************************************************************/
void wk2168DeInit(wk2168Handler_t wk2168Handle){
    uint8_t port = wk2168Handle.port;
    uint8_t gena,grst,gier;
    
    //关闭子串口总时钟
    gena=WkReadGReg(wk2168Handle,WK2XXX_GENA);
    gena=gena&(~(1<<(port)));
    WkWriteGReg(wk2168Handle,WK2XXX_GENA,gena);
    //使能子串口总中断
    gier=WkReadGReg(wk2168Handle,WK2XXX_GIER);
    gier=gier&(~(1<<(port)));
    WkWriteGReg(wk2168Handle,WK2XXX_GIER,gier);
    //软件复位子串口
    grst=WkReadGReg(wk2168Handle,WK2XXX_GRST);
    grst=grst|(1<<(port));
    WkWriteGReg(wk2168Handle,WK2XXX_GRST,grst);
}

/**************************Wk_SetBaud*******************************************************/
//函数功能：设置子串口波特率函数、此函数中波特率的匹配值是根据11.0592Mhz下的外部晶振计算的
// port:子串口号
// baud:波特率大小.波特率表示方式，
/**************************Wk2114SetBaud*******************************************************/
uint8_t wk2168SetBaud(wk2168Handler_t wk2168Handle){
    uint32_t temp,freq;
    uint8_t scr;
    uint8_t baud1,baud0,pres;
    uint32_t baudrate = wk2168Handle.baudrate;
    uint8_t port = wk2168Handle.port;
    
    freq = EXT_FREQUENCE;
    if(freq>=(baudrate*16)){
        temp=(uint32_t)(round((1.0*freq)/(baudrate*16)));
        temp=temp-1;
        baud1=(uint8_t)((temp>>8)&0xff);
        baud0=(uint8_t)(temp&0xff);
        temp=(((freq%(baudrate*16))*100)/(baudrate));
        pres=(temp+100/2)/100;
        rt_kprintf("Wk_SetBaud-Port%u-freq:%d,baudrate:%d\n",port,freq,baudrate);
        rt_kprintf("Wk_SetBaud---baud1:%x,baud0:%x,pres:%x\n",baud1,baud0,pres);
        //关掉子串口收发使能
        scr=WkReadSReg(wk2168Handle,WK2XXX_SCR); 
        WkWriteSReg(wk2168Handle,WK2XXX_SCR,0);
        //设置波特率相关寄存器
        WkWriteSReg(wk2168Handle,WK2XXX_SPAGE,1);//切换到page1
        WkWriteSReg(wk2168Handle,WK2XXX_BAUD1,baud1);
        WkWriteSReg(wk2168Handle,WK2XXX_BAUD0,baud0);
        WkWriteSReg(wk2168Handle,WK2XXX_PRES,pres);
        WkWriteSReg(wk2168Handle,WK2XXX_SPAGE,0);//切换到page0 
        //使能子串口收发使能
        WkWriteSReg(wk2168Handle,WK2XXX_SCR,scr);
        return 0;
    }else{
        rt_kprintf("Wk_SetBaud error！！！！\n");
        return 1;
    }
}
/**************************WK_TxLen*******************************************/
//函数功能:获取子串口发送FIFO剩余空间长度
// port:端口号
// 返回值：发送FIFO剩余空间长度
/**************************WK_Len********************************************/
int wk2168TxLen(wk2168Handler_t wk2168Handle){
	uint8_t fsr,tfcnt;
	int len=0;
    
	fsr  =WkReadSReg(wk2168Handle,WK2XXX_FSR);
	tfcnt=WkReadSReg(wk2168Handle,WK2XXX_TFCNT);
	if(fsr& WK2XXX_TFULL){ 
        len=0;
    }else{
        len=256-tfcnt;
    }
    
    return len;
}

/**************************WK_TxChars*******************************************/
//函数功能:通过子串口发送固定长度数据
// port:端口号
// len:单次发送长度不超过256
// 
/**************************WK_TxChars********************************************/
void wk2168Send(wk2168Handler_t wk2168Handle,void* sendbuf,uint16_t len){
#if 1
    wk2168CntRcvRead(wk2168Handle);
	WkWriteSFifo(wk2168Handle,(uint8_t *)sendbuf,len);//通过fifo方式发送数据
#else
	int num=len;
    
    //WkWriteSReg(wk2168Handle,WK2XXX_FWCR,0x02);
    wk2168CntRcvRead(wk2168Handle);
	for(num=0;num<len;num++){
		WkWriteSReg(wk2168Handle,WK2XXX_FDAT,*((uint8_t *)sendbuf+num));
	}
    //WkWriteSReg(wk2168Handle,WK2XXX_FWCR,0x00);
#endif	
}

/**************************WK_RxChars*******************************************/
//函数功能:读取子串口fifo中的数据
// port:端口号
// recbuf:接收到的数据
// 返回值：接收数据的长度
/**************************WK_RxChars********************************************/
int wk2168BuffRead(wk2168Handler_t wk2168Handle,void* recbuf,uint8_t siz){
	uint8_t  fsr=0,rfcnt=0,rfcnt2=0,sifr=0;
    int len=0;
    
	//sifr寄存器存放的数据
	sifr=WkReadSReg(wk2168Handle,WK2XXX_SIFR);
    
	//有接收中断和接收超时中断
	if((sifr&WK2XXX_RFTRIG_INT)||(sifr&WK2XXX_RXOVT_INT)){
        //FIFo状态寄存器
        fsr  =WkReadSReg(wk2168Handle,WK2XXX_FSR);
        //接收的数据字节数
        rfcnt=WkReadSReg(wk2168Handle,WK2XXX_RFCNT);
        //接收的数据字节数
        rfcnt2=WkReadSReg(wk2168Handle,WK2XXX_RFCNT);
        //printf("rfcnt=0x%x.\n",rfcnt);
        /*判断fifo中数据个数*/
        if(fsr& WK2XXX_RDAT){ 
            if(!(rfcnt2>=rfcnt)){
                rfcnt=rfcnt2;
            }
            len=(rfcnt==0)?256:rfcnt;
        }
#if 1
        WkReadSFifo(wk2168Handle,recbuf,len);
#else
        for(n=0;n<len;n++){
            *(recbuf+n)=WkReadSReg(port,WK2XXX_FDAT);
        }
#endif	
    }else{
        len=0;
    }
    
    return len;
}

/**************************WK_RS485*******************************************************/
//函数功能:设置子串口RS485的收发转换函数，使用RTS引脚控制485电平转换芯片的收发
// port:子串口号
// 
//注意：只有WK2168/WK2204支持该功能
/**************************WK_RS485*******************************************************/
static void wk2168RS485Conf(wk2168Handler_t wk2168Handle){
    //WkWriteSReg(wk2168Handle,WK2XXX_RS485,0x02);//默认高电平
    WkWriteSReg(wk2168Handle,WK2XXX_RS485,0x03);//默认低电平
    WkWriteSReg(wk2168Handle,WK2XXX_SPAGE,1);//切换到page1
    WkWriteSReg(wk2168Handle,WK2XXX_RTSDLY,0X10);
    WkWriteSReg(wk2168Handle,WK2XXX_SPAGE,0);//切换到page0 
    //rt_kprintf("WK2XXX_RS485:%02x->%02x\r\n",0x43,WkReadGReg(wk2168Handle,WK2XXX_RS485));
}
/**************************WK_RTSCTS*******************************************************/
//函数功能:硬件自动流量控制，需要子设备的支持
// port:子串口号
// 
//注意：只有WK2168/WK2204支持该功能
/**************************WK_RTSCTS*******************************************************/
static void wk2168RTSCTSConf(wk2168Handler_t wk2168Handle){
    if(0x00 != wk2168Handle.FWMEn){
        WkWriteSReg(wk2168Handle,WK2XXX_FWCR,0x20);//
        WkWriteSReg(wk2168Handle,WK2XXX_SPAGE,1);//切换到page1
        WkWriteSReg(wk2168Handle,WK2XXX_FWTH,0XF0);//停止接收触点
        WkWriteSReg(wk2168Handle,WK2XXX_FWTL,0X20);//继续接收触点
        WkWriteSReg(wk2168Handle,WK2XXX_SPAGE,0);//切换到page0 
    }
}

/**************************WK_IrqApp*******************************************/
//函数功能:中断处理的一般流程，可以根据需要修改
// 
// 
// 
/**************************WK_IrqApp********************************************/
void wk2168IrqApp(wk2168Handler_t wk2168Handler){
	uint8_t gifr = 0,sifr = 0;//sier = 0,
    
	gifr=WkReadGReg(wk2168Handler,WK2XXX_GIFR);
	if(0x00 != (gifr&WK2XXX_UT1INT)){//判断子串口1是否有中断
        wk2168Handler.port = 0;
		sifr = WkReadSReg(wk2168Handler,WK2XXX_SIFR);
		if(0x00 != (sifr&WK2XXX_RFTRIG_INT)){
            wk2168Handler.portRcvFlag[0] = SET;
        }
	}
	if(0x00 != (gifr&WK2XXX_UT2INT)){//判断子串口2是否有中断
        wk2168Handler.port = 1;
        sifr = WkReadSReg(wk2168Handler,WK2XXX_SIFR);
		if(0x00 != (sifr&WK2XXX_RFTRIG_INT)){
            wk2168Handler.portRcvFlag[1] = SET;
        }
	}
	if(0x00 != (gifr&WK2XXX_UT3INT)){//判断子串口3是否有中断
        wk2168Handler.port = 2;
        sifr = WkReadSReg(wk2168Handler,WK2XXX_SIFR);
		if(0x00 != (sifr&WK2XXX_RFTRIG_INT)){
            wk2168Handler.portRcvFlag[2] = SET;
        }
	}
	if(0x00 != (gifr&WK2XXX_UT4INT)){//判断子串口4是否有中断
        wk2168Handler.port = 3;
        sifr = WkReadSReg(wk2168Handler,WK2XXX_SIFR);
		if(0x00 != (sifr&WK2XXX_RFTRIG_INT)){
            wk2168Handler.portRcvFlag[3] = SET;
        }
	}
}

uint8_t wk2168CntRcvRead(wk2168Handler_t wk2168Handler){
    uint8_t reg = WkReadSReg(wk2168Handler,WK2XXX_RFCNT);
    //rt_kprintf("[WK2XXX_RFCNT:%u %02x]\r\n",wk2168Handler.port,WkReadSReg(wk2168Handler,WK2XXX_RFCNT));
//    if(0xFF == reg){
//        reg = WkReadSReg(wk2168Handler,WK2XXX_RFCNT);
//    }
    return reg;
}

void wk2168RegisterView(wk2168Handler_t wk2168Handler){
    rt_kprintf("[WK2XXX_SCR:%02x]\r\n",WkReadSReg(wk2168Handler,WK2XXX_SCR));
    rt_kprintf("[WK2XXX_LCR:%02x]\r\n",WkReadSReg(wk2168Handler,WK2XXX_LCR));
    rt_kprintf("[WK2XXX_FCR:%02x]\r\n",WkReadSReg(wk2168Handler,WK2XXX_FCR));
    rt_kprintf("[WK2XXX_SIER:%02x]\r\n",WkReadSReg(wk2168Handler,WK2XXX_SIER));
    rt_kprintf("[WK2XXX_SIFR:%02x]\r\n",WkReadSReg(wk2168Handler,WK2XXX_SIFR));
    rt_kprintf("[WK2XXX_TFCNT:%02x]\r\n",WkReadSReg(wk2168Handler,WK2XXX_TFCNT));
    rt_kprintf("[WK2XXX_RFCNT:%02x]\r\n",WkReadSReg(wk2168Handler,WK2XXX_RFCNT));
    rt_kprintf("[WK2XXX_FSR:%02x]\r\n",WkReadSReg(wk2168Handler,WK2XXX_FSR));
    rt_kprintf("[WK2XXX_LSR:%02x]\r\n",WkReadSReg(wk2168Handler,WK2XXX_LSR));
}









