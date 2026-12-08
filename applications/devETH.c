
#include <rtdevice.h>
#include <board.h>

#ifdef BSP_USING_ETH

#include <arpa/inet.h>
#include <netdev.h>
#include <sys/socket.h>
#include <netdb.h>

#include "devLogFlash.h"
#include "devTRDP.h"
#include "devETH.h"

#define multicastPort   17224
#define multicastIPSend "239.255.21.13"
#define multicastIPRcv  "239.255.11.13"

#define MULTICAST_SEND_SIZE     512
#define RCV_BUFF_SIZ            512

static void rtThreadDevETHSrv(void *parameter);
static void threadMulticast(void *parameter);
static void threadMulticastRcv(void *parameter);

struct{
    devETH_t devETH;
    rt_sem_t semSend;
    char rcvBuff[RCV_BUFF_SIZ];
    char udpRcvBuff[RCV_BUFF_SIZ];
    uint8_t sendBuff[MULTICAST_SEND_SIZE];
    uint16_t sendLen;
    eNetRcvDecode_f multicastRcvDecode;
    eNetRcvDecode_f tcpRcvDecode;
}devETHContext;

void devETHInit(eNetRcvDecode_f tcpRcvDecode,eNetRcvDecode_f multicastRcvDecode){

    struct netdev *netdev;
    
    rt_memset(&devETHContext,0,sizeof(devETHContext));
    
    /* 获取网络设备对象 */
    netdev = netdev_get_by_name("e0");
    if (netdev == RT_NULL){
        rt_kprintf("get netdev failed!\n");
    }else{
        /* 使能网络设备 */
        netdev_set_up(netdev);
        /* 设置为默认网络设备 */
        netdev_set_default(netdev);
    }
    extern void set_if(char* netif_name, char* ip_addr, char* gw_addr, char* nm_addr);
    set_if("e0","10.0.10.13","10.0.0.1","255.255.240.0");

    devETHContext.tcpRcvDecode = tcpRcvDecode;
    devETHContext.multicastRcvDecode = multicastRcvDecode;
    devETHContext.semSend = rt_sem_create("semSend", 0, RT_IPC_FLAG_PRIO);
    

    rt_thread_t devETHSrv  = rt_thread_create("devETHSrv", rtThreadDevETHSrv, NULL, 2048, 5, 5);
    if(devETHSrv == RT_NULL){
        rt_kprintf("rt_thread_create failed devETHContext.devETHSrv ...\n");
    }else{
        rt_thread_startup(devETHSrv);
    }

    rt_thread_t devMulticastRcv  = rt_thread_create("devMulticastRcv", threadMulticastRcv, NULL, 2048, 5, 5);
    if(devMulticastRcv == RT_NULL){
        rt_kprintf("rt_thread_create failed devETHContext.devMulticastRcv ...\n");
    }else{
        rt_thread_startup(devMulticastRcv);
    }
    
    rt_thread_t devMulticast  = rt_thread_create("devMulticast", threadMulticast, NULL, 2048, 5, 5);
    if(devMulticast == RT_NULL){
        rt_kprintf("rt_thread_create failed devETHContext.devMulticast ...\n");
    }else{
        rt_thread_startup(devMulticast);
    }
}

devETH_t* devETHGet(void){
    return &(devETHContext.devETH);
}

int8_t devMulticastSend(uint8_t chn,void* buff,uint16_t len){
    int8_t ret = -1;

    if(len < MULTICAST_SEND_SIZE){
        rt_memcpy(devETHContext.sendBuff,(uint8_t *)buff,len);
        devETHContext.sendLen = len;
        rt_sem_release(devETHContext.semSend);
        ret = 0x00;
    }
    return ret;
}

/*send and receive in a same socket*/
static void threadMulticast(void *parameter){
	int sock_fd;
	struct sockaddr_in cin;
	socklen_t len;
    const uint32_t PORT = multicastPort;
    char* MUL_IP = multicastIPSend;
    int ttl = 64;
    int count = 0;

    while(1){
        if((sock_fd = socket(AF_INET,SOCK_DGRAM,0)) < 0){
            rt_kprintf("threadMulticast socket error\r\n");
            rt_thread_mdelay(1000);
        }else{

            //设置组播TTL
            ttl = 64;
            setsockopt(sock_fd, IPPROTO_IP, IP_MULTICAST_TTL, (char *)&ttl, sizeof(ttl)); 
            setsockopt(sock_fd, IPPROTO_IP, IP_TTL, (char *)&ttl, sizeof(ttl));
            
            do{
                //receive data from server
                devETHContext.devETH.rcvError = RESET;
                    
                //send data to server
                if(0x00 < devETHContext.sendLen){
                    uint16_t sendLen = devETHContext.sendLen;
                    uint8_t* pSendBuff = devETHContext.sendBuff;
                        
                    rt_memset(&cin,0,sizeof(cin));
                    cin.sin_family = AF_INET;
                    cin.sin_port = htons(PORT);
                    cin.sin_addr.s_addr = inet_addr(MUL_IP);
                        
                    len = sendto(sock_fd,pSendBuff,sendLen,0,(struct sockaddr*)&cin,sizeof(cin));
                    if(len == sendLen){
                        rt_memset(devETHContext.sendBuff,0,MULTICAST_SEND_SIZE);
                        devETHContext.sendLen = 0;
                        devETHContext.devETH.sendError = RESET;
                    }else{
                        if(0x00 < count) break;
                    }
                        count++;
                }else{
                    rt_thread_mdelay(10);
                }
            }while(1);
        } 
        count = 0;
        closesocket(sock_fd);
        devETHContext.devETH.sendError = SET;
        rt_thread_mdelay(100);
    }
}


static void threadMulticastRcv(void *parameter){
	int sock_fd;
	struct sockaddr_in sin,cin;
	socklen_t len;
    const uint32_t PORT = multicastPort;
    char* MUL_IP = multicastIPRcv;

    while(1){
        int rcvLen = 0;
        struct ip_mreq mreq;
        sock_fd = 0;
        
        if((sock_fd = socket(AF_INET,SOCK_DGRAM,0)) < 0){
            rt_kprintf("ERR: socket\r\n");
            rt_thread_mdelay(100);
        }else{
            rt_memset(&mreq,0,sizeof(mreq));
            mreq.imr_multiaddr.s_addr = inet_addr(MUL_IP);
            mreq.imr_interface.s_addr = htonl(INADDR_ANY);
            if(0x00 > setsockopt(sock_fd,IPPROTO_IP,IP_ADD_MEMBERSHIP,&mreq,sizeof(mreq))){
                closesocket(sock_fd);
                rt_kprintf("ERR: setsockopt IP_ADD_MEMBERSHIP\r\n");
                rt_thread_mdelay(100);
                continue;
            }
            
            rt_memset(&sin,0,sizeof(sin));
            sin.sin_family = AF_INET;
            sin.sin_port = htons(PORT);
            sin.sin_addr.s_addr = htonl(INADDR_ANY);//inet_addr(MUL_IP);
            
            if(bind(sock_fd,(struct sockaddr*)&sin,sizeof(sin)) < 0){
                closesocket(sock_fd);
                rt_kprintf("ERR: threadMulticastRcv socket bind\r\n");
                rt_thread_mdelay(100);
            }else{
                do{
                    devETHContext.devETH.rcvError = RESET;
                    rcvLen = 0;
                    rt_memset(&cin,0,sizeof(cin));
                    len = sizeof(cin);
                    rcvLen = recvfrom(sock_fd,devETHContext.rcvBuff, sizeof(devETHContext.rcvBuff),0,(struct sockaddr*)&cin,&len);
                    if(0x00<rcvLen && NULL!=devETHContext.multicastRcvDecode){
                        devETHContext.multicastRcvDecode(devETHContext.rcvBuff,rcvLen,0);
                    }
                }while(rcvLen > 0);
                
                closesocket(sock_fd);
                rt_thread_mdelay(10);
            }
        }
        devETHContext.devETH.rcvError = SET;
    }
}

static void rtThreadDevETHSrv(void *parameter){
	int sock_fd;
	struct sockaddr_in sin,cin;
	socklen_t len;
    const uint32_t PORT = 1218;
    char* SRV_IP = "0.0.0.0";

    while(1){
        int rcvLen = 0;
        sock_fd = 0;
        
        if((sock_fd = socket(AF_INET,SOCK_DGRAM,0)) < 0){
            rt_kprintf("socket");
            rt_thread_mdelay(1000);
        }else{
            rt_memset(&sin,0,sizeof(sin));
            sin.sin_family = AF_INET;
            sin.sin_port = htons(PORT);
            sin.sin_addr.s_addr = inet_addr(SRV_IP);
            
            if(bind(sock_fd,(struct sockaddr*)&sin,sizeof(sin)) < 0){
                rt_kprintf("ERR: rtThreadDevETHSrv socket bind\r\n");
            }else{
                do{
                    //receive data from server
                    rcvLen = 0;
                    rt_memset(&cin,0,sizeof(cin));
                    len = sizeof(cin);
                    rcvLen = recvfrom(sock_fd,devETHContext.udpRcvBuff, sizeof(devETHContext.udpRcvBuff),0,(struct sockaddr*)&cin,&len);
                    if(3==rcvLen){
                        uint16_t idx=0;
                        {
                            for(idx=0; idx<1024; idx++){
                                char* pBuff = devETHContext.udpRcvBuff;
                                
                                rt_memset(pBuff,0,256);
                                if(0x00 == logListRead(idx,pBuff,256)){
                                    int16_t d = 256;
                                    for(d=256; d>=0; d--){
                                        if(pBuff[d]>=32&&pBuff[d]<127){
                                            break;
                                        }
                                        if(pBuff[d]=='\r'&&pBuff[d]=='\n'){
                                            break;
                                        }
                                        pBuff[d] = '\0';
                                    }
                                    
                                    if(0x00 < d){
                                        sendto(sock_fd,pBuff,d+1,0,(struct sockaddr*)&cin,sizeof(cin));
                                    }
                                }else{
                                    rt_kprintf("log read error\r\n");
                                }
                                rt_thread_mdelay(10);
                            }
                        }
                    }else if(0x00 == rt_strcmp("flash test",devETHContext.udpRcvBuff)){
                        uint16_t count = 0;
                        
                        sendto(sock_fd,"flash init start\r\n",18,0,(struct sockaddr*)&cin,sizeof(cin));
                        
                        for(count=0; count<1024; count++){
                            extern rt_int8_t devControllerLog(char* log );
                            devControllerLog("init test");
                            rt_thread_mdelay(10);
                        }
                        sendto(sock_fd,"flash init over\r\n",17,0,(struct sockaddr*)&cin,sizeof(cin));
                    }
                }while(1);
            }
            
            closesocket(sock_fd);
            rt_thread_mdelay(100);
        }
    }
}

#endif
