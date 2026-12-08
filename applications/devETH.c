
#include <rtthread.h>
#include <rtdevice.h>
#include <board.h>

#ifdef BSP_USING_ETH

#include <stdio.h>
#include <string.h>
#include <arpa/inet.h>
#include <netdev.h>
#include <sal_socket.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <sys/socket.h>
#include <netdb.h>

#include <rtthread.h>
#include "devLogFlash.h"
#include "devTRDP.h"
#include "devETH.h"

#include "devRyanW5500.h"

enum{
    ioPhyReset = 0,
    ioMax
};

typedef struct{
    rt_base_t pin;
    rt_uint8_t mode;
}gpioConf_t;

static const gpioConf_t userGpioList[ioMax] = {
    [ioPhyReset]   ={GET_PIN(E,8),PIN_MODE_OUTPUT}
};

#define multicastPort   17224
//#define multicastIPSend "239.255.2.155"
#define multicastIPSend "239.255.21.13"
//#define multicastIPRcv  "239.255.1.155"
#define multicastIPRcv  "239.255.11.13"



#define MULTICAST_SEND_SIZE   512
#define RCV_BUFF_SIZ    512

static void rtThreadDevETHSrv(void *parameter);
static void threadMulticast(void *parameter);
static void threadMulticastRcv(void *parameter);

struct{
    devETH_t devETH;
    rt_sem_t semSend;
    rt_thread_t devETHSrv;
    rt_thread_t devMulticast;
    rt_thread_t devMulticastRcv;
    char rcvBuff[RCV_BUFF_SIZ];
    char udpRcvBuff[RCV_BUFF_SIZ];
    uint8_t sendBuff[MULTICAST_SEND_SIZE];
    uint16_t sendLen;
    eNetRcvDecode_f multicastRcvDecode;
    eNetRcvDecode_f tcpRcvDecode;
    uint8_t caSel;
}devETHContext;

void devETHInit(eNetRcvDecode_f tcpRcvDecode,eNetRcvDecode_f multicastRcvDecode,rt_uint8_t caSel){
//    rt_uint8_t idx = 0;
//    for(idx=0; idx<ioMax; idx++){
//        rt_pin_mode(userGpioList[idx].pin, userGpioList[idx].mode);
//    }
    struct netdev *netdev;
    
    rt_memset(&devETHContext,0,sizeof(devETHContext));
    devETHContext.caSel = caSel;
        
    //w5500 init
    devW5500Init(multicastRcvDecode, devETHContext.caSel);
    //w5500 End

    /* 获取网络设备对象 */
    netdev = netdev_get_by_name("e0");
   // netdev = netdev_get_by_name("RyanW5500");
    if (netdev == RT_NULL){
        rt_kprintf("get netdev failed!\n");
    }else{
        /* 使能网络设备 */
        netdev_set_up(netdev);
        /* 设置为默认网络设备 */
        netdev_set_default(netdev);
    }
    if(0x00 == devETHContext.caSel){
        extern void set_if(char* netif_name, char* ip_addr, char* gw_addr, char* nm_addr);
        set_if("e0","10.0.10.13","10.0.0.1","255.255.240.0");
    }else{
        extern void set_if(char* netif_name, char* ip_addr, char* gw_addr, char* nm_addr);
        set_if("e0","10.0.10.13","10.0.0.1","255.255.240.0");
    }

    devETHContext.tcpRcvDecode = tcpRcvDecode;
    devETHContext.multicastRcvDecode = multicastRcvDecode;
    devETHContext.semSend = rt_sem_create("semSend", 0, RT_IPC_FLAG_PRIO);
    

    devETHContext.devETHSrv  = rt_thread_create("devETHSrv", rtThreadDevETHSrv, NULL, 2048, 5, 5);
    if(devETHContext.devETHSrv == RT_NULL){
        rt_kprintf("rt_thread_create failed devETHContext.devETHSrv ...\n");
    }else{
        rt_thread_startup(devETHContext.devETHSrv);
    }

    devETHContext.devMulticastRcv  = rt_thread_create("devMulticastRcv", threadMulticastRcv, NULL, 2048, 5, 5);
    if(devETHContext.devMulticastRcv == RT_NULL){
        rt_kprintf("rt_thread_create failed devETHContext.devMulticastRcv ...\n");
    }else{
        rt_thread_startup(devETHContext.devMulticastRcv);
    }
    
    devETHContext.devMulticast  = rt_thread_create("devMulticast", threadMulticast, NULL, 2048, 5, 5);
    if(devETHContext.devMulticast == RT_NULL){
        rt_kprintf("rt_thread_create failed devETHContext.devMulticast ...\n");
    }else{
        rt_thread_startup(devETHContext.devMulticast);
    }
}

devETH_t* devETHGet(void){
    return &(devETHContext.devETH);
}

//void ethIPConfig(uint8_t caSel){
//    devETHContext.caSel=caSel;
//    if(0x00 == caSel){
//        set_if("e0","10.0.11.155","10.0.0.1","255.255.240.0");
//        devW5500Static("10.0.21.155","10.0.0.1","255.255.240.0");
//    }else{
//        set_if("e0","10.0.12.155","10.0.0.1","255.255.240.0");
//        devW5500Static("10.0.22.155","10.0.0.1","255.255.240.0");
//    }
//}

int8_t devMulticastSend(uint8_t chn,void* buff,uint16_t len){
    int8_t ret = -1;
    
# if 1
    if(0 == chn){
        if(len < MULTICAST_SEND_SIZE){
            rt_memcpy(devETHContext.sendBuff,(uint8_t *)buff,len);
            devETHContext.sendLen = len;
            rt_sem_release(devETHContext.semSend);
            ret = 0x00;
        }
    }else{
        //w5500 send
        devW5500MulSend((rt_uint8_t *)buff,len);
    }
#else
    if(len < MULTICAST_SEND_SIZE){
        rt_memcpy(devETHContext.sendBuff,(uint8_t *)buff,len);
        devETHContext.sendLen = len;
        rt_sem_release(devETHContext.semSend);
        ret = 0x00;
    }
#endif
    
    return ret;
}

/* RT-Thread 官网，支持 TLS 功能 */
//#define SAL_TLS_HOST    "www.rt-thread.org"
//#define SAL_TLS_PORT    443
#define SAL_TLS_HOST    "10.0.11.174"
#define SAL_TLS_PORT    1218
#define SAL_TLS_BUFSZ   1024

static const char *send_data = "GET /download/rt-thread.txt HTTP/1.1\r\n"
    "Host: www.rt-thread.org\r\n"
    "User-Agent: rtthread/4.0.1 rtt\r\n\r\n";

void sal_tls_test(void){
    int ret, i;
    char *recv_data;
    struct hostent *host;
    int sock = -1, bytes_received;
    struct sockaddr_in server_addr;

    /* 通过函数入口参数url获得host地址（如果是域名，会做域名解析） */
    host = gethostbyname(SAL_TLS_HOST);

    recv_data = rt_calloc(1, SAL_TLS_BUFSZ);
    if (recv_data == RT_NULL)
    {
        rt_kprintf("No memory\n");
        return;
    }

    /* 创建一个socket，类型是SOCKET_STREAM，TCP 协议, TLS 类型 */
//    if ((sock = socket(AF_INET, SOCK_STREAM, PROTOCOL_TLS)) < 0)
    if ((sock = socket(AF_INET, SOCK_STREAM, 0)) < 0)
    {
        rt_kprintf("Socket error\n");
        goto __exit;
    }

    /* 初始化预连接的服务端地址 */
    rt_memset(&server_addr,0,sizeof(server_addr));
    server_addr.sin_family = AF_INET;
    server_addr.sin_port = htons(SAL_TLS_PORT);
    server_addr.sin_addr = *((struct in_addr *)host->h_addr);
    //server_addr.sin_addr.s_addr = inet_addr(SAL_TLS_HOST);
    rt_memset(&(server_addr.sin_zero), 0, sizeof(server_addr.sin_zero));

    if (connect(sock, (struct sockaddr *)&server_addr, sizeof(struct sockaddr)) < 0)
    {
        rt_kprintf("Connect fail!\n");
        goto __exit;
    }

    /* 发送数据到 socket 连接 */
    ret = send(sock, send_data, strlen(send_data), 0);
    if (ret <= 0)
    {
        rt_kprintf("send error,close the socket.\n");
        goto __exit;
    }

    /* 接收并打印响应的数据，使用加密数据传输 */
    bytes_received = recv(sock, recv_data, SAL_TLS_BUFSZ  - 1, 0);
    if (bytes_received <= 0)
    {
        rt_kprintf("received error,close the socket.\n");
        goto __exit;
    }

    rt_kprintf("recv data:\n");
    for (i = 0; i < bytes_received; i++)
    {
        rt_kprintf("%c", recv_data[i]);
    }

__exit:
    if (recv_data)
        rt_free(recv_data);

    if (sock >= 0)
        closesocket(sock);
}


//static void rtThreadDevETHSrv(void *parameter){
//    int sock_fd,conn_fd;
//    int ret = -1;
//    struct sockaddr_in sin,cin;
//    socklen_t len;
//    const int srvPort = SAL_TLS_PORT;
//    const char* srvIP = "0.0.0.0";//"192.168.1.33";
//    
//    while(1){
//        if((sock_fd = socket(AF_INET,SOCK_STREAM,0)) < 0){
//            rt_kprintf("socket error");
//        }
//        
//        rt_memset(&sin,0,sizeof(sin));
//        sin.sin_family = AF_INET;
//        sin.sin_port = htons(srvPort);
//        sin.sin_addr.s_addr = inet_addr(srvIP);
//        
//        if(bind(sock_fd,(struct sockaddr*)&sin,sizeof(sin)) < 0){
//            rt_kprintf("bind error");
//        }
//        
//        if(listen(sock_fd,0) < 0){
//            rt_kprintf("listen error");
//        }
//        
//        len = sizeof(cin);
//        rt_memset(&cin,0,sizeof(cin));
//        //if( (conn_fd = accept(sock_fd,NULL,NULL)) <0)
//        if( (conn_fd = accept(sock_fd,(struct sockaddr*)&cin,&len)) <0){
//            rt_kprintf("accept error");
//        }else{
//            //    printf("client port is %x\n",ntohs(cin.sin_port));
//            rt_kprintf("client ip is %s\n",inet_ntoa(cin.sin_addr));
//        }
//
//        while(1){
//            rt_memset(devETHContext.rcvBuff,0,sizeof(devETHContext.rcvBuff));
//            ret = recv(conn_fd, devETHContext.rcvBuff, sizeof(devETHContext.rcvBuff) - 1, 0);
//            if(0x00 < ret){
//                if(NULL != devETHContext.tcpRcvDecode){
//                    devETHContext.tcpRcvDecode(devETHContext.rcvBuff,ret);
//                }
//                rt_kprintf("%s\n",devETHContext.rcvBuff);
//            }else{
//                rt_kprintf("read error");
//                closesocket(sock_fd);
//                break;
//            }
//            rt_thread_mdelay(100);
//        }
//        rt_thread_mdelay(1000);
//    }
//}


//static void threadMulticast(void *parameter){
//	int sock_fd;
//	struct sockaddr_in sin;
//	socklen_t len;
//    const uint32_t PORT = 21218;
//    //char* SRV_IP = "10.0.11.174";
//    char* MUL_IP = "239.255.33.1";
//    int ttl = 64;
//    int count = 0;
//
//    while(1){
//        sock_fd = 0;
//        
//        if((sock_fd = socket(AF_INET,SOCK_DGRAM,0)) < 0){
//            rt_kprintf("socket");
//            rt_thread_mdelay(1000);
//        }else{
//            //设置组播TTL
//            setsockopt(sock_fd, IPPROTO_IP, IP_MULTICAST_TTL, (char *)&ttl, sizeof(ttl)); 
//            setsockopt(sock_fd, IPPROTO_IP, IP_TTL, (char *)&ttl, sizeof(ttl));
//            
//            rt_memset(&sin,0,sizeof(sin));
//            sin.sin_family = AF_INET;
//            sin.sin_port = htons(PORT);
//            sin.sin_addr.s_addr = inet_addr(MUL_IP);
//            
//            do{
//                if(RT_EOK == rt_sem_take (devETHContext.semSend,1000)){
//                    //rt_kprintf("sem ok\r\n");
//                }else{
//                    //rt_kprintf("sem timeout\r\n");
//                }
//                
//                if(0x00 < devETHContext.sendLen){
//                    uint16_t sendLen = devETHContext.sendLen;
//                    uint8_t* pSendBuff = devETHContext.sendBuff;
//                    
//                    len = sendto(sock_fd,pSendBuff,sendLen,0,(struct sockaddr*)&sin,sizeof(sin));
//                    if(len == sendLen){
//                        rt_memset(devETHContext.sendBuff,0,MULTICAST_SEND_SIZE);
//                        devETHContext.sendLen = 0;
//                        devETHContext.devETH.sendError = RESET;
//                        rt_kprintf("multicast send [%d] %d\r\n",count++,len);
//                    }else{
//                        break;
//                    }
//                }
//            }while(1);
//            
//            count = 0;
//            closesocket(sock_fd);
//            devETHContext.devETH.sendError = SET;
//            rt_thread_mdelay(100);
//        }
//    }
//}

/*send and receive in a same socket*/
static void threadMulticast(void *parameter){
	int sock_fd;
	struct sockaddr_in sin,cin;
	socklen_t len;
    const uint32_t PORT = multicastPort;
    //char* SRV_IP = "10.0.11.174";
    char* MUL_IP = multicastIPSend;
    int ttl = 64;
    int count = 0;

    while(1){
        int rcvLen = 0;
        struct ip_mreq mreq;
        sock_fd = 0;
        
        if((sock_fd = socket(AF_INET,SOCK_DGRAM,0)) < 0){
            rt_kprintf("threadMulticast socket error\r\n");
            rt_thread_mdelay(1000);
        }else{
            //set receive timeout
//            struct timeval timeout;
//            timeout.tv_sec = 0;//秒
//            timeout.tv_usec = 10000;//微秒
//            if(setsockopt(sock_fd, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout)) < 0) {
//                closesocket(sock_fd);
//                rt_kprintf("ERR: setsockopt SOL_SOCKET\r\n");
//                rt_thread_mdelay(100);
//                break;
//            }
            //设置组播TTL
            ttl = 64;
            setsockopt(sock_fd, IPPROTO_IP, IP_MULTICAST_TTL, (char *)&ttl, sizeof(ttl)); 
            setsockopt(sock_fd, IPPROTO_IP, IP_TTL, (char *)&ttl, sizeof(ttl));
            
//            rt_memset(&mreq,0,sizeof(mreq));
//            mreq.imr_multiaddr.s_addr = inet_addr(MUL_IP);
//            //mreq.imr_interface.s_addr = inet_addr(SRV_IP);
//            mreq.imr_interface.s_addr = htonl(INADDR_ANY);
//            if(0x00 > setsockopt(sock_fd,IPPROTO_IP,IP_ADD_MEMBERSHIP,&mreq,sizeof(mreq))){
//                closesocket(sock_fd);
//                rt_kprintf("ERR: setsockopt IP_ADD_MEMBERSHIP\r\n");
//                rt_thread_mdelay(100);
//                continue;
//            }
            
//            rt_memset(&sin,0,sizeof(sin));
//            sin.sin_family = AF_INET;
//            sin.sin_port = htons(PORT);
//            sin.sin_addr.s_addr = htonl(INADDR_ANY);//inet_addr(MUL_IP);
            
            //if(bind(sock_fd,(struct sockaddr*)&sin,sizeof(sin)) < 0)
            if(0){
                rt_kprintf("ERR: threadMulticast socket bind\r\n");
            }else{
                do{
                    //receive data from server
                    devETHContext.devETH.rcvError = RESET;
//                    rcvLen = 0;
//                    rt_memset(&cin,0,sizeof(cin));
//                    len = sizeof(cin);
//                    rcvLen = recvfrom(sock_fd,devETHContext.rcvBuff, sizeof(devETHContext.rcvBuff),0,(struct sockaddr*)&cin,&len);
//                    if(0x00<rcvLen && NULL!=devETHContext.multicastRcvDecode){
//                        if(0x00 == devTrdpCheck(devETHContext.rcvBuff,rcvLen)){
//                            devETHContext.multicastRcvDecode(devETHContext.rcvBuff,rcvLen);
//                            rt_kprintf("recv %d bytes from %s\n",rcvLen,inet_ntoa(cin.sin_addr));
//                        }
//                    }
//                    //rcvLen = recvfrom(sock_fd,buf,BUFSIZ,0,NULL,NULL);
                    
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
                            //rt_kprintf("multicast send [%d] %d\r\n",count,len);
                        }else{
                            if(0x00 < count){
                                break;
                            }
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
}


static void threadMulticastRcv(void *parameter){
	int sock_fd;
	struct sockaddr_in sin,cin;
	socklen_t len;
    const uint32_t PORT = multicastPort;
    //char* SRV_IP = "10.0.11.174";
    char* MUL_IP = multicastIPRcv;
    //uint32_t ttl = 64;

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
            //mreq.imr_interface.s_addr = inet_addr(SRV_IP);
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
                    //rcvLen = recvfrom(sock_fd,buf,BUFSIZ,0,NULL,NULL);
                    //rt_kprintf("recv %d bytes from %s\n",rcvLen,inet_ntoa(cin.sin_addr));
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
                        
                        //pBuff = rt_malloc(256);
                        //if(NULL != pBuff)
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
                            //rt_free(pBuff);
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
                    //rcvLen = recvfrom(sock_fd,buf,BUFSIZ,0,NULL,NULL);
                }while(1);
            }
            
            closesocket(sock_fd);
            rt_thread_mdelay(100);
        }
    }
}

#endif




