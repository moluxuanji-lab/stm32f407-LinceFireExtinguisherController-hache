

#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include <errno.h>

#include <board.h>
#include <rtthread.h>
#include <rtdevice.h>
#include <rtdbg.h>
#include "netdev_ipaddr.h"
#include "netdev.h"
#include "netdb.h"
#include "sys/socket.h"
#include "sal_socket.h"
#include "sal_netdb.h"
#include "drv_spi.h"

#include "RyanW5500.h"
#include "RyanW5500Socket.h"
#include "RyanW5500Log.h"
#include "devRyanW5500.h"

#ifdef PKG_USING_RYANW5500_EXAMPLE

#define multicastSendIP     "239.255.21.13"
#define multicastRecvIP     "239.255.11.13"
#define multicastSendPort   17224
#define multicastRecvPort   17224
//"10.0.21.155","10.0.0.1","255.255.240.0"
//static char* localAddr[4] = {"10.0.21.155","10.0.22.155","10.0.21.155","10.0.22.155"};
static char* localAddr[4] = {"10.0.10.13","10.0.10.23","10.0.10.13","10.0.10.23"};
#define MULTICAST_SEND_SIZE 512


static struct{
    eNetRcvDecode_f multicastRcvDecode;
    rt_uint8_t ipSel;
    FlagStatus sendError;
    rt_sem_t semSend;
    rt_uint16_t sendLen;
    uint8_t sendBuff[MULTICAST_SEND_SIZE];
    rt_uint32_t rcvLastTimes;
}w5500Context;

static struct netdev *RyanNetdev = NULL;
static void multicastEchoServiceTask(void *argument);

static void neDevStatusChangeCallback(struct netdev *netdev, enum netdev_cb_type type){
    rlog_i("w5500 nedev state: %d, threadName: %s", type, rt_thread_self()->name);
}

static int w5500Start(rt_uint8_t ipSel){
    wiz_NetInfo netInfo = {0};
    uint8_t ipStrArr[4] = {0};

    // mac地址有48bit
    // mac地址高24bit表示网卡制造商，由IEEE分配，称为OUI（组织唯一标识符）, 低24bit为网卡制造商分配的唯一编号
    // mac地址首位偶数单播，首位奇数为多播地址,多播作为设备地址是无效(第48bit 0 单播， 1 多播)
    // 广播mac地址:FF-FF-FF-FF-FF-FF
    // 第一个字节一般为00
    uint8_t myMac[6] = {0x00, 0x08, 0xdc, 0x2f, 0x0c, 0x37};

    // stm32可以使用唯一96Bit芯片序列号
     myMac[3] = (*(uint32_t *)(UID_BASE + 0))%256;
     myMac[4] = (*(uint32_t *)(UID_BASE + 4))%256;
     myMac[5] = (*(uint32_t *)(UID_BASE + 8))%256;

    memcpy(netInfo.mac, myMac, sizeof(netInfo.mac));

    // 用户也使用随机数来，需要支持rand函数才行
    // ?但操作系统启动时间几乎时恒定的，ms时钟，可能造成随机数种子相同，随机数也一样的可能性
    // srand(rt_tick_get()); // 设立随机数种子
    // myMac[3] = rand() % 254 + 0;// 生成0~254的随机数
    // srand(rt_tick_get()); // 设立随机数种子
    // myMac[4] = rand() % 254 + 0;// 生成0~254的随机数
    // srand(rt_tick_get()); // 设立随机数种子
    // myMac[5] = rand() % 254 + 0;// 生成0~254的随机数
    w5500Context.ipSel = ipSel%0x04;
    inet_pton(AF_INET, localAddr[w5500Context.ipSel], &ipStrArr);
    memcpy(netInfo.ip, ipStrArr, 4);
    
    inet_pton(AF_INET, "255.255.240.0", &ipStrArr);
    memcpy(netInfo.sn, ipStrArr, 4);

    inet_pton(AF_INET, "10.0.0.1", &ipStrArr);
    memcpy(netInfo.gw, ipStrArr, 4);

    // inet_pton(AF_INET, "192.168.1.1", &ipStrArr);
//    inet_pton(AF_INET, "114.114.114.114", &ipStrArr);
//    memcpy(netInfo.dns, ipStrArr, 4);

    netInfo.dhcp = NETINFO_STATIC; // 使能dhcp

    if (0 != RyanW5500Init(&netInfo)) { // 初始化w5500并启动
        rlog_e("w5500 init error");
        return -1;
    }

    RyanNetdev = netdev_get_by_name("RyanW5500"); // netdev
    if (NULL == RyanNetdev){
        rlog_e("No device found");
        return -1;
    }

    //netdev_set_default(RyanNetdev);
    netdev_set_status_callback(RyanNetdev, neDevStatusChangeCallback);

    if(0x00 == w5500Context.ipSel){
        w5500Static("10.0.21.155","10.0.0.1","255.255.240.0");
    }else{
        w5500Static("10.0.22.155","10.0.0.1","255.255.240.0");
    }

    rlog_i("w5500 start success\r\n");

    return 0;
}

// TCP并发ECHO服务器
static void deal_client_fun(void *argument){
    int fd = *(int *)argument; // 通过arg获得已连接套接字
    char buf[512] = {0};

    // struct timeval tv = {
    //     .tv_sec = 2,
    //     .tv_usec = 0};
    // setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, (char *)&tv, sizeof(struct timeval)); // 设置接收超时

    while (1){
        // 获取客户端请求
        int len = recv(fd, buf, sizeof(buf), 0);
        if (len <= 0){
            if ((errno == EAGAIN ||      // 套接字已标记为非阻塞，而接收操作被阻塞或者接收超时
                 errno == EWOULDBLOCK || // 发送时套接字发送缓冲区已满，或接收时套接字接收缓冲区为空
                 errno == EINTR))        // 操作被信号中断
            {
                rlog_w("接收超时...........");
                continue;
            }

            rlog_e("遇到错误, 退出 socket: %d, len: %d", fd, len);
            closesocket(fd);
            return;
        }

        // rt_kprintf("客户端的请求为:%s recv:%d", buf, len);
        send(fd, buf, len, 0); // 回应客户端
    }
}

static void tcpEchoTask(void *argument)
{
    int32_t port = (int32_t)argument;

    while (1){
        // 创建一个tcp监听套接字
        int sockfd = socket(AF_INET, SOCK_STREAM, 0);

        // 使用bind函数 给监听套接字 绑定固定的ip以及端口
        struct sockaddr_in my_addr = {
            .sin_family = AF_INET,                 // 协议族
            .sin_port = htons(port),               // 端口号
            .sin_addr.s_addr = htonl(INADDR_ANY)}; // 设置地址

        bind(sockfd, (struct sockaddr *)&my_addr, sizeof(my_addr));

        // 使用listen创建连接队列 主动变被动
        listen(sockfd, 2);

        while (1){
            // 使用accpet函数从连接队列中 提取已完成的连接 得到已连接套接字
            struct sockaddr_in cli_addr;
            socklen_t cli_len = sizeof(cli_addr);
            int new_fd = accept(sockfd, (struct sockaddr *)&cli_addr, &cli_len);
            if (new_fd < 0)
                break;

            // new_fd代表的是客户端的连接   cli_addr存储是客户端的信息
            rlog_i("客户端: %s, port: %hu, 连接了服务器", inet_ntoa(cli_addr.sin_addr.s_addr), ntohs(cli_addr.sin_port));

            rt_thread_t idex = rt_thread_create("socket123123123", deal_client_fun, (void *)&new_fd, 2048, 12, 5);
            if (idex != NULL)
                rt_thread_startup(idex);
        }

        // 关闭监听套接字
        closesocket(sockfd);
    }
}

static void udpEchoServiceTask(void *argument)
{
    int32_t port = (int32_t)argument;

    // 创建通讯的udp套接字(没有port， ip)
    int sockfd = socket(AF_INET, SOCK_DGRAM, 0);
    rlog_i("UDP套接字sockfd=%d", sockfd);

    // 定义一个IPv4地址结构, 存放客户端的地址信息(本地主机)
    struct sockaddr_in myAddr = {
        .sin_family = AF_INET,
        .sin_port = htons(port),
        .sin_addr.s_addr = htonl(INADDR_ANY)};

    // 给udp套接字 bind绑定一个固定的地址信息
    bind(sockfd, (struct sockaddr *)&myAddr, sizeof(myAddr));

    // 定义一个IPv4地址结构  存放发送者的数据
    struct sockaddr_in from_addr;
    socklen_t fromLen = sizeof(from_addr);
    char buf[512] = {0};

    while (1)
    {
        int len = recvfrom(sockfd, buf, sizeof(buf), 0,
                           (struct sockaddr *)&from_addr, &fromLen);
        if (len <= 0)
        {
            if ((errno == EAGAIN ||      // 套接字已标记为非阻塞，而接收操作被阻塞或者接收超时
                 errno == EWOULDBLOCK || // 发送时套接字发送缓冲区已满，或接收时套接字接收缓冲区为空
                 errno == EINTR))        // 操作被信号中断
            {
                rlog_w("接收超时...........");
                continue;
            }

            rlog_e("遇到错误, 退出 socket: %d, len: %d", sockfd, len);
            break;
        }

        // rlog_i("udp echo service, 消息来自: %s, port: %hu", inet_ntoa(from_addr.sin_addr), ntohs(from_addr.sin_port));
        // rlog_i("udp echo service, len: %d, msg: %s", len, buf);

        sendto(sockfd, buf, len, 0, (struct sockaddr *)&from_addr, sizeof(from_addr));

        memset(buf, 0, len);
    }

    // 关闭套接字
    closesocket(sockfd);
}

static void multicastEchoServiceTask(void *argument){
    int32_t port = (int32_t)argument;

    rt_thread_mdelay(10000);
    rt_thread_mdelay(10000);
    while(1){
        int sockfd = socket(AF_WIZ, SOCK_DGRAM, 0);
        
        // 让sockfd有一个固定的IP端口
        struct sockaddr_in my_addr = {
            .sin_family = AF_INET,
            .sin_port = htons(port),
            .sin_addr.s_addr = inet_addr(localAddr[w5500Context.ipSel])};//htonl(INADDR_ANY)};//
        
        bind(sockfd, (struct sockaddr *)&my_addr, sizeof(my_addr));
        
        // 224.0.0.1 ~ 239.255.255.254 任意一个IP地址 都代表一个多播组
        // 加入到多播组 
        struct ip_mreq mreq = {
            .imr_multiaddr.s_addr = inet_addr(multicastRecvIP),
            .imr_interface.s_addr = htonl(INADDR_ANY)};
        setsockopt(sockfd, IPPROTO_IP, IP_ADD_MEMBERSHIP, &mreq, sizeof(mreq));
        
        while (1){
            struct sockaddr_in from_addr = {0};
            socklen_t fromLen = sizeof(from_addr);
            char buf[512] = {0};
            int len = 0;
            
            rt_memset(buf,0,sizeof(buf));
            len = recvfrom(sockfd, buf, sizeof(buf), 0,(struct sockaddr *)&from_addr, &fromLen);
            if (len <= 0){
                if ((errno == EAGAIN ||      // 套接字已标记为非阻塞，而接收操作被阻塞或者接收超时
                     errno == EWOULDBLOCK || // 发送时套接字发送缓冲区已满，或接收时套接字接收缓冲区为空
                         errno == EINTR)){        // 操作被信号中断
                             rlog_w("multicast, receive timeout...........");
                             continue;
                         }
                
                //rlog_e("multicast error and exit, socket: %d, len: %d", sockfd, len);
                break;
            }else{
                //rlog_i("multicast receive from: %s, port: %hu", inet_ntoa(from_addr.sin_addr), ntohs(from_addr.sin_port));
                //rlog_i("multicast, len: %d, msg: %s", len, buf);
                if(NULL != w5500Context.multicastRcvDecode){
                    w5500Context.multicastRcvDecode(buf,len,1);
                }
            }
        }
        
        closesocket(sockfd);
        rt_thread_mdelay(100);
    }
}


static void multicastEchoClientTask(void *argument){
    rt_thread_mdelay(10000);
    rt_thread_mdelay(10000);
    while(1){
        int sockfd = socket(AF_WIZ, SOCK_DGRAM, 0);
        
        // 让sockfd有一个固定的IP端口
        struct sockaddr_in my_addr = {
            .sin_family = AF_INET,
            .sin_port = htons(multicastSendPort),
            .sin_addr.s_addr = inet_addr(localAddr[w5500Context.ipSel])};//htonl(INADDR_ANY)};//
        
        bind(sockfd, (struct sockaddr *)&my_addr, sizeof(my_addr));
        
        // 224.0.0.1 ~ 239.255.255.254 任意一个IP地址 都代表一个多播组
        // 加入到多播组 
        struct ip_mreq mreq = {
            .imr_multiaddr.s_addr = inet_addr(multicastSendIP),
            .imr_interface.s_addr = htonl(INADDR_ANY)};
        setsockopt(sockfd, IPPROTO_IP, IP_ADD_MEMBERSHIP, &mreq, sizeof(mreq));
        
        do{
            //send data to server
            if(0x00 < w5500Context.sendLen){
                uint16_t sendLen = w5500Context.sendLen;
                uint8_t* pSendBuff = w5500Context.sendBuff;
                
                struct sockaddr_in cin = {
                    .sin_family = AF_INET,
                    .sin_port = htons(multicastSendPort),//htons(port),
                    .sin_addr.s_addr = inet_addr(multicastSendIP)};//inet_addr("10.0.21.155")};//htonl(INADDR_ANY)};//
                int len = 0;
                
                len = sendto(sockfd,pSendBuff,sendLen,0,(struct sockaddr*)&cin,sizeof(cin));
                if(len == sendLen){
                    rt_memset(w5500Context.sendBuff,0,MULTICAST_SEND_SIZE);
                    w5500Context.sendLen = 0;
                    w5500Context.sendError = RESET;
                    w5500Context.rcvLastTimes = rt_tick_get_millisecond();
                    //rt_kprintf("multicast send [%d] %d\r\n",count,len);
                }else{
                    break;
                }
            }else{
                rt_thread_mdelay(10);
            }
//            struct sockaddr_in cin = {
//            .sin_family = AF_INET,
//            .sin_port = htons(multicastSendPort),//htons(port),
//            .sin_addr.s_addr = inet_addr(multicastSendIP)};//inet_addr("10.0.21.155")};//htonl(INADDR_ANY)};//
//            int len = 0;
//            len = sendto(sockfd,"test",4,0,(struct sockaddr*)&cin,sizeof(cin));
//            if(len <= 0){
//                rt_kprintf("W5500 multicast send error\r\n");
//                break;
//            }
//            rt_thread_mdelay(1000);
        }while(1);
        
        closesocket(sockfd);
        rt_thread_mdelay(1000);
    }
}

void w5500Static(char* ip_addr, char* gw_addr, char* nm_addr){
    // 测试netDev
    netdev_dhcp_enabled(RyanNetdev, RT_FALSE);

    //  设置网卡 IP 地址
    uint32_t addr = inet_addr(ip_addr);
    netdev_set_ipaddr(RyanNetdev, (const ip_addr_t *)&addr);
    
    //  设置网卡网关地址
    addr = inet_addr(gw_addr);
    netdev_set_gw(RyanNetdev, (const ip_addr_t *)&addr);
    //  设置网卡子网掩码地址
    addr = inet_addr(nm_addr);
    netdev_set_netmask(RyanNetdev, (const ip_addr_t *)&addr);
    
    //addr = inet_addr("114.114.114.114");
    //netdev_set_dns_server(RyanNetdev, 0, (const ip_addr_t *)&addr);
    rlog_w("w5500Static");
}

static int w5500Dhcp(int argc, char *argv[])
{
    netdev_dhcp_enabled(RyanNetdev, RT_TRUE);
    rlog_w("w5500Dhcp");
    return 0;
}

static int w5500UdpClient(int argc, char *argv[])
{
    if (argc < 4)
    {
        rlog_w("请输入udp服务器的IP, port ");
        return 0;
    }

    char *serviceIP = argv[2];
    int32_t servicePort = atoi(argv[3]);

    // 创建通讯的udp套接字(没有port， ip)
    int sockfd = socket(AF_INET, SOCK_DGRAM, 0);
    rlog_i("UDP客户端套接字sockfd: %d", sockfd);

    // 定义一个IPv4地址结构, 存放服务器的地址信息(目标主机)
    struct sockaddr_in ser_addr = {
        .sin_family = AF_INET,
        .sin_port = htons(servicePort),         // 将主机字节序转换成网络字节序
        .sin_addr.s_addr = inet_addr(serviceIP) // 将服务器ip地址转换为32位整型数据
    };

    char buf[] = "This is a udp client test message";
    sendto(sockfd, buf, strlen(buf),
           0, (struct sockaddr *)&ser_addr, sizeof(ser_addr));

    // 关闭套接字
    closesocket(sockfd);
    return 0;
}

static int w5500UdpService(int argc, char *argv[])
{
    if (argc < 3)
    {
        rlog_w("请输入udpService的port ");
        return 0;
    }

    int32_t port = atoi(argv[2]);
    static rt_thread_t hid = NULL;
    if (NULL != hid)
    {
        rlog_w("udp服务器已启动, 请勿重复创建");
        return -1;
    }

    // 创建WIZnet SPI RX线程
    hid = rt_thread_create("udpService",       // 线程name
                           udpEchoServiceTask, // 线程入口函数
                           (void *)port,       // 线程入口函数参数
                           2048,               // 线程栈大小
                           18,                 // 线程优先级
                           5);                 // 线程时间片

    if (NULL == hid)
    {
        rlog_w("创建udp echo线程失败");
        return -1;
    }

    rt_thread_startup(hid);
    rlog_i("udp echo服务器启动成功 service: %s, port: %d", inet_ntoa(RyanNetdev->ip_addr), port);

    return 0;
}

static int w5500TcpClient(int argc, char *argv[])
{
    if (argc < 4)
    {
        rlog_w("请输入tcp服务器的IP, port ");
        return 0;
    }

    char *serviceIP = argv[2];
    int32_t servicePort = atoi(argv[3]);

    int32_t result = 0;

    // 创建一个TCP套接字 SOCK_STREAM
    int sockfd = socket(AF_INET, SOCK_STREAM, 0);
    rlog_i("TCP客户端套接字sockfd: %d", sockfd);

    // bind是可选的,这里使用，纯粹为了演示
    // !此库w5500实现, 不推荐使用bind，使用bind会释放之前申请socket，重新申请。这是因为w5500特性造成
    struct sockaddr_in my_addr = {
        .sin_family = AF_INET,
        .sin_port = htons(45876),
        .sin_addr.s_addr = htonl(INADDR_ANY)};
    bind(sockfd, (struct sockaddr *)&my_addr, sizeof(my_addr));

    // connect链接服务器
    struct sockaddr_in ser_addr = {
        .sin_family = AF_INET,
        .sin_port = htons(servicePort),         // 服务器的端口
        .sin_addr.s_addr = inet_addr(serviceIP) // 服务器的IP
    };

    // 如果sockfd没有绑定固定的IP以及端口
    // 正常情况，在调用connect时候 系统给sockfd分配自身IP以及随机端口
    // 堆区此库W5500实现，是在socket时进行绑定的
    result = connect(sockfd, (struct sockaddr *)&ser_addr, sizeof(ser_addr));
    if (0 != result)
    {
        rlog_i("connect错误, 目标ip: %s, 目标端口: %d, err code: %s", serviceIP, servicePort, strerror(errno));
        return -1;
    }

    char buf[] = "This is a tdp client test message";

    result = send(sockfd, buf, strlen(buf), 0);
    if (result < 0)
    {
        rlog_i("send错误, 目标ip: %s, 目标端口: %s, err code: %s", serviceIP, servicePort, strerror(errno));
        return -1;
    }

    // 关闭套接字
    closesocket(sockfd);
    return 0;
}

/**
 * @brief
 * !注意: 由于W5500一个socket只能listen一个连接
 * !RyanW5500库实现的listen多连接，原有服务器套接字不使用，
 * !accept时会保证服务器socket链表中有一个套接字进行listen，当有客户端连接时，返回此套接字
 *
 * @param argc
 * @param argv
 * @return int
 */
static int w5500tcpService(int argc, char *argv[])
{
    if (argc < 3)
    {
        rlog_w("请输入tcpService的port ");
        return 0;
    }

    int32_t port = atoi(argv[2]);

    static rt_thread_t hid = NULL;
    if (NULL != hid)
    {
        rlog_w("tcp服务器已启动, 请勿重复创建");
        return -1;
    }

    // 创建WIZnet SPI RX线程
    hid = rt_thread_create("tcpService", // 线程name
                           tcpEchoTask,  // 线程入口函数
                           (void *)port, // 线程入口函数参数
                           2048,         // 线程栈大小
                           16,           // 线程优先级
                           5);           // 线程时间片

    if (NULL == hid)
    {
        rlog_w("创建tcp echo线程失败");
        return -1;
    }

    rt_thread_startup(hid);
    rlog_i("tcp echo服务器启动成功 service: %s, port: %d", inet_ntoa(RyanNetdev->ip_addr), port);

    return 0;
}

static int w5500Broadcast(int argc, char *argv[])
{

    if (argc < 4)
    {
        rlog_w("请输入broadcast发送的port和消息内容 ");
        return 0;
    }

    int32_t port = atoi(argv[2]);
    char *msg = argv[3];

    // udp支持广播
    int sockfd = socket(AF_INET, SOCK_DGRAM, 0);

    // 让sockfd支持广播
    int yes = 1;
    setsockopt(sockfd, SOL_SOCKET, SO_BROADCAST, &yes, sizeof(yes));

    // 发送广播地址（目的地址 是广播地址）
    struct sockaddr_in dst_addr = {
        .sin_family = AF_INET,
        .sin_port = htons(port),
        .sin_addr.s_addr = inet_addr("255.255.255.255")};

    sendto(sockfd, msg, strlen(msg), 0,
           (struct sockaddr *)&dst_addr, sizeof(dst_addr));

    closesocket(sockfd);

    rlog_i("broadcast发送成功");
    return 0;
}

/**
 * @brief
 * !注意：RyanW5500 socket组播实现不支持加入多个组播组，这是由W5500硬件限制的.
 * !这和tcp服务器一样,虽然可以像tcp listen一样实现多组播，但考虑多组播功能并不常用，且实现较为复杂且占资源，暂时没有实现多组播
 * !目前如果需要加入多个组播的话，就申请多个socket分别加入组播组吧
 * !socket加入多播组后，sendto消息只能发送给多播组，这是w5500硬件限制的，如果想单播回复组播收到的信息，需要重新创建socket
 *
 * @param argc
 * @param argv
 * @return int
 */
static int w5500Multicast(void){
    int32_t port = multicastRecvPort;
    rt_thread_t hid = NULL;

    // 创建WIZnet SPI RX线程
    hid = rt_thread_create("multicastServer",              // 线程name
                           multicastEchoServiceTask, // 线程入口函数
                           (void *)port,             // 线程入口函数参数
                           2048,                     // 线程栈大小
                           4,                       // 线程优先级
                           5);                       // 线程时间片
    rt_thread_startup(hid);
    
    // 创建WIZnet SPI TX线程
    hid = rt_thread_create("multicastClient",              // 线程name
                           multicastEchoClientTask, // 线程入口函数
                           (void *)port,             // 线程入口函数参数
                           2048,                     // 线程栈大小
                           19,                       // 线程优先级
                           5);                       // 线程时间片
    rt_thread_startup(hid);
    
    rlog_i("w5500 multicast start ok\r\n");
    return 0;
}

static int w5500dhcpLeasetime(int argc, char *argv[])
{
    if (RT_TRUE != netdev_is_dhcp_enabled(RyanNetdev))
    {
        rlog_w("dhcp服务未启动, 目前处于静态ip状态");
        return 0;
    }

    rlog_i("租期总时长：%d s, 剩余时长: %d s", getDHCPLeaseTime() / 1000, getDHCPRemainLeaseTime() / 1000);
    return 0;
}

static int w5500GetNetInfo(int argc, char *argv[])
{
    uint8_t tmpstr[6] = {0};
    wiz_NetInfo netinfo = {0};
    ctlwizchip(CW_GET_ID, (void *)tmpstr);
    ctlnetwork(CN_GET_NETINFO, (void *)&netinfo); // 获取网络信息

    if (NETINFO_DHCP == netinfo.dhcp)
        rlog_i("=== %s NET CONF : DHCP ===", (char *)tmpstr);
    else
        rlog_i("=== %s NET CONF : Static ===", (char *)tmpstr);

    rlog_i("MAC: %02X:%02X:%02X:%02X:%02X:%02X", netinfo.mac[0], netinfo.mac[1], netinfo.mac[2],
           netinfo.mac[3], netinfo.mac[4], netinfo.mac[5]);
    rlog_i("SIP: %d.%d.%d.%d", netinfo.ip[0], netinfo.ip[1], netinfo.ip[2], netinfo.ip[3]);
    rlog_i("GAR: %d.%d.%d.%d", netinfo.gw[0], netinfo.gw[1], netinfo.gw[2], netinfo.gw[3]);
    rlog_i("SUB: %d.%d.%d.%d", netinfo.sn[0], netinfo.sn[1], netinfo.sn[2], netinfo.sn[3]);
    rlog_i("DNS: %d.%d.%d.%d", netinfo.dns[0], netinfo.dns[1], netinfo.dns[2], netinfo.dns[3]);
    rlog_i("===========================");

    return 0;
}

static int w5500GetHostByName(int argc, char *argv[])
{
    if (argc < 4)
    {
        rlog_w("请输入版本、带解析的域名信息。 版本1使用线程安全版本, 0非线程安全版本");
        return 0;
    }

    uint8_t choice = atoi(argv[2]);
    char *nameStr = argv[3];

    if (0 == choice)
    {
        struct hostent *hent;
        hent = gethostbyname(nameStr);

        if (NULL == hent)
        {
            rlog_e("gethostbyname error for hostname: %s", nameStr);
            return 0;
        }

        rlog_i("name: %s, addrtype: %d, AF_INET: %d, len:%d",
               hent->h_name, hent->h_addrtype, AF_INET,
               hent->h_length);

        for (uint8_t i = 0; hent->h_aliases[i]; i++)
            rlog_i("alias hostname: %s", hent->h_aliases[i]);

        for (uint8_t i = 0; hent->h_addr_list[i]; i++)
            rlog_i("host addr is: %s", inet_ntoa(*(struct in_addr *)hent->h_addr_list[i]));
    }

    else
    {
        char buf[512];
        int ret;
        struct hostent hostinfo, *phost;

        if (0 != gethostbyname_r(nameStr, &hostinfo, buf, sizeof(buf), &phost, &ret))
        {
            rlog_e("gethostbyname: %s, ret:%d", nameStr, ret);
            return 0;
        }

        rlog_i("name: %s, addrtype: %d, AF_INET: %d, len: %d",
               phost->h_name, phost->h_addrtype, AF_INET,
               phost->h_length);

        for (uint8_t i = 0; hostinfo.h_aliases[i]; i++)
            rlog_i("alias hostname: %s", hostinfo.h_aliases[i]);

        for (uint8_t i = 0; hostinfo.h_addr_list[i]; i++)
            rlog_i("host addr is: %s", inet_ntoa(*((struct in_addr *)hostinfo.h_addr_list[i])));
    }

    return 0;
}

static int w5500GetAddrInfo(int argc, char *argv[])
{
    if (argc < 4)
    {
        rlog_w("请输入要解析的域名和端口");
        return 0;
    }

    char *nameStr = argv[2];
    char *namePort = argv[3];

    struct addrinfo *addrList = NULL,
                    *aip;

    struct addrinfo hints = {0};

    int result = getaddrinfo(nameStr, namePort, &hints, &addrList);
    if (0 != result)
    {
        rlog_e("getaddrinfo: %s ret:%d", nameStr, result);
        return 0;
    }

    struct sockaddr_in *sinp;
    const char *addr;
    char buf[40];

    for (aip = addrList; aip != NULL; aip = aip->ai_next)
    {
        sinp = (struct sockaddr_in *)aip->ai_addr;
        addr = inet_ntop(AF_INET, &sinp->sin_addr, buf, sizeof(buf));
        rlog_i("addr: %s, port: %d", addr ? addr : "unknow ", ntohs(sinp->sin_port));
    }

    if (NULL != addrList)
        freeaddrinfo(addrList);

    return 0;
}

/**
 * @brief mqtt msh命令
 *
 */
//struct RyanW5500CmdDes
//{
//    const char *cmd;
//    const char *explain;
//    int (*fun)(int argc, char *argv[]);
//};
//
//static int w5500Help(int argc, char *argv[]);
//static struct RyanW5500CmdDes cmdTab[] = {
//    {"help", "打印帮助信息", w5500Help},
//    {"start", "启动RyanW5500", w5500Start},
//    {"static", "netdev设置w5500静态地址,如果触发了ip变化,会关闭所有已连接socket", w5500Static},
//    {"dhcp", "netdev设置w5500 dhcp,如果触发了ip变化,会关闭所有已连接socket", w5500Dhcp},
//    {"udpClient", "w5500 udp客户端 param: ip, port", w5500UdpClient},
//    {"udpService", "w5500 udp echo服务器 param: port", w5500UdpService},
//    {"tcpClient", "w5500 tcp客户端 param: ip, port", w5500TcpClient},
//    {"tcpService", "w5500 tcp 多线程echo服务器 param: port", w5500tcpService},
//    {"broadcast", "w5500 广播 param: port, msg", w5500Broadcast},
//    {"multicast", "w5500 多播 echo服务器 param: port", w5500Multicast},
//
//    {"dhcpLease", "w5500 获取dhcp租期和剩余时间", w5500dhcpLeasetime},
//    {"netInfo", "w5500 获取芯片内部配置信息", w5500GetNetInfo},
//    {"gethostbyname", "w5500 根据域名解析地址信息", w5500GetHostByName},
//    {"getaddrinfo", "w5500 根据域名解析地址信息", w5500GetAddrInfo}
//};

//static int w5500Help(int argc, char *argv[])
//{
//
//    for (uint8_t i = 0; i < sizeof(cmdTab) / sizeof(cmdTab[0]); i++)
//        rt_kprintf("w5500 %-16s %s\r\n", cmdTab[i].cmd, cmdTab[i].explain);
//
//    return 0;
//}

void devRyanW5500Init(eNetRcvDecode_f multicastRcvDecode,rt_uint8_t ipSel){
    rt_memset(&w5500Context,0,sizeof(w5500Context));
    w5500Context.multicastRcvDecode = multicastRcvDecode;
    w5500Context.semSend = rt_sem_create("w5500SendSem", 0, RT_IPC_FLAG_PRIO);
    w5500Start(ipSel);
//    devRyanW5500Multicast();
}

void devRyanW5500Multicast(void){
    w5500Multicast();
}

void devRyanW5500MulSend(void* buff,rt_uint16_t len){
    if(0x00<len){
        if(len > MULTICAST_SEND_SIZE){
            len = MULTICAST_SEND_SIZE;
        }
        w5500Context.sendLen = len;
        rt_memcpy(w5500Context.sendBuff,(uint8_t *)buff,len);
        rt_sem_release(w5500Context.semSend);
    }
}

#endif
