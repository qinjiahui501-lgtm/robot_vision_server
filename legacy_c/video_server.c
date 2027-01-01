#include <stdio.h>
#include <string.h>
#include <unistd.h>
#include <errno.h>
#include <signal.h>
#include <pthread.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include "test_uart.h"
#include "camera.h"
#include "image_process.h"
#include <linux/videodev2.h>
#include "limits.h"
#include "time.h"

#define SERVER_PORT 8080
#define BACKLOG     10
static pthread_t       uart_tid;
static pthread_t       client_tid;
static pthread_t       cap_tid;
static pthread_t       pid;
static pthread_mutex_t mutex = PTHREAD_MUTEX_INITIALIZER;
static pthread_mutex_t uart_mutex = PTHREAD_MUTEX_INITIALIZER;

static int             led_state = 2;        /* 1=点亮 2=熄灭 */
static int             uart_fd = -1;
static Camera_t cam;
static int g_rx=-1;
static int g_area=0;
static int g_frame_count=0;

static int send_uart(const char*msg)
{
    if(uart_fd<0)return -1;
    pthread_mutex_lock(&uart_mutex);
    ssize_t n=write(uart_fd,msg,strlen(msg));
    int e=(n<0)?errno:0;
    pthread_mutex_unlock(&uart_mutex);
    if (n < 0) 
    {
        if (e != EINTR) fprintf(stderr, "uart write: %s\n", strerror(e));
        return -1;
    } 
    else if ((size_t)n < strlen(msg)) 
    {
        fprintf(stderr, "uart 只写入 %zd/%zu 字节，丢了 %zu 字节\n", n, strlen(msg), strlen(msg) - n);
        return -1;
    }
    return 0;
}

static void send_memu(int client_fd)
{
    char buf[512];
    snprintf(buf, sizeof(buf),
             "\n===============\n"
             "1.点亮led\n"
             "2.熄灭led\n"
             "3.查询\n"
             "0.客户端退出\n"
             "=================\n"
             "请输入菜单编号\n");
    send(client_fd, buf, strlen(buf), 0);
}

static const char *state_name(int a)
{
    switch (a) {
    case 1:  return "点亮";
    case 2:  return "熄灭";
    default: return "未知";
    }
}

static void *led_switch(void *arg)
{
    int last = -1;
    (void)arg;
    while (1) {
        sleep(1);
        pthread_mutex_lock(&mutex);
        int led1 = led_state;
        pthread_mutex_unlock(&mutex);
        if (led1 != last) {                   /* 只在状态变化时打印, 不每秒刷屏 */
            printf("led当前状态是:%s\n", state_name(led1));
            last = led1;
        }
    }
    return NULL;
}

/* 在主线程里处理一个客户端, 返回 1 表示收到 0(要退出程序) */
static void* handle_client(void*arg)
{
    pthread_detach(pthread_self());
    char buf[1024];
    int client_fd=(int)(long)arg;
    int last_state=0;
    send_memu(client_fd);                     /* 连上立刻给菜单 */
    while (1) 
    {
        memset(buf, 0, sizeof(buf));
        int recvlen = (int)recv(client_fd, buf, sizeof(buf) - 1, 0);
        if (recvlen < 0 && errno == EINTR) continue;
        if (recvlen <= 0) {
            printf("客户端已断开\n");
            close(client_fd);
            return NULL;
        }
        buf[recvlen] = '\0';
        printf("Get msg from client 0 : %s", buf);
        fflush(stdout);

        switch (buf[0]) 
        {
            case '1':
            {
                const char *reply;
                pthread_mutex_lock(&mutex);
                last_state=led_state;
                pthread_mutex_unlock(&mutex);
                if (last_state != 2) reply = "请先熄灭led\n";
                else 
                {
                    if(send_uart("A\n")==0)
                    {
                        pthread_mutex_lock(&mutex);
                        led_state = 1;
                        pthread_mutex_unlock(&mutex);
                        reply = "led已点亮\n";
                    }
                    else reply= "串口发送失败\n";  
                }
                send(client_fd, reply, strlen(reply), 0);   /* 一定要回执 */
                send_memu(client_fd);
                break;
            }

            case '2':
            {
                const char *reply;
                pthread_mutex_lock(&mutex);
                last_state=led_state;
                pthread_mutex_unlock(&mutex);
                if (last_state != 1) reply = "请先点亮led\n";
                else 
                { 
                    if(send_uart("B\n")==0)
                    {
                        pthread_mutex_lock(&mutex);
                        led_state = 2;
                        pthread_mutex_unlock(&mutex);
                        reply = "led已熄灭\n";
                    }
                    else reply= "串口发送失败\n";  
                }
                send(client_fd, reply, strlen(reply), 0);
                send_memu(client_fd);
                break;
            }

            case '3':
            {
                pthread_mutex_lock(&mutex);
                int area=g_area;
                int rx=g_rx;
                int frame_count=g_frame_count;
                int state=led_state;
                pthread_mutex_unlock(&mutex);
                char reply[256];
                snprintf(reply,sizeof(reply),"red_x=%d area=%d led=%d frames=%d\n",rx,area,state,frame_count);
                send(client_fd,reply,strlen(reply),0);
                send_memu(client_fd);
                break;
            }

            case '0':
            {
                send(client_fd, "客户端退出\n", strlen("客户端退出\n"), 0);
                close(client_fd);
                return NULL;                         /* 直接告诉主线程: 收工 */
            }

            default:
            {
                send(client_fd, "请输入0~3\n", strlen("请输入0~3\n"), 0);
                send_memu(client_fd);
                break;
            }
        }
    }
}

static void*uart_send_thread(void*arg)
{
    (void)arg;
    int last_area=-1;
    int last_rx=INT_MIN;
    time_t last_time=0;
    while(1)
    {
        pthread_mutex_lock(&mutex);
        int area=g_area;
        int rx=g_rx;
        int fc = g_frame_count;
        pthread_mutex_unlock(&mutex);
        char reply[256];
        time_t now=time(NULL);
        if (last_area != area || last_rx != rx || now != last_time)
        {
            int n=snprintf(reply,sizeof(reply), "X:%d,A:%d,F:%d\n", rx, area, fc);
            if(n>0&&send_uart(reply)==0)
            {
                last_area=area;
                last_rx=rx;
                last_time=now;
            }
            
        }
        usleep(100000);
    }
    return NULL;
}

static void*capture_thread(void*arg)
{
    (void)arg;
    int size=0;
    int errors=0;
    unsigned char*buf=NULL;
    while(1)
    {
        int ret=get_frame(&cam,&buf,&size);
        if(ret==-2) continue;
        if(ret<0)
        {
            if(++errors>=100)
            {
                fprintf(stderr,"摄像头连续采集失败\n");
                break;
            }
            usleep(20000);
            continue;
        }
        errors=0;
        int rx=-1;
        int area=0;
        if(cam.pixfmt==V4L2_PIX_FMT_YUYV)
        {
            rx=red_centroid_x(buf,cam.W,cam.H,cam.BPL,&area);
        }
        pthread_mutex_lock(&mutex);
        g_area=area;
        g_rx=rx;
        g_frame_count++;
        pthread_mutex_unlock(&mutex);

        free_frame(&cam,ret);
    }
    return NULL;
}

int main(void)
{
    if (init_camera("/dev/video0", &cam, CAM_NBUF, V4L2_PIX_FMT_YUYV) < 0) {
    fprintf(stderr, "摄像头初始化失败\n");
    return -1;
    }
    uart_fd=uart_cinfiguration("/dev/ttyUSB0",115200,8,'N',1);
    if(uart_fd<0)
    {
        fprintf(stderr,"串口配置失败\n");
        return -1;
    }
    printf("串口配置成功\n");
    int tcpserver, client_fd, opt = 1;
    socklen_t addrlen;
    struct sockaddr_in server_addr, client_addr;

    signal(SIGPIPE, SIG_IGN);                 /* 客户端先断开时 send 不杀进程 */

    tcpserver = socket(AF_INET, SOCK_STREAM, 0);
    if (tcpserver == -1) {
        fprintf(stderr, "socket失败,失败原因:%s,错误位置:%d行\n", strerror(errno), __LINE__);
        return -1;
    }
    setsockopt(tcpserver, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));

    memset(&server_addr, 0, sizeof(server_addr));
    server_addr.sin_family      = AF_INET;
    server_addr.sin_addr.s_addr = htonl(INADDR_ANY);
    server_addr.sin_port        = htons(SERVER_PORT);

    if (bind(tcpserver, (const struct sockaddr *)&server_addr, sizeof(server_addr)) == -1) {
        fprintf(stderr, "bind失败,失败原因:%s,错误位置:%d行\n", strerror(errno), __LINE__);
        return -1;
    }
    if (listen(tcpserver, BACKLOG) == -1) {
        fprintf(stderr, "listen失败,失败原因:%s,错误位置:%d行\n", strerror(errno), __LINE__);
        return -1;
    }

    if(pthread_create(&client_tid, NULL, led_switch, NULL)!=0) perror("pthread_create led_switch");
    if (pthread_create(&cap_tid, NULL, capture_thread, NULL) != 0) perror("pthread_create capture_thread");
    if(pthread_create(&uart_tid,NULL,uart_send_thread,NULL)!=0) perror("pthread_create uart_send_thread");
    printf("端口 %d 已监听, 等待客户端连接...\n", SERVER_PORT);
    fflush(stdout);

    addrlen = sizeof(client_addr);
    while (1)
    {
        client_fd = accept(tcpserver, (struct sockaddr *)&client_addr, &addrlen);
        if (client_fd == -1) {
            fprintf(stderr, "accept失败,失败原因:%s,错误位置:%d行\n", strerror(errno), __LINE__);
            close(tcpserver);
            return -1;
        }
        printf("Get connect from client : %s\n", inet_ntoa(client_addr.sin_addr));
        fflush(stdout);

        if (pthread_create(&pid, NULL, handle_client, (void*)(long)client_fd) != 0) {
            perror("pthread_create handle_client");
            close(client_fd);
        }
    }
    close(client_fd);
    close(tcpserver);
    printf("server exit\n");
    return 0;                        /* 进程退出, 监控线程一并结束 */
}
