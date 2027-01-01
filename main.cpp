/* main.cpp —— 程序的入口：抓帧线程 + 串口发送线程 + TCP 服务线程
 *
 * 整体结构（和 C 版 video_server.c 一样）：
 *   main 线程        accept 循环，每来一个客户端就开一个线程处理菜单
 *   capture_thread   不停 grab 一帧 → 识别红色 → 写全局结果 → release 归还缓冲
 *   uart_send_thread 每 100ms 看一次结果，有变化（或每秒一次）就通过串口发给 STM32
 *   led_switch       每秒看一次 LED 状态，有变化就打印
 *
 * 共享变量（g_rx / g_area / g_frame_count / g_led_state）被多个线程同时读写，
 * 所以用 g_mutex 保护；串口只有一个 fd，client 线程和 uart 线程都会写，
 * 所以串口写入另外用 g_uart_mutex 保护。
 */
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <climits>
#include <ctime>
#include <csignal>
#include <cerrno>
#include <mutex>
#include <thread>

#include <unistd.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <linux/videodev2.h>

#include "camera.hpp"
#include "image_process.hpp"
#include "Uart.hpp"

#define SERVER_PORT 8080
#define BACKLOG     10

/* ---------- 共享状态：所有跨线程访问都走 g_mutex ---------- */
static std::mutex g_mutex;          /* 保护下面四个 g_ 变量 */
static std::mutex g_uart_mutex;     /* 保护 g_uart 的写入，防止两条线程同时写串口 */

static int    g_led_state   = 2;   /* 1=点亮 2=熄灭（初始给 2，表示灯是灭的） */
static int    g_rx          = -1;  /* 最新质心 x；-1 表示这帧没找到红色 */
static int    g_area        = 0;   /* 最新命中面积；0 表示没找到 */
static int    g_frame_count = 0;   /* 成功处理的帧数（只统计拿到红色结果的帧） */

static Camera g_cam;                /* 全局摄像头对象，capture_thread 用 */
static Uart   g_uart;               /* 全局串口对象，两个线程都会写 */

/* OpenCV 版新增：WSL + usbip 下只有 MJPEG 能出好帧，所以给命令行开关 --mjpeg。
 * 默认 false 走 YUYV（开发板真机用）。 */
static bool g_use_mjpeg = false;

/* ---------- 合成帧自检（不需要相机，验证算法） ----------
 * 造一张 640x480 的 YUYV 假图：
 *   背景是灰色（Y=120, U=128, V=128，U/V=128 表示没有颜色）；
 *   在 x=300..379、y=200..279 画一个 80x80 的红块（Y=90, U=88, V=208）。
 * 期望算法算出质心 x=(300+379)/2≈339、面积 80*80=6400。
 * 用这个可以在没有摄像头的情况下确认算法没坏。 */
static unsigned char *make_synth_frame(int *out_size)
{
    const int W = 640, H = 480, BPL = W * 2;   /* YUYV 每像素 2 字节 */
    unsigned char *buf = (unsigned char *)malloc((size_t)BPL * H);
    if (!buf) return NULL;

    /* ① 整张图先填灰：每 4 个字节是 Y0 U Y1 V，两个像素共用一组 U/V */
    for (int y = 0; y < H; y++) {
        unsigned char *row = buf + (size_t)y * BPL;
        for (int x = 0; x < W; x += 2) {
            row[x * 2 + 0] = 120;   /* Y0 */
            row[x * 2 + 1] = 128;   /* U  */
            row[x * 2 + 2] = 120;   /* Y1 */
            row[x * 2 + 3] = 128;   /* V  */
        }
    }
    /* ② 再把红块那一块覆盖成红色（覆盖整个 80x80 区域） */
    for (int y = 200; y < 280; y++) {
        unsigned char *row = buf + (size_t)y * BPL;
        for (int x = 300; x < 380; x += 2) {
            row[x * 2 + 0] = 90;    /* Y0 */
            row[x * 2 + 1] = 88;    /* U  */
            row[x * 2 + 2] = 90;    /* Y1 */
            row[x * 2 + 3] = 208;   /* V  */
        }
    }
    *out_size = BPL * H;
    return buf;
}

/* ---------- 串口发送：client 线程和 uart 线程都会调用，必须加锁 ----------
 * 返回 0 表示整条消息都写出去了；-1 表示串口没打开 / 写失败 / 只写了一部分。
 * 只写了一部分也算失败——STM32 会收到半条消息，靠调用方重发。 */
static int send_uart(const char *msg)
{
    if (!g_uart.is_open()) return -1;

    std::lock_guard<std::mutex> lk(g_uart_mutex);   /* 作用域结束自动解锁 */
    int n = g_uart.write(msg);
    if (n < 0) {
        fprintf(stderr, "uart write 失败\n");
        return -1;
    }
    if (n < (int)strlen(msg)) {
        fprintf(stderr, "uart 只写入 %d/%zu 字节，丢了 %zu 字节\n",
                n, strlen(msg), strlen(msg) - (size_t)n);
        return -1;
    }
    return 0;
}

/* 给客户端发菜单文本（每次操作完都重发一遍，让用户知道下一步能输什么）。 */
static void send_menu(int client_fd)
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

/* 把 LED 状态码翻译成中文，给日志用。 */
static const char *state_name(int a)
{
    switch (a) {
    case 1:  return "点亮";
    case 2:  return "熄灭";
    default: return "未知";
    }
}

/* ---------- 线程1：监控 LED 状态变化 ----------
 * 每秒读一次 g_led_state，只有和上次看到的不一样才打印，避免刷屏。 */
static void led_switch(void)
{
    int last = -1;
    while (true) {
        sleep(1);
        int led1;
        {
            std::lock_guard<std::mutex> lk(g_mutex);   /* 只在读的时候锁，锁范围尽量小 */
            led1 = g_led_state;
        }
        if (led1 != last) {
            printf("led当前状态是:%s\n", state_name(led1));
            fflush(stdout);
            last = led1;
        }
    }
}

/* ---------- 每个客户端一个线程：菜单交互 ----------
 * 支持 1 点亮 / 2 熄灭 / 3 查询 / 0 退出。
 * 点亮前要求当前是熄灭状态，熄灭前要求当前是点亮状态（防止重复发同一条串口命令）。
 * 串口命令：点亮发 "A\n"，熄灭发 "B\n"。 */
static void handle_client(int client_fd)
{
    char buf[1024];
    send_menu(client_fd);

    while (true) {
        memset(buf, 0, sizeof(buf));
        int recvlen = (int)recv(client_fd, buf, sizeof(buf) - 1, 0);
        if (recvlen < 0 && errno == EINTR) continue;   /* 被信号打断：重新收 */
        if (recvlen <= 0) {
            printf("客户端已断开\n");
            fflush(stdout);
            close(client_fd);
            return;
        }
        buf[recvlen] = '\0';
        printf("Get msg from client 0 : %s", buf);
        fflush(stdout);

        /* 只看第一个字符，简单直接（客户端应该发单字符，比如 "3\n"）。 */
        switch (buf[0]) {
        case '1': {
            const char *reply;
            int last_state;
            {
                std::lock_guard<std::mutex> lk(g_mutex);
                last_state = g_led_state;
            }
            if (last_state != 2) {
                reply = "请先熄灭led\n";     /* 现在不是熄灭状态，不能点亮 */
            } else if (send_uart("A\n") == 0) {
                {
                    std::lock_guard<std::mutex> lk(g_mutex);
                    g_led_state = 1;          /* 串口发成功后才改状态 */
                }
                reply = "led已点亮\n";
            } else {
                reply = "串口发送失败\n";
            }
            send(client_fd, reply, strlen(reply), 0);
            send_menu(client_fd);             /* 回执后再发一遍菜单 */
            break;
        }

        case '2': {
            const char *reply;
            int last_state;
            {
                std::lock_guard<std::mutex> lk(g_mutex);
                last_state = g_led_state;
            }
            if (last_state != 1) {
                reply = "请先点亮led\n";
            } else if (send_uart("B\n") == 0) {
                {
                    std::lock_guard<std::mutex> lk(g_mutex);
                    g_led_state = 2;
                }
                reply = "led已熄灭\n";
            } else {
                reply = "串口发送失败\n";
            }
            send(client_fd, reply, strlen(reply), 0);
            send_menu(client_fd);
            break;
        }

        case '3': {
            /* 一次把四个值都在锁里读出来，避免读到「一半新一半旧」的组合。 */
            int area, rx, frame_count, state;
            {
                std::lock_guard<std::mutex> lk(g_mutex);
                area = g_area;
                rx = g_rx;
                frame_count = g_frame_count;
                state = g_led_state;
            }
            char reply[256];
            snprintf(reply, sizeof(reply), "red_x=%d area=%d led=%d frames=%d\n",
                     rx, area, state, frame_count);
            send(client_fd, reply, strlen(reply), 0);
            send_menu(client_fd);
            break;
        }

        case '0': {
            const char *bye = "客户端退出\n";
            send(client_fd, bye, strlen(bye), 0);
            close(client_fd);
            return;
        }

        default: {
            const char *tip = "请输入0~3\n";
            send(client_fd, tip, strlen(tip), 0);
            send_menu(client_fd);
            break;
        }
        }
    }
}

/* ---------- 线程2：定时把最新结果通过串口发给 STM32 ----------
 * 每 100ms 看一次全局结果：
 *   结果（rx 或 area）变了 → 立刻发一次；
 *   结果没变但已经过了一整秒 → 也发一次（心跳，让 STM32 知道上位机还活着）。
 * 发送格式：X:<质心x>,A:<面积>,F:<帧数>\n
 * 发送成功才更新 last_* 记录，失败下个 100ms 还会再试。 */
static void uart_send_thread(void)
{
    int last_area = -1;
    int last_rx = INT_MIN;
    time_t last_time = 0;

    while (true) {
        if (!g_uart.is_open()) {    /* 串口没打开：发送肯定失败，别每 100ms 白转一圈 */
            usleep(500000);
            continue;
        }
        int area, rx, fc;
        {
            std::lock_guard<std::mutex> lk(g_mutex);
            area = g_area;
            rx = g_rx;
            fc = g_frame_count;
        }
        char reply[256];
        time_t now = time(NULL);
        if (last_area != area || last_rx != rx || now != last_time) {
            int n = snprintf(reply, sizeof(reply), "X:%d,A:%d,F:%d\n", rx, area, fc);
            if (n > 0 && send_uart(reply) == 0) {
                last_area = area;
                last_rx = rx;
                last_time = now;
            }
        }
        usleep(100000);     /* 100ms；注意这是 usleep，单位微秒 */
    }
}

/* ---------- 线程3：抓帧 + 算红色质心 ----------
 * 循环：grab 一帧 → 识别 → 写全局 → release 归还缓冲。
 * grab 的返回值：>=0 是缓冲区索引；-2 超时；-4 坏帧（FLAG_ERROR）；-1 其他错误。
 * 超时和坏帧只是这一帧不能用，直接 continue 就行，不算「连续错误」；
 * 连续 100 次 -1 才认为摄像头坏了，退出抓帧线程（其他线程继续跑）。 */
static void capture_thread(void)
{
    int errors = 0;
    while (true) {
        unsigned char *buf = NULL;
        int size = 0;
        int ret = g_cam.grab(&buf, &size);
        if (ret == -2) continue;                /* 超时：select 已经等过 5 秒，直接再来 */
        if (ret == -4) {                        /* 坏帧：数据不完整，丢掉重抓 */
            usleep(1000);                       /* 连续坏帧时不要空转烧 CPU（WSL 下 YUYV 全是坏帧） */
            continue;
        }
        if (ret < 0) {
            if (++errors >= 100) {
                fprintf(stderr, "摄像头连续采集失败\n");
                break;
            }
            usleep(20000);                      /* 20ms 后重试 */
            continue;
        }
        errors = 0;                             /* 成功一帧就清零错误计数 */

        /* YUYV 路径和 MJPEG 路径二选一，算法本体在 image_process.cpp 里共用。
         * 注意：MJPEG 路径的 buf 是压缩字节，所以直接传 size；
         * YUYV 路径传宽、高、每行字节数 bpl。 */
        Target t = g_use_mjpeg ? find_red_mjpeg(buf, size)
                               : find_red_yuyv(buf, g_cam.width(), g_cam.height(), g_cam.bpl());

        {
            std::lock_guard<std::mutex> lk(g_mutex);
            g_rx = t.cx;
            g_area = t.area;
            g_frame_count++;
        }
        g_cam.release(ret);                     /* 处理完必须归还这个缓冲，否则驱动没桶可用 */
    }
}

int main(int argc, char **argv)
{
    /* 自检模式：./vision --synth
     * 不打开相机、不开端口，只用合成帧跑一遍识别，退出码 0 表示找到了。 */
    if (argc > 1 && strcmp(argv[1], "--synth") == 0) {
        int size = 0;
        unsigned char *buf = make_synth_frame(&size);
        if (!buf) { fprintf(stderr, "内存不足\n"); return 1; }
        Target t = find_red_yuyv(buf, 640, 480, 640 * 2);
        printf("合成帧：cx=%d area=%d\n", t.cx, t.area);
        printf("期望  ：cx=339 area=6241\n");
        free(buf);
        return t.found() ? 0 : 1;
    }

    /* 解析参数：--mjpeg 走 MJPEG 路径，其他参数当成设备节点路径。 */
    const char *dev = "/dev/video0";
    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--mjpeg") == 0) g_use_mjpeg = true;
        else                                 dev = argv[i];
    }

    if (g_use_mjpeg) {
        /* WSL + usbip 下，YUYV 一帧都收不到（全被 FLAG_ERROR 丢掉）；
         * MJPEG 320x240 才是实测能用的配置。 */
        if (!g_cam.open(dev, 4, V4L2_PIX_FMT_MJPEG, 320, 240)) {
            fprintf(stderr, "摄像头初始化失败(MJPEG): %s\n", dev);
            return 1;
        }
        printf("MJPEG 模式 %dx%d\n", g_cam.width(), g_cam.height());
    } else if (!g_cam.open(dev, 4, V4L2_PIX_FMT_YUYV)) {
        fprintf(stderr, "摄像头初始化失败: %s\n", dev);
        return 1;
    }

    /* 串口打不开不退出程序：没有串口时 TCP 查询和摄像头采集还能用，
     * 只是 LED 控制会回「串口发送失败」。 */
    if (!g_uart.open("/dev/ttyUSB0", 115200, 8, 'N', 1))
        fprintf(stderr, "串口配置失败\n");
    else
        printf("串口配置成功\n");

    /* 客户端先断开时，往已关闭的连接 send 会触发 SIGPIPE 杀掉整个进程，
     * 设成忽略就只返回错误码。 */
    signal(SIGPIPE, SIG_IGN);

    int tcpserver = socket(AF_INET, SOCK_STREAM, 0);
    if (tcpserver == -1) {
        fprintf(stderr, "socket失败: %s\n", strerror(errno));
        return 1;
    }
    /* 允许端口立刻重用：否则上一个进程刚退出时马上重启会报 bind: Address already in use。 */
    int opt = 1;
    setsockopt(tcpserver, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));

    struct sockaddr_in server_addr;
    memset(&server_addr, 0, sizeof(server_addr));
    server_addr.sin_family      = AF_INET;
    server_addr.sin_addr.s_addr = htonl(INADDR_ANY);   /* 监听本机所有网卡 */
    server_addr.sin_port        = htons(SERVER_PORT);  /* 端口号要转成网络字节序 */

    if (bind(tcpserver, (const struct sockaddr *)&server_addr, sizeof(server_addr)) == -1) {
        fprintf(stderr, "bind失败: %s\n", strerror(errno));
        close(tcpserver);
        return 1;
    }
    if (listen(tcpserver, BACKLOG) == -1) {
        fprintf(stderr, "listen失败: %s\n", strerror(errno));
        close(tcpserver);
        return 1;
    }

    /* 三个后台线程：detach 后让它们在后台自己跑，主线程继续 accept。
     * 程序是无限循环，正常用 Ctrl-C 结束，这些线程会随进程退出一起消失。 */
    std::thread(led_switch).detach();
    std::thread(capture_thread).detach();
    std::thread(uart_send_thread).detach();

    printf("端口 %d 已监听, 等待客户端连接...\n", SERVER_PORT);
    fflush(stdout);

    /* 主线程：accept 循环。每来一个客户端就新开一个线程跑 handle_client，
     * 这样多个客户端可以同时在线。 */
    while (true) {
        struct sockaddr_in client_addr;
        socklen_t addrlen = sizeof(client_addr);
        int client_fd = accept(tcpserver, (struct sockaddr *)&client_addr, &addrlen);
        if (client_fd == -1) {
            if (errno == EINTR) continue;
            fprintf(stderr, "accept失败: %s\n", strerror(errno));
            close(tcpserver);
            return 1;
        }
        /* inet_ntop 把地址写进自己的 buf，线程安全；
         * inet_ntoa 返回的是一块全局静态缓冲区，多个客户端线程同时打印会互相覆盖。 */
        char ip[INET_ADDRSTRLEN];
        if (!inet_ntop(AF_INET, &client_addr.sin_addr, ip, sizeof(ip)))
            strcpy(ip, "?");
        printf("Get connect from client : %s\n", ip);
        fflush(stdout);

        /* 把 client_fd 值拷贝进 lambda（[client_fd]），线程里处理完自己 close。 */
        std::thread([client_fd]() { handle_client(client_fd); }).detach();
    }
    close(tcpserver);
    return 0;
}
