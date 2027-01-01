#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <climits>
#include <ctime>
#include <csignal>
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
static std::mutex g_mutex;
static std::mutex g_uart_mutex;

static int    g_led_state   = 2;   /* 1=点亮 2=熄灭 */
static int    g_rx          = -1;
static int    g_area        = 0;
static int    g_frame_count = 0;

static Camera g_cam;
static Uart   g_uart;

/* ---------- 合成帧自检（不需要相机，验证算法） ---------- */
static unsigned char *make_synth_frame(int *out_size)
{
    const int W = 640, H = 480, BPL = W * 2;
    unsigned char *buf = (unsigned char *)malloc((size_t)BPL * H);
    if (!buf) return NULL;

    for (int y = 0; y < H; y++) {
        unsigned char *row = buf + (size_t)y * BPL;
        for (int x = 0; x < W; x += 2) {
            row[x * 2 + 0] = 120;
            row[x * 2 + 1] = 128;
            row[x * 2 + 2] = 120;
            row[x * 2 + 3] = 128;
        }
    }
    for (int y = 200; y < 280; y++) {
        unsigned char *row = buf + (size_t)y * BPL;
        for (int x = 300; x < 380; x += 2) {
            row[x * 2 + 0] = 90;
            row[x * 2 + 1] = 88;
            row[x * 2 + 2] = 90;
            row[x * 2 + 3] = 208;
        }
    }
    *out_size = BPL * H;
    return buf;
}

/* ---------- 串口发送：client 线程和 uart 线程都会调用，必须加锁 ---------- */
static int send_uart(const char *msg)
{
    if (!g_uart.is_open()) return -1;

    std::lock_guard<std::mutex> lk(g_uart_mutex);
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

static const char *state_name(int a)
{
    switch (a) {
    case 1:  return "点亮";
    case 2:  return "熄灭";
    default: return "未知";
    }
}

/* ---------- 线程1：监控 LED 状态变化 ---------- */
static void led_switch(void)
{
    int last = -1;
    while (true) {
        sleep(1);
        int led1;
        {
            std::lock_guard<std::mutex> lk(g_mutex);
            led1 = g_led_state;
        }
        if (led1 != last) {
            printf("led当前状态是:%s\n", state_name(led1));
            fflush(stdout);
            last = led1;
        }
    }
}

/* ---------- 每个客户端一个线程：菜单交互 ---------- */
static void handle_client(int client_fd)
{
    char buf[1024];
    send_menu(client_fd);

    while (true) {
        memset(buf, 0, sizeof(buf));
        int recvlen = (int)recv(client_fd, buf, sizeof(buf) - 1, 0);
        if (recvlen < 0 && errno == EINTR) continue;
        if (recvlen <= 0) {
            printf("客户端已断开\n");
            fflush(stdout);
            close(client_fd);
            return;
        }
        buf[recvlen] = '\0';
        printf("Get msg from client 0 : %s", buf);
        fflush(stdout);

        switch (buf[0]) {
        case '1': {
            const char *reply;
            int last_state;
            {
                std::lock_guard<std::mutex> lk(g_mutex);
                last_state = g_led_state;
            }
            if (last_state != 2) {
                reply = "请先熄灭led\n";
            } else if (send_uart("A\n") == 0) {
                {
                    std::lock_guard<std::mutex> lk(g_mutex);
                    g_led_state = 1;
                }
                reply = "led已点亮\n";
            } else {
                reply = "串口发送失败\n";
            }
            send(client_fd, reply, strlen(reply), 0);
            send_menu(client_fd);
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

/* ---------- 线程2：定时把最新结果通过串口发给 STM32 ---------- */
static void uart_send_thread(void)
{
    int last_area = -1;
    int last_rx = INT_MIN;
    time_t last_time = 0;

    while (true) {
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
        usleep(100000);
    }
}

/* ---------- 线程3：抓帧 + 算红色质心 ---------- */
static void capture_thread(void)
{
    int errors = 0;
    while (true) {
        unsigned char *buf = NULL;
        int size = 0;
        int ret = g_cam.grab(&buf, &size);
        if (ret == -2 || ret == -4) continue;   /* 超时 / 坏帧：丢掉，不算新数据 */
        if (ret < 0) {
            if (++errors >= 100) {
                fprintf(stderr, "摄像头连续采集失败\n");
                break;
            }
            usleep(20000);
            continue;
        }
        errors = 0;

        Target t = find_red_yuyv(buf, g_cam.width(), g_cam.height(), g_cam.bpl());

        {
            std::lock_guard<std::mutex> lk(g_mutex);
            g_rx = t.cx;
            g_area = t.area;
            g_frame_count++;
        }
        g_cam.release(ret);
    }
}

int main(int argc, char **argv)
{
    /* 自检模式：./vision --synth */
    if (argc > 1 && strcmp(argv[1], "--synth") == 0) {
        int size = 0;
        unsigned char *buf = make_synth_frame(&size);
        if (!buf) { fprintf(stderr, "内存不足\n"); return 1; }
        Target t = find_red_yuyv(buf, 640, 480, 640 * 2);
        printf("合成帧：cx=%d area=%d\n", t.cx, t.area);
        printf("期望  ：cx=339 area=6400\n");
        free(buf);
        return t.found() ? 0 : 1;
    }

    const char *dev = (argc > 1) ? argv[1] : "/dev/video0";
    if (!g_cam.open(dev, 4, V4L2_PIX_FMT_YUYV)) {
        fprintf(stderr, "摄像头初始化失败: %s\n", dev);
        return 1;
    }
    if (!g_uart.open("/dev/ttyUSB0", 115200, 8, 'N', 1))
        fprintf(stderr, "串口配置失败\n");
    else
        printf("串口配置成功\n");

    signal(SIGPIPE, SIG_IGN);   /* 客户端先断开时 send 不杀进程 */

    int tcpserver = socket(AF_INET, SOCK_STREAM, 0);
    if (tcpserver == -1) {
        fprintf(stderr, "socket失败: %s\n", strerror(errno));
        return 1;
    }
    int opt = 1;
    setsockopt(tcpserver, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));

    struct sockaddr_in server_addr;
    memset(&server_addr, 0, sizeof(server_addr));
    server_addr.sin_family      = AF_INET;
    server_addr.sin_addr.s_addr = htonl(INADDR_ANY);
    server_addr.sin_port        = htons(SERVER_PORT);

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

    std::thread(led_switch).detach();
    std::thread(capture_thread).detach();
    std::thread(uart_send_thread).detach();

    printf("端口 %d 已监听, 等待客户端连接...\n", SERVER_PORT);
    fflush(stdout);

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
        printf("Get connect from client : %s\n", inet_ntoa(client_addr.sin_addr));
        fflush(stdout);

        std::thread([client_fd]() { handle_client(client_fd); }).detach();
    }
    close(tcpserver);
    return 0;
}
