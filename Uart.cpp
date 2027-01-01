#include "Uart.hpp"

#include <stdio.h>
#include <string.h>
#include <errno.h>
#include <fcntl.h>
#include <unistd.h>
#include <termios.h>

/* 把整数波特率翻译成 termios 用的常量。
 * 为什么不能直接用整数？因为 termios 规定的波特率是枚举值（B115200 等），
 * 不是数字本身，所以要一一对应。out 是输出参数，带回对应的常量。
 * 返回 0 成功，-1 表示这个波特率不支持。 */
static int set_baudrate(int baudrate, speed_t *out)
{
    switch (baudrate)
    {
    case 1200:   *out = B1200;   return 0;
    case 2400:   *out = B2400;   return 0;
    case 4800:   *out = B4800;   return 0;
    case 9600:   *out = B9600;   return 0;
    case 19200:  *out = B19200;  return 0;
    case 38400:  *out = B38400;  return 0;
    case 57600:  *out = B57600;  return 0;
    case 115200: *out = B115200; return 0;
    case 230400: *out = B230400; return 0;
    case 460800: *out = B460800; return 0;
    case 921600: *out = B921600; return 0;
    default:
        fprintf(stderr, "不支持的波特率: %d\n", baudrate);
        return -1;
    }
}

/* 析构：对象生命周期结束时自动关闭串口。 */
Uart::~Uart()
{
    close();
}

/* 打开并配置串口。整体流程对照 W1 里讲的 termios 八步：
 * open → tcgetattr → cfmakeraw → 设波特率 → 设数据位/校验/停止位 → tcsetattr → tcflush。
 *
 * 这里先做参数校验（波特率/数据位/校验位/停止位），任何一项不合法就直接返回，
 * 不碰硬件；打开之后任何一步失败都 goto fail 统一 close。 */
bool Uart::open(const char *device_path, int baudrate, int datebits,
                char paritybits, int stopbits)
{
    speed_t sp;
    struct termios options;

    /* 第 0 步：把波特率翻译成枚举，非法就直接返回（内部已打印原因）。 */
    if (set_baudrate(baudrate, &sp) < 0)
        return false;

    /* 数据位只能是 5~8。注意用 %d 打印整数，不能用 %s（%s 会把整数当指针）。 */
    if (datebits < 5 || datebits > 8)
    {
        fprintf(stderr, "数据位只有 5~8, 输入数据位是: %d\n", datebits);
        return false;
    }

    /* 校验位只认 N/E/O。用 '%c'(%d) 把字符和 ASCII 码都打出来，方便看传错的值。 */
    if (paritybits != 'N' && paritybits != 'E' && paritybits != 'O')
    {
        fprintf(stderr, "校验位只能是 N/E/O, 输入校验位是: '%c'(%d)\n",
                paritybits, paritybits);
        return false;
    }

    /* 停止位只认 1 和 2。要和后面 stopbits == 2 的判断保持一致。 */
    if (stopbits != 1 && stopbits != 2)
    {
        fprintf(stderr, "停止位只有 1 和 2, 输入停止位是: %d\n", stopbits);
        return false;
    }

    /* 第 1 步：打开设备。O_NOCTTY 表示不要把串口当成这个进程的控制终端
     * （否则终端信号如 Ctrl-C 会走串口，行为很怪）；这里没有加 O_NONBLOCK，
     * 所以 write 是阻塞写——写得慢时会等，但项目里每条消息都很短，无所谓。 */
    fd_ = ::open(device_path, O_RDWR | O_NOCTTY);
    if (fd_ < 0)
    {
        perror("open error");   /* perror 会附上 errno 的文字说明 */
        return false;
    }

    /* 第 2 步：先读出串口当前的配置（必须读，否则 tcsetattr 会把你没改的项清成 0）。 */
    if (tcgetattr(fd_, &options) < 0)
    {
        perror("tcgetattr");
        goto fail;              /* 失败统一跳到末尾 close，再返回 false */
    }

    /* 第 3 步：原始模式。一次清掉行缓冲（ICANON）、回显（ECHO）、特殊字符（ISIG）
     * 和输入/输出转换（IXON/OPOST 等）。串口传的是二进制字节，不能像终端那样
     * 按行给你、也不能把 0x0D 转成 0x0A。cfmakeraw 帮我们一次性全设好。 */
    cfmakeraw(&options);

    /* 第 4 步：CLOCAL 忽略调制解调器状态线（USB-TTL 没有这些线，漏了会打不开/收不到）；
     * CREAD 允许接收；关掉硬件流控 CRTSCTS（我们只接 TX/RX/GND 三根线）。 */
    options.c_cflag |= (CLOCAL | CREAD);
    options.c_cflag &= ~CRTSCTS;

    /* 第 5 步：设置输入、输出波特率（两个都要设，很多坑是只设了一个）。 */
    if (cfsetispeed(&options, sp) < 0 || cfsetospeed(&options, sp) < 0)
    {
        perror("cfsetispeed/cfsetospeed");
        goto fail;
    }

    /* 第 6 步：数据位。先清掉 CSIZE 掩码（它管着 CS5~CS8 这几位），再按参数选一个。 */
    options.c_cflag &= ~CSIZE;
    switch (datebits)
    {
    case 5:  options.c_cflag |= CS5; break;
    case 6:  options.c_cflag |= CS6; break;
    case 7:  options.c_cflag |= CS7; break;
    case 8:  options.c_cflag |= CS8; break;
    }

    /* 校验控制位先全部清零，后面按 N/E/O 重新加。
     * PARENB 是「启用校验」，PARODD 是「奇校验」（不置就是偶校验）。
     * iflag 里的 INPCK/ISTRIP/IGNPAR/PARMRK 是「输入时检查/剥掉校验位/忽略错误帧」，
     * 我们不做输入校验处理，所以全清掉。 */
    options.c_cflag &= ~(PARENB | PARODD);
    options.c_iflag &= ~(INPCK | ISTRIP | IGNPAR | PARMRK);

    switch (paritybits)
    {
    case 'N':   /* 无校验：8N1 里的 N，PARENB 已清，不用做任何事 */
        break;

    case 'E':   /* 偶校验：数据位 + 校验位里 1 的个数为偶数 */
        options.c_cflag |= PARENB;              /* PARODD 已在上方清零 → 偶校验 */
        options.c_iflag |= (INPCK | IGNPAR);
        break;

    case 'O':   /* 奇校验：1 的个数为奇数 */
        options.c_cflag |= (PARENB | PARODD);
        options.c_iflag |= (INPCK | IGNPAR);
        break;
    }

    /* 第 6 步（续）：停止位。CSTOPB 置 1 表示 2 位停止位，清 0 表示 1 位。 */
    if (stopbits == 2)
        options.c_cflag |= CSTOPB;
    else
        options.c_cflag &= ~CSTOPB;

    /* 第 7 步：read 的行为。
     * VMIN = 1 表示 read 至少要等到 1 个字节才返回；
     * VTIME = 0 表示不设超时。
     * 如果 VMIN=0，read 会立刻返回 0（看起来像「读不到数据」，其实是设置问题）。 */
    options.c_cc[VMIN]  = 1;
    options.c_cc[VTIME] = 0;

    /* 第 8 步：把配置真正写回串口。TCSANOW 表示立即生效，不等发送队列清空。 */
    if (tcsetattr(fd_, TCSANOW, &options) < 0)
    {
        perror("tcsetattr");
        goto fail;
    }

    /* 清掉串口收发缓冲里可能残留的旧数据，免得第一帧读到来路不明的字节。 */
    tcflush(fd_, TCIOFLUSH);
    return true;

fail:
    close();            /* 统一回收：关掉 fd 并把 fd_ 设回 -1 */
    return false;
}


/* 写一段字节。
 * 为什么用 while 循环？因为 write 有可能只写出去一部分（返回 n < len），
 * 比如一次写 3 字节只出去 2 字节。这时要把剩下的 1 字节补发，否则对方收到的
 * 是半条消息。返回实际写出去的总字节数，失败返回 -1。 */
int Uart::write(const void* data, int len)
{
    if (fd_ < 0 || !data || len <= 0) return -1;   /* 没打开 / 空指针 / 长度非法 */

    const char *p = (const char*)data;
    int total = 0;

    while (total < len)
    {
        ssize_t n = ::write(fd_, p + total, (size_t)(len - total));
        if (n < 0)
        {
            if (errno == EINTR) continue;          /* 被信号打断：重试这一轮 */
            perror("write");
            return total > 0 ? total : -1;         /* 已经写出去多少就报告多少 */
        }
        if (n == 0)                                /* 写了 0 字节：当作失败，避免死循环 */
            return total > 0 ? total : -1;
        total += (int)n;
    }
    return total;
}

/* 写字符串：省得调用方每次自己 strlen。 */
int Uart::write(const char* s)
{
    if (!s) return -1;
    return write(s, (int)(strlen(s)));
}

/* 关闭串口。重复调用安全：fd_ < 0 时直接返回。 */
void Uart::close()
{
    if (fd_ < 0) return;
    ::close(fd_);
    fd_ = -1;
}
