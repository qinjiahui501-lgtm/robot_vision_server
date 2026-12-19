/*
 * uart.c —— 串口初始化（POSIX termios）
 *
 * 用法：
 *     int fd = uart_cinfiguration("/dev/ttyUSB0", 115200, 8, 'N', 1);
 *     if (fd < 0) return 1;
 *     write(fd, buf, len);
 *     read(fd, buf, sizeof(buf));
 *     close(fd);
 *
 * 行为：raw 模式（不做任何行规程加工）+ 阻塞读（VMIN=1）
 * 编译：gcc -Wall -Wextra -o uart uart.c
 */

#define _DEFAULT_SOURCE     /* 让 cfmakeraw() 的声明可见（它是 BSD 扩展，不是 POSIX） */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <fcntl.h>      /* open(), O_RDWR, O_NOCTTY */
#include <unistd.h>     /* close(), read(), write() */
#include <termios.h>    /* struct termios, cfsetispeed, tcsetattr, Bxxx, CS8 ... */

/*
 * 把"整数波特率"翻译成 termios 用的 speed_t 常量。
 *
 * 为什么要翻译：B115200 这类宏的值并不是 115200，Linux 上用一套内部编码
 * （比如 B115200 == 4098），只能原样传给 cfsetispeed/cfsetospeed，
 * 不能拿它做算术或打印成"波特率数字"。
 *
 * 参数 out：输出参数。C 语言只有值传递，函数想改调用方的变量就必须收地址。
 * 返回    ：0 成功；-1 不支持该波特率（已打印原因）。
 */
int set_baudrate(int baudrate, speed_t *out)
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

/*
 * 在已打开的 fd 上切换阻塞/非阻塞。
 *
 *   on = 1 → 置上 O_NONBLOCK（非阻塞）
 *   on = 0 → 清掉 O_NONBLOCK（阻塞）
 *
 * 返回 0 成功，-1 失败（errno 已由 perror 打印）。
 *
 * ⚠ F_SETFL 是"整体替换"而不是"按位修改"：
 *   直接 fcntl(fd, F_SETFL, O_NONBLOCK) 会把 O_RDWR、O_NOCTTY 等
 *   原有标志一并清掉，症状是后续 write 莫名其妙失败。
 *   必须先 F_GETFL 读出来，改完再整块写回去。
 */
int uart_set_nonblock(int fd, int on)
{
    int flags = fcntl(fd, F_GETFL);
    if (flags < 0)
    {
        perror("fcntl F_GETFL");
        return -1;
    }

    if (on)
        flags |= O_NONBLOCK;
    else
        flags &= ~O_NONBLOCK;

    if (fcntl(fd, F_SETFL, flags) < 0)
    {
        perror("fcntl F_SETFL");
        return -1;
    }
    return 0;
}

/*
 * 打开并配置一个串口。
 *
 *   device_path : 设备路径，如 "/dev/ttyUSB0"、"COM1"（Windows 不适用本函数）
 *   baudrate    : 1200 ~ 921600，必须是 set_baudrate 支持的値
 *   datebits    : 数据位 5~8（通常 8）
 *   paritybits  : 校验位 'N' 无 / 'E' 偶 / 'O' 奇（注意是字符常量，不是字符串）
 *   stopbits    : 停止位 1 或 2（通常 1）
 *
 * 返回：成功返回文件描述符 fd (>=0)；失败返回 -1（原因已打印到 stderr）。
 *       调用方负责在用完后 close(fd)。
 */
int uart_cinfiguration(const char *device_path, int baudrate,int datebits, int paritybits, int stopbits)
{
    speed_t sp;             /* 翻译后的波特率常量，稍后交给 cfsetispeed */
    int fd = -1;            /* 先置 -1，保证 fail 分支 close 时不会关掉无效 fd */
    struct termios options; /* 串口配置结构体，先读出来再改，最后整体写回 */

    /* ---------- 1. 参数校验：全部放在 open 之前 ---------- */
    /* 好处：校验失败时还没打开设备，不需要清理任何资源，直接 return 即可。 */

    if (set_baudrate(baudrate, &sp) < 0)
        return -1;                                  /* 函数内部已打印原因 */

    if (datebits < 5 || datebits > 8)
    {
        /* 注意用 %d 而不是 %s：datebits 是 int，%s 会把它当地址访问 → 段错误 */
        fprintf(stderr, "数据位只有 5~8, 输入数据位是: %d\n", datebits);
        return -1;
    }

    if (paritybits != 'N' && paritybits != 'E' && paritybits != 'O')
    {
        /* 用 '%c'(%d) 同时打出字符和 ASCII 码，方便定位传错的值 */
        fprintf(stderr, "校验位只能是 N/E/O, 输入校验位是: '%c'(%d)\n",
                paritybits, paritybits);
        return -1;
    }

    if (stopbits != 1 && stopbits != 2)
    {
        /* 必须和下面 "if (stopbits == 2)" 的判断保持一致，否则 2 永远设不上 */
        fprintf(stderr, "停止位只有 1 和 2, 输入停止位是: %d\n", stopbits);
        return -1;
    }

    /* ---------- 2. 打开设备 ---------- */
    /*
     * O_RDWR   : 需要同时收发
     * O_NOCTTY : 不要把该设备当成"控制终端"。不加的话，串口可能抢占当前进程的
     *            终端地位，导致 Ctrl+C、SIGHUP 等信号行为异常。
     * 不带 O_NONBLOCK/O_NDELAY : 保持阻塞。只有阻塞模式下 VMIN/VTIME 才有效，
     *            否则 read 没数据会立刻返回 -1/EAGAIN。
     */
    fd = open(device_path, O_RDWR | O_NOCTTY);
    if (fd < 0)
    {
        perror("open error");   /* perror 会自动附上 errno 的文字说明 */
        return -1;
    }

    /* ---------- 3. 读出当前配置 ---------- */
    /*
     * 必须先 tcgetattr 拿到"当前状态"再改，不能直接 memset 成 0 自己造一个。
     * 全零的 termios 在串口上是最坏的组合：c_cflag=0 意味着 5 数据位、
     * 接收器关闭(CREAD=0)、波特率 B0（相当于挂断）。
     */
    if (tcgetattr(fd, &options) < 0)
    {
        perror("tcgetattr");
        goto fail;              /* 统一跳到末尾 close(fd) 再返回 */
    }

    /* ---------- 4. 先整体清成 raw，再把要的设回去 ---------- */
    /*
     * cfmakeraw 等价于关掉所有"终端式加工"：
     *   c_iflag: 清 ICRNL(把 \r 转成 \n)、IXON(软件流控)、ISTRIP(剥第 8 位) 等
     *   c_oflag: 清 OPOST(输出后处理，其中 ONLCR 会把 \n 变成 \r\n)
     *   c_lflag: 清 ICANON(按行缓冲)、ECHO(回显)、ISIG(0x03 触发 SIGINT) 等
     *   c_cflag: 清 CSIZE|PARENB，并置 CS8
     * 串口传的是原始字节，任何加工都会破坏数据。
     */
    cfmakeraw(&options);

    /* CLOCAL: 忽略调制解调器控制线（DCD/DSR 等），没有这些线也能正常收发
     * CREAD : 使能接收器。这一位如果漏了，write 正常但 read 永远没数据 */
    options.c_cflag |= (CLOCAL | CREAD);

    /* 关闭硬件流控（RTS/CTS）。需要的话改成 |= CRTSCTS，
     * 但前提是对端设备和线序真的支持，否则会卡死发不出去。 */
    options.c_cflag &= ~CRTSCTS;

    /* ---------- 5. 波特率 ---------- */
    /*
     * cfsetispeed/cfsetospeed 只是把速度写进内存里的 options，还没有生效。
     * 真正写进硬件是后面那次 tcsetattr。
     * 这两个函数只改 c_cflag 的 CBAUD 位，和下面的 CSIZE/PARENB 不冲突，
     * 所以放在这里或放在数据位之后都可以。
     */
    if (cfsetispeed(&options, sp) < 0 || cfsetospeed(&options, sp) < 0)
    {
        perror("cfsetispeed/cfsetospeed");
        goto fail;
    }

    /* ---------- 6. 数据位 ---------- */
    /*
     * CSIZE 是一个"掩码"（不止一位），CS5/CS6/CS7/CS8 是它的四个取值。
     * 所以必须先 &= ~CSIZE 把旧值清掉，再用 |= 写新值；
     * 直接 |= 会得到"两个取值叠加"的非法组合。
     */
    options.c_cflag &= ~CSIZE;
    switch (datebits)
    {
    case 5:  options.c_cflag |= CS5; break;
    case 6:  options.c_cflag |= CS6; break;
    case 7:  options.c_cflag |= CS7; break;
    case 8:  options.c_cflag |= CS8; break;
    }

    /* ---------- 7. 校验位 ---------- */
    /*
     * 先统一清零，避免设备上残留上一次的配置（比如之前开过奇校验），
     * 这样每个分支只需要写"自己需要的位"。
     *
     *   PARENB : 使能校验。注意它是双向的——既让硬件在发送时生成校验位，
     *            也让硬件在接收时检查校验位。termios 没有单独的"只收不查"开关。
     *   PARODD : 置位=奇校验，清零=偶校验。只有 PARENB 打开时才有意义。
     *   INPCK  : 让内核"理会"硬件报上来的校验错。不设则校验错被忽略，
     *            字节照原样交给 read()。
     *   IGNPAR : 丢弃校验错的字节。不设的话默认行为是把坏字节替换成 '\0'，
     *            数据流里会莫名冒出 0x00，看起来像字符串被截断。
     *   ISTRIP : 剥掉收到的第 8 位。8 位数据下必须为 0，否则 0x80 会变 0x00。
     *            cfmakeraw 已经清过了，这里 N 分支再清一次是自文档化。
     */
    options.c_cflag &= ~(PARENB | PARODD);
    options.c_iflag &= ~(INPCK | ISTRIP | IGNPAR | PARMRK);

    switch (paritybits)
    {
    case 'N':   /* 无校验：8N1 的 N。PARENB 已清，什么都不用做 */
        break;

    case 'E':   /* 偶校验：数据位+校验位中 1 的个数为偶数 */
        options.c_cflag |= PARENB;              /* PARODD 已在上方清零 → 偶 */
        options.c_iflag |= (INPCK | IGNPAR);
        break;

    case 'O':   /* 奇校验：1 的个数为奇数 */
        options.c_cflag |= (PARENB | PARODD);
        options.c_iflag |= (INPCK | IGNPAR);
        break;
    }

    /* ---------- 8. 停止位 ---------- */
    /* CSTOPB 置位=2 位停止位，清零=1 位。默认是 1 位。 */
    if (stopbits == 2)
        options.c_cflag |= CSTOPB;
    else
        options.c_cflag &= ~CSTOPB;

    /* ---------- 9. 读行为（只在阻塞模式下有效） ---------- */
    /*
     * VMIN  = 1 : read() 至少等到 1 个字节才返回
     * VTIME = 0 : 不做额外计时（配合 VMIN=1 就是"无限等"）
     *
     * 其他常用组合：
     *   VMIN=0, VTIME=10 → 最多等 1 秒，超时返回 0
     *   VMIN=0, VTIME=0  → 有数据就拿，没数据立刻返回 0（轮询）
     *
     * 只要 fd 带 O_NONBLOCK，这两个值就完全不生效。
     */
    options.c_cc[VMIN]  = 1;
    options.c_cc[VTIME] = 0;

    /* ---------- 10. 写回硬件 ---------- */
    /*
     * 前面所有对 options 的修改都只在内存里。必须调用 tcsetattr 才会真正
     * 写进驱动/硬件 —— 少这一步，"代码全对但串口就是不通"。
     *
     * TCSANOW   : 立即生效（TCSADRAIN 等发送完，TCSAFLUSH 先丢弃未处理输入）
     * 返回值必须检查：参数不被硬件支持时（比如 B921600 在某些芯片上）会失败。
     */
    if (tcsetattr(fd, TCSANOW, &options) < 0)
    {
        perror("tcsetattr");
        goto fail;
    }

    /* 清掉收发两个方向上可能残留的旧字节（上一次连接、或配置过程中到达的数据）。
     * TCIFLUSH 只清输入，TCIOFLUSH 收发都清。 */
    tcflush(fd, TCIOFLUSH);

    return fd;      /* 成功：把 fd 交给调用方，后续 read/write 都用它 */

fail:
    /*
     * 统一失败出口。
     * 所有可能出错的步骤都 goto 到这里，close 只写一次；
     * 否则每个错误分支各写一遍 close(fd)，加资源后极易漏掉导致 fd 泄漏。
     */
    close(fd);
    return -1;
}
