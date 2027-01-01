#include "Uart.hpp"

#include <stdio.h>
#include <string.h>
#include <errno.h>
#include <fcntl.h>
#include <unistd.h>
#include <termios.h>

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

Uart::~Uart()
{
    close();
}

bool Uart::open(const char *device_path, int baudrate, int datebits, char paritybits, int stopbits)
{
    speed_t sp;
    struct termios options;
    if (set_baudrate(baudrate, &sp) < 0)
        return false;                                  /* 函数内部已打印原因 */

    if (datebits < 5 || datebits > 8)
    {
        /* 注意用 %d 而不是 %s：datebits 是 int，%s 会把它当地址访问 → 段错误 */
        fprintf(stderr, "数据位只有 5~8, 输入数据位是: %d\n", datebits);
        return false;
    }

    if (paritybits != 'N' && paritybits != 'E' && paritybits != 'O')
    {
        /* 用 '%c'(%d) 同时打出字符和 ASCII 码，方便定位传错的值 */
        fprintf(stderr, "校验位只能是 N/E/O, 输入校验位是: '%c'(%d)\n",
                paritybits, paritybits);
        return false;
    }

    if (stopbits != 1 && stopbits != 2)
    {
        /* 必须和下面 "if (stopbits == 2)" 的判断保持一致，否则 2 永远设不上 */
        fprintf(stderr, "停止位只有 1 和 2, 输入停止位是: %d\n", stopbits);
        return false;
    }
    fd_ =::open(device_path, O_RDWR | O_NOCTTY);
    if (fd_ < 0)
    {
        perror("open error");   /* perror 会自动附上 errno 的文字说明 */
        return false;
    }
    if (tcgetattr(fd_, &options) < 0)
    {
        perror("tcgetattr");
        goto fail;              /* 统一跳到末尾 close(fd) 再返回 */
    }
    cfmakeraw(&options);
    options.c_cflag |= (CLOCAL | CREAD);
    options.c_cflag &= ~CRTSCTS;
    if (cfsetispeed(&options, sp) < 0 || cfsetospeed(&options, sp) < 0)
    {
        perror("cfsetispeed/cfsetospeed");
        goto fail;
    }
    options.c_cflag &= ~CSIZE;
    switch (datebits)
    {
    case 5:  options.c_cflag |= CS5; break;
    case 6:  options.c_cflag |= CS6; break;
    case 7:  options.c_cflag |= CS7; break;
    case 8:  options.c_cflag |= CS8; break;
    }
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
    if (stopbits == 2)
        options.c_cflag |= CSTOPB;
    else
        options.c_cflag &= ~CSTOPB;
    options.c_cc[VMIN]  = 1;
    options.c_cc[VTIME] = 0;   
    if (tcsetattr(fd_, TCSANOW, &options) < 0)
    {
        perror("tcsetattr");
        goto fail;
    }
    tcflush(fd_, TCIOFLUSH);
    return true;
fail:
    close();
    return false;
}


int  Uart::write(const void* data, int len)
{
    if(fd_<0||!data||len<=0) return -1;
    const char*p=(const char*)data;
    int total=0;
    while(total<len)
    {
        ssize_t n=::write(fd_,p+total,(size_t)(len-total));
        if(n<0)
        {
            if(errno==EINTR) continue;
            perror("write");
            return total>0?total:-1;
        }
        if(n==0) return total>0?total:-1;
        total+=(int)n;
    }
    return total;
}

int  Uart::write(const char* s)
{
    if(!s) return -1;
    return write(s,(int)(strlen(s)));
}

void Uart::close()
{
    if(fd_<0) return;
    ::close(fd_);
    fd_=-1;
}