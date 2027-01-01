#pragma once

/* Uart.hpp —— 串口类的接口（只有声明，实现在 Uart.cpp）
 *
 * 这个类只管一件事：把一个设备节点（比如 /dev/ttyUSB0）配置成我们约定的
 * 串口参数（默认 115200 8N1），然后提供 write 把字节发出去。
 * 读（recv）目前没做，因为项目里串口只需要「上位机 → STM32」这一个方向。
 *
 * 用法：
 *   Uart u;
 *   if (!u.open("/dev/ttyUSB0")) { ... }
 *   u.write("A\n");          // 写字符串，内部自动算长度
 *   u.write(&byte, 1);       // 写任意一段内存
 * 离开作用域自动 close（析构函数里调了 close）。
 */
class Uart
{
private:
    /* 打开的文件描述符，-1 表示还没打开（或已经关了）。
     * 和摄像头一样，用 fd 代表一个打开的设备；is_open() 就是看它是否 >= 0。 */
    int fd_ = -1;

public:
    Uart() = default;       /* 默认构造：fd_ 已经是 -1 */
    ~Uart();                /* 析构时自动 close，避免忘关 */

    /* 禁止拷贝：两个对象如果共用同一个 fd_，一个析构 close 掉，
     * 另一个手里的 fd 就悬空了（而且可能误关别人的 fd）。
     * 这和 Camera 类里的写法一样。 */
    Uart(const Uart&) = delete;
    Uart& operator=(const Uart&) = delete;

    /* 打开并配置串口。
     * 参数：
     *   device_path  设备节点，例如 "/dev/ttyUSB0"
     *   baudrate     波特率，支持 1200 ~ 921600，常用 115200
     *   datebits     数据位 5~8（名字是原作者拼的，意思是 data bits）
     *   paritybits   校验位：'N' 无校验 / 'E' 偶校验 / 'O' 奇校验
     *   stopbits     停止位：1 或 2
     * 返回 true 表示配置成功；任何一步失败都返回 false（原因已打印到 stderr）。
     * 默认参数是 8N1，就是 STM32 那边常用的配置。 */
    bool open(const char *device_path, int baudrate = 115200,
              int datebits = 8, char paritybits = 'N', int stopbits = 1);

    /* 写一段字节。
     * 返回实际写出去的字节数；失败返回 -1。
     * 注意可能只写出去一部分（比如返回 2 而你传了 3），调用者要检查返回值。 */
    int  write(const void* data, int len);

    /* 写以 '\0' 结尾的字符串，等价于 write(s, strlen(s))。 */
    int  write(const char* s);

    /* 串口当前是否处于打开状态。 */
    bool is_open() const { return fd_ >= 0; }

    /* 关闭串口，把 fd_ 设回 -1（重复调用是安全的）。 */
    void close();
};
