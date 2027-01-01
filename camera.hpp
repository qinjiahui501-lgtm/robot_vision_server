#pragma once

/* camera.hpp —— V4L2 摄像头类的接口
 *
 * 一个 Camera 对象代表一个打开的视频设备（比如 /dev/video0）。
 * 底层流程是标准 V4L2：open 设备 → 申请 NBUF 个缓冲区 → mmap 映射到用户空间
 * → 入队 → 开流；之后每次 grab 拿一帧、release 把缓冲还回去。
 * mmap 的好处是零拷贝：图像数据直接躺在用户空间能访问的那块内存里。
 *
 * 返回值约定（重要）：
 *   grab()  >=0 缓冲区索引（成功）
 *           -1  其他错误
 *           -2  select 超时
 *           -4  帧带 V4L2_BUF_FLAG_ERROR（残帧/坏帧，数据不完整，不能用）
 * 用 -2 / -4 区分「等一下再来」和「这帧坏了」，调用者能正确决定 continue。
 */

#include <stddef.h>
#include <stdint.h>

class Camera {
public:
    Camera() = default;
    ~Camera();                         /* 析构时自动调 close() 释放所有资源 */

    /* 禁止拷贝：fd、mmap 地址这些资源都只有一个所有者，
     * 如果两个 Camera 对象拷贝了同一份 fd_，析构时会被关两次。
     * 等价于 C 里「Camera_t * 不要乱复制」这条约定。 */
    Camera(const Camera&)            = delete;
    Camera& operator=(const Camera&) = delete;

    /* 打开设备并开始采集。
     *   dev    设备节点，如 "/dev/video0"
     *   NBUF   申请几个缓冲区，1 ~ MAX_NBUF(8)
     *   pixfmt 像素格式，如 V4L2_PIX_FMT_YUYV / V4L2_PIX_FMT_MJPEG
     *   width / height  需要的分辨率，默认 640x480；open 时就一次设好，
     *                   不要先 640x480 开流再 set_format 改（那样会多停流/重申请一次）
     * 注意：硬件可能不接受请求的分辨率，实际值以 open 之后 width()/height() 为准。
     * 返回 bool：成功 true，失败 false（失败时已调用 close 清理干净）。 */
    bool open(const char* dev, int NBUF, uint32_t pixfmt,
              int width = 640, int height = 480);

    /* 取一帧：成功返回缓冲区索引，*buf 指向这一帧的开头，*size 是实际字节数。
     * 返回值：>=0 成功索引 / -2 超时 / -4 坏帧 / -1 错误。
     * 调用者处理完必须调 release(index) 归还缓冲，否则驱动很快没桶可用。 */
    int  grab(unsigned char** buf, int* size);

    /* 把缓冲还回驱动队列（QBUF），这样驱动才能往里装下一帧。 */
    bool release(int index);

    /* 停止采集、解除 mmap、释放队列、关闭 fd。可重复调用。 */
    void close();

    /* 运行中切换分辨率和像素格式（内部会停流、释放旧缓冲、重新申请）。
     * 失败会尝试回滚到旧格式并返回 false。 */
    bool set_format(int width, int height, uint32_t pixel_format);

    /* 以下四个是只读查询，open/set_format 之后拿到的实际值
     * （以硬件回读的 G_FMT 为准，不一定是请求的值）。 */
    int      width()  const { return W_; }
    int      height() const { return H_; }
    uint32_t pixfmt() const { return pixfmt_; }
    int      bpl()    const { return BPL_; }   /* 每行字节数：YUYV 时 = width*2，MJPEG 时通常 0 */

private:
    static const int MAX_NBUF = 8;

    /* 申请缓冲区、mmap、入队、开流。open 和 set_format 都会用，
     * 失败时自己回收已经申请到的资源。 */
    bool alloc_and_stream(int NBUF);

    int      fd_ = -1;                 /* 设备文件描述符，-1 = 未打开 */
    void*    addr_[MAX_NBUF] = {};     /* mmap 得到的每块缓冲区的起始地址 */
    size_t   len_[MAX_NBUF]  = {};     /* 每块缓冲区的长度（munmap 时要用） */
    int      W_ = 0, H_ = 0, BPL_ = 0; /* 实际宽、高、每行字节数 */
    uint32_t pixfmt_ = 0;              /* 实际像素格式（fourcc 整数） */
    int      nbuf_ = 4;                /* open 时记下的缓冲区个数，set_format 重申请时沿用 */
};
