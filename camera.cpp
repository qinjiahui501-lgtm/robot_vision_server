/* camera.cpp —— V4L2 摄像头类的实现（从 C 版 camera.c 移植）
 *
 * 一次采集的完整路径：
 *   open():  open 设备 → QUERYCAP 查能力 → S_FMT 设格式 → G_FMT 读回实际参数
 *            → alloc_and_stream(): REQBUFS 申请缓冲 → QUERYBUF 查偏移
 *            → mmap 映射 → QBUF 入队 → STREAMON 开流
 *   grab():  select 等可读 → DQBUF 出队 → 检查 FLAG_ERROR → 返回索引/指针/大小
 *   release(): QBUF 把缓冲还回去
 *   close(): STREAMOFF → munmap → REQBUFS count=0 → close(fd)
 *
 * 这些步骤的细节下面每个函数里都有注释。本文件原本已有较详细注释，
 * 这里只额外标出关键返回值约定和容易踩的地方。
 */
#include <stdio.h>
#include <string.h>
#include <errno.h>
#include <fcntl.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/select.h>
#include <linux/videodev2.h>
#include "camera.hpp"
#include "stdint.h"
/* ---------- 内部辅助函数前置声明（不暴露给外部） ---------- */
static void fourcc(unsigned int pixel_format, char *out);
/**
 * @brief 把 V4L2 的 fourcc 整型像素格式转换为 4 字符字符串
 */
static void fourcc(unsigned int pixel_format, char *out)
{
    out[0] = (pixel_format >> 0)  & 0xFF;
    out[1] = (pixel_format >> 8)  & 0xFF;
    out[2] = (pixel_format >> 16) & 0xFF;
    out[3] = (pixel_format >> 24) & 0xFF;
    out[4] = '\0';
}
/**
 * @brief 申请缓冲区、mmap 映射、入队并开启视频流
 *
 * 原来是 static int alloc_and_stream(Camera_t* cam, int NBUF)
 * 现在改成成员函数：cam 变成 this，返回值改成 bool。
 *
 * 失败时会自行回收已映射的缓冲区和已申请的队列。
 *
 * @return 成功 true，失败 false
 */
bool Camera::alloc_and_stream(int NBUF)
{
    enum v4l2_buf_type type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    /* 1. 向内核申请 NBUF 个视频缓冲区（由内核分配物理页） */
    struct v4l2_requestbuffers rb;
    memset(&rb, 0, sizeof(rb));
    rb.type   = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    rb.memory = V4L2_MEMORY_MMAP;
    rb.count  = NBUF;
    if (ioctl(fd_, VIDIOC_REQBUFS, &rb) < 0) {
        perror("REQBUFS");
        goto fail;
    }
    if (rb.count == 0) {
        fprintf(stderr, "驱动未分配缓冲区\n");
        goto fail;
    }
    /* 2. 逐个查询长度偏移、mmap 映射到用户空间、并放入空缓冲队列 */
    for (unsigned i = 0; i < rb.count; i++) {
        struct v4l2_buffer b;
        memset(&b, 0, sizeof(b));
        b.type   = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        b.memory = V4L2_MEMORY_MMAP;
        b.index  = i;
        if (ioctl(fd_, VIDIOC_QUERYBUF, &b) < 0) {
            perror("QUERYBUF");
            goto fail;
        }
        /* 零拷贝关键：用户空间直接映射内核缓冲区 */
        void *p = mmap(NULL, b.length, PROT_READ | PROT_WRITE,
                       MAP_SHARED, fd_, b.m.offset);
        if (p == MAP_FAILED) {
            perror("mmap");
            goto fail;
        }
        addr_[i] = p;
        len_[i]  = b.length;
        /* 先放入队列，告诉驱动这些空桶可以装图像了 */
        if (ioctl(fd_, VIDIOC_QBUF, &b) < 0) {
            perror("QBUF");
            goto fail;
        }
    }
    /* 3. 正式开启视频流，硬件开始往队列里填帧 */
    if (ioctl(fd_, VIDIOC_STREAMON, &type) < 0) {
        perror("STREAMON");
        goto fail;
    }
    return true;
fail:
    /* 统一回收：停流、解除映射、释放队列 */
    if (fd_ >= 0)
        ioctl(fd_, VIDIOC_STREAMOFF, &type);
    for (unsigned i = 0; i < MAX_NBUF; i++) {
        if (addr_[i]) {
            munmap(addr_[i], len_[i]);
            addr_[i] = NULL;
            len_[i]  = 0;
        }
    }
    rb.count = 0;
    if (ioctl(fd_, VIDIOC_REQBUFS, &rb) < 0)
        perror("REQBUFS free");
    return false;
}
bool Camera::open(const char* dev, int NBUF, uint32_t pixfmt, int width, int height)
{
    /* 0. 参数校验。addr_/len_ 由类成员的默认值 {} 保证是空的，
     *    不需要再 memset（原来那两句 memset 里还写着 cam->，编不过） */
    if (!dev || NBUF < 1 || NBUF > MAX_NBUF || width <= 0 || height <= 0) {
        fprintf(stderr, "参数错误, 当前NBUF:%d, MAX_NBUF:%d, 宽高:%dx%d\n",
                NBUF, MAX_NBUF, width, height);
        return false;
    }
    nbuf_=NBUF;
    /* 1. 非阻塞打开设备节点，方便后续配合 select
     *    注意 ::open —— 类里有个成员函数叫 open，不加 :: 会调到自己 */
    fd_ = ::open(dev, O_RDWR | O_NONBLOCK);
    if (fd_ < 0) {
        perror("open");
        return false;              /* 原来是 return -1，bool 函数里 -1 会变成 true */
    }
    /* 2. 查询设备能力，确认是采集节点且支持流式 I/O */
    struct v4l2_capability cap;
    memset(&cap, 0, sizeof(cap));
    if (ioctl(fd_, VIDIOC_QUERYCAP, &cap) < 0) {
        perror("QUERYCAP");
        goto fail;
    }
    if (!(cap.device_caps & V4L2_CAP_VIDEO_CAPTURE)) {
        fprintf(stderr, "%s 不是采集节点(caps=0x%08x)\n", dev, cap.device_caps);
        goto fail;
    }
    if (!(cap.device_caps & V4L2_CAP_STREAMING)) {
        fprintf(stderr, "%s 不支持流式IO\n", dev);
        goto fail;
    }
    /* 3. 设置格式：宽高和像素格式都由调用者传入（默认 640x480） */
    struct v4l2_format fmt;
    memset(&fmt, 0, sizeof(fmt));
    fmt.type                = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    fmt.fmt.pix.width       = (uint32_t)width;
    fmt.fmt.pix.height      = (uint32_t)height;
    fmt.fmt.pix.pixelformat = pixfmt;
    fmt.fmt.pix.field       = V4L2_FIELD_ANY;
    if (ioctl(fd_, VIDIOC_S_FMT, &fmt) < 0) {
        perror("S_FMT");
        goto fail;
    }
    /* 4. 重新读回，以硬件实际支持的参数为准 */
    memset(&fmt, 0, sizeof(fmt));
    fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    if (ioctl(fd_, VIDIOC_G_FMT, &fmt) < 0) {
        perror("G_FMT");
        goto fail;
    }
    W_     = fmt.fmt.pix.width;
    H_     = fmt.fmt.pix.height;
    BPL_   = fmt.fmt.pix.bytesperline;
    pixfmt_ = fmt.fmt.pix.pixelformat;
    if (pixfmt_ != pixfmt) {
        char ra[5], rb[5];
        fourcc(pixfmt, ra);
        fourcc(pixfmt_, rb);
        fprintf(stderr, "设置格式=%s 实际格式=%s\n", ra, rb);
    }
    /* 5~7. 申请缓冲、mmap、入队、开流 */
    if (!alloc_and_stream(NBUF))
        goto fail;
    return true;
fail:
    /* 统一失败清理：全部交给 close()，只有一份代码
     * 这是用类之后最实在的收益——原来这里要抄 15 行 */
    close();
    return false;
}
/**
 * @brief 取一帧图像（DQBUF）
 *
 * 返回 buffer 索引；调用者处理完必须 release 归还。
 * 超时返回 -2，其他错误返回 -1。
 */
int Camera::grab(unsigned char** buf, int* size)
{
    if (fd_ < 0 || !buf || !size)
        return -1;
    /* select 等待数据可读，避免 DQBUF 非阻塞空转 */
    fd_set fds;
    FD_ZERO(&fds);
    FD_SET(fd_, &fds);
    struct timeval tv = { 5, 0 };
    int ret = select(fd_ + 1, &fds, NULL, NULL, &tv);
    if (ret < 0) {
        perror("select");
        return -1;
    }
    if (ret == 0) {
        return -2; /* 超时 */
    }
    /* 出队：取出一个已填满图像的 buffer */
    struct v4l2_buffer b;
    memset(&b, 0, sizeof(b));
    b.type   = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    b.memory = V4L2_MEMORY_MMAP;
    if (ioctl(fd_, VIDIOC_DQBUF, &b) < 0) {
        if (errno != EAGAIN)
            perror("DQBUF");
        return -1;
    }
    if(b.flags&V4L2_BUF_FLAG_ERROR)
    {
        ioctl(fd_,VIDIOC_QBUF,&b);
        return -4;
    }
    *buf  = (unsigned char*)addr_[b.index];
    *size = (int)b.bytesused;
    return (int)b.index;
}
/**
 * @brief 归还缓冲区（QBUF）
 */
bool Camera::release(int index)
{
    /* 用 nbuf_（这次实际申请的个数）而不是 MAX_NBUF：
     * open(dev, 4, ...) 只申请了 4 个桶，index=5 会被驱动拒绝。 */
    if (fd_ < 0 || index < 0 || index >= nbuf_)
        return false;
    struct v4l2_buffer b;
    memset(&b, 0, sizeof(b));
    b.type   = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    b.memory = V4L2_MEMORY_MMAP;
    b.index  = index;
    /* 不能写 return ioctl(...) —— 失败时返回 -1，转成 bool 是 true，
     * 调用者会以为还成功了。必须比较 == 0 */
    return ioctl(fd_, VIDIOC_QBUF, &b) == 0;
}
/**
 * @brief 停止采集并释放资源
 *
 * 原 uninit_camera(cam) 变成成员函数 close()，由析构函数自动调用。
 */
void Camera::close()
{
    if (fd_ < 0)
        return;
    enum v4l2_buf_type type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    /* 1. 停止视频流 */
    ioctl(fd_, VIDIOC_STREAMOFF, &type);
    /* 2. 解除所有 mmap 映射 */
    for (unsigned i = 0; i < MAX_NBUF; i++) {
        if (addr_[i]) {
            munmap(addr_[i], len_[i]);
            addr_[i] = NULL;
            len_[i]  = 0;
        }
    }
    /* 3. count=0 通知内核释放队列 */
    struct v4l2_requestbuffers rb;
    memset(&rb, 0, sizeof(rb));
    rb.count  = 0;
    rb.type   = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    rb.memory = V4L2_MEMORY_MMAP;
    ioctl(fd_, VIDIOC_REQBUFS, &rb);
    /* 4. 关闭设备并置无效，防止重复释放
     *    注意 ::close —— 成员函数就叫 close，不加 :: 会无限递归 */
    ::close(fd_);
    fd_  = -1;
    W_   = H_ = BPL_ = 0;
    pixfmt_ = 0;
}
Camera::~Camera()
{
    close();
}
/**
 * @brief 运行中动态切换格式/分辨率
 */
bool Camera::set_format(int width, int height, uint32_t pixel_format)
{
    if (fd_ < 0 || width <= 0 || height <= 0)
        return false;
    const uint32_t w = (uint32_t)width;
    const uint32_t h = (uint32_t)height;
    /* 1. 保存旧格式，失败时回滚 */
    struct v4l2_format old;
    memset(&old, 0, sizeof(old));
    old.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    if (ioctl(fd_, VIDIOC_G_FMT, &old) < 0) {
        perror("G_FMT");
        return false;
    }
    /* 2. 停流并释放旧缓冲 */
    enum v4l2_buf_type type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    if (ioctl(fd_, VIDIOC_STREAMOFF, &type) < 0 && errno != EINVAL) {
        perror("STREAMOFF");
        return false;
    }
    for (unsigned i = 0; i < MAX_NBUF; i++) {
        if (addr_[i]) {
            munmap(addr_[i], len_[i]);
            addr_[i] = NULL;
            len_[i]  = 0;
        }
    }
    struct v4l2_requestbuffers rb;
    memset(&rb, 0, sizeof(rb));
    rb.count  = 0;
    rb.type   = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    rb.memory = V4L2_MEMORY_MMAP;
    if (ioctl(fd_, VIDIOC_REQBUFS, &rb) < 0) {
        perror("REQBUFS");
        return false;
    }
    /* 3. 尝试设置新格式 */
    struct v4l2_format fmt;
    memset(&fmt, 0, sizeof(fmt));
    fmt.type                = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    fmt.fmt.pix.width       = width;
    fmt.fmt.pix.height      = height;
    fmt.fmt.pix.pixelformat = pixel_format;
    fmt.fmt.pix.field       = V4L2_FIELD_ANY;
    if (ioctl(fd_, VIDIOC_S_FMT, &fmt) < 0) {
        perror("S_FMT");
        goto restore;
    }
    /* 4. 读回实际参数 */
    memset(&fmt, 0, sizeof(fmt));
    fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    if (ioctl(fd_, VIDIOC_G_FMT, &fmt) < 0) {
        perror("G_FMT");
        goto restore;
    }
    W_     = fmt.fmt.pix.width;
    H_     = fmt.fmt.pix.height;
    BPL_   = fmt.fmt.pix.bytesperline;
    pixfmt_ = fmt.fmt.pix.pixelformat;
    /* 5. 如果硬件没完全接受，给出警告但继续使用实际参数 */
    if (fmt.fmt.pix.pixelformat != pixel_format) {
        char set[5], get[5];
        fourcc(pixel_format, set);
        fourcc(fmt.fmt.pix.pixelformat, get);
        fprintf(stderr, "警告: 请求格式 %s 不支持, 实际使用 %s (%ux%u)\n",
                set, get, W_, H_);
    }
    if (H_ != (int)h || W_ != (int)w) {
        fprintf(stderr, "警告: 请求分辨率 %ux%u, 实际为 %dx%d\n", w, h, W_, H_);
    }
    /* 6. 重新申请缓冲并开流
     *    原来这里写的是宏 CAM_NBUF(=4)，宏没搬进类，直接用 4 */
    if (!alloc_and_stream(nbuf_))
        goto restore;
    return true;
restore:
    /* 7. 失败回滚到旧格式 */
    fprintf(stderr, "set_format 失败，回滚到 %ux%u\n",
            old.fmt.pix.width, old.fmt.pix.height);
    if (ioctl(fd_, VIDIOC_S_FMT, &old) < 0) {
        perror("S_FMT rollback");
        fprintf(stderr, "回滚失败，请重新 open\n");
        return false;
    }
    W_     = old.fmt.pix.width;
    H_     = old.fmt.pix.height;
    BPL_   = old.fmt.pix.bytesperline;
    pixfmt_ = old.fmt.pix.pixelformat;
    if (!alloc_and_stream(nbuf_)) {
        fprintf(stderr, "回滚开流失败，请重新 open\n");
    }
    return false;
}