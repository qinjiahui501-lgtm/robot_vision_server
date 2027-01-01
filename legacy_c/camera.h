#ifndef CAMERA_H
#define CAMERA_H

#include <stddef.h>
#include "stdint.h"

#define MAX_NBUF 8   /* 结构体内部最多能容纳的缓冲区数量上限 */
#define CAM_NBUF 4   /* 默认申请缓冲区数量（工程经验值，兼顾抗卡顿与内存） */

/**
 * @brief V4L2 摄像头设备管理结构体
 *
 * 把设备句柄、mmap 映射信息、图像参数打包在一起。
 * 调用者只需持有该结构体，无需关心底层 ioctl / mmap 细节。
 */
typedef struct {
    int fd;                   /* 设备文件描述符，失败或未初始化时为 -1 */
    void *addr[MAX_NBUF];     /* mmap 映射到用户空间的内存首地址数组 */
    size_t len[MAX_NBUF];     /* 每个映射缓冲区的实际字节长度 */
    unsigned int W;           /* 实际生效图像宽度（像素） */
    unsigned int H;           /* 实际生效图像高度（像素） */
    unsigned int pixfmt;
    unsigned int BPL;         /* 每行字节数 Bytes Per Line，硬件对齐后可能大于 W*2 */
} Camera_t;

/**
 * @brief 初始化摄像头并开启视频流
 *
 * 流程：参数检查 -> open -> QUERYCAP -> S_FMT -> G_FMT ->
 *       REQBUFS -> QUERYBUF/mmap -> QBUF -> STREAMON。
 * 任何一步失败都会自动回滚已申请资源。
 *
 * @param dev  设备节点路径，如 "/dev/video0"
 * @param cam  摄像头管理结构体指针（需由调用者分配）
 * @param NBUF 申请缓冲区数量，范围 1 ~ MAX_NBUF，推荐 CAM_NBUF
 * @return 成功返回 cam->fd (>=0)，失败返回 -1
 */
int init_camera(const char* dev, Camera_t* cam, int NBUF,unsigned int pixfmt);

/**
 * @brief 获取一帧图像数据（阻塞等待，最长 5 秒）
 *
 * @warning 处理完数据后必须调用 free_frame(cam, 返回值) 归还缓冲区，
 *          否则缓冲区耗尽后摄像头将无法继续采集。
 *
 * @param cam  摄像头管理结构体指针
 * @param buf  输出参数：成功时 *buf 指向图像原始数据首地址
 * @param size 输出参数：成功时 *size 为实际数据字节数（bytesused）
 * @return 成功返回当前 buffer 索引 (>=0)；
 *         超时返回 -2；其他错误返回 -1
 */
int get_frame(Camera_t* cam, unsigned char** buf, int* size);

/**
 * @brief 归还图像缓冲区（重新入队 QBUF）
 *
 * @param cam   摄像头管理结构体指针
 * @param index get_frame 返回的缓冲区索引
 * @return 成功返回 0，失败返回 -1
 */
int free_frame(Camera_t* cam, int index);

/**
 * @brief 停止采集并释放全部资源
 *
 * 顺序：STREAMOFF -> munmap -> REQBUFS(count=0) -> close。
 * 可重复调用，内部对 fd 做了置 -1 保护。
 *
 * @param cam 摄像头管理结构体指针
 * @return 成功返回 0，失败返回 -1
 */
int uninit_camera(Camera_t* cam);

/**
 * @brief 动态修改分辨率和像素格式（支持失败回滚）
 *
 * 内部会先停流、释放旧缓冲，再重新设置格式并重新申请缓冲开流。
 * 如果新格式失败，会尝试恢复旧格式；若回滚也失败则需重新 init_camera。
 *
 * @param cam          摄像头管理结构体指针
 * @param width        期望宽度
 * @param height       期望高度
 * @param pixel_format 期望像素格式，如 V4L2_PIX_FMT_YUYV / V4L2_PIX_FMT_MJPEG
 * @return 成功返回 0，失败返回 -1
 */
int set_camera(Camera_t* cam, int width, int height,uint32_t pixel_format);

#endif /* CAMERA_H */
