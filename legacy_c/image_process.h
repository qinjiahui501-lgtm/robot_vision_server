#ifndef IMAGE_PROCESS_H
#define IMAGE_PROCESS_H

/**
 * @brief 将一帧 YUYV(YUY2) 原始图像转换为紧凑的 RGB888 数据
 *
 * 输入数据布局：每个“宏像素”占 4 字节，顺序为 Y0 U Y1 V，
 * 其中 U/V 被相邻两个像素共享。每输出 2 个像素写入 6 字节 RGB。
 *
 * 输出数据布局：紧凑的 RGB888，每个像素 3 字节 (R,G,B)，
 * 行与行之间无对齐填充，总大小固定为 width * height * 3 字节。
 *
 * @param yuyv_buf 输入：V4L2 采集到的原始 YUYV 帧首地址
 * @param rgb_buf  输出：调用者预先分配好的 RGB 缓冲区
 *                 （大小必须 >= width * height * 3）
 * @param width    图像宽度（像素），通常为偶数
 * @param height   图像高度（像素）
 * @param bpl      输入 YUYV 每行字节数（V4L2 的 bytesperline，
 *                 硬件对齐后可能大于 width * 2）
 * @return int     成功返回 0，失败返回 -1
 */
int yuyv_to_rgb(const unsigned char* yuyv_buf,
                unsigned char* rgb_buf,
                int width, int height, int bpl);
int red_centroid_x(const unsigned char *buf, unsigned w, unsigned h,unsigned bpl, int *area);

#endif /* IMAGE_PROCESS_H */
