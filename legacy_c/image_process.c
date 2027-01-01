#include <stdio.h>
#include <stddef.h>
#include "image_process.h"

/**
 * @brief 将整型值截断到 [0, 255] 范围
 *
 * YUV->RGB 公式计算过程中可能出现负数或大于 255 的值，
 * 直接强转 unsigned char 会溢出成错误颜色，所以必须先夹紧。
 */
static unsigned char clamp255(int v)
{
    if (v < 0)   return 0;
    if (v > 255) return 255;
    return (unsigned char)v;
}

/**
 * @brief YUYV(YUY2) 一帧转紧凑 RGB888
 *
 * 转换公式（标准 BT.601，定点数近似）：
 *   R = Y + 1.402   * (V - 128)
 *   G = Y - 0.34414 * (U - 128) - 0.71414 * (V - 128)
 *   B = Y + 1.772   * (U - 128)
 *
 * 为避免浮点运算（嵌入式 CPU 浮点慢），全部放大 256 倍后
 * 用整数乘法再右移 8 位（>> 8）还原：
 *   1.402  * 256 ≈ 359
 *   0.344  * 256 ≈ 88
 *   0.714  * 256 ≈ 183
 *   1.772  * 256 ≈ 454
 */
int yuyv_to_rgb(const unsigned char* yuyv_buf,
                unsigned char* rgb_buf,
                int width, int height, int bpl)
{
    /* 参数合法性检查 */
    if (!yuyv_buf || !rgb_buf || width <= 0 || height <= 0 || bpl <= 0)
        return -1;
    if (width & 1)   /* YUYV 以 2 像素为一组，宽度必须为偶数 */
        return -1;

    unsigned char* out = rgb_buf;  /* 输出写指针，逐个像素往后推 */

    for (int y = 0; y < height; y++)
    {
        /* 每行起点按 bpl 计算，不能写成 y * width * 2，
         * 因为硬件可能会在行尾填充对齐字节 */
        const unsigned char *row = yuyv_buf + (size_t)y * bpl;

        for (int x = 0; x < width; x += 2)
        {
            /* 一次取 4 字节：Y0 U Y1 V
             * Y0 是左像素亮度，Y1 是右像素亮度，
             * U/V 是两个像素共用的色度 */
            int Y0 = row[0], U = row[1], Y1 = row[2], V = row[3];
            row += 4;

            /* 色度偏移：U/V 范围 [0,255]，中心值是 128 */
            int d = U - 128;
            int e = V - 128;

            /* 左像素 RGB */
            int R0 = Y0 + ((359 * e) >> 8);
            int G0 = Y0 - ((88 * d + 183 * e) >> 8);
            int B0 = Y0 + ((454 * d) >> 8);

            /* 右像素 RGB：共用同一组 d/e，只是亮度换成 Y1 */
            int R1 = Y1 + ((359 * e) >> 8);
            int G1 = Y1 - ((88 * d + 183 * e) >> 8);
            int B1 = Y1 + ((454 * d) >> 8);

            /* 先 clamp 到 0~255，再按 R G B 顺序写入输出缓冲 */
            *out++ = clamp255(R0);
            *out++ = clamp255(G0);
            *out++ = clamp255(B0);
            *out++ = clamp255(R1);
            *out++ = clamp255(G1);
            *out++ = clamp255(B1);
        }
    }

    return 0;
}

int red_centroid_x(const unsigned char *buf, unsigned w, unsigned h,unsigned bpl, int *area)
{
    long sum = 0; int n = 0;
    for (unsigned y = 0; y < h; y++) {
        const unsigned char *row = buf + (size_t)y * bpl;
        for (unsigned x = 0; x < w; x += 2) {
            int Y0 = row[0], U = row[1], Y1 = row[2], V = row[3];
            if (V > 150 && U < 130 && Y0 < 110) { sum += x;     n++; }
            if (V > 150 && U < 130 && Y1 < 110) { sum += x + 1; n++; }
            row += 4;
        }
    }
    *area = n;
    return n ? (int)(sum / n) : -1;
}
