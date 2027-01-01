#pragma once

#include <stdint.h>

/* 红色判据的两个门限（实测值，换目标/换灯光要重新量）
 * 想调就改这两个数，别去 cpp 里改。 */
#define RED_R_MIN   80      /* R 下限：压掉暗处噪点 */
#define RED_RATIO   18      /* R 必须大于 G 或 B 的 1.8 倍（18/10） */

/* 一帧里找到的红色目标 */
struct Target {
    int cx;      /* 质心 x；-1 表示没找到 */
    int area;    /* 命中像素数；0 表示没找到 */
    bool found() const { return cx >= 0; }
};

/* 单像素判据：这个颜色算不算红 */
bool is_red_pixel(uint8_t r, uint8_t g, uint8_t b);

/* YUYV 路径（板子上用，一帧定长 W*H*2） */
Target find_red_yuyv(const uint8_t *buf, int w, int h, int bpl);
