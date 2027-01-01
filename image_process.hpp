#pragma once

#include <stdint.h>

/* ---- 旧的 RGB 比例判据：保留，is_red_pixel 还在，只是 OpenCV 路径不用它了 ---- */
#define RED_R_MIN   80
#define RED_RATIO   18

/* ---- 新的 HSV 门限（OpenCV 路径用这一组）----
 * OpenCV 的 H 是 0~180（不是 0~360），所以角度要除以 2。
 * 红色跨在 0 度两侧，所以要两段：[0,10] 和 [170,180]。 */
#define HSV_H_LO     0
#define HSV_H_HI    10
#define HSV_H_WRAP 170
#define HSV_S_MIN  120
#define HSV_V_MIN   70

/* 一帧里找到的红色目标 */
struct Target {
    int cx   = -1;   /* 质心 x；-1 表示没找到（有默认值，忘初始化也不会误判成找到了） */
    int area = 0;    /* 命中面积（OpenCV 版是轮廓面积，不是像素个数）；0 表示没找到 */
    bool found() const { return cx >= 0; }
};

/* 单像素判据：这个颜色算不算红（旧版用，OpenCV 版不用） */
bool is_red_pixel(uint8_t r, uint8_t g, uint8_t b);

/* 主接口：和旧版签名完全一样，main.cpp 的抓帧逻辑不用改 */
Target find_red_yuyv(const uint8_t *buf, int w, int h, int bpl);

/* 新增：MJPEG 路径。传进来的是压缩后的一段字节，长度 = grab 的 size */
Target find_red_mjpeg(const uint8_t *jpg, int len);
