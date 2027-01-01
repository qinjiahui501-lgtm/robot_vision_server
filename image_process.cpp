#include "image_process.hpp"
#include <stddef.h>

bool is_red_pixel(uint8_t r, uint8_t g, uint8_t b)
{
    return (r > RED_R_MIN) && (r * 10 > g * RED_RATIO) && (r * 10 > b * RED_RATIO);
}

static unsigned char clamp255(int v)
{
    if (v < 0)   return 0;
    if (v > 255) return 255;
    return (unsigned char)v;
}

static void yuv_to_rgb_px(int Y, int U, int V, int *r, int *g, int *b)
{
    int d = U - 128;
    int e = V - 128;
    *r = Y + ((359 * e) >> 8);
    *g = Y - ((88 * d + 183 * e) >> 8);
    *b = Y + ((454 * d) >> 8);
}

Target find_red_yuyv(const uint8_t *buf, int w, int h, int bpl)
{
    Target t;
    t.cx = -1;
    t.area = 0;
    if (!buf || w <= 0 || h <= 0 || bpl <= 0) return t;

    long sum_x = 0;
    long cnt = 0;

    for (int y = 0; y < h; y++) {
        const unsigned char *row = buf + (size_t)y * bpl;

        for (int x = 0; x + 1 < w; x += 2) {
            const unsigned char *p = row + x * 2;
            int u = p[1];
            int v = p[3];
            int r, g, b;

            /* 左像素：亮度用 p[0] */
            yuv_to_rgb_px(p[0], u, v, &r, &g, &b);
            if (is_red_pixel(clamp255(r), clamp255(g), clamp255(b))) {
                sum_x += x;
                cnt++;
            }

            /* 右像素：同一组 UV，亮度换成 p[2] */
            yuv_to_rgb_px(p[2], u, v, &r, &g, &b);
            if (is_red_pixel(clamp255(r), clamp255(g), clamp255(b))) {
                sum_x += x + 1;
                cnt++;
            }
        }
    }

    if (cnt > 0) {
        t.cx = (int)(sum_x / cnt);
        t.area = (int)cnt;
    }
    return t;
}