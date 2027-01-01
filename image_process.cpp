/* image_process.cpp —— OpenCV 版
 *
 * 和旧版的关系：
 *   输入完全相同  (buf, w, h, bpl)  —— 一帧 YUYV
 *   输出完全相同  struct Target
 *   中间 40 行手写循环 → 6 个 OpenCV 调用
 *
 * 多出来的一条路：MJPEG（WSL 里真机只有这个格式能出好帧）
 *
 * 设置环境变量 RED_DEBUG=1 会把中间结果存成 mask.png / bgr.png。
 */
#include "image_process.hpp"

#include <opencv2/opencv.hpp>

#include <cstdlib>
#include <vector>

/* ---------------- 旧判据：保留，不删 ---------------- */
bool is_red_pixel(uint8_t r, uint8_t g, uint8_t b)
{
    return (r > RED_R_MIN) && (r * 10 > g * RED_RATIO) && (r * 10 > b * RED_RATIO);
}

/* ---------------- 核心：一张 BGR 图 → 红色质心 ----------------
 * YUYV 路径和 MJPEG 路径最后都走这里，所以算法只有一份。 */
static Target find_red_bgr(const cv::Mat &bgr)
{
    Target t { -1, 0 };
    if (bgr.empty()) return t;

    /* ③ BGR -> HSV。为什么不用 RGB 比例？因为光照主要改 V，几乎不改 H */
    cv::Mat hsv;
    cv::cvtColor(bgr, hsv, cv::COLOR_BGR2HSV);

    /* ④ 红色跨 0 度：两段区间分别取，再取并集 */
    cv::Mat mask1, mask2, mask;
    cv::inRange(hsv, cv::Scalar(HSV_H_LO,   HSV_S_MIN, HSV_V_MIN),
                     cv::Scalar(HSV_H_HI,   255,       255),       mask1);
    cv::inRange(hsv, cv::Scalar(HSV_H_WRAP, HSV_S_MIN, HSV_V_MIN),
                     cv::Scalar(180,        255,       255),       mask2);
    cv::bitwise_or(mask1, mask2, mask);

    /* ⑤ 形态学开运算：先腐蚀再膨胀，去掉零星噪点（3x3 就够） */
    cv::Mat kernel = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(3, 3));
    cv::morphologyEx(mask, mask, cv::MORPH_OPEN, kernel);

    /* 调试：存中间结果，直接看 mask 长什么样 */
    if (getenv("RED_DEBUG")) {
        cv::imwrite("mask.png", mask);
        cv::imwrite("bgr.png",  bgr);
    }

    /* ⑥ 找轮廓，取面积最大的，用一阶矩算质心 */
    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

    double best_area = 0.0;
    cv::Moments best_m {};
    for (const auto &c : contours) {
        cv::Moments m = cv::moments(c);
        if (m.m00 > best_area) { best_area = m.m00; best_m = m; }
    }

    /* 太小的当噪声（旧版没这一步，一个红点也会被算成目标） */
    if (best_area < 30.0) return t;

    t.cx   = (int)(best_m.m10 / best_m.m00);
    t.area = (int)best_area;
    return t;
}

/* ---------------- 路径 1：YUYV（板子上用） ---------------- */
Target find_red_yuyv(const uint8_t *buf, int w, int h, int bpl)
{
    /* bpl 至少要能装下一行（每像素 2 字节） */
    if (!buf || w <= 0 || h <= 0 || bpl < w * 2) return Target { -1, 0 };

    /* ① 零拷贝：把裸内存包成 Mat。
     *    第 5 个参数是 step（每行字节数），就是你的 bpl。
     *    const_cast 是因为 Mat 的构造函数只要非 const 指针，但我们不会写它。 */
    cv::Mat yuyv(h, w, CV_8UC2, const_cast<uint8_t *>(buf), (size_t)bpl);

    /* ② YUYV -> BGR（旧版的 yuv_to_rgb_px，一次算完整张图） */
    cv::Mat bgr;
    cv::cvtColor(yuyv, bgr, cv::COLOR_YUV2BGR_YUYV);

    return find_red_bgr(bgr);
}

/* ---------------- 路径 2：MJPEG（WSL 里真机用） ---------------- */
Target find_red_mjpeg(const uint8_t *jpg, int len)
{
    if (!jpg || len <= 0) return Target { -1, 0 };

    /* ① 把这段 JPEG 字节包成 1 行 len 列的 Mat（零拷贝） */
    cv::Mat bytes(1, len, CV_8UC1, const_cast<uint8_t *>(jpg));

    /* ② 解码成 BGR 三通道 */
    cv::Mat bgr = cv::imdecode(bytes, cv::IMREAD_COLOR);
    if (bgr.empty()) return Target { -1, 0 };

    return find_red_bgr(bgr);
}
