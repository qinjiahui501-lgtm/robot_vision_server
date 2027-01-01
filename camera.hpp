#pragma once

#include <stddef.h>
#include <stdint.h>

class Camera {
public:
    Camera() = default;
    ~Camera();

    Camera(const Camera&)            = delete;
    Camera& operator=(const Camera&) = delete;

    bool open(const char* dev, int NBUF, uint32_t pixfmt);
    int  grab(unsigned char** buf, int* size);   // >=0 索引 / -2 超时 / -4 坏帧 / -1 错误
    bool release(int index);
    void close();
    bool set_format(int width, int height, uint32_t pixel_format);

    int      width()  const { return W_; }
    int      height() const { return H_; }
    uint32_t pixfmt() const { return pixfmt_; }
    int      bpl()    const { return BPL_; }

private:
    static const int MAX_NBUF = 8;
    bool alloc_and_stream(int NBUF);

    int      fd_ = -1;
    void*    addr_[MAX_NBUF] = {};
    size_t   len_[MAX_NBUF]  = {};
    int      W_ = 0, H_ = 0, BPL_ = 0;
    uint32_t pixfmt_ = 0;
    int      nbuf_=4;
};