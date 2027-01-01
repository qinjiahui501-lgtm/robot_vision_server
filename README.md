# vision_opencv

基于 V4L2 + OpenCV 的红色目标识别程序：摄像头抓帧 → 找出画面中红色物体的质心 x → 通过串口发给 STM32，同时提供 TCP 菜单用于查看状态和控制 LED。

## 功能

- **两条采集路径**：YUYV（开发板真机）和 MJPEG（WSL + usbip 环境），最后统一转成 BGR 走同一套识别算法
- **红色识别**：`cvtColor(BGR2HSV)` → 两段 `inRange`（红色跨 0°）→ `bitwise_or` → `morphologyEx(MORPH_OPEN)` 去噪 → `findContours` + `moments` 算质心
- **串口输出**：定时发送 `X:<质心x>,A:<面积>,F:<帧数>\n` 给 STM32（115200 8N1）
- **TCP 服务**：端口 8080，菜单 `1` 点亮 LED、`2` 熄灭 LED、`3` 查询状态、`0` 退出

## 依赖

```bash
sudo apt install build-essential cmake libopencv-dev
```

## 编译

```bash
cmake -S . -B build && cmake --build build
```

## 运行

```bash
# WSL + USB 摄像头（MJPEG 320x240）
./build/vision --mjpeg /dev/video0

# 开发板真机（默认 YUYV 640x480）
./build/vision /dev/video0

# 无摄像头，用合成帧自测算法（期望 cx=339 area=6241）
./build/vision --synth

# 额外把中间结果存成 bgr.png / mask.png，方便调试
RED_DEBUG=1 ./build/vision --mjpeg /dev/video0
```

## 硬件与接口

| 项目 | 默认值 |
|---|---|
| 摄像头 | `/dev/video0` |
| 串口 | `/dev/ttyUSB0`，115200 8N1 |
| TCP 端口 | 8080 |
| 串口控制命令 | `A\n` 点亮 LED，`B\n` 熄灭 LED |

> WSL + usbip 下 YUYV 容易收不到有效帧，需加 `--mjpeg` 使用 320×240 MJPEG；开发板真机直接用默认 YUYV 即可。

## 文件说明

| 文件 | 作用 |
|---|---|
| `CMakeLists.txt` | 构建配置，链接 OpenCV 与 pthread |
| `main.cpp` | 入口：V4L2 抓帧线程、串口发送线程、LED 状态监控线程、TCP 服务线程 |
| `camera.cpp` / `camera.hpp` | V4L2 摄像头封装（mmap 零拷贝、`grab` / `release`、格式切换） |
| `image_process.cpp` / `image_process.hpp` | OpenCV 红色识别：`find_red_yuyv`、`find_red_mjpeg`、`find_red_bgr` |
| `Uart.cpp` / `Uart.hpp` | 串口 termios 封装 |
| `run_srv.sh` | 本地一键自测脚本 |
