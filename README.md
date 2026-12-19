# Linux 视觉采集与串口控制系统

基于 **V4L2 + 多线程 + TCP** 的实时视觉处理程序：采集摄像头画面，识别红色目标并计算质心坐标，
通过串口把结果发给 STM32 下位机，同时提供一个 TCP 命令行菜单用于远程控制 LED。

> 课程项目 · 平台：Linux（Ubuntu 22.04 / WSL2）· 编译器：gcc

---

## 功能概览

| 能力 | 说明 |
|---|---|
| 摄像头采集 | V4L2 + mmap 零拷贝，640×480 YUYV，4 缓冲区轮转 |
| 红色目标识别 | YUYV 色度阈值分割，求红色像素质心 X 坐标与面积 |
| 串口输出 | 115200 8N1，周期性发送 `X:%d,A:%d,F:%d\n` |
| TCP 远程控制 | 8080 端口，菜单式：点亮 / 熄灭 LED、查询状态 |
| 图像格式转换 | YUYV → RGB888（BT.601 定点实现，无浮点） |
| 运行时改参数 | 不重启进程切换分辨率 / 像素格式，失败自动回滚 |

---

## 目录结构

```
.
├── video_server.c      主程序：TCP 服务 + 4 个工作线程
├── camera.c/.h         V4L2 摄像头封装（init/get_frame/free_frame/uninit/set_camera）
├── image_process.c/.h  图像处理（yuyv_to_rgb / red_centroid_x）
├── test_uart.c/.h      串口配置（POSIX termios）
├── makefile            构建脚本
└── video_server        编译产物（不应提交，见 .gitignore 建议）
```

---

## 架构

### 线程模型

`main()` 负责监听 8080 端口，每 accept 一个客户端就开一个 `handle_client` 线程；另有 3 个常驻线程：

```
                    ┌──────────────────────────────────────┐
   /dev/video0 ───► │ capture_thread  采集 + 红色质心计算    │
                    └───────────────┬──────────────────────┘
                                    │ g_rx / g_area / g_frame_count
                                    ▼
                            ┌───────────────┐
                            │     mutex     │  保护共享状态
                            └───────┬───────┘
                                    │
            ┌───────────────────────┼───────────────────────┐
            ▼                       ▼                       ▼
  ┌──────────────────┐   ┌──────────────────┐   ┌──────────────────┐
  │ uart_send_thread │   │ handle_client    │   │ led_switch       │
  │ 100ms 轮询上报    │   │ TCP 菜单交互      │   │ LED 状态变化打印   │
  └────────┬─────────┘   └────────┬─────────┘   └──────────────────┘
           ▼                      ▼
    /dev/ttyUSB0           客户端 (nc / telnet)
```

| 线程 | 职责 | 同步 |
|---|---|---|
| `capture_thread` | 阻塞取帧 → `red_centroid_x()` → 写 `g_rx/g_area/g_frame_count` | `mutex` |
| `uart_send_thread` | 每 100ms 检查，数据变化或跨秒时发串口 | `mutex` 读，`uart_mutex` 写 |
| `handle_client` | 每个客户端一个线程，处理菜单 1/2/3/0 | `mutex` |
| `led_switch` | 每秒检查 LED 状态，仅在变化时打印 | `mutex` |

两个互斥锁分工明确：`mutex` 保护采集数据与 LED 状态，`uart_mutex` 保护串口 fd 的写操作
（多个线程都可能调 `send_uart()`）。

### 数据流

```
摄像头硬件
   │ VIDIOC_DQBUF（零拷贝，mmap 映射）
   ▼
YUYV 原始帧（640×480，每行 bpl 字节）
   │ red_centroid_x()：V>150 && U<130 && Y<110 判定为红色像素
   ▼
质心 X（-1 表示无目标）+ 面积（红色像素数）
   │ snprintf("X:%d,A:%d,F:%d\n")
   ▼
串口 /dev/ttyUSB0 115200 8N1
   ▼
STM32（接收 → 点灯 / OLED 显示）
```

---

## 模块说明

### `camera.c` —— V4L2 采集封装

把设备句柄、mmap 映射信息、图像参数打包进 `Camera_t`，调用方不需要接触 ioctl / mmap 细节。

| 函数 | 作用 | 返回值 |
|---|---|---|
| `init_camera(dev, cam, NBUF, pixfmt)` | open → QUERYCAP → S_FMT → G_FMT → REQBUFS → mmap → QBUF → STREAMON | 成功返回 fd，失败 -1 |
| `get_frame(cam, &buf, &size)` | select 等待（最长 5 秒）→ DQBUF | 成功返回 buffer 索引，超时 -2，错误 -1 |
| `free_frame(cam, index)` | QBUF 归还缓冲区 | 0 / -1 |
| `uninit_camera(cam)` | STREAMOFF → munmap → REQBUFS(0) → close | 0 / -1 |
| `set_camera(cam, w, h, fmt)` | 运行时切换格式，失败自动回滚旧格式 | 0 / -1 |

设计要点：

- **零拷贝**：内核分配的缓冲区直接 mmap 到用户空间，取帧只是拿到一个指针，没有 `read()` 拷贝。
- **必须 `G_FMT` 读回**：`S_FMT` 只是"请求"，硬件可能给不了你要的分辨率和格式，一切以读回值为准。
- **行起点按 `bpl` 计算**：`bytesperline` 硬件对齐后可能大于 `width * 2`，写成 `y * width * 2` 会导致画面错位。
- **失败路径统一回收**：`alloc_and_stream()` 抽出来给 `init_camera` 和 `set_camera` 复用，任何一步失败都自动停流、解除映射、释放队列。

### `image_process.c` —— 图像处理

**`yuyv_to_rgb()`**：YUYV 转紧凑 RGB888。YUYV 每 4 字节 `Y0 U Y1 V` 表示 2 个像素，U/V 被相邻像素共享。

转换用 BT.601 公式，但全部放大 256 倍后用整数乘法 + 右移 8 位还原，避免浮点运算：

```
R = Y + 1.402   × (V - 128)   →  Y + ((359 × e) >> 8)
G = Y - 0.34414 × (U - 128) - 0.71414 × (V - 128)   →  Y - ((88×d + 183×e) >> 8)
B = Y + 1.772   × (U - 128)   →  Y + ((454 × d) >> 8)
```

计算结果必须先 `clamp255()` 夹到 [0,255] 再写入，否则会溢出成错误颜色。

**`red_centroid_x()`**：直接在 YUYV 上做阈值分割，不转 RGB（省一次全帧转换）。

```c
if (V > 150 && U < 130 && Y0 < 110) { sum += x;     n++; }
if (V > 150 && U < 130 && Y1 < 110) { sum += x + 1; n++; }
```

V（红色色度）高、U（蓝色色度）低、Y（亮度）不过曝 → 判定为红色像素。累加 X 坐标求平均得质心，
`n` 即面积。`n == 0` 时返回 -1 表示当前帧没有目标。

### `test_uart.c` —— 串口配置

`uart_cinfiguration(path, baudrate, datebits, paritybits, stopbits)` 封装 POSIX termios 配置，
成功返回 fd，失败返回 -1（统一 `goto fail` 出口，close 只写一次，避免 fd 泄漏）。

配置顺序：参数校验 → open(`O_RDWR|O_NOCTTY`) → `tcgetattr` 读出当前配置 → `cfmakeraw` 清成原始模式
→ 逐项设置波特率 / 数据位 / 校验位 / 停止位 / VMIN-VTIME → `tcsetattr` 写回 → `tcflush` 清残留字节。

几个容易踩的点（代码里都有注释）：

- 必须先 `tcgetattr` 再改，不能 `memset` 造一个全零 termios——`c_cflag=0` 意味着 5 数据位、接收器关闭、波特率 B0。
- `CSIZE` 是掩码，要先 `&= ~CSIZE` 清掉旧值再 `|=` 新值，直接 `|=` 会得到非法组合。
- `B115200` 这类宏的值不是 115200（Linux 内部编码，如 `B115200 == 4098`），只能原样传给 `cfsetispeed`。
- `cfsetispeed` 只是写进内存里的结构体，真正生效靠最后那次 `tcsetattr`——漏了这步就是"代码全对但串口不通"。
- `F_SETFL` 是整体替换而非按位修改，改 `O_NONBLOCK` 必须先 `F_GETFL` 读出来改完再整块写回。

> ⚠️ 函数名 `uart_cinfiguration` 是 `configuration` 的拼写错误，为保持与现有代码兼容未改动。
> 另外 `test_uart.c` 里 `set_baudrate()` 和 `uart_set_nonblock()` 没有在头文件中声明。

---

## 构建与运行

### 依赖

```bash
sudo apt install build-essential
```

需要内核支持 V4L2（`uvcvideo` 驱动，USB 摄像头），以及一个串口设备（USB-TTL 模块）。

### 编译

```bash
make
```

等价于：

```bash
gcc -O2 -g -Wall -Wextra -pthread \
    video_server.c camera.c image_process.c test_uart.c -o video_server
```

### 运行

```bash
./video_server
```

启动后：

```
串口配置成功
端口 8080 已监听, 等待客户端连接...
```

### 客户端连接

```bash
nc 127.0.0.1 8080
```

```
===============
1.点亮led
2.熄灭led
3.查询
0.客户端退出
=================
请输入菜单编号
```

| 输入 | 动作 |
|---|---|
| `1` | 通过串口发 `A\n`，LED 点亮（须先熄灭，否则提示"请先熄灭led"） |
| `2` | 通过串口发 `B\n`，LED 熄灭（须先点亮，否则提示"请先点亮led"） |
| `3` | 返回 `red_x=%d area=%d led=%d frames=%d` |
| `0` | 该客户端断开 |

LED 状态机是有序的：`led_state` 初始为 2（熄灭），只有"熄灭 → 点亮"和"点亮 → 熄灭"两条合法路径。

---

## 串口协议

**参数**：115200 8N1，设备 `/dev/ttyUSB0`（在 `video_server.c` 的 `main()` 里配置）。

**上行（Linux → STM32）**：

| 报文 | 含义 | 触发 |
|---|---|---|
| `A\n` | 点亮 LED | 客户端菜单选 1 |
| `B\n` | 熄灭 LED | 客户端菜单选 2 |
| `X:%d,A:%d,F:%d\n` | 质心 X / 面积 / 累计帧数 | `uart_send_thread`，100ms 轮询，数据变化或跨秒时发送 |

**下行（STM32 → Linux）**：当前版本未使用，程序只写不读。

### 配套下位机

STM32F103C8T6 端接收上述报文：解析 `A`/`B` 控制 PC13 上的 LED，
解析 `X:,A:,F:` 在 0.96 寸 SSD1306 OLED 上显示质心坐标、面积、帧计数和链路状态。
下行方向留空，后续要加 STM32 回执只需在 `handle_client` 里补 `read(uart_fd, ...)`。

---

## 硬件连接

```
PC (Linux)                          STM32F103C8T6
┌────────────────┐                  ┌──────────────┐
│ /dev/video0    │◄── USB 摄像头     │              │
│                │                  │  PC13  LED   │
│ /dev/ttyUSB0   │   USB-TTL        │  PA9   TX    │
│           TXD  ├─────────────────►│  PA10  RX    │
│           RXD  │◄─────────────────┤              │
│           GND  ├──────────────────┤  GND         │
└────────────────┘   115200 8N1     │  PB6   SCL   │── OLED
                                    │  PB7   SDA   │
                                    └──────────────┘
```

USB-TTL 与 STM32 必须**共地**，TX/RX 交叉连接。

---

## 已知问题与改进方向

- **函数名拼写**：`uart_cinfiguration` 应为 `uart_configuration`；`test_uart.h` 未声明 `set_baudrate` / `uart_set_nonblock`。
- **LED 状态无回执**：状态机依赖"串口写入成功"来推进，STM32 实际是否执行成功未验证；下行通道留空可补。
- **`handle_client` 未限制并发**：每客户端一线程且 `pthread_detach`，没有连接数上限。
- **阈值硬编码**：`red_centroid_x` 的 `V>150 && U<130 && Y<110` 写死在代码里，换光照需改源码；可抽成可配置参数。
- **仅支持 YUYV**：`capture_thread` 里 `cam.pixfmt == V4L2_PIX_FMT_YUYV` 才计算质心，MJPEG 帧会被跳过。
- **`main()` 末尾的 `close()` 不可达**：`while(1)` 永不退出，程序只能被信号终止；`uninit_camera()` 也没有被调用（进程退出由 OS 回收资源）。
- **缺少 `.gitignore`**：`video_server` 编译产物不应提交。

---

## 许可

课程学习用途。
