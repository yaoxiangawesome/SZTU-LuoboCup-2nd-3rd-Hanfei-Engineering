# 串口通信入门：MaixCAM Lite 和电控怎么通信

> 写给完全没接触过串口的同学。
> 第 0~5.3 节和第 6~10 节**只依据 Maix 官方文档**整理：引脚、电压、波特率、
> API、读写规则、官方字符协议示例。
>
> 官方没有规定“你们队具体发什么命令”。本队已经约定好的业务帧
> （视觉 → 电控，固定 11 字节）见 **§5.4**，规范原文在
> [`../README.md` §2.12](../README.md#212-和电控的-uart已定协议)。
> 本文其余部分只讲官方支持怎么收发字节。

---

## 0. 一句话理解串口

串口就是**两根数据线 + 一根地线**，双方按约定的速度，一次一个字节地传数据。

```text
MaixCAM Lite                    电控主控
   TX  ────── 发数据 ─────────►  RX
   RX  ◄───── 收数据 ──────────  TX
   GND ────── 共地 ────────────  GND
```

记住四句话：

1. **TX 是嘴，RX 是耳朵**；
2. **一方的 TX 接另一方的 RX**（交叉接）；
3. **双方必须共地**（GND 接 GND）；
4. **双方波特率必须一样**（官方推荐 115200）。

---

## 1. 先认识几个词

| 词 | 大白话 |
| --- | --- |
| `TX` | 发送脚，数据从这里出去 |
| `RX` | 接收脚，数据从这里进来 |
| `GND` | 地线，双方必须接在一起，否则电平没有共同参考 |
| 波特率 | “说话速度”，双方必须一致；官方推荐 **115200** |
| `8N1` | 8 个数据位、无校验、1 个停止位；双方都设成 **115200 8N1** |
| TTL | 电平标准；MaixCAM 是 **3.3 V TTL**，不能直接接 5 V |
| 帧 | 一次完整消息，比如官方示例 `$10,20,20*` |
| 校验值 | 收方自己算一遍，和发来的值比对，防止传错 |

> 你不需要会配置寄存器。电控那边只要把串口设成 **115200 8N1**，
> MaixCAM 这边用官方 API 打开 `/dev/ttyS1`，双方就能收发字节。

---

## 2. 接线：只接三根线

### 2.1 最常用的接法

```text
MaixCAM Lite                    电控主控
   A19 (UART1_TX) ────────────►  RX
   A18 (UART1_RX) ◄────────────  TX
   GND ────────────────────────  GND
```

- MaixCAM 的 **TX 接电控的 RX**；
- MaixCAM 的 **RX 接电控的 TX**；
- **GND 必须接在一起**；
- 只接 TX/GND 也能单方面发送，但双向通信需要三根都接。

### 2.2 官方引脚表（MaixCAM / MaixCAM-Pro）

| UART | TX | RX | 设备路径 | 说明 |
| --- | --- | --- | --- | --- |
| UART0 | A16 | A17 | `/dev/ttyS0` | 系统日志/终端口，不建议传业务数据 |
| **UART1** | **A19** | **A18** | **`/dev/ttyS1`** | **官方推荐用于自定义通信** |

官方文档还提醒：

- 信号是 **3.3 V TTL**；对方是 5 V TTL 时必须加电平转换；
- UART0 的 A16 是启动模式检测脚，**开机时不能被拉低**，否则可能无法开机；
- UART0 会输出系统启动日志，不适合传业务数据；
- Type-C 正反插可能导致 RX/TX 交换（USB/UART0 场景），接线前先确认；
- 非默认串口引脚，必须先用 `pinmap` 把引脚功能设成 UART。

### 2.3 关于 MaixCAM Lite

官方 UART 页面只写了 **MaixCAM / MaixCAM-Pro** 的 A19/A18。
MaixCAM Lite 在官方文档里是“无屏幕版 MaixCAM”，**没有单独的 Lite UART 引脚页**。

所以：

- A19/A18 是 **MaixCAM 系列的预期映射**，大概率 Lite 也是同一块核心板；
- 但**不能把它当成 Lite 已官方确认**；
- 上电前先看板上丝印，或者用 `pinmap` 查/设引脚功能；
- 不要照抄 MaixCAM2 的引脚（MaixCAM2 是 B0/B1、A21/A22，完全不一样）。

### 2.4 3.3 V 和 5 V

- MaixCAM 是 **3.3 V TTL**；
- 电控如果是 5 V 单片机，RX/TX 不能直接接，需电平转换模块；
- 不确定就先只接 **GND + MaixCAM TX → 电控 RX**，用万用表/示波器确认电平；
- 不要把 5 V 信号灌进 MaixCAM。

---

## 3. MaixCAM 侧：打开串口、收发

### 3.1 先设引脚功能

UART1 的 A19/A18 不是默认串口功能，必须先 `pinmap`。

**Python（MaixPy）**：

```python
from maix import uart, pinmap, err

err.check_raise(pinmap.set_pin_function("A19", "UART1_TX"), "set TX failed")
err.check_raise(pinmap.set_pin_function("A18", "UART1_RX"), "set RX failed")

serial = uart.UART("/dev/ttyS1", 115200)
```

**C++（MaixCDK）**：

```cpp
#include "maix_uart.hpp"
#include "maix_pinmap.hpp"

using namespace maix;
using namespace maix::peripheral;

err::check_raise(pinmap::set_pin_function("A19", "UART1_TX"), "set TX failed");
err::check_raise(pinmap::set_pin_function("A18", "UART1_RX"), "set RX failed");

uart::UART serial("/dev/ttyS1", 115200);
```

> `pinmap` 只需要在打开串口前设一次。
> 如果已经手动配置过，程序里可以跳过，避免重复设置报错。

### 3.2 发送

**Python**：

```python
serial.write_str("$10,20,20*\n")
serial.write(b"\x01\x02\x03")   # 二进制
```

**C++**：

```cpp
serial.write_str("$10,20,20*\n");
serial.write(buf, len);
```

`write` 返回实际发送的字节数；负数表示错误（`-err.Err`）。
发中文要先编码成 UTF-8，但**协议字段建议全部用 ASCII**，调试最省事。

### 3.3 接收

**Python**：

```python
data = serial.read()              # len=-1, timeout=0：有就返回，没有立刻返回 b''
data = serial.read(len=10, timeout=1000)  # 等 10 字节或 1 秒
```

**C++**：

```cpp
uint8_t buf[128];
int n = serial.read(buf, sizeof(buf), -1, 0);  // timeout=0：非阻塞
if (n > 0) {
  // buf[0..n-1] 是新收到的字节
}
```

超时参数很重要：

| `timeout` | 行为 |
| --- | --- |
| `0` | 立即返回，有数据就拿，没有就返回 0 |
| `> 0` | 最多等这么多毫秒 |
| `-1` | 一直等，直到收到要求的数据量 |

**主循环里不要用 `-1` 死等**，否则相机会卡住。用 `timeout=0` 非阻塞读，
或者用回调。

### 3.4 回调方式（可选）

```python
def on_received(serial, data):
    print("收到:", data)

serial.set_received_callback(on_received)
```

官方文档明确说明：

- 回调在**另一个线程**里执行；
- **设置了回调就不要再调用 `read()`**，否则会读取出错；
- 回调里不要做太重的计算，尽快返回。

C++ 也有 `set_received_callback`，规则相同。

### 3.5 设备路径怎么找

`/dev/ttyS0`、`/dev/ttyS1` 是 **Linux 给串口硬件起的文件名**。
`/dev` 是设备目录，程序想用串口，就去打开对应的文件：

```text
打开 /dev/ttyS1  = 打开 UART1 这个串口
写这个文件       = 往串口发字节
读这个文件       = 从串口收字节
```

它不是普通文件：写进去不会存到磁盘，内容直接变成引脚上的电信号。

- 编号对应硬件 `UART0`、`UART1`……，**不是引脚名**；引脚 A19/A18 要先用 `pinmap`
  复用成 UART1，见 §3.1；
- MaixCAM 的 UART0（`/dev/ttyS0`）是系统启动日志/终端口，不建议传业务数据；
- UART1（`/dev/ttyS1`）才是给用户自定义通信用；
- 电脑上的 USB-TTL 一般显示成 `/dev/ttyUSB0`（Linux）或 `COM3`（Windows），
  道理一样，只是名字不同；
- `tty` 是“电传打字机”（teletypewriter）的历史缩写，沿用到现在；
- 同一个串口同一时间只能被一个程序打开，被占用时打开会失败。

```python
from maix import uart
print(uart.list_devices())
```

一般路径就是 `/dev/ttyS0`、`/dev/ttyS1`……
如果手动 `pinmap` 后列表里没看到，也可以直接用 `/dev/ttyS1` 试打开。

---

## 4. 电控侧：它其实只做三件事

电控主控（STM32、Arduino、ESP32 等）不需要懂 MaixCAM 的内部，只需要：

1. **串口参数一致**：115200、8 数据位、无校验、1 停止位（8N1）；
2. **接线正确**：TX/RX 交叉、GND 共地、3.3 V 电平；
3. **按约定解析字节流**：找帧头、帧尾、拆字段、校验。

### 4.1 电控串口初始化

以常见 MCU 为例，配置成：

```text
波特率：115200
数据位：8
校验：None
停止位：1
流控：None
```

接收建议用**中断或 DMA + 环形缓冲**，不要在中断里做复杂解析。
主循环里再从环形缓冲取数据、找完整帧。

### 4.2 为什么不能直接发一串数字

串口是**字节流**，没有“消息边界”。你发两次 `10,20`，对方可能收到：

```text
10,2010,20
```

也可能一次只收到 `10,`，下一次才收到 `20`。
所以必须约定：

- **帧头**：`$`，表示一帧开始；
- **帧尾**：`*`，表示一帧结束；
- 中间用逗号分隔字段；
- 最后加**校验值**，防止传错。

这是 Maix 官方文档里的“字符协议”思路。

---

## 5. 官方字符协议示例

### 5.1 官方示例

官方文档给的例子是：

```text
$10,20,20*
```

含义：

| 部分 | 内容 |
| --- | --- |
| 帧头 | `$` |
| 字段 1 | `10` |
| 字段 2 | `20` |
| 校验值 | `20` |
| 帧尾 | `*` |

### 5.2 官方校验值算法

官方示例的规则：

> 把帧头到最后一个逗号之前的字符，逐字节求和，再对 255 取余。

对 `$10,20`：

```text
'$' + '1' + '0' + ',' + '2' + '0' = 275
275 % 255 = 20
```

所以发送：

```text
$10,20,20*
```

C 代码：

```c
uint8_t checksum_sum(const char *frame) {
    uint32_t sum = 0;
    for (const char *p = frame; *p != '\0'; ++p) {
        sum += (uint8_t)(*p);
    }
    return (uint8_t)(sum % 255);
}

void send_frame(int x, int y) {
    char body[32];
    snprintf(body, sizeof(body), "$%d,%d", x, y);
    printf("%s,%u*\n", body, checksum_sum(body));
    fflush(stdout);
}
```

### 5.3 具体发什么内容

官方只规定了“怎么包帧、怎么算校验”，**没有规定你们必须发哪些字段**。

所以：

- `x`、`y` 可以换成你们需要的字段；
- 字段含义、顺序、取值范围，由视觉和电控双方写一份自己的约定；
- 双方必须使用同一份约定，改字段时一起改；
- 本队的业务命令见 §5.4，规范原文在
  [`../README.md` §2.12](../README.md#212-和电控的-uart已定协议)。

### 5.4 本队已约定的帧：视觉 → 电控（11 字节，50 ms 心跳）

**这不是官方协议，是队内约定。** 以
[`../README.md` §2.12](../README.md#212-和电控的-uart已定协议) 为准；
本节只是给电控同学看的速查表。

```text
AA 55 | type | x(2B) | y(2B) | conf | light | plate | chk
 0  1     2     3..4     5..6     7      8       9      10
```

| 字段 | 取值 | 含义 |
| --- | --- | --- |
| `AA 55` | 固定 | 帧头 |
| `type` | 0~8 | 0=本帧没有积木；1~8=积木类别 |
| `x` / `y` | uint16 **小端** | 积木框中心像素坐标；`type=0` 时填 0 |
| `conf` | 0~100 | `type` 目标可信度；`type=0` 时填 0 |
| `light` | 0~3 | 0=未知 1=红 2=绿 3=黄 |
| `plate` | 0~3 | 0=未识别 1/2/3=号码牌 |
| `chk` | 0~255 | **前 10 字节累加 `& 0xFF`** |

必须记住的四点：

1. **小端**：`x=640` 发 `80 02`，不是 `02 80`。
2. **校验算法和官方示例不同**：这里是前 10 字节（含 `AA 55`）累加取低 8 位，
   不是官方 `$...*` 的 `% 255`，也不是 XOR。
3. **每 50 ms 必须发**；没有目标就发全 0 心跳，不能停：
   `AA 55 00 00 00 00 00 00 00 00 FF`。
4. **`plate` 由电控锁存**最后一次非 0 值，作为路线。

电控 → 视觉只有一个命令：**两字节 `AA 02`**；电控会连发 3 次防丢，
视觉收到第一次就从号码牌阶段切到红绿灯阶段，后续两次忽略。
方向相反，不要和上面的 11 字节帧混在一起。

三个可直接使用的测试向量（电控单测就抄这三行）：

| 场景 | 整帧 HEX | 应解析出 |
| --- | --- | --- |
| 全 0 心跳 | `AA 55 00 00 00 00 00 00 00 00 FF` | type=0 x=0 y=0 conf=0 light=0 plate=0 |
| 普通目标 | `AA 55 01 80 02 68 01 5A 01 02 48` | type=1 x=640 y=360 conf=90 light=1 plate=2 |
| 字节序测试 | `AA 55 01 34 12 78 56 32 02 03 4B` | type=1 x=4660 y=22136 conf=50 light=2 plate=3 |

第三行如果电控打印出 `x=13330`、`y=30840`，就是按大端解析了。
**大端解析时校验值仍然对得上**（累加与字节顺序无关），
所以必须用 x/y 数值和范围检查来抓字节序错误。

C++ 程序还没编出来时，可以直接在 MaixCAM 上跑
[`selftest_sender.py`](selftest_sender.py)（只用于联调，不是正式代码）：

```bash
python3 selftest_sender.py              # 每 2 s 轮换三个测试向量
python3 selftest_sender.py --heartbeat  # 只发全 0 心跳
```

---

## 6. 联调：从零到能通信

> 这一节用官方 `$...*` 示例讲通用流程，方便先确认线、引脚、电平没问题。
> 本队实际联调时，第 1 步之后直接按 §5.4 的 11 字节帧做，
> 完整步骤见 [`../README.md` §2.12.6](../README.md#2126-联调步骤与测试向量)。

### 第 1 步：只接 TX 和 GND，确认 MaixCAM 能发

先不接电控 TX，避免双方都在发。

```text
MaixCAM A19 (TX) ──► USB-TTL 的 RX
MaixCAM GND      ──  USB-TTL 的 GND
```

MaixCAM 程序发官方示例：

```text
$10,20,20*
```

电脑串口助手设 **115200 8N1**，能看到 `$10,20,20*`，说明 MaixCAM 的 TX、引脚、
波特率都对了。

> USB-TTL 一定要选 **3.3 V** 电平；不要用 5 V。

### 第 2 步：接上电控 TX，确认 MaixCAM 能收

```text
电控 TX ──► MaixCAM A18 (RX)
GND     ──  GND
```

电控发同样的官方示例：

```text
$10,20,20*
```

MaixCAM 收到后可以原样回一行，确认双向链路通了：

```text
$10,20,20*
```

### 第 3 步：故意发错校验值

电控发：

```text
$10,20,21*
```

MaixCAM 应该**忽略**，因为 `$10,20` 的校验值应该是 `20`。
如果它接受了，说明校验逻辑没做对。

### 第 4 步：确认丢字节/粘包时能重新同步

串口是流式传输，可能一次收到半帧，也可能收到两帧粘在一起。
接收方应该：

- 从 `$` 开始收集；
- 收到 `*` 才算一帧结束；
- 校验失败就丢弃，继续找下一个 `$`。

---

## 7. 电控侧解析伪代码

不要在 UART 中断里做字符串解析。推荐：

1. 中断/DMA 把字节塞进环形缓冲；
2. 主循环从缓冲取字节；
3. 用状态机找 `$` 和 `*`；
4. 校验、拆字段、执行。

```c
// 简化版，只表达状态机思路
enum { WAIT_HEADER, IN_FRAME } state = WAIT_HEADER;
char line[64];
int len = 0;

void on_byte(uint8_t b) {
    if (state == WAIT_HEADER) {
        if (b == '$') {
            state = IN_FRAME;
            len = 0;
        }
        return;
    }

    if (b == '*') {
        line[len] = '\0';
        parse_frame(line);       // 校验 + 拆字段
        state = WAIT_HEADER;
        return;
    }

    if (len < (int)sizeof(line) - 1) {
        line[len++] = (char)b;
    } else {
        state = WAIT_HEADER;     // 太长，丢弃
    }
}
```

`parse_frame` 做三件事：

1. 按逗号拆出字段；
2. 对 `$` 到最后一个逗号之前的字符求和 `% 255`，和收到的校验值比较；
3. 校验通过后，再按你们自己的字段约定处理。

---

## 8. 常见坑

| 现象 | 常见原因 | 解决 |
| --- | --- | --- |
| 完全收不到 | TX/RX 没交叉 | 一方 TX 接另一方 RX |
| 收到乱码 | 波特率不一致 | 双方都设 115200 8N1 |
| 时好时坏 | 没共地 | GND 必须接在一起 |
| 一接就复位/烧片 | 5 V 灌进 3.3 V | 加电平转换，确认电压 |
| 发得出去收不到 | 忘了 `pinmap` | A19/A18 设为 UART1 |
| 打不开 `/dev/ttyS1` | 引脚被别的功能占用 | 查 pinmap；换 UART；确认没被其他程序占用 |
| 数据被截断 | 用阻塞 `read` 卡住主循环 | `timeout=0` 非阻塞 + 行缓冲 |
| 回调模式读出错 | 同时用了 `read()` | 二选一，不能混用 |
| 偶尔少一帧 | 串口是流式，正常 | 用 `$...*` 帧头帧尾重新同步 |
| 校验值老是对不上 | 校验范围搞错 | 只对 `$` 到最后一个 `,` 之前求和 |
| 中文乱码 | 编码/字节问题 | 协议字段全部用 ASCII |
| 电控收到半帧 | 一次 read 不代表一帧 | 累积到 `*` 或固定长度再解析 |
| 本队 11 字节帧的 x 解析成上万 | 字节序反了 | 双方都按小端；用 §5.4 的测试向量验证 |
| 本队 11 字节帧校验老是对不上 | 用了官方 `% 255` 或 XOR | 前 10 字节（含 `AA 55`）累加 `& 0xFF` |
| 目标消失后电控还收到目标 | 视觉发了旧值 | 快照 200 ms 未更新必须强制发全 0 |
| 视觉运行一段时间后电控不再更新 | 只在有目标时发帧 | 必须 50 ms 心跳不停发 |

---

## 9. 官方事实

| 内容 | 官方文档 |
| --- | --- |
| UART1 = A19(TX)/A18(RX)，`/dev/ttyS1` | UART 文档（MaixCAM/Pro） |
| UART0 = A16/A17，系统日志口，不建议业务使用 | UART 文档 |
| 3.3 V TTL、共地、TX/RX 交叉 | UART 文档 |
| 115200 8N1，MaixCAM/Pro 只验证 115200 可靠 | UART 文档 |
| `pinmap`、`uart.UART`、`read/write`、回调规则 | UART 文档 / MaixCDK API |
| 字符协议用 `$...*` 包帧 | UART 文档 |
| 官方校验示例：求和 % 255 | UART 文档 |
| MaixCAM Lite 的 A19/A18 | 官方无单独 Lite 引脚页；按 MaixCAM 系列，需实物确认 |

---

## 10. 参考资料

- MaixPy UART 官方文档（中文）：
  [https://wiki.sipeed.com/maixpy/doc/zh/peripheral/uart.html](https://wiki.sipeed.com/maixpy/doc/zh/peripheral/uart.html)
- MaixPy UART 官方文档（英文）：
  [https://wiki.sipeed.com/maixpy/doc/en/peripheral/uart.html](https://wiki.sipeed.com/maixpy/doc/en/peripheral/uart.html)
- MaixCDK UART C++ API：
  [https://wiki.sipeed.com/maixcdk/api/maix/peripheral/uart.html](https://wiki.sipeed.com/maixcdk/api/maix/peripheral/uart.html)
- MaixCAM 无屏幕版快速开始：
  [https://wiki.sipeed.com/maixpy/doc/zh/README_no_screen.html](https://wiki.sipeed.com/maixpy/doc/zh/README_no_screen.html)
- MaixCAM 硬件规格：
  [https://wiki.sipeed.com/hardware/zh/maixcam/maixcam.html](https://wiki.sipeed.com/hardware/zh/maixcam/maixcam.html)

---

> 官方只规定“怎么收发字节”和“字符协议的基本格式”。
> 具体命令里有哪些字段、每个字段什么意思，需要视觉和电控双方自己约定，
> 并保证两边使用同一份定义。
>
> 本队已约定的是 **11 字节二进制帧、50 ms 心跳**，见 §5.4；
> 规范原文和联调步骤在 [`../README.md` §2.12](../README.md#212-和电控的-uart已定协议)。
