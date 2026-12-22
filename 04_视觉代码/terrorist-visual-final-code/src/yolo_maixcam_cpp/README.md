# YOLO 两阶段识别 · MaixCAM Lite 无屏 C++ 版

> **当前实现：号码牌 → 红绿灯 两阶段，代码已落地在 `main/src/`。**
>
> - 号码牌模型：`/root/model/numdetect.mud`（YOLO11，类别 `digit_1/2/3`）
> - 红绿灯模型：`/root/model/lightdetect.mud`（YOLO11，类别 `red/green/yellow`）
> - 启动默认跑号码牌；电控发 `AA 02`（会连发 3 次防丢），视觉**收到第一次**
>   就切到红绿灯，后续两次忽略，此后发给电控的 `plate` 字段固定为 0。
> - **建筑区不再识别**：11 字节帧里的 `type` / `x` / `y` / `conf` 恒为 0。
> - 号码牌阶段 `light=0`；红绿灯阶段 `plate=0`；没有当前帧结果时对应字段为 0。
> - 视觉 → 电控仍是 §2.12 的 11 字节帧、50 ms 心跳，不受阶段切换影响。
>
> 下文 §1~§3 中“三个模型 / 建筑区”的内容是历史方案，部署行为以本节和实际代码为准。

> **历史方案（三阶段）如下，仅保留训练与转换流程作参考。**
>
> - 号码牌模型：`digit_1` / `digit_2` / `digit_3`
> - 红绿灯模型：`red` / `green` / `yellow`
> - 建筑区模型：`building_area`
>
> 三个阶段顺序执行：**号码牌 → 红绿灯 → 建筑区**。
> C++ 程序启动时加载 3 个 `.mud`，每帧只运行当前阶段的那一个模型。
> 设备烧录、联网、SSH、MaixVision 不在本文范围；默认你能把编译产物放到设备上运行。

---

## 0. 固定目标

### 0.1 输入输出

| 项目 | 内容 |
| --- | --- |
| 输入 | MaixCAM / MaixCAM Lite 相机的一帧 RGB 图像 |
| 运行时 | MaixCDK C++ 可执行文件，运行在 MaixCAM Lite 上 |
| 模型 | 3 个独立的 `.mud` + `.cvimodel` |
| 输出 | SSH 终端逐行打印识别结果；默认只在结果变化时打印 |
| 显示 | **不初始化 display**；无屏版没有屏幕 |
| 下游 | 视觉→电控固定 **11 字节二进制帧，50 ms 心跳**，格式见 §2.12 |

### 0.2 两个阶段

| 阶段 | 模型 | 类别 | 终端输出 |
| --- | --- | --- | --- |
| `kPlate` | `/root/model/numdetect.mud` | `digit_1/2/3` | `1` / `2` / `3` |
| `kLight` | `/root/model/lightdetect.mud` | `red/green/yellow` | `红` / `绿` / `黄` |

建筑区不做识别；`type/x/y/conf` 恒为 0。

### 0.3 终端输出

```text
[YOLO] ts=123456789012 ns frame=42 task=plate label=2 conf=0.93 box=(512,301,91,91) detect=18ms fps=29.4
[YOLO] ts=123456889012 ns frame=43 task=light label=green conf=0.88 box=(640,120,60,60) detect=17ms fps=29.1
```

- `ts` 用 `time::ticks_us() * 1000`，单调时间，不是 UTC；
- `frame` 自己递增；
- `task` 是 `plate` / `light`；
- `label` 用模型里的英文类别名，终端再映射成 `1` / `红`；
- 默认只在 **3 帧投票确认且标签变化** 时打印；
- `--verbose` 时每帧打印。

### 0.4 验收目标

- 号码牌连续 **20 次**识别正确；
- 红绿灯连续 **20 次**颜色正确；
- 建筑区能稳定输出中心/偏移，对准成功率按电控要求验收；
- 非目标画面（红色积木、红色标识、空画面、未点亮灯牌）不误报；
- 单帧总耗时 **< 50 ms**；
- 连续运行 **5 分钟**不崩溃、不泄漏、FPS 不持续下降；
- 程序里没有写死数字/路线/灯色，全部来自当前帧的模型输出。

### 0.5 不在本文范围

- 串口控车（运动控制）和油门/刹车策略；
- UART 的引脚/电平/波特率/官方 API 见 [`uart/README.md`](uart/README.md)；
- 电控→视觉的阶段命令尚未约定；本版只固定视觉→电控方向，见 §2.12.7；
- 相机标定、ROS、上位机通信；
- 屏幕显示、图片推流；
- 在设备上训练模型（训练在 PC 上做）。

---

## 1. 三个模型与标注

### 1.1 固定 3 个模型

| 模型 | 类别 | 用途 |
| --- | --- | --- |
| `plate_yolo11.mud` | `digit_1` / `digit_2` / `digit_3` | 号码牌数字 |
| `light_yolo11.mud` | `red` / `green` / `yellow` | 隧道红绿灯颜色 |
| `building_yolo11.mud` | `building_area` | 建筑台位置 |

为什么固定 3 个：

- 三个阶段顺序出现，同一时刻只需要一个模型；
- 每个模型只有 1~3 类，数据平衡、训练、调阈值都更容易；
- 更新建筑区模型不会影响已经稳定的号码牌/红绿灯模型；
- 1 TOPS 只承担当前模型，算力可控。

**每帧只跑当前阶段的一个模型。** 三个模型每帧都跑，1 TOPS 扛不住。

### 1.2 号码牌标注

- 框住 **8×8 点阵区域**，不是外壳、不是支架；
- 类别 = 当前数字：`digit_1` / `digit_2` / `digit_3`；
- 未点亮、没有数字、只亮一部分的牌：不标框，作为负样本；
- 一张图里有多块牌，就标多个框；
- 裁剪 ROI 时外扩 10%~20%，保证暗灯珠和边框进入后续处理。

### 1.3 红绿灯标注

- 框住 **当前点亮的那颗灯**，类别 = `red` / `green` / `yellow`；
- 未点亮的灯、整块灯板、红色积木、红色标识：不标目标，作为负样本；
- 如果灯珠太小、框不稳，改为“框整块灯板，类别 = 当前灯色”；
- **两种标法不要混用**，否则模型学到的框语义不一致。

### 1.4 建筑区标注

- 建筑台是边长 **100 mm** 的正方形（`docs/视觉组任务说明.md` §5.2）；
- 单独一个模型、一个类别 `building_area`，框住台面本身；
- 负样本：地板砖、其他方形标记、转运区、空地面；
- YOLO 框只给粗中心；要输出 `dx_mm/dy_mm`，还需要在框内做角点/轮廓细化，
  再结合相机标定换算毫米；不要指望 bbox 中心直接达到 10 mm 精度；
- 赛规里建筑区是选做，但本项目按第三阶段固定实现；**P0 稳定前不投入**。

### 1.5 类别顺序

类别名和顺序一旦训练就固定，`.mud` 和 C++ 代码必须一致。

```text
plate_yolo11:
  0: digit_1
  1: digit_2
  2: digit_3

light_yolo11:
  0: red
  1: green
  2: yellow

building_yolo11:
  0: building_area
```

终端映射：

| 模型 label | 终端显示 |
| --- | --- |
| `digit_1` | `1` |
| `digit_2` | `2` |
| `digit_3` | `3` |
| `red` | `红` |
| `green` | `绿` |
| `yellow` | `黄` |
| `building_area` | `建筑区` |

### 1.6 规则红线

- 不能把数字、路线、灯色写死在程序里（规则 §7.7）。
- 模型输出必须来自当前帧；不能根据场地位置固定选路。
- 不确定时输出 `UNKNOWN` / 不输出，不要 `argmax` 硬猜。
- 类别顺序、模型文件、训练数据来源要记录在 README 或 `docs/`。

---

## 2. C++ 运行时架构

### 2.1 目录规划

后续在 `src/yolo_maixcam_cpp/` 下创建 MaixCDK 工程：

```text
src/yolo_maixcam_cpp/
├── app.yaml
├── main/
│   ├── CMakeLists.txt       # 末尾必须有 register_component()
│   ├── Kconfig
│   └── src/
│       ├── main.cpp         # 相机、主循环、阶段切换、投票
│       ├── yolo_runner.hpp/.cpp   # 一个模型的加载和推理
│       ├── uart_link.hpp/.cpp     # 11 字节帧 + 50 ms 心跳 + 收 AA 02 命令
│       └── serial_port.hpp/.cpp   # termios 串口收发
├── uart/
│   ├── README.md            # 串口官方事实入门 + §5.4 队内协议速查
│   └── selftest_sender.py   # 联调用 MaixPy 测试帧发送器（非正式代码）
├── datasets/                # 本地训练数据（不入库）
├── .gitignore
└── README.md
```

职责：

- `YoloRunner`：只负责**一个**模型的加载和推理，不碰相机、不打印；
- `UartLink`：持有最新识别快照，按 50 ms 绝对时刻编码并发送 11 字节帧，
  同时非阻塞接收电控的 `AA 02` 命令；只管“收发字节”，不懂识别；
- `SerialPort`：termios 打开 `/dev/ttyS1`，只做字节读写；
- `main.cpp`：相机、主循环、两阶段切换、3 帧投票，把结果 `publish()` 给 `UartLink`；
- 建筑区模型和 `StageController`/`ModelBank` 当前不需要：只有两个阶段，
  切换只发生一次，状态直接放在 `main.cpp` 里更直观。

符合仓库要求：一个类只做一件事，不用继承/虚函数/复杂模板。

### 2.2 数据流

```text
camera::Camera.read()
        │
        ▼
   image::Image*
        │
        ▼
 StageController::stage()
        │
        ▼
 ModelBank::get(stage)  →  当前阶段的 YoloRunner
        │
        ▼
   runner.detect(img)
        │
        ▼
   选 score 最大的目标
        │
        ▼
   label / score / box
        │
        ▼
 ResultPrinter（3 帧投票）
        │
        ├──────────────► 终端 log::info / printf
        │
        └──────────────► UartLink::publish(snapshot)
                               │
                        50 ms 心跳线程（独立）
                               │
                               ▼
                        UART → 电控（§2.12）
```

- 3 个模型启动时加载一次，不要每帧 `load()`；
- `detect()` 内部按 `FIT_CONTAIN` 缩放到模型输入尺寸，检测框坐标会映射回原图；
- 不需要 `warpPerspective`，也不需要把图存盘。

### 2.3 MaixCDK API 对照

| 需求 | API |
| --- | --- |
| 打开相机 | `camera::Camera(width, height, image::Format::FMT_RGB888, nullptr, fps)` |
| 读帧 | `image::Image *img = cam.read();` |
| 加载模型 | `nn::YOLO11 detector(model_path, dual_buff);` |
| 推理 | `nn::Objects *objs = detector.detect(*img, conf_th, iou_th);` |
| 结果字段 | `obj->x` / `y` / `w` / `h` / `class_id` / `score` |
| 类别名 | `detector.labels[obj->class_id]` |
| 时间 | `time::ticks_us()`、`time::fps()` |
| 退出 | `app::need_exit()`；`SIGINT` 时 `app::set_exit_flag(true)` |
| 日志 | `log::info(...)` |
| 错误 | `err::check_raise(...)`、`CATCH_EXCEPTION_RUN_RETURN` |

模型类要和 `.mud` 的 `model_type` 一致：

- `model_type = yolo11` → `nn::YOLO11`
- `model_type = yolov8` → `nn::YOLOv8`
- `model_type = yolov5` → `nn::YOLOv5`

### 2.4 核心调用链

```cpp
nn::YOLO11 detector("", true);
detector.load("/root/model/numdetect.mud");

camera::Camera cam(1280, 720, detector.input_format(), nullptr, 30);

int read_failures = 0;

while (!app::need_exit()) {
  image::Image *img = nullptr;
  try {
    img = cam.read();
  } catch (std::exception &e) {
    log::error("camera read failed: %s", e.what());
    img = nullptr;
  }

  if (!img) {
    // 单帧失败：计数 + 短暂等待 + 重试，不直接退出
    ++read_failures;
    time::sleep_ms(10);
    continue;
  }
  read_failures = 0;

  uint64_t t0 = time::ticks_us();
  nn::Objects *objs = detector.detect(*img, 0.45f, 0.45f);
  uint64_t detect_us = time::ticks_us() - t0;

  // 遍历 objs，选 score 最大的目标
  // 读取 obj->x/y/w/h/class_id/score
  // label = detector.labels[obj->class_id]

  delete objs;
  delete img;
}
```

实际程序用 `ModelBank` 按阶段取 `detector`，不是固定一个模型。

#### 相机读失败怎么处理

`cam.read()` 返回 `nullptr` 不等于“程序该退出”。分三级处理：

1. **单帧失败**：`++read_failures`，`sleep_ms(10)`，`continue`。
   不输出识别结果，也不沿用上一帧。
2. **连续失败达到 `kReopenAfterFailures`（例如 5 次）**：
   尝试 `cam.close()` 后重新 `open()`，或者重建 `Camera`；
   重开成功就清零计数。
3. **连续失败达到 `kMaxReadFailures`（例如 30 次），或重开也失败**：
   - 如果有 supervisor（systemd / Launcher / 开机自启）负责重启：
     打印错误、给下游发 `FAULT` 或 `LOST`，然后 `return 1`，
     让 supervisor 把进程拉起来；
   - 如果没有 supervisor：
     **不要退出后装死**。保持重试（可以退避到 1 s），
     同时持续输出 `valid=false` / `FAULT`，让下游按超时停车；
   - 无论哪种情况，都不要继续输出上一帧的识别结果。

为什么仓库现有 demo 写成“连续失败就退出”：相机断线/驱动崩溃时，
继续空转既没有有效输出，又会刷日志；退出交给 supervisor 重启，
是嵌入式程序的常见做法。**但前提是真的有 supervisor。**
没有 supervisor 时，退出等于永久失效，所以应该继续重试并报故障。

> 结论：**单帧失败绝对不退；连续失败先尝试重开相机；实在恢复不了才报故障。
> 退不退进程，取决于有没有上层负责重启。**

### 2.5 YoloRunner、ModelBank 与 StageController

单个模型的最小接口：

```cpp
struct Detection {
  bool valid = false;
  int class_id = -1;
  std::string label;
  float score = 0.0f;
  int x = 0, y = 0, w = 0, h = 0;
};

class YoloRunner {
 public:
  bool load(const std::string &model_path);
  bool detect(image::Image &img, float conf_th, float iou_th, Detection &out);
  const std::vector<std::string> &labels() const { return detector_.labels; }

 private:
  nn::YOLO11 detector_;
};
```

`detect()` 内部：

1. `nn::Objects *objs = detector_.detect(img, conf_th, iou_th);`
2. 遍历 `objs`，选 `score` 最大的目标；
3. 把 `x/y/w/h/class_id/score` 和 `labels[class_id]` **拷贝**到 `Detection`；
4. `delete objs;`
5. 没有目标就 `out.valid = false; return false;`

不要返回指向 `objs` 内部的指针：`delete objs` 之后就悬空了。

3 个模型固定由 `ModelBank` 管理：

```cpp
enum class Stage { kPlate, kLight, kBuild };

class ModelBank {
 public:
  bool load_all();                 // 启动时加载 3 个模型
  bool has(Stage stage) const;
  YoloRunner &get(Stage stage);    // 只返回引用，不重复加载

 private:
  std::array<std::unique_ptr<YoloRunner>, 3> runners_;
};
```

加载策略：

1. **启动时全部加载**，切阶段没有加载延迟；
2. 实测内存：3 个 YOLO11n INT8 + 运行时缓冲，256 MB 大概率够，但必须实测；
3. 如果 `ERR_NO_MEM`：只加载“当前 + 下一个”模型，在当前阶段开始时就预加载下一个；
4. 不要在比赛关键窗口（快到隧道/建筑台）临时加载模型；
5. 非当前模型可以 `dual_buff=false` 省内存，但切换时不要重新构造。

### 2.6 StageController：阶段切换

```cpp
class StageController {
 public:
  void set_stage(Stage stage);     // 来自 UART 或 --stage
  Stage stage() const { return stage_; }
  bool consume_change();           // 本帧是否刚切换

 private:
  Stage stage_ = Stage::kPlate;
  bool changed_ = false;
};
```

切换时要做的事：

- 清空 `ResultPrinter` 的候选/确认状态，避免把上一阶段的投票带过来；
- 打印阶段切换和时间戳；
- 重置 `lost_count`；
- 如果采用懒加载，标记“需要预加载下一阶段”。

### 2.7 主循环：只跑当前模型

```cpp
Stage stage = controller.stage();
YoloRunner &runner = bank.get(stage);

Detection det;
if (runner.detect(*img, kConf, kIou, det)) {
  printer.update(stage, det, frame_id, ts_ns, detect_ms);
} else {
  printer.lost(stage, frame_id, ts_ns);
}
```

要点：

- 每帧只有一个 `detect()`；
- `ResultPrinter` 按阶段分开，或者切换时 `reset()`；
- `--stage` 固定模式下忽略 UART 阶段命令；
- **串口发送不在主循环里做**：每帧投票后 publish 快照，由 `UartLink`
  的 50 ms 线程独立发送（§2.12.3）；主循环卡住时心跳也不能停；
- 将来接收电控阶段命令时，读取用非阻塞，不要卡住相机。

### 2.8 低帧率预扫

如果担心阶段命令来晚了，可以在当前阶段每 N 帧（例如 10 帧）跑一次下一阶段模型：

```text
每 10 帧：
  next_det = bank.get(next_stage).detect(img, ...)
  如果 next_det 连续 3 次有效：
      发送阶段提示给主控
      不自动切换阶段
```

这样主控能提前知道“已经看到隧道灯/建筑台”，但最终切换仍由主控决定。
代价是每 10 帧多一次推理，实测耗时再决定 N。

### 2.9 阶段切换时机

| 切换 | 触发 |
| --- | --- |
| Plate → Light | 主控确认路线已输出、第一段循迹开始 |
| Light → Build | 主控确认已通过隧道 |
| Build → Idle | 自动阶段结束/主控命令 |

不要用视觉按时间猜“应该过隧道了”。

### 2.10 3 帧投票与终端输出

每个阶段一个独立投票器：

- 连续 3 帧 `label` 相同才确认；
- 低置信度、无目标的帧不参与投票；
- 连续 N 帧无目标（建议 5~10 帧）输出 `LOST` 并清空；
- 默认只在“确认的 label 变化”时打印；
- `--verbose` 每帧打印 `label/score/box/detect_ms/fps`。

示例：

```text
[YOLO] frame=42 task=plate label=2 conf=0.93 box=(512,301,91,91) detect=18ms
[YOLO] frame=43 task=light label=green conf=0.88 box=(640,120,60,60) detect=17ms
[YOLO] frame=60 task=plate LOST
```

> 如果用 `printf` 而不是 `log::info`，记得每行 `\n` 并 `fflush(stdout)`。

### 2.11 无屏运行的代码注意点

- 不初始化 `display::Display()`；
- 不调用 `imshow`、不推流；
- 日志直接走终端；`printf` 记得 `fflush(stdout)`；
- 退出时让 `ModelBank`/`YoloRunner` 析构释放模型，`delete img` 释放帧；
- 相机被占用、开机自启等设备操作按现有流程处理。

### 2.12 和电控的 UART（已定协议）

**视觉 → 电控，单向，固定 11 字节，50 ms 一帧（20 Hz），心跳不停发。**

| 项目 | 约定 |
| --- | --- |
| 串口 | `/dev/ttyS1`（UART1），`115200 8N1`，无流控 |
| 电平 | 3.3 V TTL；电控是 5 V 时必须加电平转换 |
| 接线 | MaixCAM **A19(TX) → 电控 RX**，A18(RX) ← 电控 TX，**GND 共地** |
| 引脚复用 | 打开串口前先把 A19/A18 `pinmap` 成 UART1，见 §4.1 |
| 方向 | 视觉只发、电控只收；电控→视觉的阶段命令见 §2.12.7 |
| 发送方 | 视觉；不需要电控轮询或应答 |
| 官方 UART 事实 | [`uart/README.md`](uart/README.md) |

#### 2.12.1 帧格式

```text
偏移   0    1    2      3..4      5..6     7     8      9      10
字节  AA   55  type   x(2B LE)  y(2B LE)  conf  light  plate   chk
```

| 偏移 | 长度 | 字段 | 取值 | 含义 |
| --- | --- | --- | --- | --- |
| 0 | 1 | 帧头 | `0xAA` | 固定 |
| 1 | 1 | 帧头 | `0x55` | 固定 |
| 2 | 1 | `type` | 0~8 | 0=本帧没有积木；1~8=积木类别 |
| 3 | 2 | `x` | uint16 小端 | 积木检测框中心 x，像素 |
| 5 | 2 | `y` | uint16 小端 | 积木检测框中心 y，像素 |
| 7 | 1 | `conf` | 0~100 | `type` 目标的可信度 |
| 8 | 1 | `light` | 0~3 | 0=未知 1=红 2=绿 3=黄 |
| 9 | 1 | `plate` | 0~3 | 0=未识别 1/2/3=号码牌数字 |
| 10 | 1 | `chk` | 0~255 | 前 10 字节（偏移 0~9）累加 `& 0xFF` |

两条最容易被写错的规则：

1. **多字节整数一律小端（低字节在前）**。`x = 640 = 0x0280` 发 `80 02`；
   电控如果读成 `0x8002 = 32770`，就是字节序反了。
2. **校验只累加，不是 CRC，也不是官方示例的 `% 255`**：
   `chk = (0xAA + 0x55 + type + x_lo + x_hi + y_lo + y_hi + conf + light + plate) & 0xFF`。
   偏移 0~9 共 10 字节都参与，包含帧头 `AA 55`。

#### 2.12.2 字段语义

- `type`：0 表示**本帧没有积木**；1~8 表示积木类别。
  - 1~8 与 8 种积木（4 种普通 + 4 种特殊）的对应顺序**还没写进仓库**，
    联调前必须和电控一起定下来，并补到 §1.5 的类别表；
  - 当前三个模型（plate/light/building）里没有积木类，**在积木模型接入前，程序只能发 0**。
- `x` / `y`：`type` 对应积木的检测框中心，图像左上角为原点、x 向右、y 向下。
  - **只有 `type != 0` 时才有意义**；`type == 0` 时 `x = y = 0`；
  - 同一帧只报置信度最高的一个积木，不做多目标列表；
  - 合法范围 `0 <= x < 图像宽`、`0 <= y < 图像高`（1280×720 最多 1279 / 719）。
    电控可用“x/y ≥ 4096 就报错”来抓字节序或错帧。
- `conf`：`round(score * 100)`，范围 0~100；`type == 0` 时 `conf = 0`。
  低于模型阈值的目标不发，宁可发 0 也不要发低分目标。
- `light`：0=未知/无灯，1=红，2=绿，3=黄。
  只在当前帧确实检测到、并通过 3 帧投票时发非 0；其余一律 0。
- `plate`：0=未识别，1/2/3=号码牌数字。规则同 `light`。
- **三个目标字段互相独立**：`type=0` 只表示“本帧没有积木”，
  不代表 `light` / `plate` 也必须是 0；整帧什么都没检测到时才是全 0。
  这对应约定里的“没目标时 `type=0`、`plate=0`”。
- 当前阶段没有运行对应模型、识别未通过投票、或低于阈值时，对应字段发 0；
  **不得沿用上一帧的识别结果**。
- `plate` 发的是“当前帧识别结果”，号码牌离开画面后回到 0。
  **电控必须自己锁存最后一次非 0 的 `plate` 作为路线**，否则车开过牌后路线就丢了。
  这条是今晚必须和电控确认的事项，见 §2.12.8 第 3 项。

#### 2.12.3 发送时序与故障处理

- **20 Hz**：每 50 ms 一帧。11 字节在 115200 8N1 下约 1 ms，带宽没有压力。
- 用单调时钟按**绝对时刻**排程：`next += 50 ms`，不要“发完再 sleep(50)”，
  否则会累计漂移。帧间隔抖动控制在 ±10 ms 内。
- **不可停发**：程序刚启动、相机没帧、模型没加载、当前帧没识别到，
  都要继续发全 0 帧：

  ```text
  AA 55 00 00 00 00 00 00 00 00 FF
  ```

- **不可发旧值**：识别线程只更新一份快照；如果快照超过
  `kUartStaleMs = 200` 没有更新（相机卡死/推理卡死），发送线程强制发全 0，
  而不是把 200 ms 前的目标再发一遍。
- 发送和识别**解耦**：单独一个心跳线程只读快照。不要在主循环里
  “顺便发”，因为单帧推理超过 50 ms 或相机读超时会直接破坏心跳。
- 串口写失败/设备断开：关闭、重开、下一拍继续发；**不要退出进程、不要停发**。
  日志限流（例如 1 s 一条），避免刷爆 SSH。
- 串口打不开（pinmap 错、被占用）：打印明确中文错误并持续重试；
  发不出去是硬件/配置问题，不能假装正常。
- 同一个 `/dev/ttyS1` 同一时间只能有一个程序打开；联调前确认
  Launcher 或其它程序没有占着串口。

#### 2.12.4 电控侧要求（双方都要写进实现）

- 用环形缓冲收字节，状态机找 `AA 55`，收满 11 字节后校验；
  校验失败**只丢当前帧、重新找 `AA 55`**，不要清空整个缓冲。
  合法帧里 `x/y` 高字节到不了 `0xAA/0x55`、`conf <= 100`、`light/plate <= 3`，
  所以 `AA 55` 只可能出现在偏移 0；但解析器仍必须校验，不能只认帧头。
- 校验通过后按小端解析；`x`/`y` 超过图像宽高或 ≥4096 视为解析错误
  （字节序反了的典型现象）。
- **超过 150 ms 没有一帧校验通过，视为视觉失效**：
  `type` / `light` / `plate` 全部按 0 处理（停车/不动作），不要沿用最后结果。
- `plate` 必须自己锁存最后一次非 0 值。
- `light` 的安全含义由电控决定并写进双方约定；建议只有 `light == 2`（绿）
  才允许前进，0/1/3 一律当停车。视觉只负责报当前灯色，不替电控做行车决策。

#### 2.12.5 实现位置与代码骨架

新增 `main/src/uart_link.hpp/.cpp`：11 字节帧编码 + 50 ms 心跳线程，
串口用 MaixCDK 官方的 `maix::peripheral::uart::UART`（`maix_uart.hpp`），
不要自己手写 termios。打开串口前先 `pinmap`：

```cpp
using namespace maix::peripheral;

err::check_raise(pinmap::set_pin_function("A19", "UART1_TX"), "set TX failed");
err::check_raise(pinmap::set_pin_function("A18", "UART1_RX"), "set RX failed");

uart::UART serial("/dev/ttyS1", 115200);
// 或 uart::UART serial; serial.set_port("/dev/ttyS1"); serial.open();
```

> 本模块的落地实现：
> [`main/src/uart_frame.*`](main/src/uart_frame.hpp)
> （纯函数帧编码）和
> [`main/src/uart_link.*`](main/src/uart_link.hpp)
> （50 ms 心跳、快照 200 ms 超时、串口重连、非阻塞接收电控 `AA 02` 切换命令）。

`UART::write(buf, len)` 返回实际发送字节数，负数表示 `-err::Err`；
写失败就 `close()` 后重开，下一拍继续，不要退出进程。

帧编码必须是**纯函数**，方便离线单测：

```cpp
struct UartState {
  std::uint8_t type = 0;    // 0 或 1..8
  std::uint16_t x = 0;      // 仅 type != 0 时有效
  std::uint16_t y = 0;
  std::uint8_t conf = 0;
  std::uint8_t light = 0;
  std::uint8_t plate = 0;
};

void encode_frame(const UartState &s, std::uint8_t out[11]) {
  out[0] = 0xAA;
  out[1] = 0x55;
  out[2] = s.type;
  out[3] = s.x & 0xFF;          // 小端：低字节在前
  out[4] = (s.x >> 8) & 0xFF;
  out[5] = s.y & 0xFF;
  out[6] = (s.y >> 8) & 0xFF;
  out[7] = s.conf;
  out[8] = s.light;
  out[9] = s.plate;
  std::uint8_t sum = 0;
  for (int i = 0; i < 10; ++i) sum += out[i];
  out[10] = sum;                // uint8_t 赋值自动 &0xFF
}
```

`UartLink` 只做三件事：保存快照、50 ms 线程、写串口。

```cpp
class UartLink {
 public:
  bool open(const std::string &port, int baud, std::string &error);
  void start();
  void stop();
  void publish(const UartState &state);   // 识别线程调用，覆盖快照
  void clear();                           // 相机/推理故障时强制全 0

 private:
  void run();                             // 50 ms 绝对时刻排程
  std::mutex mutex_;
  UartState state_;
  std::uint64_t updated_us_ = 0;
  peripheral::uart::UART uart_;
  std::atomic<bool> running_{false};
  std::thread thread_;
};
```

`publish()` 在加锁时同时更新 `state_` 和 `updated_us_`；`clear()` 直接把
`updated_us_` 置 0，下一拍就会发全 0。`run()` 每一拍：

```cpp
auto next = std::chrono::steady_clock::now();
while (running_) {
  next += std::chrono::milliseconds(kUartPeriodMs);
  UartState s;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const bool fresh = now_us() - updated_us_ <= kUartStaleMs * 1000ULL;
    s = fresh ? state_ : UartState{};   // 超时 = 全 0，不能发旧值
  }
  std::uint8_t frame[11];
  encode_frame(s, frame);
  if (uart_.write(frame, sizeof(frame)) < 0) {
    uart_.close();               // 失败：关掉，下一拍尝试重开
    uart_.open();
  }
  std::this_thread::sleep_until(next);
}
```

- `main.cpp` 每帧投票后调用 `uart.publish(state)`；相机/推理恢复后也照常更新。
- 启动时先 `--uart-selftest`：不接相机/模型，按 50 ms 轮流发下面的测试向量；
  用于今晚对字节序和校验。
- C++ 的 `--uart-selftest` 还没实现时，先用
  [`uart/selftest_sender.py`](uart/selftest_sender.py)（MaixPy）发同样的测试向量。
- `--dry-run`：不开串口，只在终端按十六进制打印每一帧。
- 没有 `std::thread` 可用时，退化为主循环里 `elapsed >= 50 ms` 就发，
  但必须在注释里写明“主循环卡住时心跳会停”，不能当成等价实现。

#### 2.12.6 联调步骤与测试向量

固定测试向量（可直接抄进 `--uart-selftest` 和电控的单测）：

| 场景 | 整帧 HEX | 电控应解析出 |
| --- | --- | --- |
| 心跳 / 全 0 | `AA 55 00 00 00 00 00 00 00 00 FF` | type=0 x=0 y=0 conf=0 light=0 plate=0 |
| 普通目标 | `AA 55 01 80 02 68 01 5A 01 02 48` | type=1 x=640 y=360 conf=90 light=1 plate=2 |
| 字节序测试 | `AA 55 01 34 12 78 56 32 02 03 4B` | type=1 x=4660 y=22136 conf=50 light=2 plate=3 |

第三行故意用不对称的大数：如果电控打印出 `x=13330`、`y=30840`，
说明它按大端解析了（`0x3412` / `0x7856`），必须改成小端。
注意大端解析时校验值仍然对得上（累加与字节顺序无关），
所以**只能靠 x/y 数值和范围检查发现字节序问题**。

今晚按顺序做：

1. 只接 MaixCAM TX → USB-TTL RX、GND（3.3 V 电平，不接电控 TX）。
   PC 串口助手设 115200 8N1、HEX 显示；
   跑 `--uart-selftest`，确认每 50 ms 一帧、11 字节、校验自检通过。
2. 接上电控 RX（仍不接电控 TX），电控打印原始字节和解析结果。
3. 用“字节序测试”向量确认 x/y 解析正确。
4. 故障注入：
   - 拔相机/让视觉没有帧 → 视觉继续发全 0 心跳，不是停发也不是旧值；
   - 拔串口线再插回 → 视觉自动重开，电控 150 ms 内进入失效状态，恢复后自动恢复。
5. 连续跑 5 分钟，电控统计：
   收帧数应约 6000 帧（20 Hz × 300 s，允许 ±1%），校验错误 0，
   字段没有跳变异常。

#### 2.12.7 电控 → 视觉：切换命令（已实现）

视觉只接收一种命令：**收到一次两字节 `AA 02`** 后，从号码牌阶段切到红绿灯阶段。
电控会连发 3 次防丢，视觉只认第一次，后两次直接忽略。

```text
电控 -> 视觉：AA 02   AA 02   AA 02     （连发三次防丢，视觉收到第一次即切换）
```

- 解析在 `UartLink` 的心跳线程里做，非阻塞，不卡相机；
- 任意其它字节打断当前的 `AA`/`02` 配对；漏掉一次也没关系，后面还有两次重发；
- 切换只发生一次；切过去后 `plate` 字段固定为 0，`light` 字段开始按识别结果上报；
- 收到命令后立即把快照清成全 0，模型加载期间心跳继续发全 0；
- 11 字节帧是视觉 → 电控方向，这个 `AA 02` 命令是反方向，两者互不混用。

调试时仍可用 `--verbose` 看当前阶段的原始类别和投票结果；目前没有命令行强制阶段参数，
需要从号码牌阶段启动时直接重启程序。

#### 2.12.8 今晚必须和电控对齐的 6 件事

| # | 事项 | 默认结论 |
| --- | --- | --- |
| 1 | 字节序 | **小端**；用 `AA 55 01 34 12 78 56 32 02 03 4B` 实测 |
| 2 | 校验范围/算法 | 前 10 字节（含 `AA 55`）累加 `& 0xFF`，不是 `% 255`、不是 XOR |
| 3 | `plate` 锁存责任 | 默认电控锁存最后一次非 0；电控不想改就今晚改成视觉锁存 |
| 4 | `type 1~8` 映射 | 8 种积木的编号顺序；当前没有积木模型，只发 0 |
| 5 | 反向阶段命令 | 是否需要；需要就另定帧格式 |
| 6 | 视觉失效判据 | 150 ms 无合法帧 → 电控按 0 处理 |

Maix 官方 UART 的引脚、电平、波特率、API 和官方字符协议示例见
[`uart/README.md`](uart/README.md)。

---

## 3. 模型训练与转换

### 3.0 从图片到 `.mud`：固定顺序

```text
1. 采集真实帧（MaixCAM 原相机、原安装角度）
2. 分别标注 plate / light / building 三个数据集
3. 每个数据集按 80/20 划分 train/val
4. 三个数据集各跑 3 epoch 冒烟
5. 三个数据集各正式训练，分别看 confusion_matrix
6. 分别导出 ONNX：imgsz=224,320，opset=17，dynamic=False，simplify=True
7. 分别在线转换（选 MaixCAM）或本地 tpu-mlir（cv181x）
8. 得到三组 .mud + .cvimodel，放 /root/models/，C++ 分别加载测试
```

产物：

```text
runs/plate/yolo11n/weights/best.pt    -> plate_yolo11.mud + plate_yolo11_int8.cvimodel
runs/light/yolo11n/weights/best.pt    -> light_yolo11.mud + light_yolo11_int8.cvimodel
runs/building/yolo11n/weights/best.pt -> building_yolo11.mud + building_yolo11_int8.cvimodel
```

### 3.1 三个数据集

```text
plate_dataset/
├── images/train, images/val
├── labels/train, labels/val
└── data.yaml

light_dataset/
├── images/train, images/val
├── labels/train, labels/val
└── data.yaml

building_dataset/
├── images/train, images/val
├── labels/train, labels/val
└── data.yaml
```

`plate_dataset/data.yaml`：

```yaml
path: /home/nathaniel/datasets/plate_dataset
train: images/train
val: images/val

names:
  0: digit_1
  1: digit_2
  2: digit_3
```

`light_dataset/data.yaml`：

```yaml
path: /home/nathaniel/datasets/light_dataset
train: images/train
val: images/val

names:
  0: red
  1: green
  2: yellow
```

`building_dataset/data.yaml`：

```yaml
path: /home/nathaniel/datasets/building_dataset
train: images/train
val: images/val

names:
  0: building_area
```

标注规则：

- 号码牌：框 8×8 点阵，类别 = 当前数字；未点亮/无数字不标；
- 红绿灯：框当前点亮的灯，类别 = 当前颜色；未点亮/红色干扰物不标；
- 建筑区：框 100×100 mm 台面，类别 `building_area`；地板砖/转运区/其他方形不标；
- 负样本也要有同名空 `.txt`；
- 80% 训练、20% 验证，连拍帧放同一侧；
- 每个类别建议 300~500 张真实帧，覆盖距离、角度、光照、过曝、欠曝；
- 必须用最终装车的 MaixCAM 相机采集。

YOLO 标签每个目标一行，归一化到 0~1：

```text
<class_id> <cx> <cy> <w> <h>
```

例如 `0 0.512 0.481 0.210 0.335` 表示类别 0、框中心在图像 `(51.2%, 48.1%)`、
宽高占图像 `21.0% / 33.5%`。图片和标签同名：

```text
images/train/plate_0001.jpg
labels/train/plate_0001.txt
```

#### AnyLabeling 使用指南

AnyLabeling 是一个桌面标注工具，支持矩形框、多边形、点等形状，
可以直接导出 YOLO 检测格式，也支持用 YOLO 模型做 AI 辅助预标注。

官方资源：

- 文档：[https://anylabeling.nrl.ai](https://anylabeling.nrl.ai)
- 下载：[https://anylabeling.nrl.ai/download](https://anylabeling.nrl.ai/download)
- 源码：[https://github.com/vietanhdev/anylabeling](https://github.com/vietanhdev/anylabeling)
- Releases：[https://github.com/vietanhdev/anylabeling/releases](https://github.com/vietanhdev/anylabeling/releases)
- 导出说明：[https://anylabeling.nrl.ai/docs/data-exporting](https://anylabeling.nrl.ai/docs/data-exporting)
- 自定义模型：[https://anylabeling.nrl.ai/docs/custom-models](https://anylabeling.nrl.ai/docs/custom-models)

##### 安装

**方式 1：直接下载可执行文件（推荐给不熟悉 Python 的同学）**

从官方下载页或 GitHub Releases 下载对应系统的版本：

- Windows：`AnyLabeling-Windows-CPU-x64.exe` / `AnyLabeling-Windows-GPU-x64.exe`
- Linux：`AnyLabeling-Linux-CPU-x64` / `AnyLabeling-Linux-GPU-x64`
- macOS Apple Silicon：`AnyLabeling-macOS-CPU.zip` / `AnyLabeling-macOS-GPU.zip`

有 NVIDIA 显卡就选 GPU 版；没有就选 CPU 版。

> 本仓库开发环境是 WSL2。AnyLabeling 是桌面 GUI，
> 建议直接在 Windows 上下载 exe 运行；在 WSL2 里跑需要 WSLg/X11，体验较差。
> 图片可以放在 Windows 路径里标注，导出后再拷回 WSL2 的数据集目录。

**方式 2：pip / conda**

要求 Python 3.11+，官方推荐 3.12：

```bash
conda create -n anylabeling python=3.12
conda activate anylabeling
pip install anylabeling
anylabeling
```

NVIDIA CUDA 版：

```bash
pip install anylabeling-gpu
```

macOS CoreML：

```bash
pip install "anylabeling[macos]"
export ANYLABELING_DEVICE=COREML
```

##### 标注流程

以 `plate_dataset` 为例：

1. 把图片放好：

   ```text
   plate_dataset/
   ├── images/train/
   ├── images/val/
   ├── labels/train/
   ├── labels/val/
   └── data.yaml
   ```

2. 启动 AnyLabeling，打开 `images/train` 目录。
   不同版本菜单文字略有差异，一般是 `File → Open Dir`。

3. 左侧工具栏选择 **矩形框**，在号码牌 8×8 点阵区域拖一个框。
   - 号码牌：框 8×8 点阵，不要框外壳/支架；
   - 红绿灯：框当前点亮的那颗灯；
   - 建筑区：框 100×100 mm 台面；
   - 没有目标的图片：不要画框，留作负样本。

4. 给框选类别：
   - 号码牌：`digit_1` / `digit_2` / `digit_3`
   - 红绿灯：`red` / `green` / `yellow`
   - 建筑区：`building_area`
   - 类别名用英文：`digit_1` / `red` / `building_area`；
     不要写成 `1` / `2` / `3` 或中文，否则 `.mud` 和 C++ 映射对不上；
   - 类别顺序必须和 §1.5 完全一致，不要中途改名。

5. 一张图标注完，保存（通常是 `Ctrl+S`），再切下一张。
   常见快捷键（不同版本可能不同，以你安装的版本为准）：

   | 操作 | 常见快捷键 |
   | --- | --- |
   | 保存 | `Ctrl+S` |
   | 上一张 / 下一张 | `A` / `D` |
   | 矩形框 | `R` |
   | 删除选中框 | `Delete` |
   | 撤销 | `Ctrl+Z` |
   | 编辑标签 | `Ctrl+E` |

6. 标完 `images/train` 后，再打开 `images/val`，重复一遍。
   训练集和验证集不要放同一段连拍帧。

##### 导出 YOLO 格式

1. 顶部菜单 `Tools → Export Annotations`；
2. 选择 **YOLO** 格式；
3. 选择导出目录，点击 `Export`；
4. 输出：
   - 每张有标注的图片一个 `.txt`；
   - 一个 `classes.txt`，列出类别名。

> 注意：AnyLabeling 导出的类别文件叫 **`classes.txt`**，不是 `labels.txt`；
> 每张图的标签 `.txt` 通常放在一个 `labels/` 目录里。两者不要混。

YOLO 标签格式：

```text
<class_id> <center_x> <center_y> <width> <height>
```

坐标都是相对图像宽高的 **0~1 归一化值**。

例如：

```text
0 0.512 0.481 0.210 0.335
```

表示类别 0、框中心在 `(51.2%, 48.1%)`、宽高占图像 `21.0% / 33.5%`。

> **重点检查 `classes.txt` 的顺序。**
> AnyLabeling 导出 YOLO 时，`.txt` 第一列的 `class_id` 对应 `classes.txt`
> 里的行号。开始标注前只使用固定的类别名；导出后打开 `classes.txt`，
> 确认顺序是 `digit_1,digit_2,digit_3`（或对应的三分类顺序）。
> 如果顺序不对，要么重新导出，要么把 `.txt` 第一列重映射；
> **不要直接拿错序标签去训练**，否则模型会把 2 学成 3。

##### 导出后的整理

AnyLabeling 导出的 `.txt` 和 `classes.txt` 不一定正好落在
`labels/train` / `labels/val`，需要手动整理：

```text
plate_dataset/
├── images/train/xxx.jpg
├── labels/train/xxx.txt
├── images/val/yyy.jpg
├── labels/val/yyy.txt
└── data.yaml
```

检查四件事：

1. **图片和标签同名**：`xxx.jpg` 对应 `xxx.txt`；
2. **类别顺序**：`classes.txt` 的顺序必须和 `data.yaml` 的 `names` 一致；
3. **负样本**：没有目标的图片也要有一个**空 `.txt`**，否则会被当成“未标注”；
4. **数量**：`images/train` 和 `labels/train` 的文件数应一一对应。

可以用命令快速检查：

```bash
find images/train -type f | wc -l
find labels/train -type f | wc -l
```

> AnyLabeling 默认会在图片旁边保存 `.json` 标注文件。最终 YOLO 数据集
> 只需要 `images/`、`labels/` 和 `data.yaml`；`.json` 可以留在原目录备查，
> 不要混进 `labels/`，也不要把 `.json` 当成 YOLO 标签。

##### AI 辅助预标注（可选）

AnyLabeling 支持用 YOLO 模型先自动画框，再人工修正。
官方自动标注文档目前列出的是 **YOLOv5 / YOLOv8**；YOLO11 训练仍用
Ultralytics，自动标注可以先用一个 YOLOv8 模型。

步骤：

1. 先用少量图片手工标一批，训练一个 YOLOv8 模型；
2. 导出 ONNX；
3. 在模型目录里放一个 `config.yaml`：

   ```yaml
   type: yolov8
   name: plate_yolov8n
   display_name: Plate YOLOv8n
   model_path: plate_yolov8n.onnx
   confidence_threshold: 0.45
   input_height: 640
   input_width: 640
   nms_threshold: 0.45
   score_threshold: 0.45

   classes:
     - digit_1
     - digit_2
     - digit_3
   ```

4. 打开 AnyLabeling，进入 **Auto Labeling** 模式；
5. 在 **Auto** 下拉框选择 **Load Custom Model**；
6. 选中 `config.yaml`；
7. 模型加载后，点运行按钮自动画框；
8. **逐张检查并修正**，自动标注只用来省时间，不能直接当最终标签。

注意：

- `classes` 顺序必须和训练时一致；
- 模型文件、`config.yaml` 放在同一目录；
- 自动标注会误检/漏检，尤其是红色积木、未点亮灯牌；
- 负样本要手动确认“确实没有目标”，不要直接相信自动结果。

##### 常见问题

| 问题 | 原因 | 处理 |
| --- | --- | --- |
| 导出后没有 `.txt` | 没有执行 Export，或图片没有标注 | 用 `Tools → Export Annotations` 导出；负样本手动建空 `.txt` |
| 类别 ID 全错 | `classes.txt` 顺序和 `data.yaml` 不一致 | 按训练顺序重排 |
| 图片和标签对不上 | 文件名不同/扩展名不同 | 保证同名，只改扩展名 |
| 标签坐标不是 0~1 | 导出了 Pascal VOC/COCO | 重新导出 YOLO 格式 |
| 自动标注框很乱 | 模型太弱/阈值太低 | 提高阈值；先手工标一批再训练 |
| 中文路径报错 | 路径编码问题 | 数据集路径尽量用英文/数字 |

其它工具：MakeSense（浏览器）、CVAT（多人协作）也可以导出 YOLO；
本仓库默认推荐 AnyLabeling，因为它是桌面端、离线可用、支持自动标注。

### 3.2 训练三个模型

环境：

```bash
python3 -m venv .venv-yolo
source .venv-yolo/bin/activate
python -m pip install -U pip
python -m pip install ultralytics==8.4.104 ultralytics-thop \
    onnx onnxslim onnxruntime
yolo checks
```

先跑 3 epoch 冒烟：

```bash
yolo detect train \
    model=yolo11n.pt \
    data=/home/nathaniel/datasets/plate_dataset/data.yaml \
    epochs=3 imgsz=640 batch=8 device=cpu \
    project=runs/plate name=smoke exist_ok=True
```

正式训练三个模型：

```bash
# 号码牌：数字不能左右/上下翻转
yolo detect train \
    model=yolo11n.pt \
    data=/home/nathaniel/datasets/plate_dataset/data.yaml \
    epochs=150 imgsz=640 batch=16 patience=50 \
    fliplr=0.0 flipud=0.0 hsv_h=0.01 \
    device=0 project=runs/plate name=yolo11n exist_ok=True

# 红绿灯：颜色分类，不能抖色调
yolo detect train \
    model=yolo11n.pt \
    data=/home/nathaniel/datasets/light_dataset/data.yaml \
    epochs=150 imgsz=640 batch=16 patience=50 \
    hsv_h=0.0 fliplr=0.5 \
    device=0 project=runs/light name=yolo11n exist_ok=True

# 建筑区：方形台面，可左右翻转
yolo detect train \
    model=yolo11n.pt \
    data=/home/nathaniel/datasets/building_dataset/data.yaml \
    epochs=150 imgsz=640 batch=16 patience=50 \
    fliplr=0.5 flipud=0.0 hsv_h=0.01 degrees=10 \
    device=0 project=runs/building name=yolo11n exist_ok=True
```

没有 NVIDIA GPU 时把 `device=0` 改成 `device=cpu`，但 150 epoch 会很慢；
先用小数据集跑 3 epoch 确认流程，正式训练再上 GPU/云。

验证：

```bash
yolo detect val \
    model=runs/plate/yolo11n/weights/best.pt \
    data=/home/nathaniel/datasets/plate_dataset/data.yaml \
    imgsz=640 device=0
```

重点看 `confusion_matrix.png`：

- 号码牌：`digit_2` 和 `digit_3` 是否互相混淆；
- 红绿灯：`red` 和 `yellow` 是否混淆；
- 建筑区：是否把地板砖/转运区误判成 `building_area`。

部署阈值：

- 看 `PR_curve.png`，在 recall 还不明显掉的位置选 `conf`；
- 初值 `0.45`，误报多就升，漏检多就降；
- 每个模型分别定 `conf`，不要共用；
- 最终加 3 帧投票。

### 3.3 导出三个 ONNX

```bash
# 号码牌
yolo export \
    model=runs/plate/yolo11n/weights/best.pt \
    format=onnx imgsz=224,320 opset=17 simplify=True dynamic=False

# 红绿灯
yolo export \
    model=runs/light/yolo11n/weights/best.pt \
    format=onnx imgsz=224,320 opset=17 simplify=True dynamic=False

# 建筑区
yolo export \
    model=runs/building/yolo11n/weights/best.pt \
    format=onnx imgsz=224,320 opset=17 simplify=True dynamic=False
```

- `imgsz=224,320` 是 **高, 宽**，对应 MaixCAM 输入 **320×224（宽×高）**；
- 不要改 `opset=17`、`dynamic=False`、`simplify=True`；
- 用 Netron 或 `onnxruntime` 确认输入是 `[1,3,224,320]`；
- 如果改用 YOLOv8 / YOLO26，不要直接套这组参数，按对应官方文档，
  C++ 类也要相应换成 `nn::YOLOv8` / `nn::YOLO26`。

### 3.4 转换三组 `.cvimodel` + `.mud`

#### 在线转换

[MaixHub Toolbox → 模型转换](https://maixhub.com/toolbox)

每个模型分别做一次：

1. 板子选 **MaixCAM**（页面没有单列 MaixCAM Lite，按同系列选，转完在 Lite 实测）；
2. 任务选目标检测，模型选 YOLO11；
3. 上传对应的 `best.onnx`；
4. 上传 20~100 张该场景的真实图片（不需要标注，ZIP ≤ 100 MB）做 INT8 校准；
5. 类别名按训练顺序填写：
   - `digit_1,digit_2,digit_3`
   - `red,green,yellow`
   - `building_area`
6. 下载对应的 `.mud` + `.cvimodel`。

#### 手动转换（在线失败时）

参考：
[https://wiki.sipeed.com/maixpy/doc/zh/ai_model_converter/maixcam.html](https://wiki.sipeed.com/maixpy/doc/zh/ai_model_converter/maixcam.html)

流程：

```text
best.onnx
  → model_transform.py  → .mlir
  → run_calibration.py  → cali_table
  → model_deploy.py --quantize INT8 --processor cv181x
  → .cvimodel
```

关键点：

- `--processor cv181x` 对应 MaixCAM / MaixCAM Lite 的 SG2002；
- `--input_shapes [[1,3,224,320]]`；
- 输出节点名用 Netron 查，不要照抄 YOLOv8 示例；
- 校准图 20~200 张，`--input_num` 不能超过实际张数；
- INT8 掉点严重时改 BF16。

#### 三份 `.mud`

```ini
# plate_yolo11.mud
[basic]
type = cvimodel
model = plate_yolo11_int8.cvimodel

[extra]
model_type = yolo11
input_type = rgb
mean = 0, 0, 0
scale = 0.00392156862745098, 0.00392156862745098, 0.00392156862745098
labels = digit_1,digit_2,digit_3
```

```ini
# light_yolo11.mud
[basic]
type = cvimodel
model = light_yolo11_int8.cvimodel

[extra]
model_type = yolo11
input_type = rgb
mean = 0, 0, 0
scale = 0.00392156862745098, 0.00392156862745098, 0.00392156862745098
labels = red,green,yellow
```

```ini
# building_yolo11.mud
[basic]
type = cvimodel
model = building_yolo11_int8.cvimodel

[extra]
model_type = yolo11
input_type = rgb
mean = 0, 0, 0
scale = 0.00392156862745098, 0.00392156862745098, 0.00392156862745098
labels = building_area
```

`labels` 的顺序必须和训练完全一致。改顺序 = 重新训练/重新转换。

#### 转换后自检

1. 在 PC 上用 `best.onnx` 跑一张测试图，记住类别和框；
2. C++ 里加载 `.mud`，先打印 `detector.labels` 和输入尺寸；
3. 对着同一张图/同一场景跑，比较类别和框是否大致一致；
4. 如果板上没框：先查 `model_type`、`labels`、输入尺寸、预处理；
5. 如果框偏：检查 `mean/scale`、`input_type=rgb`、导出尺寸是否 `[1,3,224,320]`。

### 3.5 实际部署的两个模型文件

```text
/root/model/numdetect.mud
/root/model/numdetect_int8.cvimodel   # 文件名以 .mud 里的 model = ... 为准
/root/model/lightdetect.mud
/root/model/lightdetect_int8.cvimodel
```

建筑区不再部署。训练产物可以叫 `plate_yolo11` / `light_yolo11`，但拷到设备时
按上面的名字改名，并同步修改 `.mud` 里的 `model = ...`。

- `.mud` 和 `.cvimodel` 必须同目录；
- 不要只传 `.mud`；
- 如果改了 `.cvimodel` 文件名，必须同步改 `.mud` 里的 `model = ...`；
- 本目录 `.gitignore` 已忽略 `*.mud`、`*.cvimodel`、`*.pt`、`*.onnx`、`runs/`、`datasets/`，
  模型和数据集不要提交。

---

## 4. C++ 工程

### 4.1 参考现有工程

本仓库 MaixCDK 工程骨架（`src/yolo_maixcam_cpp/`）：

```text
app.yaml
main/CMakeLists.txt
main/Kconfig
main/src/main.cpp
```

`main/CMakeLists.txt` 关键点：

```cmake
append_srcs_dir(ADD_SRCS "src")          # 自动收集 main/src 下的 .cpp
list(APPEND ADD_REQUIREMENTS basic nn vision peripheral)  # nn=YOLO，peripheral=UART/pinmap

register_component()                     # 必须放在最后
```

漏掉 `register_component()` 会在 configure 阶段报 `failed: main not found`。
后续新增 `yolo_runner.cpp`、`model_bank.cpp`、`stage_controller.cpp`、
`result_printer.cpp` 不用手动改 CMake，`append_srcs_dir` 会收集。

直接 YOLO 输出不需要 OpenCV。

`main.cpp` 需要的头文件：

```cpp
#include "maix_basic.hpp"
#include "maix_vision.hpp"      // camera、image
#include "maix_nn_yolo11.hpp"   // nn::YOLO11、nn::Objects
#include "maix_time.hpp"        // time::ticks_us、time::fps
#include "maix_pinmap.hpp"      // 必做：把 A19/A18 设成 UART1_TX/RX
#include "maix_uart.hpp"        // 必做：UartLink 发送 11 字节帧（将来也收阶段命令）

using namespace maix;
```

自己的 `YoloRunner`、`ModelBank`、`StageController`、`ResultPrinter`
放在 `hf::vision` 命名空间。

### 4.2 构建环境

MaixCDK 官方支持 **x86_64 Linux**（Ubuntu ≥ 20.04）或 Docker 交叉编译；
ARM Mac 不能直接编译。WSL2 是 x86_64，可以按 Linux 处理。

```bash
source /path/to/venv/bin/activate
cd src/yolo_maixcam_cpp
export MAIXCDK_PATH=/path/to/MaixCDK
export CMAKE_POLICY_VERSION_MINIMUM=3.5
maixcdk build -p maixcam
```

- `CMAKE_POLICY_VERSION_MINIMUM=3.5` 是 CMake 4.x 的兼容设置；
- 最后一步会调用 `python` 拷贝产物；只有 `python3` 的系统要激活带 `python` 的 venv；
- 产物在 `dist/yolo_release/`（具体名称取 `app.yaml` 的 id）。

### 4.3 运行

编译产物在 `dist/` 下，按现有方式传到设备后运行：

```bash
# 正式运行：先号码牌，收到一次 AA 02 后自动切红绿灯
./yolo

# 每帧打印原始类别、置信度、框和投票结果
./yolo --verbose
```

- 模型必须已经在 `/root/model/numdetect.mud` 和 `/root/model/lightdetect.mud`；
- 红绿灯模型启动时缺失只告警，真正切换时会再加载一次；
- 串口打不开不会退出：心跳线程每 50 ms 重试，并持续尝试发送；
- 无屏版不需要任何显示参数，所有输出在终端。

### 4.4 参数

在 `main.cpp` / `uart_link.cpp` 顶部用 `constexpr` 集中放：

| 参数 | 当前值 | 说明 |
| --- | --- | --- |
| `kPlateModelPath` | `/root/model/numdetect.mud` | 号码牌模型 |
| `kLightModelPath` | `/root/model/lightdetect.mud` | 红绿灯模型 |
| `kCamWidth` / `kCamHeight` | 1280 / 720 | 号码牌需要分辨率 |
| `kCamFps` | 30 | 先稳定，再提帧率 |
| `kPlateConf` | 0.45 | 号码牌阈值 |
| `kLightConf` | 0.45 | 红绿灯阈值 |
| `kIouThreshold` | 0.45 | 默认 |
| `kConfirmFrames` | 3 | 连续 3 帧一致才输出 |
| `kMaxReadFailures` | 30 | 连续读失败后重开相机；不退出进程 |
| `kReadRetrySleepMs` | 10 | 单帧读失败后的等待时间 |
| `kUartPort` | `/dev/ttyS1` | UART1 通信 |
| `kUartBaudrate` | 115200 | 8N1 |
| `kUartPeriodMs` | 50 | 心跳周期，对应 20 Hz |
| `kUartStaleMs` | 200 | 快照超过这么久没更新就发全 0 |

模型路径不要写死在算法类里，先放 `main.cpp` 顶部，后续抽到 `config/`。

---

## 5. 实现顺序

| 阶段 | 目标 | 验收物 |
| --- | --- | --- |
| **M0** | 建空 MaixCDK 工程，跑通官方 YOLO11 模型 | 终端能打印 COCO 类别和框 |
| **M1** | `YoloRunner` + `ModelBank` 加载 `plate_yolo11.mud` | 终端打印 `digit_1/2/3` 和框 |
| **M2** | 加 `light_yolo11.mud` | 终端打印 `red/green/yellow` |
| **M3** | 加 `building_yolo11.mud` | 终端打印 `building_area` 框 |
| **M4** | `StageController` + `--stage` 固定阶段 | 三个阶段都能单独跑 |
| **M5** | 3 帧投票、只在变化时打印、LOST | 终端输出稳定，不刷屏 |
| **M6** | `UartLink`：11 字节帧 + 50 ms 心跳 | 电控持续收到合法帧；无目标/故障时全 0 心跳不停 |
| **M6b** | 反向阶段命令 + 阶段切换（待约定） | 主控切阶段，模型和投票正确切换 |
| **M7** | 测耗时、调分辨率、内存 | 单帧 < 50 ms，5 分钟稳定 |
| **M8** | 负样本/误报/现场验收 | 20 次连续正确，非目标不误报 |

### M0 的具体做法

1. 按 §4 建工程，先让 `main.cpp` 只打开相机、打印分辨率/FPS；
2. 下载官方 YOLO11 COCO 模型（MaixHub 模型库）；
3. 用 `nn::YOLO11` 加载，`detect` 后打印 `labels[class_id]`、`score`、`box`；
4. 终端能看到 `person` / `cup` 等类别，说明相机、模型、MaixCDK 链路都通了。

**M0 不通过，不要开始训练自己的模型。**

### M1 的具体做法

1. 实现 `YoloRunner`，只加载 `plate_yolo11.mud`；
2. 打印模型 `labels`，确认是 `digit_1,digit_2,digit_3`；
3. 对着真实号码牌，打印最高分目标的 `label/score/box`；
4. 如果类别错、框乱，先查 `.mud` 的 `labels` 顺序和模型是否转换正确。

### M2/M3 的具体做法

1. `ModelBank` 增加 `light_yolo11.mud`，确认 `red,green,yellow`；
2. 再增加 `building_yolo11.mud`，确认 `building_area`；
3. 每个模型单独用 `--stage` 测试，不切阶段时不要同时跑；
4. 如果某类识别不到，先补该类样本，不要只改阈值。

### M4/M6 的具体做法

1. `StageController` 保存当前阶段；
2. `--stage` 固定阶段用于调试；
3. **先做视觉→电控方向（§2.12）**：`UartLink` 50 ms 心跳 + 11 字节帧，
   用 `--uart-selftest` 和电控对完字节序、校验、心跳；
4. 电控→视觉的阶段命令尚未约定（§2.12.7），约定后解析字节流再调用
   `set_stage()`；
5. 切换时 `ResultPrinter::reset()`，避免上一阶段投票残留；
6. 打印阶段切换日志和时间戳。

### M6 的具体做法（视觉→电控）

1. 实现纯函数 `encode_frame()`，用 §2.12.6 的三个测试向量做单测；
2. 复用 `SerialPort`，先写 `--uart-selftest --dry-run` 打印十六进制；
3. 上板接 USB-TTL，确认 50 ms 周期和校验；
4. 接入相机/模型后，每帧把投票结果 `publish()` 给 `UartLink`；
5. 注入故障（相机停了、串口拔了），确认心跳不停、超时发全 0、串口自动重开。

### M5 的具体做法

1. 每个阶段一个投票器；
2. 只把 `score >= conf` 的结果送进投票；
3. 连续 3 帧 `label` 一致才打印；
4. 连续 `kLostFrames` 帧无目标打印 `LOST` 并清空；
5. 默认只在标签变化时打印，`--verbose` 才每帧打印。

---

## 6. 性能预算

MaixCAM Lite：SG2002，1 TOPS@INT8，256 MB DDR3。
YOLO11n 在 320×224 下单帧推理通常在几十毫秒量级，**以你的模型实测为准**。

### 6.1 先测再优化

在 `main.cpp` 里分别计时：

```text
read_ms   = cam.read() 前后
detect_ms = detect() 前后
print_ms  = 打印前后（verbose 时）
total_ms  = 一帧总时间
```

不要只看 FPS；打印和 SSH 输出也会拖慢。

### 6.2 优化顺序

1. 三个模型启动时加载，但每帧只跑当前阶段的一个；
2. `dual_buff = true`；
3. 不初始化 display；
4. 相机分辨率按任务选：号码牌 1280×720，只跑灯可 640×480；
5. 减少终端打印：默认只在变化时打印；
6. 降低相机 FPS（30 → 20）换取稳定；
7. 还不行再考虑更小的模型/更高量化。

### 6.3 内存

- 3 个模型都加载 + `dual_buff` 会占内存；
- 如果启动失败/`ERR_NO_MEM`，先只加载“当前 + 下一个”，在当前阶段开始预加载；
- 非当前模型可以 `dual_buff=false`；
- 不要每帧 `new`/`delete` 大图；`detect` 返回的 `Objects*` 用完立刻 `delete`。

---

## 7. 风险与排查

### 7.1 精度不够

按顺序排查：

1. **数据**：每个类 300~500 张，覆盖远近/角度/曝光/负样本；
2. **标注**：框是否贴边、有没有漏标、类别是否点错；
3. **输入尺寸**：板上是 320×224，训练/验证也要按这个尺度看；
4. **曝光**：锁定曝光/增益，避免过曝把红/黄都拍成白色；
5. **投票**：3 帧确认，低置信度不输出；
6. **模型**：YOLO11n → 更大模型（如果耗时允许）。

建筑区额外注意：

- 100 mm 台面在远处像素很少，先确认工作距离和相机分辨率；
- YOLO 框只给 ROI，中心/偏移要靠轮廓/角点细化 + 标定；
- 3 帧确认 + 平滑后再输出，不要用单帧抖动值。

### 7.2 常见故障

| 现象 | 可能原因 | 处理 |
| --- | --- | --- |
| configure 报 `main not found` | `main/CMakeLists.txt` 漏 `register_component()` | 补上 |
| CMake 报 `Compatibility with CMake < 3.5` | 漏 `CMAKE_POLICY_VERSION_MINIMUM=3.5` | 导出环境变量 |
| 构建最后报 `python: No such file` | 系统只有 `python3` | 激活带 `python` 的 venv，或装 `python-is-python3` |
| 模型加载失败 | `.cvimodel` 没传/路径错/平台不匹配 | 确认两个文件同目录；按 MaixCAM/cv181x 转换 |
| `model_type` 不匹配 | 用了 `nn::YOLOv8` 加载 `yolo11` 模型 | 类名和 `.mud` 的 `model_type` 对齐 |
| 有模型但没框 | 阈值太高/类别顺序错/预处理不一致 | 降 `conf`；打印 `labels`；PC ONNX 对照 |
| 标签全错 | `.mud` `labels` 顺序和训练不一致 | 按训练顺序重写 |
| 相机 read 失败 | Launcher 占用/线材/分辨率不支持 | 释放相机；换 640×480 试 |
| 终端不刷新 | `printf` 没 flush | 用 `log::info` 或 `fflush(stdout)` |
| 跑几分钟变慢 | 每帧 new/delete 大对象/日志太多 | 复用对象；只在变化时打印；测内存 |
| 三个模型启动 OOM | 内存不够 | 只加载当前+下一个；非当前 `dual_buff=false` |
| 红绿灯把红色积木当红灯 | 负样本不足/阈值低 | 补负样本；提高阈值 |
| 号码牌 2/3 混淆 | 小目标/字体细/数据少 | 补样本；提高分辨率；3 帧投票 |
| 建筑区中心抖动 | bbox 中心不够准 | 框内轮廓/角点细化 + 标定 + 平滑 |

---

## 8. 验收清单

### 终端输出

- [ ] 每行包含 `frame/task/label/conf/box/detect_ms`；
- [ ] 默认只在确认结果变化时打印；
- [ ] `--verbose` 能每帧打印；
- [ ] 丢失目标后打印 `LOST`，不沿用旧结果；
- [ ] 正式 C++ 程序没有 `imshow` / `display` / Python 依赖；
      `uart/selftest_sender.py` 只是联调工具；
- [ ] 每 50 ms 稳定发送 11 字节帧，无目标时发 `AA 55 00 ... FF` 全 0 心跳；
- [ ] x/y 按小端发送，`AA 55 01 34 12 78 56 32 02 03 4B` 能被电控解析成 4660/22136；
- [ ] `chk` 为前 10 字节累加 `& 0xFF`，三个测试向量全部通过；
- [ ] 相机/推理卡住或串口重连时心跳不停，且不会发旧值；
- [ ] 电控 150 ms 收不到合法帧会进入失效状态；
- [ ] 同一个 `/dev/ttyS1` 同一时间只有一个程序打开；
- [ ] 阶段切换后不沿用上一阶段投票；
- [ ] 反向阶段命令若启用，帧格式已和视觉→电控帧分开约定。

### 识别

- [ ] 号码牌 1/2/3 各连续 20 次正确；
- [ ] 红绿灯红/绿/黄各连续 20 次正确；
- [ ] 建筑区中心/偏移稳定，`valid=false` 不输出旧值；
- [ ] 未点亮灯牌、红色积木、红色标识、空画面不误报；
- [ ] 3 帧投票后输出，低置信度不输出；
- [ ] 三个模型的类别顺序可追溯。

### 性能与稳定

- [ ] 单帧总耗时 < 50 ms；
- [ ] 连续 5 分钟不崩溃、不泄漏、FPS 稳定；
- [ ] 三个模型启动不 OOM；
- [ ] 相机/模型退出时资源释放。

### 仓库

- [ ] 不提交 `*.pt`、`*.onnx`、`*.cvimodel`、`*.mud`、`runs/`、`datasets/`；
- [ ] 代码遵守仓库规范（C++17、命名、`clang-format`、`-Wall -Wextra`）；
- [ ] 走 `feat/...` 分支 + PR，不直接改 `main`。

---

## 9. 参考资料

- MaixPy 文档首页：[https://wiki.sipeed.com/maixpy/doc/zh/](https://wiki.sipeed.com/maixpy/doc/zh/)
- YOLO 检测 API：[https://wiki.sipeed.com/maixpy/doc/zh/vision/yolov5.html](https://wiki.sipeed.com/maixpy/doc/zh/vision/yolov5.html)
- PC 训练自定义 YOLO：[https://wiki.sipeed.com/maixpy/doc/zh/vision/customize_model_yolo.html](https://wiki.sipeed.com/maixpy/doc/zh/vision/customize_model_yolo.html)
- 数据集格式：[https://wiki.sipeed.com/maixpy/doc/zh/pro/datasets.html](https://wiki.sipeed.com/maixpy/doc/zh/pro/datasets.html)
- 在线模型转换：[https://wiki.sipeed.com/maixpy/doc/zh/ai_model_converter/online_converter.html](https://wiki.sipeed.com/maixpy/doc/zh/ai_model_converter/online_converter.html)
- MaixCAM 手动转换：[https://wiki.sipeed.com/maixpy/doc/zh/ai_model_converter/maixcam.html](https://wiki.sipeed.com/maixpy/doc/zh/ai_model_converter/maixcam.html)
- 模型部署：[https://wiki.sipeed.com/maixpy/doc/zh/ai_model_converter/ai_model_deploy.html](https://wiki.sipeed.com/maixpy/doc/zh/ai_model_converter/ai_model_deploy.html)
- MaixHub 模型库：[https://maixhub.com/model/zoo](https://maixhub.com/model/zoo)
- MaixHub 工具箱：[https://maixhub.com/toolbox](https://maixhub.com/toolbox)
- MaixCDK：[https://github.com/sipeed/MaixCDK](https://github.com/sipeed/MaixCDK)
- MaixCDK YOLO11 示例：[https://github.com/sipeed/MaixCDK/tree/main/examples/nn_yolo11_detect](https://github.com/sipeed/MaixCDK/tree/main/examples/nn_yolo11_detect)
- 串口官方事实入门：[`uart/README.md`](uart/README.md)
- 本仓库 MaixCDK 工程说明：[`src/yolo_maixcam_cpp/README.md`](README.md)
- Ultralytics：[https://docs.ultralytics.com/](https://docs.ultralytics.com/)
- Netron：[https://netron.app/](https://netron.app/)
- AnyLabeling：[https://github.com/vietanhdev/anylabeling](https://github.com/vietanhdev/anylabeling)
- MakeSense：[https://www.makesense.ai/](https://www.makesense.ai/)
- CVAT：[https://www.cvat.ai/](https://www.cvat.ai/)

---

> 固定结论：**3 个专用模型，启动时加载，每帧只跑当前阶段的一个。**
> 阶段切换由主控决定，视觉只执行。视觉→电控的 11 字节帧已经固定（§2.12），
> 电控→视觉的阶段命令仍需双方另行约定。
