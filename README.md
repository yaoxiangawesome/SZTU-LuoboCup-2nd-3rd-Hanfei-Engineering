# 深技大第二、第三届萝卜杯悍匪队工程文件

深圳技术大学第二、第三届萝卜杯（悍匠萝卜杯）校内赛悍匪队参赛工程汇总：赛车 3D 模型、硬件工程文件、电控代码与视觉代码。

## 团队分工

| 模块 | 负责人 | 负责内容 |
| --- | --- | --- |
| 硬件 | Wise | 小车主控板、遥控器硬件工程（嘉立创 EDA 专业版） |
| 电控 | 泽锴 | 底盘驱动、循迹、麦轮解算、PID、灰度传感器 |
| 电控 | 鸿弟 | 机械臂、舵机驱动、通信、LoRa 驱动、视觉协议标定 |
| 视觉 | 吴槿烨、朱铭谦 | MaixCAM Lite 两阶段识别（号码牌 + 红绿灯）与 UART 串口上报 |

## 目录结构

```text
.
├── 01_3D模型/
│   └── 校内赛赛车整车3D模型.SLDASM       # SolidWorks 整车装配模型
├── 02_硬件工程/
│   ├── 校内赛_小车主控板硬件工程.epro2    # 嘉立创 EDA 专业版工程
│   └── 校内赛_遥控器硬件工程.epro2        # 嘉立创 EDA 专业版工程
├── 03_电控代码/                          # STM32F103 电控工程（Terrorists 仓库 original 分支）
│   ├── Chassis_Arm_Combined/             # 整车整合工程：底盘 + 机械臂，实际参赛烧录版本
│   ├── Chassis_Control/                  # 底盘单模块工程：麦轮运动控制 + 灰度循迹 + 视觉跟踪
│   ├── Arm/                              # 机械臂单模块代码：4 自由度总线舵机，USART3
│   ├── shijuemokuai/                     # 视觉通信模块：与视觉处理板串口通信、按阶段切换识别模型
│   └── lora/                             # LoRa 通信模块：遥控端采集按键与双摇杆，每 40ms 发送 8 字节帧
└── 04_视觉代码/
    └── terrorist-visual-final-code/      # MaixCAM Lite 视觉完赛代码（YOLO11 两阶段识别 + UART 上报）
```

## 模块说明

### 01_3D模型

- `校内赛赛车整车3D模型.SLDASM`：校内赛赛车整车 SolidWorks 装配模型，使用 SolidWorks 打开。

### 02_硬件工程

- `校内赛_小车主控板硬件工程.epro2`：校内赛小车主控板工程，使用嘉立创 EDA 专业版（editorVersion 4.1.128）打开。
- `校内赛_遥控器硬件工程.epro2`：校内赛遥控器工程，使用嘉立创 EDA 专业版（editorVersion 4.1.128）打开。

### 03_电控代码

STM32F103RCTx + HAL 库，CMake + arm-none-eabi-gcc 构建；可用 CLion 打开带 `CMakeLists.txt` 的工程目录，或用 STM32CubeMX / STM32CubeIDE 打开 `.ioc`。

- `Chassis_Arm_Combined/`：整车整合工程，底盘和机械臂跑在同一块 STM32F103RCTx 上，是实际参赛烧录的版本。`app_robot.c` 统一调度 10ms 任务，支持手动、自动任务、循迹调试三种模式。
- `Chassis_Control/`：底盘单模块工程，麦轮运动控制加灰度循迹、视觉跟踪。
- `Arm/`：机械臂单模块代码，4 自由度总线舵机，走 USART3，需要并入舵机总线工程编译。
- `shijuemokuai/`：视觉通信模块（`new_test.1-no.4/`），和视觉处理板串口通信、按阶段切换识别模型，同时接收 LoRa 遥控帧并驱动机械臂舵机。
- `lora/`：LoRa 通信模块，遥控端采集按键和双摇杆，组 8 字节帧每 40ms 发给车。

详细说明见 `03_电控代码/README.md`。

### 04_视觉代码

运行在 **MaixCAM Lite 无屏版** 上的 **YOLO11 两阶段识别 + UART 串口上报**，代码位于 `04_视觉代码/terrorist-visual-final-code/src/yolo_maixcam_cpp/`。

- **阶段一（号码牌）**：使用 `numdetect.mud` 识别号码牌 `1 / 2 / 3`；
- **阶段二（红绿灯）**：收到电控一次 `AA 02` 命令后，切换到 `lightdetect.mud` 识别红 / 绿 / 黄；
- **串口协议**：视觉 → 电控固定 11 字节帧、50ms 心跳，不因相机或模型异常停发；
- **多帧投票**：连续 3 帧结果一致才确认输出，当前帧无结果时对应字段发 0；
- **构建**：MaixCDK（`maixcdk build -p maixcam`，目标平台 MaixCAM Lite），产物在 `dist/yolov3_release/`。

详细说明见 `04_视觉代码/terrorist-visual-final-code/README.md`。

## 来源与归档说明

- 视觉代码取自 [meguminohusband/terrorist-visual-final-code](https://github.com/meguminohusband/terrorist-visual-final-code)（默认分支 `feat/integrate-models`，commit `464c0d3`），保留完整仓库目录结构、模型与文档。
- 电控代码取自 [ZeKai-Lee/Terrorists](https://github.com/ZeKai-Lee/Terrorists/tree/original) 的 `original` 分支（commit `126a7aa`），保留各子工程目录结构与原 README。
- 3D 模型与硬件工程由队内提供，已按功能重命名归类。