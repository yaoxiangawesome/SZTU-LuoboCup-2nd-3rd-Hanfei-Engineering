# 悍匪队校内赛视觉完赛代码

RoboMaster 校内赛（悍匠萝卜杯）悍匪队视觉组完赛代码仓库。

本仓库只保留最终完赛方案：运行在 **MaixCAM Lite 无屏版** 上的
**YOLO11 两阶段识别 + UART 串口上报**，代码位于
[`src/yolo_maixcam_cpp/`](src/yolo_maixcam_cpp/)。

- **阶段一（号码牌）**：使用 `numdetect.mud` 识别号码牌 `1 / 2 / 3`；
- **阶段二（红绿灯）**：收到电控一次 `AA 02` 命令后，切换到 `lightdetect.mud`
  识别红 / 绿 / 黄；
- **串口协议**：视觉 → 电控固定 11 字节帧、50 ms 心跳，不因相机/模型异常停发；
- **多帧投票**：连续 3 帧结果一致才确认输出，当前帧无结果时对应字段发 0；
- 建筑区不参与识别，协议中的 `type / x / y / conf` 恒为 0。

详细算法、训练转换流程、参数说明和验收清单见
[`src/yolo_maixcam_cpp/README.md`](src/yolo_maixcam_cpp/README.md)；
串口接线与协议速查见
[`src/yolo_maixcam_cpp/uart/README.md`](src/yolo_maixcam_cpp/uart/README.md)。

> **所有代码改动都必须走「先建分支 → 开发 → 提 PR → 评审合并」流程，禁止直接在 `main` 上提交。**

## 目录结构

```text
.
├── AGENTS.md                     # 原项目开发/算法说明
├── README.md
├── docs/
│   ├── agents/                   # agent/skill 配置
│   ├── image/                    # 灯牌/红绿灯参考图、场地示意图、实拍视频
│   ├── 视觉组任务说明.md
│   ├── 红绿灯识别与控车.md
│   └── 萝卜杯规则手册1.0.docx
├── models/
│   ├── plate/v5/                 # 号码牌模型 v5（digit_1 / digit_2 / digit_3）
│   └── traffic_light/v3/         # 红绿灯模型 v3（red / green / yellow）
└── src/
    └── yolo_maixcam_cpp/         # 最终完赛代码：YOLO 两阶段识别（MaixCDK C++）
        ├── app.yaml              # MaixCDK APP 配置（id: yolov3，version: 3.0.0）
        ├── CMakeLists.txt
        ├── main/
        │   ├── CMakeLists.txt
        │   ├── Kconfig
        │   └── src/
        │       ├── main.cpp          # 主循环、阶段切换、3 帧投票
        │       ├── yolo_runner.*     # 单个 YOLO11 模型加载与推理
        │       ├── uart_link.*       # 50 ms 心跳、串口重连、AA 02 接收
        │       ├── uart_frame.*      # 11 字节协议帧编码（纯函数）
        │       └── serial_port.*     # termios 串口读写
        ├── uart/
        │   ├── README.md         # 串口接线、引脚、协议联调
        │   └── selftest_sender.py
        └── README.md             # 完整实现说明（训练、转换、部署、验收）
```

## 构建

最终程序使用 **MaixCDK** 在 x86_64 Linux（Ubuntu ≥ 20.04）或 Docker 中构建，
目标平台为 MaixCAM Lite；不依赖 OpenCV：

```bash
source /path/to/venv/bin/activate
cd src/yolo_maixcam_cpp
export MAIXCDK_PATH=/path/to/MaixCDK
export CMAKE_POLICY_VERSION_MINIMUM=3.5
maixcdk build -p maixcam
```

- `CMAKE_POLICY_VERSION_MINIMUM=3.5` 是 CMake 4.x 的兼容设置；
- 最后一步会调用 `python` 拷贝产物，只有 `python3` 的系统需要激活带 `python` 的 venv；
- 产物在 `dist/<app.yaml 的 id>_release/`（当前为 `dist/yolov3_release/`）。

训练/转换产物已整合在仓库中：

```text
models/
├── plate/v5/                    # 号码牌模型 v5（digit_1 / digit_2 / digit_3）
│   └── weights/
│       ├── best.pt / last.pt
│       ├── v5_416.onnx
│       └── maixhub-model-convert-maixcam-12633/
│           ├── model_12633.mud
│           └── model_12633.cvimodel
└── traffic_light/v3/            # 红绿灯模型 v3（red / green / yellow）
    └── weights/
        ├── best.pt / last.pt
        ├── tl_v3_416.onnx
        └── maixhub-model-convert-maixcam-12634/
            ├── model_12634.mud
            └── model_12634.cvimodel
```

部署时把对应的 `.mud` 和 `.cvimodel` 成对放到 MaixCAM 上。程序默认读取：

```text
/root/model/model_12633.mud   # 号码牌模型（类别 digit_1 / digit_2 / digit_3）
/root/model/model_12634.mud   # 红绿灯模型（类别 red / green / yellow）
```

`.mud` 与对应的 `.cvimodel` 必须同目录，具体路径在
`src/yolo_maixcam_cpp/main/src/main.cpp` 顶部配置。训练与转换方法见
[`src/yolo_maixcam_cpp/README.md`](src/yolo_maixcam_cpp/README.md) §3。

## 运行

编译产物传到 MaixCAM Lite 后运行：

```bash
# 正式运行：先识别号码牌；收到一次 AA 02 后自动切到红绿灯
./yolov3

# 每帧打印原始类别、置信度、框和投票结果
./yolov3 --verbose

# 查看帮助
./yolov3 --help
```

- MaixCAM Launcher 通过 `auto_start.txt` 启动时附加的 `auto_start` 参数会被忽略；
- 号码牌模型是启动必需项；红绿灯模型启动时缺失只告警，真正切换时会再次加载；
- 串口打不开或相机读取失败不会退出：心跳线程每 50 ms 重试，并持续发送全 0 帧；
- 无屏版不初始化 display，所有输出在终端。

## 串口协议摘要

- 串口：`/dev/ttyS1`（UART1，A19 TX / A18 RX），`115200 8N1`，3.3 V TTL；
- 视觉 → 电控：固定 11 字节帧，50 ms 心跳：

```text
AA 55 | type | x(2B LE) | y(2B LE) | conf | light | plate | chk
```

- `chk` 为前 10 字节（含 `AA 55`）累加 `& 0xFF`，多字节整数为小端；
- `light`：0=未知 1=红 2=绿 3=黄；`plate`：0=未识别 1/2/3=号码牌；
- 电控 → 视觉：`AA 02`，收到一次即从号码牌阶段切换到红绿灯阶段。

完整帧定义、测试向量、联调步骤和故障处理见
[`src/yolo_maixcam_cpp/README.md` §2.12](src/yolo_maixcam_cpp/README.md#212-和电控的-uart已定协议)
和 [`src/yolo_maixcam_cpp/uart/README.md`](src/yolo_maixcam_cpp/uart/README.md)。

## 相关文档

- [docs/视觉组任务说明.md](docs/视觉组任务说明.md)：任务边界、接口、时序、验收标准。
- [docs/红绿灯识别与控车.md](docs/红绿灯识别与控车.md)：隧道红绿灯流程与控车约定。
- [docs/萝卜杯规则手册1.0.docx](docs/萝卜杯规则手册1.0.docx)：比赛规则原文。
- [AGENTS.md](AGENTS.md)：原项目算法/工程约束说明。

## 代码规范

- 语言标准 **C++17**，命名空间 `hf::vision`。
- 提交前用 **clang-format** 格式化：缩进 2 空格，行宽 100。
- 命名：类/结构体 `PascalCase`，函数和变量 `snake_case`，成员变量尾部加 `_`，常量 `kPascalCase`。
- 阈值、曝光、路径等参数集中放在模块文件顶部，不要在代码里写魔法数字。
- 编译开启 `-Wall -Wextra`，不要留下未使用变量、隐式转换等警告。
- 正式算法文件不要留调试残留；公共函数写清参数含义、单位和返回值；关键算法注明思路或来源。
- 程序里不得写死号码、路线或灯色，所有识别结果必须来自当前帧的模型输出。

## Git 工作流（新手必读）

**标准流程只有一条：先建分支 → 再写代码 → 推分支 → 提 PR → 评审通过后合并。`main` 始终保持可编译、可运行，任何人都不要直接改动。**

### 1. 一次性准备

```bash
git clone git@github.com:<组织>/<仓库>.git
cd <仓库>

git config --global user.name "你的名字"
git config --global user.email "你的邮箱"
```

### 2. 每次开发的标准流程

```bash
git switch main
git pull --ff-only

git switch -c feat/<简短描述>

git status
git diff
git add -p
git diff --staged
git commit -m "feat(yolo_maixcam_cpp): 简要说明"

git fetch origin
git rebase origin/main
git push -u origin feat/<简短描述>
```

在 GitHub 上创建 Pull Request，目标分支选 `main`。描述写清三件事：

1. 改了什么；
2. 为什么改（关联 issue）；
3. 怎么验证（编译、测试或实车结果）。

至少 1 名组员 review 通过后，选择 **Squash and merge** 合并，并在 GitHub 上删除功能分支。
合并后回到 `main`：

```bash
git switch main
git pull --ff-only
git branch -D feat/<简短描述>
```

### 3. 常用撤销操作

| 场景 | 命令 |
| --- | --- |
| 改错了文件，还没 `add` | `git restore <file>` |
| `add` 错了，想取消暂存 | `git restore --staged <file>` |
| 提交信息写错或漏了文件，且**还没 push** | 改好后 `git commit --amend` |
| 已 push 的提交有错 | 不要改历史，补一个新提交 `git commit -m "fix: ..."` |
| 想撤销某个已提交的改动 | `git revert <commit>` |
| 临时切分支但不想提交当前改动 | `git stash`，回来后 `git stash pop` |

### 4. 分支命名与硬性要求

| 分支 | 用途 | 示例 |
| --- | --- | --- |
| `feat/<功能>` | 新功能 | `feat/uart-reconnect` |
| `fix/<问题>` | 缺陷修复 | `fix/vote-reset` |
| `perf/<优化>` | 性能优化 | `perf/inference-latency` |
| `hotfix/<问题>` | 比赛/紧急修复 | `hotfix/model-path` |

- **禁止直接在 `main` 上提交或 push**，包括管理员。
- **禁止对 `main` 强推**；个人功能分支需要强推时使用 `--force-with-lease`。
- **禁止未提 PR 就合并代码**；紧急情况下可先合并，但赛后必须补评审。
- PR 尽量小于 400 行，改动过大请拆分。
- 不要自己 review 并合并自己的 PR。
- PR 合入后删除功能分支。

## 提交信息规范

格式：

```text
<type>(<scope>): <subject>
```

- `type`：`feat`（新功能）、`fix`（修复）、`perf`（优化）、`refactor`（重构）、`docs`（文档）、`test`（测试）、`build`（构建/依赖）、`chore`（杂项）。
- `scope`：模块名，如 `yolo_maixcam_cpp`、`uart`、`docs`。
- `subject`：中文，祈使句，不超过 50 字，结尾不加句号。

示例：

```text
feat(yolo_maixcam_cpp): 新增两阶段识别与串口上报
fix(yolo_maixcam_cpp): 兼容 launcher 自启附加的 auto_start 参数
docs(uart): 补充 11 字节帧字节序与校验说明
```

## 不要提交

- `build/`、`dist/`、`log/`、编译产物（`.o`、可执行文件、`compile_commands.json`）
- 除 `models/` 下已整合的最终模型外，其他模型权重（`*.mud`、`*.cvimodel`、`*.pt`、`*.onnx`）、大型数据集、训练视频
- IDE 本地配置（`.vscode/`、`.idea/`）、密码/密钥、本地绝对路径
