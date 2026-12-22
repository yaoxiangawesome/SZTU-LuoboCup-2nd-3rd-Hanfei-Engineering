# 号码牌识别 · 交接说明（2026-11-16）

> 给下一个接手 `src/plate/` 与 `src/plate_maixcam_cpp/` 的 AI/同学。
> 先读 `AGENTS.md`、`src/yolo_maixcam_cpp/README.md` §2.12 和本文。

## 0. 一句话现状

号码牌识别（OpenCV CPU 路径，非 NPU）已经在 MaixCAM 上跑通，并通过
**11 字节串口帧、50 ms 心跳**把 `plate` 字段发给电控。
当前最大的问题不是功能，而是**板端单帧仍然 350~500 ms**，离 50 ms 目标差一个数量级；
另外 2.mp4 这个场景两个版本都大面积识别失败，需要单独查数据/曝光。

## 1. 已完成

### 1.1 串口输出（本次提交）

- 协议：`src/yolo_maixcam_cpp/README.md` §2.12，11 字节、小端、前 10 字节累加校验。
- `main/src/uart_frame.*`：纯函数编码，PC 可单测（`tests/uart_frame_selftest.cpp`）。
- `main/src/uart_link.*`：独立 50 ms 心跳线程、快照 200 ms 超时发全 0、
  串口打开失败/写失败自动重试、不退出进程。
- `main.cpp`：每帧投票后 `publish()`；相机读失败/转换失败/重启时 `clear()`。
  号码牌模块只填 `plate`，`type/x/y/conf/light` 恒为 0。
- 参数：`--uart-port`、`--uart-baud`、`--uart-selftest`、`--dry-run`。
- 每秒状态行：`uart=1/0 tx=20/s`；verbose 帧日志现在包含
  `find=..ms grid=..ms roi=..ms`。

### 1.2 算法性能/鲁棒性（本次提交）

问题现场：板端失败帧出现 **1.5 s、27.8 s、31.7 s** 的耗时。根因是：

1. 兜底把 ROI 放大到最多 **4 MP** 再跑一遍；
2. 大块高亮区域（白色桌面/窗户）能通过“整幅 5%”的面积过滤，
   环带宽度最大 64 px，于是对它做 129×129 椭圆核 `dilate`，单帧几十亿次运算。

已做：

| 项 | 现在 |
| --- | --- |
| 兜底放大上限 | 0.6 MP（原 4 MP） |
| 兜底 ROI 上限 | 整幅 25%，超过直接跳过 |
| 亮块面积上限 | 整幅 2%（原 5%） |
| 亮块边长上限 | 短边的 1/3 |
| 第一遍预处理 | 3×3 open、min area 8、环带 ≤64（与旧版一致） |
| 兜底那一遍预处理 | 2×2 open、min area 3、环带 ≤12（救远处小灯珠） |
| 计时 | `PlateResult.find_ms/grid_ms/roi_ms`，verbose 和 CSV 都有 |

> 关键设计：**严格预处理只用于第一遍整幅图；放宽只用于兜底放大图。**
> 早期曾把 2×2/min 3 用到第一遍，58 张实拍图准确率从 100% 掉到 81%
> （小噪点把 8×8 网格搜乱）。不要改回去。

### 1.3 验证结果

- PC CTest：`ctest --test-dir build` 3/3 通过（plate / traffic light / uart frame）。
- 58 张实拍图（`data/plate_image/0..3`，不入库）：
  - 老算法 58/58，平均 4.7 ms，6 帧走放大；
  - 新算法 58/58，平均 4.0 ms，0 帧走放大；
  - 0 类 6 张全部正确拒识。
- 3 个 mp4（640×480，563 帧）全帧 + 3 帧投票模拟：
  - 1.mp4：老 328 帧正确 / 1 帧错误；新 304 / 3；两版都没有确认过错误路线；
  - 2.mp4：老 49 / 20，新 41 / 24；两版都没有确认过错误路线；
  - 3.mp4：老 388 / 2，新 383 / 6。
  - 新算法 PC 上约快 **2 倍**，走放大次数少 **2~3 倍**。

## 2. 下一步要改什么（按优先级）

### P0：板端速度 370~500 ms → < 50 ms

1. 重新部署最新二进制（见 §4），跑 `--verbose`，记录 `find` / `grid` / `roi`。
2. 若 `find` 占大头（最可能）：改成 **ROI-first**——
   用便宜的红色/亮块掩膜（可以先在 1/2 降采样图上找）定位灯牌 ROI，
   然后只在 ROI 内做 HSV、亮芯、连通块。避免每帧对整幅图做
   `cvtColor + split + morphology + connectedComponentsWithStats`。
3. 若 `grid` 占大头：减少角度粗搜步长/裁剪掩膜数量，或先粗后细只对前几名候选做精搜。
4. 若 `roi` 占大头：检查兜底是否仍频繁触发，考虑隔 2~3 帧才做一次兜底。

### P1：2.mp4 为什么两版都只有 ~9% 正确

- 抽帧人工看：运动模糊？旋转/透视过大？过曝/欠曝？偏色？
- 用这些帧重新标定 `kCoreMinValue(230)`、`kCoreMaxSaturation(160)`、
  `kMinRingRed(30)`；考虑按帧内亮度分位数归一化，抵消自动曝光漂移。
- 补数据集：目前只有 58 张，35 张是数字 3，负样本只有 6 张，严重不平衡。

### P2：把兜底丢掉的有效帧补回来

- 1.mp4 里新算法比老算法少 1 类被放大救回的帧。
- 可允许“中等大小 ROI”每隔 2~3 帧做一次放大兜底；仍然限制 0.6 MP。

### P3：错误结果收紧（可选）

- 全帧统计里，4 个错误结果的 `best` 都是 8、`second` 都是 19。
- 3 帧投票已经能挡住（错误最长连续 2 帧），不会确认错误路线。
- 如果要更保守，可让“兜底放大路径”在 `best >= 7` 时直接 `valid=false`；
  会损失一部分正确帧，必须重新跑 §1.3 的基准再决定。

### P4：分辨率

- 板端目前 640×360，视频是 640×480。速度达标后优先 `--width 640 --height 480`；
  再考虑 1280×720。不要在没有解决 `find` 耗时前上 720p。

## 3. 重要文件

```text
src/plate/plate_recognizer.*            算法（阈值/模板/网格搜索/兜底）
src/plate_maixcam_cpp/main/src/main.cpp 相机、3 帧投票、串口快照
src/plate_maixcam_cpp/main/src/uart_frame.* 11 字节纯函数编码
src/plate_maixcam_cpp/main/src/uart_link.*  50 ms 心跳、快照超时、串口重连
src/plate_maixcam_cpp/tests/uart_frame_selftest.cpp  PC 帧编码单测
src/yolo_maixcam_cpp/README.md §2.12     串口协议原文
src/yolo_maixcam_cpp/uart/README.md §5.4 电控速查表
data/plate_image/0..3 + *.mp4            实拍数据（不入库）
```

## 4. 构建、测试、部署

```bash
# PC 回归
cmake -S . -B build && cmake --build build -j"$(nproc)"
ctest --test-dir build --output-on-failure

# MaixCAM 交叉编译
cd src/plate_maixcam_cpp
export MAIXCDK_PATH=/path/to/MaixCDK
export CMAKE_POLICY_VERSION_MINIMUM=3.5
maixcdk build -p maixcam

# 设备
scp -r dist/hf_plate_recognizer_cpp_release/* root@<IP>:/root/Projects/RoboMaster/test/
cd /root/Projects/RoboMaster/test
md5sum hf_plate_recognizer_cpp   # 本次提交对应的产物见下
./hf_plate_recognizer_cpp --verbose
```

本次提交时 `dist/hf_plate_recognizer_cpp_release/hf_plate_recognizer_cpp` 的 MD5：
`ed9ae624af6ce5bc07b71c63313c4843`（重新编译后以实际值为准）。

## 5. 注意事项

- **不要提交** `build/`、`dist/`、`data/`、`MaixCDK/`；`MaixCDK/` 是本地 SDK 克隆，未跟踪。
- `src/plate_maixcam_cpp/tools/record_video.py` 在工作区被清空（0 字节），
  本次没有提交这个删除。需要恢复时：
  `git checkout HEAD -- src/plate_maixcam_cpp/tools/record_video.py`。
- 串口 `/dev/ttyS1` 同一时间只能被一个程序打开；跑本程序前先结束
  yolo 实现、`selftest_sender.py` 或其它占用者。
- 号码牌模块 `type/x/y/conf/light` 恒为 0，只填 `plate`；电控负责锁存最后一次非 0 的 `plate`。
- 不确定时输出 `valid=false`，不要为了“有结果”放宽 `kMaxHamming`。
