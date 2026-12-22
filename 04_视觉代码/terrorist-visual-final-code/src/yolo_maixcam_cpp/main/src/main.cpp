// MaixCAM Lite：号码牌 / 红绿灯两阶段 YOLO11 识别 + UART1 上报。
//
// 启动后先跑 numdetect.mud，只向电控发送号码牌字段（light=0、建筑区字段=0）。
// 电控连发 3 次 AA 02 防丢，视觉收到第一次就切换到 lightdetect.mud，
// 号码牌字段固定为 0。
// 视觉 -> 电控固定 11 字节帧、50 ms 心跳，格式见 README §2.12。
#include "maix_app.hpp"
#include "maix_basic.hpp"
#include "maix_camera.hpp"
#include "maix_image.hpp"
#include "maix_time.hpp"
#if defined(__has_include)
#if __has_include("maix_pinmap.hpp")
#include "maix_pinmap.hpp"
#define HF_YOLO_HAS_PINMAP 1
#endif
#endif

#include "uart_link.hpp"
#include "yolo_runner.hpp"

#include <cctype>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <exception>
#include <memory>
#include <string>

using namespace maix;
using hf::vision::Detection;
using hf::vision::UartLink;
using hf::vision::UartState;
using hf::vision::YoloRunner;

namespace {

// 模型放在 MaixCAM 的 /root/model/ 下，.mud 和 .cvimodel 必须同目录。
constexpr char kPlateModelPath[] = "/root/model/model_12633.mud";
constexpr char kLightModelPath[] = "/root/model/model_12634.mud";

// 串口与心跳。协议本身固定在 uart_link.cpp 里。
constexpr char kUartPort[] = "/dev/ttyS1";
constexpr int kUartBaudrate = 115200;

// 相机。号码牌需要分辨率，1280x720 在 1 m 处每格约 11 px。
constexpr int kCamWidth = 1280;
constexpr int kCamHeight = 720;
constexpr int kCamFps = 30;
constexpr int kSkipFrames = 10;
constexpr int kReadTimeoutMs = 300;

// 模型阈值与投票。
constexpr float kPlateConf = 0.45f;
constexpr float kLightConf = 0.45f;
constexpr float kIouThreshold = 0.45f;
constexpr int kConfirmFrames = 3;

// 相机故障恢复。
constexpr int kMaxReadFailures = 30;
constexpr int kReadRetrySleepMs = 10;
constexpr int kCameraReopenDelayMs = 300;
constexpr int kCameraOpenRetries = 3;
constexpr int kCameraOpenRetryDelayMs = 500;

enum class Stage { kPlate, kLight };

void usage(const char* program) {
  std::printf(
      "用法：%s [选项]\n"
      "  无参数时先识别号码牌；收到第一次 AA 02 后自动切到红绿灯"
      "（电控连发 3 次防丢）。\n"
      "  --verbose        每帧打印识别结果\n"
      "  -h, --help       显示本帮助\n",
      program);
}

bool parse_args(int argc, char* argv[], bool& verbose) {
  for (int i = 1; i < argc; ++i) {
    // MaixCAM launcher 通过 auto_start.txt 启动时会附加这个参数，忽略即可。
    if (std::strcmp(argv[i], "auto_start") == 0) {
      continue;
    }
    if (std::strcmp(argv[i], "--verbose") == 0) {
      verbose = true;
    } else if (std::strcmp(argv[i], "-h") == 0 ||
               std::strcmp(argv[i], "--help") == 0) {
      usage(argv[0]);
      std::exit(0);
    } else {
      log::error("未知参数：%s", argv[i]);
      usage(argv[0]);
      return false;
    }
  }
  return true;
}

std::string lower_copy(const std::string& text) {
  std::string result = text;
  for (char& c : result) {
    c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
  }
  return result;
}

// 号码牌模型类别 -> 路线编号 1/2/3；未知返回 0。
int plate_digit_from_label(const std::string& label) {
  const std::string name = lower_copy(label);
  if (name == "digit_1" || name == "digit1" || name == "1") return 1;
  if (name == "digit_2" || name == "digit2" || name == "2") return 2;
  if (name == "digit_3" || name == "digit3" || name == "3") return 3;
  return 0;
}

// 红绿灯模型类别 -> 协议编号 1/2/3（红/绿/黄）；未知返回 0。
int light_code_from_label(const std::string& label) {
  const std::string name = lower_copy(label);
  if (name == "red") return 1;
  if (name == "green") return 2;
  if (name == "yellow") return 3;
  return 0;
}

// 连续 3 帧同标签才确认；当前帧无结果时输出 0，不沿用上一帧。
// 短暂丢帧不清掉已确认结果，连续丢失 kLostFrames 帧后才需要重新投票。
class LabelVoter {
 public:
  explicit LabelVoter(int need) : need_(need) {}

  int update(int label) {
    if (label <= 0) {
      run_label_ = 0;
      run_count_ = 0;
      if (confirmed_ != 0 && ++invalid_count_ >= kLostFrames) {
        confirmed_ = 0;
      }
      return 0;
    }
    invalid_count_ = 0;
    if (label == run_label_) {
      ++run_count_;
    } else {
      run_label_ = label;
      run_count_ = 1;
    }
    if (run_count_ >= need_) confirmed_ = label;
    return confirmed_ == label ? label : 0;
  }

  void reset() {
    run_label_ = 0;
    run_count_ = 0;
    confirmed_ = 0;
    invalid_count_ = 0;
  }

 private:
  static constexpr int kLostFrames = 10;

  int need_;
  int run_label_ = 0;
  int run_count_ = 0;
  int confirmed_ = 0;
  int invalid_count_ = 0;
};

// MaixCAM 的 UART1（A19/A18）不是默认复用功能，必须先 pinmap。
bool configure_uart_pins(std::string& error) {
#ifdef HF_YOLO_HAS_PINMAP
  try {
    if (peripheral::pinmap::set_pin_function("A19", "UART1_TX") !=
        err::ERR_NONE) {
      error = "设置 A19=UART1_TX 失败";
      return false;
    }
    if (peripheral::pinmap::set_pin_function("A18", "UART1_RX") !=
        err::ERR_NONE) {
      error = "设置 A18=UART1_RX 失败";
      return false;
    }
  } catch (std::exception& e) {
    error = std::string("pinmap 异常：") + e.what();
    return false;
  }
  return true;
#else
  error = "当前 MaixCDK 未提供 maix_pinmap.hpp；请手动把 A19/A18 配成 UART1";
  return false;
#endif
}

std::unique_ptr<camera::Camera> open_camera(int width, int height, int fps) {
  for (int attempt = 1; attempt <= kCameraOpenRetries; ++attempt) {
    try {
      std::unique_ptr<camera::Camera> cam(new camera::Camera(
          width, height, image::Format::FMT_RGB888, nullptr, fps));
      for (int i = 0; i < kSkipFrames; ++i) {
        image::Image* warm = nullptr;
        try {
          warm = cam->read(true, kReadTimeoutMs);
        } catch (std::exception& e) {
          log::warn("相机预热丢帧：%s", e.what());
        }
        delete warm;
      }
      log::info("[yolo] 相机已打开：%dx%d @ %d FPS", cam->width(),
                cam->height(), static_cast<int>(cam->fps()));
      return cam;
    } catch (std::exception& e) {
      log::warn("打开相机失败（第 %d/%d 次）：%s", attempt,
                kCameraOpenRetries, e.what());
      if (attempt < kCameraOpenRetries) {
        time::sleep_ms(kCameraOpenRetryDelayMs);
      }
    }
  }
  return nullptr;
}

void log_labels(const char* task, const YoloRunner& runner) {
  std::string labels;
  for (const std::string& label : runner.labels()) {
    if (!labels.empty()) labels += ',';
    labels += label;
  }
  log::info("[yolo] %s 模型类别：%s", task, labels.c_str());
}

}  // namespace

int run(int argc, char* argv[]) {
  bool verbose = false;
  if (!parse_args(argc, argv, verbose)) return 1;

  // 先起心跳：模型加载、相机打开期间也让电控持续收到全 0 帧。
  UartLink uart;
  std::string error;
  if (!configure_uart_pins(error)) {
    log::error("[uart] %s", error.c_str());
  }
  if (uart.open(kUartPort, kUartBaudrate, error)) {
    log::info("[uart] 串口已打开：%s @ %d 8N1", kUartPort, kUartBaudrate);
  } else {
    log::error("[uart] %s；心跳线程会持续重试", error.c_str());
  }
  uart.start();

  // 号码牌模型是启动必需项；红绿灯模型允许启动时先缺失，切换前再试一次。
  YoloRunner plate;
  if (!plate.load(kPlateModelPath, kPlateConf, kIouThreshold, error)) {
    log::error("[yolo] %s", error.c_str());
    return 1;
  }
  log_labels("plate", plate);

  YoloRunner light;
  if (light.load(kLightModelPath, kLightConf, kIouThreshold, error)) {
    log_labels("light", light);
  } else {
    log::warn("[yolo] %s；切换时会再次尝试加载", error.c_str());
  }

  std::unique_ptr<camera::Camera> cam =
      open_camera(kCamWidth, kCamHeight, kCamFps);
  if (!cam) {
    // 相机暂时打不开也继续运行：心跳线程照常发全 0，主循环持续重试。
    log::error("[yolo] 暂时无法打开相机，将持续重试并发送全 0 心跳");
  }

  Stage stage = Stage::kPlate;
  LabelVoter voter(kConfirmFrames);
  int last_confirmed = 0;
  int read_failures = 0;
  std::uint64_t frame_id = 0;

  while (!app::need_exit()) {
    // 电控命令由心跳线程解析；主循环只负责切换阶段和清空投票。
    if (uart.consume_switch_request()) {
      if (stage == Stage::kPlate) {
        stage = Stage::kLight;
        voter.reset();
        last_confirmed = 0;
        uart.publish(UartState{});
        log::info("[yolo] 已切换到红绿灯模型，plate 字段固定为 0");
        if (!light.loaded()) {
          if (light.load(kLightModelPath, kLightConf, kIouThreshold, error)) {
            log_labels("light", light);
          } else {
            log::error("[yolo] %s；light 字段将保持 0", error.c_str());
          }
        }
      }
    }

    if (!cam) {
      uart.clear();
      time::sleep_ms(kCameraReopenDelayMs);
      cam = open_camera(kCamWidth, kCamHeight, kCamFps);
      continue;
    }

    const std::uint64_t read_start_us = time::ticks_us();
    image::Image* img = nullptr;
    try {
      img = cam->read(true, kReadTimeoutMs);
    } catch (std::exception& e) {
      if (read_failures == 0) log::warn("读取摄像头失败：%s", e.what());
      img = nullptr;
    }
    const std::uint64_t read_ms = (time::ticks_us() - read_start_us) / 1000;

    if (img == nullptr) {
      ++read_failures;
      uart.clear();  // 没有当前帧时必须发全 0
      if (read_failures >= kMaxReadFailures) {
        log::error("[yolo] 连续读取摄像头失败 %d 次，重启相机", read_failures);
        cam->close();
        cam.reset();
        voter.reset();
        last_confirmed = 0;
        read_failures = 0;
        time::sleep_ms(kCameraReopenDelayMs);
        cam = open_camera(kCamWidth, kCamHeight, kCamFps);
      } else {
        time::sleep_ms(kReadRetrySleepMs);
      }
      continue;
    }
    read_failures = 0;

    const std::uint64_t detect_start_us = time::ticks_us();
    Detection detection;
    std::string detect_error;
    bool detected = false;
    if (stage == Stage::kPlate) {
      detected = plate.detect(*img, detection, detect_error);
    } else {
      detected = light.detect(*img, detection, detect_error);
    }
    const std::uint64_t detect_ms = (time::ticks_us() - detect_start_us) / 1000;

    int code = 0;
    if (detected && detection.valid) {
      code = stage == Stage::kPlate
                 ? plate_digit_from_label(detection.label)
                 : light_code_from_label(detection.label);
    }
    const int confirmed = voter.update(code);

    UartState state;
    if (stage == Stage::kPlate) {
      state.plate = static_cast<std::uint8_t>(confirmed);
    } else {
      state.light = static_cast<std::uint8_t>(confirmed);
    }
    uart.publish(state);

    const char* task = stage == Stage::kPlate ? "plate" : "light";
    if (confirmed != last_confirmed) {
      if (confirmed == 0) {
        log::info("[YOLO] ts=%llu frame=%llu task=%s LOST",
                  static_cast<unsigned long long>(read_start_us * 1000),
                  static_cast<unsigned long long>(frame_id), task);
      } else {
        log::info(
            "[YOLO] ts=%llu frame=%llu task=%s label=%d conf=%.2f "
            "box=(%d,%d,%d,%d) detect=%llums",
            static_cast<unsigned long long>(read_start_us * 1000),
            static_cast<unsigned long long>(frame_id), task, confirmed,
            static_cast<double>(detection.score), detection.x, detection.y,
            detection.w, detection.h,
            static_cast<unsigned long long>(detect_ms));
      }
      last_confirmed = confirmed;
    }

    if (verbose) {
      log::info(
          "[YOLO] ts=%llu frame=%llu task=%s raw=%s conf=%.2f "
          "box=(%d,%d,%d,%d) confirmed=%d detect=%llums read=%llums fps=%.1f",
          static_cast<unsigned long long>(read_start_us * 1000),
          static_cast<unsigned long long>(frame_id), task,
          detection.valid ? detection.label.c_str() : "none",
          static_cast<double>(detection.score), detection.x, detection.y,
          detection.w, detection.h, confirmed,
          static_cast<unsigned long long>(detect_ms),
          static_cast<unsigned long long>(read_ms),
          static_cast<double>(time::fps()));
    }

    delete img;
    ++frame_id;
  }

  if (cam) {
    cam->close();
    cam.reset();
  }
  uart.stop();
  log::info("[yolo] 退出，共处理 %llu 帧",
            static_cast<unsigned long long>(frame_id));
  return 0;
}

int main(int argc, char* argv[]) {
  sys::register_default_signal_handle();
  CATCH_EXCEPTION_RUN_RETURN(run, -1, argc, argv);
}
