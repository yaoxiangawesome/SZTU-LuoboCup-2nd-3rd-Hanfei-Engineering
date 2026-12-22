#pragma once

#include <atomic>
#include <cstdint>
#include <mutex>
#include <string>
#include <thread>

#include "serial_port.hpp"
#include "uart_frame.hpp"

namespace hf::vision {

// 11 字节帧的字段和编码见本模块的 uart_frame.*，
// 协议原文见 src/yolo_maixcam_cpp/README.md §2.12。
// 建筑区不做识别，type/x/y/conf 永远为 0。

// 只管“发字节”：保存识别快照，每 50 ms 发一帧；同时非阻塞接收电控命令。
// 识别线程调用 publish()，心跳线程独立运行，主循环卡住也不会停发。
class UartLink {
 public:
  UartLink() = default;
  ~UartLink();

  UartLink(const UartLink&) = delete;
  UartLink& operator=(const UartLink&) = delete;

  // 首次打开失败不退出；心跳线程会持续重试，直到串口可用。
  bool open(const std::string& port, int baudrate, std::string& error);
  void start();
  void stop();

  // 识别线程每帧调用。收到切换命令后、主循环处理前，publish() 会被忽略，
  // 保证不会把号码牌结果继续发给电控。
  void publish(const UartState& state);

  // 相机断流、推理故障时强制下一拍发全 0，不沿用旧值。
  void clear();

  // 主循环每帧调用；电控发送一次 AA 02 后返回一次 true。
  bool consume_switch_request();

 private:
  void run();
  void read_incoming();
  void handle_byte(std::uint8_t byte);
  void trigger_switch();
  void try_reopen();
  bool should_log_error();

  std::string port_path_;
  int baudrate_ = 115200;
  hf::maixcam::SerialPort port_;

  std::mutex mutex_;
  UartState state_;
  std::uint64_t updated_us_ = 0;
  bool hold_zero_ = false;

  std::atomic<bool> running_{false};
  std::atomic<bool> switch_requested_{false};
  std::thread thread_;

  // 串口接收状态机：只认 AA 02，收到一次就触发切换。
  bool saw_aa_ = false;
  bool switch_sent_ = false;

  std::uint64_t last_error_log_us_ = 0;
};

}  // namespace hf::vision
