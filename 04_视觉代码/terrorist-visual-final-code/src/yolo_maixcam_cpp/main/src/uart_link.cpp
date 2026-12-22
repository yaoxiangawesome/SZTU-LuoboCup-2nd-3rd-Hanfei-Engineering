#include "uart_link.hpp"

#include <chrono>

#include "maix_basic.hpp"

namespace hf::vision {
namespace {

constexpr int kUartPeriodMs = 50;     // 20 Hz 心跳
constexpr int kUartStaleMs = 200;     // 快照超时后强制发全 0
constexpr char kDefaultUartPort[] = "/dev/ttyS1";

std::uint64_t now_us() {
  return static_cast<std::uint64_t>(
      std::chrono::duration_cast<std::chrono::microseconds>(
          std::chrono::steady_clock::now().time_since_epoch())
          .count());
}

}  // namespace

UartLink::~UartLink() { stop(); }

bool UartLink::open(const std::string& port, int baudrate,
                    std::string& error) {
  port_path_ = port.empty() ? kDefaultUartPort : port;
  baudrate_ = baudrate;
  return port_.open(port_path_, baudrate_, error);
}

void UartLink::start() {
  if (running_.exchange(true)) return;
  thread_ = std::thread(&UartLink::run, this);
}

void UartLink::stop() {
  if (!running_.exchange(false)) return;
  if (thread_.joinable()) thread_.join();
  port_.close();
}

void UartLink::publish(const UartState& state) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (hold_zero_) return;  // 已收到切换命令，等主循环处理
  state_ = state;
  updated_us_ = now_us();
}

void UartLink::clear() {
  std::lock_guard<std::mutex> lock(mutex_);
  state_ = UartState{};
  updated_us_ = 0;
}

bool UartLink::consume_switch_request() {
  if (!switch_requested_.exchange(false)) return false;
  std::lock_guard<std::mutex> lock(mutex_);
  hold_zero_ = false;
  return true;
}

bool UartLink::should_log_error() {
  const std::uint64_t now = now_us();
  if (last_error_log_us_ != 0 && now - last_error_log_us_ < 1000000ULL) {
    return false;
  }
  last_error_log_us_ = now;
  return true;
}

void UartLink::try_reopen() {
  std::string error;
  if (!port_.open(port_path_, baudrate_, error)) {
    if (should_log_error()) {
      maix::log::error("[uart] %s，50 ms 心跳继续重试", error.c_str());
    }
  }
}

void UartLink::trigger_switch() {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    state_ = UartState{};
    updated_us_ = 0;
    hold_zero_ = true;
  }
  switch_requested_.store(true);
  maix::log::info("[uart] 收到 AA 02，请求切换到红绿灯模型");
}

void UartLink::handle_byte(std::uint8_t byte) {
  if (switch_sent_) return;

  if (byte == 0xAA) {
    saw_aa_ = true;
    return;
  }

  // 收到一次 AA 02 就切换，不再要求连续多次。
  if (byte == 0x02 && saw_aa_) {
    switch_sent_ = true;
    trigger_switch();
    return;
  }

  // 其它字节打断 AA/02 的配对。
  saw_aa_ = false;
}

void UartLink::read_incoming() {
  if (!port_.is_open()) return;

  std::uint8_t buffer[64];
  std::string error;
  const int count = port_.read_some(buffer, sizeof(buffer), error);
  if (count < 0) {
    if (should_log_error()) {
      maix::log::error("[uart] 读取失败：%s，关闭后重开", error.c_str());
    }
    port_.close();
    return;
  }
  for (int i = 0; i < count; ++i) handle_byte(buffer[i]);
}

void UartLink::run() {
  auto next = std::chrono::steady_clock::now();

  while (running_.load()) {
    if (!port_.is_open()) try_reopen();
    read_incoming();

    UartState snapshot;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      const std::uint64_t now = now_us();
      const bool fresh =
          updated_us_ != 0 &&
          now - updated_us_ <=
              static_cast<std::uint64_t>(kUartStaleMs) * 1000ULL;
      if (fresh) snapshot = state_;
    }

    if (port_.is_open()) {
      std::uint8_t frame[kUartFrameSize];
      encode_frame(snapshot, frame);
      std::string error;
      if (!port_.write_all(frame, sizeof(frame), error)) {
        if (should_log_error()) {
          maix::log::error("[uart] 发送失败：%s，关闭后重开", error.c_str());
        }
        port_.close();
      }
    }

    next += std::chrono::milliseconds(kUartPeriodMs);
    const auto now = std::chrono::steady_clock::now();
    if (next < now - std::chrono::milliseconds(2 * kUartPeriodMs)) {
      next = now;  // 落后太多就重新对齐，避免连续补发
    }
    std::this_thread::sleep_until(next);
  }

  port_.close();
}

}  // namespace hf::vision
