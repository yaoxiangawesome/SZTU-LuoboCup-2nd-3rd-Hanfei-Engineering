#pragma once

#include <cstddef>
#include <cstdint>
#include <string>

namespace hf::maixcam {

// MaixCAM 跑 Linux，直接用 termios 打开 /dev/ttyS1 等串口。
// 只负责收发字节，不关心协议；11 字节帧的编码在 uart_link 里。
class SerialPort {
 public:
  SerialPort() = default;
  ~SerialPort();

  SerialPort(const SerialPort&) = delete;
  SerialPort& operator=(const SerialPort&) = delete;

  bool open(const std::string& path, int baudrate, std::string& error);
  bool write_all(const std::uint8_t* data, std::size_t size, std::string& error);

  // 非阻塞读。返回实际读到的字节数；0 表示当前没有数据；-1 表示读失败。
  int read_some(std::uint8_t* buffer, std::size_t capacity, std::string& error);

  void close();
  bool is_open() const { return fd_ >= 0; }

 private:
  int fd_ = -1;
};

}  // namespace hf::maixcam
