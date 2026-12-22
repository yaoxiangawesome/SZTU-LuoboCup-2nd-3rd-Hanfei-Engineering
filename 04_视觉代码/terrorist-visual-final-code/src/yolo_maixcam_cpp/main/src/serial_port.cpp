#include "serial_port.hpp"

#include <cerrno>
#include <cstring>

#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>

namespace hf::maixcam {
namespace {

// MaixCAM/MaixPy 文档实测最稳的是 115200；其它标准速率一并支持。
speed_t baud_to_speed(int baudrate) {
  switch (baudrate) {
    case 9600:
      return B9600;
    case 19200:
      return B19200;
    case 38400:
      return B38400;
    case 57600:
      return B57600;
    case 115200:
      return B115200;
    case 230400:
      return B230400;
#ifdef B460800
    case 460800:
      return B460800;
#endif
#ifdef B921600
    case 921600:
      return B921600;
#endif
    default:
      return B0;
  }
}

std::string errno_text(const char* action) {
  return std::string(action) + "：" + std::strerror(errno);
}

}  // namespace

SerialPort::~SerialPort() { close(); }

bool SerialPort::open(const std::string& path, int baudrate,
                      std::string& error) {
  close();

  const speed_t speed = baud_to_speed(baudrate);
  if (speed == B0) {
    error = "不支持的波特率：" + std::to_string(baudrate);
    return false;
  }

  // O_NONBLOCK 避免串口异常时卡死心跳线程；写入用 poll 等待可写。
  const int fd = ::open(path.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
  if (fd < 0) {
    error = errno_text(("打开串口 " + path + " 失败").c_str());
    return false;
  }

  termios tio{};
  if (::tcgetattr(fd, &tio) != 0) {
    error = errno_text("读取串口属性失败");
    ::close(fd);
    return false;
  }

  ::cfmakeraw(&tio);
  tio.c_cflag |= CLOCAL | CREAD;
#ifdef CRTSCTS
  tio.c_cflag &= ~CRTSCTS;
#endif
  tio.c_cflag &= ~CSTOPB;
  tio.c_cflag &= ~PARENB;
  tio.c_cflag &= ~CSIZE;
  tio.c_cflag |= CS8;
  tio.c_cc[VMIN] = 0;
  tio.c_cc[VTIME] = 0;

  ::cfsetispeed(&tio, speed);
  ::cfsetospeed(&tio, speed);
  if (::tcsetattr(fd, TCSANOW, &tio) != 0) {
    error = errno_text("配置串口失败");
    ::close(fd);
    return false;
  }

  ::tcflush(fd, TCIOFLUSH);
  fd_ = fd;
  return true;
}

bool SerialPort::write_all(const std::uint8_t* data, std::size_t size,
                           std::string& error) {
  if (fd_ < 0) {
    error = "串口未打开";
    return false;
  }

  std::size_t sent = 0;
  while (sent < size) {
    const ssize_t written = ::write(fd_, data + sent, size - sent);
    if (written > 0) {
      sent += static_cast<std::size_t>(written);
      continue;
    }
    if (written == 0) {
      error = "串口写入返回 0";
      return false;
    }
    if (errno == EINTR) continue;
    if (errno == EAGAIN || errno == EWOULDBLOCK) {
      pollfd pfd{};
      pfd.fd = fd_;
      pfd.events = POLLOUT;
      const int ready = ::poll(&pfd, 1, 20);
      if (ready > 0) continue;
      if (ready == 0) {
        error = "串口写入超时";
        return false;
      }
      if (errno == EINTR) continue;
      error = errno_text("串口 poll 失败");
      return false;
    }
    error = errno_text("串口写入失败");
    return false;
  }
  return true;
}

int SerialPort::read_some(std::uint8_t* buffer, std::size_t capacity,
                          std::string& error) {
  if (fd_ < 0) {
    error = "串口未打开";
    return -1;
  }

  for (;;) {
    const ssize_t n = ::read(fd_, buffer, capacity);
    if (n >= 0) return static_cast<int>(n);
    if (errno == EINTR) continue;
    if (errno == EAGAIN || errno == EWOULDBLOCK) return 0;
    error = errno_text("串口读取失败");
    return -1;
  }
}

void SerialPort::close() {
  if (fd_ >= 0) {
    ::close(fd_);
    fd_ = -1;
  }
}

}  // namespace hf::maixcam
