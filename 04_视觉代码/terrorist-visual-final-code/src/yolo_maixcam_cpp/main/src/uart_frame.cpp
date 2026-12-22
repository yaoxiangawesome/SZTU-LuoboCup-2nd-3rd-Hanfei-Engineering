#include "uart_frame.hpp"

#include <cstdio>

namespace hf::vision {

void encode_frame(const UartState &state, std::uint8_t out[kUartFrameSize]) {
  out[0] = 0xAA;
  out[1] = 0x55;
  out[2] = state.type;
  // 多字节整数一律小端：低字节在前。x = 640 = 0x0280 发 80 02。
  out[3] = static_cast<std::uint8_t>(state.x & 0xFF);
  out[4] = static_cast<std::uint8_t>((state.x >> 8) & 0xFF);
  out[5] = static_cast<std::uint8_t>(state.y & 0xFF);
  out[6] = static_cast<std::uint8_t>((state.y >> 8) & 0xFF);
  out[7] = state.conf;
  out[8] = state.light;
  out[9] = state.plate;
  // 校验只累加前 10 字节（含帧头），取低 8 位。
  std::uint8_t sum = 0;
  for (int i = 0; i < kUartFrameSize - 1; ++i) {
    sum = static_cast<std::uint8_t>(sum + out[i]);
  }
  out[kUartFrameSize - 1] = sum;
}

std::string frame_to_hex(const std::uint8_t frame[kUartFrameSize]) {
  // 11 字节最长 "XX XX ... XX" = 32 字符 + '\0'。
  char buf[kUartFrameSize * 3] = {0};
  int pos = 0;
  for (int i = 0; i < kUartFrameSize; ++i) {
    pos += std::snprintf(buf + pos, sizeof(buf) - static_cast<size_t>(pos),
                         i == 0 ? "%02X" : " %02X", frame[i]);
  }
  return std::string(buf, pos > 0 ? static_cast<size_t>(pos) : 0);
}

}  // namespace hf::vision
