#pragma once

#include <cstdint>
#include <string>

namespace hf::vision {

// 视觉 → 电控固定 11 字节帧，协议原文见
// src/yolo_maixcam_cpp/README.md §2.12（队内约定，不是 Maix 官方协议）。
//
//   偏移 0    1    2      3..4      5..6     7     8      9      10
//   字节 AA   55   type   x(2B LE)  y(2B LE) conf  light  plate  chk
//
// chk = 前 10 字节累加 & 0xFF（含帧头 AA 55，不是 CRC、不是 % 255）。
inline constexpr int kUartFrameSize = 11;

// 一帧要发送的字段。号码牌模块只填 plate，其余字段保持 0。
struct UartState {
  std::uint8_t type = 0;   // 0=本帧没有积木；1~8=积木类别（本模块不识别积木）
  std::uint16_t x = 0;     // 积木框中心 x；type == 0 时为 0
  std::uint16_t y = 0;     // 积木框中心 y；type == 0 时为 0
  std::uint8_t conf = 0;   // type 目标的置信度 0~100；type == 0 时为 0
  std::uint8_t light = 0;  // 0=未知 1=红 2=绿 3=黄（本模块不识别红绿灯）
  std::uint8_t plate = 0;  // 0=未识别 1/2/3=号码牌数字
};

// 纯函数：不碰硬件、不打印，方便 PC 单测和 --dry-run。
void encode_frame(const UartState &state, std::uint8_t out[kUartFrameSize]);

// 转成 "AA 55 00 00 00 00 00 00 00 00 FF"，用于日志和 --dry-run。
std::string frame_to_hex(const std::uint8_t frame[kUartFrameSize]);

}  // namespace hf::vision
