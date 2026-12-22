#!/usr/bin/env python3
"""串口联调用的测试帧发送器（MaixPy，不是正式视觉程序）。

正式实现是 `main/src/uart_link.cpp`；本脚本只用来在 C++ 程序就绪前，
先把线、引脚、电平、波特率、字节序和校验和电控对通。

在 MaixCAM / MaixCAM Lite 上运行：

    python3 selftest_sender.py                # 每 2 s 轮换三个测试向量
    python3 selftest_sender.py --heartbeat    # 只发全 0 心跳
    python3 selftest_sender.py --skip-pinmap  # 已经手动配过 A19/A18

帧格式（完整说明见 ../README.md §2.12）：

    AA 55 | type | x(2B LE) | y(2B LE) | conf | light | plate | chk
    chk = 前 10 字节累加 & 0xFF
"""

import argparse
import struct
import sys

from maix import err, pinmap, time, uart

PERIOD_MS = 50
VECTOR_HOLD_FRAMES = 2000 // PERIOD_MS  # 每个测试向量持续 2 s


def make_frame(frame_type, x, y, conf, light, plate):
    """按 §2.12.1 编码一帧，x/y 小端。"""
    buf = bytearray([0xAA, 0x55, frame_type & 0xFF])
    buf += struct.pack("<HH", x & 0xFFFF, y & 0xFFFF)
    buf += bytes([conf & 0xFF, light & 0xFF, plate & 0xFF])
    buf.append(sum(buf) & 0xFF)
    return bytes(buf)


# 与 README §2.12.6 完全一致，电控单测也用这三行
HEARTBEAT = make_frame(0, 0, 0, 0, 0, 0)              # AA 55 00 ... FF
NORMAL = make_frame(1, 640, 360, 90, 1, 2)            # AA 55 01 80 02 68 01 5A 01 02 48
ENDIAN = make_frame(1, 0x1234, 0x5678, 50, 2, 3)      # AA 55 01 34 12 78 56 32 02 03 4B


def hex_bytes(data):
    return " ".join(f"{b:02X}" for b in data)


def main():
    parser = argparse.ArgumentParser(description="视觉→电控 11 字节帧联调发送器")
    parser.add_argument("--port", default="/dev/ttyS1", help="默认 /dev/ttyS1")
    parser.add_argument("--baud", type=int, default=115200, help="默认 115200")
    parser.add_argument("--heartbeat", action="store_true", help="只发全 0 心跳")
    parser.add_argument("--skip-pinmap", action="store_true", help="不配置 A19/A18")
    args = parser.parse_args()

    if not args.skip_pinmap and args.port == "/dev/ttyS1":
        err.check_raise(pinmap.set_pin_function("A19", "UART1_TX"),
                        "设置 A19=UART1_TX 失败")
        err.check_raise(pinmap.set_pin_function("A18", "UART1_RX"),
                        "设置 A18=UART1_RX 失败")

    try:
        serial = uart.UART(args.port, args.baud)
    except Exception as exc:  # 打不开时给明确中文错误，而不是一行 traceback
        print(f"打开串口 {args.port} 失败：{exc}", file=sys.stderr)
        print("检查：A19/A18 是否已 pinmap、串口是否被其它程序占用、接线是否 3.3 V",
              file=sys.stderr)
        return 1

    print(f"UART {args.port} {args.baud} 8N1；Ctrl+C 退出")

    vectors = [HEARTBEAT] if args.heartbeat else [HEARTBEAT, NORMAL, ENDIAN]
    next_ms = time.ticks_ms()
    count = 0
    try:
        while True:
            next_ms += PERIOD_MS
            frame = vectors[(count // VECTOR_HOLD_FRAMES) % len(vectors)]
            sent = serial.write(frame)
            if sent < 0:
                print(f"写串口失败：{sent}", file=sys.stderr)
            elif count % 20 == 0:  # 每秒打印一次，避免刷屏
                print(f"[{time.ticks_ms():>8} ms] TX {hex_bytes(frame)}")
            count += 1

            delay = next_ms - time.ticks_ms()
            if delay > 0:
                time.sleep_ms(delay)
            else:
                next_ms = time.ticks_ms()  # 落后就重新对齐，避免堆积
    except KeyboardInterrupt:
        print("\n退出")
    finally:
        serial.close()


if __name__ == "__main__":
    sys.exit(main())
