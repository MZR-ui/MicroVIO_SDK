#pragma once

// MicoVIO 复用官方 mavlink 的 CRC 原语（MCRF4XX / X.25）。
// 注意：本设备用「MAVLink1 式 CRC」——在 crc_calculate(len..payload) 之后
// 额外 crc_accumulate 一个 crc_extra 字节（见 0_relevant/micovio-协议实测.md）。
// 自实现、header-only，供解析层与测试共用，不依赖官方 mavlink 库。

#include <cstdint>
#include <cstddef>

namespace micovio {

constexpr uint16_t kX25InitCrc = 0xFFFF;

inline uint16_t crc_accumulate(uint8_t data, uint16_t crc) {
    uint8_t tmp = static_cast<uint8_t>(data ^ (crc & 0xFF));
    tmp ^= static_cast<uint8_t>(tmp << 4);
    return static_cast<uint16_t>((crc >> 8) ^ (tmp << 8) ^ (tmp << 3) ^ (tmp >> 4));
}

inline uint16_t crc_calculate(const uint8_t* buf, size_t len) {
    uint16_t crc = kX25InitCrc;
    for (size_t i = 0; i < len; ++i) {
        crc = crc_accumulate(buf[i], crc);
    }
    return crc;
}

}  // namespace micovio
