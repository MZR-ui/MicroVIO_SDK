#pragma once

// 解析层：0xFD 帧同步 + CRC(含 crc_extra) 校验 + ODOMETRY/DISTANCE_SENSOR 解码。
// 无 ROS 依赖。

#include <cstdint>
#include <cstddef>
#include <functional>
#include <vector>

#include "micovio/types.hpp"

namespace micovio {

class MavlinkParser {
public:
    using OdometryCallback = std::function<void(const VioOdometry&)>;
    using RangeCallback = std::function<void(const RangeMeasurement&)>;

    struct Stats {
        uint64_t good_frames{0};
        uint64_t bad_frames{0};
        uint64_t crc_errors{0};
    };

    void set_odometry_callback(OdometryCallback cb) { odom_cb_ = std::move(cb); }
    void set_range_callback(RangeCallback cb) { range_cb_ = std::move(cb); }

    // 喂入任意字节流；内部维护缓冲，跨次调用拼接帧。
    void feed(const uint8_t* data, size_t len);

    Stats stats() const { return stats_; }

private:
    void dispatch(uint32_t msgid, const uint8_t* payload, size_t payload_len);

    OdometryCallback odom_cb_;
    RangeCallback range_cb_;
    Stats stats_;
    std::vector<uint8_t> buffer_;
};

}  // namespace micovio
