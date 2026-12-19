#pragma once

// 解析层产出的纯结构体（无 ROS 依赖，为 ROS2 迁移保留可移植性）。
// 坐标与单位已经 FRD→FLU 归一化，见 2_specification/micovio-sdk-设计规格.md §8。

#include <cstdint>

namespace micovio {

struct VioOdometry {
    uint64_t time_usec{0};            // 设备时间戳（us）
    double position[3]{0, 0, 0};      // FLU，米
    double orientation[4]{0, 0, 0, 1}; // FLU，四元数 (x, y, z, w)
    double linear_velocity[3]{0, 0, 0};   // FLU，米/秒
    double angular_velocity[3]{0, 0, 0};  // FLU，弧度/秒
    double pose_covariance[36]{0};    // 6x6 行主序，NaN 已归一为 -1
    double twist_covariance[36]{0};
    uint8_t frame_id{0};              // 20 = LOCAL_FRD
    uint8_t child_frame_id{0};        // 12 = BODY_FRD
    uint8_t reset_counter{0};
    uint8_t estimator_type{0};        // 3 = VIO
    uint8_t quality{0};
};

struct RangeMeasurement {
    uint64_t time_usec{0};
    double range{0};       // 米
    double min_range{0};
    double max_range{0};
    uint8_t type{0};
    uint8_t orientation{0};
    double variance{0};    // 米^2（由 cm^2 换算）
    float field_of_view{0}; // 弧度
    uint8_t signal_quality{0};
};

}  // namespace micovio
