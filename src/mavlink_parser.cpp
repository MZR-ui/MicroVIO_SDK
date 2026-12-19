#include "micovio/mavlink_parser.hpp"
#include "micovio/mavlink_crc.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace micovio {

namespace {

constexpr uint8_t kMagic = 0xFD;

constexpr uint32_t kMsgIdOdometry = 331;
constexpr uint32_t kMsgIdDistanceSensor = 132;

constexpr uint8_t kCrcExtraOdometry = 91;
constexpr uint8_t kCrcExtraDistanceSensor = 85;

// MicoVIO 身份（实测锁定）。校验身份可排除同串口上的其它 MAVLink 设备。
constexpr uint8_t kSysId = 1;
constexpr uint8_t kCompId = 197;

constexpr size_t kOdomPayloadLen = 233;
constexpr size_t kDistPayloadLen = 39;

// 缓冲上限：合法帧最大 ~274 字节，超限即强制重同步，防止坏长度导致无界增长。
constexpr size_t kMaxBuffer = 4096;

float read_f32(const uint8_t* p) { float v; std::memcpy(&v, p, 4); return v; }
uint64_t read_u64(const uint8_t* p) { uint64_t v; std::memcpy(&v, p, 8); return v; }
uint32_t read_u32(const uint8_t* p) { uint32_t v; std::memcpy(&v, p, 4); return v; }
uint16_t read_u16(const uint8_t* p) { uint16_t v; std::memcpy(&v, p, 2); return v; }

// 四元数 Hamilton 积 (w,x,y,z)
void qmul(const double* a, const double* b, double* out) {
    out[0] = a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3];
    out[1] = a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2];
    out[2] = a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1];
    out[3] = a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0];
}

// MAVLink 21 元素上三角协方差（行主序，3x3 块）→ ROS 36 元素 6x6 行主序。
// 未知值 NaN → -1（ROS 惯例）。
void expand_covariance(const uint8_t* src, double* dst) {
    std::fill(dst, dst + 36, 0.0);
    int k = 0;
    for (int i = 0; i < 6; ++i) {
        for (int j = i; j < 6; ++j) {
            float v = read_f32(src + static_cast<size_t>(k) * 4);
            ++k;
            if (std::isnan(v)) v = -1.0f;
            dst[i * 6 + j] = v;
            dst[j * 6 + i] = v;
        }
    }
}

// ODOMETRY 自定义布局（见 0_relevant/micovio-协议实测.md §2）。
void decode_odometry(const uint8_t* p, VioOdometry& out) {
    out.time_usec = read_u64(p + 0);

    const double x = read_f32(p + 8);
    const double y = read_f32(p + 12);
    const double z = read_f32(p + 16);
    const double qw = read_f32(p + 20);
    const double qx = read_f32(p + 24);
    const double qy = read_f32(p + 28);
    const double qz = read_f32(p + 32);
    const double vx = read_f32(p + 36);
    const double vy = read_f32(p + 40);
    const double vz = read_f32(p + 44);
    const double rs = read_f32(p + 48);
    const double ps = read_f32(p + 52);
    const double ys = read_f32(p + 56);

    out.frame_id = p[228];
    out.child_frame_id = p[229];
    out.reset_counter = p[230];
    out.estimator_type = p[231];
    out.quality = p[232];

    // FRD → FLU：位置 (x, -y, -z)
    out.position[0] = x;
    out.position[1] = -y;
    out.position[2] = -z;

    // 姿态：q_FLU = q_flu_frd ⊗ q_FRD ⊗ q_flu_frd，其中 q_flu_frd = 绕 x 轴 180°。
    const double q_flu_frd[4] = {0.0, 1.0, 0.0, 0.0};  // (w,x,y,z)
    const double q_in[4] = {qw, qx, qy, qz};
    double tmp[4], q_out[4];
    qmul(q_flu_frd, q_in, tmp);
    qmul(tmp, q_flu_frd, q_out);
    out.orientation[0] = q_out[1];  // x
    out.orientation[1] = q_out[2];  // y
    out.orientation[2] = q_out[3];  // z
    out.orientation[3] = q_out[0];  // w

    out.linear_velocity[0] = vx;
    out.linear_velocity[1] = -vy;
    out.linear_velocity[2] = -vz;

    out.angular_velocity[0] = rs;
    out.angular_velocity[1] = -ps;
    out.angular_velocity[2] = -ys;

    expand_covariance(p + 60, out.pose_covariance);
    expand_covariance(p + 144, out.twist_covariance);
}

// DISTANCE_SENSOR 标准布局（见 0_relevant/micovio-协议实测.md）。
void decode_distance_sensor(const uint8_t* p, RangeMeasurement& out) {
    out.time_usec = static_cast<uint64_t>(read_u32(p + 0)) * 1000;  // ms → us
    out.min_range = read_u16(p + 4) * 0.01;   // cm → m
    out.max_range = read_u16(p + 6) * 0.01;
    out.range = read_u16(p + 8) * 0.01;
    out.type = p[10];
    out.orientation = p[12];
    out.variance = p[13] * 1e-4;  // cm² → m²
    out.field_of_view = read_f32(p + 14);  // 弧度
    out.signal_quality = p[38];
}

}  // namespace

void MavlinkParser::dispatch(uint32_t msgid, const uint8_t* payload, size_t payload_len) {
    if (msgid == kMsgIdOdometry && odom_cb_) {
        VioOdometry o;
        decode_odometry(payload, o);
        odom_cb_(o);
    } else if (msgid == kMsgIdDistanceSensor && range_cb_) {
        RangeMeasurement r;
        decode_distance_sensor(payload, r);
        range_cb_(r);
    }
    (void)payload_len;
}

void MavlinkParser::feed(const uint8_t* data, size_t len) {
    buffer_.insert(buffer_.end(), data, data + len);
    if (buffer_.size() > kMaxBuffer) {
        buffer_.clear();  // 强制重同步
    }

    for (;;) {
        if (buffer_.empty()) return;

        // 定位 0xFD 帧头，丢弃前置垃圾。
        size_t magic = 0;
        while (magic < buffer_.size() && buffer_[magic] != kMagic) ++magic;
        if (magic == buffer_.size()) {
            buffer_.clear();
            return;
        }
        if (magic > 0) {
            buffer_.erase(buffer_.begin(), buffer_.begin() + magic);
        }

        if (buffer_.size() < 12) return;  // 帧头未收齐

        const size_t payload_len = buffer_[1];
        const bool is_signed = (buffer_[2] & 0x01) != 0;
        const size_t total = (is_signed ? 19 : 12) + payload_len;
        if (buffer_.size() < total) return;  // 帧体未收齐

        const uint32_t msgid = static_cast<uint32_t>(buffer_[7]) |
                               (static_cast<uint32_t>(buffer_[8]) << 8) |
                               (static_cast<uint32_t>(buffer_[9]) << 16);
        const uint8_t sysid = buffer_[5];
        const uint8_t compid = buffer_[6];

        // 仅处理已知消息，且校验身份 + 期望长度（防坏长度导致错帧，也排除其它设备）。
        uint8_t crc_extra = 0;
        bool known = false;
        if (sysid == kSysId && compid == kCompId) {
            if (msgid == kMsgIdOdometry && payload_len == kOdomPayloadLen) {
                known = true;
                crc_extra = kCrcExtraOdometry;
            } else if (msgid == kMsgIdDistanceSensor && payload_len == kDistPayloadLen) {
                known = true;
                crc_extra = kCrcExtraDistanceSensor;
            }
        }
        if (!known) {
            stats_.bad_frames++;
            buffer_.erase(buffer_.begin(), buffer_.begin() + 1);  // 跳过 1 字节重同步
            continue;
        }

        // CRC：crc_calculate(帧[1..10+len)) 再累加 crc_extra（MAVLink1 式）。
        uint16_t crc = crc_calculate(buffer_.data() + 1, 9 + payload_len);
        crc = crc_accumulate(crc_extra, crc);
        const uint16_t rx = static_cast<uint16_t>(buffer_[10 + payload_len]) |
                            (static_cast<uint16_t>(buffer_[10 + payload_len + 1]) << 8);
        if (crc != rx) {
            stats_.crc_errors++;
            stats_.bad_frames++;
            buffer_.erase(buffer_.begin(), buffer_.begin() + 1);
            continue;
        }

        stats_.good_frames++;
        dispatch(msgid, buffer_.data() + 10, payload_len);
        buffer_.erase(buffer_.begin(), buffer_.begin() + total);
    }
}

}  // namespace micovio
