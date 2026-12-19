// 解析层单测：合成 MAVLink2 帧（含 crc_extra 的正确 CRC）回放，覆盖
// CRC 通过/拒绝、DISTANCE_SENSOR 解码、ODOMETRY 自定义布局解码 + FRD→FLU、垃圾重同步。
#include <gtest/gtest.h>

#include <cmath>
#include <cstring>
#include <vector>

#include <micovio/mavlink_crc.hpp>
#include <micovio/mavlink_parser.hpp>

using namespace micovio;

namespace {

std::vector<uint8_t> make_frame(uint32_t msgid, const uint8_t* payload, size_t len,
                                uint8_t crc_extra, uint8_t sysid = 1, uint8_t compid = 197) {
    const size_t total = 12 + len;
    std::vector<uint8_t> f(total, 0);
    f[0] = 0xFD;
    f[1] = static_cast<uint8_t>(len);
    f[2] = 0;    // incompat（未签名）
    f[3] = 0;    // compat
    f[4] = 0;    // seq
    f[5] = sysid;
    f[6] = compid;
    f[7] = msgid & 0xFF;
    f[8] = (msgid >> 8) & 0xFF;
    f[9] = (msgid >> 16) & 0xFF;
    std::memcpy(f.data() + 10, payload, len);
    uint16_t crc = crc_calculate(f.data() + 1, 9 + len);
    crc = crc_accumulate(crc_extra, crc);
    f[10 + len] = crc & 0xFF;
    f[10 + len + 1] = crc >> 8;
    return f;
}

void put_f32(uint8_t* p, float v) { std::memcpy(p, &v, 4); }
void put_u64(uint8_t* p, uint64_t v) { std::memcpy(p, &v, 8); }
void put_u32(uint8_t* p, uint32_t v) { std::memcpy(p, &v, 4); }
void put_u16(uint8_t* p, uint16_t v) { std::memcpy(p, &v, 2); }

TEST(Parser, DistanceSensorDecode) {
    uint8_t payload[39] = {0};
    put_u32(payload + 0, 12345);
    put_u16(payload + 4, 2);
    put_u16(payload + 6, 1200);
    put_u16(payload + 8, 8);   // 8 cm
    payload[10] = 1;           // type
    payload[12] = 25;          // orientation DOWN
    payload[13] = 255;         // covariance cm²
    put_f32(payload + 14, 0.0f);
    payload[38] = 100;         // signal quality

    auto frame = make_frame(132, payload, 39, 85);
    MavlinkParser p;
    bool got = false;
    RangeMeasurement r;
    p.set_range_callback([&](const RangeMeasurement& x) { r = x; got = true; });
    p.feed(frame.data(), frame.size());

    ASSERT_TRUE(got);
    EXPECT_NEAR(r.range, 0.08, 1e-6);
    EXPECT_NEAR(r.min_range, 0.02, 1e-6);
    EXPECT_NEAR(r.max_range, 12.0, 1e-6);
    EXPECT_EQ(r.orientation, 25u);
    EXPECT_EQ(r.signal_quality, 100u);
}

TEST(Parser, OdometryDecodeFrdToFlu) {
    uint8_t payload[233] = {0};
    put_u64(payload + 0, 1000000);
    put_f32(payload + 8, 1.0f);   // x FRD
    put_f32(payload + 12, 2.0f);  // y FRD
    put_f32(payload + 16, 3.0f);  // z FRD
    put_f32(payload + 20, 1.0f);  // qw（单位四元数）
    put_f32(payload + 24, 0.0f);
    put_f32(payload + 28, 0.0f);
    put_f32(payload + 32, 0.0f);
    put_f32(payload + 36, 0.5f);  // vx
    put_f32(payload + 40, 0.6f);  // vy
    put_f32(payload + 44, 0.7f);  // vz
    put_f32(payload + 48, 0.1f);  // rollspeed
    put_f32(payload + 52, 0.2f);  // pitchspeed
    put_f32(payload + 56, 0.3f);  // yawspeed
    payload[228] = 20;  // frame_id LOCAL_FRD
    payload[229] = 12;  // child BODY_FRD
    payload[230] = 26;  // reset
    payload[231] = 3;   // est VIO
    payload[232] = 80;  // quality

    auto frame = make_frame(331, payload, 233, 91);
    MavlinkParser p;
    bool got = false;
    VioOdometry o;
    p.set_odometry_callback([&](const VioOdometry& x) { o = x; got = true; });
    p.feed(frame.data(), frame.size());

    ASSERT_TRUE(got);
    // FRD → FLU：(1,2,3) → (1,-2,-3)
    EXPECT_NEAR(o.position[0], 1.0, 1e-6);
    EXPECT_NEAR(o.position[1], -2.0, 1e-6);
    EXPECT_NEAR(o.position[2], -3.0, 1e-6);
    // 单位四元数经绕 x 180° 共轭后仍表示单位旋转（q 与 -q 等价，故 w 可为 ±1）
    EXPECT_NEAR(std::fabs(o.orientation[3]), 1.0, 1e-6);
    EXPECT_NEAR(o.orientation[0], 0.0, 1e-6);
    // 速度 (0.5,0.6,0.7) → (0.5,-0.6,-0.7)
    EXPECT_NEAR(o.linear_velocity[0], 0.5, 1e-6);
    EXPECT_NEAR(o.linear_velocity[1], -0.6, 1e-6);
    EXPECT_NEAR(o.linear_velocity[2], -0.7, 1e-6);
    // 角速度 (0.1,0.2,0.3) → (0.1,-0.2,-0.3)
    EXPECT_NEAR(o.angular_velocity[0], 0.1, 1e-6);
    EXPECT_NEAR(o.angular_velocity[1], -0.2, 1e-6);
    EXPECT_NEAR(o.angular_velocity[2], -0.3, 1e-6);
    EXPECT_EQ(o.frame_id, 20u);
    EXPECT_EQ(o.child_frame_id, 12u);
    EXPECT_EQ(o.estimator_type, 3u);
    EXPECT_EQ(o.quality, 80u);
}

TEST(Parser, RejectsWrongSysidCompid) {
    uint8_t payload[39] = {0};
    put_u16(payload + 8, 8);
    // CRC 按错误身份（sysid=2）正确计算，确保被拒原因是身份而非 CRC
    auto frame = make_frame(132, payload, 39, 85, /*sysid=*/2, /*compid=*/197);

    MavlinkParser p;
    int calls = 0;
    p.set_range_callback([&](const RangeMeasurement&) { ++calls; });
    p.feed(frame.data(), frame.size());

    EXPECT_EQ(calls, 0);
    EXPECT_EQ(p.stats().good_frames, 0u);
    EXPECT_EQ(p.stats().bad_frames, 1u);
}

TEST(Parser, CrcRejection) {
    uint8_t payload[39] = {0};
    put_u16(payload + 8, 8);
    auto frame = make_frame(132, payload, 39, 85);
    frame[10] ^= 0xFF;  // 破坏 payload 首字节

    MavlinkParser p;
    int calls = 0;
    p.set_range_callback([&](const RangeMeasurement&) { ++calls; });
    p.feed(frame.data(), frame.size());

    EXPECT_EQ(calls, 0);
    EXPECT_EQ(p.stats().crc_errors, 1u);
}

TEST(Parser, ResyncAfterGarbage) {
    uint8_t payload[39] = {0};
    put_u16(payload + 8, 8);
    auto frame = make_frame(132, payload, 39, 85);
    std::vector<uint8_t> stream = {0xAA, 0xBB, 0xCC};  // 垃圾
    stream.insert(stream.end(), frame.begin(), frame.end());

    MavlinkParser p;
    int calls = 0;
    p.set_range_callback([&](const RangeMeasurement&) { ++calls; });
    p.feed(stream.data(), stream.size());

    EXPECT_EQ(calls, 1);
}

}  // namespace

int main(int argc, char** argv) {
    testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
