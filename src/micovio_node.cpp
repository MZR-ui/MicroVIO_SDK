#include <ros/ros.h>

#include <geometry_msgs/TransformStamped.h>
#include <nav_msgs/Odometry.h>
#include <nav_msgs/Path.h>
#include <sensor_msgs/Range.h>
#include <tf2_ros/transform_broadcaster.h>

#include <micovio_sdk/Status.h>

#include <micovio/mavlink_parser.hpp>
#include <micovio/serial_port.hpp>
#include <micovio/serial_scanner.hpp>

#include <atomic>
#include <chrono>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace {

// 读线程回调与定时器之间的共享最新数据。
struct LatestData {
    std::mutex mtx;
    bool has_odom{false};
    bool has_range{false};
    micovio::VioOdometry odom;
    micovio::RangeMeasurement range;
    double odom_hz{0.0};
    double range_hz{0.0};
    std::chrono::steady_clock::time_point last_good;
    uint64_t odom_count{0};
    uint64_t range_count{0};
    std::chrono::steady_clock::time_point odom_win_start;
    std::chrono::steady_clock::time_point range_win_start;
};

bool has_time(const std::chrono::steady_clock::time_point& t) {
    return t.time_since_epoch().count() != 0;
}

}  // namespace

int main(int argc, char** argv) {
    ros::init(argc, argv, "micovio_node");
    ros::NodeHandle nh("~");  // 私有命名空间：参数与话题都在 ~ 下

    // 参数（默认值 = 3_parameters 单一事实源）
    std::string port, frame_id, child_frame_id, range_frame_id;
    int baudrate = 921600;
    int probe_ms = 300;
    double publish_rate = 0.0;  // 0 = 透传（模块发多快发多快）；>0 = 节流到该 Hz
    double watchdog_timeout = 1.0, rescan_interval = 2.0;
    std::vector<std::string> scan_patterns;
    nh.param<std::string>("port", port, "auto");  // "auto" = 扫描自动发现；否则为固定路径
    nh.param<int>("baudrate", baudrate, 921600);
    nh.param<std::string>("frame_id", frame_id, "odom");
    nh.param<std::string>("child_frame_id", child_frame_id, "base_link");
    nh.param<std::string>("range_frame_id", range_frame_id, "range_link");
    nh.param<double>("publish_rate", publish_rate, 0.0);
    nh.param<double>("watchdog_timeout", watchdog_timeout, 1.0);
    nh.param<double>("rescan_interval", rescan_interval, 2.0);
    nh.param<int>("probe_ms", probe_ms, 300);
    if (!nh.getParam("scan_patterns", scan_patterns) || scan_patterns.empty()) {
        scan_patterns = {"ttyUSB", "ttyACM", "ttyTHS"};
    }

    ros::Publisher odom_pub = nh.advertise<nav_msgs::Odometry>("odom", 10);
    ros::Publisher range_pub = nh.advertise<sensor_msgs::Range>("range", 10);
    ros::Publisher status_pub = nh.advertise<micovio_sdk::Status>("status", 10);
    ros::Publisher path_pub = nh.advertise<nav_msgs::Path>("path", 10);
    tf2_ros::TransformBroadcaster tf_broadcaster;

    // 轨迹可视化：累积 Path（~10Hz 节流发布，上限 2000 点 ≈ 200s）
    nav_msgs::Path path;
    std::chrono::steady_clock::time_point last_path_pub;

    micovio::SerialPort serial;
    micovio::MavlinkParser parser;
    LatestData latest;

    std::atomic<bool> running{true};
    std::atomic<bool> serial_open{false};
    std::chrono::steady_clock::time_point last_acquire_attempt;

    // 端口解析：auto = 扫描自动发现；否则固定路径。以后换其它发现方式（udev/配置），
    // 只需在本函数内加分支，调用方（启动 + 重连）不变。
    auto acquire_port = [&]() -> bool {
        std::string target = port;
        if (port == "auto") {
            ROS_INFO_THROTTLE(5.0, "micovio: scanning for MicoVIO...");
            micovio::ScanConfig scfg;
            scfg.patterns = scan_patterns;
            scfg.baud = baudrate;
            scfg.probe_ms = probe_ms;
            target = micovio::scan_micovio(scfg);
            if (target.empty()) return false;  // 未发现，由定时器按 rescan_interval 重试
            ROS_INFO("micovio: auto-scan found %s", target.c_str());
        }
        std::string err;
        if (serial.open(micovio::SerialPort::Config{target, baudrate}, &err)) {
            serial_open = true;
            // 重置看门狗/频率窗基线：否则沿用断开前的旧 last_good，会在首帧到来前就被
            // 误判 stale，导致「open → 立即 timeout → rescan」死循环。
            {
                std::lock_guard<std::mutex> lk(latest.mtx);
                const auto now = std::chrono::steady_clock::now();
                latest.last_good = now;
                latest.odom_win_start = now;
                latest.range_win_start = now;
                latest.odom_count = 0;
                latest.range_count = 0;
            }
            ROS_INFO_STREAM("micovio: opened " << target << " @ " << baudrate);
            return true;
        }
        ROS_ERROR_STREAM("micovio: failed to open " << target << ": " << err);
        return false;
    };

    acquire_port();  // 启动即尝试一次
    last_acquire_attempt = std::chrono::steady_clock::now();

    // 发布 helper：由一条已解码数据构造并发布 Odometry + tf。
    auto publish_odom = [&](const micovio::VioOdometry& odom) {
        const ros::Time now = ros::Time::now();
        nav_msgs::Odometry msg;
        msg.header.stamp = now;
        msg.header.frame_id = frame_id;
        msg.child_frame_id = child_frame_id;
        msg.pose.pose.position.x = odom.position[0];
        msg.pose.pose.position.y = odom.position[1];
        msg.pose.pose.position.z = odom.position[2];
        msg.pose.pose.orientation.x = odom.orientation[0];
        msg.pose.pose.orientation.y = odom.orientation[1];
        msg.pose.pose.orientation.z = odom.orientation[2];
        msg.pose.pose.orientation.w = odom.orientation[3];
        for (int i = 0; i < 36; ++i) msg.pose.covariance[i] = odom.pose_covariance[i];
        msg.twist.twist.linear.x = odom.linear_velocity[0];
        msg.twist.twist.linear.y = odom.linear_velocity[1];
        msg.twist.twist.linear.z = odom.linear_velocity[2];
        msg.twist.twist.angular.x = odom.angular_velocity[0];
        msg.twist.twist.angular.y = odom.angular_velocity[1];
        msg.twist.twist.angular.z = odom.angular_velocity[2];
        for (int i = 0; i < 36; ++i) msg.twist.covariance[i] = odom.twist_covariance[i];
        odom_pub.publish(msg);

        geometry_msgs::TransformStamped tf;
        tf.header.stamp = now;
        tf.header.frame_id = frame_id;
        tf.child_frame_id = child_frame_id;
        tf.transform.translation.x = odom.position[0];
        tf.transform.translation.y = odom.position[1];
        tf.transform.translation.z = odom.position[2];
        tf.transform.rotation = msg.pose.pose.orientation;
        tf_broadcaster.sendTransform(tf);

        // 追加轨迹点并节流发布 Path（供 RViz 可视化）
        const auto now_steady = std::chrono::steady_clock::now();
        if (now_steady - last_path_pub > std::chrono::milliseconds(100)) {
            geometry_msgs::PoseStamped pose;
            pose.header = msg.header;
            pose.pose = msg.pose.pose;
            path.header = msg.header;
            path.poses.push_back(pose);
            if (path.poses.size() > 2000) {
                path.poses.erase(path.poses.begin(), path.poses.begin() + (path.poses.size() - 2000));
            }
            path_pub.publish(path);
            last_path_pub = now_steady;
        }
    };

    auto publish_range = [&](const micovio::RangeMeasurement& range) {
        const ros::Time now = ros::Time::now();
        sensor_msgs::Range msg;
        msg.header.stamp = now;
        msg.header.frame_id = range_frame_id;
        msg.radiation_type = sensor_msgs::Range::INFRARED;
        msg.field_of_view = range.field_of_view;
        msg.min_range = range.min_range;
        msg.max_range = range.max_range;
        msg.range = range.range;
        range_pub.publish(msg);
    };

    // 更新共享最新值 + EMA 频率（读线程回调调用）。
    auto note_odom = [&](const micovio::VioOdometry& o) {
        std::lock_guard<std::mutex> lk(latest.mtx);
        latest.odom = o;
        latest.has_odom = true;
        const auto now = std::chrono::steady_clock::now();
        latest.last_good = now;
        // 1s 滑窗计数 → 真实平均速率（突发流下 1/dt EMA 会高估）
        if (!has_time(latest.odom_win_start)) latest.odom_win_start = now;
        ++latest.odom_count;
        const double elapsed = std::chrono::duration<double>(now - latest.odom_win_start).count();
        if (elapsed >= 1.0) {
            latest.odom_hz = static_cast<double>(latest.odom_count) / elapsed;
            latest.odom_count = 0;
            latest.odom_win_start = now;
        }
    };
    auto note_range = [&](const micovio::RangeMeasurement& r) {
        std::lock_guard<std::mutex> lk(latest.mtx);
        latest.range = r;
        latest.has_range = true;
        const auto now = std::chrono::steady_clock::now();
        latest.last_good = now;
        if (!has_time(latest.range_win_start)) latest.range_win_start = now;
        ++latest.range_count;
        const double elapsed = std::chrono::duration<double>(now - latest.range_win_start).count();
        if (elapsed >= 1.0) {
            latest.range_hz = static_cast<double>(latest.range_count) / elapsed;
            latest.range_count = 0;
            latest.range_win_start = now;
        }
    };

    const bool passthrough = (publish_rate <= 0.0);

    // 解析回调：记录最新值；透传模式下就地发布（数据随到随发）。
    parser.set_odometry_callback([&](const micovio::VioOdometry& o) {
        note_odom(o);
        if (passthrough) publish_odom(o);
    });
    parser.set_range_callback([&](const micovio::RangeMeasurement& r) {
        note_range(r);
        if (passthrough) publish_range(r);
    });

    // 读线程：串口 → 解析器
    std::thread reader([&]() {
        std::vector<uint8_t> buf(4096);
        while (running) {
            if (!serial.is_open()) {
                std::this_thread::sleep_for(std::chrono::milliseconds(100));
                continue;
            }
            const int n = serial.read(buf.data(), buf.size(), 100);
            if (n < 0) {
                serial_open = false;
                serial.close();
                ROS_WARN("micovio: serial read error, closing");
                continue;
            }
            if (n > 0) parser.feed(buf.data(), static_cast<size_t>(n));
        }
    });

    // 节流模式：按 publish_rate 抽「最新值」发布（透传模式不启用）。
    auto publish_latest_snapshot = [&]() {
        bool has_odom, has_range;
        micovio::VioOdometry odom;
        micovio::RangeMeasurement range;
        {
            std::lock_guard<std::mutex> lk(latest.mtx);
            has_odom = latest.has_odom;
            has_range = latest.has_range;
            odom = latest.odom;
            range = latest.range;
        }
        if (has_odom) publish_odom(odom);
        if (has_range) publish_range(range);
    };

    // 状态发布 + 看门狗 + 重连（任何模式都周期执行）。
    auto housekeeping = [&]() {
        bool has_odom;
        micovio::VioOdometry odom;
        double odom_hz, range_hz;
        std::chrono::steady_clock::time_point last_good;
        {
            std::lock_guard<std::mutex> lk(latest.mtx);
            has_odom = latest.has_odom;
            odom = latest.odom;
            odom_hz = latest.odom_hz;
            range_hz = latest.range_hz;
            last_good = latest.last_good;
        }

        const bool stale = has_time(last_good) &&
                           std::chrono::steady_clock::now() - last_good >
                               std::chrono::duration<double>(watchdog_timeout);
        {
            const micovio::MavlinkParser::Stats st = parser.stats();
            micovio_sdk::Status s;
            s.header.stamp = ros::Time::now();
            if (has_odom) {
                s.estimator_type = odom.estimator_type;
                s.quality = odom.quality;
                s.reset_counter = odom.reset_counter;
                s.pose_frame = odom.frame_id;
                s.velocity_frame = odom.child_frame_id;
            }
            s.odom_hz = odom_hz;
            s.range_hz = range_hz;
            s.good_frames = st.good_frames;
            s.bad_frames = st.bad_frames;
            s.crc_errors = st.crc_errors;
            s.stale = stale;
            s.serial_open = serial_open;
            status_pub.publish(s);
        }

        // 看门狗/断连 → 关当前口，再按 rescan_interval 节流重试发现（换口也能找回）
        if (serial_open && stale) {
            ROS_WARN_THROTTLE(5.0, "micovio: watchdog timeout, reconnecting");
            serial.close();
            serial_open = false;
        }
        if (!serial_open) {
            const auto now = std::chrono::steady_clock::now();
            if (!has_time(last_acquire_attempt) ||
                std::chrono::duration<double>(now - last_acquire_attempt).count() >= rescan_interval) {
                last_acquire_attempt = now;
                acquire_port();
            }
        }
    };

    // 状态/看门狗：固定 2Hz。
    ros::Timer hk_timer = nh.createTimer(ros::Duration(0.5),
                                         [&](const ros::TimerEvent&) { housekeeping(); });

    // 节流发布：仅在非透传模式启用。
    ros::Timer pub_timer;
    if (passthrough) {
        ROS_INFO("micovio: passthrough mode (publish_rate <= 0)");
    } else {
        ROS_INFO_STREAM("micovio: throttled mode @ " << publish_rate << " Hz");
        pub_timer = nh.createTimer(ros::Duration(1.0 / publish_rate),
                                   [&](const ros::TimerEvent&) { publish_latest_snapshot(); });
    }

    ros::spin();

    running = false;
    reader.join();
    serial.close();
    return 0;
}
