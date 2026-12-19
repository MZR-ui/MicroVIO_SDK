# MicoVIO 状态诊断消息（自描述，供上层健康检查/降级）
Header header

# 估算器信息（来自 ODOMETRY 首字节序列，静止时为 0）
uint8  estimator_type    # 3 = VIO（实测）
uint8  quality           # 实测 80
uint8  reset_counter     # 重启计数
uint8  pose_frame        # 20 = LOCAL_FRD
uint8  velocity_frame    # 12 = BODY_FRD

# 实测发布频率（EMA 平滑）
float64 odom_hz
float64 range_hz

# 解析统计
uint64  good_frames
uint64  bad_frames
uint64  crc_errors

# 健康状态
bool    stale        # 超 watchdog_timeout 未收到数据
bool    serial_open  # 串口是否打开
