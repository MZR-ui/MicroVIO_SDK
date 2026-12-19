#pragma once

// 串口层：termios 8N1，阻塞读 + poll 超时。无 ROS 依赖。

#include <cstdint>
#include <cstddef>
#include <string>

namespace micovio {

class SerialPort {
public:
    struct Config {
        std::string path{"/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0"};
        int baud{921600};
    };

    SerialPort() = default;
    ~SerialPort() { close(); }

    SerialPort(const SerialPort&) = delete;
    SerialPort& operator=(const SerialPort&) = delete;

    // 幂等：若已打开则先关闭再重开。
    bool open(const Config& cfg, std::string* err = nullptr);
    void close();
    bool is_open() const { return fd_ >= 0; }

    // 读取至多 len 字节；timeout_ms 内无数据返回 0；错误返回 -1。
    int read(uint8_t* buf, size_t len, int timeout_ms);

private:
    int fd_{-1};
};

}  // namespace micovio
