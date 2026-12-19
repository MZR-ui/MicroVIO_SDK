#include "micovio/serial_port.hpp"

#include <fcntl.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>

namespace micovio {

namespace {

speed_t baud_to_speed(int baud) {
    switch (baud) {
        case 921600: return B921600;
        case 460800: return B460800;
        case 230400: return B230400;
        case 115200: return B115200;
        case 57600:  return B57600;
        case 38400:  return B38400;
        case 19200:  return B19200;
        case 9600:   return B9600;
        default:     return B0;
    }
}

}  // namespace

bool SerialPort::open(const Config& cfg, std::string* err) {
    close();

    fd_ = ::open(cfg.path.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd_ < 0) {
        if (err) *err = std::string("open failed: ") + std::strerror(errno);
        return false;
    }

    // 清除 O_NONBLOCK，改用 VMIN/VTIME + poll 实现带超时的阻塞读。
    int flags = ::fcntl(fd_, F_GETFL, 0);
    if (flags >= 0) {
        ::fcntl(fd_, F_SETFL, flags & ~O_NONBLOCK);
    }

    termios t{};
    if (::tcgetattr(fd_, &t) != 0) {
        if (err) *err = std::string("tcgetattr failed: ") + std::strerror(errno);
        close();
        return false;
    }

    cfmakeraw(&t);
    speed_t speed = baud_to_speed(cfg.baud);
    if (speed == B0) {
        if (err) *err = "unsupported baudrate";
        close();
        return false;
    }
    cfsetispeed(&t, speed);
    cfsetospeed(&t, speed);

    t.c_cflag &= ~static_cast<tcflag_t>(CSTOPB | PARENB | CRTSCTS);  // 8N1，无流控
    t.c_cflag |= static_cast<tcflag_t>(CLOCAL | CREAD);
    t.c_cc[VMIN] = 1;
    t.c_cc[VTIME] = 0;  // 超时由 read() 内的 poll 控制

    if (::tcsetattr(fd_, TCSANOW, &t) != 0) {
        if (err) *err = std::string("tcsetattr failed: ") + std::strerror(errno);
        close();
        return false;
    }

    ::tcflush(fd_, TCIOFLUSH);
    ::ioctl(fd_, TIOCEXCL);  // 尽力独占：防止他进程误开本口；失败不致命
    return true;
}

void SerialPort::close() {
    if (fd_ >= 0) {
        ::close(fd_);
        fd_ = -1;
    }
}

int SerialPort::read(uint8_t* buf, size_t len, int timeout_ms) {
    if (fd_ < 0) return -1;

    pollfd pfd{fd_, POLLIN, 0};
    int pr = ::poll(&pfd, 1, timeout_ms);
    if (pr < 0) {
        if (errno == EINTR) return 0;
        return -1;
    }
    if (pr == 0) return 0;  // 超时

    ssize_t n = ::read(fd_, buf, len);
    if (n < 0) {
        if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) return 0;
        return -1;
    }
    if (n == 0) return -1;  // 对端关闭（设备拔出）
    return static_cast<int>(n);
}

}  // namespace micovio
