#include "micovio/serial_scanner.hpp"

#include <dirent.h>

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <vector>

#include "micovio/mavlink_parser.hpp"
#include "micovio/serial_port.hpp"

namespace micovio {

std::vector<std::string> list_candidate_ports(const std::vector<std::string>& patterns) {
    std::vector<std::string> out;
    DIR* dir = ::opendir("/dev");
    if (dir == nullptr) return out;

    dirent* entry = nullptr;
    while ((entry = ::readdir(dir)) != nullptr) {
        const std::string name = entry->d_name;
        for (const std::string& p : patterns) {
            if (!p.empty() && name.compare(0, p.size(), p) == 0) {
                out.push_back("/dev/" + name);
                break;
            }
        }
    }
    ::closedir(dir);

    std::sort(out.begin(), out.end());
    return out;
}

bool probe_micovio(const std::string& path, int baud, int probe_ms, std::string* err) {
    SerialPort sp;
    if (!sp.open(SerialPort::Config{path, baud}, err)) {
        return false;  // 打不开（不存在/被独占）→ 跳过
    }

    MavlinkParser parser;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(probe_ms);
    std::vector<uint8_t> buf(1024);
    while (std::chrono::steady_clock::now() < deadline) {
        const int n = sp.read(buf.data(), buf.size(), 50);
        if (n < 0) break;  // 读错误 → 判定失败
        if (n > 0) parser.feed(buf.data(), static_cast<size_t>(n));
        if (parser.stats().good_frames > 0) return true;  // 命中 MicoVIO 签名
    }
    return false;
}

std::string scan_micovio(const ScanConfig& cfg) {
    for (const std::string& path : list_candidate_ports(cfg.patterns)) {
        std::string err;
        if (probe_micovio(path, cfg.baud, cfg.probe_ms, &err)) {
            return path;
        }
    }
    return "";
}

}  // namespace micovio
