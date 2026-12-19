#pragma once

// 端口自动发现：枚举 /dev 下候选串口，按 MicoVIO 数据签名逐口探测。
// 无 ROS 依赖。换用其它发现方式（udev/配置文件）时，只需新增一个「解析端口」函数，
// 节点侧调用点不变。

#include <string>
#include <vector>

namespace micovio {

struct ScanConfig {
    std::vector<std::string> patterns{"ttyUSB", "ttyACM", "ttyTHS"};  // /dev 下节点名前缀
    int baud{921600};
    int probe_ms{300};  // 每个候选端口探测时长
};

// 枚举 /dev 下匹配任一前缀的串口节点（如 /dev/ttyUSB0、/dev/ttyTHS1），排序后返回。
std::vector<std::string> list_candidate_ports(const std::vector<std::string>& patterns);

// 探测单个端口是否为 MicoVIO：打开 → 读 probe_ms → 喂解析器 → 是否出现合法帧。
// 返回是否命中；打开失败（不存在/被独占）视为未命中。err 非空时写入打开失败原因。
bool probe_micovio(const std::string& path, int baud, int probe_ms, std::string* err);

// 依次探测所有候选端口，返回命中的第一个路径；无命中返回空串。
std::string scan_micovio(const ScanConfig& cfg);

}  // namespace micovio
