// [2027-01-02] 底座 IMU 模式下 Pitch 关节角度与电机单圈编码器双向换算工具（移植自 df409a9）
#pragma once

#include <algorithm>
#include <cmath>
#include <optional>

namespace universal_controller::pitch_joint {
constexpr int counts = 8192;
constexpr double rad_per_deg = 3.14159265358979323846 / 180.0;

// The motor position servo accepts an absolute single-turn reference. Positive ECD is up.
inline int reference(double world_up_deg, double base_down_rad, int center, double low, double high) {
    const double joint_up_deg = std::clamp(world_up_deg + base_down_rad / rad_per_deg, low, high);
    const int raw = center + static_cast<int>(std::lround(joint_up_deg * counts / 360.0));
    return (raw % counts + counts) % counts;
}

inline std::optional<double> measured(int ecd, int center, bool online, int error,
                                      double low, double high) {
    if (!online || error || ecd < 0 || ecd >= counts || center < 0 || center >= counts) return {};
    const double up = std::remainder(ecd - center, counts) * 360.0 / counts;
    constexpr double margin_deg = 2.0;  // allow mechanical overshoot, reject gross zero faults
    if (up < low - margin_deg || up > high + margin_deg) return {};
    return -up * rad_per_deg;
}
}  // namespace universal_controller::pitch_joint
