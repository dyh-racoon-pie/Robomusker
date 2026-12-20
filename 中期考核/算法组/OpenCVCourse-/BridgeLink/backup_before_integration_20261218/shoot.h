#pragma once

// 保持原工程的调用形式：mode1(rcd, center)、mode2(rcd, center)。
// 仅处理像素点、预测与近似角度；不打开相机、不访问串口、不触发发射。
// 要求 C++17 或以上（你的 Visual Studio 工程已使用 C++20）。
#include <opencv2/core/types.hpp>
#include <algorithm>
#include <cmath>
#include <deque>
#include <limits>
#include <utility>
#include <vector>
#include <iostream>

using namespace std;
// L：云台到机关平面的近似距离；R：机关的实际旋转半径。
// 两者必须使用相同长度单位，填写实际测量值。0 表示尚未配置。
inline double L = 1.0;
inline double R = 0.5;
// 预测提前量，单位秒，应包含图像/控制延迟与弹丸飞行时间。
inline double t = 0.0;

// ===== 可调整参数 =====
inline double angular_speed = 3.0;       // rad/s；正值在图像中顺时针转
inline bool mode2_measure_speed = false; // false：沿用原来的固定角速度预测
inline double history_fps = 30.0;        // 开启测速度时使用的实际历史帧率
inline int min_valid_frames = 3;
inline double min_valid_ratio = 0.5;
inline int max_history_frames = 20;
inline double stable_radius_ratio = 0.2; // mode1 允许的抖动 / 机关像素半径
inline double stable_min_pixels = 3.0;   // 防止接近中心时容差变成 0
inline double radius_change_ratio = 0.25;// mode2 旋转半径一致性要求
inline double max_angular_speed = 12.0;  // 测速与换靶检查上限，rad/s

inline bool valid_target(cv::Point p) {
    return p.x >= 0 && p.y >= 0;
}

inline bool valid_angle(const std::pair<double, double>& angle) {
    return std::isfinite(angle.first) && std::isfinite(angle.second);
}

inline double dis(cv::Point a, cv::Point b) {
    return std::hypot(static_cast<double>(a.x) - b.x,
        static_cast<double>(a.y) - b.y);
}

namespace shoot_detail {
    struct Sample {
        cv::Point point;
        int index;
    };

    inline cv::Point invalid_point() { return cv::Point(-1, -1); }

    inline std::pair<double, double> invalid_angle() {
        const double nan = std::numeric_limits<double>::quiet_NaN();
        return { nan, nan };
    }

    inline bool settings_valid() {
        return min_valid_frames >= 3 && max_history_frames >= min_valid_frames &&
            std::isfinite(min_valid_ratio) && min_valid_ratio > 0.0 &&
            min_valid_ratio <= 1.0;
    }

    // 只检查最近 max_history_frames 帧，保留帧下标，避免丢帧时测速错算时间。
    inline std::vector<Sample> collect(const std::deque<std::vector<cv::Point>>& rcd) {
        std::vector<Sample> samples;
        if (!settings_valid() || rcd.empty() || rcd.back().size() != 1 ||
            !valid_target(rcd.back()[0])) return samples;
        const std::size_t begin = rcd.size() > static_cast<std::size_t>(max_history_frames)
            ? rcd.size() - static_cast<std::size_t>(max_history_frames) : 0;
        for (std::size_t i = begin; i < rcd.size(); ++i) {
            if (rcd[i].size() == 1 && valid_target(rcd[i][0]))
                samples.push_back({ rcd[i][0], static_cast<int>(i - begin) });
        }
        const auto total = rcd.size() - begin;
        if (samples.size() < static_cast<std::size_t>(min_valid_frames) ||
            static_cast<double>(samples.size()) / static_cast<double>(total) < min_valid_ratio)
            samples.clear();
        return samples;
    }

    inline cv::Point rounded_point(double x, double y) {
        if (!std::isfinite(x) || !std::isfinite(y) || x < 0.0 || y < 0.0 ||
            x > std::numeric_limits<int>::max() - 1.0 ||
            y > std::numeric_limits<int>::max() - 1.0)
            return invalid_point();
        return cv::Point(static_cast<int>(std::lround(x)), static_cast<int>(std::lround(y)));
    }
} // namespace shoot_detail

// 原 getNewPoint 的四参数版本：允许调用者提供估计出来的角速度。
inline cv::Point getNewPoint(cv::Point center, cv::Point now,
    double lead_time, double omega) {
    if (!valid_target(center) || !valid_target(now) ||
        !std::isfinite(lead_time) || lead_time < 0.0 || !std::isfinite(omega))
        return shoot_detail::invalid_point();
    const double theta = omega * lead_time;
    if (!std::isfinite(theta)) return shoot_detail::invalid_point();
    const double dx = static_cast<double>(now.x) - center.x;
    const double dy = static_cast<double>(now.y) - center.y;
    return shoot_detail::rounded_point(
        center.x + dx * std::cos(theta) - dy * std::sin(theta),
        center.y + dx * std::sin(theta) + dy * std::cos(theta));
}

// 原来的三参数调用仍然有效；默认 angular_speed=3，与原版含义相同。
inline cv::Point getNewPoint(cv::Point center, cv::Point now, double lead_time) {
    return getNewPoint(center, now, lead_time, angular_speed);
}

// ===== mode1：静止/稳定靶 =====
// 返回：稳定靶心的平均像素坐标；无目标、目标不唯一、不稳定时返回 (-1,-1)。
inline cv::Point mode1(const std::deque<std::vector<cv::Point>>& rcd, cv::Point center) {
    const auto samples = shoot_detail::collect(rcd);
    double x = 0.0, y = 0.0;
    for (const auto& sample : samples) {
        x += sample.point.x;
        y += sample.point.y;
    }
    x /= samples.size();
    y /= samples.size();
    const double radius = std::hypot(x - center.x, y - center.y);
    const double tolerance = std::max(stable_min_pixels, stable_radius_ratio * radius);
    // 先算浮点平均值，再统一检查；避免原版逐次整数平均造成截断偏差。
    return shoot_detail::rounded_point(x, y);
}

// ===== mode2：旋转靶 =====
// 默认：取最新靶心，按 angular_speed 预测 t 秒后的位置，保持原版行为。
// 可选：mode2_measure_speed=true，依据历史角度拟合角速度，支持正/反转。
// 注意：rcd 没有时间戳，测速假定每个历史元素相隔 1/history_fps 秒。
inline cv::Point mode2(const std::deque<std::vector<cv::Point>>& rcd, cv::Point center) {
    const auto samples = shoot_detail::collect(rcd);
    if (samples.empty() || !valid_target(center)) return shoot_detail::invalid_point();
    const cv::Point latest = samples.back().point;
    const double latest_radius = dis(latest, center);
    if (latest_radius < 1.0) return shoot_detail::invalid_point();
    if (!std::isfinite(radius_change_ratio) || radius_change_ratio < 0.0)
        return shoot_detail::invalid_point();
    // 防止把半径明显不同的杂点或另一个轨迹接到当前目标上。
    for (const auto& sample : samples) {
        if (std::abs(dis(sample.point, center) - latest_radius) >
            std::max(stable_min_pixels, radius_change_ratio * latest_radius))
            return shoot_detail::invalid_point();
    }
    if (!mode2_measure_speed) return getNewPoint(center, latest, t);
    if (!std::isfinite(history_fps) || history_fps <= 0.0 ||
        !std::isfinite(max_angular_speed) || max_angular_speed <= 0.0)
        return shoot_detail::invalid_point();

    // 将 atan2 的角度跨过 +/-pi 的跳变展开，再用最小二乘直线拟合。
    double sum_t = 0.0, sum_a = 0.0, sum_tt = 0.0, sum_ta = 0.0;
    double previous = 0.0, unwrapped = 0.0;
    int previous_index = 0;
    for (std::size_t i = 0; i < samples.size(); ++i) {
        const auto& sample = samples[i];
        const double angle = std::atan2(static_cast<double>(sample.point.y) - center.y,
            static_cast<double>(sample.point.x) - center.x);
        if (i == 0) unwrapped = angle;
        else {
            const double delta = std::atan2(std::sin(angle - previous), std::cos(angle - previous));
            const double dt = (sample.index - previous_index) / history_fps;
            // 额外 0.04 rad 容纳像素量化误差；大幅跳变按换靶/误识别处理。
            if (std::abs(delta) > max_angular_speed * dt + 0.04)
                return shoot_detail::invalid_point();
            unwrapped += delta;
        }
        const double seconds = (sample.index - samples.back().index) / history_fps;
        sum_t += seconds;
        sum_a += unwrapped;
        sum_tt += seconds * seconds;
        sum_ta += seconds * unwrapped;
        previous = angle;
        previous_index = sample.index;
    }
    const double n = static_cast<double>(samples.size());
    const double denominator = n * sum_tt - sum_t * sum_t;
    if (denominator <= 1e-12) return shoot_detail::invalid_point();
    const double omega = (n * sum_ta - sum_t * sum_a) / denominator;
    if (!std::isfinite(omega) || std::abs(omega) > max_angular_speed)
        return shoot_detail::invalid_point();
    return getNewPoint(center, latest, t, omega);
}

// 保留原 confirm_angle 接口：返回 (横向需要转的角度, 图像向下需要转的角度)，rad。
// now_x/now_y 必须是当前角度 rad，不能传入像素或上次的增量。
// 仍为原来的 R/r 比例近似；center 必须同时作为近似零角参考点。
// 它不含相机内参/畸变、枪口外参或重力补偿，不能当作完整弹道解算。
#include <opencv2/core/types.hpp>
#include <cmath>
#include <limits>
#include <utility>

// 返回 {yaw向右为正, pitch向上为正}，单位都是弧度。
// 输入无效时返回 {NaN, NaN}。
inline std::pair<double, double> compute_aim_angles(
    cv::Point target_center,      // 靶心像素
    cv::Point rotation_center,    // 旋转中心像素
    double launcher_distance=L,     // 发射器到旋转中心平面的垂直距离 D，与R同单位
    double orbit_radius=R)          // 靶心实际旋转半径 R，必须>0
{
    const double nan = std::numeric_limits<double>::quiet_NaN();

    if (!std::isfinite(launcher_distance) ||
        !std::isfinite(orbit_radius) ||
        launcher_distance <= 0.0 || orbit_radius <= 0.0) {
        return { nan, nan };
    }
    if (target_center.x < 0 || target_center.y < 0 ||
        rotation_center.x < 0 || rotation_center.y < 0) {
        return { nan, nan };
    }

    const double dx_px =
        static_cast<double>(target_center.x) - rotation_center.x;
    const double dy_px =
        static_cast<double>(target_center.y) - rotation_center.y;
    const double r_px = std::hypot(dx_px, dy_px);   // 靶心到中心的像素距离

    // 靶心正好和旋转中心重合时，正前方偏移为0。
    if (r_px == 0.0) {
        return { 0.0, 0.0 };
    }

    // 已知实际半径R和图像半径r_px，比例R/r_px就是尺度。
    // 把像素偏移的单位方向乘R，得到相对旋转中心的实际水平/竖直位移。
    const double x_right_m = orbit_radius * dx_px / r_px;
    const double y_up_m = -orbit_radius * dy_px / r_px; // 图像y向下，改为向上为正

    // 水平方位角：向右为正。
    const double yaw_right_rad =
        std::atan2(x_right_m, launcher_distance);

    // 先水平转向后，该方向在水平面上的投影长度是 hypot(D, X)。
    // 竖直仰角 = atan2(向上位移, 这个水平投影长度)。
    const double horizontal_reach_m =
        std::hypot(launcher_distance, x_right_m);
    const double pitch_up_rad =
        std::atan2(y_up_m, horizontal_reach_m);

    return { yaw_right_rad, pitch_up_rad };
}

#include "rotation_center.h"
