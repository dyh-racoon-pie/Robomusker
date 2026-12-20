#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>

namespace yawlink {

struct DeltaRecord {
  std::uint64_t sequence = 0;
  double dyaw_rad = 0.0;
  double dpitch_rad = 0.0;
  std::int64_t t_ms = 0;
};

inline bool parse_unsigned(const std::string& text, std::uint64_t& value) {
  if (text.empty() || text.front() == '-') {
    return false;
  }
  try {
    std::size_t used = 0;
    value = std::stoull(text, &used, 10);
    return used == text.size();
  } catch (const std::exception&) {
    return false;
  }
}

inline bool parse_signed(const std::string& text, std::int64_t& value) {
  if (text.empty() || text.front() == '-') {
    return false;
  }
  try {
    std::size_t used = 0;
    value = std::stoll(text, &used, 10);
    return used == text.size();
  } catch (const std::exception&) {
    return false;
  }
}

inline bool parse_double(const std::string& text, double& value) {
  if (text.empty()) {
    return false;
  }
  try {
    std::size_t used = 0;
    value = std::stod(text, &used);
    return used == text.size() && std::isfinite(value);
  } catch (const std::exception&) {
    return false;
  }
}

inline std::optional<DeltaRecord> parse_delta_line(const std::string& line) {
  std::string cleaned = line;
  if (!cleaned.empty() && cleaned.back() == '\r') {
    cleaned.pop_back();
  }
  std::istringstream input(cleaned);
  std::string tag;
  std::string sequence;
  std::string dyaw;
  std::string dpitch;
  std::string timestamp;
  std::string extra;

  if (!std::getline(input, tag, ',') || !std::getline(input, sequence, ',') ||
      !std::getline(input, dyaw, ',') || !std::getline(input, dpitch, ',') ||
      !std::getline(input, timestamp, ',')) {
    return std::nullopt;
  }
  // Any fifth comma means this is not the fixed five-field protocol record.
  if (std::getline(input, extra, ',')) {
    return std::nullopt;
  }
  if (tag != "AIM_DELTA") {
    return std::nullopt;
  }

  DeltaRecord record;
  if (!parse_unsigned(sequence, record.sequence) ||
      !parse_double(dyaw, record.dyaw_rad) ||
      !parse_double(dpitch, record.dpitch_rad) ||
      !parse_signed(timestamp, record.t_ms)) {
    return std::nullopt;
  }
  return record;
}

class YawTargetEstimator {
 public:
  explicit YawTargetEstimator(double center_deg = 90.0,
                              double yaw_sign = 1.0,
                              double min_deg = 60.0,
                              double max_deg = 120.0)
      : center_deg_(center_deg),
        yaw_sign_(yaw_sign),
        min_deg_(min_deg),
        max_deg_(max_deg),
        raw_servo_deg_(center_deg) {}

  int apply_delta(double dyaw_rad) {
    if (!std::isfinite(dyaw_rad)) {
      throw std::invalid_argument("non-finite yaw increment");
    }
    // Preserve the unclamped sum so a boundary command does not erase the
    // first small reverse increment when the simulator turns around.
    raw_servo_deg_ += yaw_sign_ * (dyaw_rad * 180.0 / kPi);
    return command_deg();
  }

  int command_deg() const {
    const double clamped =
        std::clamp(raw_servo_deg_, min_deg_, max_deg_);
    return static_cast<int>(std::lround(clamped));
  }

  double estimated_yaw_deg() const {
    return yaw_sign_ * (raw_servo_deg_ - center_deg_);
  }

  double raw_servo_deg() const { return raw_servo_deg_; }

 private:
  static constexpr double kPi = 3.14159265358979323846;
  double center_deg_;
  double yaw_sign_;
  double min_deg_;
  double max_deg_;
  double raw_servo_deg_;
};

}  // namespace yawlink
