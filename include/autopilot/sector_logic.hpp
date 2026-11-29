// Logic with no ROS dependency so it can be unit-tested on its own.
#pragma once

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

namespace autopilot
{

constexpr double kPi = 3.14159265358979323846;

struct ScanSummary
{
  bool front_blocked = false;
  float left_clearance = std::numeric_limits<float>::infinity();
  float right_clearance = std::numeric_limits<float>::infinity();
};

inline bool is_valid_range(float r, float range_min, float range_max)
{
  return std::isfinite(r) && r >= range_min && r <= range_max;
}

// Wrap an angle to [-pi, pi).
inline double wrap_to_pi(double a)
{
  a = std::fmod(a + kPi, 2.0 * kPi);
  if (a < 0.0) {
    a += 2.0 * kPi;
  }
  return a - kPi;
}

// Split a LaserScan in three sectors, using the real beam angles
// (so it does not depend on the LiDAR having exactly 360 beams):
// - front : |angle| <= width
// - left  : width < angle <= 2 * width
// - right : -2 * width <= angle < -width
// Angle 0 is straight ahead, positive is counterclockwise (REP-103).
// Clearances start at range_max, which means "nothing seen in this sector".
inline ScanSummary summarize_scan(
  const std::vector<float> & ranges, double angle_min, double angle_increment,
  double range_min, double range_max, double min_distance, double sector_width_deg)
{
  constexpr double kEps = 1e-4;  // rad, absorbs float rounding on the beam angles
  const double width = sector_width_deg * kPi / 180.0;

  ScanSummary out;
  out.left_clearance = static_cast<float>(range_max);
  out.right_clearance = static_cast<float>(range_max);

  for (size_t i = 0; i < ranges.size(); ++i) {
    const float r = ranges[i];
    if (!is_valid_range(r, static_cast<float>(range_min), static_cast<float>(range_max))) {
      continue;
    }
    const double a = wrap_to_pi(angle_min + static_cast<double>(i) * angle_increment);

    if (std::fabs(a) <= width + kEps) {
      if (r < min_distance) {
        out.front_blocked = true;
      }
    } else if (a > 0.0 && a <= 2.0 * width + kEps) {
      out.left_clearance = std::min(out.left_clearance, r);
    } else if (a < 0.0 && a >= -2.0 * width - kEps) {
      out.right_clearance = std::min(out.right_clearance, r);
    }
  }
  return out;
}

// Turn toward the side with more free space. Positive = left (counterclockwise).
inline double choose_turn(float left_clear, float right_clear, double turn_speed)
{
  return (left_clear > right_clear) ? turn_speed : -turn_speed;
}

// The obstacle flag only flips after `cycles` consecutive agreeing readings.
// This stops the robot from flickering between "turn" and "go" on LiDAR noise.
class Debounce
{
public:
  explicit Debounce(int cycles = 3) {set_cycles(cycles);}

  void set_cycles(int cycles)
  {
    max_ = std::max(1, cycles);
    counter_ = std::clamp(counter_, -max_, max_);
  }

  bool update(bool detected)
  {
    counter_ = detected ? std::min(counter_ + 1, max_) : std::max(counter_ - 1, -max_);
    if (counter_ >= max_) {
      state_ = true;
    } else if (counter_ <= -max_) {
      state_ = false;
    }
    return state_;
  }

  bool state() const {return state_;}

private:
  int max_ = 3;
  int counter_ = 0;
  bool state_ = false;
};

}  // namespace autopilot
