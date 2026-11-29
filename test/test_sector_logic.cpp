#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "autopilot/sector_logic.hpp"

using autopilot::Debounce;
using autopilot::summarize_scan;

namespace
{
constexpr double kRangeMin = 0.12;
constexpr double kRangeMax = 3.5;

std::vector<float> empty_scan(size_t n) {return std::vector<float>(n, 3.0f);}
double inc(size_t n) {return 2.0 * autopilot::kPi / static_cast<double>(n);}
}  // namespace

TEST(SectorLogic, FrontObstacleIsDetected)
{
  auto r = empty_scan(360);
  r[0] = 0.3f;
  auto s = summarize_scan(r, 0.0, inc(360), kRangeMin, kRangeMax, 0.5, 25);
  EXPECT_TRUE(s.front_blocked);
}

TEST(SectorLogic, ObstacleBehindIsIgnored)
{
  auto r = empty_scan(360);
  r[180] = 0.2f;
  auto s = summarize_scan(r, 0.0, inc(360), kRangeMin, kRangeMax, 0.5, 25);
  EXPECT_FALSE(s.front_blocked);
}

TEST(SectorLogic, FrontWrapsAroundTheEndOfTheArray)
{
  auto r = empty_scan(360);
  r[345] = 0.3f;  // -15 deg
  auto s = summarize_scan(r, 0.0, inc(360), kRangeMin, kRangeMax, 0.5, 25);
  EXPECT_TRUE(s.front_blocked);
}

TEST(SectorLogic, LeftAndRightClearance)
{
  auto r = empty_scan(360);
  r[40] = 0.7f;   // +40 deg, left sector (25..50)
  r[320] = 0.9f;  // -40 deg, right sector
  auto s = summarize_scan(r, 0.0, inc(360), kRangeMin, kRangeMax, 0.5, 25);
  EXPECT_FALSE(s.front_blocked);
  EXPECT_NEAR(s.left_clearance, 0.7f, 1e-6);
  EXPECT_NEAR(s.right_clearance, 0.9f, 1e-6);
}

TEST(SectorLogic, EmptySectorsReportRangeMax)
{
  std::vector<float> r(360, std::nanf(""));
  auto s = summarize_scan(r, 0.0, inc(360), kRangeMin, kRangeMax, 0.5, 25);
  EXPECT_FALSE(s.front_blocked);
  EXPECT_NEAR(s.left_clearance, kRangeMax, 1e-6);
  EXPECT_NEAR(s.right_clearance, kRangeMax, 1e-6);
}

TEST(SectorLogic, InvalidReadingsAreIgnored)
{
  auto r = empty_scan(360);
  r[0] = INFINITY;
  r[1] = 0.01f;  // below range_min
  auto s = summarize_scan(r, 0.0, inc(360), kRangeMin, kRangeMax, 0.5, 25);
  EXPECT_FALSE(s.front_blocked);
}

TEST(SectorLogic, IndependentOfAngularResolution)
{
  auto r = empty_scan(720);  // 0.5 deg per beam
  r[80] = 0.6f;              // +40 deg
  auto s = summarize_scan(r, 0.0, inc(720), kRangeMin, kRangeMax, 0.5, 25);
  EXPECT_NEAR(s.left_clearance, 0.6f, 1e-6);
}

TEST(SectorLogic, ScanStartingAtMinusPi)
{
  auto r = empty_scan(360);
  r[180] = 0.3f;  // angle = -pi + 180 deg = 0 -> front
  auto s = summarize_scan(r, -autopilot::kPi, inc(360), kRangeMin, kRangeMax, 0.5, 25);
  EXPECT_TRUE(s.front_blocked);
}

TEST(SectorLogic, TurnsTowardTheFreerSide)
{
  EXPECT_GT(autopilot::choose_turn(2.0f, 1.0f, 0.8), 0.0);
  EXPECT_LT(autopilot::choose_turn(1.0f, 2.0f, 0.8), 0.0);
}

TEST(Debounce, NeedsConsecutiveReadingsToFlip)
{
  Debounce d(3);
  EXPECT_FALSE(d.update(true));
  EXPECT_FALSE(d.update(true));
  EXPECT_TRUE(d.update(true));
  // The counter is clamped at +/-3, so going back to "free" takes 6 clear readings.
  for (int i = 0; i < 5; ++i) {
    EXPECT_TRUE(d.update(false));
  }
  EXPECT_FALSE(d.update(false));
}
