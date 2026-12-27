// The guard without ROS: exact times, exact distances.
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

#include "brake_guard_ros/guard.hpp"

using brake_guard::Config;
using brake_guard::distance_ahead;
using brake_guard::Guard;
using brake_guard::kNothing;
using brake_guard::Motion;
using brake_guard::Point;
using brake_guard::Result;

namespace
{
Config robot()
{
  Config c;
  c.limits = {0.6f, 1.0f, 0.2f, 0.8f, 0.35f, 0.12f, 0.05f, 3.0f, 2, 10, 250, 300, 150, 300, 1000, 500};
  return c;
}

std::vector<Point> wall(double x) {return {{x, -0.2}, {x, -0.1}, {x, 0.0}, {x, 0.1}, {x, 0.2}};}

// A robot on a straight line with a wall ahead. Odometry every 20 ms, scanners every 70 ms.
struct Drive
{
  explicit Drive(Config c = robot()) : guard(c), config(c) {}

  Result run(double seconds, Motion command = {1.0, 0.0})
  {
    Result r{};
    for (int i = 0; i < static_cast<int>(seconds * 100); i++) {
      now += 10;
      if (now % 20 == 0 && odometry) guard.on_speed(speed, now);
      const double noise = 0.004 * std::sin(now * 0.7);
      if (now % 70 == 0 && main) guard.on_main_scan(blind ? std::vector<Point>{} : wall(gap + config.front + noise), now);
      if (now % 70 == 10 && second) guard.on_second_scan(wall(gap + config.front - noise), now);
      if (commands) guard.on_command(command, now);
      r = guard.step(now);
      speed += std::clamp(r.motion.speed - speed, -0.015, 0.015);  // the motors need time: 1.5 m/s2
      gap -= speed * 0.01;
      closest = std::min(closest, gap);
    }
    return r;
  }

  Guard guard;
  Config config;
  uint32_t now = 1000;
  double speed = 0.0, gap = 6.0, closest = 100.0;
  bool odometry = true, main = true, second = true, blind = false, commands = true;
};
}  // namespace

TEST(Distance, StraightAhead)
{
  const Config c = robot();
  EXPECT_NEAR(distance_ahead(wall(2.0), 0.0, c), 1.75, 1e-9);
  EXPECT_EQ(distance_ahead(wall(-2.0), 0.0, c), kNothing);
  EXPECT_EQ(distance_ahead({}, 0.0, c), kNothing);
  EXPECT_EQ(distance_ahead(wall(9.0), 0.0, c), kNothing);              // out of range
  EXPECT_EQ(distance_ahead({{2, 0.31}, {2, 0.32}, {2, -0.31}}, 0.0, c), kNothing);   // beside us
  EXPECT_NEAR(distance_ahead({{2, 0.30}, {2, 0.29}, {2, -0.30}}, 0.0, c), 1.75, 1e-9);
}

TEST(Distance, SingleWrongPointsAreNoObstacle)
{
  auto points = wall(3.0);
  points.push_back({0.5, 0.0});
  points.push_back({0.6, 0.0});
  EXPECT_NEAR(distance_ahead(points, 0.0, robot()), 2.75, 1e-9);
  points.push_back({0.7, 0.0});
  EXPECT_NEAR(distance_ahead(points, 0.0, robot()), 0.45, 1e-9);
}

TEST(Distance, FollowsTheCurve)
{
  const Config c = robot();
  // A quarter circle to the left with radius 2 ends at (2, 2). Half way: 45 degrees.
  const double d = 2.0 * std::sin(M_PI / 4), up = 2.0 - 2.0 * std::cos(M_PI / 4);
  const std::vector<Point> left = {{d, up}, {d, up}, {d, up}}, right = {{d, -up}, {d, -up}, {d, -up}};
  EXPECT_NEAR(distance_ahead(left, 0.5, c), M_PI / 2 - c.front, 1e-9);
  EXPECT_NEAR(distance_ahead(right, -0.5, c), M_PI / 2 - c.front, 1e-9);
  EXPECT_EQ(distance_ahead(left, -0.5, c), kNothing);
  EXPECT_EQ(distance_ahead(left, 0.0, c), kNothing);
}

TEST(Guard, StandsUntilAllSensorsAreThere)
{
  Drive d;
  d.main = false;
  EXPECT_EQ(d.run(1.0).motion.speed, 0.0);
  EXPECT_EQ(d.speed, 0.0);
  d.main = true;
  EXPECT_GT(d.run(0.5).motion.speed, 0.9);
}

TEST(Guard, StopsBeforeTheWallAndWaits)
{
  Drive d;
  const Result r = d.run(12.0);
  EXPECT_GT(d.closest, 0.1);
  EXPECT_LT(d.gap, 1.0);
  EXPECT_NEAR(d.speed, 0.0, 1e-9);
  EXPECT_STREQ(r.reason, "way is blocked");
}

TEST(Guard, WarnsBeforeItBrakes)
{
  Drive d;
  bool slower = false;
  for (int i = 0; i < 1200; i++) {
    const Result r = d.run(0.01);
    if (r.decision == AEB_WARN) {
      slower = true;
      EXPECT_LT(r.motion.speed, 1.0);
    }
    if (r.decision == AEB_BRAKE) break;
  }
  EXPECT_TRUE(slower);
}

TEST(Guard, NeverBrakesHarderThanAllowed)
{
  Drive d;
  double last = 0.0;
  for (int i = 0; i < 1000; i++) {
    const double now = d.run(0.01).motion.speed;
    EXPECT_GE(now, last - 0.01 - 1e-9);   // 1 m/s2 in 10 ms
    last = now;
  }
}

TEST(Guard, DrivesOnWhenTheWayIsFreeForOneSecond)
{
  Drive d;
  d.run(12.0);
  d.gap = 6.0;
  EXPECT_EQ(d.run(0.9).motion.speed, 0.0);
  EXPECT_GT(d.run(0.5).motion.speed, 0.5);
}

TEST(Guard, WaitsAfterEveryEmergencyStop)
{
  // The way was free for a long time before the stop. That must not count.
  Drive d;
  Result r{};
  while (r.decision != AEB_BRAKE) r = d.run(0.01);
  d.gap = 6.0;
  while (r.decision == AEB_BRAKE) r = d.run(0.01);
  EXPECT_STREQ(r.reason, "way is blocked");
  EXPECT_LT(d.run(0.9).motion.speed, 0.6);
  EXPECT_STREQ(d.run(0.01).reason, "way is blocked");
  EXPECT_STREQ(d.run(0.2).reason, "driving");
}

TEST(Guard, ReverseAndTurningAreAlwaysPossible)
{
  Drive d;
  d.run(12.0);
  Result r = d.run(0.1, {0.0, 1.0});
  EXPECT_EQ(r.motion.turn, 1.0);
  r = d.run(0.1, {-0.2, 0.0});
  EXPECT_EQ(r.motion.speed, -0.2);
}

TEST(Guard, SlowingDownKeepsTheCurve)
{
  Drive d;
  bool checked = false;
  for (int i = 0; i < 1200; i++) {
    const Result r = d.run(0.01, {1.0, 0.02});
    EXPECT_NEAR(r.motion.turn, 0.02 * r.motion.speed, 1e-9);
    checked = checked || (r.motion.speed > 0.1 && r.motion.speed < 0.9);
  }
  EXPECT_TRUE(checked);
}

TEST(Guard, MissingSensors)
{
  for (const char * lost : {"main", "odometry"}) {
    Drive d;
    d.run(2.0);
    (std::string(lost) == "main" ? d.main : d.odometry) = false;
    const Result r = d.run(1.6);
    EXPECT_EQ(r.mode, AEB_MODE_OFF) << lost;
    EXPECT_EQ(r.motion.speed, 0.0) << lost;
    EXPECT_STREQ(r.reason, "sensor fault");
  }
  Drive d;
  d.run(2.0);
  d.second = false;
  const Result r = d.run(1.5);
  EXPECT_EQ(r.mode, AEB_MODE_WARN_ONLY);
  EXPECT_NEAR(r.motion.speed, 0.3, 1e-9);
}

TEST(Guard, StopsWithoutTheSecondSensorToo)
{
  // The controller only warns then. The guard itself stops at stop_gap.
  Drive d;
  d.second = false;
  d.run(30.0);
  EXPECT_GT(d.closest, 0.1);
  EXPECT_NEAR(d.speed, 0.0, 1e-9);
}

TEST(Guard, BlindMainScanner)
{
  Drive d;
  d.blind = true;
  d.gap = 2.8;
  const Result r = d.run(6.0);
  EXPECT_EQ(r.faults, AEB_FAULT_RADAR_BLIND);
  EXPECT_EQ(r.motion.speed, 0.0);
  EXPECT_GT(d.closest, 0.1);
}

TEST(Guard, OldCommandStopsTheRobot)
{
  Drive d;
  d.run(1.5);
  d.commands = false;
  EXPECT_STREQ(d.run(0.45).reason, "driving");
  const Result r = d.run(0.2);
  EXPECT_STREQ(r.reason, "no command");
  EXPECT_EQ(r.motion.speed, 0.0);
}

TEST(Guard, NotANumberIsIgnored)
{
  Drive d;
  d.run(1.5);
  d.guard.on_command({NAN, 0.0}, d.now);
  d.guard.on_speed(NAN, d.now);
  EXPECT_NEAR(d.guard.step(d.now).motion.speed, 1.0, 0.02);
}

TEST(Text, Faults)
{
  EXPECT_EQ(brake_guard::fault_text(0), "");
  EXPECT_EQ(brake_guard::fault_text(1 | 64), "main scanner missing, main scanner blind");
}
