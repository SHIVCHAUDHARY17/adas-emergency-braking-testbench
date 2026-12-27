// Safety filter for a mobile robot, without any ROS inside, so that it is easy to test.
//
//   navigation -> speed command -> [ Guard ] -> safe speed command -> motors
//
// The decision comes from the C controller of the car. It gets its data as the same CAN messages:
//   main laser scanner  = radar     (distance and closing speed)
//   depth camera        = camera    (must confirm, and shows a blind scanner)
//   wheel odometry      = vehicle signals
#pragma once
#include <cstdint>
#include <limits>
#include <string>
#include <vector>

extern "C" {
#include "aeb.h"
}

namespace brake_guard
{
constexpr double kNothing = std::numeric_limits<double>::infinity();

struct Point { double x, y; };          // m, robot frame: x ahead, y left
struct Motion { double speed, turn; };  // m/s, rad/s

struct Config
{
  aeb_config_t limits{};
  double half_width = 0.30;      // m, half of the robot width plus a margin
  double front = 0.25;           // m from the robot centre to its front
  double range = 8.0;            // m, objects further away are ignored
  int min_points = 3;            // a single wrong laser point is no obstacle
  double agree = 0.5;            // m, both sensors mean the same object
  double stop_gap = 0.30;        // m, start to stop at this distance at the latest
  double restart_gap = 1.00;     // m, free distance needed to go on after a stop
  double restart_time = 1.0;     // s, and it must stay free for this time
  double warn_factor = 0.5;      // share of the wanted speed during a warning
  double degraded_speed = 0.3;   // m/s if the second sensor is missing
  double command_timeout = 0.5;  // s
};

struct Result
{
  Motion motion;
  aeb_decision_t decision;
  aeb_mode_t mode;
  uint8_t faults;
  double gap;
  const char * reason;  // why the command was changed, or "driving"
};

// Free distance along the path that the robot is going to drive. The path is a circle with this
// curvature (1/m, left is positive). kNothing if nothing is in the way.
double distance_ahead(const std::vector<Point> & points, double curvature, const Config & config);

class Guard
{
public:
  explicit Guard(const Config & config);

  void on_speed(double speed, uint32_t now_ms);
  void on_main_scan(const std::vector<Point> & points, uint32_t now_ms);
  void on_second_scan(const std::vector<Point> & points, uint32_t now_ms);
  void on_command(Motion command, uint32_t now_ms);
  Result step(uint32_t now_ms);  // call every 10 ms

private:
  void send(uint32_t id, aeb_frame_t & frame, uint8_t & counter, uint32_t now_ms);
  double curvature() const;

  Config config_;
  aeb_t controller_{};
  uint8_t speed_counter_ = 0, main_counter_ = 0, second_counter_ = 0;
  Motion command_{0.0, 0.0}, last_{0.0, 0.0};
  uint32_t command_ms_ = 0, scan_ms_ = 0, step_ms_ = 0, free_since_ms_ = 0;
  bool has_command_ = false, has_step_ = false, tracking_ = false, holding_ = false, was_free_ = false;
  double speed_ = 0.0, gap_ = kNothing, closing_ = 0.0;
};

std::string fault_text(uint8_t faults);
}  // namespace brake_guard
