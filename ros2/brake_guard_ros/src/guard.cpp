#include "brake_guard_ros/guard.hpp"

#include <algorithm>
#include <cmath>

namespace brake_guard
{
namespace
{
void put(uint8_t * p, double value, double unit, long low, long high)
{
  const long raw = std::clamp(std::lround(value / unit), low, high);
  p[0] = static_cast<uint8_t>(raw & 0xFF);
  p[1] = static_cast<uint8_t>((raw >> 8) & 0xFF);
}
}  // namespace

double distance_ahead(const std::vector<Point> & points, double curvature, const Config & config)
{
  std::vector<double> hits;
  for (const auto & p : points) {
    double along = p.x, aside = p.y;
    if (std::abs(curvature) > 1e-3) {
      // Turn the circle into a straight line: way along the circle, and distance to it.
      const double radius = 1.0 / curvature;
      const double side = radius > 0 ? 1.0 : -1.0;
      const double angle = std::atan2(p.x, side * (radius - p.y));
      along = std::abs(radius) * angle;
      aside = side * (radius - side * std::hypot(p.x, radius - p.y));
      if (angle > M_PI / 2) continue;  // further than a quarter turn: too uncertain
    }
    if (along > config.front - 0.05 && std::abs(aside) <= config.half_width) {
      hits.push_back(std::max(along - config.front, 0.0));
    }
  }
  const auto needed = static_cast<size_t>(std::max(config.min_points, 1));
  if (hits.size() < needed) return kNothing;
  std::nth_element(hits.begin(), hits.begin() + (needed - 1), hits.end());
  const double gap = hits[needed - 1];
  return gap <= config.range ? gap : kNothing;
}

Guard::Guard(const Config & config) : config_(config)
{
  aeb_init(&controller_, &config_.limits);
}

void Guard::send(uint32_t id, aeb_frame_t & frame, uint8_t & counter, uint32_t now_ms)
{
  frame.id = id;
  frame.dlc = 8;
  frame.data[6] = counter;
  frame.data[7] = aeb_checksum(id, frame.data);
  counter = static_cast<uint8_t>((counter + 1) & 0x0F);
  aeb_on_frame(&controller_, &frame, now_ms);
}

// The path follows the command, because the command says where the robot is going to drive.
double Guard::curvature() const
{
  return command_.speed > 0.05 ? command_.turn / command_.speed : 0.0;
}

void Guard::on_speed(double speed, uint32_t now_ms)
{
  if (!std::isfinite(speed)) return;  // no message: the timeout will report it
  speed_ = speed;
  aeb_frame_t frame{};
  put(&frame.data[0], std::max(speed, 0.0), 0.01, 0, 65535);
  send(AEB_ID_EGO, frame, speed_counter_, now_ms);
}

void Guard::on_main_scan(const std::vector<Point> & points, uint32_t now_ms)
{
  const double measured = distance_ahead(points, curvature(), config_);
  const double dt = (now_ms - scan_ms_) * 0.001;
  scan_ms_ = now_ms;
  if (measured == kNothing) {
    tracking_ = false;
    gap_ = kNothing;
  } else {
    const double expected = gap_ - closing_ * dt;
    if (!tracking_ || dt <= 0.0 || dt > 0.5 || std::abs(measured - expected) > config_.agree) {
      gap_ = measured;  // new object: assume that it stands still
      closing_ = speed_;
    } else {
      const double error = measured - expected;
      gap_ = std::max(expected + 0.6 * error, 0.0);
      closing_ -= 0.2 * error / dt;
    }
    tracking_ = true;
  }
  aeb_frame_t frame{};
  if (tracking_) {
    put(&frame.data[0], gap_, 0.01, 0, 65535);
    put(&frame.data[2], closing_, 0.01, -32768, 32767);
    frame.data[4] = 1;
  }
  send(AEB_ID_RADAR, frame, main_counter_, now_ms);
}

void Guard::on_second_scan(const std::vector<Point> & points, uint32_t now_ms)
{
  const double seen = distance_ahead(points, curvature(), config_);
  aeb_frame_t frame{};
  if (seen != kNothing) {
    frame.data[0] = tracking_ && std::abs(seen - gap_) <= config_.agree ? 1 : 0;
    frame.data[1] = static_cast<uint8_t>(std::clamp(std::lround(std::ceil(seen)), 1L, 255L));
  }
  send(AEB_ID_CAMERA, frame, second_counter_, now_ms);
}

void Guard::on_command(Motion command, uint32_t now_ms)
{
  if (!std::isfinite(command.speed) || !std::isfinite(command.turn)) return;
  command_ = command;
  command_ms_ = now_ms;
  has_command_ = true;
}

Result Guard::step(uint32_t now_ms)
{
  aeb_frame_t status;
  Result result{};
  result.decision = aeb_step(&controller_, now_ms, &status);
  result.mode = static_cast<aeb_mode_t>((status.data[0] >> 2) & 3);
  result.faults = status.data[1];
  result.gap = gap_;
  result.reason = "driving";

  const double dt = has_step_ ? (now_ms - step_ms_) * 0.001 : 0.0;
  step_ms_ = now_ms;
  has_step_ = true;

  Motion wanted = command_;
  if (!has_command_ || (now_ms - command_ms_) * 0.001 > config_.command_timeout) {
    wanted = {0.0, 0.0};
    result.reason = "no command";
  }

  // After an emergency stop the robot waits until the way is really free. In a car, the driver decides that.
  const bool free = result.mode != AEB_MODE_OFF && gap_ > config_.restart_gap;
  const bool must_stop = result.decision == AEB_BRAKE || (wanted.speed > 0.0 && gap_ <= config_.stop_gap);
  if (!free || !was_free_ || must_stop) free_since_ms_ = now_ms;
  was_free_ = free;
  if (must_stop) holding_ = true;
  else if (free && (now_ms - free_since_ms_) * 0.001 >= config_.restart_time) holding_ = false;

  double limit = std::max(wanted.speed, 0.0);
  if (wanted.speed > 0.0) {
    if (result.mode == AEB_MODE_OFF) {
      limit = 0.0;  // no driver on board: without sensors the only safe state is to stand
      result.reason = "sensor fault";
    } else if (holding_) {
      limit = 0.0;
      result.reason = result.decision == AEB_BRAKE ? "emergency stop" : "way is blocked";
    } else if (result.decision == AEB_WARN) {
      limit = wanted.speed * config_.warn_factor;
      result.reason = "slower, object ahead";
    } else if (result.mode == AEB_MODE_WARN_ONLY && wanted.speed > config_.degraded_speed) {
      limit = config_.degraded_speed;
      result.reason = "slower, second sensor missing";
    }
  }

  result.motion = wanted;
  if (limit < wanted.speed) {
    // Brake as hard as allowed, but do not jump. The robot stays on its path: turn and speed shrink together.
    const double slowest = last_.speed - config_.limits.max_brake * dt;
    result.motion.speed = std::min(std::max(limit, slowest), wanted.speed);
    result.motion.turn = wanted.turn * result.motion.speed / wanted.speed;
  }
  last_ = result.motion;
  return result;
}

std::string fault_text(uint8_t faults)
{
  static const char * const names[] = {"main scanner missing", "second sensor missing", "odometry missing",
    "wrong checksum", "wrong counter", "main scanner frozen", "main scanner blind"};
  std::string text;
  for (int i = 0; i < 7; i++) {
    if (faults & (1u << i)) text += (text.empty() ? "" : ", ") + std::string(names[i]);
  }
  return text;
}
}  // namespace brake_guard
