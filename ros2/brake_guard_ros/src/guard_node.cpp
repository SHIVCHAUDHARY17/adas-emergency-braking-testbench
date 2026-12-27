// ROS 2 around the guard: topics in, topics out, parameters. No decisions in here.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <std_msgs/msg/string.hpp>

#include "brake_guard_ros/guard.hpp"

namespace brake_guard
{
using diagnostic_msgs::msg::DiagnosticStatus;

class GuardNode : public rclcpp::Node
{
public:
  explicit GuardNode(const rclcpp::NodeOptions & options) : Node("brake_guard", options), guard_(read_config())
  {
    main_pose_ = read_pose("main_scan");
    second_pose_ = read_pose("second_scan");
    start_ = std::chrono::steady_clock::now();

    const auto sensor = rclcpp::SensorDataQoS();
    odometry_ = create_subscription<nav_msgs::msg::Odometry>("odom", sensor,
      [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {guard_.on_speed(m->twist.twist.linear.x, now_ms());});
    main_ = create_subscription<sensor_msgs::msg::LaserScan>("scan", sensor,
      [this](sensor_msgs::msg::LaserScan::ConstSharedPtr m) {guard_.on_main_scan(points(*m, main_pose_), now_ms());});
    second_ = create_subscription<sensor_msgs::msg::LaserScan>("depth_scan", sensor,
      [this](sensor_msgs::msg::LaserScan::ConstSharedPtr m) {guard_.on_second_scan(points(*m, second_pose_), now_ms());});
    command_ = create_subscription<geometry_msgs::msg::Twist>("cmd_vel", 10,
      [this](geometry_msgs::msg::Twist::ConstSharedPtr m) {
        others_ = *m;
        guard_.on_command({m->linear.x, m->angular.z}, now_ms());
      });

    safe_ = create_publisher<geometry_msgs::msg::Twist>("cmd_vel_safe", 10);
    diagnostics_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/diagnostics", 10);
    state_ = create_publisher<std_msgs::msg::String>("~/state", rclcpp::QoS(1).transient_local());
    timer_ = create_wall_timer(std::chrono::milliseconds(10), [this] {step();});
  }

private:
  struct Pose { double x, y, yaw; };

  // Real time, not simulated time: a timeout must also work if the clock of a simulation stops.
  uint32_t now_ms() const
  {
    using std::chrono::duration_cast;
    return static_cast<uint32_t>(
      duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - start_).count());
  }

  double number(const std::string & name, double fallback) {return declare_parameter<double>(name, fallback);}
  uint32_t count(const std::string & name, int fallback)
  {
    const auto value = declare_parameter<int>(name, fallback);
    if (value < 0) throw std::invalid_argument(name + " must not be negative");
    return static_cast<uint32_t>(value);
  }

  Pose read_pose(const std::string & sensor)
  {
    return {number(sensor + ".x", 0.0), number(sensor + ".y", 0.0), number(sensor + ".yaw", 0.0)};
  }

  Config read_config()
  {
    Config c;
    // Limits for a slow indoor robot. The names are the same as for the car.
    c.limits.brake_threshold = static_cast<float>(number("brake_threshold", 0.6));
    c.limits.max_brake = static_cast<float>(number("max_brake", 1.0));
    c.limits.brake_delay_s = static_cast<float>(number("brake_delay_s", 0.20));
    c.limits.warn_lead_s = static_cast<float>(number("warn_lead_s", 0.8));
    c.limits.standstill_gap_m = static_cast<float>(number("standstill_gap_m", 0.35));
    c.limits.min_ego_speed = static_cast<float>(number("min_ego_speed", 0.12));
    c.limits.min_closing = static_cast<float>(number("min_closing", 0.05));
    c.limits.blind_max_gap_m = static_cast<float>(number("blind_max_gap_m", 3.0));
    c.limits.confirm_frames = count("confirm_frames", 2);
    c.limits.frozen_frames = count("frozen_frames", 10);
    c.limits.radar_timeout_ms = count("main_timeout_ms", 250);
    c.limits.camera_timeout_ms = count("second_timeout_ms", 300);
    c.limits.ego_timeout_ms = count("odometry_timeout_ms", 150);
    c.limits.warn_hold_ms = count("warn_hold_ms", 300);
    c.limits.fault_hold_ms = count("fault_hold_ms", 1000);
    c.limits.blind_ms = count("blind_ms", 500);
    c.half_width = number("half_width", c.half_width);
    c.front = number("front", c.front);
    c.range = number("range", c.range);
    c.min_points = static_cast<int>(count("min_points", c.min_points));
    c.agree = number("agree", c.agree);
    c.stop_gap = number("stop_gap", c.stop_gap);
    c.restart_gap = number("restart_gap", c.restart_gap);
    c.restart_time = number("restart_time", c.restart_time);
    c.warn_factor = number("warn_factor", c.warn_factor);
    c.degraded_speed = number("degraded_speed", c.degraded_speed);
    c.command_timeout = number("command_timeout", c.command_timeout);
    if (c.limits.max_brake <= 0 || c.restart_gap < c.stop_gap) {
      throw std::invalid_argument("max_brake must be positive, and restart_gap at least stop_gap");
    }
    return c;
  }

  static std::vector<Point> points(const sensor_msgs::msg::LaserScan & scan, const Pose & pose)
  {
    std::vector<Point> result;
    result.reserve(scan.ranges.size());
    for (size_t i = 0; i < scan.ranges.size(); i++) {
      const double r = scan.ranges[i];
      if (!std::isfinite(r) || r < scan.range_min || r > scan.range_max) continue;
      const double angle = pose.yaw + scan.angle_min + i * scan.angle_increment;
      result.push_back({pose.x + r * std::cos(angle), pose.y + r * std::sin(angle)});
    }
    return result;
  }

  void step()
  {
    const Result r = guard_.step(now_ms());
    auto message = others_;
    message.linear.x = r.motion.speed;
    message.angular.z = r.motion.turn;
    safe_->publish(message);

    const std::string text = r.faults ? std::string(r.reason) + " (" + fault_text(r.faults) + ")" : r.reason;
    const bool changed = text != last_text_;
    if (changed) {
      last_text_ = text;
      std_msgs::msg::String state;
      state.data = text;
      state_->publish(state);
      RCLCPP_INFO(get_logger(), "%s", text.c_str());
    }
    if (changed || ++since_diagnostics_ >= 50) {
      since_diagnostics_ = 0;
      publish_diagnostics(r, text);
    }
  }

  void publish_diagnostics(const Result & r, const std::string & text)
  {
    DiagnosticStatus status;
    status.name = "brake_guard";
    status.message = text;
    status.level = r.mode == AEB_MODE_OFF ? DiagnosticStatus::ERROR : r.faults ? DiagnosticStatus::WARN : DiagnosticStatus::OK;
    const auto add = [&status](const std::string & key, const std::string & value) {
        diagnostic_msgs::msg::KeyValue pair;
        pair.key = key;
        pair.value = value;
        status.values.push_back(pair);
      };
    add("decision", std::to_string(r.decision));
    add("mode", std::to_string(r.mode));
    add("faults", std::to_string(r.faults));
    add("gap", std::isfinite(r.gap) ? std::to_string(r.gap) : "none");
    diagnostic_msgs::msg::DiagnosticArray message;
    message.header.stamp = now();
    message.status.push_back(status);
    diagnostics_->publish(message);
  }

  Guard guard_;
  Pose main_pose_{}, second_pose_{};
  std::chrono::steady_clock::time_point start_;
  geometry_msgs::msg::Twist others_;
  std::string last_text_;
  int since_diagnostics_ = 0;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odometry_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr main_, second_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr command_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr safe_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostics_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace brake_guard

RCLCPP_COMPONENTS_REGISTER_NODE(brake_guard::GuardNode)
