#!/usr/bin/env python3
"""A small robot in a flat world: laser scanner, depth camera, odometry and motors. Writes what happened to a file.

It also plays the navigation: it simply sends the same speed command all the time and never looks.
"""
import json
import math
import sys
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

RADIUS = 0.25          # m, the robot is round
MOTOR_LIMIT = 1.5      # m/s2
STEP = 0.02

# walls: x1, y1, x2, y2. person: when the robot reaches x, somebody (radius 0.2 m) walks from start with this speed.
SCENARIOS = {
    "wall": dict(text="Wall ahead", command=(1.0, 0.0), walls=[(4, -2, 4, 2)], seconds=9, expect="stop"),
    "person": dict(text="Person steps in front, 1.2 m away", command=(1.0, 0.0), walls=[], seconds=12, expect="go on",
                   person=dict(at=1.0, start=(3.4, -1.2), speed=(0.0, 1.0), wait=(0.0, 3.0))),
    "person_late": dict(text="Person steps in front, 0.3 m away", command=(1.0, 0.0), walls=[], seconds=8, expect="slower",
                        person=dict(at=1.0, start=(2.5, -1.2), speed=(0.0, 1.0), wait=(0.0, 3.0))),
    "corridor": dict(text="Corridor, 0.9 m wide", command=(0.8, 0.0), seconds=9, expect="drive",
                     walls=[(-1, 0.45, 9, 0.45), (-1, -0.45, 9, -0.45)]),
    "curve": dict(text="Curve in front of a wall", command=(0.6, 0.6), walls=[(1.6, -3, 1.6, 3)], seconds=8, expect="drive"),
    "blind": dict(text="Wall ahead, laser scanner is blind", command=(1.0, 0.0), walls=[(4, -2, 4, 2)], seconds=9,
                  expect="stop", fault="blind"),
    "silent": dict(text="Laser scanner stops sending", command=(1.0, 0.0), walls=[(9, -2, 9, 2)], seconds=6, expect="stop",
                   fault="silent"),
    "no_camera": dict(text="Wall ahead, depth camera stops sending", command=(1.0, 0.0), walls=[(4, -2, 4, 2)], seconds=16,
                      expect="stop", fault="no_camera"),
}
FAULT_AT = 1.5         # s


def rays(origin, angles, walls, circles, reach):
    """Distance to the nearest object for every angle. Infinite if there is none."""
    ox, oy = origin
    dx, dy = np.cos(angles), np.sin(angles)
    best = np.full(len(angles), np.inf)
    with np.errstate(divide="ignore", invalid="ignore"):
        for x1, y1, x2, y2 in walls:
            ex, ey = x2 - x1, y2 - y1
            det = dx * ey - dy * ex
            t = ((x1 - ox) * ey - (y1 - oy) * ex) / det
            s = ((x1 - ox) * dy - (y1 - oy) * dx) / det
            hit = (np.abs(det) > 1e-9) & (t > 0) & (s >= 0) & (s <= 1)
            best = np.where(hit & (t < best), t, best)
        for cx, cy, r in circles:
            b = (cx - ox) * dx + (cy - oy) * dy
            c = (cx - ox) ** 2 + (cy - oy) ** 2 - r * r
            root = b * b - c
            t = b - np.sqrt(np.where(root > 0, root, np.nan))
            best = np.where((t > 0) & (t < best), t, best)
    return np.where(best <= reach, best, np.inf)


def free_space(x, y, walls, circles):
    """Distance from the edge of the robot to the nearest object."""
    nearest = np.inf
    for x1, y1, x2, y2 in walls:
        ex, ey = x2 - x1, y2 - y1
        s = min(max(((x - x1) * ex + (y - y1) * ey) / (ex * ex + ey * ey), 0.0), 1.0)
        nearest = min(nearest, math.hypot(x - x1 - s * ex, y - y1 - s * ey))
    for cx, cy, r in circles:
        nearest = min(nearest, math.hypot(x - cx, y - cy) - r)
    return nearest - RADIUS


class RobotSim(Node):
    def __init__(self):
        super().__init__("robot_sim")
        self.name = self.declare_parameter("scenario", "wall").value
        self.guarded = self.declare_parameter("guarded", True).value
        self.result_file = self.declare_parameter("result_file", "").value
        self.scene = SCENARIOS[self.name]
        self.rng = np.random.default_rng(1)
        self.x = self.y = self.yaw = self.speed = self.turn = self.t = 0.0
        self.wanted, self.wanted_at = (0.0, 0.0), -9.0
        self.person, self.person_since = None, None
        self.closest, self.impact, self.trace, self.states = math.inf, None, [], []
        self.stopped_at = None

        self.odom = self.create_publisher(Odometry, "odom", qos_profile_sensor_data)
        self.scan = self.create_publisher(LaserScan, "scan", qos_profile_sensor_data)
        self.depth = self.create_publisher(LaserScan, "depth_scan", qos_profile_sensor_data)
        self.command = self.create_publisher(Twist, "cmd_vel", 10)
        self.create_subscription(Twist, "cmd_vel_safe" if self.guarded else "cmd_vel", self.on_motors, 10)
        self.create_subscription(String, "/brake_guard/state", lambda m: self.states.append((round(self.t, 2), m.data)), 10)
        self.ready_at = None
        self.create_timer(STEP, self.step)
        self.n = 0

    def on_motors(self, message):
        self.wanted, self.wanted_at = (message.linear.x, message.angular.z), self.t

    def circles(self):
        return [] if self.person is None else [(*self.person, 0.2)]

    def laser(self, publisher, first, last, count, reach, noise, offset=0.0, blind=False):
        message = LaserScan()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = "base_link"
        message.angle_min, message.angle_increment = float(first), float((last - first) / (count - 1))
        message.angle_max, message.range_min, message.range_max = float(last), 0.05, float(reach)
        angles = first + np.arange(count) * message.angle_increment + self.yaw
        origin = self.x + offset * math.cos(self.yaw), self.y + offset * math.sin(self.yaw)
        ranges = rays(origin, angles, self.scene["walls"], self.circles(), reach) + self.rng.normal(0, noise, count)
        message.ranges = np.full(count, np.inf).tolist() if blind else ranges.tolist()
        publisher.publish(message)

    def step(self):
        if self.guarded and self.ready_at is None:            # wait until the guard is running
            if self.count_publishers("cmd_vel_safe") == 0 or self.count_subscribers("scan") == 0:
                return
        self.ready_at = self.ready_at or time.monotonic()
        self.n += 1
        self.t += STEP
        fault = self.scene.get("fault") if self.t >= FAULT_AT or self.scene.get("fault") == "blind" else None

        wanted = self.wanted if self.t - self.wanted_at < 0.5 else (0.0, 0.0)   # motors stop without commands
        self.speed += min(max(wanted[0] - self.speed, -MOTOR_LIMIT * STEP), MOTOR_LIMIT * STEP)
        self.turn = wanted[1]
        if self.impact is None:
            self.yaw += self.turn * STEP
            self.x += self.speed * math.cos(self.yaw) * STEP
            self.y += self.speed * math.sin(self.yaw) * STEP
        self.move_person()
        space = free_space(self.x, self.y, self.scene["walls"], self.circles())
        self.closest = min(self.closest, space)
        if space <= 0 and self.impact is None:
            self.impact = self.speed
        if self.n % 5 == 0:
            person = self.person or (None, None)
            self.trace.append([v if v is None else round(v, 3)
                               for v in (self.t, self.x, self.y, self.speed, min(space, 99.0), *person)])

        odometry = Odometry()
        odometry.header.stamp = self.get_clock().now().to_msg()
        odometry.twist.twist.linear.x = self.speed + float(self.rng.normal(0, 0.004))
        odometry.twist.twist.angular.z = self.turn
        self.odom.publish(odometry)
        if self.n % 4 == 0 and fault != "silent":             # 12.5 Hz
            self.laser(self.scan, -math.pi, math.pi, 360, 10.0, 0.01, blind=fault == "blind")
        if self.n % 4 == 2 and fault != "no_camera":
            self.laser(self.depth, -0.6, 0.6, 120, 4.0, 0.02, offset=0.2)
        command = Twist()
        command.linear.x, command.angular.z = self.scene["command"]
        self.command.publish(command)

        if self.t >= self.scene["seconds"] or (self.impact is not None and not self.guarded):
            self.finish()

    def move_person(self):
        person = self.scene.get("person")
        if not person or self.x < person["at"] and self.person_since is None:
            return
        self.person_since = self.person_since if self.person_since is not None else self.t
        after, (stop_y, wait) = self.t - self.person_since, person["wait"]
        start, speed = person["start"], person["speed"]
        reach = (stop_y - start[1]) / speed[1]                # walks to the middle, waits, walks on
        moving = after if after < reach else max(reach, after - wait)
        self.person = start[0] + speed[0] * moving, start[1] + speed[1] * moving

    def finish(self):
        result = dict(scenario=self.name, text=self.scene["text"], guarded=self.guarded, expect=self.scene["expect"],
                      crash=self.impact is not None, impact_speed=self.impact, closest_m=self.closest,
                      final_speed=self.speed, driven_m=float(sum(row[3] * 5 * STEP for row in self.trace)),
                      real_time_factor=self.t / (time.monotonic() - self.ready_at), states=self.states, trace=self.trace, walls=self.scene["walls"], command=self.scene["command"])
        if self.result_file:
            with open(self.result_file, "w", encoding="utf-8") as file:
                json.dump(result, file)
        self.get_logger().info(f"{self.name}: closest {self.closest:.2f} m, crash: {result['crash']}")
        raise SystemExit(0)


def main():
    rclpy.init(args=sys.argv)
    try:
        rclpy.spin(RobotSim())
    except SystemExit:
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
