# The robot version (ROS 2)

The same C controller protects a small mobile robot. The node sits between the navigation and the motors:

```
navigation -- cmd_vel --> [ brake_guard ] -- cmd_vel_safe --> motors
                               ^
          scan, depth_scan, odom
```

| Car | Robot | Topic |
|---|---|---|
| Radar | Laser scanner | `scan` (sensor_msgs/LaserScan) |
| Camera | Depth camera as a flat scan | `depth_scan` (sensor_msgs/LaserScan) |
| Vehicle signals | Wheel odometry | `odom` (nav_msgs/Odometry) |
| Brake request | Safe speed command | `cmd_vel_safe` (geometry_msgs/Twist) |

The reason for each change is on `/diagnostics` and `/brake_guard/state`, for example "sensor fault (main scanner blind)".

## Build and run (Ubuntu with ROS 2 Jazzy)
```
cd ros2
colcon build && source install/setup.bash
ros2 launch brake_guard_ros guard.launch.py
colcon test && colcon test-result --verbose
python run_scenarios.py          # all situations with the simulated robot, 2 minutes
```
Set the size of your robot and the places of its sensors in `brake_guard_ros/config/robot.yaml`.

## What is different from the car
- **No driver.** If a sensor is missing, the car function switches off and the driver goes on. A robot has no driver, so it stops.
- **It waits after a stop** until the way is free for 1 s. In a car, the driver decides that.
- **A warning makes the robot slower**, because nobody can hear it.
- **The path is a curve.** It follows from the speed command, so a wall beside a curve is no obstacle.

## Limits
- Tested with a simple simulated robot only, not with a real one and not in Gazebo.
- Driving backwards and turning on the spot are not protected.
- A person who steps in from the side is only seen inside the path. At 0.3 m and 1 m/s the robot still hits, but slower.
- A laser scanner sees one height only. Table tops and stairs need the depth camera.
- This is not a certified safety function (ISO 13849, ISO 3691-4). Real robots also need a safety scanner and an emergency stop button.
