# Repository Guidelines

## Project Structure

This ROS 2 workspace has six tracked packages under `src/`.

- `sensor_pub` publishes IMU and DVL data from MOOS or CSV and simulates sonar.
- `sonar_pub` contains the C++ hardware driver in `src/`, headers in `include/`, and the sonar SDK in `lib/`.
- `sonar_process` converts sonar pings into images.
- `auv_state_estimation` handles sensor conversion, EKF configuration, and trajectory visualization.
- `auv_interfaces/msg/AUVDepth.msg` and `sonar_interfaces/msg/Ping.msg` define custom messages.

Keep Python nodes in `src/<package>/<package>/`, launch files in `launch/`, and YAML parameters in `config/`. Keep generated `build/`, `install/`, `log/`, and recorded `bag_files/` out of Git.

## Build and Run

Run these commands from the workspace root in Bash.

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

The build links editable files where possible. Source the workspace overlay in each new terminal. Rebuild after changing messages, entry points, or installed assets.

Replay the bundled sensor data without hardware. Pass the path explicitly because the default assumes a specific checkout location.

```bash
ros2 run sensor_pub csv_sensor_pub --ros-args -p csv_path:="$PWD/src/sensor_pub/data/example.csv"
```

In another sourced terminal, run `ros2 topic echo /imu/data_raw --once` during playback to inspect one IMU message.

## Coding Style

Use four spaces for Python and C++ indentation. Follow `snake_case` for Python modules and functions, `PascalCase` for classes, and `*.launch.py` for launch files. Register Python executables in `setup.py` under `console_scripts`.

## Testing

Run `colcon test` followed by `colcon test-result --verbose` to review failures. Use `colcon test --packages-select sensor_pub` for a focused run.

Python packages use pytest with ament Flake8 and PEP 257 checks. CMake packages use `ament_lint_auto`. No coverage threshold is configured. Add regression tests in `test/test_<behavior>.py`, especially for unit conversions, coordinate frames, and timestamps.

## Commits and Pull Requests

Recent commits use short Chinese or English summaries. Describe one change per commit, such as `Correct DVL velocity axes`.

In pull requests, identify affected packages, link relevant issues, and list verification commands and results. Flag changes to topics, message fields, units, or frames. Include before-and-after screenshots for visualization changes.
