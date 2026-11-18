# Repository instructions

- Keep the "关键参数" table in `README.md` synchronized whenever navigation or parking settings change in `ws/src/robot_navigation/config/nav2.yaml`, `ws/src/robot_navigation/config/parking_planner.yaml`, `ws/src/robot_navigation/config/mppi.yaml`, `ws/src/robot_navigation/launch/navigation.launch.py`, or the speed and turning limits in the navigation guard.
- If a setting varies by mode, state the default and the launch option that changes it. Verify the README values against the effective configuration before finishing the change.
- Use shared forward/reverse tuning by default. Introduce different values only when the actual algorithm or task requirements justify the difference; do not infer braking limits from the sign of velocity.
