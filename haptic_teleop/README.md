# haptic_teleop

Teleoperation node and simulation for a mecanum robot in Gazebo (ROS2 Foxy). The robot body is moved with the `planar_move` plugin, so wheel slip is not simulated.

Launch files:

- `car_sim.launch.py`: Gazebo world and robot only (`teleop:=false` to drive it with `teleop_twist_keyboard`).
- `falcon_car.launch.py`: Falcon driver, Gazebo, robot with LiDAR and teleoperation with virtual walls, no Nav2.
- `shared_nav.launch.py`: Falcon + Nav2 + RViz with the three modes (`mode:=manual|auto|shared`).

Handle mapping (Falcon axes): push/pull → forward/back, left/right → sideways, up/down → rotate.

Tuning is in `config/params.yaml` or with `ros2 param set /haptic_teleop ...`: `*_sign` and `*_axis` to fix direction or axis, `deadzone` if the robot drifts at rest, `k_spring` / `b_damp` if the handle vibrates, `*_max` / `*_scale` for speed. `tools/make_map.py` builds the Nav2 map from the boxes in the `.world` file, skipping models named `unmapped_*`.
