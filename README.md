# Haptic shared control with a Novint Falcon

A Novint Falcon drives a mecanum robot in Gazebo, and the operator can share control with Nav2. When Nav2 drives, the handle is pulled along the robot's motion so the operator can feel where it is going; pushing the handle away from that path takes control back. Near obstacles, virtual walls on the Falcon push the hand away.

![demo](media/demo.gif)

## Modes

- `manual`: only the operator drives, with haptic virtual walls.
- `auto`: only Nav2 drives.
- `shared`: both. The blend factor α (0 = robot, 1 = operator) rises when the operator moves the handle away from the guidance point and falls back when they let go.

## Experiment

Task: drive from (0, 0) to (2.5, −2.0). A box that is not in the Nav2 map stands in the way, so the robot only sees it with the LiDAR. 5 trials per mode, compared with a Mann–Whitney U test.

| | Manual | Auto | Shared |
| --- | --- | --- | --- |
| Closest distance to obstacle | 15.4 cm | 15.2 cm | 24.0 ± 3.7 cm |
| Completion time | 15–18 s | 15–18 s | 15–18 s |
| Path length | 4.57 m | 3.66 m | 4.01 m |
| Near collisions | 0/5 | 2/5 | 0/5 |

Shared control kept the most distance from the obstacle (p = 0.016 vs manual) without being slower. Nav2 alone took the shortest path but cut the corner around the unmapped box twice, at the same spot both times.

Limitations: I was the only participant, there is one scenario, and everything is in simulation.

![trajectories](media/results/fig_trajectories.png)

More plots and the per-trial numbers are in `media/results/`.

## Packages

```
falcon_ros2/     C++ driver on libnifalcon: 1 kHz IO thread, pose/force topics, virtual walls and spring at 1 kHz
haptic_teleop/   teleop node (modes, α blending, guidance force), Gazebo world, Nav2 config, launch files
experiment/      run_trial.py (one trial, logs at 20 Hz), analyze.py (tables and plots)
```

## Running it

ROS2 Foxy, Ubuntu 20.04, libnifalcon installed.

```bash
cd ~/haptic_ws/src && git clone https://github.com/ndt214/haptic-shared-control.git
cd ~/haptic_ws && colcon build --symlink-install
source install/setup.bash

ros2 launch haptic_teleop shared_nav.launch.py                # mode:=manual | auto | shared
```

Run the experiment in a second terminal:

```bash
python3 experiment/run_trial.py --mode shared --participant P1 --trial 1
python3 experiment/analyze.py --only-success
```

If nodes fail with `failed to create domain`, use the default middleware: `export RMW_IMPLEMENTATION=rmw_fastrtps_cpp`.

Nguyen Duc Thinh
