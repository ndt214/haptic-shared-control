# Experiment scripts

`run_trial.py` runs one trial: it sets the mode, moves the robot back to the start, sends the goal to Nav2 and logs at 20 Hz until the goal is reached or 120 s pass. `analyze.py` reads all trials and writes a summary table and plots to `~/haptic_results/report/`.

```bash
python3 run_trial.py --mode manual --participant P1 --trial 1
python3 run_trial.py --mode auto   --participant P1 --trial 1
python3 run_trial.py --mode shared --participant P1 --trial 1
python3 analyze.py --only-success
```

Options: `--goal X Y`, `--start X Y YAW`, `--timeout S`. `setup.sh` adds the Gazebo plugin used to reset the robot between trials.

| Metric | Definition |
| --- | --- |
| Time | from sending the goal until the robot reaches it (Nav2 success in auto/shared, within 25 cm in manual) |
| Path length | integrated from `/odom` |
| Closest distance | from the robot body outline to the nearest LiDAR point |
| Collisions | number of times the distance drops below 2 cm |
| Time near obstacle | share of time with distance < 15 cm |
| Mean α | mean of `/shared/alpha` (0 = robot, 1 = operator) |
| Interventions | α above 0.6 for at least 0.3 s |
| Operator time | total time with α > 0.5 |
| Command jerk | mean \|dv/dt\| of the velocity command |
