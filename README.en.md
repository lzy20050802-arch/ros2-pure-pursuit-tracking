# Differential-drive path tracking with Pure Pursuit

[中文](README.md) · [Test data](results/test.csv) · [Calibration](results/calibration.csv)

A C++17 controller tracks straight, semicircular and sinusoidal paths in Gazebo Harmonic. The ROS 2 Jazzy node receives wheel odometry, publishes velocity commands and cross-checks the local target with tf2. Ground truth is reserved for evaluation.

![Gazebo trajectory replay](results/preview.gif)

For an offline viewer, download the repository, extract it and open `demo/index.html`. The Chinese UI includes all 108 trials. The animation and viewer use logged poses. Evaluation uses the full 30 Hz traces.

## Findings

A sweep over five fixed distances on a separate 45-run calibration set selected 0.20 m. The evaluation crosses three paths, four speed profiles and three starting offsets. Each controller ran once per condition. The table averages per-run metrics over all 36 conditions, including missed goals.

| Lookahead | Cross-track RMSE (mm) | Mean peak (mm) | Time (s) | Angular TV (rad/s) | Final position within 50 mm |
|---|---:|---:|---:|---:|---:|
| Fixed | 20.78 | 100.27 | 17.62 | 3.45 | 36/36 |
| Speed | 23.47 | 100.88 | 17.59 | 1.70 | 36/36 |
| Speed + curvature | 22.23 | 100.58 | 17.61 | 2.37 | 33/36 |

Speed-dependent lookahead reduced the mean total variation of angular commands by 50.7% relative to the fixed baseline, with a 2.69 mm increase in mean RMSE. Three combined-controller runs exceeded the final position tolerance despite reaching the wheel odometry stop condition. All three were semicircles starting 0.20 m off the path. In trial 054 the final drift was 28.23 mm and the true distance to the goal was 63.64 mm.

![Calibration and test results](results/comparison.png)

## Reproduce

With the ROS 2 Jazzy apt repository configured on Ubuntu 24.04, install the [listed dependencies](docs/reproduce.md). Place this repository in `~/drive_ws/src/drive_lab`.

```bash
cd ~/drive_ws
source /opt/ros/jazzy/setup.bash
MAKEFLAGS=-j2 colcon build --packages-select drive_lab
source install/setup.bash
ctest --test-dir build/drive_lab --output-on-failure
export ROS_DOMAIN_ID=37 GZ_PARTITION=drive_demo
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST GZ_IP=127.0.0.1
ros2 launch drive_lab track.launch.py bag:=demo_bag output:=sine.csv
ROS_DOMAIN_ID=58 python3 src/drive_lab/scripts/check_replay.py demo_bag
python3 src/drive_lab/scripts/benchmark.py --jobs 2
```

Add `rviz:=true` on a graphical desktop. For a headless reproduction of trial 054, run `ros2 launch drive_lab track.launch.py shape:=arc offset:=0.2 speed:=0.5 method:=combined paced:=false`.

Batch trials call the same C++ controller directly inside Gazebo. Four additional end-to-end runs used the ROS bridge and an external node. Replaying only odometry from the default bag reproduced all 553 recorded commands. The simulation advances in lockstep and uses ideal joint velocity actuation and spherical wheel contact proxies. Results describe this simulation only.

### Inspect the supplied data without ROS

From the repository root with Python 3.10–3.13 in a virtual environment, run the following.

```bash
python -m pip install -r requirements.txt
tar -xzf results/runs.tar.gz
python scripts/report.py runs
python -m unittest discover -s tests
cmake -S . -B build-core -DCORE_ONLY=ON
cmake --build build-core
ctest --test-dir build-core --output-on-failure
```

The analysis recomputes point-to-segment distances from the world poses. It scores samples through the first stop, then checks final position after a 0.4 s settling interval. The checked-in [SQLite3 bag](results/ros_sample.tar.gz) contains the default ROS run. Extract it and pass the extracted `bag` directory to `check_replay.py` in a sourced ROS workspace.
