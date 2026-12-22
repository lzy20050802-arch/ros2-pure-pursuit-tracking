# 复现实验

## 只看数据和回放

解压整个仓库后，直接打开 `demo/index.html`。页面读取同目录树下的 `results/traces.js`，播放帧率为 10 Hz，坐标显示有取整。末帧比表格用时晚约 0.4 s，包含停车观察时间。表格指标用完整 30 Hz 记录计算。

在仓库根目录可独立复核原始数据。使用 Python 3.10–3.13，以下为 Bash 命令，Windows 创建环境后可直接用 `.venv/Scripts/python.exe` 代替 `python`。

```bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
tar -xzf results/runs.tar.gz
python -m unittest discover -s tests
python scripts/report.py runs --dest report
python scripts/preview.py runs --output report/preview.gif
deactivate
```

`report.py` 用 NumPy 从真值坐标重算每帧到 800 条线段的最短距离、终点距离，再核对试验矩阵和汇总 CSV。预期输出 `calibration 45 runs verified` 和 `test 108 runs verified`。要在自己的数据上使用网页，在仓库副本中将新生成的 `report/traces.js` 复制到 `results/`。

只测 C++ 控制核心需要 CMake 3.16+ 和 C++17 编译器。在仓库根目录运行以下命令。

```bash
cmake -S . -B build-core -DCORE_ONLY=ON
cmake --build build-core --config Release
ctest --test-dir build-core -C Release --output-on-failure
```

## Ubuntu 上编译完整仿真

在已配置 ROS 2 Jazzy 软件源的 Ubuntu 24.04 上，安装以下依赖。验证环境为 Ubuntu 24.04.5 x86_64、4 vCPU、4 GiB 内存、gz-sim8、ros_gz_bridge 1.0.25。控制节点使用系统 Python 环境启动。建议单独开一个 Bash 终端，退出其他虚拟环境。

```bash
sudo apt update
sudo apt install build-essential cmake python3-colcon-common-extensions python3-venv \
  ros-jazzy-ros-base ros-jazzy-ros-gz-sim ros-jazzy-ros-gz-bridge \
  ros-jazzy-rviz2 ros-jazzy-tf2-ros ros-jazzy-nav-msgs \
  ros-jazzy-rosbag2-storage-sqlite3 ros-jazzy-gz-sim-vendor \
  ros-jazzy-gz-transport-vendor ros-jazzy-gz-msgs-vendor ros-jazzy-gz-tools-vendor
```

从**解压后的仓库根目录**执行下列命令。首次复制使用新工作空间，目录结构应为 `~/drive_ws/src/drive_lab/package.xml`。已在工作空间内时，从 `cd ~/drive_ws` 开始。

```bash
mkdir -p ~/drive_ws/src/drive_lab
cp -a . ~/drive_ws/src/drive_lab/
cd ~/drive_ws
source /opt/ros/jazzy/setup.bash
MAKEFLAGS=-j2 colcon build --packages-select drive_lab
source install/setup.bash
ctest --test-dir build/drive_lab --output-on-failure
export ROS_DOMAIN_ID=37 GZ_PARTITION=drive_demo
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST GZ_IP=127.0.0.1
```

后续示例均从 **工作空间根目录** 运行。每个新终端需要重新执行 `source install/setup.bash` 和两行 `export`。将仿真放在独立通信域中，避免其他节点向 `/cmd_vel` 发送指令。

### 1. ROS 2 闭环

```bash
ros2 launch drive_lab track.launch.py bag:=demo_bag output:=sine.csv
ros2 launch drive_lab track.launch.py shape:=line method:=fixed speed:=0.3 offset:=0.0 output:=line.csv paced:=false
ros2 launch drive_lab track.launch.py shape:=arc method:=speed speed:=0.5 offset:=0.2 output:=arc.csv paced:=false
ros2 launch drive_lab track.launch.py shape:=arc method:=combined speed:=0.5 offset:=0.2 output:=case054.csv paced:=false
```

默认 S 形工况预期出现 `samples=553 arrived=1`，且 `max_cmd_delta` 小于 1e-6。该值表示 ROS 指令和同输入下 C++ 核心指令的最大分量差。进程返回 0 表示按里程计完成并通过指令检查，真值验收见 CSV 最后一行的 `goal_error`。返回 2 表示模型、通信或指令检查失败，3 表示超时。查看 launch 日志中 `gz_trial` 的实际退出状态。

| 参数 | 可用值及默认行为 |
|---|---|
| shape | `line`、`arc`、`sine`，默认 sine |
| method | `fixed`、`speed`、`combined`，默认 combined |
| lookahead | 固定策略使用，默认 0.20 m |
| speed / profile | 巡航目标或变速上限，默认 0.5 m/s、constant。变速示例 `speed:=0.8 profile:=variable` |
| offset | 起点相对路径的横向偏移，默认 0.10 m |
| paced | 默认 true，限制回放速度。false 按计算能力推进仿真 |
| rviz | 默认 false，有桌面时加 `rviz:=true`。坐标系 odom，橙色参考、绿色里程计轨迹、红色前视点 |
| bag / output | bag 留空时不录制，需要新目录。CSV 默认 trial.csv，同名文件会覆盖 |

### 2. 录包和重放

```bash
ros2 bag info demo_bag
ROS_DOMAIN_ID=58 python3 src/drive_lab/scripts/check_replay.py demo_bag
```

也可直接验证仓库的默认样例。

```bash
mkdir -p sample
tar -xzf src/drive_lab/results/ros_sample.tar.gz -C sample
ROS_DOMAIN_ID=58 python3 src/drive_lab/scripts/check_replay.py sample/bag
```

脚本读取 SQLite3 格式的原始 `/cmd_vel`，启动默认参数的全新节点，仅播放 `/odom`，逐条比较新输出。只适用于默认 S 形参数、单个 db3 文件。录包时间是接收消息的墙钟时间，CSV 使用相对仿真时间。两者时长可能不同。若主机繁忙导致回放丢帧，可加 `--rate 0.7`。额外的 ROS 节点、暂停超过 2 s 或消息丢失都会影响检查。

### 3. 批量实验

```bash
python3 src/drive_lab/scripts/benchmark.py --jobs 2 --out runs
python3 src/drive_lab/scripts/contact_case.py
```

第一条命令顺序完成两阶段实验。`--split calibration` 只标定，`--split test` 从同一输出目录的标定表选择基线。每个子进程使用独立的 Gazebo 分区和完整的轮地物理仿真。第二条命令单独复测圆柱碰撞体，输出 `runs/cylinder.csv`，不参加策略排名。将 `runs` 传给上文的 `report.py` 即可重算。不同物理引擎版本、浮点环境和接触求解会影响读数，应同时核对终点通过率和误差分布。

### 故障定位

- 收不到命令时，检查 `source install/setup.bash`、`ROS_DOMAIN_ID` 与 `GZ_PARTITION`。确认没有另一组仿真在同一域运行。首次发现最多重试约 20 s。
- 运行中可以在同环境的第二个终端执行 `ros2 topic list`、`ros2 topic echo /odom --once` 或 `ros2 run tf2_ros tf2_echo odom base_link`。加速模式下墙钟消息速率会高于或低于 30 Hz。
- 无显示器时保留默认 `rviz:=false`。仿真结束后 launch 会退出，各个节点随之关闭。
