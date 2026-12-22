# 差速移动机器人路径跟踪与误差分析

[English](README.en.md) · [复现实验](docs/reproduce.md) · [控制原理与失败分析](docs/methods.md) · [108 次测试明细](results/test.csv)

**C++17 · ROS 2 Jazzy · Gazebo Harmonic · Python**

前视距离随车速变长，转向指令会更平缓，但横向误差会怎样变化？这个项目用同一个差速底盘、同一套速度约束和三种 Pure Pursuit 前视策略做了对照。控制器只接收轮式里程计，评估使用 Gazebo 中的车体真值。

![S 形路径跟踪，橙点为前视点，右侧为横向误差](results/preview.gif)

**直接看效果**　下载并解压整个仓库，双击 [demo/index.html](demo/index.html)。无需联网或安装 ROS。上图来自测试 087。点击网页右上角的「查看圆弧超差案例」，可对比同一条件下三种策略的停车误差。GitHub 文件预览只展示源代码。

## 结果

先在 45 次标定中从五个距离中选出固定基线 0.20 m，再改变参考路径尺寸与初始偏移做 36 个配对工况。每个策略运行 36 次，表中是各次指标的算术平均值，包含未通过终点验收的样本。

| 前视策略 | 横向 RMSE (mm) | 单次最大偏差的均值 (mm) | 走过 1 m 后 RMSE (mm) | 用时 (s) | 角速度 TV (rad/s) | 终点通过 |
|---|---:|---:|---:|---:|---:|---:|
| 固定 0.20 m | **20.78** | 100.27 | 2.43 | 17.62 | 3.45 | 36/36 |
| 随速度变化 | 23.47 | 100.88 | 3.91 | 17.59 | **1.70** | 36/36 |
| 随速度和曲率变化 | 22.23 | 100.58 | 3.32 | 17.61 | 2.37 | 33/36 |

- 在本组测试中，固定前视的平均 RMSE 最低。速度自适应相对固定策略将角速度指令总变化量降低 **50.7%**，同时平均 RMSE 增加 **2.69 mm**。TV 只反映指令变化，不能据此推断电机能耗。
- 起始偏移包含在误差里，导致最大偏差主要由起点决定。剔除里程计路径进度不足 1 m 的样本后，三种策略的误差都明显降低。
- 所有测试均触发了里程计停车条件，其中 3 次车体真值距目标超过 50 mm。三次均为曲率参与调节、初始偏移 0.20 m 的圆弧工况。[查看案例 054](docs/methods.md#案例-054)

![标定热图及测试集对比](results/comparison.png)

## 如何运行

完整环境采用 Ubuntu 24.04、ROS 2 Jazzy 和 Gazebo Harmonic。已安装依赖时，在含 `src/drive_lab` 的工作空间根目录运行以下命令。首次安装见[复现说明](docs/reproduce.md)。

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-select drive_lab
source install/setup.bash
export ROS_DOMAIN_ID=37 GZ_PARTITION=drive_demo ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 launch drive_lab track.launch.py shape:=sine speed:=0.5 offset:=0.1 method:=combined rviz:=true
```

无图形界面时去掉 `rviz:=true`。默认输出 `trial.csv`。查看离线数据、跑控制核心测试和生成报告均无需 ROS。

## 系统结构

```text
 wheel joints ──> encoder odometry ──> /odom ──> path_tracker (C++ / tf2)
      ^                                             │
      └── wheel speed conversion <──── /cmd_vel <────┘
 Gazebo world pose ──> ground truth ──> CSV ──> Python analysis
```

- [控制核心](include/drive_lab/pursuit.hpp)负责路径生成、线段投影、前视圆求交、车体系转向、限速和停车。
- [Gazebo 仿真](src/gz_trial.cpp)在每 10 个物理步后更新一次轮式里程计。批量实验直接调用 C++ 核心，ROS 模式通过 [bridge](config/bridge.yaml) 等待[独立节点](src/tracker.cpp)返回命令。
- [标定和测试](scripts/benchmark.py)与[独立几何复核](scripts/report.py)共用计分口径。[原始轨迹](results/runs.tar.gz)和 [rosbag2 样例](results/ros_sample.tar.gz)随仓库提供。

![不同形状下的参考轨迹、实际轨迹与前四秒误差](results/tracking.png)

## 验证范围

在 Ubuntu 虚拟机中运行了 81 个运动学闭环用例、45 次 Gazebo 标定和 108 次 Gazebo 测试。另选 4 次通过 ROS 2 节点、桥接和 Gazebo 完成端到端检查，覆盖三类路径及一个超差工况。默认 S 形录包只回放 `/odom` 时，新节点输出的 553 条指令与记录逐条一致。RViz2 在虚拟显示器中启动验证。

这是平地仿真项目，车轮采用球面碰撞近似与理想关节速度接口。没有真实底盘、外部定位、随机传感器噪声或障碍物。锁步运行用于保证输入输出可核对，不能据此推出硬件实时性。
