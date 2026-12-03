# Project Abyss

[English](README.en.md)

六推进器水下机器人的 ROS 2 工作空间，支持手柄操控、定深控制、Gazebo 仿真和实时遥测。

代码与测试记录来自 2026 年水下机器人课程项目。

## 水池实测

[![水池中的 Abyss 水下机器人](docs/media/pool-test.webp)](docs/media/pool-motion.mp4)

[观看水池运动视频（8 秒，MP4）](docs/media/pool-motion.mp4)

## 功能

| 模块 | 已有实现 |
| --- | --- |
| 硬件通信 | UDP 遥测与 PWM 指令；IMU、深度、状态、机械爪和辅助通道 |
| 操作输入 | 手柄操控、水平推进器直控 PWM、目标深度及电机保持功能 |
| 定深控制 | 单环与串级 PID、浮力前馈、带限幅的推力分配 |
| 状态反馈 | 实机 Madgwick 姿态；深度测量、滤波垂向速度及 IMU 辅助深度预测 |
| 仿真 | Gazebo Classic 模型、水动力插件接入、传感器桥接和推进器力指令 |
| 调试工具 | Foxglove 布局、自定义参数面板、独立 PWM 链路测试工具 |

默认配置采用串级定深控制，由四个垂直推进器均分深度方向的力；实机的两个水平推进器接收手柄直接发出的 PWM。分配器支持其他混控方式，但默认的 surge、yaw、roll、pitch 系数均为零。控制器启用了 pitch 项，由于分配系数为零，这一项不会传到推进器。

状态反馈限于深度和姿态，节点将 `x`、`y`、`vx`、`vy` 固定为零。仓库不包含完整位置 EKF、自主导航和视觉模块。

## 软件包与接口

| 层级 | 源码 | 职责 |
| --- | --- | --- |
| 硬件与仿真 | [`abyss_base`](src/abyss_base) | UDP、仿真遥测、Gazebo 推力转换 |
| 状态反馈 | [`abyss_filter`](src/abyss_filter) | 深度/姿态状态与 TF 发布 |
| 控制 | [`abyss_control`](src/abyss_control) | 手柄、PID、手写推力分配 |
| 机器人模型 | [`abyss_description`](src/abyss_description) | URDF、网格、场景及仿真启动 |
| 系统集成 | [`abyss_bringup`](src/abyss_bringup) | 系统启动、配置及 Foxglove 工具 |
| 链路检查 | [`abyss_thruster_test`](src/abyss_thruster_test) | PWM 配置、报文生成及 dry-run 检查 |

传感器数据进入状态节点和控制器，分配器再将控制器输出转换成实机或仿真器的推进器指令。实机水平 PWM 使用独立的手柄指令路径。

| ROS 话题 | 用途 |
| --- | --- |
| `/abyss/sensor/imu`、`/abyss/sensor/depth` | 姿态与深度输入 |
| `/abyss/state/odom` | 控制器使用的状态 |
| `/abyss/cmd/pose` | 目标深度 |
| `/abyss/control/wrench` | 控制器力/力矩输出 |
| `/abyss/control/thrust` | 带名称的推进器指令 |
| `/abyss/cmd/horizontal_pwm` | 实机水平推进器直控 |

## PWM 指令预览

安装 Python 3 和 PyYAML 后，可以在仓库根目录预览 PWM 指令，无需 ROS 或连接机器人：

```bash
python3 src/abyss_thruster_test/abyss_thruster_test/thruster_link_tester.py \
  --config src/abyss_thruster_test/config/pwm_sequence.yaml \
  --dry-run
```

`--dry-run` 只打印指令，不创建 UDP socket。检查随附 YAML 时请保留该参数：文件中有非中位 PWM，且 arm 提示已关闭。实机测试前需按连接的机器人核对配置。

## 构建与运行

### 依赖

构建需要 Python 3、ROS 2、`colcon`、标准 ROS 消息、`tf2_ros` 和 ROS 启动组件。运行时还使用 `joy`、`robot_state_publisher` 和 `imu_filter_madgwick`。需要连接 Foxglove 时，另行安装 `foxglove_bridge`。

仿真启动文件使用 Gazebo Classic 11 路径，需要 `gazebo_ros` 和 `libuuv_underwater_object_ros_plugin.so`。经过验证的操作系统/ROS 版本及完整依赖安装步骤仍待补充。

`src/Plankton` 和 `src/thruster_manager` 是 Git 链接，仓库中缺少 `.gitmodules`。恢复来源 URL 后，才能在新克隆中获取这些依赖。运行完整仿真前，需要准备这些源码和水动力插件。系统启动文件使用 `manual_thruster_allocator`，没有启动 `thruster_manager`。

### 构建

准备好 ROS 2 环境和上述依赖后：

```bash
git clone https://github.com/Exusiai-R/ProjectAbyss.git
cd ProjectAbyss
# 先 source 本机已安装的 ROS 2 环境。
colcon build --symlink-install --packages-select \
  abyss_base abyss_bringup abyss_control abyss_description \
  abyss_filter abyss_thruster_test
source install/setup.bash
```

命令构建六个项目包。外部运行时插件需单独安装。

### 仿真

```bash
ros2 launch abyss_bringup core_system.launch.py sim:=true
```

已安装 Foxglove 相关组件时：

```bash
ros2 launch abyss_bringup core_system.launch.py sim:=true foxglove:=true
```

启动文件运行 `gzserver`，不会打开 Gazebo 图形界面。桥接节点将仿真传感器消息接入控制器的话题。仓库未提供仿真与实机的性能对比结果。

### 实机

```bash
ros2 launch abyss_bringup core_system.launch.py sim:=false
```

实机运行需要兼容的下位机固件和 UDP 遥测。驱动监听端口 `8888`，从收到的数据包识别机器人端点，启动时启用电机保持。解除保持前，先核对车辆的通道顺序、电机方向、中位 PWM 和控制参数。

| 启动参数 | 默认值 | 含义 |
| --- | --- | --- |
| `sim` | `false` | 使用 Gazebo，替代实机 UDP 路径 |
| `foxglove` | `false` | 启动 `foxglove_bridge` |
| `use_magnetometer` | `false` | 实机 Madgwick 融合加入磁力计 |
| `control_config` | 安装目录中的 `basic_depth_control.yaml` | 控制与部分节点参数 |

仿真时显式设置 `sim:=true`，控制参数在 [`basic_depth_control.yaml`](src/abyss_bringup/config/basic_depth_control.yaml) 中修改。仿真桥节点的启动文件只传入 `use_sim_time`，不会加载 YAML 中该节点的参数。

## 测试

[PWM 测试](src/abyss_thruster_test/test/test_thruster_link_tester.py) 包含六项检查：报文顺序、输入规范化、YAML 解析、PWM 范围、中位指令和 dry-run 行为。安装 `pytest` 和 PyYAML 后，在仓库根目录运行：

```bash
PYTHONPATH=src/abyss_thruster_test \
python3 -m pytest -q \
  -c src/abyss_thruster_test/pytest.ini \
  src/abyss_thruster_test/test/test_thruster_link_tester.py
```

[推进器测试记录](thruster_test_results) 保存了调试时的人工观察。[方向检查报告](thruster_test_results/thruster_test_summary_20260601_230636.md)和对应的 [CSV](thruster_test_results/thruster_test_20260601_230636.csv) 各记录了每个电机两次观察，提示 m3、m6 可能反转。硬件变更后需重新检查方向。

这些记录检查电机方向，自动化测试检查协议和配置行为。上述记录没有测量定深精度或阶跃响应。

## 可视化与参数调节

将 [`src/abyss_bringup/foxglove`](src/abyss_bringup/foxglove) 中的布局导入 Foxglove。[Abyss Parameter Tuner](src/abyss_bringup/foxglove/extensions/abyss_parameter_tuner/README.md) 可通过滑块调节控制器、手柄和通信参数。节点可拒绝不合法的参数更新。

在兼容的 Node.js/npm 环境构建可选扩展：

```bash
cd src/abyss_bringup/foxglove/extensions/abyss_parameter_tuner
npm ci
npm run build
npm run package
```

## 依赖与许可

`abyss_*` 软件包使用 ROS 2、Gazebo ROS 插件、Madgwick 滤波和 Foxglove。外部源码的准备方式见依赖一节。

仓库没有顶层许可证文件。复用或再分发前，请核对各软件包的声明及第三方条款。Foxglove 扩展声明为 `UNLICENSED`。

