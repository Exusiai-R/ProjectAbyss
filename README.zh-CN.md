# Project Abyss

面向六推进器水下机器人的 ROS 2 控制与系统集成工程，来自**湖南大学 2026 年课程项目**。

项目将水平手动操控、定深闭环、水下仿真和实时遥测接入同一工作空间。本仓库由张冉维护，包含 ROS 2 软件与工程测试记录。

[English](README.md)

## 当前实现

| 模块 | 已有实现 |
| --- | --- |
| 硬件通信 | UDP 遥测与 PWM 指令；IMU、深度、状态、机械爪和辅助通道 |
| 操作输入 | 手柄操控、水平推进器直控 PWM、目标深度及电机保持功能 |
| 定深控制 | 单环与串级 PID、浮力前馈、带限幅的推力分配 |
| 状态反馈 | 实机 Madgwick 姿态；深度测量、滤波垂向速度及 IMU 辅助深度预测 |
| 仿真 | Gazebo Classic 模型、水动力插件接入、传感器桥接和推进器力指令 |
| 调试工具 | Foxglove 布局、自定义参数面板、独立 PWM 链路测试工具 |

随仓库提供的配置选择**串级定深控制**。四个垂直推进器均分深度方向的力，实机的两个水平推进器通过手柄直接接收 PWM。分配器虽有其他混控选项，但当前 surge、yaw、roll、pitch 分配系数均为零。配置启用了控制器的 pitch 项，其分配系数仍为零。

状态节点输出深度和姿态，`x`、`y`、`vx`、`vy` 固定为零。当前快照没有实现完整位置 EKF 定位或自主导航，也不包含视觉算法模块。

## 系统组织

| 层级 | 源码 | 职责 |
| --- | --- | --- |
| 硬件与仿真 | [`abyss_base`](src/abyss_base) | UDP、仿真遥测、Gazebo 推力转换 |
| 状态反馈 | [`abyss_filter`](src/abyss_filter) | 深度/姿态状态与 TF 发布 |
| 控制 | [`abyss_control`](src/abyss_control) | 手柄、PID、手写推力分配 |
| 机器人模型 | [`abyss_description`](src/abyss_description) | URDF、网格、场景及仿真启动 |
| 系统集成 | [`abyss_bringup`](src/abyss_bringup) | 系统启动、配置及 Foxglove 工具 |
| 链路检查 | [`abyss_thruster_test`](src/abyss_thruster_test) | PWM 配置、报文生成及 dry-run 检查 |

反馈路径为：传感器输入 → 状态发布 → 控制器 → 推力分配器 → 实机或仿真器。实机水平 PWM 另有独立的手柄指令路径。

| ROS 话题 | 用途 |
| --- | --- |
| `/abyss/sensor/imu`、`/abyss/sensor/depth` | 姿态与深度输入 |
| `/abyss/state/odom` | 控制器使用的状态 |
| `/abyss/cmd/pose` | 目标深度 |
| `/abyss/control/wrench` | 控制器力/力矩输出 |
| `/abyss/control/thrust` | 带名称的推进器指令 |
| `/abyss/cmd/horizontal_pwm` | 实机水平推进器直控 |

## 先进行无硬件检查

PWM 工具只需 Python 3 和 PyYAML，无需 ROS 或连接机器人。在仓库根目录运行：

```bash
python3 src/abyss_thruster_test/abyss_thruster_test/thruster_link_tester.py \
  --config src/abyss_thruster_test/config/pwm_sequence.yaml \
  --dry-run
```

`--dry-run` 只打印指令，不创建 UDP socket。现有 YAML 包含非中位 PWM 且关闭了 arm 提示，初次查看请保留该参数。实机测试需要先按连接的机器人核对配置。

## ROS 2 环境与启动

### 依赖及当前缺口

工作空间使用 Python 3、ROS 2、`colcon`、标准 ROS 消息、`tf2_ros` 和 ROS 启动组件。运行时还使用 `joy`、`robot_state_publisher`、`imu_filter_madgwick`；不启用 Foxglove 时无需启动 `foxglove_bridge`。

仿真启动文件使用 **Gazebo Classic 11** 路径，依赖 `gazebo_ros` 和 `libuuv_underwater_object_ros_plugin.so`。仓库暂未提供经过完整验证的操作系统/ROS 发行版与依赖安装步骤。

`src/Plankton` 和 `src/thruster_manager` 当前记录为 Git 链接，但仓库缺少 `.gitmodules`，无法从中取得可靠的来源 URL。因此普通克隆不能完成外部依赖配置。完整仿真前需恢复这些来源并准备水动力插件。当前系统启动文件使用 `manual_thruster_allocator`，没有启动 `thruster_manager`。

### 构建项目包

准备兼容的 ROS 2 环境和上述依赖后：

```bash
git clone https://github.com/Exusiai-R/ProjectAbyss.git
cd ProjectAbyss
# 先 source 本机已安装的 ROS 2 环境。
colcon build --symlink-install --packages-select \
  abyss_base abyss_bringup abyss_control abyss_description \
  abyss_filter abyss_thruster_test
source install/setup.bash
```

构建命令选择了六个项目包；外部运行时插件需要单独准备。

### 仿真

```bash
ros2 launch abyss_bringup core_system.launch.py sim:=true
```

已安装 Foxglove 相关组件时：

```bash
ros2 launch abyss_bringup core_system.launch.py sim:=true foxglove:=true
```

仿真启动 `gzserver`，不会自动打开 Gazebo 图形界面。桥接节点将仿真传感器消息接入控制器的话题接口；此入口用于系统集成，不代表仿真表现已与实机一致。

### 实机

```bash
ros2 launch abyss_bringup core_system.launch.py sim:=false
```

实机路径需要兼容的下位机固件与 UDP 遥测。驱动绑定端口 `8888`，从收到的数据识别机器人端点，并默认启用电机保持。解除保持前，应核对实际车辆的通道顺序、方向、中位 PWM 和控制参数。

| 启动参数 | 默认值 | 含义 |
| --- | --- | --- |
| `sim` | `false` | 使用 Gazebo，替代实机 UDP 路径 |
| `foxglove` | `false` | 启动 `foxglove_bridge` |
| `use_magnetometer` | `false` | 实机 Madgwick 融合加入磁力计 |
| `control_config` | 安装目录中的 `basic_depth_control.yaml` | 控制与部分节点参数 |

仿真请显式填写 `sim:=true`。主要配置见 [`basic_depth_control.yaml`](src/abyss_bringup/config/basic_depth_control.yaml)。仿真桥节点的启动文件当前只传入 `use_sim_time`，YAML 中该节点的参数不会自动加载。

## 测试与已有记录

[PWM 测试文件](src/abyss_thruster_test/test/test_thruster_link_tester.py) 包含六个测试，覆盖报文顺序、输入规范化、YAML 解析、PWM 范围、中位指令和 dry-run 行为。安装 `pytest`、PyYAML 后，在仓库根目录运行：

```bash
PYTHONPATH=src/abyss_thruster_test \
python3 -m pytest -q \
  -c src/abyss_thruster_test/pytest.ini \
  src/abyss_thruster_test/test/test_thruster_link_tester.py
```

仓库保留了[推进器测试记录](thruster_test_results)。其中一份[方向检查报告](thruster_test_results/thruster_test_summary_20260601_230636.md)及其 [CSV](thruster_test_results/thruster_test_20260601_230636.csv) 记录了每个电机两次观察，提示 m3、m6 可能存在方向反转。这是当时的调试记录，不能直接用于判断后续硬件接线，也不能代表定深精度指标。

自动化测试覆盖协议和配置行为。上述 CSV 记录人工观察到的推进器方向，不包含定深阶跃响应测量。

## 可视化与参数调节

将 [`src/abyss_bringup/foxglove`](src/abyss_bringup/foxglove) 中的布局导入 Foxglove。[Abyss Parameter Tuner](src/abyss_bringup/foxglove/extensions/abyss_parameter_tuner/README.md) 为控制器、手柄和通信参数提供滑块；不合法的更新会被节点侧校验拒绝。

在兼容的 Node.js/npm 环境构建可选扩展：

```bash
cd src/abyss_bringup/foxglove/extensions/abyss_parameter_tuner
npm ci
npm run build
npm run package
```

## 来源与维护状态

课程项目集成了 ROS 2、Gazebo ROS 插件、Madgwick 滤波和 Foxglove。外部 Git 链接的确切来源 URL 仍待恢复；项目的控制、通信和可视化代码位于 `abyss_*` 包中。

仓库没有顶层许可证文件。复用或再分发前需核对各包声明及第三方条款；Foxglove 扩展目前声明为 `UNLICENSED`。本 README 不新增许可证。

后续维护重点为恢复外部依赖信息、记录验证过的环境，并补充可复现的仿真/演示记录。
