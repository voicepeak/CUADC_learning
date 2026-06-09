# CUADC 多旋翼任务控制教学项目

`cuadc_multirotor_control_tutor` 是一个 ROS1/Noetic 教学项目，用软件模拟 CUADC 多旋翼“侦察与救援”任务。它不追求真实飞行效果，而是帮助你理解一套比赛任务控制栈如何从任务目标拆成状态机、topic、service、视觉闭环、投放控制、安全监控和日志。

本项目不连接真机，不控制电机，不驱动舵机，也不包含真实 PX4/MAVROS 控制代码。所有飞行、视觉、投放都是教学仿真。

## 你应该怎么学

不要先从 ROS 命令开始背，也不要一上来逐行看代码。建议按下面顺序学：

```text
1. 先看 docs/00_task_goal_learning_guide.md
2. 运行 pure_python_demo，看完整任务状态如何流转
3. 启动 ROS demo，用 rostopic 观察每个任务目标对应的数据
4. 只看 mission_node.py 里的 _run_* 函数，理解每个状态的进入和退出
5. 再看 sim_drone_node、fake_vision_node、drop_control_node、safety_monitor_node
6. 最后改参数做实验，观察任务如何变化
```

最重要的学习入口：

[docs/00_task_goal_learning_guide.md](docs/00_task_goal_learning_guide.md)

这份文档按“任务目标 -> 观察信号 -> 代码入口 -> 退出条件 -> 小实验”的方式讲解，不是单纯列 API。

## 任务目标

本项目模拟的比赛流程是：

```text
待机
→ 启动任务
→ 安全检查
→ 模拟解锁
→ 起飞到 2.5 m
→ 飞到 30 m 投放区
→ 搜索投放目标
→ 根据视觉误差对准目标
→ 投放第 1 瓶水
→ 投放第 2 瓶水
→ 飞到 55 m 侦察区
→ 模拟识别危险品标识
→ 记录高置信度结果
→ 返回起点
→ 降落
→ 任务结束
```

你要重点理解的是：每一步为什么要成为一个状态，每个状态依赖哪些 topic，满足什么条件才能进入下一步，异常时如何退出。

## 两个包分别做什么

本仓库是两个 ROS1 catkin 包：

```text
cuadc_interfaces/
  只定义 msg / srv。它是节点之间通信的数据格式。

cuadc_multirotor_control_tutor/
  真正的教学 demo。它使用 cuadc_interfaces 里的消息和服务实现任务逻辑。
```

简单类比：

```text
cuadc_interfaces = 通信协议
cuadc_multirotor_control_tutor = 使用协议完成任务的程序
```

## 架构图

```text
fake_vision_node ─┐
                  ├─> mission_node ─> control setpoint ─> sim_drone_node
safety_monitor ───┘          │
                             └─> drop_control_node

logger_node 和 control_debug_node 订阅关键 topic，用于记录和观察。
```

## 节点和学习重点

| 节点 | 你要学什么 | 关键观察 |
|---|---|---|
| `mission_node` | 如何把任务目标写成状态机 | `/mission/state` |
| `sim_drone_node` | setpoint 如何让无人机位置逐渐变化 | `/drone/state` |
| `fake_vision_node` | 视觉误差和置信度如何影响任务 | `/vision/drop_target` |
| `drop_control_node` | 投放命令和机构状态为什么要分开 | `/drop/command`, `/drop/status` |
| `safety_monitor_node` | 安全逻辑为什么要独立于任务逻辑 | `/safety/status` |
| `control_debug_node` | 如何快速观察系统总览 | 终端 `[DEBUG]` 输出 |
| `logger_node` | 如何用 CSV 保存任务证据 | `logs/mission_log.csv` |

## 运行环境

推荐：

```text
Ubuntu 20.04
ROS Noetic
Python 3
rospy
```

## 构建和启动

把两个包放入 catkin 工作空间：

```bash
mkdir -p ~/cuadc_ws/src
cd ~/cuadc_ws/src
# 复制 cuadc_interfaces 和 cuadc_multirotor_control_tutor 到这里
```

构建：

```bash
cd ~/cuadc_ws
catkin_make
source devel/setup.bash
```

启动完整教学 demo：

```bash
roslaunch cuadc_multirotor_control_tutor tutor_demo.launch
```

另开一个终端启动任务：

```bash
source ~/cuadc_ws/devel/setup.bash
rosservice call /mission/start "{}"
```

手动中止任务：

```bash
rosservice call /mission/abort "reason: 'manual test abort'"
```

## 观察顺序

第一次运行时，建议开 4 个终端观察：

```bash
rostopic echo /mission/state
```

```bash
rostopic echo /drone/state
```

```bash
rostopic echo /vision/drop_target
```

```bash
rostopic echo /safety/status
```

如果你不知道某个 topic 是谁发布的，运行：

```bash
rostopic info /drone/state
```

## 没有 ROS 时先跑这个

如果当前电脑没有 ROS，可以先运行纯 Python 演示：

```bash
cd cuadc_multirotor_control_tutor/pure_python_demo
python3 mission_state_machine_demo.py
```

它不会使用 `rospy`，只演示任务状态流转。这个脚本适合在看 ROS 节点前先建立任务直觉。

## 核心代码阅读顺序

先看：

```text
cuadc_multirotor_control_tutor/mission_node.py
  _handle_start()
  _transition()
  _run_state()
  _run_precheck()
  _run_takeoff()
  _run_go_to_drop_zone()
  _run_search_drop_target()
  _run_align_drop_target()
  _run_drop_bottle_1()
  _run_drop_bottle_2()
  _run_go_to_recon_zone()
  _run_search_recon_target()
  _run_return_home()
  _run_landing()
```

再看：

```text
sim_drone_node.py        为什么位置不会瞬移
fake_vision_node.py      视觉误差和置信度如何生成
drop_control_node.py     为什么禁止重复投放
safety_monitor_node.py   安全异常如何被独立发现
logger_node.py           CSV 日志如何记录任务证据
```

## 参数实验

这些参数最适合初学者改：

| 实验目标 | 文件 | 参数 |
|---|---|---|
| 让无人机飞慢一点 | `config/sim_drone_params.yaml` | `position_speed` |
| 让低电量更快触发 | `config/sim_drone_params.yaml` | `battery_drain_per_second` |
| 改变投放区位置 | `config/mission_params.yaml` | `drop_zone_x` |
| 让目标搜索失败 | `config/mission_params.yaml` | `disable_drop_target` |
| 改变视觉对准速度 | `config/controller_params.yaml` | `align_kx`, `align_ky` |
| 改变安全边界 | `config/safety_params.yaml` | `max_x`, `max_abs_y`, `max_z` |

## 手动测试任务

正常任务：

```text
预期最终进入 FINISHED，两瓶水释放，至少一个侦察目标被记录，安全状态一直 ok。
```

低电量：

```text
把 battery_drain_per_second 调大。
预期 /safety/status 出现 battery_low，mission_node 进入 RETURN_HOME 或 ABORT。
```

目标丢失：

```text
把 disable_drop_target 改为 true。
预期 mission_node 在 SEARCH_DROP_TARGET 超时后进入 ABORT。
```

越界：

```text
把 drop_zone_x 或 recon_zone_x 改到安全边界之外。
预期 /safety/status 出现 out_of_boundary，mission_node 中止任务。
```

## 简化坐标系

本项目使用简化 ENU 坐标系：

```text
x：前方
y：左方
z：上方
yaw：偏航角
```

真实无人机接入 PX4 / MAVROS 时会涉及 ENU / NED / FLU / FRD 坐标转换，还会涉及 tf、飞控坐标约定、机体系速度方向和传感器外参。本项目为了教学暂时简化，不把坐标转换混入任务状态机。

## 和真实 CUADC 控制栈的对应关系

| 教学模块 | 真实系统中的对应模块 |
|---|---|
| `mission_node` | 任务状态机 / 任务管理器 |
| `sim_drone_node` | MAVROS/PX4/ArduPilot 状态和 setpoint 接口 |
| `fake_vision_node` | 相机、目标检测、视觉定位 |
| `drop_control_node` | 舵机、GPIO、PWM、Arduino 或其他投放控制器 |
| `safety_monitor_node` | 地理围栏、电量保护、遥控器接管、急停逻辑 |
| `logger_node` | rosbag、飞行日志、赛后分析工具 |

## 真机安全警告

不要直接连接真机执行本项目。真机测试必须先拆桨，必须保留遥控器人工接管，必须先在仿真中验证，自动投放测试必须远离人员。

本项目没有实现真实 GPIO、PWM、舵机、MAVROS 解锁、PX4 模式切换或电机控制。任何真机接入都必须经过单模块验证、低高度验证、边界验证、急停验证和现场安全评审。

## 未来扩展路线

```text
1. sim_drone_node → mavros_bridge_node
2. fake_vision_node → real_vision_node
3. drop_control_node → GPIO / PWM / Arduino 串口控制
4. 简化坐标系 → 真实 ENU/NED/tf 坐标变换
5. P 控制 → PID 或 MPC
6. CSV 日志 → rosbag / rqt_plot / rviz
```
