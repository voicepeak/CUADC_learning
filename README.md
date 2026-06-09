# CUADC 控制类学习

这是一个面向 ROS1/Noetic 初学者的 CUADC 多旋翼任务控制教学项目。项目用纯软件模拟“侦察与救援”任务，帮助你把比赛任务拆成状态机、topic、service、视觉闭环、投放控制、安全监控和日志记录。

本项目不是直接控制真机的代码。它的目标是学习控制栈结构和任务逻辑：先在仿真 demo 中理解每个模块的职责，再逐步替换成 MAVROS / PX4 / 真视觉 / 真投放机构。

## 适合谁

适合这些学习场景：

```text
ROS1 入门
无人机任务状态机学习
CUADC 多旋翼任务流程拆解
视觉对准和投放控制入门
安全监控和日志记录教学
未来接入 MAVROS / PX4 前的结构练习
```

你不需要一开始就懂飞控底层 PID、电机混控、SLAM 或真实视觉识别。本项目先聚焦任务级控制。

## 项目内容

仓库包含两个 ROS1 catkin 包：

```text
cuadc_interfaces/
  自定义 msg / srv 接口包。
  它定义节点之间通信时使用的数据格式，例如 DroneState、DropTarget、SafetyStatus。

cuadc_multirotor_control_tutor/
  教学 demo 主包。
  它包含任务状态机、仿真无人机、假视觉、投放机构、安全监控、调试输出、CSV 日志和教学文档。
```

简单理解：

```text
cuadc_interfaces = 通信协议
cuadc_multirotor_control_tutor = 使用协议完成任务的程序
```

## 任务目标

这个 demo 模拟一架多旋翼完成以下任务：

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

学习重点不是“记住这些状态名”，而是理解：

```text
每个任务阶段为什么要独立成状态
每个状态依赖哪些 topic
每个状态发布什么控制命令
满足什么条件才能进入下一状态
异常发生时如何返航或中止
```

## 学习入口

建议先看这份任务目标驱动学习指南：

[cuadc_multirotor_control_tutor/docs/00_task_goal_learning_guide.md](cuadc_multirotor_control_tutor/docs/00_task_goal_learning_guide.md)

它不是按 API 罗列，而是按下面格式讲每个阶段：

```text
任务目标
观察信号
代码入口
退出条件
小实验
```

然后再看主包说明：

[cuadc_multirotor_control_tutor/README.md](cuadc_multirotor_control_tutor/README.md)

## 推荐学习顺序

第一次学习建议按这个顺序：

```text
1. 先运行纯 Python 演示，理解任务状态如何流转
2. 再构建 ROS1 工作空间
3. 启动完整 ROS demo
4. 用 rostopic 观察 mission、drone、vision、safety、drop
5. 阅读 mission_node.py 中的 _run_* 状态函数
6. 修改参数做小实验
7. 再阅读仿真、视觉、投放、安全和日志节点
```

## 没有 ROS 时先跑这个

如果当前电脑没有 ROS，可以先运行纯 Python 演示：

```bash
cd cuadc_multirotor_control_tutor/pure_python_demo
python3 mission_state_machine_demo.py
```

你会看到类似流程：

```text
[MISSION] IDLE -> PRECHECK
[MISSION] PRECHECK -> ARMING
[MISSION] ARMING -> TAKEOFF
...
[MISSION] LANDING -> FINISHED
```

这个脚本不使用 `rospy`，只帮助你先理解任务流程。

## ROS1 构建和运行

推荐环境：

```text
Ubuntu 20.04
ROS Noetic
Python 3
catkin
rospy
```

创建工作空间并复制本仓库中的两个包：

```bash
mkdir -p ~/cuadc_ws/src
cd ~/cuadc_ws/src

# 将 cuadc_interfaces 和 cuadc_multirotor_control_tutor 两个目录复制到这里
```

构建：

```bash
cd ~/cuadc_ws
catkin_make
source devel/setup.bash
```

启动完整 demo：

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

## 观察 topic

建议第一次运行时开几个终端分别观察：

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
rostopic echo /drop/status
```

```bash
rostopic echo /safety/status
```

如果不知道某个 topic 是谁发布或订阅的：

```bash
rostopic info /drone/state
```

## 核心节点

```text
mission_node.py
  任务状态机。决定什么时候起飞、去投放区、对准、投放、侦察、返航、降落。

sim_drone_node.py
  模拟无人机运动。接收位置或速度 setpoint，发布 /drone/state。

fake_vision_node.py
  模拟视觉识别。发布投放目标误差和侦察区危险品识别结果。

drop_control_node.py
  模拟投放机构。接收 /drop/command，发布 /drop/status。

safety_monitor_node.py
  独立安全监控。检查低电量、越界、高度过高、任务超时。

control_debug_node.py
  每秒打印任务总览，方便课堂观察。

logger_node.py
  保存 CSV 日志到 logs/mission_log.csv。
```

## 参数实验

这些参数适合初学者修改：

| 实验目标 | 文件 | 参数 |
|---|---|---|
| 让无人机飞慢一点 | `cuadc_multirotor_control_tutor/config/sim_drone_params.yaml` | `position_speed` |
| 让低电量更快触发 | `cuadc_multirotor_control_tutor/config/sim_drone_params.yaml` | `battery_drain_per_second` |
| 改变投放区位置 | `cuadc_multirotor_control_tutor/config/mission_params.yaml` | `drop_zone_x` |
| 让目标搜索失败 | `cuadc_multirotor_control_tutor/config/mission_params.yaml` | `disable_drop_target` |
| 改变视觉对准速度 | `cuadc_multirotor_control_tutor/config/controller_params.yaml` | `align_kx`, `align_ky` |
| 改变安全边界 | `cuadc_multirotor_control_tutor/config/safety_params.yaml` | `max_x`, `max_abs_y`, `max_z` |

## 推荐阅读文件

```text
cuadc_multirotor_control_tutor/docs/00_task_goal_learning_guide.md
cuadc_multirotor_control_tutor/docs/01_ros_concepts.md
cuadc_multirotor_control_tutor/docs/02_control_stack.md
cuadc_multirotor_control_tutor/docs/03_state_machine.md
cuadc_multirotor_control_tutor/docs/04_visual_servoing.md
cuadc_multirotor_control_tutor/docs/05_future_mavros_integration.md
cuadc_multirotor_control_tutor/docs/06_real_flight_safety_checklist.md
```

## 和真实 CUADC 控制栈的对应关系

| 教学模块 | 真实系统中的对应模块 |
|---|---|
| `mission_node` | 任务状态机 / 任务管理器 |
| `sim_drone_node` | MAVROS / PX4 / ArduPilot 状态和 setpoint 接口 |
| `fake_vision_node` | 相机、目标检测、视觉定位 |
| `drop_control_node` | 舵机、GPIO、PWM、Arduino 或其他投放控制器 |
| `safety_monitor_node` | 地理围栏、电量保护、遥控器接管、急停逻辑 |
| `logger_node` | rosbag、飞行日志、赛后分析工具 |

## 真机安全警告

不要直接连接真机执行本项目。

真机测试必须至少满足：

```text
先拆桨
保留遥控器人工接管
先在仿真中验证
自动投放测试远离人员
单模块测试通过后再联调
低高度测试通过后再扩大范围
保存日志用于复盘
```

本项目没有实现真实 GPIO、PWM、舵机、MAVROS 解锁、PX4 模式切换或电机控制。任何真机接入都必须经过安全评审。

## 未来扩展路线

```text
1. sim_drone_node → mavros_bridge_node
2. fake_vision_node → real_vision_node
3. drop_control_node → GPIO / PWM / Arduino 串口控制
4. 简化坐标系 → 真实 ENU/NED/tf 坐标变换
5. P 控制 → PID 或 MPC
6. CSV 日志 → rosbag / rqt_plot / rviz
```
