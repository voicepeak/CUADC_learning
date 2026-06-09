# 01 ROS 基本概念

这份文档用本项目解释 ROS1 初学者最容易混淆的几个概念。

## node

node 是一个独立运行的功能单元。一个复杂系统通常由多个 node 协作完成。

本项目示例：

```text
sim_drone_node          模拟无人机运动
mission_node            管理任务状态机
fake_vision_node        模拟视觉识别
safety_monitor_node     独立发布安全状态
```

## topic

topic 是持续发布的数据流，适合传输状态、传感器结果和控制目标。

示例：

```text
sim_drone_node 发布 /drone/state
mission_node 订阅 /drone/state
mission_node 发布 /control/position_setpoint
sim_drone_node 订阅 /control/position_setpoint
```

查看 topic：

```bash
rostopic list
rostopic echo /drone/state
```

## message

message 定义 topic 中每条消息的字段格式。

示例：

```text
cuadc_interfaces/msg/DroneState.msg
```

它定义了无人机是否连接、是否解锁、位置、速度、电池和是否已降落。

## service

service 是一次请求、一次响应的通信方式，适合“启动任务”“中止任务”这类命令。

本项目提供：

```text
/mission/start
/mission/abort
```

启动任务命令：

```bash
rosservice call /mission/start "{}"
```

## parameter

parameter 用于把可调整参数从代码中拿出来。比如飞行高度、投放区坐标、安全边界和对准增益都放在 `config/*.yaml` 中。

在 ROS1 中，launch 文件通过 `rosparam` 加载 YAML，节点用 `rospy.get_param("~param_name", default)` 读取私有参数。

好处是：调试任务时通常只改参数，不改代码。

## launch

launch 文件负责一次启动多个节点，并加载参数。

本项目完整演示入口：

```bash
roslaunch cuadc_multirotor_control_tutor tutor_demo.launch
```

它会同时启动仿真无人机、假视觉、投放、安全、任务、调试和日志节点。
