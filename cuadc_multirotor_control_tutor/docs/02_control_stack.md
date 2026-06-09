# 02 多旋翼控制栈

真实多旋翼控制栈通常分为多层。本项目只实现任务级和外环教学逻辑，不实现底层姿态 PID。

## 任务状态机

任务状态机回答这些问题：

```text
现在处于哪个任务阶段？
什么时候起飞？
什么时候去投放区？
什么时候投放？
异常时返回还是中止？
```

本项目的 `mission_node` 就是任务状态机。

## 外环控制

外环控制生成位置或速度目标。

在本项目中：

```text
TAKEOFF / GO_TO_DROP_ZONE / GO_TO_RECON_ZONE / RETURN_HOME / LANDING
使用 /control/position_setpoint

ALIGN_DROP_TARGET
使用 /control/velocity_setpoint
```

## 飞控

真实飞控负责更底层的姿态、角速度、电机混控和传感器融合。常见飞控软件包括 PX4 和 ArduPilot。

本项目的 `sim_drone_node` 只是飞控的教学替身，它根据 setpoint 更新位置，不代表真实飞控行为。

## MAVROS

MAVROS 是 ROS 和飞控之间的桥接层。真实接入时，任务节点一般不会直接控制电机，而是通过 MAVROS 发送 setpoint、切换模式、执行解锁等操作。

## MAVLink

MAVLink 是飞控和上位机之间常见的通信协议。MAVROS 内部会把 ROS topic/service 转成 MAVLink 消息。

## PX4 / ArduPilot

PX4 和 ArduPilot 是真实无人机常用飞控软件。它们会处理姿态控制、传感器融合、failsafe、遥控器输入等关键功能。

## 电机

电机控制属于底层高风险控制。本项目不写电机控制代码，也不应直接用于真机。

## 本项目的边界

```text
写：任务状态机、模拟位置控制、视觉误差闭环、安全监控、日志
不写：底层姿态 PID、电机控制、真实解锁、真实投放舵机控制
```
