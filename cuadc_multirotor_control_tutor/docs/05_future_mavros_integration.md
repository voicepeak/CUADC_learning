# 05 未来接入 MAVROS / PX4

本项目当前用 `sim_drone_node` 模拟无人机。未来接入真实飞控时，可以把它替换为 `mavros_bridge_node`。

## 目标结构

```text
mission_node
    ↓
MAVROS setpoint topic / service
    ↓
MAVLink
    ↓
PX4 / ArduPilot
    ↓
无人机
```

## 可能用到的 MAVROS 接口

真实项目中可能用到：

```text
/mavros/state
/mavros/local_position/pose
/mavros/setpoint_position/local
/mavros/set_mode
/mavros/cmd/arming
```

这些 topic 和 service 名称会因 ROS 发行版、MAVROS 版本、命名空间和飞控配置不同而变化，接入前必须查看当前环境的实际接口。

## 替换思路

第一步：保留 `mission_node`，新增 `mavros_bridge_node`。

第二步：让 `mavros_bridge_node` 订阅：

```text
/control/position_setpoint
/control/velocity_setpoint
```

第三步：让 `mavros_bridge_node` 发布和 `DroneState.msg` 格式一致的 `/drone/state`。

第四步：在仿真中验证状态机仍能完成任务。

第五步：进入真机低风险测试，但必须先拆桨。

## 坐标系注意事项

本项目使用简化 ENU：

```text
x 前方，y 左方，z 上方
```

真实接入时需要认真处理：

```text
ENU / NED
FLU / FRD
机体系 / 世界系
tf 坐标树
相机外参
飞控 local position 原点
```

不要在没有确认坐标系的情况下给真机发送 setpoint。

## 模块替换顺序

建议按下面顺序替换：

```text
1. sim_drone_node → mavros_bridge_node，只读状态
2. 增加 setpoint 输出，但先在仿真飞控中验证
3. fake_vision_node → real_vision_node
4. drop_control_node → 真实投放控制器
5. CSV 日志 → rosbag / rqt_plot / rviz
```
