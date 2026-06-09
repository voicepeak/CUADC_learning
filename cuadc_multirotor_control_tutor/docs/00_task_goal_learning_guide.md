# 00 任务目标驱动学习指南

这份文档是本项目的第一入口。不要先急着逐行看代码，先把 CUADC 多旋翼任务拆成若干个“可观察、可验证、可修改”的小目标。

学习每个目标时都按同一个顺序：

```text
1. 任务目标：这一阶段想完成什么比赛动作
2. 观察信号：用哪个 topic/service 看它是否发生
3. 代码入口：先看哪个函数
4. 退出条件：什么条件满足后进入下一阶段
5. 小实验：改哪个参数能看到行为变化
```

## 总体任务目标

本项目模拟的任务不是“让代码跑起来”这么简单，而是理解一套任务级控制栈如何组织：

```text
启动任务
→ 做安全检查
→ 起飞到固定高度
→ 飞到投放区
→ 搜索并对准投放目标
→ 释放两瓶水
→ 飞到侦察区
→ 记录高置信度危险品识别结果
→ 返航降落
→ 处理异常
```

对应真实比赛时，你要学会把“比赛规则”翻译成：

```text
状态机
topic / service
消息格式
控制输出
安全约束
日志证据
```

## 目标 1：启动任务，而不是程序一运行就飞

任务目标：

```text
程序启动后先保持 IDLE，只有调用 /mission/start 后才开始任务。
```

观察信号：

```bash
rostopic echo /mission/state
rosservice call /mission/start "{}"
```

代码入口：

```text
mission_node.py
  _handle_start()
  _transition()
```

应该理解：

```text
service 适合一次性命令，例如“开始任务”和“中止任务”。
topic 适合连续状态，例如 /mission/state。
```

小实验：

```text
连续调用两次 /mission/start。
预期：第一次 accepted=true，任务运行中再次调用会被拒绝。
```

## 目标 2：起飞前必须安全检查

任务目标：

```text
起飞前确认无人机状态存在，并且 /safety/status 为 ok。
```

观察信号：

```bash
rostopic echo /drone/state
rostopic echo /safety/status
```

代码入口：

```text
mission_node.py
  _run_precheck()

safety_monitor_node.py
  _publish_status()
```

退出条件：

```text
/drone/state.connected == true
/safety/status.ok == true
```

小实验：

```text
先只启动 mission_only.launch。
因为没有 sim_drone_node 发布 /drone/state，PRECHECK 会超时进入 ABORT。
```

## 目标 3：起飞到 2.5 m

任务目标：

```text
任务节点发布位置目标 (0, 0, 2.5)，仿真无人机逐渐接近目标，而不是瞬移。
```

观察信号：

```bash
rostopic echo /control/position_setpoint
rostopic echo /drone/state
```

代码入口：

```text
mission_node.py
  _run_takeoff()

sim_drone_node.py
  _on_position_setpoint()
  _step_position_control()
```

退出条件：

```text
无人机当前位置距离 (0, 0, 2.5) 小于 position_tolerance。
```

小实验：

```text
修改 config/sim_drone_params.yaml 的 position_speed。
数值越小，起飞和飞行越慢。
```

## 目标 4：飞到投放区

任务目标：

```text
飞到 x=30, y=0, z=2.5 的投放区。
```

观察信号：

```bash
rostopic echo /mission/state
rostopic echo /drone/state
```

代码入口：

```text
mission_node.py
  _run_go_to_drop_zone()
```

退出条件：

```text
无人机接近 drop_zone_x/drop_zone_y/flight_height。
```

小实验：

```text
修改 config/mission_params.yaml 中的 drop_zone_x。
观察 /control/position_setpoint 和 /drone/state 的变化。
```

## 目标 5：搜索投放目标

任务目标：

```text
到达投放区后等待视觉节点发现目标。
```

观察信号：

```bash
rostopic echo /vision/drop_target
```

代码入口：

```text
mission_node.py
  _run_search_drop_target()

fake_vision_node.py
  _publish_drop_target()
```

退出条件：

```text
drop_target.detected == true
drop_target.confidence > target_confidence_threshold
```

小实验：

```text
把 config/mission_params.yaml 中 fake_vision_node.disable_drop_target 改为 true。
预期：SEARCH_DROP_TARGET 超时后进入 ABORT。
```

## 目标 6：视觉闭环对准目标

任务目标：

```text
根据视觉误差 x_error/y_error 生成速度目标，让无人机移动到目标中心。
```

观察信号：

```bash
rostopic echo /vision/drop_target
rostopic echo /control/velocity_setpoint
```

代码入口：

```text
mission_node.py
  _run_align_drop_target()

docs/04_visual_servoing.md
```

核心公式：

```python
vx = k_y * y_error
vy = k_x * x_error
```

退出条件：

```text
abs(x_error) < target_center_threshold
abs(y_error) < target_center_threshold
confidence > target_confidence_threshold
并持续 target_center_hold_time 秒
```

小实验：

```text
修改 config/controller_params.yaml 中的 align_kx、align_ky。
观察对准速度变快还是变慢。
```

## 目标 7：投放两瓶水

任务目标：

```text
第 1 瓶在对准后释放，第 2 瓶在第 1 瓶释放后等待 1 秒再释放。
```

观察信号：

```bash
rostopic echo /drop/command
rostopic echo /drop/status
```

代码入口：

```text
mission_node.py
  _run_drop_bottle_1()
  _run_drop_bottle_2()

drop_control_node.py
  _on_drop_command()
```

应该理解：

```text
mission_node 只发“释放第几瓶”的命令。
drop_control_node 负责维护“是否已释放”的机构状态。
```

小实验：

```text
手动重复发布 bottle_id=1 的 release 命令。
预期：drop_control_node 会忽略重复释放。
```

## 目标 8：侦察并记录高置信度结果

任务目标：

```text
飞到 x=55 侦察区，只记录 confidence > 0.8 的危险品标识。
```

观察信号：

```bash
rostopic echo /vision/recon_targets
```

代码入口：

```text
mission_node.py
  _on_recon_target()
  _run_search_recon_target()
  _run_record_recon_result()

fake_vision_node.py
  _publish_recon_target()
```

小实验：

```text
修改 fake_vision_node.py 中 recon_samples 的置信度。
观察哪些结果会被 Accepted，哪些会被 Ignored。
```

## 目标 9：返航和降落

任务目标：

```text
完成投放和侦察后返回起点上方，再降落到 z=0。
```

观察信号：

```bash
rostopic echo /control/position_setpoint
rostopic echo /mission/state
```

代码入口：

```text
mission_node.py
  _run_return_home()
  _run_landing()
```

退出条件：

```text
RETURN_HOME：接近 (home_x, home_y, flight_height)
LANDING：z 接近 0，或 drone_state.landed == true
```

## 目标 10：安全异常如何打断任务

任务目标：

```text
安全监控独立运行，发现低电量、越界、高度过高或超时后，mission_node 必须响应。
```

观察信号：

```bash
rostopic echo /safety/status
rostopic echo /mission/state
```

代码入口：

```text
safety_monitor_node.py
  _publish_status()

mission_node.py
  _handle_safety()
```

小实验：

```text
把 config/sim_drone_params.yaml 中 battery_drain_per_second 调大。
预期：/safety/status 出现 battery_low，任务进入 RETURN_HOME。
```

## 推荐学习顺序

```text
1. 先运行 pure_python_demo，理解状态流转
2. 再运行 tutor_demo.launch，看 topic 和日志
3. 只读 mission_node.py 中的 _run_* 函数
4. 对照本文件每个目标做一个小实验
5. 最后再看 sim_drone_node、fake_vision_node、安全和日志节点
```

不要把学习目标放在“背 ROS 命令”上。本项目真正要练的是：

```text
把比赛任务拆成状态
把状态之间的数据设计成 topic
把一次性动作设计成 service 或 command topic
把安全逻辑独立出来
用日志证明任务真的完成
```
