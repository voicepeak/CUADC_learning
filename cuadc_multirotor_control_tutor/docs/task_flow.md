# 完整任务触发流程

这份文档是项目的唯一流程说明。先看它，再看 `mission_node.py`。

## 总览

```text
roslaunch 启动所有节点和参数
→ mission_node 停在 IDLE
→ 用户调用 /mission/start
→ _handle_start() 切到 PRECHECK
→ _on_timer() 每 0.2 秒推进一次状态机
→ _handle_safety() 先检查安全
→ _run_state() 执行当前任务阶段
→ 状态函数发布控制命令并检查 topic 输入
→ 条件满足后 _transition() 进入下一状态
→ FINISHED 或 ABORT
```

## 启动入口

启动完整 demo：

```bash
roslaunch cuadc_multirotor_control_tutor tutor_demo.launch
```

这会加载参数并启动：

```text
sim_drone_node
fake_vision_node
drop_control_node
safety_monitor_node
mission_node
control_debug_node
logger_node
```

此时程序都已运行，但任务还没开始。`mission_node` 默认停在：

```text
state = IDLE
detail = waiting for /mission/start
```

真正开始任务：

```bash
rosservice call /mission/start "{}"
```

人工中止任务：

```bash
rosservice call /mission/abort "reason: 'manual test abort'"
```

## ROS 接口关系

| 节点 | 订阅 | 发布 | 作用 |
|---|---|---|---|
| `mission_node` | `/drone/state`, `/vision/drop_target`, `/vision/recon_targets`, `/safety/status`, `/drop/status` | `/mission/state`, `/control/position_setpoint`, `/control/velocity_setpoint`, `/drop/command` | 任务状态机 |
| `sim_drone_node` | `/control/position_setpoint`, `/control/velocity_setpoint` | `/drone/state` | 仿真无人机运动 |
| `fake_vision_node` | `/drone/state` | `/vision/drop_target`, `/vision/recon_targets` | 模拟视觉 |
| `drop_control_node` | `/drop/command` | `/drop/status` | 模拟投放机构 |
| `safety_monitor_node` | `/drone/state`, `/mission/state` | `/safety/status` | 独立安全监控 |
| `control_debug_node` | 关键状态 topic | 无 | 终端调试输出 |
| `logger_node` | 关键状态 topic | CSV 文件 | 任务日志 |

## 正常状态流

```text
IDLE
→ PRECHECK
→ ARMING
→ TAKEOFF
→ GO_TO_DROP_ZONE
→ SEARCH_DROP_TARGET
→ ALIGN_DROP_TARGET
→ DROP_BOTTLE_1
→ DROP_BOTTLE_2
→ GO_TO_RECON_ZONE
→ SEARCH_RECON_TARGET
→ RECORD_RECON_RESULT
→ RETURN_HOME
→ LANDING
→ FINISHED
```

## 每个状态做什么

| 状态 | 主要输入 | 主要输出 | 下一步 |
|---|---|---|---|
| `PRECHECK` | `/drone/state`, `/safety/status` | `/mission/state` | 检查通过进入 `ARMING` |
| `ARMING` | 状态停留时间 | `/mission/state` | 等待 1 秒进入 `TAKEOFF` |
| `TAKEOFF` | `/drone/state` | `/control/position_setpoint` | 到达高度进入 `GO_TO_DROP_ZONE` |
| `GO_TO_DROP_ZONE` | `/drone/state` | `/control/position_setpoint` | 到达投放区进入 `SEARCH_DROP_TARGET` |
| `SEARCH_DROP_TARGET` | `/vision/drop_target` | `/control/position_setpoint` | 看到可信目标进入 `ALIGN_DROP_TARGET` |
| `ALIGN_DROP_TARGET` | `/vision/drop_target` | `/control/velocity_setpoint` | 对准并保持后进入 `DROP_BOTTLE_1` |
| `DROP_BOTTLE_1` | `/drop/status` | `/drop/command` | 第 1 瓶释放后进入 `DROP_BOTTLE_2` |
| `DROP_BOTTLE_2` | `/drop/status` | `/drop/command` | 第 2 瓶释放后进入 `GO_TO_RECON_ZONE` |
| `GO_TO_RECON_ZONE` | `/drone/state` | `/control/position_setpoint` | 到达侦察区进入 `SEARCH_RECON_TARGET` |
| `SEARCH_RECON_TARGET` | `/vision/recon_targets` | `/control/position_setpoint` | 收到高置信度结果进入 `RECORD_RECON_RESULT` |
| `RECORD_RECON_RESULT` | 内部结果缓存 | 日志输出 | 记录后进入 `RETURN_HOME` |
| `RETURN_HOME` | `/drone/state` | `/control/position_setpoint` | 回到起点上方进入 `LANDING` |
| `LANDING` | `/drone/state` | `/control/position_setpoint` | 落地后进入 `FINISHED` |

## Topic 如何互相触发

```text
mission_node 发布 /control/position_setpoint
→ sim_drone_node 移动无人机
→ sim_drone_node 发布 /drone/state
→ mission_node 判断是否到达目标点
```

```text
sim_drone_node 发布 /drone/state
→ fake_vision_node 生成 /vision/drop_target
→ mission_node 根据视觉误差发布 /control/velocity_setpoint
→ sim_drone_node 根据速度目标微调位置
```

```text
mission_node 发布 /drop/command
→ drop_control_node 更新投放状态
→ drop_control_node 发布 /drop/status
→ mission_node 确认投放完成并进入下一步
```

```text
sim_drone_node 和 mission_node 持续发布状态
→ safety_monitor_node 检查电量、边界、高度、耗时
→ safety_monitor_node 发布 /safety/status
→ mission_node 在每个 timer tick 开头处理安全异常
```

## 异常分支

```text
/mission/abort
→ _handle_abort()
→ ABORT
→ 发布 0 速度
```

```text
低电量或任务超时
→ safety_monitor_node 发布 ok=false
→ mission_node._handle_safety()
→ RETURN_HOME
```

```text
越界或高度过高
→ safety_monitor_node 发布 ok=false
→ mission_node._handle_safety()
→ ABORT
```

```text
投放目标搜索超时
→ SEARCH_DROP_TARGET
→ ABORT
```

```text
对准过程中目标丢失超时
→ ALIGN_DROP_TARGET
→ ABORT
```

```text
侦察目标搜索超时
→ SEARCH_RECON_TARGET
→ ABORT
```

## 代码阅读顺序

先读：

```text
mission_node.py
  __init__()
  _handle_start()
  _on_timer()
  _handle_safety()
  _run_state()
  _transition()
```

再按状态顺序读所有 `_run_*()` 函数。

最后看：

```text
sim_drone_node.py
fake_vision_node.py
drop_control_node.py
safety_monitor_node.py
control_debug_node.py
logger_node.py
```
