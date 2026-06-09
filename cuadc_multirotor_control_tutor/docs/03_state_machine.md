# 03 状态机设计

## 为什么不能写线性脚本

无人机任务不是简单的“先做 A 再做 B”。每一步都可能失败：

```text
起飞前没有连接
目标没有识别到
视觉置信度太低
电池过低
飞出边界
任务超时
```

线性脚本很难清楚处理这些异常。状态机把任务拆成明确阶段，每个阶段只负责一件事。

## 状态如何进入和退出

以 `GO_TO_DROP_ZONE` 为例：

```text
进入条件：TAKEOFF 已完成
执行逻辑：持续发布投放区位置 setpoint
退出条件：无人机位置足够接近 x=30, y=0, z=2.5
下一个状态：SEARCH_DROP_TARGET
```

## 异常如何处理

`safety_monitor_node` 会持续发布 `/safety/status`。一旦安全状态异常：

```text
低电量或任务超时：mission_node 优先 RETURN_HOME
越界或高度过高：mission_node 进入 ABORT
```

投放目标在搜索或对准阶段丢失太久，也会进入 `ABORT`。

## 本项目状态说明

| 状态 | 作用 |
|---|---|
| `IDLE` | 等待启动服务 |
| `PRECHECK` | 检查无人机状态和安全状态 |
| `ARMING` | 模拟解锁阶段 |
| `TAKEOFF` | 起飞到 2.5 m |
| `GO_TO_DROP_ZONE` | 飞到 x=30 投放区 |
| `SEARCH_DROP_TARGET` | 等待假视觉发现投放目标 |
| `ALIGN_DROP_TARGET` | 根据视觉误差进行速度闭环对准 |
| `DROP_BOTTLE_1` | 释放第 1 瓶水 |
| `DROP_BOTTLE_2` | 等待 1 秒后释放第 2 瓶水 |
| `GO_TO_RECON_ZONE` | 飞到 x=55 侦察区 |
| `SEARCH_RECON_TARGET` | 收集危险品标识识别结果 |
| `RECORD_RECON_RESULT` | 记录高置信度结果 |
| `RETURN_HOME` | 返回起点上方 |
| `LANDING` | 降落到 z=0 |
| `FINISHED` | 任务完成 |
| `ABORT` | 任务中止 |

## 读代码时重点看什么

在 `mission_node.py` 中重点看：

```text
_transition()
_run_state()
_handle_safety()
_run_align_drop_target()
```

这几个函数展示了状态机的核心结构。
