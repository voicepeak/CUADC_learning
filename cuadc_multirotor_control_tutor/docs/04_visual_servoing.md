# 04 视觉闭环对准

视觉闭环对准的目标是：根据图像中的目标误差，让无人机逐渐移动到目标正上方。

## 视觉误差

`fake_vision_node` 发布：

```text
/vision/drop_target
```

其中：

```text
x_error：图像横向误差，用于修正无人机 y 方向
y_error：图像纵向误差，用于修正无人机 x 方向
confidence：识别置信度
```

## P 控制

本项目使用最简单的比例控制：

```python
vx = k_y * y_error
vy = k_x * x_error
```

误差越大，速度越大；误差越小，速度越小。

## 速度限幅

速度必须限幅，否则视觉误差异常时无人机会突然给出很大的速度命令。

本项目参数：

```yaml
max_align_speed: 0.4
```

## 置信度阈值

当 `confidence` 太低时，目标可能是误检。此时 `mission_node` 不进行对准，而是发布零速度并等待。

```yaml
target_confidence_threshold: 0.75
```

## 目标丢失处理

如果对准阶段目标丢失，任务节点不会继续乱飞，而是：

```text
先发布零速度
持续丢失超过 target_lost_timeout 后进入 ABORT
```

## 居中保持时间

真实系统中，目标一瞬间居中并不可靠。需要误差保持足够小一段时间。

本项目投放条件：

```text
abs(x_error) < 0.08
abs(y_error) < 0.08
confidence > 0.75
持续 1 秒
```

只有满足这些条件，状态机才会进入 `DROP_BOTTLE_1`。
