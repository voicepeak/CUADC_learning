# 纯 Python 状态机演示

这个目录用于没有 ROS 环境时学习任务状态机。脚本不会导入 `rospy`，也不会发布 topic，只用普通 Python 类模拟 CUADC 任务流程。

运行：

```bash
python mission_state_machine_demo.py
```

建议先看这个脚本，再去阅读 ROS1 版的 `mission_node.py`。两者的核心思想一致：每个状态都有进入条件、执行逻辑和退出条件，异常会让任务进入返航或中止。
