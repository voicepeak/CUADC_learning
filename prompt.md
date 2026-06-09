# CUADC 多旋翼控制栈教学项目 Codex 提示词

> 用途：把这份 Markdown 直接交给 Codex，让它生成一个用于学习 ROS / 无人机任务控制 / CUADC 多旋翼比赛控制栈的教学项目。  
> 目标不是直接控制真机，而是通过模拟项目理解：状态机、ROS 节点、topic、service、视觉闭环、投放控制、安全监控，以及未来如何接入 MAVROS / PX4。

---

## 1. 项目目标

请开发一个名为：

```text
cuadc_multirotor_control_tutor
```

的 ROS2 教学项目，用于模拟 CUADC 多旋翼无人机“侦察与救援”任务。

项目面向 ROS 初学者，要求代码清晰、注释充分、文档完整，可通过模拟环境理解完整控制流程。

本项目暂不直接连接真机，不直接控制电机，不执行危险操作。

需要模拟以下任务流程：

```text
待机
→ 任务启动
→ 安全检查
→ 解锁
→ 起飞到 2.5 m
→ 飞到 30 m 投放区
→ 搜索投放目标
→ 根据视觉误差对准圆筒
→ 投放第 1 瓶水
→ 投放第 2 瓶水
→ 飞到 55 m 侦察区
→ 模拟识别危险品标识
→ 记录高置信度识别结果
→ 返回起点
→ 降落
→ 任务结束
```

---

## 2. 技术要求

推荐环境：

```text
Ubuntu 22.04 + ROS2 Humble
Python 3
rclpy
```

如果环境没有 ROS2，也请额外提供一个 `pure_python_demo/`，用纯 Python 演示状态机逻辑。

项目重点：

```text
任务状态机
模拟无人机运动
假视觉识别
视觉误差闭环控制
模拟投放机构
安全监控
CSV 日志
教学文档
```

暂时不要实现：

```text
真实 PX4 控制
真实 MAVROS 连接
真实相机识别
真实 GPIO / PWM 投放
复杂 SLAM
复杂路径规划
底层姿态 PID
```

---

## 3. 场景建模

使用简化 ENU 坐标系：

```text
x：前方
y：左方
z：上方
yaw：偏航角
```

任务点：

```text
起飞点：x=0, y=0, z=0
投放区：x=30, y=0, z=2.5
侦察区：x=55, y=0, z=2.5
返航点：x=0, y=0, z=2.5
降落点：x=0, y=0, z=0
```

基本参数：

```yaml
flight_height: 2.5
drop_zone_x: 30.0
recon_zone_x: 55.0
home_x: 0.0
home_y: 0.0
target_center_threshold: 0.08
target_confidence_threshold: 0.75
max_task_time: 300.0
```

README 中需要说明：真实无人机接入 PX4 / MAVROS 时会涉及 ENU / NED / FLU / FRD 坐标转换，本项目为了教学暂时简化。

---

## 4. 项目结构

请生成如下目录结构：

```text
cuadc_multirotor_control_tutor/
├── README.md
├── package.xml
├── setup.py
├── setup.cfg
├── resource/
│   └── cuadc_multirotor_control_tutor
├── cuadc_multirotor_control_tutor/
│   ├── __init__.py
│   ├── mission_node.py
│   ├── sim_drone_node.py
│   ├── fake_vision_node.py
│   ├── drop_control_node.py
│   ├── safety_monitor_node.py
│   ├── control_debug_node.py
│   ├── logger_node.py
│   ├── states.py
│   └── common.py
├── msg/
│   ├── DroneState.msg
│   ├── MissionState.msg
│   ├── DropTarget.msg
│   ├── ReconTarget.msg
│   ├── DropCommand.msg
│   ├── DropStatus.msg
│   └── SafetyStatus.msg
├── srv/
│   ├── StartMission.srv
│   └── AbortMission.srv
├── config/
│   ├── mission_params.yaml
│   ├── sim_drone_params.yaml
│   ├── controller_params.yaml
│   └── safety_params.yaml
├── launch/
│   ├── tutor_demo.launch.py
│   ├── mission_only.launch.py
│   └── fake_vision_only.launch.py
├── pure_python_demo/
│   ├── README.md
│   └── mission_state_machine_demo.py
└── docs/
    ├── 01_ros_concepts.md
    ├── 02_control_stack.md
    ├── 03_state_machine.md
    ├── 04_visual_servoing.md
    ├── 05_future_mavros_integration.md
    └── 06_real_flight_safety_checklist.md
```

如果 ROS2 Python 自定义 msg / srv 需要拆分接口包，也可以拆成：

```text
cuadc_interfaces/
cuadc_multirotor_control_tutor/
```

但必须保证可以 `colcon build`。

---

## 5. 必须实现的节点

### 5.1 `mission_node.py`

核心任务状态机。

状态包括：

```python
IDLE
PRECHECK
ARMING
TAKEOFF
GO_TO_DROP_ZONE
SEARCH_DROP_TARGET
ALIGN_DROP_TARGET
DROP_BOTTLE_1
DROP_BOTTLE_2
GO_TO_RECON_ZONE
SEARCH_RECON_TARGET
RECORD_RECON_RESULT
RETURN_HOME
LANDING
FINISHED
ABORT
```

订阅：

```text
/drone/state
/vision/drop_target
/vision/recon_targets
/safety/status
/drop/status
```

发布：

```text
/mission/state
/control/position_setpoint
/control/velocity_setpoint
/drop/command
```

服务：

```text
/mission/start
/mission/abort
```

要求：

```text
每个状态有进入条件、执行逻辑、退出条件
每次状态切换打印日志
安全状态异常时进入 RETURN_HOME 或 ABORT
目标丢失超时后进入 ABORT
任务完成后进入 FINISHED
```

---

### 5.2 `sim_drone_node.py`

模拟无人机运动。

订阅：

```text
/control/position_setpoint
/control/velocity_setpoint
```

发布：

```text
/drone/state
```

`DroneState.msg` 建议字段：

```text
bool connected
bool armed
string mode
float32 x
float32 y
float32 z
float32 vx
float32 vy
float32 vz
float32 yaw
float32 battery_percent
bool landed
```

要求：

```text
收到位置目标后逐渐靠近，不要瞬移
收到速度目标后积分更新位置
z 不小于 0
电池随时间下降
降落时 z 逐渐降到 0
```

---

### 5.3 `fake_vision_node.py`

模拟视觉识别。

订阅：

```text
/drone/state
```

发布：

```text
/vision/drop_target
/vision/recon_targets
```

`DropTarget.msg` 建议字段：

```text
bool detected
int32 target_id
float32 x_error
float32 y_error
float32 confidence
float32 estimated_distance
```

逻辑：

```text
无人机接近 x=30 投放区时，发布投放目标
目标误差与无人机相对目标位置有关
无人机越接近目标，误差越小
无人机接近 x=55 侦察区时，发布危险品标识模拟结果
```

侦察模拟结果示例：

```text
flammable 0.92
corrosive 0.87
toxic 0.63
```

mission_node 只记录置信度大于 0.8 的结果。

---

### 5.4 `drop_control_node.py`

模拟投放机构。

订阅：

```text
/drop/command
```

发布：

```text
/drop/status
```

`DropCommand.msg`：

```text
int32 bottle_id
bool release
```

`DropStatus.msg`：

```text
bool bottle_1_loaded
bool bottle_2_loaded
bool bottle_1_released
bool bottle_2_released
string last_event
```

逻辑：

```text
初始两瓶水均 loaded
收到 bottle_id=1 release 后模拟释放第 1 瓶
收到 bottle_id=2 release 后模拟释放第 2 瓶
不允许重复释放
释放时打印日志
```

---

### 5.5 `safety_monitor_node.py`

安全监控节点。

订阅：

```text
/drone/state
/mission/state
```

发布：

```text
/safety/status
```

`SafetyStatus.msg`：

```text
bool ok
bool battery_low
bool out_of_boundary
bool timeout
bool altitude_too_high
string reason
```

安全规则：

```yaml
min_battery_percent: 20.0
max_x: 70.0
min_x: -5.0
max_abs_y: 10.0
max_z: 5.0
max_task_time: 300.0
```

要求：

```text
安全节点独立运行
不要和 mission_node 混在一起
任何安全异常都要给出 reason
mission_node 必须响应安全异常
```

---

### 5.6 `control_debug_node.py`

用于教学观察。

订阅：

```text
/drone/state
/mission/state
/vision/drop_target
/drop/status
/safety/status
```

每秒打印一次总览：

```text
[DEBUG]
mission: ALIGN_DROP_TARGET
pos: x=29.8 y=0.3 z=2.5
drop_target: detected=true err=(0.08, -0.03) conf=0.91
drop: bottle1_released=false bottle2_released=false
safety: ok
```

---

### 5.7 `logger_node.py`

保存 CSV 日志。

输出路径：

```text
logs/mission_log.csv
```

字段：

```text
time
mission_state
x
y
z
vx
vy
vz
battery
drop_detected
drop_x_error
drop_y_error
drop_confidence
bottle_1_released
bottle_2_released
safety_ok
safety_reason
```

---

## 6. 控制逻辑

### 6.1 位置控制

以下状态使用位置 setpoint：

```text
TAKEOFF
GO_TO_DROP_ZONE
GO_TO_RECON_ZONE
RETURN_HOME
LANDING
```

示例：

```text
TAKEOFF:            (0, 0, 2.5)
GO_TO_DROP_ZONE:   (30, 0, 2.5)
GO_TO_RECON_ZONE:  (55, 0, 2.5)
RETURN_HOME:       (0, 0, 2.5)
LANDING:           (0, 0, 0)
```

---

### 6.2 视觉对准控制

`ALIGN_DROP_TARGET` 状态使用速度控制。

使用简单 P 控制：

```python
vx = k_y * target.y_error
vy = k_x * target.x_error
```

参数：

```yaml
align_kx: 0.5
align_ky: 0.5
max_align_speed: 0.4
target_confidence_threshold: 0.75
target_center_threshold: 0.08
target_center_hold_time: 1.0
```

要求：

```text
必须限速
置信度低时不能对准
目标丢失时不能乱飞
误差足够小并持续 1 秒后才允许投放
```

投放条件：

```text
abs(x_error) < 0.08
abs(y_error) < 0.08
confidence > 0.75
持续 1 秒
```

---

### 6.3 投放策略

教学版简化：

```text
第 1 瓶：对准后释放
第 2 瓶：第 1 瓶释放后等待 1 秒再释放
```

README 中说明：真实比赛中第二瓶也应重新搜索和对准。

---

### 6.4 侦察策略

`SEARCH_RECON_TARGET` 中：

```text
到达侦察区
悬停或缓慢扫描
收集 /vision/recon_targets
只记录 confidence > 0.8 的结果
至少记录 1 个结果后返回
```

日志示例：

```text
[RECON] Accepted target: flammable confidence=0.92
[RECON] Ignored target: toxic confidence=0.63
```

---

## 7. README 要求

README 需要像教学文档，而不是只给命令。

必须包含：

### 7.1 项目简介

说明这是 CUADC 多旋翼控制栈教学项目。

### 7.2 架构图

用 ASCII 图：

```text
fake_vision_node ─┐
                  ├─> mission_node ─> control setpoint ─> sim_drone_node
safety_monitor ───┘          │
                             └─> drop_control_node
```

### 7.3 节点说明表

列出：

```text
节点名
订阅 topic
发布 topic
作用
```

### 7.4 运行方法

示例：

```bash
mkdir -p ~/cuadc_ws/src
cd ~/cuadc_ws/src
# copy project here

cd ~/cuadc_ws
colcon build
source install/setup.bash
ros2 launch cuadc_multirotor_control_tutor tutor_demo.launch.py
```

启动任务：

```bash
ros2 service call /mission/start cuadc_interfaces/srv/StartMission "{}"
```

如接口包名称不同，请写实际命令。

### 7.5 观察 topic

```bash
ros2 topic list
ros2 topic echo /drone/state
ros2 topic echo /mission/state
ros2 topic echo /vision/drop_target
ros2 topic echo /safety/status
```

### 7.6 学习顺序

建议：

```text
1. pure_python_demo/mission_state_machine_demo.py
2. states.py
3. mission_node.py
4. sim_drone_node.py
5. fake_vision_node.py
6. drop_control_node.py
7. safety_monitor_node.py
8. launch/tutor_demo.launch.py
```

### 7.7 真机安全警告

必须写：

```text
不要直接连接真机执行本项目
真机测试必须先拆桨
必须保留遥控器人工接管
必须先在仿真中验证
自动投放测试必须远离人员
```

---

## 8. docs 文档要求

在 `docs/` 中写 6 份文档。

### `01_ros_concepts.md`

结合本项目解释：

```text
node
topic
message
service
parameter
launch
```

例如：

```text
sim_drone_node 发布 /drone/state
mission_node 订阅 /drone/state
DroneState.msg 定义消息格式
```

### `02_control_stack.md`

解释：

```text
任务状态机
外环控制
飞控
MAVROS
MAVLink
PX4 / ArduPilot
电机
```

强调本项目不写底层姿态 PID，只写任务级控制。

### `03_state_machine.md`

解释：

```text
为什么不能写线性脚本
状态机如何进入和退出
异常如何处理
本项目每个状态的作用
```

### `04_visual_servoing.md`

解释：

```text
视觉误差 x_error / y_error
P 控制
速度限幅
置信度阈值
目标丢失处理
居中保持时间
```

给出公式：

```python
vx = k_y * y_error
vy = k_x * x_error
```

### `05_future_mavros_integration.md`

说明未来如何把 `sim_drone_node` 替换为 MAVROS。

结构：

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

列出未来可能用到的 MAVROS 接口：

```text
/mavros/state
/mavros/local_position/pose
/mavros/setpoint_position/local
/mavros/set_mode
/mavros/cmd/arming
```

说明 topic 名称可能因 ROS1/ROS2、MAVROS 版本和飞控配置不同而变化。

### `06_real_flight_safety_checklist.md`

写真机安全检查清单：

```text
拆桨测试
电机方向检查
遥控器接管
急停开关
电池电压
GPS/定位质量
飞行边界
低高度测试
单模块测试
完整任务测试
投放机构安全
人员隔离
日志保存
```

---

## 9. 演示效果

运行：

```bash
ros2 launch cuadc_multirotor_control_tutor tutor_demo.launch.py
```

调用任务启动服务后，终端应出现类似流程：

```text
[MISSION] IDLE -> PRECHECK
[MISSION] PRECHECK passed
[MISSION] PRECHECK -> ARMING
[MISSION] Vehicle armed
[MISSION] ARMING -> TAKEOFF
[DRONE] Moving to z=2.5
[MISSION] TAKEOFF -> GO_TO_DROP_ZONE
[DRONE] Moving to x=30.0 y=0.0 z=2.5
[VISION] Drop target detected err=(0.32, -0.12) confidence=0.88
[MISSION] SEARCH_DROP_TARGET -> ALIGN_DROP_TARGET
[CONTROL] Aligning target vx=-0.06 vy=0.16
[CONTROL] Target centered for 1.0s
[MISSION] ALIGN_DROP_TARGET -> DROP_BOTTLE_1
[DROP] Bottle 1 released successfully
[MISSION] DROP_BOTTLE_1 -> DROP_BOTTLE_2
[DROP] Bottle 2 released successfully
[MISSION] DROP_BOTTLE_2 -> GO_TO_RECON_ZONE
[RECON] Accepted target: flammable confidence=0.92
[MISSION] SEARCH_RECON_TARGET -> RETURN_HOME
[MISSION] RETURN_HOME -> LANDING
[DRONE] Landing
[MISSION] LANDING -> FINISHED
[MISSION] Mission completed successfully
```

---

## 10. 测试要求

提供至少以下测试或手动测试方法。

### 测试 1：正常任务

预期：

```text
最终进入 FINISHED
两瓶水释放
至少一个侦察目标被记录
安全状态一直 ok
```

### 测试 2：低电量

修改参数让电池快速下降。

预期：

```text
safety_monitor_node 发布 battery_low
mission_node 进入 RETURN_HOME 或 ABORT
```

### 测试 3：目标丢失

让 fake_vision_node 不发布目标。

预期：

```text
mission_node 在 SEARCH_DROP_TARGET 超时
进入 ABORT 或备用策略
```

### 测试 4：越界

让目标点超过边界。

预期：

```text
safety_monitor_node 发布 out_of_boundary
mission_node 中止任务
```

---

## 11. 代码质量要求

必须满足：

```text
Python 代码清晰
关键代码有中文注释
每个节点有 docstring
参数尽量放 YAML
不要大量硬编码
状态转换必须打印日志
异常必须有保护
不要写真机危险控制代码
README 必须能指导初学者运行
```

---

## 12. 未来扩展点

请在代码和 README 中预留：

```text
1. sim_drone_node → mavros_bridge_node
2. fake_vision_node → real_vision_node
3. drop_control_node → GPIO / PWM / Arduino 串口控制
4. 简化坐标系 → 真实 ENU/NED/tf 坐标变换
5. P 控制 → PID 或 MPC
6. CSV 日志 → rosbag / rqt_plot / rviz
```

---

## 13. 最终回答要求

完成项目后，请额外说明：

```text
1. 我应该先看哪个文件
2. 我应该先运行哪个命令
3. 如果编译失败，最可能是什么原因
4. 这个教学项目和真实 CUADC 多旋翼控制栈的对应关系
5. 下一步如何逐步替换成 MAVROS / PX4 / 真视觉 / 真投放机构
```

请现在开始生成完整项目。
