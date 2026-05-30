# D题：ROS 2 小海龟算法仿真设计

基于 ROS 2 的 Mini-ROV 水下仿真环境，包含物理引擎、传感器模拟与 PID 控制算法。

## 项目结构

```
ros2_rov_sim/
├── src/
│   ├── rov_msgs/              # 自定义 ROS 2 消息
│   │   ├── msg/
│   │   │   ├── SimThrust.msg  # 推力/扭矩指令
│   │   │   ├── SimDvl.msg     # DVL 速度数据
│   │   │   └── SimImu.msg     # IMU 加速度/角速度
│   │   ├── CMakeLists.txt
│   │   └── package.xml
│   ├── sim_bridge/            # 物理仿真桥梁节点
│   │   ├── sim_bridge/
│   │   │   └── bridge_node.py
│   │   ├── setup.py
│   │   └── package.xml
│   └── control_node/          # PID 控制节点
│       ├── control_node/
│       │   └── controller.py
│       ├── setup.py
│       └── package.xml
├── README.md
└── .gitignore
```

## 物理模型

基于《Mini ROV 水下机器人技术手册》第 2.4 节：

**平动**：`m · a = F - c · v · |v|`

**转动**：`Iz · α = τ - cr · ω · |ω|`

| 参数 | 符号 | 值 |
|------|------|-----|
| 质量 | m | 1.0 kg |
| 转动惯量 | Iz | 0.5 kg·m² |
| 流体阻力系数 | c | 0.5 N·s²/m² |
| 旋转阻力系数 | cr | 0.3 N·m·s²/rad² |
| 最大推力 | Fmax | 10.0 N |
| 最大扭矩 | τmax | 5.0 N·m |

## 节点说明

### sim_bridge (物理仿真)

- **订阅**: `sim_thrust` (SimThrust) — 推力与扭矩指令
- **发布**: `sim_dvl` (SimDvl, 50 Hz) — 机器人坐标系线速度
- **发布**: `sim_imu` (SimImu, 50 Hz) — 机器人坐标系加速度与角速度
- **功能**: 欧拉积分更新位姿，含流体阻力与环境扰动

### control_node (控制算法)

- **发布**: `sim_thrust` (SimThrust)
- **订阅**: `sim_dvl`, `sim_imu`
- **三种控制模式**:
  1. **定点移动**: 先转向对准目标，再 PID 闭环前进
  2. **定速巡航**: 速度 PID 维持恒定前进速度
  3. **画圆轨迹**: 跟踪圆形轨迹，含横向偏差修正

## 环境要求

- ROS 2 Humble (或 Rolling)
- Python 3.10+
- colcon 构建工具

```bash
sudo apt install ros-humble-desktop python3-colcon-common-extensions
```

## 编译与运行

```bash
# 1. 编译
cd ros2_rov_sim
colcon build --symlink-install

# 2. 加载环境
source install/setup.bash

# 3. 启动 sim_bridge (终端1)
ros2 run sim_bridge bridge_node

# 4. 启动 control_node (终端2)
ros2 run control_node controller

# 5. 在 control_node 终端输入指令:
moveto 8.0 8.0              # 移动到 (8, 8)
cruise 1.5                  # 1.5 m/s 定速巡航
circle 5.5 5.5 2.0 0.4     # 圆心(5.5,5.5) 半径2m 角速度0.4rad/s
stop                        # 停止
```

## 控制算法详解

### PID 控制器

- **速度 PID**: Kp=8.0, Ki=0.5, Kd=1.0 — 控制前进推力
- **航向 PID**: Kp=4.0, Ki=0.2, Kd=1.5 — 控制偏航扭矩
- **位置 PID**: Kp=0.8, Ki=0.05, Kd=0.3 — 外环，生成目标速度

### 定点移动策略

1. 计算目标方位角 `target_heading = atan2(dx, dy)`
2. 航向误差 > 15° 时原地转向
3. 对准后，位置 PID → 目标速度 → 速度 PID → 推力输出
4. 距离 < 0.1 m 判定到达

### 画圆轨迹策略

- 目标点沿圆周运动 (参数方程)
- 跟踪切线方向 + 横向偏差修正 (cross-track error)
- 目标速度 = r × ω

## 通信架构

```
control_node                    sim_bridge
┌──────────┐    sim_thrust     ┌───────────┐
│  PID     │ ───────────────→  │  物理引擎  │
│  控制器  │                   │  欧拉积分  │
│          │ ←── sim_dvl ────  │  阻力模型  │
│          │ ←── sim_imu ────  │  扰动注入  │
└──────────┘                   └───────────┘
      ↓                              ↓
  终端交互                      终端打印
  (moveto/cruise/circle)        (坐标/速度/航向)
```
