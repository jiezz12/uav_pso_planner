# UAV PSO Planner

这是一个基于粒子群优化算法 (PSO) 的无人机路径规划功能包。它能够在模拟的复杂地形环境中，规划出一条从起点到终点的无碰撞、平滑路径，并通过 MAVROS 控制无人机飞行。

## 功能特点
- **三维路径规划**：在三维空间中寻找最优路径。
- **地形避障**：内置模拟地形生成与简单的避障检测。
- **MAVROS 接口兼容**：直接订阅 UAV 位置并发布控制指令。
- **平滑性优化**：代价函数包含平滑项，避免急转弯。

## 依赖项
- ROS Noetic (或其他版本)
- MAVROS (`mavros`, `mavros_msgs`)
- Geometry Msgs
- Eigen3

## 编译方法
```bash
cd ~/catkin_ws  # 进入你的工作空间
catkin_make
source devel/setup.bash
```

## 使用说明

### 1. 一键启动 (One-Step Launch)
现在的 Launch 文件集成了路径规划与自动起飞功能。
```bash
roslaunch uav_pso_planner pso_planner.launch
```
**启动流程：**
1.  **`pso_planner_node`** 启动，根据当前位置规划路径，并开始持续发布 `/mavros/setpoint_position/local`。
2.  **`offboard_trigger_node`** 启动，等待 5 秒以确保规划器就绪。
3.  **模式切换**：检测到 Setpoint 数据流后，自动将 PX4 切换至 `OFFBOARD` 模式并 `ARM` (解锁)。
4.  **执行飞行**：无人机起飞并沿着 PSO 规划的路径飞行。

### 2. (可选) 手动分步启动
如果你想调试或手动控制起飞，可以分别运行节点（不推荐）：
```bash
# 终端 1: 启动规划器 (只发指令，不起飞)
rosrun uav_pso_planner pso_planner_node

# 终端 2: 启动触发器 (负责切模式和解锁)
rosrun uav_pso_planner offboard_trigger_node
```

### 3. 初始位置与目标点 (Initial Position & Goal)
**Q: 我是否需要明确初始位置？**
**A: 不需要手动指定。** 
程序启动时会自动监听 `/mavros/local_position/pose` 话题来获取无人机的当前位置作为**起点**。
- 如果能在 2 秒内接收到 UAV 位置，则使用该位置作为起点。
- 如果未接收到位置信息（例如未连接飞控），则默认起点为 `(0, 0, 5)`。

**目标点配置：**
目前目标点在代码中**硬编码**为 `(80, 80, 20)`。
如果需要修改目标点，请编辑 `src/pso_planner_node.cpp` 中的 `main` / `PlannerNode::run` 函数：
```cpp
// 目标：飞到 (80, 80, 20)
Eigen::Vector3d goal(80, 80, 20); 
```
修改后需重新编译。

### 4. 速度限制 (Velocity Limits)
**Q: 有没有限制速度？**
**A: 规划器本身不直接控制速度，而是发布位置期望值 (Setpoints)。**
- 规划器生成的只是空间中的航点（Waypoints）。
- 节点会根据无人机与当前航点的距离（当前阈值为 1.0m）判断是否切换到下一个航点。
- **实际飞行速度**完全取决于飞控（PX4/ArduPilot）内部的参数设置（如 `MPC_XY_VEL_MAX`）。规划器只是告诉飞机“去哪里”，飞得“多快”由飞控决定。

### 5. 话题接口 (Topics)

**订阅 (Subscribed Topics):**
- `/mavros/local_position/pose` (`geometry_msgs/PoseStamped`): 获取无人机实时位置。

**发布 (Published Topics):**
- `/uav/pso_path` (`nav_msgs/Path`): 发布规划好的完整路径，可在 RViz 中显示。
- `/mavros/setpoint_position/local` (`geometry_msgs/PoseStamped`): 发送给飞控的目标位置指令。

## 参数调整
目前主要参数在 `src/pso_planner_node.cpp` 中定义，修改需重新编译：

- **搜索范围**：`min_x_`, `max_x_`, `min_z_` 等（默认 z 轴高度限制 5m - 50m）。
- **航点数量**：`num_waypoints_` (默认为 8 个中间点)。
- **粒子群参数**：粒子数量、迭代次数等。
