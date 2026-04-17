# UAV PSO Planner (ROS + PX4)

这是一个基于改进粒子群优化算法 (Particle Swarm Optimization, PSO) 的无人机三维路径规划与控制功能包。专为复杂山地环境与 PX4 仿真平台 (SITL) 设计，提供实时避障、自动起飞、地形同步解析以及 RViz 3D 渲染功能。

## 🌟 核心特性 (最新更新)

1. **自动 Offboard 模式切入与全流程自动化**
   * 原本独立的 `offboard_trigger_node` 已并入主节点。
   * 启动规划器后，自动进入 `OFFBOARD` 模式并执行 `ARM` 解锁；起飞前自动插入一个原地垂直拔高航点 (Z+2.5m) 并继承当前真实偏航角(Yaw)，解决PX4地面摩擦起飞保护锁死问题。
   * **终点自动降落**：当无人机抵达目标航点后，将自动向飞控发送 `AUTO.LAND` 模式指令，实现从起飞、避障巡航、到最终着陆的全流线闭环。

2. **Gazebo Heightmap 精确地形映射 (OpenCV 16-bit)**
   * **高精度解码**：使用 `cv::IMREAD_ANYDEPTH` 支持 16-bit 灰度高程图解析，结合**双线性插值 (Bilinear Interpolation)**，计算出亚像素级别的平滑物理高度，彻底告别“楼梯状”离散地形。
   * **全局坐标系偏移补偿 (Offset)**：完美解决了 MAVROS 的 Local 原点 (0,0) 与 Gazebo World 绝对坐标 (如 `-40.8, -59.79`) 不对齐的问题。规划路径依然给 PX4 发送 Local 相对坐标，但在碰撞检测时会自动映射回 Gazebo 绝对坐标读取地形。

3. **高质量 RViz 真实感实心山体渲染**
   * 使用 `visualization_msgs::Marker::CUBE_LIST` 将地形转换为真实的 3D 点云阵列。
   * **实心重构**：从薄薄的地表单层外壳改为从地面 `Z=0` 一直向上堆叠的实心体素阵列，完美展现不可逾越的山体壁垒。结合动态高度取色(低海拔偏绿，高海拔偏红)，直观展示连绵山脉。

4. **进阶版 PSO 引擎 (避障与寻优极度强化)**
   为了解决传统 PSO 容易陷入局部最优（导致绕圈、穿模撞山）的问题，本次更新对底层算法进行了全面重构：
   * **垂直维度释放**：将搜索天花板 `max_z_` 从 10m 提高至 50m。当山体如长城般阻挡去路时，无人机不再被迫从山腹穿模，而是获得了向上拉升翻越山峰的自由度。
   * **三维膨胀半径 (Inflation Radius)**：碰撞检测不仅看无人机的中轴线，还会扫描无人机周边 `2.0m` 半径的水平范围 (`dx, dy`)，找出区域最高点，并在此之上加上 `2.0m` 的垂直安全距离 (`safe_dist`) 以抵抗下洗气流，确保机翼绝对安全。
   * **侵入深度梯度惩罚 (Gradient Penalty)**：放弃了以前非黑即白的固定碰撞罚分 `10000`。现在一旦发生碰撞，不仅有 `10000` 的基础惩罚，还会加上 `5000 * 侵入山体深度` 的梯度惩罚。这赋予了 PSO 粒子“感知深浅”的能力，引导它们迅速逃离山壁深渊。
   * **精英启发初始化 (Elite Initialization)**：在初始化成百上千漫天乱飞的粒子时，特意将 **0 号粒子** 安排为一条“预先拔高10m的绝对直线”。即便它大概率撞山，也能在迭代初期提供强大的“向两点线段靠拢”的社会参考(Global Best)，防止种群在巨大地图中发散出极其绕远的航线。
   * **拉扯权重失衡修正**：代价函数 `calculateFitness` 中，将路径长度代价 (`length_cost`) 的权重暴增至 `5.0`。在没撞山的前提下，路径就像被一根强力橡皮筋死死拉紧，最终得到一条平滑、直接、翻山越岭的最短路线。

## 🛠 依赖项 (Dependencies)

* [ROS 1](http://wiki.ros.org/noetic/Installation) (Ubuntu 20.04 / ROS Noetic 测试通过)
* [MAVROS](http://wiki.ros.org/mavros) (与 PX4 FCU 通信)
* **Eigen3** (三维向量以及矩阵运算)
* **OpenCV** (解析高程灰度图片，新增依赖)

```bash
# 如果缺少 OpenCV 则安装：
sudo apt-get install libopencv-dev ros-noetic-vision-opencv
```

## 🚀 快速使用

1. 启动你的 Gazebo 与 PX4 仿真环境 (包含对应的地形世界):
   ```bash
   roslaunch px4 posix_sitl.launch world:=<your_custom_world>
   ```
2. 启动规划器 (它将自动接管控制并发布 RViz):
   ```bash
   roslaunch uav_pso_planner pso_planner.launch
   ```

## 🗺️ 如何适配你自己的 Gazebo 世界？

1. **替换地图图片**：
   把你用于在 Gazebo 里生成地形起伏的那张灰度图 (`.png` 格式)，复制到该功能包下覆盖：
   `uav_pso_planner/maps/terrain.png`

2. **校准物理参数**：
   打开 `src/pso_planner_node.cpp` 中的 `Environment` 构造函数，将地图的分辨率和拉伸高度与你在 Gazebo model (如 `.world` 文件中 `<size>`) 里的配置对齐：
   ```cpp
   resolution_ = 0.2;  // 图片中 1 个像素代表实际物理空间多少米
   max_height_ = 40.0; // 纯白(255) 对应的物理最高高度 (米)
   ```

3. 重新编译: `catkin_make`，即可看到无人机在你的专属世界中进行完美绕山飞行！

## 📅 更新日志 (Update Log)

### **2026年4月17日 - PSO 轨迹级平滑与控制闭环深度优化**

本次更新对 PSO(粒子群) 的路径生成质量以及 `OFFBOARD` 模式的切换逻辑进行了极大幅度的改善，彻底解决了过去“航点突变”、“无效爬升 (V型谷)”以及“落地后疯狂抢夺控制权”的顽疾。

*   **轨迹平滑算法 (Chaikin Corner-Cutting)**：
    *   在 PSO 生成多边形骨架航点后，引入了三次迭代的 **B-Spline (Chaikin 递角切分法)** 进行后处理。
    *   将原本生硬的三维空间折线，柔化切割为高度平滑自然、符合无人机原生动力学 (Kinematics) 的曲线轨迹，大幅减轻了飞控追踪轨迹时的机身震荡。
*   **高阶适应度函数 (Advanced Fitness Cost) 重构**：
    *   **高度变化惩罚 (Altitude Change Cost)**：替换了过时的“绝对高度惩罚”。现在的算法极力惩罚“相对高度变换”，并对 **“先俯冲后攀升” 的 V字型轨迹施加毁灭性惩罚 (+800)**。这使得飞机在没有山体阻挡时可以完美保持原高度平飞脱困，告别莫名其妙的掉高度现象。
    *   **航点均匀分布代价 (Uniformity Cost)**：增加平方差惩罚，强迫生成的航点间距保持均匀，防止算法投机取巧将航点堆积在安全区。
    *   **大幅提高急转弯惩罚 (Smoothness Cost)**：将锐角折线的余弦夹角惩罚权重扩大了五倍（100 -> 500）。
*   **控制逻辑闭环修复**：
    *   修复了无人机到达终点并进入 `AUTO.LAND` 着陆模式后，`while` 循环依旧不断输出 `Attempting to switch to OFFBOARD mode...` 的刷屏 Bug。现在的 OFFBOARD 抢夺逻辑被严格限制在 `未到达终点 (current_idx < path_points.size())` 的阶段。

---

本项目由AI生成，仅用于学习交流，实验验证。


起点：-40.8，-59.79， 0.05
重点：60.9,31.02,0.5