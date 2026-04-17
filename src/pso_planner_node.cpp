/**
 * @file pso_planner_node.cpp
 * @brief Improved PSO for UAV Path Planning in Complex Terrain (ROS + PX4)
 * @date 2026-01-31
 */

#include <ros/ros.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/Point.h>
#include <nav_msgs/Path.h>
#include <visualization_msgs/Marker.h>
#include <std_msgs/ColorRGBA.h>
#include <mavros_msgs/CommandBool.h>
#include <mavros_msgs/SetMode.h>
#include <mavros_msgs/State.h>
#include <vector>
#include <cmath>
#include <random>
#include <limits>
#include <algorithm>
#include <Eigen/Dense>
#include <opencv2/opencv.hpp>

// ==========================================
// 1. 地形与环境模拟模块
// ==========================================
class Environment {
private:
    cv::Mat heightmap_;
    double resolution_; // m/pixel (每个像素代表多少米)
    double max_height_; // 图片255对应的最高物理高度(米)
    double origin_x_;   // 图片右上角对应世界坐标的 x(m)
    double origin_y_;   // 图片右上角对应世界坐标的 y(m)
    
    double offset_x_;   // MAVROS -> Gazebo X轴偏移量
    double offset_y_;   // MAVROS -> Gazebo Y轴偏移量

public:
    Environment() {
        // 读取灰度图，0=纯黑最低，255=纯白最高
        std::string map_path = "/home/hsj/H_ws/src/uav_pso_planner/maps/highmap1.png";
        heightmap_ = cv::imread(map_path, cv::IMREAD_GRAYSCALE | cv::IMREAD_ANYDEPTH);
        
        if (heightmap_.empty()) {
            ROS_ERROR("Failed to load heightmap image from: %s", map_path.c_str());
            // 如果加载失败，创建一个 500x500 的纯黑伪图，避免程序崩溃
            heightmap_ = cv::Mat::zeros(500, 500, CV_8UC1);
        } else {
            ROS_INFO("Successfully loaded heightmap size: %d x %d", heightmap_.cols, heightmap_.rows);
        }

        // ================= 参数配置区 =================
        // 这里需要你根据 Gazebo 地形缩放比例进行调整
        resolution_ = 129.0 / 474.0;  // 物理尺寸(129米) / 像素尺寸(474像素) ≈ 0.272 米/像素
        max_height_ = 20.0; // 纯白(255)对应的屋顶或山峰最大高度为 40 米
        
        // 我们假设图片正中心位置对应的世界坐标是 (0, 0)
        // 这个偏移量用来把物理(x,y) 转换到 图片(u,v) 
        origin_x_ = (heightmap_.cols / 2.0) * resolution_;
        origin_y_ = (heightmap_.rows / 2.0) * resolution_;
        
        // [新增] Gazebo与PX4起飞点的坐标系偏移
        // 例如无人机在Gazebo在(-41.3, -59.79), 但PX4局部坐标系中为(0,0)
        offset_x_ = -40.8;
        offset_y_ = -59.79;
        
    }

    // 根据 (x, y) 查表返回高度 z (引入双线性插值与 16-bit 支持)
    double getTerrainHeight(double x, double y) {
        if (heightmap_.empty()) return 0.0;

        // [坐标转换] 把无人机的 Local 坐标映射回 Gazebo 真实坐标去查图片
        double gazebo_x = x + offset_x_;
        double gazebo_y = y + offset_y_;

        // 计算精确的浮点数像素坐标
        double u_exact = (gazebo_x + origin_x_) / resolution_;
        double v_exact = (origin_y_ - gazebo_y) / resolution_; 

        // 获取左上角像素整数索引
        int u = std::floor(u_exact);
        int v = std::floor(v_exact);

        // 越界检查 (留出 1 个像素宽度的 buffer 给插值计算)
        if (u < 0 || u >= heightmap_.cols - 1 || v < 0 || v >= heightmap_.rows - 1) {
            return 0.0; 
        }
        
        // 计算小数部分的偏移 [0.0 ~ 1.0]
        double du = u_exact - u;
        double dv = v_exact - v;

        // 动态判断是 8位图片 还是 16位高精度图片 (Gazebo DEM 常用 16-bit)
        double max_pixel_val = (heightmap_.depth() == CV_16U) ? 65535.0 : 255.0;

        // 定义一个 lambda 读取归一化的高度倍率
        auto get_ratio = [&](int row, int col) {
            if (heightmap_.depth() == CV_16U) {
                return heightmap_.at<uint16_t>(row, col) / max_pixel_val;
            } else {
                return heightmap_.at<uchar>(row, col) / max_pixel_val;
            }
        };

        // 读取周边四个像素的归一化高度
        double h00 = get_ratio(v, u);       // 左上
        double h10 = get_ratio(v, u + 1);   // 右上
        double h01 = get_ratio(v + 1, u);   // 左下
        double h11 = get_ratio(v + 1, u + 1); // 右下

        // 双线性插值 (Bilinear Interpolation) 获取极其平滑的过渡高度
        double top_interp = h00 * (1.0 - du) + h10 * du;
        double bottom_interp = h01 * (1.0 - du) + h11 * du;
        double final_ratio = top_interp * (1.0 - dv) + bottom_interp * dv;

        // 映射到指定的最高物理高度
        double terrain_h = final_ratio * max_height_;

        // --- 起点/终点推平逻辑（确保起飞安全） ---
        double dist_start = std::sqrt(x * x + y * y); // 局部起点 (0,0)
        // 计算目标点在 Local 坐标系的坐标: Gazebo目标 - 起飞偏移量
        double goal_loc_x = 60.9 - offset_x_;
        double goal_loc_y = 31.02 - offset_y_;
        double dist_goal = std::sqrt(pow(x - goal_loc_x, 2) + pow(y - goal_loc_y, 2));
        double factor = 1.0;
        if (dist_start < 10.0) factor = std::min(factor, std::max(0.0, (dist_start - 5.0) / 5.0));
        if (dist_goal < 10.0)  factor = std::min(factor, std::max(0.0, (dist_goal - 5.0) / 5.0));
        
        return terrain_h * factor;
    }

    // 返回线段的碰撞代价值（考虑侵入深度）。如果完全没有碰撞，返回0.0。
    // 引入侵入深度梯度，使得 PSO 能够感知自己是在“死胡同”深处还是悬崖边缘，从而快速逃离碰撞
    double getCollisionCost(const Eigen::Vector3d& p1, const Eigen::Vector3d& p2, double safe_dist = 2.0) {
        double dist = (p2 - p1).norm();
        int steps = std::max(5, (int)(dist / 0.5)); // 每 0.5 米检查一次以防漏过尖刺
        
        double cost = 0.0;
        double inflation_r = 1.0; // 膨胀半径（米），无人机在此半径内的所有地形最高点都作为安全参考

        for (int i = 0; i <= steps; ++i) {
            double alpha = (double)i / steps;
            Eigen::Vector3d p = p1 * (1.0 - alpha) + p2 * alpha;
            
            // 通过扫描周围一个圆形/方形区域，寻找最高的地形，变相实现三维膨胀
            double max_terrain_h = 0.0;
            for(double dx : {-inflation_r, 0.0, inflation_r}) {
                for(double dy : {-inflation_r, 0.0, inflation_r}) {
                    max_terrain_h = std::max(max_terrain_h, getTerrainHeight(p.x() + dx, p.y() + dy));
                }
            }
            
            // 考虑垂直和水平的双重膨胀半径
            if (p.z() < max_terrain_h + safe_dist) {
                // 如果撞山，累加基础巨大惩罚(10000) 和 深度梯度惩罚(侵入越深，惩罚越大)
                cost += 10000.0 + 5000.0 * (max_terrain_h + safe_dist - p.z()); 
            }
        }
        return cost;
    }
};

// 2. 粒子类定义
// ==========================================
struct Particle {
    // 每一个粒子代表一条完整的路径（不含起点和终点）
    // layout: [x1, y1, z1, x2, y2, z2, ... xn, yn, zn]
    std::vector<double> position;
    std::vector<double> velocity;
    
    std::vector<double> best_position; // pBest
    double best_fitness;
    double current_fitness;

    Particle(int dim) {
        position.resize(dim);
        velocity.resize(dim);
        best_position.resize(dim);
        best_fitness = std::numeric_limits<double>::max();
        current_fitness = std::numeric_limits<double>::max();
    }
};

// ==========================================
// 3. 改进粒子群规划器核心
// ==========================================
class PSOPlanner {
private:
    Environment env_;
    int num_waypoints_; // 中间航点数量
    int dim_;           // 搜索维度 = num_waypoints * 3
    int particle_num_;
    int max_iter_;
    
    // 规划的起点和终点
    Eigen::Vector3d start_pt_;
    Eigen::Vector3d goal_pt_;

    // 搜索边界
    double min_x_, max_x_, min_y_, max_y_, min_z_, max_z_;

    std::vector<Particle> particles_;
    std::vector<double> global_best_pos_; // gBest
    double global_best_fitness_;

    // 随机数引擎
    std::mt19937 rng_;

public:
    PSOPlanner(int n_waypoints, int p_num, int iter) 
        : num_waypoints_(n_waypoints), particle_num_(p_num), max_iter_(iter) {
        
        dim_ = num_waypoints_ * 3;
        global_best_fitness_ = std::numeric_limits<double>::max();
        
        // 设置搜索区域 (根据实际场景调整)
        min_x_ = -10; max_x_ = 120;
        min_y_ = -10; max_y_ = 120;
        // 把最高飞行限制放宽到 50m，从而允许无人机通过“爬升”飞越地形，
        // 否则如果地形像长城一样横挡在中间而你死卡10m高度，它除了撞死穿模之外别无选择
        min_z_ = 5;   max_z_ = 13; // 飞行高度限制

        std::random_device rd;
        rng_ = std::mt19937(rd());
    }

    void setStartGoal(Eigen::Vector3d start, Eigen::Vector3d goal) {
        start_pt_ = start;
        goal_pt_ = goal;
    }

    // 初始化粒子群
    void initSwarm() {
        particles_.clear();
        global_best_fitness_ = std::numeric_limits<double>::max();
        global_best_pos_.resize(dim_);

        std::uniform_real_distribution<double> dist_x(min_x_, max_x_);
        std::uniform_real_distribution<double> dist_y(min_y_, max_y_);
        std::uniform_real_distribution<double> dist_z(min_z_, max_z_);
        
        std::uniform_real_distribution<double> noise(-1.0, 1.0); // 居中且适当范围的随机扰动

        for(int i=0; i<particle_num_; ++i) {
            Particle p(dim_);
            for(int j=0; j<num_waypoints_; ++j) {
                // 简单的线性插值作为初始猜测 + 随机扰动
                double alpha = (double)(j+1) / (num_waypoints_ + 1);
                
                // 为了让算法迅速发现“最短路径”，我们让第一个粒子成为无噪音的绝对直线，其他粒子进行探索
                if (i == 0) {
                    p.position[3*j + 0] = start_pt_.x() + (goal_pt_.x() - start_pt_.x()) * alpha;
                    p.position[3*j + 1] = start_pt_.y() + (goal_pt_.y() - start_pt_.y()) * alpha;
                    p.position[3*j + 2] = start_pt_.z() + (goal_pt_.z() - start_pt_.z()) * alpha + 10.0; // 预先拔高10米避免一开始就撞山
                } else {
                    p.position[3*j + 0] = start_pt_.x() + (goal_pt_.x() - start_pt_.x()) * alpha + noise(rng_) * 20.0;
                    p.position[3*j + 1] = start_pt_.y() + (goal_pt_.y() - start_pt_.y()) * alpha + noise(rng_) * 20.0;
                    p.position[3*j + 2] = start_pt_.z() + (goal_pt_.z() - start_pt_.z()) * alpha + noise(rng_) * 15.0 + 10.0; 
                }
                
                // 初始速度
                p.velocity[3*j + 0] = noise(rng_) * 2.0;
                p.velocity[3*j + 1] = noise(rng_) * 2.0;
                p.velocity[3*j + 2] = noise(rng_) * 2.0;
            }
            p.best_position = p.position;
            p.best_fitness = calculateFitness(p.position);
            
            // 更新全局最优
            if(p.best_fitness < global_best_fitness_) {
                global_best_fitness_ = p.best_fitness;
                global_best_pos_ = p.position;
            }
            particles_.push_back(p);
        }
    }

    // 代价函数 (Fitness Function) - 越小越好
    double calculateFitness(const std::vector<double>& path_flat) {
        double total_cost = 0.0;
        
        std::vector<Eigen::Vector3d> waypoints;
        waypoints.push_back(start_pt_);
        for(int i=0; i<num_waypoints_; ++i) {
            waypoints.push_back(Eigen::Vector3d(path_flat[3*i], path_flat[3*i+1], path_flat[3*i+2]));
        }
        waypoints.push_back(goal_pt_);

        // 1. 路径长度代价 (Length Cost)
        double length_cost = 0.0;
        for(size_t i=0; i<waypoints.size()-1; ++i) {
            length_cost += (waypoints[i+1] - waypoints[i]).norm();
        }

        // 2. 障碍物与地形碰撞代价 (Collision Cost)
        double collision_cost = 0.0;
        for(size_t i=0; i<waypoints.size()-1; ++i) {
            collision_cost += env_.getCollisionCost(waypoints[i], waypoints[i+1]);
        }

        // 3. 平滑度代价 (Smoothness Cost) - 惩罚急转弯
        double smooth_cost = 0.0;
        for(size_t i=1; i<waypoints.size()-1; ++i) {
            Eigen::Vector3d v1 = (waypoints[i] - waypoints[i-1]).normalized();
            Eigen::Vector3d v2 = (waypoints[i+1] - waypoints[i]).normalized();
            // 夹角余弦值通过点积计算，越接近1越直
            double dot = v1.dot(v2); 
            smooth_cost += (1.0 - dot) * 500.0; // [修改] 大幅增加平滑惩罚权重 (100 -> 500)
        }
        
        // 4. 航点均匀分布代价 (Uniformity Cost) - 防止航点过于密集或稀疏
        double uniform_cost = 0.0;
        double avg_dist = length_cost / (waypoints.size() - 1);
        for(size_t i=0; i<waypoints.size()-1; ++i) {
            double dist = (waypoints[i+1] - waypoints[i]).norm();
            uniform_cost += std::pow(dist - avg_dist, 2) * 50.0;
        }

        // 5. 高度变化惩罚 (Altitude Change Cost) - 极力避免无人机忽高忽低 (防止掉高度再爬升)
        double altitude_cost = 0.0;
        for(size_t i=0; i<waypoints.size()-1; ++i) {
            // 惩罚绝对的垂直位移量，迫使其尽量保持平飞
            double dz = waypoints[i+1].z() - waypoints[i].z();
            altitude_cost += std::abs(dz) * 15.0; 
        }
        // 额外严厉惩罚“V字型”轨迹：即先下降后突然爬升（不符合固定高度飞行的直觉）
        for(size_t i=1; i<waypoints.size()-1; ++i) {
            double dz1 = waypoints[i].z() - waypoints[i-1].z();
            double dz2 = waypoints[i+1].z() - waypoints[i].z();
            if (dz1 < -0.2 && dz2 > 0.2) {
                altitude_cost += 800.0; // 给予高额惩罚，杜绝凹坑轨迹
            }
            // 惩罚垂直方向的剧烈加速度(高度折线突变)
            altitude_cost += std::abs(dz2 - dz1) * 30.0;
        }

        // 权重分配：综合平滑和启发式的改进
        total_cost = 5.0 * length_cost + 1.0 * collision_cost + 2.0 * smooth_cost + 1.0 * uniform_cost + 1.0 * altitude_cost;
        return total_cost;
    }

    // 执行优化
    std::vector<Eigen::Vector3d> optimize() {
        initSwarm();

        double w_max = 0.9;
        double w_min = 0.4;
        double c1 = 2.0;
        double c2 = 2.0;

        std::uniform_real_distribution<double> r_dist(0.0, 1.0);

        for(int t=0; t<max_iter_; ++t) {
            // [改进点]: 自适应权重策略
            // 随着迭代进行，w 线性减小，从探索(Exploration)转向开发(Exploitation)
            double w = w_max - (w_max - w_min) * (double)t / max_iter_;

            for(auto& p : particles_) {
                for(int d=0; d<dim_; ++d) {
                    double r1 = r_dist(rng_);
                    double r2 = r_dist(rng_);

                    // 速度更新
                    double cognitive = c1 * r1 * (p.best_position[d] - p.position[d]);
                    double social = c2 * r2 * (global_best_pos_[d] - p.position[d]);
                    p.velocity[d] = w * p.velocity[d] + cognitive + social;

                    // 速度截断 (防止飞出)
                    p.velocity[d] = std::max(-5.0, std::min(5.0, p.velocity[d]));

                    // 位置更新
                    p.position[d] += p.velocity[d];
                }

                // 简单的边界约束处理
                for(int i=0; i<num_waypoints_; ++i) {
                    p.position[3*i+0] = std::max(min_x_, std::min(max_x_, p.position[3*i+0]));
                    p.position[3*i+1] = std::max(min_y_, std::min(max_y_, p.position[3*i+1]));
                    p.position[3*i+2] = std::max(min_z_, std::min(max_z_, p.position[3*i+2]));
                }

                // 评估适应度
                double fit = calculateFitness(p.position);
                if(fit < p.best_fitness) {
                    p.best_fitness = fit;
                    p.best_position = p.position;
                }
                if(fit < global_best_fitness_) {
                    global_best_fitness_ = fit;
                    global_best_pos_ = p.position;
                }
            }
        }

        // 还原最终路径
        std::vector<Eigen::Vector3d> final_path;
        final_path.push_back(start_pt_);
        for(int i=0; i<num_waypoints_; ++i) {
            final_path.push_back(Eigen::Vector3d(global_best_pos_[3*i], global_best_pos_[3*i+1], global_best_pos_[3*i+2]));
        }
        final_path.push_back(goal_pt_);

        // =======================
        // 后处理: 走三次 Chaikin 递角切分法平滑，生成柔和曲线控制点
        // =======================
        for(int iter=0; iter<3; ++iter) {
            std::vector<Eigen::Vector3d> smoothed_path;
            smoothed_path.push_back(final_path.front());
            for(size_t i=0; i<final_path.size()-1; ++i) {
                Eigen::Vector3d p0 = final_path[i];
                Eigen::Vector3d p1 = final_path[i+1];
                
                Eigen::Vector3d p_new1 = 0.75 * p0 + 0.25 * p1;
                Eigen::Vector3d p_new2 = 0.25 * p0 + 0.75 * p1;
                
                // [极简补丁] 防止曲线平滑时的"切角"导致轨迹陷入山体内部
                // 强行托底：确保平滑出来的中间点，最低不能低于当地地形 + 2.5米的安全高度
                p_new1.z() = std::max(p_new1.z(), env_.getTerrainHeight(p_new1.x(), p_new1.y()) + 2.5);
                p_new2.z() = std::max(p_new2.z(), env_.getTerrainHeight(p_new2.x(), p_new2.y()) + 2.5);
                
                smoothed_path.push_back(p_new1);
                smoothed_path.push_back(p_new2);
            }
            smoothed_path.push_back(final_path.back());
            final_path = smoothed_path;
        }

        return final_path;
    }
};

// ==========================================
// 4. ROS Node 主类
// ==========================================
class PlannerNode {
    ros::NodeHandle nh_;
    ros::Publisher path_pub_;
    ros::Publisher setpoint_pub_;
    ros::Publisher terrain_pub_;
    ros::Subscriber current_pose_sub_;
    

    geometry_msgs::PoseStamped current_pose_;
    bool has_pose_ = false;

    // --- OFFBOARD State & Clients ---
    mavros_msgs::State current_state_;
    bool has_state_ = false;
    ros::Subscriber state_sub_;
    ros::ServiceClient arming_client_;
    ros::ServiceClient set_mode_client_;


public:
    PlannerNode() {
        ros::NodeHandle private_nh("~");
        
// 话题通信
        path_pub_ = nh_.advertise<nav_msgs::Path>("/uav/pso_path", 1);
        setpoint_pub_ = nh_.advertise<geometry_msgs::PoseStamped>("/mavros/setpoint_position/local", 10);
        terrain_pub_ = nh_.advertise<visualization_msgs::Marker>("/uav/terrain_marker", 1, true);
        current_pose_sub_ = nh_.subscribe<geometry_msgs::PoseStamped>("/mavros/local_position/pose", 10, &PlannerNode::poseCallback, this);

        // --- OFFBOARD Setup ---
        state_sub_ = nh_.subscribe<mavros_msgs::State>("/mavros/state", 10, &PlannerNode::stateCallback, this);
        arming_client_ = nh_.serviceClient<mavros_msgs::CommandBool>("/mavros/cmd/arming");
        set_mode_client_ = nh_.serviceClient<mavros_msgs::SetMode>("/mavros/set_mode");
    }


    void publishTerrain() {
        visualization_msgs::Marker marker;
        marker.header.frame_id = "map";
        marker.header.stamp = ros::Time::now();
        marker.ns = "terrain";
        marker.id = 0;
        marker.type = visualization_msgs::Marker::CUBE_LIST;
        marker.action = visualization_msgs::Marker::ADD;

        // 设置总体大小 (每个方块代表一定的分辨率)
        double resolution = 1.0; 
        marker.scale.x = resolution;
        marker.scale.y = resolution;
        marker.scale.z = resolution; 

        // 透明度和颜色
        marker.color.a = 0.6; // 透明度
        marker.color.r = 0.8;
        marker.color.g = 0.7;
        marker.color.b = 0.5;

        Environment env;
        // 采样范围根据 PSO 的范围来定 (假设是 x:-10~100, y:-10~100)
        // 放大 RViz 的范围，以完整囊括 Local起点(0,0) 到 Local终点(102, 90)
        for (double x = -10.0; x <= 120.0; x += resolution) {
            for (double y = -10.0; y <= 120.0; y += resolution) {
                double h = env.getTerrainHeight(x, y);
                // 去掉完全平坦高度的显示，避免满屏都是方块，只渲染高于 0.5 的部分
                if (h > 0.5) {
                    geometry_msgs::Point p;
                    // 为了让用户在RViz中直观看到这是“连着地面的山体”而不是空中薄壳
                    // 我们可以把每一个位置画为多层叠放的小方块，或者画长圆柱，这里我们画实心长方体
                    p.x = x;
                    p.y = y;

                    std_msgs::ColorRGBA color;
                    color.a = 0.7;
                    color.r = std::min(1.0, h / 80.0);
                    color.g = std::max(0.0, 1.0 - (h / 80.0));
                    color.b = 0.2;
                    
                    // 用多层采样堆叠出实心山体效果
                    for(double hz = marker.scale.z / 2.0; hz <= h; hz += marker.scale.z) {
                        p.z = hz;
                        marker.points.push_back(p);
                        marker.colors.push_back(color);
                    }
                }
            }
        }
        terrain_pub_.publish(marker);
        ROS_INFO("Terrain visualization published.");
    }

    
    void poseCallback(const geometry_msgs::PoseStamped::ConstPtr& msg) {
        current_pose_ = *msg;
        has_pose_ = true;
    }

    void stateCallback(const mavros_msgs::State::ConstPtr& msg) {
        current_state_ = *msg;
        has_state_ = true;
    }


    void run() {
        // 等待连接
        ROS_INFO("Waiting for UAV connection / local position...");
        
        // 简单的示例逻辑：等待一小段时间，如果没连接，就使用默认起点
        int retries = 0;
        while(ros::ok() && !has_pose_ && retries < 20) {
            ros::spinOnce();
            ros::Duration(0.1).sleep();
            retries++;
        }
        
        // 设定起点 (当前位置) 和 终点 (目标位置)
        Eigen::Vector3d start(0, 0, 0); // 默认起点，如果没有接收到位置信息
        if (has_pose_) {
            ROS_INFO("UAV Position Received: [%.2f, %.2f, %.2f]", 
                current_pose_.pose.position.x, current_pose_.pose.position.y, current_pose_.pose.position.z);
            start = Eigen::Vector3d(current_pose_.pose.position.x, current_pose_.pose.position.y, current_pose_.pose.position.z);
        } else {
            ROS_WARN("No UAV position received, using default start (0,0,5).");
        }
        
        // 目标：飞到 (80, 80, 20)
        Eigen::Vector3d goal(101.7, 90.8, 0.5); 

        // 设置 PSO 参数: 
        // [修改] 增加点位数量(8->15)和平滑权重，迭代次数增加，使轨迹更柔和
        ROS_INFO("Initializing PSO Planner...");
        PSOPlanner planner(8, 100, 200);
        planner.setStartGoal(start, goal);

        publishTerrain(); // 发布地形可视化
        ROS_INFO("Start Planning...");
        std::vector<Eigen::Vector3d> path_points = planner.optimize();
        ROS_INFO("Planning Finished! Path size: %lu", path_points.size());

        // [修复点]: 解决螺旋桨转但不起飞的问题
        // 因为直接给定一个偏斜的设定点会导致无人机在地面产生倾斜姿态角，而姿态不平会触发 PX4 的地面安全锁，降低油门导致飞不起来。
        // 修正：在初始地面点之后，强行插入一个“纯垂直向上”的正上方起飞点。
        if (path_points.size() > 0) {
            Eigen::Vector3d takeoff_pt = path_points[0];
            takeoff_pt.z() += 2.5; // 在当前 X, Y 坐标原地抬高拔升 2.5 米
            path_points.insert(path_points.begin() + 1, takeoff_pt);
        }

        publishPath(path_points);
        
        // [修改] 轨迹跟踪逻辑优化：线性插值平滑 + 速度控制 + 偏航角(Yaw)设定
        // 不再直接发送离散航点，而是根据在这里设定的速度进行平滑移动
        ros::Rate rate(20.0);
        

        // --- 准备 OFFBOARD 切换所需 ---
        mavros_msgs::SetMode offb_set_mode;
        offb_set_mode.request.custom_mode = "OFFBOARD";
        mavros_msgs::CommandBool arm_cmd;
        arm_cmd.request.value = true;
        ros::Time last_request = ros::Time::now();

        size_t current_idx = 0;
        double waypoint_threshold = 1.5;

        // [关键] PX4 要求在切入 OFFBOARD 之前，必须在流中预发一段时间的点
        ROS_INFO("Sending initial setpoints to allow OFFBOARD switch...");
        geometry_msgs::PoseStamped init_target;
        init_target.header.stamp = ros::Time::now();
        init_target.header.frame_id = "map";
        init_target.pose.position.x = path_points[0].x();
        init_target.pose.position.y = path_points[0].y();
        init_target.pose.position.z = path_points[0].z();
        init_target.pose.orientation = current_pose_.pose.orientation;
        for(int i = 100; ros::ok() && i > 0; --i) {
            setpoint_pub_.publish(init_target);
            ros::spinOnce();
            rate.sleep();
        }

        ROS_INFO("Starting Execution & Offboard Control Loop...");
        
        while(ros::ok()) {

            // 发布轨迹可视化
            publishPath(path_points);


            // --- 尝试切换 OFFBOARD 和 ARM (仅在未到达终点时执行) ---
            if (current_idx < path_points.size()) {
                if (current_state_.mode != "OFFBOARD" && (ros::Time::now() - last_request > ros::Duration(5.0))) {
                    ROS_INFO("Attempting to switch to OFFBOARD mode...");
                    if( set_mode_client_.call(offb_set_mode) && offb_set_mode.response.mode_sent) {
                        ROS_INFO("Offboard enabled");
                    }
                    last_request = ros::Time::now();
                } else if (current_state_.mode == "OFFBOARD" && !current_state_.armed && (ros::Time::now() - last_request > ros::Duration(5.0))) {
                    ROS_INFO("Attempting to ARM vehicle...");
                    if (arming_client_.call(arm_cmd) && arm_cmd.response.success) {
                        ROS_INFO("Vehicle armed");
                    }
                    last_request = ros::Time::now();
                }
            }

            // 如果有位置信息，判断是否到达当前航点
            if (has_pose_ && current_idx < path_points.size()) {
                double dist = std::sqrt(
                    std::pow(current_pose_.pose.position.x - path_points[current_idx].x(), 2) + 
                    std::pow(current_pose_.pose.position.y - path_points[current_idx].y(), 2) + 
                    std::pow(current_pose_.pose.position.z - path_points[current_idx].z(), 2)
                );
                
                if (dist < waypoint_threshold) {
                    ROS_INFO("Reached waypoint %lu", current_idx);
                    current_idx++;
                }
            }

            // 发送控制指令给 PX4
            if (current_idx >= path_points.size()) {
                // 如果已经到达终点，切换到自动降落模式
                if (current_state_.mode != "AUTO.LAND") {
                    mavros_msgs::SetMode land_set_mode;
                    land_set_mode.request.custom_mode = "AUTO.LAND";
                    if (set_mode_client_.call(land_set_mode) && land_set_mode.response.mode_sent) {
                        ROS_INFO("Destination reached! Switched to AUTO.LAND mode.");
                    }
                }
            } else {
                // 还未到达终点，继续发送下一个航点
                geometry_msgs::PoseStamped target;
                target.header.stamp = ros::Time::now();
                target.header.frame_id = "map"; // 或 local_origin
                target.pose.position.x = path_points[current_idx].x();
                target.pose.position.y = path_points[current_idx].y();
                target.pose.position.z = path_points[current_idx].z();
                
                // 保持起飞偏航角
                target.pose.orientation = current_pose_.pose.orientation; 

                setpoint_pub_.publish(target);
            }
            
            ros::spinOnce();
            rate.sleep();
        }
    }

    void publishPath(const std::vector<Eigen::Vector3d>& points) {
        nav_msgs::Path path_msg;
        path_msg.header.stamp = ros::Time::now();
        path_msg.header.frame_id = "map"; // 需与 MAVROS 设置一致

        for(const auto& pt : points) {
            geometry_msgs::PoseStamped pose;
            pose.pose.position.x = pt.x();
            pose.pose.position.y = pt.y();
            pose.pose.position.z = pt.z();
            pose.pose.orientation.w = 1.0;
            path_msg.poses.push_back(pose);
        }
        path_pub_.publish(path_msg);
    }
};

int main(int argc, char** argv) {
    ros::init(argc, argv, "pso_planner_node");
    PlannerNode node;
    node.run();
    return 0;
}
