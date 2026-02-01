/**
 * @file pso_planner_node.cpp
 * @brief Improved PSO for UAV Path Planning in Complex Terrain (ROS + PX4)
 * @date 2026-01-31
 */

#include <ros/ros.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/Point.h>
#include <nav_msgs/Path.h>
#include <vector>
#include <cmath>
#include <random>
#include <limits>
#include <algorithm>
#include <Eigen/Dense>

// ==========================================
// 1. 地形与环境模拟模块
// ==========================================
class Environment {
public:
    // 模拟读取 DEM 数字高程模型
    // 返回指定 (x, y) 处的地面高度 z
    double getTerrainHeight(double x, double y) {
        // [用户需替换]: 这里用数学公式模拟一个复杂地形
        // 例如：几个高斯山峰 + 波浪
        double h1 = 10.0 * exp(-(pow(x - 20, 2) + pow(y - 20, 2)) / 100.0); // 山峰1 at (20,20)
        double h2 = 15.0 * exp(-(pow(x - 50, 2) + pow(y - 60, 2)) / 200.0); // 山峰2 at (50,60)
        double base = 2.0 * sin(x * 0.1) * cos(y * 0.1); 
        return std::max(0.0, h1 + h2 + base);
    }

    // 检查两点之间的连线是否碰撞
    // 简单离散化检查
    bool checkCollision(const Eigen::Vector3d& p1, const Eigen::Vector3d& p2, double safe_dist = 2.0) {
        double dist = (p2 - p1).norm();
        int steps = std::max(5, (int)(dist / 1.0)); // 每米检查一次
        
        for (int i = 0; i <= steps; ++i) {
            double alpha = (double)i / steps;
            Eigen::Vector3d p = p1 * (1.0 - alpha) + p2 * alpha;
            double terrain_h = getTerrainHeight(p.x(), p.y());
            
            // 如果点的高度低于 (地形高度 + 安全距离)，视为碰撞
            if (p.z() < terrain_h + safe_dist) {
                return true; 
            }
        }
        return false;
    }
};

// ==========================================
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
        min_x_ = -10; max_x_ = 100;
        min_y_ = -10; max_y_ = 100;
        min_z_ = 5;   max_z_ = 50; // 飞行高度限制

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

        for(int i=0; i<particle_num_; ++i) {
            Particle p(dim_);
            for(int j=0; j<num_waypoints_; ++j) {
                // 简单的线性插值作为初始猜测 + 随机扰动
                double alpha = (double)(j+1) / (num_waypoints_ + 1);
                p.position[3*j + 0] = start_pt_.x() + (goal_pt_.x() - start_pt_.x()) * alpha + dist_x(rng_) * 0.1;
                p.position[3*j + 1] = start_pt_.y() + (goal_pt_.y() - start_pt_.y()) * alpha + dist_y(rng_) * 0.1;
                p.position[3*j + 2] = start_pt_.z() + (goal_pt_.z() - start_pt_.z()) * alpha + dist_z(rng_) * 0.1; 
                
                // 初始速度
                p.velocity[3*j + 0] = (dist_x(rng_) - dist_x(rng_)) * 0.1;
                p.velocity[3*j + 1] = (dist_y(rng_) - dist_y(rng_)) * 0.1;
                p.velocity[3*j + 2] = (dist_z(rng_) - dist_z(rng_)) * 0.1;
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
            if(env_.checkCollision(waypoints[i], waypoints[i+1])) {
                collision_cost += 10000.0; // 巨大的惩罚
            }
        }

        // 3. 平滑度代价 (Smoothness Cost) - 惩罚急转弯
        double smooth_cost = 0.0;
        for(size_t i=1; i<waypoints.size()-1; ++i) {
            Eigen::Vector3d v1 = (waypoints[i] - waypoints[i-1]).normalized();
            Eigen::Vector3d v2 = (waypoints[i+1] - waypoints[i]).normalized();
            // 夹角余弦值通过点积计算，越接近1越直
            double dot = v1.dot(v2); 
            smooth_cost += (1.0 - dot) * 100.0; 
        }

        // 权重分配
        total_cost = 1.0 * length_cost + 1.0 * collision_cost + 0.5 * smooth_cost;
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
    ros::Subscriber current_pose_sub_;
    
    geometry_msgs::PoseStamped current_pose_;
    bool has_pose_ = false;

public:
    PlannerNode() {
        ros::NodeHandle private_nh("~");
        
        // 话题通信
        path_pub_ = nh_.advertise<nav_msgs::Path>("/uav/pso_path", 1);
        setpoint_pub_ = nh_.advertise<geometry_msgs::PoseStamped>("/mavros/setpoint_position/local", 10);
        current_pose_sub_ = nh_.subscribe<geometry_msgs::PoseStamped>("/mavros/local_position/pose", 10, &PlannerNode::poseCallback, this);
    }

    void poseCallback(const geometry_msgs::PoseStamped::ConstPtr& msg) {
        current_pose_ = *msg;
        has_pose_ = true;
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
        Eigen::Vector3d start(0, 0, 5); 
        if (has_pose_) {
            ROS_INFO("UAV Position Received: [%.2f, %.2f, %.2f]", 
                current_pose_.pose.position.x, current_pose_.pose.position.y, current_pose_.pose.position.z);
            start = Eigen::Vector3d(current_pose_.pose.position.x, current_pose_.pose.position.y, current_pose_.pose.position.z);
        } else {
            ROS_WARN("No UAV position received, using default start (0,0,5).");
        }
        
        // 目标：飞到 (80, 80, 20)
        Eigen::Vector3d goal(80, 80, 20); 

        // 设置 PSO 参数: 
        // 8个中间航点, 50个粒子, 迭代100次
        ROS_INFO("Initializing PSO Planner...");
        PSOPlanner planner(8, 50, 100);
        planner.setStartGoal(start, goal);

        ROS_INFO("Start Planning...");
        std::vector<Eigen::Vector3d> path_points = planner.optimize();
        ROS_INFO("Planning Finished! Path size: %lu", path_points.size());

        publishPath(path_points);
        
        // 简单的执行逻辑：每隔一段时间发送下一个点
        ros::Rate rate(20.0);
        size_t current_idx = 0;
        double waypoint_threshold = 1.0; 
        
        ROS_INFO("Starting Execution Loop...");
        
        while(ros::ok()) {
            // 发布轨迹可视化
            publishPath(path_points);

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
            // 如果已经到达终点，就一直发送终点位置，保持悬停
            size_t send_idx = (current_idx < path_points.size()) ? current_idx : (path_points.size() - 1);
            
            geometry_msgs::PoseStamped target;
            target.header.stamp = ros::Time::now();
            target.header.frame_id = "map"; // 或 local_origin
            target.pose.position.x = path_points[send_idx].x();
            target.pose.position.y = path_points[send_idx].y();
            target.pose.position.z = path_points[send_idx].z();
            target.pose.orientation.w = 1.0; 

            setpoint_pub_.publish(target);
            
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
