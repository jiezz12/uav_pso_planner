/**
 * @file offboard_trigger_node.cpp
 * @brief 自动切换 PX4 Offboard 模式并解锁的辅助节点
 * @details 该节点仅负责服务调用 (SetMode, Arming)，不发布 Setpoints。
 *          因此，必须配合 pso_planner_node (或并未发布 setpoint 的其他节点) 一起使用。
 */

#include <ros/ros.h>
#include <mavros_msgs/CommandBool.h>
#include <mavros_msgs/SetMode.h>
#include <mavros_msgs/State.h>

mavros_msgs::State current_state;

void state_cb(const mavros_msgs::State::ConstPtr& msg){
    current_state = *msg;
}

int main(int argc, char **argv)
{
    ros::init(argc, argv, "offboard_trigger_node");
    ros::NodeHandle nh;

    ros::Subscriber state_sub = nh.subscribe<mavros_msgs::State>
            ("mavros/state", 10, state_cb);
    ros::ServiceClient arming_client = nh.serviceClient<mavros_msgs::CommandBool>
            ("mavros/cmd/arming");
    ros::ServiceClient set_mode_client = nh.serviceClient<mavros_msgs::SetMode>
            ("mavros/set_mode");

    // 等待连接
    ros::Rate rate(20.0);
    ROS_INFO("Waiting for FCU connection...");
    while(ros::ok() && !current_state.connected){
        ros::spinOnce();
        rate.sleep();
    }
    ROS_INFO("FCU Connected!");

    mavros_msgs::SetMode offb_set_mode;
    offb_set_mode.request.custom_mode = "OFFBOARD";

    mavros_msgs::CommandBool arm_cmd;
    arm_cmd.request.value = true;

    ros::Time last_request = ros::Time::now();

    //ROS_INFO("WARNING: Before this node switches mode, make sure 'pso_planner_node' is running and publishing setpoints.");
    //ROS_INFO("Waiting 5 seconds before attempting switch...");
    //ros::Duration(5.0).sleep(); // 给其他节点一点启动时间

    while(ros::ok()){
        // 1. 尝试切换到 OFFBOARD
        if( current_state.mode != "OFFBOARD" &&
            (ros::Time::now() - last_request > ros::Duration(5.0))){
            ROS_INFO("Attempting to switch to OFFBOARD mode...");
            if( set_mode_client.call(offb_set_mode) &&
                offb_set_mode.response.mode_sent){
                ROS_INFO("Offboard enabled");
            } else {
                ROS_WARN("Failed to set OFFBOARD (Make sure setpoints are being published!)");
            }
            last_request = ros::Time::now();
        } 
        // 2. 尝试解锁 (Arm) - 仅在已经是 Offboard 模式下尝试，或者顺序尝试
        else {
            if( !current_state.armed &&
                (ros::Time::now() - last_request > ros::Duration(5.0))){
                ROS_INFO("Attempting to ARM vehicle...");
                if( arming_client.call(arm_cmd) &&
                    arm_cmd.response.success){
                    ROS_INFO("Vehicle armed");
                } else {
                    ROS_WARN("Failed to ARM");
                }
                last_request = ros::Time::now();
            }
        }

        // 如果已经满足条件，可以减少 log 频率
        if (current_state.mode == "OFFBOARD" && current_state.armed) {
             ROS_INFO_THROTTLE(10.0, "System is OFFBOARD and ARMED. Monitoring...");
        }

        ros::spinOnce();
        rate.sleep();
    }

    return 0;
}
