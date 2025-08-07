/**
 * ============================================================================
 *  File        : tiago_move_node_A.cpp
 *  Package     : tiago_move
 *  Author      : [Ziyi Yu]
 *  Date        : [June 2025]
 *  Description : 
 *    This ROS node navigates the TIAGo robot from its current position to 
 *    a predefined goal near Table A using the move_base action server.
 *
 *    Key Features:
 *      - Reads goal waypoint (x, y, yaw) from ROS parameter: /waypoint_table_A
 *      - Constructs and sends a MoveBaseGoal to the move_base action server
 *      - Waits for the robot to arrive at the target location and reports result
 *
 *  Inputs:
 *      - /waypoint_table_A (std::vector<double>): [x, y, yaw] goal coordinates
 *      - TF frame: The goal pose is defined in the "map" frame
 *
 *  Outputs:
 *      - Sends navigation goal to /move_base (move_base_msgs/MoveBaseAction)
 *      - Logs navigation outcome (success or failure) to ROS console
 *
 *  Usage:
 *      rosrun tiago_move tiago_move_node_A 
 *
 * ============================================================================
 */
#include <ros/ros.h>
#include <move_base_msgs/MoveBaseAction.h>
#include <actionlib/client/simple_action_client.h>
#include <geometry_msgs/Quaternion.h>
#include <tf/transform_datatypes.h>
#include <vector>

typedef actionlib::SimpleActionClient<move_base_msgs::MoveBaseAction> MoveBaseClient;

move_base_msgs::MoveBaseGoal createGoal(double x, double y, double yaw)
{
    move_base_msgs::MoveBaseGoal goal;
    goal.target_pose.header.frame_id = "map";
    goal.target_pose.header.stamp = ros::Time::now();
    goal.target_pose.pose.position.x = x;
    goal.target_pose.pose.position.y = y;
    goal.target_pose.pose.orientation = tf::createQuaternionMsgFromYaw(yaw);
    return goal;
}

int main(int argc, char** argv)
{
    ros::init(argc, argv, "navigate_to_table_a");
    ros::NodeHandle nh;
    ros::AsyncSpinner spinner(1);
    spinner.start();

    MoveBaseClient ac("move_base", true);
    ROS_INFO("Waiting for move_base action server...");
    ac.waitForServer();

    std::vector<double> waypoint_A;
    if (!nh.getParam("waypoint_table_A", waypoint_A) || waypoint_A.size() != 3) {
        ROS_ERROR("Failed to load waypoint_table_A");
        return -1;
    }

    ROS_INFO("Navigating to Table A...");
    ac.sendGoal(createGoal(waypoint_A[0], waypoint_A[1], waypoint_A[2]));
    ac.waitForResult();

    if (ac.getState() == actionlib::SimpleClientGoalState::SUCCEEDED) {
        ROS_INFO("Reached Table A successfully.");
    } else {
        ROS_ERROR("Failed to reach Table A.");
        return -1;
    }

    return 0;
}
