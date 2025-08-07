#ifndef GRIPPER_CONTROL_H
#define GRIPPER_CONTROL_H

#include <ros/ros.h>
#include <trajectory_msgs/JointTrajectory.h>
#include <trajectory_msgs/JointTrajectoryPoint.h>

class GripperControl {
public:
    GripperControl(ros::NodeHandle& nh);

    // open gripper
    void openGripper();

    // close gripper
    void closeGripper();

private:
    ros::Publisher gripper_pub_;
};

#endif // GRIPPER_CONTROL_H