
#!/usr/bin/env python3

# =============================================================================
#  File        : detection_filter_node.py
#  Package     : yolo_detection_filter
#  Author      : [Haishan Xia]
#  Date        : [July 2025]
#  Description : 
#    This ROS node filters YOLO detection results from the darknet_ros package 
#    to determine whether a target object of interest is present. It selects 
#    the **rightmost detected object** and checks if its class matches a predefined 
#    list (e.g., 'bottle', 'can').
#
#    If an interested class is detected, the node publishes True on 
#    /detected_target_ready; otherwise, it publishes False.
#
#  Subscribes:
#    - /darknet_ros/bounding_boxes (darknet_ros_msgs/BoundingBoxes):
#        List of detected object bounding boxes and classes.
#
#  Publishes:
#    - /detected_target_ready (std_msgs/Bool):
#        Boolean flag indicating whether a valid target is ready for grasping.
#
#  Parameters:
#    - INTERESTED_CLASSES: Hardcoded list of target classes (e.g., ['bottle', 'can'])
#
#  Usage:
#    rosrun yolo_detection_filter detection_filter_node.py
#
# =============================================================================


import rospy
from darknet_ros_msgs.msg import BoundingBoxes
from std_msgs.msg import Bool

# Define which object classes we are interested in
INTERESTED_CLASSES = ['bottle', 'can']

def callback(msg):
    if not msg.bounding_boxes:
        rospy.loginfo("No objects detected in the current frame.")
        pub.publish(Bool(data=False))
        return

    # Find the bounding box with the largest xmax (most right object)
    target_box = max(msg.bounding_boxes, key=lambda b: b.xmax)

    rospy.loginfo(f"Rightmost object detected: {target_box.Class} (xmax: {target_box.xmax})")

    # Check if the detected class is in the list of interested classes
    if target_box.Class in INTERESTED_CLASSES:
        rospy.loginfo(f"Class '{target_box.Class}' is in the list of interested classes.")
        rospy.loginfo("Publishing True → Entering grasping procedure.")
        pub.publish(Bool(data=True))
    else:
        rospy.loginfo(f"Class '{target_box.Class}' is NOT in the list of interested classes.")
        rospy.loginfo("Publishing False → Skipping grasp.")
        pub.publish(Bool(data=False))

def main():
    rospy.init_node('detection_filter_node')
    rospy.Subscriber('/darknet_ros/bounding_boxes', BoundingBoxes, callback)
    global pub
    pub = rospy.Publisher('/detected_target_ready', Bool, queue_size=1)
    rospy.loginfo("detection_filter_node is running...")
    rospy.spin()

if __name__ == '__main__':
    main()

