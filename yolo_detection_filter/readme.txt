roscore

# 终端 2（图像发布器）
rosrun yolo_detection_filter static_image_publisher.py

# 终端 3（YOLO）
roslaunch object_detection_world object_detection_world.launch
