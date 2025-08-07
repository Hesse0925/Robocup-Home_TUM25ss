#ifndef OBJECT_LABELING_H
#define OBJECT_LABELING_H

#include <ros/ros.h>
#include <ros/console.h>
#include <image_transport/image_transport.h>
#include <cv_bridge/cv_bridge.h>
#include <sensor_msgs/image_encodings.h>
#include <geometry_msgs/Point.h>
#include <sensor_msgs/PointCloud2.h>
#include <visualization_msgs/MarkerArray.h>
#include <darknet_ros_msgs/BoundingBoxes.h>
#include <tf/transform_listener.h>
#include <tf_conversions/tf_eigen.h>
#include <sensor_msgs/CameraInfo.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/segmentation/extract_clusters.h>
#include <pcl_ros/point_cloud.h>
#include <pcl_ros/impl/transforms.hpp>
#include <opencv2/imgproc/imgproc.hpp>
#include <opencv2/highgui/highgui.hpp>
#include <set>
#include <map>

class ObjectLabeling
{
public:
  typedef pcl::PointXYZRGB PointT;
  typedef pcl::PointCloud<PointT> PointCloud;
  typedef PointCloud::Ptr CloudPtr;

  typedef pcl::PointXYZL PointTl;
  typedef pcl::PointCloud<PointTl> PointCloudl;
  typedef PointCloudl::Ptr CloudPtrl;

  ObjectLabeling(const std::string& objects_cloud_topic,
                 const std::string& camera_info_topic,
                 const std::string& camera_frame);
  ~ObjectLabeling();

  bool initalize(ros::NodeHandle& nh);
  void update(const ros::Time& time);

private:
  bool labelObjects(CloudPtr& input, CloudPtrl& output);
  int findMatch(const darknet_ros_msgs::BoundingBox& rect, const std::vector<Eigen::Vector2d>& centroids);

  void cloudCallback(const sensor_msgs::PointCloud2ConstPtr &msg);
  void detectionCallback(const darknet_ros_msgs::BoundingBoxesConstPtr &msg);
  void cameraInfoCallback(const sensor_msgs::CameraInfoConstPtr &msg);

private:
  bool is_cloud_updated_;
  bool has_camera_info_;
  std::string camera_frame_;
  std::string objects_cloud_topic_;
  std::string camera_info_topic_;

  Eigen::Matrix3d K_;
  int img_width_;
  int img_height_;
  int closest_index_;
  ros::Subscriber object_detections_sub_;
  ros::Subscriber object_point_cloud_sub_;
  ros::Subscriber camera_info_sub_;

  ros::Publisher labeled_object_cloud_pub_;
  ros::Publisher text_marker_pub_;
  ros::Publisher centroid_pub_;
  ros::Publisher pose_pub_;  // publish the result of pose estimation

  CloudPtr object_point_cloud_;
  CloudPtrl labeled_point_cloud_;
  std::vector<darknet_ros_msgs::BoundingBox> detections_;
  visualization_msgs::MarkerArray text_markers_;
  tf::TransformListener tfListener_;
  std::map<std::string, int> dict_;
  std::set<std::string> interested_classes_;

  // publish control for centroids in limited frequency
  ros::Time last_centroid_pub_time_;
  ros::Duration centroid_pub_interval_;
};

#endif
