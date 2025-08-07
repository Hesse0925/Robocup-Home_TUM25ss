#include <plane_segmentation/plane_segmentation.h>
#include <moveit/planning_scene_interface/planning_scene_interface.h>
#include <moveit_msgs/CollisionObject.h>
#include <shape_msgs/SolidPrimitive.h>

PlaneSegmentation::PlaneSegmentation(
    const std::string& pointcloud_topic, 
    const std::string& base_frame) :
  pointcloud_topic_(pointcloud_topic),
  base_frame_(base_frame),
  is_cloud_updated_(false)
{
}

PlaneSegmentation::~PlaneSegmentation()
{
}

bool PlaneSegmentation::initalize(ros::NodeHandle& nh)
{
  point_cloud_sub_ = nh.subscribe(pointcloud_topic_, 1, &PlaneSegmentation::cloudCallback, this);
  
  plane_cloud_pub_ = nh.advertise<sensor_msgs::PointCloud2>("/table_cloud", 1);
  
  objects_cloud_pub_ = nh.advertise<sensor_msgs::PointCloud2>("/object_cloud", 1);
  // Most PCL functions accept pointers as their arguments, as such we first set
  // initalize these pointers, otherwise we will run into segmentation faults...
  raw_cloud_.reset(new PointCloud);
  preprocessed_cloud_.reset(new PointCloud);
  plane_cloud_.reset(new PointCloud);
  objects_cloud_.reset(new PointCloud);

  return true;
}

void PlaneSegmentation::update(const ros::Time& time)
{
  // update as soon as new pointcloud is available
  if(is_cloud_updated_)
  {
    is_cloud_updated_ = false;

    //#>>>>Note: To check preProcessCloud() you can publish its output for testing
    // apply all preprocessing steps
    if(!preProcessCloud(raw_cloud_, preprocessed_cloud_))
      return;

    // segment cloud into table and objects
    if(!segmentCloud(preprocessed_cloud_, plane_cloud_, objects_cloud_))
      return;

    
    sensor_msgs::PointCloud2 plane_msg;
    pcl::toROSMsg(*plane_cloud_, plane_msg);
    plane_msg.header.frame_id = base_frame_;
    plane_msg.header.stamp = time;
    plane_cloud_pub_.publish(plane_msg);

    sensor_msgs::PointCloud2 object_msg;
    pcl::toROSMsg(*objects_cloud_, object_msg);
    object_msg.header.frame_id = base_frame_;
    object_msg.header.stamp = time;
    objects_cloud_pub_.publish(object_msg);
  }
}

bool PlaneSegmentation::preProcessCloud(CloudPtr& input, CloudPtr& output)
{
  CloudPtr ds_cloud(new PointCloud);            // downsampled pointcloud
  
  pcl::VoxelGrid<PointT> voxel;
  voxel.setInputCloud(input);
  voxel.setLeafSize(0.01f, 0.01f, 0.01f);
  voxel.filter(*ds_cloud);
  

  CloudPtr transf_cloud(new PointCloud);        // transformed pointcloud (expressed in base frame)

  // Transform the point cloud to the base_frame link.
  pcl_ros::transformPointCloud(base_frame_, ros::Time(0), *ds_cloud, input->header.frame_id, *transf_cloud, tfListener_);

  pcl::PassThrough<PointT> pass;
  pass.setInputCloud(transf_cloud);
  pass.setFilterFieldName("z");
  pass.setFilterLimits(0.01, 2.0);
  pass.filter(*output);
  // *output = *transf_cloud;

  return true;
}

bool PlaneSegmentation::segmentCloud(CloudPtr& input, CloudPtr& plane_cloud, CloudPtr& objects_cloud)
{
  // We will use Ransac to segment the pointcloud, here we setup the objects we need for this
  pcl::SACSegmentation<PointT> seg;
  pcl::PointIndices::Ptr inliers(new pcl::PointIndices);
  pcl::ModelCoefficients::Ptr coefficients(new pcl::ModelCoefficients);

  seg.setOptimizeCoefficients(true);
  seg.setModelType(pcl::SACMODEL_PLANE);
  seg.setMethodType(pcl::SAC_RANSAC);
  seg.setDistanceThreshold(0.01);
  seg.setInputCloud(input);
  seg.segment(*inliers, *coefficients);

  pcl::ExtractIndices<PointT> extract;
  extract.setInputCloud(input);
  extract.setIndices(inliers);
  extract.setNegative(false);
  extract.filter(*plane_cloud);

  extract.setNegative(true);
  extract.filter(*objects_cloud);
  // Next, we further refine the the objects_cloud by transforming it into the coordinate frame
  // of the fitted plane. In this transformed frame we remove everything below the table plane and 
  // everything more than 20 cm above the table.
  // Basically, a table aligned bounding box

  // if the plane fit is correct it will result in the coefficients = [nx, ny, nz, d]
  // where n = [nx, ny, nz] is the 3d normal vector perpendicular to the plane
  // and d the distance to the origin
  if(coefficients->values.empty())
    return false;

  Eigen::Vector3f n(coefficients->values[0], coefficients->values[1], coefficients->values[2]); // = ?
  double d = coefficients->values[3]; // = ?
  
  // Now we construct an Eigen::Affine3f transformation T_plane_base that describes the table plane 
  // with respect to the base_link frame using n and d

  Eigen::Quaternionf Q_plane_base = Eigen::Quaternionf::FromTwoVectors(n, Eigen::Vector3f::UnitZ()); // = ?

  Eigen::Vector3f t_plane_base = -d * n; // = ?

  // Finally we create the Homogenous transformation of the table
  Eigen::Affine3f T_plane_base = Eigen::Affine3f::Identity();
  T_plane_base.rotate(Q_plane_base.toRotationMatrix());
  T_plane_base.translate(t_plane_base);
  
  CloudPtr transf_cloud(new PointCloud);
  pcl::transformPointCloud(*objects_cloud, *transf_cloud, T_plane_base);

  pcl::PassThrough<PointT> pass;
  pass.setInputCloud(transf_cloud);
  pass.setFilterFieldName("z");
  pass.setFilterLimits(0.01, 0.2);
  CloudPtr filtered_cloud(new PointCloud);
  pass.filter(*filtered_cloud);

  pcl::transformPointCloud(*transf_cloud, *objects_cloud, T_plane_base.inverse());
 
  static moveit::planning_interface::PlanningSceneInterface planning_scene_interface;

  // create CollisionObject of the table
  geometry_msgs::PoseStamped table_pose;
  table_pose.header.frame_id = base_frame_;
  table_pose.header.stamp = ros::Time::now();
  Eigen::Vector3f table_center = -d * n;
  table_pose.pose.position.x = table_center.x() + 0.8;
  table_pose.pose.position.y = table_center.y();
  table_pose.pose.position.z = table_center.z() / 2.0;
  table_pose.pose.orientation.w = 1.0;

  moveit_msgs::CollisionObject table_box;
  table_box.header = table_pose.header;
  table_box.id = "segmented_table";
  table_box.operation = moveit_msgs::CollisionObject::ADD;

  shape_msgs::SolidPrimitive table_primitive;
  table_primitive.type = shape_msgs::SolidPrimitive::BOX;
  table_primitive.dimensions = {0.4, 1.0, table_center.z()};

  table_box.primitives.push_back(table_primitive);
  table_box.primitive_poses.push_back(table_pose.pose);

  // add table to PlanningScene
  planning_scene_interface.applyCollisionObjects({table_box});

  // create CollisionObject of objects
  if (!objects_cloud->empty()) {
      // calculate centroid of objects_cloud
      Eigen::Vector4f centroid;
      pcl::compute3DCentroid(*objects_cloud, centroid);

      geometry_msgs::PoseStamped object_pose;
      object_pose.header.frame_id = base_frame_;
      object_pose.header.stamp = ros::Time::now();
      object_pose.pose.position.x = centroid[0]-0.75;
      object_pose.pose.position.y = centroid[1]-0.05;
      object_pose.pose.position.z = centroid[2];
      object_pose.pose.orientation.w = 1.0;

      moveit_msgs::CollisionObject object_box;
      object_box.header = object_pose.header;
      object_box.id = "segmented_object";
      object_box.operation = moveit_msgs::CollisionObject::ADD;

      shape_msgs::SolidPrimitive object_primitive;
      object_primitive.type = shape_msgs::SolidPrimitive::BOX;
      object_primitive.dimensions = {0.05, 0.05, 0.05}; // adjust size as needed

      object_box.primitives.push_back(object_primitive);
      object_box.primitive_poses.push_back(object_pose.pose);

      // add objects to PlanningScene
      planning_scene_interface.applyCollisionObjects({object_box});

      ROS_INFO("Added object to planning scene: ID=%s, Position=[%.2f, %.2f, %.2f]",
               object_box.id.c_str(),
               object_pose.pose.position.x, object_pose.pose.position.y, object_pose.pose.position.z);
  } else {
      ROS_WARN("Objects cloud is empty. No object added to the planning scene.");
  }

  return true;
}

void PlaneSegmentation::cloudCallback(const sensor_msgs::PointCloud2ConstPtr &msg)
{
  // convert ros msg to pcl raw_cloud
  is_cloud_updated_ = true;
  pcl::fromROSMsg(*msg, *raw_cloud_);
  }
