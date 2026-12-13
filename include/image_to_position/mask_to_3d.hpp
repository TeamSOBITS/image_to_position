#pragma once

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <rclcpp_lifecycle/lifecycle_publisher.hpp>

#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/transform_broadcaster.h>

#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <message_filters/synchronizer.h>

#include <functional>

#include <pcl/point_types.h>
#include <pcl/search/kdtree.h>
#include <pcl/segmentation/extract_clusters.h>
#include <pcl/filters/voxel_grid.h>

#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <vision_msgs/msg/detection3_d_array.hpp>

#include "sobits_interfaces/msg/detect_mask_array.hpp"

namespace image_to_position
{

using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

class MaskTo3D : public rclcpp_lifecycle::LifecycleNode
{
public:
  explicit MaskTo3D(const rclcpp::NodeOptions & options);

  CallbackReturn on_configure(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_shutdown(const rclcpp_lifecycle::State & previous_state) override;

private:
  using PointT = pcl::PointXYZ;
  using PointCloud = pcl::PointCloud<PointT>;
  using MaskCloudSyncPolicy = message_filters::sync_policies::ApproximateTime<
    sobits_interfaces::msg::DetectMaskArray, 
    sensor_msgs::msg::PointCloud2, 
    sensor_msgs::msg::CameraInfo>;
  using MaskDepthSyncPolicy = message_filters::sync_policies::ApproximateTime<
    sobits_interfaces::msg::DetectMaskArray,
    sensor_msgs::msg::Image,
    sensor_msgs::msg::CameraInfo>;
  using MaskPointExtractor = std::function<void(const sobits_interfaces::msg::DetectMask &, PointCloud &)>;

  // Callbacks
  void callback_MaskPointCloud(
    const std::shared_ptr<sobits_interfaces::msg::DetectMaskArray> mask_msg,
    const std::shared_ptr<sensor_msgs::msg::PointCloud2> pcl_msg,
    const std::shared_ptr<sensor_msgs::msg::CameraInfo> info_msg);
  void callback_MaskDepthImage(
    const std::shared_ptr<sobits_interfaces::msg::DetectMaskArray> mask_msg,
    const std::shared_ptr<sensor_msgs::msg::Image> img_msg,
    const std::shared_ptr<sensor_msgs::msg::CameraInfo> info_msg);

  // Processing Methods
  void processMasks(
    const std::shared_ptr<sobits_interfaces::msg::DetectMaskArray> & mask_msg,
    const std_msgs::msg::Header & src_header,
    const std::shared_ptr<sensor_msgs::msg::CameraInfo> & info_msg,
    const MaskPointExtractor & extract_points);
  vision_msgs::msg::Detection3D processMaskFast(
    const sobits_interfaces::msg::DetectMask& mask,
    const std::shared_ptr<sensor_msgs::msg::CameraInfo>& info_msg,
    const PointCloud::Ptr& mask_cloud);
  vision_msgs::msg::Detection3D processMaskClustering(
    const sobits_interfaces::msg::DetectMask& mask,
    const std::shared_ptr<sensor_msgs::msg::CameraInfo>& info_msg,
    PointCloud::Ptr& mask_cloud);

  void publishObjectTf(const geometry_msgs::msg::Pose &pose, const std::string &object_id);
  bool isInClipBox(const pcl::PointXYZ& pt) const;  // pt in base_frame_name

  // Variables
  std::shared_ptr<tf2_ros::Buffer> tfBuffer_;
  std::shared_ptr<tf2_ros::TransformListener> tfListener_;
  std::shared_ptr<tf2_ros::TransformBroadcaster> tfBroadcaster_;

  std::string base_frame_name_;
  std::string mask_topic_name_;
  std::string cloud_topic_name_;
  std::string depth_topic_name_;
  std::string info_topic_name_;
  std::string positioning_detection_mode_;

  double x_min_, x_max_;
  double y_min_, y_max_;
  double z_min_, z_max_;

  double cluster_tolerance_;
  int min_cluster_size_;
  int max_cluster_size_;
  double noise_point_cloud_range_;
  double voxel_leaf_size_;

  // bool enable_id_;

  std::shared_ptr<rclcpp_lifecycle::LifecyclePublisher<vision_msgs::msg::Detection3DArray>> pub_obj_poses_;
  std::shared_ptr<rclcpp_lifecycle::LifecyclePublisher<sensor_msgs::msg::PointCloud2>>      pub_debug_cloud_;

  std::shared_ptr<message_filters::Subscriber<sobits_interfaces::msg::DetectMaskArray, rclcpp_lifecycle::LifecycleNode>> sub_masks_;
  std::shared_ptr<message_filters::Subscriber<sensor_msgs::msg::PointCloud2, rclcpp_lifecycle::LifecycleNode>>           sub_pcl_;
  std::shared_ptr<message_filters::Subscriber<sensor_msgs::msg::Image, rclcpp_lifecycle::LifecycleNode>>                 sub_img_;
  std::shared_ptr<message_filters::Subscriber<sensor_msgs::msg::CameraInfo, rclcpp_lifecycle::LifecycleNode>>            sub_info_;
  std::shared_ptr<message_filters::Synchronizer<MaskCloudSyncPolicy>>                                                    sync_point_cloud_;
  std::shared_ptr<message_filters::Synchronizer<MaskDepthSyncPolicy>>                                                    sync_depth_image_;

  pcl::search::KdTree<PointT>::Ptr kdtree_;
  pcl::EuclideanClusterExtraction<PointT> euclid_clustering_;
};

}  // namespace image_to_position
