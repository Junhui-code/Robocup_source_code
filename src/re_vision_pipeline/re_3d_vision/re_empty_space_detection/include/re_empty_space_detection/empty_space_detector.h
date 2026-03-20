#ifndef EMPTY_SPACE_DETECTOR_H
#define EMPTY_SPACE_DETECTOR_H

#include <ros/ros.h>

#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/point_cloud_conversion.h>
#include <std_msgs/String.h>
#include <geometry_msgs/Pose.h>
#include <geometry_msgs/PoseArray.h>
#include <aricc_vision_msgs/Object.h>
#include <aricc_vision_msgs/ObjectArray.h>

#include <pcl_ros/point_cloud.h>
#include <pcl_ros/io/pcd_io.h>
#include <pcl_ros/transforms.h>

#include <pcl/ModelCoefficients.h>
#include <pcl/PointIndices.h>
#include <pcl/filters/extract_indices.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/ModelCoefficients.h>

#include <re_empty_space_detection/EmptySpaceDetectorConfig.h>
#include <dynamic_reconfigure/server.h>

#include <re_segmentation_utils/segmentation_utils.h>

#define ANSI_COLOR_GREEN "\x1b[32m"
#define ANSI_COLOR_RESET "\x1b[0m"

class EmptySpaceDetector
{
  public:
   EmptySpaceDetector();
   virtual ~EmptySpaceDetector();
   typedef re_empty_space_detection::EmptySpaceDetectorConfig Config;
   typedef std::shared_ptr<Segmentation> SegmentationSPtr;

  private:
   ros::NodeHandle nh_;
   ros::NodeHandle pnh_;
   ros::Subscriber pc_sub_;
   ros::Subscriber event_in_sub_;
   ros::Publisher pc_pub_;
   ros::Publisher pose_array_pub_;
   ros::Publisher output_pub_;
   ros::Publisher event_out_pub_;

   boost::shared_ptr<dynamic_reconfigure::Server<Config>> srv_;

   SegmentationSPtr segmentation_;

   std::string output_frame_;

   // Voxel grid
   double voxel_leaf_size_;
   std::string voxel_filter_field_name_;

   // SAC segmentation
   int sac_max_iterations_;
   double sac_distance_threshold_;
   bool sac_optimize_coefficients_;

   bool enable_debug_pc_pub_;

   bool enable_passthrough_filter_;
   std::string passthrough_filter_field_name_;

   double normal_radius_search_;
   bool use_omp_;

   // Search point
   double search_threshold_x_;
   double search_threshold_left_y_;
   double search_threshold_right_y_;

   double empty_space_pnt_cnt_perc_thresh_;
   double empty_space_radius_;

   double expected_num_of_points_;

   bool is_running_;

   int k_num_;

   pcl::KdTreeFLANN<pcl::PointXYZRGB> kdtree_;
   pcl::ExtractIndices<pcl::PointXYZRGB> extract_indices_;

   void configCallback(Config &config, uint32_t level);

   void writeParams();

   void findEmptySpacesOnPlane(const pcl::PointCloud<pcl::PointXYZRGB>::ConstPtr &plane,
                               geometry_msgs::PoseArray &empty_space_poses,
                               aricc_vision_msgs::ObjectArray &detected_empty_spaces);

   bool findEmptySpaces(const pcl::PointCloud<pcl::PointXYZRGB>::ConstPtr cloud_in);

   void eventInCallback(const std_msgs::String::ConstPtr &msg);

   void cloudCallback(const sensor_msgs::PointCloud2ConstPtr &cloud_msg);
};
#endif
