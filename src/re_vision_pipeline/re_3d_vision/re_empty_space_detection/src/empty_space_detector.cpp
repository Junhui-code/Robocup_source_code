#include <re_empty_space_detection/empty_space_detector.h>
#include <stdlib.h>
#include <time.h> 

EmptySpaceDetector::EmptySpaceDetector() : nh_(""), pnh_("~")
{
  pnh_.param<std::string>("output_frame", output_frame_, "Front_D435_depth_frame");

  pnh_.param<double>("voxel_leaf_size", voxel_leaf_size_, 0.01);
  pnh_.param<std::string>("voxel_filter_field_name", voxel_filter_field_name_, "z");

  pnh_.param<int>("sac_max_iterations", sac_max_iterations_, 1000);
  pnh_.param<double>("sac_distance_threshold", sac_distance_threshold_, 0.02);
  pnh_.param<bool>("sac_optimize_coefficients", sac_optimize_coefficients_, true);

  pnh_.param<bool>("enable_debug_pc_pub", enable_debug_pc_pub_, true);

  pnh_.param<bool>("enable_passthrough_filter", enable_passthrough_filter_, true);
  pnh_.param<std::string>("passthrough_filter_field_name", passthrough_filter_field_name_, "x");

  pnh_.param<double>("normal_radius_search", normal_radius_search_, 0.03);
  pnh_.param<bool>("use_omp", use_omp_, true);

  pnh_.param<double>("search_threshold_x", search_threshold_x_, 0.10);
  pnh_.param<double>("search_threshold_left_y", search_threshold_left_y_, 0.10);
  pnh_.param<double>("search_threshold_right_y", search_threshold_right_y_, 0.10);


  pnh_.param<double>("empty_space_point_count_percentage_threshold", empty_space_pnt_cnt_perc_thresh_,
                   0.8);
  pnh_.param<double>("empty_space_radius", empty_space_radius_, 0.05);

  pnh_.param<int>("k_num", k_num_, 3); //1

  expected_num_of_points_ =
      (empty_space_radius_ * empty_space_radius_ * M_PI) / (voxel_leaf_size_ * voxel_leaf_size_);

  segmentation_ = SegmentationSPtr(new Segmentation());
  writeParams();

  srv_ = boost::make_shared<dynamic_reconfigure::Server<Config>>(pnh_);
  dynamic_reconfigure::Server<Config>::CallbackType f;
  f = boost::bind(&EmptySpaceDetector::configCallback, this, _1, _2);
  srv_->setCallback(f);
  event_in_sub_ = pnh_.subscribe("event_in", 1, &EmptySpaceDetector::eventInCallback, this);

  pose_array_pub_ = pnh_.advertise<geometry_msgs::PoseArray>("empty_spaces", 1);
  output_pub_ = pnh_.advertise<aricc_vision_msgs::ObjectArray>("output", 1);
  event_out_pub_ = pnh_.advertise<std_msgs::String>("event_out", 1);

  if (enable_debug_pc_pub_)
  {
    pc_pub_ = pnh_.advertise<sensor_msgs::PointCloud2>("output_point_cloud", 1);
  }

  ROS_INFO(ANSI_COLOR_GREEN "%s: Initialised" ANSI_COLOR_RESET, ros::this_node::getName().c_str());
}

EmptySpaceDetector::~EmptySpaceDetector() {}
void EmptySpaceDetector::configCallback(Config &config, uint32_t level)
{
  voxel_leaf_size_ = config.voxel_leaf_size;

  sac_max_iterations_ = config.sac_max_iterations;
  sac_distance_threshold_ = config.sac_distance_threshold;
  sac_optimize_coefficients_ = config.sac_optimize_coefficients;

  enable_debug_pc_pub_ = config.enable_debug_pc_pub;

  normal_radius_search_ = config.normal_radius_search;
  use_omp_ = config.use_omp;

  search_threshold_x_ = config.search_threshold_x;
  search_threshold_left_y_ = config.search_threshold_left_y;
  search_threshold_right_y_ = config.search_threshold_right_y;

  empty_space_pnt_cnt_perc_thresh_ = config.empty_space_point_count_percentage_threshold;
  empty_space_radius_ = config.empty_space_radius;

  this->writeParams();
}

void EmptySpaceDetector::writeParams()
{
  segmentation_->setPassthroughParams(enable_passthrough_filter_, passthrough_filter_field_name_);
  segmentation_->setVoxelGridParams(voxel_leaf_size_, voxel_filter_field_name_);
  segmentation_->setNormalParams(normal_radius_search_, use_omp_);
  segmentation_->setSACParams(sac_max_iterations_, sac_distance_threshold_,
                              sac_optimize_coefficients_);
}

void EmptySpaceDetector::findEmptySpacesOnPlane(const pcl::PointCloud<pcl::PointXYZRGB>::ConstPtr &plane,
                                                geometry_msgs::PoseArray &empty_space_poses,
                                                aricc_vision_msgs::ObjectArray &detected_empty_spaces)
{
  srand(time(NULL));
  int num_of_empty_spaces_required;
  pnh_.param<int>("num_of_empty_spaces_required", num_of_empty_spaces_required, 3);

  double trial_duration_sec;
  pnh_.param<double>("trial_duration", trial_duration_sec, 3.0);
  ros::Duration trial_duration(trial_duration_sec);
  ros::Time start_time = ros::Time::now();

  empty_space_poses.header.frame_id = output_frame_;
  empty_space_poses.header.stamp = ros::Time::now();
  detected_empty_spaces.header.frame_id = output_frame_;
  detected_empty_spaces.header.stamp = ros::Time::now();
  int attempts = 0;

  while (ros::Time::now() - start_time < trial_duration)
  {
    attempts++;
    ROS_DEBUG_STREAM("Attempt: " << attempts);
    pcl::PointCloud<pcl::PointXYZRGB>::Ptr new_plane(new pcl::PointCloud<pcl::PointXYZRGB>);
    pcl::copyPointCloud(*plane, *new_plane);
    pcl::PointIndices::Ptr empty_space(new pcl::PointIndices());

    std::vector<pcl::PointXYZRGB> nearestK; 
    nearestK.clear();

    pcl::PointXYZRGB searchPoint;
    // searchPoint.x = 0.0;
    // searchPoint.y = -search_threshold_x_; // at 4cm to the right along horizontal axis
    // searchPoint.z = 0.0;

    ROS_INFO("Search Threshold Left Y: %lf", search_threshold_left_y_);
    ROS_INFO("Search Threshold Right Y: %lf", search_threshold_right_y_);

    for (std::size_t i = 1; i <= num_of_empty_spaces_required; i++)
    {
      // if (i == 1)
      // {
      //   searchPoint.x = -search_threshold_left_y_;
      //   searchPoint.y = -search_threshold_x_; // at 4cm to the right along horizontal axis
      //   searchPoint.z = 0.0;
      // }
      // // else if (i == 2)
      // // {
      //   searchPoint.x = search_threshold_right_y_/4;
      //   searchPoint.y = -search_threshold_x_;
      //   searchPoint.z = 0.0;
      // }
      // else if (i == 3) // if changed value of num_of_empty_spaces_required to 3
      // {
      //   searchPoint.x = -search_threshold_left_y_;
      //   searchPoint.y = -search_threshold_x_;
      //   searchPoint.z = 0.0;
      // }
      int random_index = rand() % new_plane->width;
      nearestK.push_back(new_plane->points[random_index]);
    }

    std::vector<pcl::PointXYZRGB> samples;
    for (pcl::PointXYZRGB p : nearestK)
    {
      int k = k_num_;
      std::vector<int> ids;
      std::vector<float> sq_distances;
      kdtree_.setInputCloud(new_plane);
      if (kdtree_.nearestKSearch(p, k, ids, sq_distances) > 0)
        samples.push_back((*new_plane)[ids[0]]);
    }

    bool success = true;
    for (pcl::PointXYZRGB p : samples)
    {
      std::vector<int> ids;
      std::vector<float> sq_distances;
      kdtree_.setInputCloud(new_plane);
      if (kdtree_.radiusSearch(p, empty_space_radius_, ids, sq_distances) > 0)
      {
        if (((float)ids.size() / expected_num_of_points_) > empty_space_pnt_cnt_perc_thresh_)
        {
          empty_space->indices = ids;
          extract_indices_.setInputCloud(new_plane);
          extract_indices_.setIndices(empty_space);
          extract_indices_.setNegative(true);
          extract_indices_.filter(*new_plane);
        }
        else
        {
          success = false;
          break;
        }
      }
    }
    if (success)
    {
      ROS_INFO_STREAM("Found solution at attempt: " << attempts);
      for (pcl::PointXYZRGB p : samples)
      {
        geometry_msgs::Pose pose;
        pose.position.x = p.x;
        pose.position.y = p.y;
        pose.position.z = p.z;
        pose.orientation.w = 1.0;
        empty_space_poses.poses.push_back(pose);

        aricc_vision_msgs::Object detected_space;
        detected_space.name = "Table";
        detected_space.position.x = -p.y;
        detected_space.position.y = -p.x;
        detected_space.position.z = p.z;
        detected_space.orientation.x = 0.0;
        detected_space.orientation.y = 0.0;
        detected_space.orientation.z = 0.0;
        detected_empty_spaces.objects.push_back(detected_space);
      }
      break;
    }
  }
}

bool EmptySpaceDetector::findEmptySpaces(const pcl::PointCloud<pcl::PointXYZRGB>::ConstPtr cloud_in)
{
  pcl::PointCloud<pcl::PointXYZRGB>::Ptr debug;
  pcl::PointCloud<pcl::PointXYZRGB>::Ptr plane(new pcl::PointCloud<pcl::PointXYZRGB>);

  double plane_height;

  debug = segmentation_->segmentPlane(cloud_in, plane, plane_height);
  if (plane->points.size() < 0)
    return false;

  geometry_msgs::PoseArray empty_space_poses;
  aricc_vision_msgs::ObjectArray detected_empty_spaces;
  empty_space_poses.poses.clear();
  detected_empty_spaces.objects.clear();

  this->findEmptySpacesOnPlane(plane, empty_space_poses, detected_empty_spaces);
  if (empty_space_poses.poses.size() == 0)
    return false;

  pose_array_pub_.publish(empty_space_poses);
  output_pub_.publish(detected_empty_spaces);

  if (enable_debug_pc_pub_)
  {
    sensor_msgs::PointCloud2 output;
    pcl::toROSMsg(*plane, output);
    output.header.frame_id = output_frame_;
    output.header.stamp = ros::Time::now();
    pc_pub_.publish(output);
    ROS_INFO("Publishing debug pointcloud");
  }

  return true;
}

void EmptySpaceDetector::eventInCallback(const std_msgs::String::ConstPtr &msg)
{
  if (msg->data == "trigger")
  {
    pc_sub_ = nh_.subscribe("input_point_cloud", 1, &EmptySpaceDetector::cloudCallback, this);
    ros::Duration(0.2).sleep();
    this->is_running_ = true;
  }

  return;
}

void EmptySpaceDetector::cloudCallback(const sensor_msgs::PointCloud2ConstPtr &cloud_msg)
{
  std::string frame_id = cloud_msg->header.frame_id;
  ROS_INFO("Receiced point cloud in frame: %s", frame_id.c_str());
  if (!this->is_running_)
    return;

  ROS_INFO("%s: Processing...", ros::this_node::getName().c_str());

  pcl::PointCloud<pcl::PointXYZRGB>::Ptr cloud_in(new pcl::PointCloud<pcl::PointXYZRGB>);
  pcl::fromROSMsg(*cloud_msg, *cloud_in);

  bool success = findEmptySpaces(cloud_in);

  std_msgs::String event_out;
  event_out.data = (success) ? "success" : "failure";
  if (!success)
    ROS_WARN("%s: Failed!", ros::this_node::getName().c_str());
  event_out_pub_.publish(event_out);

  this->is_running_ = false;
  pc_sub_.shutdown();
}

int main(int argc, char *argv[])
{
  ros::init(argc, argv, "re_empty_space_detection");
  EmptySpaceDetector es_detector;
  ros::Rate loop_rate(10.0);
  while (ros::ok())
  {
    loop_rate.sleep();
    ros::spinOnce();
  }
  return 0;
}
