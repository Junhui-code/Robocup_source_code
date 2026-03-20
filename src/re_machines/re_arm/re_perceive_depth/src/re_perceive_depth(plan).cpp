#include <re_perceive_depth/DepthAction.h>  

#include <re_arm_utils/manipulation_tasks.h>
#include <re_arm_utils/re_arm_utils.h>
#include <re_states/combined_states.h>

#include <geometry_msgs/Vector3.h>
#include <geometry_msgs/Pose2D.h>

#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/point_cloud_conversion.h>

#include <pcl_ros/point_cloud.h>
#include <pcl_ros/io/pcd_io.h>
#include <pcl_ros/transforms.h>

#include <re_segmentation_utils/segmentation_utils.h>

class RePerceiveDepth
{
  private:
   typedef std::shared_ptr<Segmentation> SegmentationSPtr;

   ros::NodeHandle nh_;
   ros::NodeHandle pnh_;

   ros::Subscriber sub_pc_;

   bool is_new_goal_;

   sensor_msgs::PointCloud2 cloud_msgs_;

   ManipulationTask task_;
   MoveArmJointsPtr gms_;

   actionlib::SimpleActionServer<re_perceive_depth::DepthAction> action_;
   std::string action_name_;
   re_perceive_depth::DepthGoal goal_;
   re_perceive_depth::DepthFeedback feedback_;
   re_perceive_depth::DepthResult result_;

   ros::Time time_now_, time_start_;
   double rate_;
   double timeout_;

   SegmentationSPtr segmentation_;

   double default_height_;
   double shelf_default_height_;
   double angle_deviation_;
   double cam_end_eff_dist_x_;

   int shelf_left_corner_x_;
   int shelf_left_corner_y_;
   int shelf_right_corner_x_;
   int shelf_right_corner_y_;

   double table_height_;
   double shelf_adjacent_camera_offset_;
   double shelf_opposite_normal_;

   double voxel_leaf_size_;
   std::string voxel_filter_field_name_;

   int sac_max_iterations_;
   double sac_distance_threshold_;
   bool sac_optimize_coefficients_;

   bool enable_passthrough_filter_;
   std::string passthrough_filter_field_name_;

   double normal_radius_search_;
   bool use_omp_;

   bool enable_shelf_;
   double depth_table_height_;
   double object_detect_z_;
   StateEnum state_;

  public:
   RePerceiveDepth(std::string name) : nh_(""), pnh_("~"),
   is_new_goal_(true),
   enable_shelf_(false),
   table_height_(0),
   shelf_adjacent_camera_offset_(0), shelf_opposite_normal_(0),
   action_(nh_, name, boost::bind(&RePerceiveDepth::executeCB, this, _1), false),
   action_name_(name)
   {}

   ~RePerceiveDepth(void) {}

   bool initAction()
   {
     pnh_.param<double>("rate", rate_, 20);

     pnh_.param<double>("default_height", default_height_, 0.503);
     pnh_.param<double>("shelf_default_height", shelf_default_height_, 0.579);
     pnh_.param<double>("angle_deviation", angle_deviation_, 0.349);
     pnh_.param<double>("cam_end_eff_dist_x", cam_end_eff_dist_x_, 0.035);

     pnh_.param<int>("shelf_left_corner_x", shelf_left_corner_x_, 43);
     pnh_.param<int>("shelf_left_corner_y", shelf_left_corner_y_, 233);
     pnh_.param<int>("shelf_right_corner_x", shelf_right_corner_x_, 389);
     pnh_.param<int>("shelf_right_corner_y", shelf_right_corner_y_, 232);

     pnh_.param<double>("voxel_leaf_size", voxel_leaf_size_, 0.01);
     pnh_.param<std::string>("voxel_filter_field_name", voxel_filter_field_name_, "z");

     pnh_.param<int>("sac_max_iterations", sac_max_iterations_, 1000);
     pnh_.param<double>("sac_distance_threshold", sac_distance_threshold_, 0.02);
     pnh_.param<bool>("sac_optimize_coefficients", sac_optimize_coefficients_, true);

     pnh_.param<bool>("enable_passthrough_filter", enable_passthrough_filter_, true);
     pnh_.param<std::string>("passthrough_filter_field_name", passthrough_filter_field_name_, "x");

     pnh_.param<double>("normal_radius_search", normal_radius_search_, 0.03);
     pnh_.param<bool>("use_omp", use_omp_, true);

     gms_ = MoveArmJointsPtr(new MoveArmJoints(pnh_));

     segmentation_ = SegmentationSPtr(new Segmentation());
     writeParams();

     action_.start();
     ROS_INFO(ANSI_COLOR_GREEN "Starting %s..." ANSI_COLOR_RESET, action_name_.c_str());

     return true;
   }

   void initSubscribe()
   {
     sub_pc_ = nh_.subscribe("input_point_cloud", 1, &RePerceiveDepth::pcCB, this);
     ros::Duration(0.5).sleep();
   }

   void unsubscribe()
   {
     sub_pc_.shutdown();
   }

   void writeParams()
   {
     segmentation_->setPassthroughParams(enable_passthrough_filter_, passthrough_filter_field_name_);
     segmentation_->setVoxelGridParams(voxel_leaf_size_, voxel_filter_field_name_);
     segmentation_->setNormalParams(normal_radius_search_, use_omp_);
     segmentation_->setSACParams(sac_max_iterations_, sac_distance_threshold_,
                                 sac_optimize_coefficients_);
   }

   void pcCB(const sensor_msgs::PointCloud2ConstPtr &cloud_msg)
   {
     cloud_msgs_ = *cloud_msg;
   }

   StateEnum setParams(double table_height, double plane_height)
   {
     if (std::isnan(table_height) == 0)
     {
       if (table_height_ < 0){
         table_height_ = 0;
         ROS_WARN("Table height goal less than 0! setting table_height_ to 0cm...");
       }
       if (table_height_ > 0.165)
       {
         ROS_WARN("Table height is more than 16.5 cm. IK unable to plan!");
         return ABORTED;
       }

       pnh_.setParam("depth_object_detect_z", plane_height);
       ROS_INFO(ANSI_COLOR_GREEN "Table height: %f metres, Plane height: %f metres" ANSI_COLOR_RESET,
                  table_height, plane_height);

       return SUCCEEDED;
     }
     else
     {
       ROS_WARN("Fail to get table height from depth!");
       return ABORTED;
     }
   }

   StateEnum getDepthShelf()
   {
     int left_corner_x = shelf_left_corner_x_;
     int left_corner_y = shelf_left_corner_y_;

     int right_corner_x = shelf_right_corner_x_;
     int right_corner_y = shelf_right_corner_y_;

     try
     {
       int Row_step = cloud_msgs_.row_step;
       int Point_step = cloud_msgs_.point_step;

       if (Row_step == 0 && Point_step == 0)
         throw "Camera not on!";

       int left_arrayPosition = left_corner_y * Row_step + left_corner_x * Point_step;
       int right_arrayPosition = right_corner_y * Row_step + right_corner_x * Point_step;
       int left_arrayPosZ = left_arrayPosition + cloud_msgs_.fields[2].offset;
       int right_arrayPosZ = right_arrayPosition + cloud_msgs_.fields[2].offset;

       float Z_left;
       float Z_right;

       memcpy(&Z_left, &cloud_msgs_.data[left_arrayPosZ], sizeof(float));
       memcpy(&Z_right, &cloud_msgs_.data[right_arrayPosZ], sizeof(float));

       ROS_INFO("Z left: %f", Z_left);
       ROS_INFO("Z right: %f", Z_right);

       double plane_height = (Z_left + Z_right) / 2.0;

       double shelf_default_height_normal;
       shelf_default_height_normal = cos(angle_deviation_) * shelf_default_height_;

       plane_height = cos(angle_deviation_) * plane_height;
       table_height_ = shelf_default_height_normal - plane_height + 0.01;

       shelf_adjacent_camera_offset_ = cos(angle_deviation_) * cam_end_eff_dist_x_;
       shelf_opposite_normal_ = sin(angle_deviation_) * plane_height;

       StateEnum state = setParams(table_height_, plane_height);
       return state;
     }
     catch (const char *msg)
     {
       std::string e = std::to_string(*msg);
       ROS_WARN("%s", e.c_str());
       return ABORTED;
     }
   }

   StateEnum getDepth()
   {
     try
     {
       pcl::PointCloud<pcl::PointXYZRGB>::Ptr cloud_in(new pcl::PointCloud<pcl::PointXYZRGB>);
       pcl::fromROSMsg(cloud_msgs_, *cloud_in);

       pcl::PointCloud<pcl::PointXYZRGB>::Ptr debug;
       pcl::PointCloud<pcl::PointXYZRGB>::Ptr plane(new pcl::PointCloud<pcl::PointXYZRGB>);

       double plane_height;
       if (cloud_in->size() == 0)
          throw "Camera not on!";
       ROS_INFO("SegmentPlane");
       debug = segmentation_->segmentPlane(cloud_in, plane, plane_height);
       if (plane->points.size() < 0)
         return ABORTED;
       ROS_INFO("SegmentPlane Done");
       table_height_ = default_height_ - plane_height;

       if (fabs(table_height_ - depth_table_height_) >= 0.02)
       {
         table_height_ = depth_table_height_;
         plane_height = object_detect_z_;
       }

       StateEnum state = setParams(table_height_, plane_height);
       return state;
     }
     catch (const char *msg)
     {
       std::string e = std::to_string(*msg);
       ROS_WARN("%s", e.c_str());
       return ABORTED;
     }
   }

   StateEnum taskStep()
   {
     if (task_.now != task_.last)
       ROS_INFO(ANSI_COLOR_GREEN "\n<-------- Task now: %s -------->\n"
        ANSI_COLOR_RESET, task_.toString().c_str());

     task_.last = task_.now;
     StateEnum state;

     switch (task_.now)
     {
       case kArmLookTable:
         if (enable_shelf_)
           state = gms_->moveArmJoints("arm_trajectory_look_shelf");
         else
           state = gms_->moveArmJoints("arm_trajectory_look_table");
         if (state == SUCCEEDED){
           sleep(0.1);
           task_.now = kGetDepth;
         }
         break;

       case kGetDepth:
         if (enable_shelf_)
            state = getDepthShelf();
         else
            state = getDepth();
         state_ = state;
         task_.now = kFinishTask;
         break;

       case kFinishTask:
         if (state_ == ABORTED)
         {
           table_height_ = depth_table_height_;
           setParams(table_height_, object_detect_z_);
           ROS_WARN("Is ABORTED, taking default height: %f metres", table_height_);
         }
         return SUCCEEDED;
         //return state_;
     }
     return ACTIVE;
   }

   void resetState()
   {
     is_new_goal_ = true;
     enable_shelf_ = false;

     time_start_ = ros::Time::now();
     task_.now = kArmLookTable;

     unsubscribe();
   }

   StateEnum isGoalValid(re_perceive_depth::DepthGoal goal)
   {
     ROS_INFO("%s: Accept goal", action_name_.c_str());

     enable_shelf_ = false;
     if (std::isnan(goal.timeout) || std::isinf(goal.timeout))
     {
       ROS_ERROR("Goal has NAN item!");
       return ABORTED;
     }
     if (std::isnan(goal.table_height) || std::isinf(goal.table_height))
     {
       ROS_ERROR("Goal table_height has NAN item!");
       return ABORTED;
     }
     // if (std::isnan(goal.object_detect_z) || std::isinf(goal.object_detect_z))
     // {
     //   ROS_ERROR("Goal object_detect_z has NAN item!");
     //   return ABORTED;
     // }

     depth_table_height_ = goal.table_height;
     // object_detect_z_ = goal.object_detect_z;

     std::string str = "Goal: ";
     std::ostringstream strs;
     strs << goal.timeout;
     strs << ", Shelf station: ";
     if (goal.enable_shelf)
     {
       enable_shelf_ = true;
       strs << "true, ";
     }
     else
     {
       enable_shelf_ = false;
       strs << "false, ";
     }
     strs << "Table height: ";
     strs << depth_table_height_;
     // strs << ", Object_detect_z: ";
     // strs << object_detect_z_;
     str += strs.str();
     ROS_INFO("%s", str.c_str());

     return ACTIVE;
   }

   void setAborted(re_perceive_depth::DepthResult result, std::string str = "")
   {
     ROS_ERROR("%s: Aborted, %s", action_name_.c_str(), str.c_str());
     result.table_height = table_height_;
     result.shelf_adjacent_camera_offset = shelf_adjacent_camera_offset_;
     result.shelf_opposite_normal = shelf_opposite_normal_;
     action_.setAborted(result);
     resetState();
   }

   void setSucceeded(re_perceive_depth::DepthResult result)
   {
     ROS_INFO(ANSI_COLOR_GREEN "%s: Succeeded, take %.3lf s"
                ANSI_COLOR_RESET, action_name_.c_str(),
                (time_now_ - time_start_).toSec());
     result.table_height = table_height_;
     result.shelf_adjacent_camera_offset = shelf_adjacent_camera_offset_;
     result.shelf_opposite_normal = shelf_opposite_normal_;
     action_.setSucceeded(result);
     resetState();
   }

   void setPreempted()
   {
     ROS_WARN("%s: Preempted", action_name_.c_str());
     action_.setPreempted();
     resetState();
   }

   void executeCB(const re_perceive_depth::DepthGoalConstPtr &goal_msg)
   {
     goal_ = *goal_msg;
     StateEnum goal_state = isGoalValid(goal_);

     if (goal_state == ABORTED)
     {
       setAborted(result_, "Goal is invalid!");
       return;
     }
     else if (goal_state == SUCCEEDED)
     {
       setSucceeded(result_);
       return;
     }
     ros::Rate r(rate_);
     while (action_.isActive() || ros::ok())
     {
       if (is_new_goal_)
       {
         initSubscribe();
         time_start_ = ros::Time::now();
         is_new_goal_ = false;
       }

       time_now_ = ros::Time::now();
       if ((time_now_ - time_start_).toSec() >= goal_.timeout
            && goal_.timeout != 0.0)
       {
         setAborted(result_, "Timeout!");
         return;
       }

       if (action_.isPreemptRequested())
       {
         if (action_.isNewGoalAvailable())
         {
           goal_ = *(action_.acceptNewGoal());
           StateEnum goal_state = isGoalValid(goal_);
           if (goal_state == ABORTED)
           {
             setAborted(result_, "Goal is invalid!");
             return;
           }
           else if (goal_state == SUCCEEDED)
           {
             setSucceeded(result_);
             return;
           }
           else if (goal_state = ACTIVE)
           {
             ROS_INFO("%s: Accept new goal", action_name_.c_str());
             resetState();
           }
         }
         else
         {
           setPreempted();
           return;
         }
       }
       ROS_INFO("ENTERING TASKSTEP for re_perceive_depth");
       StateEnum state = taskStep();
       if (state == SUCCEEDED)
       {
         setSucceeded(result_);
         return;
       }
       else if (state == ABORTED)
       {
         setAborted(result_);
         return;
       }
     }
   }
};

int main(int argc, char **argv)
{
  ros::init(argc, argv, "re_perceive_depth_server");
  RePerceiveDepth action(ros::this_node::getName());
  if (!action.initAction())
    return 0;
  ros::spin();
  return 0;
}
