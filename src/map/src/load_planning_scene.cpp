// #include <ros/ros.h>
// #include <octomap_msgs/Octomap.h>
// #include <octomap_msgs/OctomapWithPose.h>
// #include <moveit_msgs/PlanningScene.h>

// class OctomapToPlanningScene
// {
// public:
//   OctomapToPlanningScene(ros::NodeHandle &nh)
//   {
//     // Subscribe to the OctoMap topic; adjust if necessary.
//     octomap_sub_ = nh.subscribe("/octomap_full", 1, &OctomapToPlanningScene::octomapCallback, this);
//     // Publish the planning scene diff on /planning_scene.
//     planning_scene_pub_ = nh.advertise<moveit_msgs::PlanningScene>("/planning_scene", 1);
//     ROS_INFO("Octomap to Planning Scene node started.");
//   }

//   void octomapCallback(const octomap_msgs::OctomapConstPtr &octomap_msg)
//   {
//     // Create a PlanningScene diff message
//     moveit_msgs::PlanningScene planning_scene;
//     planning_scene.is_diff = true;

//     // Create an OctomapWithPose object and populate it
//     octomap_msgs::OctomapWithPose octomap_with_pose;
//     octomap_with_pose.header.stamp = ros::Time::now();
//     octomap_with_pose.header.frame_id = "map";
//     octomap_with_pose.octomap = *octomap_msg;  // Copy the octomap data

//     // Assign the OctomapWithPose into the planning scene's world field
//     planning_scene.world.octomap = octomap_with_pose;

//     // Publish the planning scene diff
//     planning_scene_pub_.publish(planning_scene);
//     ROS_INFO("Published planning scene diff with OctoMap data.");
//   }

// private:
//   ros::Subscriber octomap_sub_;
//   ros::Publisher planning_scene_pub_;
// };

// int main(int argc, char **argv)
// {
//   ros::init(argc, argv, "octomap_to_planning_scene_node");
//   ros::NodeHandle nh;
  
//   OctomapToPlanningScene node(nh);
  
//   ros::spin();
//   return 0;
// }

// #include <ros/ros.h>
// #include <octomap_msgs/Octomap.h>
// #include <octomap_msgs/OctomapWithPose.h>
// #include <moveit_msgs/PlanningScene.h>
// #include <tf2_ros/transform_listener.h>
// #include <tf2_geometry_msgs/tf2_geometry_msgs.h>

// class OctomapToPlanningScene
// {
// public:
//   OctomapToPlanningScene(ros::NodeHandle &nh) : tf_buffer_(), tf_listener_(tf_buffer_)
//   {
//     octomap_sub_ = nh.subscribe("/octomap_full", 1, &OctomapToPlanningScene::octomapCallback, this);
//     planning_scene_pub_ = nh.advertise<moveit_msgs::PlanningScene>("/planning_scene", 1);
//     ROS_INFO("Octomap to Planning Scene node started.");
//   }

//   void clearOldOctomap()
//   {
//     moveit_msgs::PlanningScene clear_msg;
//     clear_msg.is_diff = true;
//     clear_msg.world.octomap.header.stamp = ros::Time::now();
//     clear_msg.world.octomap.header.frame_id = "map";
//     clear_msg.world.octomap.octomap.data.clear();
//     planning_scene_pub_.publish(clear_msg);
//     ROS_INFO("Cleared old octomap from planning scene.");
//   }

//   void octomapCallback(const octomap_msgs::OctomapConstPtr &octomap_msg)
//   {
//     // clearOldOctomap();

//     // Get the transform from the OctoMap's original frame to the "map" frame
//     geometry_msgs::TransformStamped transform_stamped;
//     try {
//       transform_stamped = tf_buffer_.lookupTransform(
//         "map",  // Target frame ("map")
//         octomap_msg->header.frame_id,  // Source frame (original OctoMap frame)
//         octomap_msg->header.stamp,     // Time of the OctoMap
//         ros::Duration(0.5)             // Wait for transform up to 0.5s
//       );
//     } catch (tf2::TransformException &ex) {
//       ROS_WARN("Transform lookup failed: %s", ex.what());
//       return;
//     }

//     // Convert transform to pose (position + orientation)
//     geometry_msgs::Pose origin_pose;
//     origin_pose.position.x = transform_stamped.transform.translation.x;
//     origin_pose.position.y = transform_stamped.transform.translation.y;
//     origin_pose.position.z = transform_stamped.transform.translation.z;
//     origin_pose.orientation = transform_stamped.transform.rotation;
//     ROS_INFO_STREAM(origin_pose);
    

//     // Create the OctomapWithPose message
//     octomap_msgs::OctomapWithPose octomap_with_pose;
//     octomap_with_pose.header.stamp = ros::Time::now();
//     octomap_with_pose.header.frame_id = "map";  // Always use "map" as the planning frame
//     octomap_with_pose.origin = origin_pose;     // Set the corrected origin
//     octomap_with_pose.octomap = *octomap_msg;

//     // Publish the planning scene diff
//     moveit_msgs::PlanningScene planning_scene;
//     planning_scene.is_diff = true;
//     planning_scene.world.octomap = octomap_with_pose;
//     planning_scene_pub_.publish(planning_scene);
//     ROS_INFO("Published updated OctoMap with corrected origin.");
//   }

// private:
//   ros::Subscriber octomap_sub_;
//   ros::Publisher planning_scene_pub_;
//   tf2_ros::Buffer tf_buffer_;
//   tf2_ros::TransformListener tf_listener_;
// };

// int main(int argc, char **argv)
// {
//   ros::init(argc, argv, "octomap_to_planning_scene_node");
//   ros::NodeHandle nh;
//   OctomapToPlanningScene node(nh);
//   ros::spin();
//   return 0;
// }
#include <ros/ros.h>
#include <octomap_msgs/Octomap.h>
#include <octomap_msgs/OctomapWithPose.h>
#include <moveit_msgs/PlanningScene.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>

class OctomapToPlanningScene
{
public:
  OctomapToPlanningScene(ros::NodeHandle &nh) : tf_listener_(tf_buffer_)
  {
    // Subscribe to the OctoMap topic
    octomap_sub_ = nh.subscribe("/octomap_full", 1, &OctomapToPlanningScene::octomapCallback, this);
    
    // Advertise the planning scene diff
    planning_scene_pub_ = nh.advertise<moveit_msgs::PlanningScene>("/planning_scene", 1);
    
    // Set up a timer to constantly publish the planning scene
    timer_ = nh.createTimer(ros::Duration(1.0), &OctomapToPlanningScene::publishPlanningScene, this);  // Publish every 1 second

    ROS_INFO("Octomap to Planning Scene node started.");
  }

  void octomapCallback(const octomap_msgs::OctomapConstPtr &octomap_msg)
  {
    latest_octomap_ = octomap_msg;  // Store the latest OctoMap message
    ROS_INFO("Received new OctoMap.");
  }

  void publishPlanningScene(const ros::TimerEvent &)
  {
    if (!latest_octomap_)
    {
      ROS_WARN("No OctoMap received yet; planning scene not updated.");
      return;
    }

    std::string planning_frame = "base_link1";  // Set the planning frame

    // Lookup the transform from OctoMap frame to the planning frame
    geometry_msgs::TransformStamped transform_stamped;
    try {
      transform_stamped = tf_buffer_.lookupTransform(
          planning_frame, latest_octomap_->header.frame_id, ros::Time(0), ros::Duration(0.5));
    } catch (tf2::TransformException &ex) {
      ROS_WARN("Transform lookup failed: %s", ex.what());
      return;
    }

    // Create an OctomapWithPose message
    octomap_msgs::OctomapWithPose octomap_with_pose;
    octomap_with_pose.header.stamp = ros::Time::now();
    octomap_with_pose.header.frame_id = planning_frame;
    octomap_with_pose.origin.position.x = transform_stamped.transform.translation.x;
    octomap_with_pose.origin.position.y = transform_stamped.transform.translation.y;
    octomap_with_pose.origin.position.z = transform_stamped.transform.translation.z;
    octomap_with_pose.origin.orientation = transform_stamped.transform.rotation;
    octomap_with_pose.octomap = *latest_octomap_;

    // Create and publish the PlanningScene diff
    moveit_msgs::PlanningScene planning_scene;
    planning_scene.is_diff = true;
    planning_scene.world.octomap = octomap_with_pose;
    planning_scene_pub_.publish(planning_scene);

    ROS_INFO("Published updated planning scene with OctoMap.");
  }

private:
  ros::Subscriber octomap_sub_;
  ros::Publisher planning_scene_pub_;
  ros::Timer timer_;
  octomap_msgs::OctomapConstPtr latest_octomap_;
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
};

int main(int argc, char **argv)
{
  ros::init(argc, argv, "octomap_to_planning_scene_node");
  ros::NodeHandle nh;
  OctomapToPlanningScene node(nh);
  ros::spin();
  return 0;
}


// #include <ros/ros.h>
// #include <octomap_msgs/Octomap.h>
// #include <octomap_msgs/OctomapWithPose.h>
// #include <moveit_msgs/PlanningScene.h>

// class OctomapToPlanningScene
// {
// public:
//   OctomapToPlanningScene(ros::NodeHandle &nh)
//   {
//     // Subscribe to the OctoMap published by your octomap_server.
//     octomap_sub_ = nh.subscribe("/octomap_full", 1, &OctomapToPlanningScene::octomapCallback, this);
//     // Advertise the planning scene diff topic.
//     planning_scene_pub_ = nh.advertise<moveit_msgs::PlanningScene>("/planning_scene", 1);
    
//     // Set up a timer to update the planning scene periodically.
//     timer_ = nh.createTimer(ros::Duration(1.0), &OctomapToPlanningScene::timerCallback, this);
    
//     ROS_INFO("Octomap to Planning Scene Updater started.");
//   }
  
//   void octomapCallback(const octomap_msgs::OctomapConstPtr &octomap_msg)
//   {
//     latest_octomap_ = octomap_msg;
//     ROS_INFO("Received new OctoMap with frame_id: %s", octomap_msg->header.frame_id.c_str());
//   }
  
//   void timerCallback(const ros::TimerEvent &)
//   {
//     if (!latest_octomap_) {
//       ROS_WARN("No OctoMap received yet; planning scene not updated.");
//       return;
//     }

//     moveit_msgs::PlanningScene planning_scene;
//     planning_scene.is_diff = true;

//     octomap_msgs::OctomapWithPose octomap_with_pose;
//     octomap_with_pose.header = latest_octomap_->header; // Use original header
//     octomap_with_pose.octomap = *latest_octomap_;

//     planning_scene.world.octomap = octomap_with_pose;
//     planning_scene_pub_.publish(planning_scene);
//     ROS_INFO("Published planning scene diff with OctoMap data. Header frame_id: %s", planning_scene.world.octomap.header.frame_id.c_str());
//   }

// private:
//   ros::Subscriber octomap_sub_;
//   ros::Publisher planning_scene_pub_;
//   ros::Timer timer_;
//   octomap_msgs::OctomapConstPtr latest_octomap_;
// };

// int main(int argc, char **argv)
// {
//   ros::init(argc, argv, "octomap_to_planning_scene_node");
//   ros::NodeHandle nh;
  
//   OctomapToPlanningScene node(nh);
  
//   ros::spin();
//   return 0;
// }
// #include <ros/ros.h>
// #include <octomap_msgs/Octomap.h>
// #include <octomap_msgs/OctomapWithPose.h>
// #include <moveit_msgs/PlanningScene.h>
// #include <geometry_msgs/PoseStamped.h>

// class OctomapToPlanningScene
// {
// public:
//   OctomapToPlanningScene(ros::NodeHandle &nh)
//   {
//     // Subscribe to the OctoMap topic; adjust if necessary.
//     octomap_sub_ = nh.subscribe("/octomap_full", 1, &OctomapToPlanningScene::octomapCallback, this);
//     // Subscribe to the robot's pose topic; adjust if necessary.
//     robot_pose_sub_ = nh.subscribe("/location_publisher", 1, &OctomapToPlanningScene::robotPoseCallback, this);
//     // Publish the planning scene diff on /planning_scene.
//     planning_scene_pub_ = nh.advertise<moveit_msgs::PlanningScene>("/planning_scene", 1);
//     ROS_INFO("Octomap to Planning Scene node started.");
//   }

//   void octomapCallback(const octomap_msgs::OctomapConstPtr &octomap_msg)
//   {
//     // Create a PlanningScene diff message to clear the old map
//     moveit_msgs::PlanningScene planning_scene_clear;
//     planning_scene_clear.is_diff = true;  // Set to true to indicate a diff
//     planning_scene_clear.world.octomap.header.stamp = ros::Time::now();
//     planning_scene_clear.world.octomap.header.frame_id = "map";
//     planning_scene_clear.world.octomap.octomap.data.clear();  // Clear the octomap data

//     // Publish the planning scene diff to clear the old map
//     planning_scene_pub_.publish(planning_scene_clear);
//     ROS_INFO("Published planning scene diff to clear the old map.");

//     // Create a new PlanningScene diff message with the new map
//     moveit_msgs::PlanningScene planning_scene_new;
//     planning_scene_new.is_diff = true;  // Set to true to indicate a diff

//     // Create an OctomapWithPose object and populate it with the new map
//     octomap_msgs::OctomapWithPose octomap_with_pose;
//     octomap_with_pose.header.stamp = ros::Time::now();
//     octomap_with_pose.header.frame_id = "map";
//     octomap_with_pose.octomap = *octomap_msg;  // Copy the new octomap data

//     // Assign the new OctomapWithPose into the planning scene's world field
//     planning_scene_new.world.octomap = octomap_with_pose;

//     // Update the robot's pose in the planning scene
//     if (robot_pose_.header.stamp != ros::Time(0))
//     {
//       planning_scene_new.robot_state.joint_state.name.push_back("robot_base");
//       planning_scene_new.robot_state.joint_state.position.push_back(0.0);  // Update with the actual joint position
//       planning_scene_new.robot_state.joint_state.velocity.push_back(0.0);
//       planning_scene_new.robot_state.joint_state.effort.push_back(0.0);
//       planning_scene_new.robot_state.joint_state.header = robot_pose_.header;

//       planning_scene_new.robot_state.attached_collision_objects.resize(0);
//       planning_scene_new.robot_state.is_diff = true;
//     }

//     // Publish the planning scene diff with the new map
//     planning_scene_pub_.publish(planning_scene_new);
//     ROS_INFO("Published planning scene diff with the new map and updated robot location.");
//   }

//   void robotPoseCallback(const geometry_msgs::PoseStampedConstPtr &pose_msg)
//   {
//     // Store the latest robot pose
//     robot_pose_ = *pose_msg;
//   }

// private:
//   ros::Subscriber octomap_sub_;
//   ros::Subscriber robot_pose_sub_;
//   ros::Publisher planning_scene_pub_;
//   geometry_msgs::PoseStamped robot_pose_;
// };

// int main(int argc, char **argv)
// {
//   ros::init(argc, argv, "octomap_to_planning_scene_node");
//   ros::NodeHandle nh;
  
//   OctomapToPlanningScene node(nh);
  
//   ros::spin();
//   return 0;
// }

// #include <ros/ros.h>
// #include <octomap_msgs/Octomap.h>
// #include <octomap_msgs/OctomapWithPose.h>
// #include <moveit_msgs/PlanningScene.h>
// #include <geometry_msgs/PoseStamped.h>
// #include <geometry_msgs/Transform.h>

// class OctomapToPlanningScene
// {
// public:
//   OctomapToPlanningScene(ros::NodeHandle &nh)
//   {
//     octomap_sub_ = nh.subscribe("/octomap_full", 1, &OctomapToPlanningScene::octomapCallback, this);
//     robot_pose_sub_ = nh.subscribe("/robot_pose", 1, &OctomapToPlanningScene::robotPoseCallback, this);
//     planning_scene_pub_ = nh.advertise<moveit_msgs::PlanningScene>("/planning_scene", 1);
//     ROS_INFO("Octomap to Planning Scene node started.");
//   }

//   void octomapCallback(const octomap_msgs::OctomapConstPtr &octomap_msg)
//   {
//     // Clear previous OctoMap
//     moveit_msgs::PlanningScene planning_scene_clear;
//     planning_scene_clear.is_diff = true;
//     planning_scene_clear.world.octomap.octomap.data.clear();
//     planning_scene_clear.world.octomap.header.frame_id = "map";
//     planning_scene_pub_.publish(planning_scene_clear);
//     ROS_INFO("Cleared old OctoMap.");

//     // Add new OctoMap
//     moveit_msgs::PlanningScene planning_scene_new;
//     planning_scene_new.is_diff = true;
    
//     octomap_msgs::OctomapWithPose octomap_with_pose;
//     octomap_with_pose.header.stamp = ros::Time::now();
//     octomap_with_pose.header.frame_id = "map";
//     octomap_with_pose.octomap = *octomap_msg;
//     planning_scene_new.world.octomap = octomap_with_pose;

//     // Update robot pose via multi-dof joint state (virtual joint)
//     if (robot_pose_.header.stamp != ros::Time(0))
//     {
//       moveit_msgs::MultiDOFJointState mjs;
//       mjs.joint_names.push_back("virtual_joint"); // Match URDF virtual joint name

//       geometry_msgs::Transform transform;
//       transform.translation.x = robot_pose_.pose.position.x;
//       transform.translation.y = robot_pose_.pose.position.y;
//       transform.translation.z = robot_pose_.pose.position.z;
//       transform.rotation = robot_pose_.pose.orientation;

//       mjs.transforms.push_back(transform);
//       planning_scene_new.robot_state.multi_dof_joint_state = mjs;
//       planning_scene_new.robot_state.is_diff = true;
//     }

//     planning_scene_pub_.publish(planning_scene_new);
//     ROS_INFO("Updated PlanningScene with new OctoMap and robot pose.");
//   }

//   void robotPoseCallback(const geometry_msgs::PoseStampedConstPtr &pose_msg)
//   {
//     robot_pose_ = *pose_msg;
//   }

// private:
//   ros::Subscriber octomap_sub_;
//   ros::Subscriber robot_pose_sub_;
//   ros::Publisher planning_scene_pub_;
//   geometry_msgs::PoseStamped robot_pose_;
// };

// int main(int argc, char **argv)
// {
//   ros::init(argc, argv, "octomap_to_planning_scene_node");
//   ros::NodeHandle nh;
//   OctomapToPlanningScene node(nh);
//   ros::spin();
//   return 0;
// }
// #include <ros/ros.h>
// #include <octomap_msgs/Octomap.h>
// #include <octomap_msgs/OctomapWithPose.h>
// #include <moveit_msgs/PlanningScene.h>
// #include <geometry_msgs/PoseStamped.h>
// #include <nav_msgs/Odometry.h>

// class OctomapToPlanningScene
// {
// public:
//   OctomapToPlanningScene(ros::NodeHandle &nh)
//   {
//     // Subscribe to the OctoMap topic; adjust if necessary.
//     octomap_sub_ = nh.subscribe("/octomap_full", 1, &OctomapToPlanningScene::octomapCallback, this);
//     // Subscribe to the robot's odometry topic; adjust if necessary.
//     odom_sub_ = nh.subscribe("/odom", 1, &OctomapToPlanningScene::odomCallback, this);
//     // Publish the planning scene diff on /planning_scene.
//     planning_scene_pub_ = nh.advertise<moveit_msgs::PlanningScene>("/planning_scene", 1);
//     ROS_INFO("Octomap to Planning Scene node started.");
//   }

//   void octomapCallback(const octomap_msgs::OctomapConstPtr &octomap_msg)
//   {
//     // Create a PlanningScene diff message to clear the old map
//     moveit_msgs::PlanningScene planning_scene_clear;
//     planning_scene_clear.is_diff = true;  // Set to true to indicate a diff
//     planning_scene_clear.world.octomap.header.stamp = ros::Time::now();
//     planning_scene_clear.world.octomap.header.frame_id = "map";
//     planning_scene_clear.world.octomap.octomap.data.clear();  // Clear the octomap data

//     // Publish the planning scene diff to clear the old map
//     planning_scene_pub_.publish(planning_scene_clear);
//     ROS_INFO("Published planning scene diff to clear the old map.");

//     // Create a new PlanningScene diff message with the new map
//     moveit_msgs::PlanningScene planning_scene_new;
//     planning_scene_new.is_diff = true;  // Set to true to indicate a diff

//     // Create an OctomapWithPose object and populate it with the new map
//     octomap_msgs::OctomapWithPose octomap_with_pose;
//     octomap_with_pose.header.stamp = ros::Time::now();
//     octomap_with_pose.header.frame_id = "map";
//     octomap_with_pose.octomap = *octomap_msg;  // Copy the new octomap data

//     // Assign the new OctomapWithPose into the planning scene's world field
//     planning_scene_new.world.octomap = octomap_with_pose;

//     // Update the robot's pose in the planning scene
//     if (robot_pose_.header.stamp != ros::Time(0))
//     {
//       planning_scene_new.robot_state.joint_state.name.push_back("robot_base");
//       planning_scene_new.robot_state.joint_state.position.push_back(0.0);  // Update with the actual joint position
//       planning_scene_new.robot_state.joint_state.velocity.push_back(0.0);
//       planning_scene_new.robot_state.joint_state.effort.push_back(0.0);
//       planning_scene_new.robot_state.joint_state.header = robot_pose_.header;

//       planning_scene_new.robot_state.attached_collision_objects.resize(0);
//       planning_scene_new.robot_state.is_diff = true;
//     }

//     // Publish the planning scene diff with the new map
//     planning_scene_pub_.publish(planning_scene_new);
//     ROS_INFO("Published planning scene diff with the new map and updated robot location.");
//   }

//   void odomCallback(const nav_msgs::OdometryConstPtr &odom_msg)
//   {
//     // Convert the odometry message to a PoseStamped message
//     geometry_msgs::PoseStamped pose;
//     pose.header = odom_msg->header;
//     pose.pose = odom_msg->pose.pose;

//     // Store the latest robot pose
//     robot_pose_ = pose;
//   }

// private:
//   ros::Subscriber octomap_sub_;
//   ros::Subscriber odom_sub_;
//   ros::Publisher planning_scene_pub_;
//   geometry_msgs::PoseStamped robot_pose_;
// };

// int main(int argc, char **argv)
// {
//   ros::init(argc, argv, "octomap_to_planning_scene_node");
//   ros::NodeHandle nh;
  
//   OctomapToPlanningScene node(nh);
  
//   ros::spin();
//   return 0;
// }

// #include <ros/ros.h>
// #include <octomap_msgs/Octomap.h>
// #include <moveit_msgs/PlanningScene.h>
// #include <geometry_msgs/PoseStamped.h>

// class OctomapToPlanningScene
// {
// public:
//   OctomapToPlanningScene(ros::NodeHandle &nh)
//   {
//     // Subscribe to the OctoMap topic; adjust if necessary.
//     octomap_sub_ = nh.subscribe("/octomap_full", 1, &OctomapToPlanningScene::octomapCallback, this);
//     // Subscribe to the robot's pose topic; adjust if necessary.
//     robot_pose_sub_ = nh.subscribe("/location_publisher", 1, &OctomapToPlanningScene::robotPoseCallback, this);
//     // Publish the planning scene diff on /planning_scene.
//     planning_scene_pub_ = nh.advertise<moveit_msgs::PlanningScene>("/planning_scene", 1);
//     ROS_INFO("Octomap to Planning Scene node started.");
//   }

//   void octomapCallback(const octomap_msgs::OctomapConstPtr &octomap_msg)
//   {
//     // Check if the octomap has already been processed
//     if (octomap_processed_)
//     {
//       ROS_INFO("Octomap already processed, ignoring further updates.");
//       return;
//     }

//     // Create a PlanningScene diff message to clear the old map
//     moveit_msgs::PlanningScene planning_scene_clear;
//     planning_scene_clear.is_diff = true;  // Set to true to indicate a diff
//     planning_scene_clear.world.octomap.header.stamp = ros::Time::now();
//     planning_scene_clear.world.octomap.header.frame_id = "map";
//     planning_scene_clear.world.octomap.octomap.data.clear();  // Clear the octomap data

//     // Publish the planning scene diff to clear the old map
//     planning_scene_pub_.publish(planning_scene_clear);
//     ROS_INFO("Published planning scene diff to clear the old map.");

//     // Create a new PlanningScene diff message with the new map
//     moveit_msgs::PlanningScene planning_scene_new;
//     planning_scene_new.is_diff = true;  // Set to true to indicate a diff

//     // Create an OctomapWithPose object and populate it with the new map
//     octomap_msgs::OctomapWithPose octomap_with_pose;
//     octomap_with_pose.header.stamp = ros::Time::now();
//     octomap_with_pose.header.frame_id = "map";
//     octomap_with_pose.octomap = *octomap_msg;  // Copy the new octomap data

//     // Assign the new OctomapWithPose into the planning scene's world field
//     planning_scene_new.world.octomap = octomap_with_pose;

//     // Publish the planning scene diff with the new map
//     planning_scene_pub_.publish(planning_scene_new);
//     ROS_INFO("Published planning scene diff with the new map.");

//     // Set the flag to indicate that the octomap has been processed
//     octomap_processed_ = true;
//   }

//   void robotPoseCallback(const geometry_msgs::PoseStampedConstPtr &pose_msg)
//   {
//     // Create a PlanningScene diff message to update the robot's pose
//     moveit_msgs::PlanningScene planning_scene_update;
//     planning_scene_update.is_diff = true;  // Set to true to indicate a diff

//     // Update the robot's pose in the planning scene
//     planning_scene_update.robot_state.joint_state.name.push_back("robot_base");
//     planning_scene_update.robot_state.joint_state.position.push_back(0.0);  // Update with the actual joint position
//     planning_scene_update.robot_state.joint_state.velocity.push_back(0.0);
//     planning_scene_update.robot_state.joint_state.effort.push_back(0.0);
//     planning_scene_update.robot_state.joint_state.header = pose_msg->header;

//     planning_scene_update.robot_state.attached_collision_objects.resize(0);
//     planning_scene_update.robot_state.is_diff = true;

//     // Publish the planning scene diff with the updated robot location
//     planning_scene_pub_.publish(planning_scene_update);
//     ROS_INFO("Published planning scene diff with the updated robot location.");
//   }

// private:
//   ros::Subscriber octomap_sub_;
//   ros::Subscriber robot_pose_sub_;
//   ros::Publisher planning_scene_pub_;
//   bool octomap_processed_ = false;  // Flag to indicate if the octomap has been processed
// };

// int main(int argc, char **argv)
// {
//   ros::init(argc, argv, "octomap_to_planning_scene_node");
//   ros::NodeHandle nh;
  
//   OctomapToPlanningScene node(nh);
  
//   ros::spin();
//   return 0;
// }


