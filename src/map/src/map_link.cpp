#include <ros/ros.h>
#include <tf2_ros/static_transform_broadcaster.h>
#include <geometry_msgs/TransformStamped.h>

int main(int argc, char **argv)
{
  ros::init(argc, argv, "dummy_map_tf_broadcaster");
  ros::NodeHandle nh;

  // Create a static transform broadcaster
  static tf2_ros::StaticTransformBroadcaster static_broadcaster;
  geometry_msgs::TransformStamped static_transformStamped;

  // Set the transform: identity transform from "world" to "map"
  static_transformStamped.header.stamp = ros::Time::now();
  static_transformStamped.header.frame_id = "world";  // Parent frame
  static_transformStamped.child_frame_id  = "map";      // Child frame

  static_transformStamped.transform.translation.x = 0.0;
  static_transformStamped.transform.translation.y = 0.0;
  static_transformStamped.transform.translation.z = 0.0;
  static_transformStamped.transform.rotation.x = 0.0;
  static_transformStamped.transform.rotation.y = 0.0;
  static_transformStamped.transform.rotation.z = 0.0;
  static_transformStamped.transform.rotation.w = 1.0;

  // Broadcast the static transform (it only needs to be sent once)
  static_broadcaster.sendTransform(static_transformStamped);
  ROS_INFO("Dummy transform published: world -> map");

  ros::spin();  // Keep the node alive so that the transform remains in the tf tree
  return 0;
}
