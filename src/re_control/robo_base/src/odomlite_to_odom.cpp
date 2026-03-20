#include <ros/ros.h>
#include <nav_msgs/Odometry.h>
//#include <robo_base/OdometryLite.h>
#include <robo_base/RoboclawData.h>
#include <tf/transform_broadcaster.h>
  
ros::Publisher odom_pub;

void odom_cb( const robo_base::RoboclawData::ConstPtr & msg )
{
  static tf::TransformBroadcaster odom_tf;
  // odometry message
  nav_msgs::Odometry out;
  out.pose.pose = msg->pose;
  out.twist.twist = msg->twist;
  out.header = msg->header;
  out.child_frame_id = msg->child_frame_id;
  odom_pub.publish(out);

  // tf transform
  geometry_msgs::TransformStamped transform;
  transform.header = msg->header;
  transform.child_frame_id = msg->child_frame_id;
  transform.transform.translation.x = msg->pose.position.x;
  transform.transform.translation.y = msg->pose.position.y;
  transform.transform.translation.z = msg->pose.position.z;
  transform.transform.rotation = msg->pose.orientation;
  odom_tf.sendTransform(transform);
}

int main(int argc, char ** argv)
{
  ros::init(argc, argv, "robo_base_node");
  ros::NodeHandle nh;

  ros::Subscriber s = nh.subscribe("roboclaw_data", 20, &odom_cb);
  odom_pub = nh.advertise<nav_msgs::Odometry>("odom", 20);

  ros::spin();
}
