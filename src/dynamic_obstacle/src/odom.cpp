#include <ros/ros.h>
#include <nav_msgs/Odometry.h>
#include <geometry_msgs/Twist.h>

double robot_x, robot_y;

void odomCallback(const nav_msgs::Odometry::ConstPtr& msg){
  ros::Duration(1.0).sleep();
  robot_x = msg->pose.pose.position.x;
  robot_y = msg->pose.pose.position.y;
  ROS_INFO("Robot Position [ODOM]: [x: %f, y: %f]", robot_x, robot_y);
}

int main(int argc, char** argv){
  ros::init(argc, argv, "odom_node");
  ros::NodeHandle nh;

  ros::Subscriber odom_sub = nh.subscribe("/odom", 10, odomCallback);
  ros::Rate rate(1);

  while (ros::ok()){
    ros::spinOnce();
    rate.sleep(); // so rviz won't crash
  }

  return 0;
}