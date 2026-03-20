#include <ros/ros.h>
#include <geometry_msgs/Twist.h>

int main(int argc, char** argv){
  ros::init(argc, argv, "stop_node");
  ros::NodeHandle nh;

  ros::Publisher vel_pub = nh.advertise<geometry_msgs::Twist>("/cmd_vel_slow", 10);
  ros::Rate rate(1);

  while (ros::ok()){
    geometry_msgs::Twist msg;
    msg.linear.x = 0.0;
    msg.angular.z = 0.0;
    vel_pub.publish(msg);
    //ros::Duration(13.0).sleep();

    /*msg.linear.x = 0.1;
    msg.angular.z = -0.5;
    vel_pub.publish(msg);
    ros::Duration(13.0).sleep();*/

    ros::spinOnce();
    rate.sleep(); //so rviz won't crash
  }

  return 0;
}