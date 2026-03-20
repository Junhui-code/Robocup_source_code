#include <ros/ros.h>
#include <tf2_ros/transform_listener.h>
#include <geometry_msgs/TransformStamped.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <std_msgs/String.h>

double robot_x, robot_y, robot_z;
bool active = true;
double east_x, east_y, west_x, west_y;
std_msgs::String pub_command;
std_msgs::String sub_command;
std_msgs::String condition;

void dynamicCallback(const std_msgs::String::ConstPtr&text){
    sub_command.data = text->data;
    ROS_INFO("[DOS1 HEAR]: %s", sub_command.data.c_str());
    condition.data = "ACTIVATE_FIRST_STATE";

    // ROS_INFO("Received Plan: %s : %s", sub_command.data.c_str(), condition.data.c_str());

    if(sub_command == condition) {
      active = true;
      sub_command.data = "";
    }
}

int main(int argc, char** argv) {
  ros::init(argc, argv, "first_state_node");
  ros::NodeHandle nh;

  nh.getParam("east_x", east_x);
  nh.getParam("east_y", east_y);
  nh.getParam("west_x", west_x);
  nh.getParam("west_y", west_y);

  ros::Publisher plan_pub_ = nh.advertise<std_msgs::String>("/dynamic_plan", 10);
  ros::Subscriber plan_sub_ = nh.subscribe("/dynamic_plan", 10, dynamicCallback);

  tf2_ros::Buffer tfBuffer;
  tf2_ros::TransformListener tfListener(tfBuffer);

  ros::Rate rate(10.0);

  while(ros::ok()) {
    if(active) {
      try {
        geometry_msgs::TransformStamped transformStamped = tfBuffer.lookupTransform("map", "base_link", ros::Time(0));

        robot_x = transformStamped.transform.translation.x;
        robot_y = transformStamped.transform.translation.y;
        robot_z = transformStamped.transform.translation.z;

        ROS_INFO("[DOS1 INFO]: [x: %.2f, y: %.2f, z: %.2f]", robot_x, robot_y, robot_z);
      
      } catch (tf2::TransformException& ex) {
        ROS_WARN("%s", ex.what());
      }

      if((robot_x - east_x) * (robot_x - east_x) + (robot_y - east_y) * (robot_y - east_y) <= 0.5) {
        pub_command.data = "ACTIVATE_SECOND_STATE_EAST";
        plan_pub_.publish(pub_command);
        ROS_INFO("[DOS1 DONE]: ACTIVATE_SECOND_STATE");
        active = false;
      } else if((robot_x - west_x) * (robot_x - west_x) + (robot_y - west_y) * (robot_y - west_y) <= 0.5) {
        pub_command.data = "ACTIVATE_SECOND_STATE_WEST";
        plan_pub_.publish(pub_command);
        ROS_INFO("[DOS1 DONE]: ACTIVATE_SECOND_STATE");
        active = false;
      }

    }
    ros::spinOnce();
    rate.sleep(); //so rviz won't crash
  }
  return 0;
}