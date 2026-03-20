#include <ros/ros.h>
#include <nav_msgs/Odometry.h>
#include <geometry_msgs/Twist.h>
#include <std_srvs/Empty.h>
#include <std_msgs/String.h>
#include <sstream>


double robot_x, robot_y;
std_msgs::String pub_command;
std_msgs::String sub_command;
std_msgs::String condition;
std_msgs::String obs_command;

bool active = false;

ros::Time reset_time;
ros::Time current_time;
ros::Duration elapsed_time;

/*void odomCallback(const nav_msgs::Odometry::ConstPtr& msg){
  ros::Duration(1.0).sleep();
  robot_x = msg->pose.pose.position.x;
  robot_y = msg->pose.pose.position.y;
  ROS_INFO("Robot Position: [x: %f, y: %f]", robot_x, robot_y);
}*/

void obstructionCallback(const std_msgs::String::ConstPtr&text){
    obs_command.data = text->data;
    //ROS_INFO("[MAIN HEAR]: %s", obs_command.data.c_str());
}

void dynamicCallback(const std_msgs::String::ConstPtr&text){
    sub_command.data = text->data;
    ROS_INFO("[MAIN HEAR]: %s", sub_command.data.c_str());

    condition.data = "ACTIVATE_SECOND_STATE_EAST";

    if(sub_command == condition) {
      active = true;
      sub_command.data = "";
    }

    condition.data = "ACTIVATE_SECOND_STATE_WEST";

    if(sub_command == condition) {
      active = true;
      sub_command.data = "";
    }

    condition.data = "GIVE_UP";

    if(sub_command == condition) {
      active = false;
    }
}

int main(int argc, char** argv){
  ros::init(argc, argv, "manu_node");
  ros::NodeHandle nh;

  //ros::Subscriber odom_sub = nh.subscribe("/odom", 10, odomCallback);
  ros::Subscriber dynamic_sub = nh.subscribe("/dynamic_plan", 10, dynamicCallback);
  ros::Subscriber obs_sub = nh.subscribe("/obstruction", 10, obstructionCallback);
  ros::Publisher plan_pub_ = nh.advertise<std_msgs::String>("/dynamic_plan", 10);
  ros::Publisher vel_pub = nh.advertise<geometry_msgs::Twist>("/cmd_vel_fast", 10);
  ros::Rate rate(10);

  while (ros::ok()){

    reset_time = ros::Time::now();

    if(active) {

      geometry_msgs::Twist msg;

      condition.data = "PLAN LEFT";

      if(sub_command == condition) {
        ROS_INFO("[MAIN INFO]: MOVING LEFT");

        for(int i = 0; i < 2; i++) {
          msg.linear.x = 0.0;
          msg.linear.y = 0.2;
          msg.angular.z = 0.0;
          vel_pub.publish(msg);
          ros::Duration(0.5).sleep();
        }


        for(int i = 0; i < 30;) {
          current_time = ros::Time::now();
          elapsed_time = current_time - reset_time;
          ros::spinOnce();
          condition.data = "FREE";
          if(obs_command == condition) {
            msg.linear.x = 0.4;
            msg.linear.y = 0.0;
            msg.angular.z = 0.0;
            vel_pub.publish(msg);
            i++;
          }else{
            msg.linear.x = 0.0;
            msg.linear.y = 0.0;
            msg.angular.z = 0.0;
            vel_pub.publish(msg);
            if(elapsed_time.toSec() > 8){
              ROS_INFO("LEFT PLAN TIME OUT");
              for(int i = 0; i < 2; i++) {
                msg.linear.x = -0.2;
                msg.linear.y = 0.0;
                msg.angular.z = 0.0;
                vel_pub.publish(msg);
                ros::Duration(0.5).sleep();
              }
              break;
            }
          }
          ros::Duration(0.1).sleep();
        }

        for(int i = 0; i < 2; i++) {
          msg.linear.x = 0.0;
          msg.linear.y = -0.2;
          msg.angular.z = 0.0;
          vel_pub.publish(msg);
          ros::Duration(0.5).sleep();
        }

        active = false;
      }

      condition.data = "PLAN RIGHT";

      if(sub_command == condition) {
        ROS_INFO("[MAIN INFO]: MOVING RIGHT");

        for(int i = 0; i < 2; i++) {
          msg.linear.x = 0.0;
          msg.linear.y = -0.2;
          msg.angular.z = 0.0;
          vel_pub.publish(msg);
          ros::Duration(0.5).sleep();
        }

        for(int i = 0; i < 30;) {
          current_time = ros::Time::now();
          elapsed_time = current_time - reset_time;
          ros::spinOnce();
          condition.data = "FREE";
          if(obs_command == condition) {
            msg.linear.x = 0.4;
            msg.linear.y = 0.0;
            msg.angular.z = 0.0;
            vel_pub.publish(msg);
            i++;
          }else{
            msg.linear.x = 0.0;
            msg.linear.y = 0.0;
            msg.angular.z = 0.0;
            vel_pub.publish(msg);
            if(elapsed_time.toSec() > 8){
              ROS_INFO("RIGHT PLAN TIME OUT");
              for(int i = 0; i < 2; i++) {
                msg.linear.x = -0.2;
                msg.linear.y = 0.0;
                msg.angular.z = 0.0;
                vel_pub.publish(msg);
                ros::Duration(0.5).sleep();
              }
              break;
            }
          }
          ros::Duration(0.1).sleep();
        }

        for(int i = 0; i < 2; i++) {
          msg.linear.x = 0.0;
          msg.linear.y = 0.2;
          msg.angular.z = 0.0;
          vel_pub.publish(msg);
          ros::Duration(0.5).sleep();
          active = false;
        }
      }

      sub_command.data = "";

      msg.linear.x = 0.0;
      msg.linear.y = 0.0;
      msg.angular.z = 0.0;
      vel_pub.publish(msg);

      if(!active) {
        ros::Duration(16).sleep();
        pub_command.data = "ACTIVATE_FIRST_STATE";
        plan_pub_.publish(pub_command);
        ROS_INFO("[MAIN DONE]: ACTIVATE_FIRST_STATE");
      }

    }

    condition.data = "GIVE_UP";

    if(sub_command == condition) {
      ros::Duration(16).sleep();
      pub_command.data = "ACTIVATE_FIRST_STATE";
      plan_pub_.publish(pub_command);
      ROS_INFO("[MAIN DONE]: ACTIVATE_FIRST_STATE");
    }

    ros::spinOnce();
    rate.sleep(); //so rviz won't crash
  }

  return 0;
}