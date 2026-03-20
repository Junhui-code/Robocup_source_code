#include <ros/ros.h>
#include <nav_msgs/Odometry.h>
#include <geometry_msgs/Twist.h>
#include <tf2_ros/transform_listener.h>
#include <geometry_msgs/TransformStamped.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <move_base_msgs/MoveBaseAction.h>
#include <actionlib/client/simple_action_client.h>

typedef actionlib::SimpleActionClient<move_base_msgs::MoveBaseAction> MoveBaseClient;

double goal_x, goal_y, goal_oz, goal_ow, robot_x, robot_y, robot_z;
double been = 0;

void goalCallback(const move_base_msgs::MoveBaseActionGoal::ConstPtr& msg) {
  double x = msg->goal.target_pose.pose.position.x;
  double y = msg->goal.target_pose.pose.position.y;
  double oz = msg->goal.target_pose.pose.orientation.z;
  double ow = msg->goal.target_pose.pose.orientation.w;
  goal_x = x;
  goal_y = y;
  goal_oz = oz;
  goal_ow = ow;
  //ROS_INFO("Goal Position: [x: %f, y: %f]", msg->goal.target_pose.pose.position.x, msg->goal.target_pose.pose.position.y);
}

int main(int argc, char** argv) {
  ros::init(argc, argv, "goal_node");
  ros::NodeHandle nh;
  ros::Subscriber goal_sub = nh.subscribe("/move_base/goal", 10, goalCallback);

  tf2_ros::Buffer tfBuffer;
  tf2_ros::TransformListener tfListener(tfBuffer);

  MoveBaseClient ac("move_base", true);

  ROS_INFO("Waiting for the move_base action server...");
  ac.waitForServer(ros::Duration(5.0));
  move_base_msgs::MoveBaseGoal goal;
  move_base_msgs::MoveBaseGoal big_goal;

  ros::Rate rate(5);

  

  while(ros::ok()){
    try {
      geometry_msgs::TransformStamped transformStamped = tfBuffer.lookupTransform("map", "base_link", ros::Time(0));

      robot_x = transformStamped.transform.translation.x;
      robot_y = transformStamped.transform.translation.y;
      robot_z = transformStamped.transform.translation.z;

      //ROS_INFO("Robot Position [TF2M]: [x: %.2f, y: %.2f, z: %.2f]", robot_x, robot_y, robot_z);
      
    } catch (tf2::TransformException& ex) {
      ROS_WARN("%s", ex.what());
    }

    if(((robot_x - 2.90) * (robot_x - 2.90) + (robot_y - 1.70) * (robot_y - 1.70) <= 2) && been == 0) {
      been = 1;
      goal.target_pose.header.frame_id = "map";
      goal.target_pose.header.stamp = ros::Time::now();

      goal.target_pose.pose.position.x = 2.90;
      goal.target_pose.pose.position.y = 1.70;
      goal.target_pose.pose.orientation.z = 0.7;
      goal.target_pose.pose.orientation.w = 0.7;

      ROS_INFO("Sending goal...");
      ac.sendGoal(goal);
      ac.waitForResult();

      if(ac.getState() == actionlib::SimpleClientGoalState::SUCCEEDED){
        ROS_INFO("GREAT");
        ac.cancelGoal();
      } else {
        ROS_INFO("BAD");
      }

      goal.target_pose.header.frame_id = "map";
      goal.target_pose.header.stamp = ros::Time::now();

      goal.target_pose.pose.position.x = goal_x;
      goal.target_pose.pose.position.y = goal_y;
      goal.target_pose.pose.orientation.z = goal_oz;
      goal.target_pose.pose.orientation.w = goal_ow;

      ROS_INFO("Sending goal...");
      ac.sendGoal(goal);
      ac.waitForResult();

      if(ac.getState() == actionlib::SimpleClientGoalState::SUCCEEDED){
        ROS_INFO("GREAT");
        ac.cancelGoal();
      } else {
        ROS_INFO("BAD");
      }
    }


    ROS_INFO("[x: %.2f, y: %.2f, z: %.2f, been: %.2f]", robot_x, robot_y, robot_z, been);

    ros::spinOnce();
    rate.sleep();
  }

  return 0;
}