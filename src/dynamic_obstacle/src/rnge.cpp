#include <dynamic_reconfigure/Reconfigure.h>
#include <dynamic_reconfigure/Config.h>
#include <ros/ros.h>
#include <nav_msgs/Odometry.h>
#include <geometry_msgs/Twist.h>
#include <tf2_ros/transform_listener.h>
#include <geometry_msgs/TransformStamped.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <costmap_2d/ObstaclePluginConfig.h>

void updateDWAPlannerspeed(double max_speed) {
  ros::NodeHandle nh;
  ros::ServiceClient client = nh.serviceClient<dynamic_reconfigure::Reconfigure>("/move_base_node/global_costmap/obstacle_layer/set_parameters");

  dynamic_reconfigure::ReconfigureRequest srv_req;
  dynamic_reconfigure::ReconfigureResponse srv_resp;
  dynamic_reconfigure::DoubleParameter param;
  dynamic_reconfigure::Config conf;

  param.name = "obstacle_range";
  param.value = max_speed;
  conf.doubles.push_back(param);

  srv_req.config = conf;

  if(client.call(srv_req, srv_resp)) {
    //ROS_INFO("Updated DWAPlanner velocity to: %f", max_speed);
  } else {
    ROS_INFO("FAILED");
  }
}

double robot_x, robot_y, robot_z, robot_speed;

/*void odomCallback(const nav_msgs::Odometry::ConstPtr& msg){
  robot_x = msg->pose.pose.position.x;
  robot_y = msg->pose.pose.position.y;
  ROS_INFO("Robot Position: [x: %f, y: %f]", robot_x, robot_y);
}*/

int main(int argc, char** argv) {
  ros::init(argc, argv, "rnge_node");
  ros::NodeHandle nh;

  //ros::Subscriber odom_sub = nh.subscribe("/odom", 1, odomCallback);

  tf2_ros::Buffer tfBuffer;
  tf2_ros::TransformListener tfListener(tfBuffer);

  ros:: Rate rate(10);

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

    if((robot_x - 0) * (robot_x - 0) + (robot_y - 0) * (robot_y - 0) <= 2) {
      //robot_speed = 0.20;
      robot_speed = 0.5;
    }else{
      robot_speed = 4.0;
    }

    updateDWAPlannerspeed(robot_speed);

    ROS_INFO("[x: %.2f, y: %.2f, z: %.2f, vel: %.2f]", robot_x, robot_y, robot_z, robot_speed);

    ros::spinOnce();
    rate.sleep();
  }
  return 0;
}

/*#include <ros/ros.h>

int main(int argc, char** argv) {
    // Initialize the ROS node
    ros::init(argc, argv, "rnge_node");
    ros::NodeHandle nh;

    // Define the parameter name and new value
    std::string param_name = "move_base_node/local_costmap/obstacle_layer/obstacle_range";
    double new_value = 0.5; // Set your desired obstacle range value here

    // Update the parameter
    if (nh.hasParam(param_name)) {
        nh.setParam(param_name, new_value);
        ROS_INFO("Updated parameter '%s' to %f", param_name.c_str(), new_value);
    } else {
        ROS_WARN("Parameter '%s' does not exist on the parameter server.", param_name.c_str());
    }

    return 0;
}*/
