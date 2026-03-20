#include <ros/ros.h>
#include <geometry_msgs/Twist.h>
#include <geometry_msgs/TransformStamped.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/transform_datatypes.h>
#include <tf2/utils.h>
#include <math.h>
#include <std_msgs/String.h>

bool active = false;
double east_x, east_y, east_yaw, west_x, west_y, west_yaw;
std_msgs::String pub_command;
std_msgs::String sub_command;
std_msgs::String condition;

// Function to compute Euclidean distance
double computeDistance(double x1, double y1, double x2, double y2) {
    return std::sqrt(std::pow(x2 - x1, 2) + std::pow(y2 - y1, 2));
}

// Normalize angle to [-pi, pi]
double normalizeAngle(double angle) {
    while (angle > M_PI) angle -= 2.0 * M_PI;
    while (angle < -M_PI) angle += 2.0 * M_PI;
    return angle;
}

void dynamicCallback(const std_msgs::String::ConstPtr&text){
  sub_command.data = text->data;
  ROS_INFO("[DOS2 HEAR]: %s", sub_command.data.c_str());
}

int main(int argc, char** argv) {
    // Initialize the ROS node
    ros::init(argc, argv, "direct_control_with_orientation_node_tf2");
    ros::NodeHandle nh;

    nh.getParam("east_x", east_x);
    nh.getParam("east_y", east_y);
    nh.getParam("east_yaw", east_yaw);
    nh.getParam("west_x", west_x);
    nh.getParam("west_y", west_y);
    nh.getParam("west_yaw", west_yaw);

    ros::Publisher plan_pub_ = nh.advertise<std_msgs::String>("/dynamic_plan", 10);
    ros::Subscriber plan_sub_ = nh.subscribe("/dynamic_plan", 10, dynamicCallback);

    // Publisher for velocity commands
    ros::Publisher cmd_vel_pub = nh.advertise<geometry_msgs::Twist>("/cmd_vel_slow", 10);

    // tf2 buffer and listener
    tf2_ros::Buffer tfBuffer;
    tf2_ros::TransformListener tfListener(tfBuffer);

    while(ros::ok()) {

    // Target position and orientation in the map frame
        double target_x;
        double target_y;
        double target_yaw; // target degrees in radians

        // Define control parameters
        const double linear_speed = 0.3;        // Speed in m/s (Never try linear_speed = 0.5 and angular_speed = 1.0)
        const double angular_speed = 0.3;      // Speed in rad/s
        const double distance_tolerance = 0.03; // Stop within 10 cm of the target
        const double angle_tolerance = 0.03;   // Tolerance for orientation alignment in radians

        ros::Rate rate(10); // Loop rate

        bool position_reached = false; // Flag to track if the position is reached


        condition.data = "ACTIVATE_SECOND_STATE_EAST";

        // ROS_INFO("Received Plan: %s : %s", sub_command.data.c_str(), condition.data.c_str());

        if(sub_command == condition) {
          target_x = east_x;
          target_y = east_y;
          target_yaw = east_yaw;
          active = true;
          sub_command.data = "";
        }

        condition.data = "ACTIVATE_SECOND_STATE_WEST";

        // ROS_INFO("Received Plan: %s : %s", sub_command.data.c_str(), condition.data.c_str());

        if(sub_command == condition) {
          target_x = west_x;
          target_y = west_y;
          target_yaw = west_yaw;
          active = true;
          sub_command.data = "";
        }

        if(active) {

            while (ros::ok()) {

                geometry_msgs::TransformStamped transformStamped;

                try {
                    // Get the robot's current transform in the map frame
                    transformStamped = tfBuffer.lookupTransform("map", "base_link", ros::Time(0));
                } catch (tf2::TransformException &ex) {
                    ROS_WARN("%s", ex.what());
                    ros::Duration(0.1).sleep();
                    continue;
                }

                // Current robot position and orientation
                double current_x = transformStamped.transform.translation.x;
                double current_y = transformStamped.transform.translation.y;

                // Extract yaw from the quaternion
                tf2::Quaternion q(
                    transformStamped.transform.rotation.x,
                    transformStamped.transform.rotation.y,
                    transformStamped.transform.rotation.z,
                    transformStamped.transform.rotation.w
                );
                double current_yaw = tf2::getYaw(q);

                // Compute the distance and angle to the target
                double distance = computeDistance(current_x, current_y, target_x, target_y);
                double angle_to_target = std::atan2(target_y - current_y, target_x - current_x);
                double angle_diff_to_target = normalizeAngle(angle_to_target - current_yaw);
                double angle_diff_to_orientation = normalizeAngle(target_yaw - current_yaw);

                geometry_msgs::Twist cmd_msg;

                if (!position_reached) {
                    // Phase 1: Move to target position
                    if (distance > distance_tolerance) {
                        if (std::abs(angle_diff_to_target) > angle_tolerance) {
                            // Align to face the target
                            cmd_msg.angular.z = angular_speed * (angle_diff_to_target / std::abs(angle_diff_to_target));
                        } else {
                            // Move towards the target
                            cmd_msg.linear.x = std::min(linear_speed, distance);
                        }
                    } else {
                        // Position reached, switch to orientation alignment
                        position_reached = true;
                        ROS_INFO("[DOS2 INFO]: Position reached. Aligning to target orientation...");
                    }
                } else {
                    // Phase 2: Align to target orientation
                    if (std::abs(angle_diff_to_orientation) > angle_tolerance) {
                        // Align to the target orientation
                        cmd_msg.angular.z = angular_speed * (angle_diff_to_orientation / std::abs(angle_diff_to_orientation));
                    } else {
                        // Target orientation reached, stop the robot
                        ROS_INFO("[DOS2 INFO]: Target orientation reached. Stopping...");
                        break;
                    }
                }

                // Publish the velocity command
                cmd_vel_pub.publish(cmd_msg);

                rate.sleep();

            }

            // Stop the robot
            geometry_msgs::Twist stop_msg;
            cmd_vel_pub.publish(stop_msg);
            
            pub_command.data = "ACTIVATE_THIRD_STATE";
            plan_pub_.publish(pub_command);
            ROS_INFO("[DOS2 DONE]: ACTIVATE_THIRD_STATE");
            active = false;

        }
        
        ros::spinOnce();
        rate.sleep(); //so rviz won't crash

    }

    return 0;
}