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

int main(int argc, char** argv) {
    // Initialize the ROS node
    ros::init(argc, argv, "direct_control_with_orientation_node_tf2");
    ros::NodeHandle nh;

    // Publisher for velocity commands
    ros::Publisher cmd_vel_pub = nh.advertise<geometry_msgs::Twist>("/cmd_vel_slow", 10);

    // tf2 buffer and listener
    tf2_ros::Buffer tfBuffer;
    tf2_ros::TransformListener tfListener(tfBuffer);

    // Target position and orientation in the map frame
    double target_x = 2.90;
    double target_y = 1.70;
    double target_yaw = M_PI / 2; // target degrees in radians

    // Define control parameters
    const double linear_speed = 0.3;        // Speed in m/s (Never try linear_speed = 0.5 and angular_speed = 1.0)
    const double angular_speed = 0.25;      // Speed in rad/s
    const double distance_tolerance = 0.05; // Stop within 10 cm of the target
    const double angle_tolerance = 0.025;   // Tolerance for orientation alignment in radians

    ros::Rate rate(10); // Loop rate

    bool position_reached = false; // Flag to track if the position is reached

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
                ROS_INFO("Position reached. Aligning to target orientation...");
            }
        } else {
            // Phase 2: Align to target orientation
            if (std::abs(angle_diff_to_orientation) > angle_tolerance) {
                // Align to the target orientation
                cmd_msg.angular.z = angular_speed * (angle_diff_to_orientation / std::abs(angle_diff_to_orientation));
            } else {
                // Target orientation reached, stop the robot
                ROS_INFO("Target orientation reached. Stopping...");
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

    return 0;
}

/*#include <ros/ros.h>
#include <geometry_msgs/Twist.h>
#include <geometry_msgs/TransformStamped.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/transform_datatypes.h>
#include <tf2/utils.h>
#include <math.h>

class RobotNavigator {
public:
    RobotNavigator() {
        // Initialize ROS publisher and TF listener
        velocity_publisher = nh.advertise<geometry_msgs::Twist>("/cmd_vel", 10);
        tf_listener = std::make_shared<tf2_ros::TransformListener>(tf_buffer);
    }

    void navigateToGoal(double goal_x, double goal_y, double goal_z, double goal_w) {
        ros::Rate rate(10); // Loop frequency
        geometry_msgs::Twist vel_msg;
        bool position_reached = false;
        bool orientation_matched = false;

        while (ros::ok() && (!position_reached || !orientation_matched)) {
            try {
                // Get the transform from "map" to "base_link"
                geometry_msgs::TransformStamped transformStamped = tf_buffer.lookupTransform(
                    "base_link", "map", ros::Time(0), ros::Duration(1.0));

                // Transform goal point to the robot's base frame
                geometry_msgs::PointStamped goal_point_map, goal_point_base;
                goal_point_map.header.frame_id = "map";
                goal_point_map.point.x = goal_x;
                goal_point_map.point.y = goal_y;
                goal_point_map.point.z = 0.0;

                tf2::doTransform(goal_point_map, goal_point_base, transformStamped);

                // Calculate distance and angle to the goal
                double distance = sqrt(pow(goal_point_base.point.x, 2) + pow(goal_point_base.point.y, 2));
                double angle_to_goal = atan2(goal_point_base.point.y, goal_point_base.point.x);

                // Calculate current yaw and target yaw
                double current_yaw = tf2::getYaw(transformStamped.transform.rotation);
                double target_yaw = 2 * atan2(goal_z, goal_w);

                // Handle position adjustment
                if (!position_reached) {
                    if (distance > 0.05) { // Distance threshold for position
                        vel_msg.linear.x = std::min(0.5, 0.5 * distance);
                        vel_msg.angular.z = 0.5 * angle_to_goal;
                    } else {
                        position_reached = true;
                        vel_msg.linear.x = 0.0;
                        vel_msg.angular.z = 0.0;
                    }
                }
                // Handle orientation adjustment
                else if (!orientation_matched) {
                    double yaw_error = target_yaw - current_yaw;
                    yaw_error = atan2(sin(yaw_error), cos(yaw_error)); // Normalize angle

                    if (fabs(yaw_error) > 0.05) { // Angular threshold
                        vel_msg.angular.z = 0.5 * yaw_error;
                    } else {
                        orientation_matched = true;
                        vel_msg.angular.z = 0.0;
                    }
                }

                // Publish velocity commands
                velocity_publisher.publish(vel_msg);
                rate.sleep();
            } catch (tf2::TransformException &ex) {
                ROS_WARN("%s", ex.what());
                ros::Duration(0.1).sleep();
                continue;
            }
        }

        ROS_INFO("Goal position and orientation reached!");
    }

private:
    ros::NodeHandle nh;
    ros::Publisher velocity_publisher;
    tf2_ros::Buffer tf_buffer;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener;
};

int main(int argc, char** argv) {
    ros::init(argc, argv, "robot_navigator");

    RobotNavigator navigator;

    // Example target coordinates in the map frame (x, y, z, w for orientation)
    double target_x = 0.0; // Set target x-coordinate in map frame
    double target_y = 0.0; // Set target y-coordinate in map frame
    double target_z = 0.707; // sin(45°/2)
    double target_w = 0.707; // cos(45°/2)

    // Call navigation function
    navigator.navigateToGoal(target_x, target_y, target_z, target_w);

    return 0;
}*/


/*#include <ros/ros.h>
#include <geometry_msgs/Twist.h>
#include <geometry_msgs/TransformStamped.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/transform_datatypes.h>
#include <tf2/utils.h>
#include <math.h>

class RobotNavigator {
public:
    RobotNavigator() {
        velocity_publisher = nh.advertise<geometry_msgs::Twist>("/cmd_vel", 10);
        tf_listener = std::make_shared<tf2_ros::TransformListener>(tf_buffer);
    }

    void navigateToGoal(double goal_x, double goal_y, double goal_z, double goal_w) {
        ros::Rate rate(10);
        geometry_msgs::Twist vel_msg;
        bool goal_reached = false;
        bool orientation_matched = false;

        while (ros::ok() && (!goal_reached || !orientation_matched)) {
            try {
                // Get transform from "map" frame to "base_link" frame
                geometry_msgs::TransformStamped transformStamped = tf_buffer.lookupTransform(
                    "base_link", "map", ros::Time(0), ros::Duration(1.0));

                // Transform goal coordinates into the robot's base frame
                geometry_msgs::PointStamped goal_point_map;
                geometry_msgs::PointStamped goal_point_base;

                goal_point_map.header.frame_id = "map";
                goal_point_map.point.x = goal_x;
                goal_point_map.point.y = goal_y;
                goal_point_map.point.z = 0.0;

                tf2::doTransform(goal_point_map, goal_point_base, transformStamped);

                // Calculate distance and angle to the goal in base_link frame
                double distance = sqrt(pow(goal_point_base.point.x, 2) + pow(goal_point_base.point.y, 2));
                double angle_to_goal = atan2(goal_point_base.point.y, goal_point_base.point.x);

                // Calculate current yaw from the transform
                double current_yaw = tf2::getYaw(transformStamped.transform.rotation);

                // Calculate desired yaw from goal orientation (z, w)
                double target_yaw = 2 * atan2(goal_z, goal_w);

                // Control logic
                if (!goal_reached) {
                    if (distance > 0.1) { // If far from the goal
                        if (fabs(angle_to_goal) > 0.1) { // If orientation is off
                            vel_msg.linear.x = 0.0;
                            vel_msg.angular.z = 0.2 * angle_to_goal;
                        } else { // Move forward
                            vel_msg.linear.x = 0.5 * distance;
                            vel_msg.angular.z = 0.0;
                        }
                    } else { // Position reached
                        goal_reached = true;
                        vel_msg.linear.x = 0.0;
                        vel_msg.angular.z = 0.0;
                    }
                } else if (!orientation_matched) {
                    // Adjust orientation to match target
                    double yaw_error = target_yaw - current_yaw;
                    yaw_error = atan2(sin(yaw_error), cos(yaw_error)); // Normalize angle

                    if (fabs(yaw_error) > 0.05) {
                        vel_msg.angular.z = 0.2 * yaw_error;
                    } else { // Orientation matched
                        orientation_matched = true;
                        vel_msg.angular.z = 0.0;
                    }
                }

                velocity_publisher.publish(vel_msg);
                rate.sleep();
            }
            catch (tf2::TransformException &ex) {
                ROS_WARN("%s", ex.what());
                ros::Duration(0.5).sleep();
                continue;
            }
        }

        ROS_INFO("Goal position and orientation reached!");
    }

private:
    ros::NodeHandle nh;
    ros::Publisher velocity_publisher;
    tf2_ros::Buffer tf_buffer;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener;
};

int main(int argc, char** argv) {
    ros::init(argc, argv, "robot_navigator");

    RobotNavigator navigator;

    // Example target coordinates in the map frame (x, y, z, w for orientation)
    double target_x = 0.0;
    double target_y = 0.0;
    double target_z = 0.707; // sin(45°/2)
    double target_w = 0.707; // cos(45°/2)

    navigator.navigateToGoal(target_x, target_y, target_z, target_w);

    return 0;
}*/
