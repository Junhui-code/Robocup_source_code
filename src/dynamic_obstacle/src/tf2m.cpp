#include <ros/ros.h>
#include <tf2_ros/transform_listener.h>
#include <geometry_msgs/TransformStamped.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>

int main(int argc, char** argv) {
    ros::init(argc, argv, "print_coordinates_and_yaw");
    ros::NodeHandle nh;

    tf2_ros::Buffer tfBuffer;
    tf2_ros::TransformListener tfListener(tfBuffer);

    ros::Rate rate(10.0);
    while (ros::ok()) {
        try {
            // Replace "target_frame" and "source_frame" with your frame IDs
            geometry_msgs::TransformStamped transformStamped = tfBuffer.lookupTransform("map", "base_link", ros::Time(0));

            // Get x, y coordinates
            double x = transformStamped.transform.translation.x;
            double y = transformStamped.transform.translation.y;

            // Extract quaternion
            tf2::Quaternion quat(
                transformStamped.transform.rotation.x,
                transformStamped.transform.rotation.y,
                transformStamped.transform.rotation.z,
                transformStamped.transform.rotation.w
            );

            // Convert quaternion to yaw
            double roll, pitch, yaw;
            tf2::Matrix3x3(quat).getRPY(roll, pitch, yaw);

            ROS_INFO("x: %f, y: %f, yaw: %f", x, y, yaw);
        } catch (tf2::TransformException& ex) {
            ROS_WARN("%s", ex.what());
        }

        rate.sleep();
    }

    return 0;
}

/*#include <ros/ros.h>
#include <tf2_ros/transform_listener.h>
#include <geometry_msgs/TransformStamped.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>

double robot_x, robot_y, robot_z;

int main(int argc, char** argv) {
  ros::init(argc, argv, "tf2m_node");
  ros::NodeHandle nh;

  tf2_ros::Buffer tfBuffer;
  tf2_ros::TransformListener tfListener(tfBuffer);

  ros::Rate rate(10.0);

  while(ros::ok()) {
    try {
      geometry_msgs::TransformStamped transformStamped = tfBuffer.lookupTransform("map", "base_link", ros::Time(0));

      robot_x = transformStamped.transform.translation.x;
      robot_y = transformStamped.transform.translation.y;
      robot_z = transformStamped.transform.translation.z;

      ROS_INFO("Robot Position [TF2M]: [x: %.2f, y: %.2f, z: %.2f]", robot_x, robot_y, robot_z);
      
    } catch (tf2::TransformException& ex) {
      ROS_WARN("%s", ex.what());
    }
    ros::spinOnce();
    rate.sleep(); //so rviz won't crash
  }
  return 0;
}*/