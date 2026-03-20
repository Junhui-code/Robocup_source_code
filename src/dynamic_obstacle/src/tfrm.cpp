#include <ros/ros.h>
#include <tf/transform_listener.h>
#include <geometry_msgs/PointStamped.h>

int main(int argc, char** argv) {
  ros::init(argc, argv, "tfrm_node");
  ros::NodeHandle nh;

  tf::TransformListener listener;

  ros::Rate rate(10.0);

  while(ros::ok()) {
    tf::StampedTransform transform;
    try {
      //listener.waitForTransform("map", "base_link", ros::Time::now(), ros::Duration(1.0));
      listener.lookupTransform("map", "base_link", ros::Time(0), transform);

      ROS_INFO("Robot Position [TFRM]: [x: %.2f, y: %.2f, z: %.2f]",
      transform.getOrigin().x(),
      transform.getOrigin().y(),
      transform.getOrigin().z());
    } catch (tf::TransformException &ex) {
      ROS_WARN("%s", ex.what());
      ros::Duration(1.0).sleep();
      continue;
    }
    ros::spinOnce();
    rate.sleep(); //so rviz won't crash
  }
  return 0;
}