#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <pcl_ros/point_cloud.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_types.h>

#include <opencv2/opencv.hpp>
#include <string>
#include <fstream>

class MapExtruder
{
public:
  MapExtruder(ros::NodeHandle &nh)
  {
    // Get parameters (set these via a launch file or parameter server)
    nh.param<std::string>("map_file", map_file_, "map.pgm");
    nh.param<double>("resolution", resolution_, 0.05);
    nh.param<double>("origin_x", origin_x_, 0.0);
    nh.param<double>("origin_y", origin_y_, 0.0);
    // You can also set parameters for extrusion range and step if needed.
    nh.param<double>("extrude_z_min", extrude_z_min_, 0.0);
    nh.param<double>("extrude_z_max", extrude_z_max_, 50.0);
    nh.param<double>("extrude_z_step", extrude_z_step_, 1.0);

    // Define the wall color as BGR values (default: black)
    int wall_b, wall_g, wall_r;
    nh.param("wall_color_b", wall_b, 0);
    nh.param("wall_color_g", wall_g, 0);
    nh.param("wall_color_r", wall_r, 0);
    wall_color_ = cv::Vec3b((uchar)wall_b, (uchar)wall_g, (uchar)wall_r);

    ROS_INFO("Attempting to load map file: %s", map_file_.c_str());

    // Check if the file exists using standard file I/O
    std::ifstream ifile(map_file_.c_str());
    if (!ifile)
    {
      ROS_ERROR("File not found or inaccessible: %s", map_file_.c_str());
      ros::shutdown();
      return;
    }
    else
    {
      ROS_INFO("File exists: %s", map_file_.c_str());
    }

    // Determine the file extension
    std::string ext = map_file_.substr(map_file_.find_last_of(".") + 1);

    // Load the map image using OpenCV
    if(ext == "pgm")
    {
      // Load as grayscale and convert to BGR for color comparison
      cv::Mat gray = cv::imread(map_file_, cv::IMREAD_GRAYSCALE);
      if(gray.empty())
      {
        ROS_ERROR("Failed to load map image (grayscale) from: %s", map_file_.c_str());
        ros::shutdown();
        return;
      }
      cv::cvtColor(gray, map_image_, cv::COLOR_GRAY2BGR);
      ROS_INFO("Map image loaded from: %s (loaded as grayscale and converted to BGR)", map_file_.c_str());
    }
    else
    {
      // For other formats, load as a color image directly
      map_image_ = cv::imread(map_file_, cv::IMREAD_COLOR);
      if(map_image_.empty())
      {
        ROS_ERROR("Failed to load map image (color) from: %s", map_file_.c_str());
        ros::shutdown();
        return;
      }
      ROS_INFO("Map image loaded from: %s", map_file_.c_str());
    }

    // Create publisher for the extruded wall point cloud
    cloud_pub_ = nh.advertise<sensor_msgs::PointCloud2>("extruded_wall", 1, true);

    // Extrude the map and publish
    extrudeMap();
  }

private:
  void extrudeMap()
  {
    // Create a PCL point cloud
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);
    cloud->header.frame_id = "map";

    // Loop over the image pixels (y is row, x is column)
    for (int row = 0; row < map_image_.rows; ++row)
    {
      for (int col = 0; col < map_image_.cols; ++col)
      {
        cv::Vec3b pixel = map_image_.at<cv::Vec3b>(row, col);

        // Check if the pixel color matches the wall color.
        // You can add a tolerance if necessary.
        if (pixel == wall_color_)
        {
          // Compute the world coordinates for the center of the pixel.
          double wx = origin_x_ + (col + 0.5) * resolution_;
          double wy = origin_y_ + (map_image_.rows - row - 0.5) * resolution_; // Flip y-axis if needed

          // Extrude along z from extrude_z_min_ to extrude_z_max_ with the specified step.
          for (double z = extrude_z_min_; z <= extrude_z_max_; z += extrude_z_step_)
          {
            pcl::PointXYZ point;
            point.x = wx;
            point.y = wy;
            point.z = z;
            cloud->points.push_back(point);
          }
        }
      }
    }

    cloud->width = cloud->points.size();
    cloud->height = 1;
    cloud->is_dense = true;

    // Convert to ROS message and publish
    sensor_msgs::PointCloud2 cloud_msg;
    pcl::toROSMsg(*cloud, cloud_msg);
    cloud_msg.header.stamp = ros::Time::now();

    cloud_pub_.publish(cloud_msg);
    ROS_INFO("Extruded wall point cloud published with %lu points.", cloud->points.size());
  }

  // Parameters
  std::string map_file_;
  double resolution_;
  double origin_x_;
  double origin_y_;
  double extrude_z_min_;
  double extrude_z_max_;
  double extrude_z_step_;
  cv::Vec3b wall_color_;

  // Map image
  cv::Mat map_image_;

  // ROS publisher
  ros::Publisher cloud_pub_;
};

int main(int argc, char **argv)
{
  ros::init(argc, argv, "map_extruder_node");
  ros::NodeHandle nh("~");

  MapExtruder extruder(nh);

  ros::spin();
  return 0;
}
