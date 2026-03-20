#include <ros/ros.h>
#include <string>
#include <tf/transform_broadcaster.h>
#include <yaml-cpp/yaml.h>
#include "std_msgs/String.h"
#include <cstdlib>
#include <iostream>


#define DIR_NORTH 0.0

class TfPublisher
{
  public:
   struct Location
   {
     std::string place;
     double x;
     double y;
     double z;
     double theta;
   };

  protected:
   ros::NodeHandle pnh_;
   ros::Subscriber refresh_tf_sub;
   std::string filePath_location_aricc;

   std::vector<Location> location_;
   bool triggered_flag_;

  public:
   TfPublisher() : pnh_("~")
   {
      ROS_INFO("Launch");
      updateFilePaths();
      refresh_tf_sub = pnh_.subscribe("refresh_tf_event_in", 1, &TfPublisher::eventInCallBack, this);

      if (!getLocation())
        return;
   }

   ~TfPublisher(void) {}

   bool getDirection(std::string dir, double &th)
   {
     if (dir == "NORTH")      th = 0.0 * M_PI + DIR_NORTH;
     else if (dir == "WEST")  th = 0.5 * M_PI + DIR_NORTH;
     else if (dir == "SOUTH") th = 1.0 * M_PI + DIR_NORTH;
     else if (dir == "EAST")  th = 1.5 * M_PI + DIR_NORTH;
     else if (dir == "SOUTHEAST")  th = 1.25 * M_PI + DIR_NORTH;
     else if (dir == "SOUTHWEST")  th = 0.75 * M_PI + DIR_NORTH;
     else if (dir == "NORTHWEST")  th = 0.25 * M_PI + DIR_NORTH;
     else if (dir == "NORTHEAST")  th = 1.75 * M_PI + DIR_NORTH;
     else
     {
      try
      {
        th = std::stod(dir);
      }
      catch(const std::exception& e)
      {
        th = 0.0;
        ROS_WARN("[location_publisher] %s is not in direction list, set as default 0", dir.c_str());
      }
     }

     return true;
   }

  bool getLocation()
  {
    location_.clear();
    try
    {
      // Load YAML file
      YAML::Node root_node = YAML::LoadFile(filePath_location_aricc);

      // Check if the root node is a map
      if (root_node.IsMap())
      {
        // Check if the "locations" key exists and is a sequence
        if (root_node["locations"] && root_node["locations"].IsSequence())
        {
          // Process nodes in the "locations" sequence
          YAML::Node locations_node = root_node["locations"];
          for (const auto &node : locations_node)
          {
            Location lo;
            lo.place = node["place"].as<std::string>();
            lo.x = node["x"].as<double>();
            lo.y = node["y"].as<double>();
            lo.z = node["z"].as<double>();
            lo.theta = node["dir"].as<double>();  // Assuming 'dir' represents theta
            location_.push_back(lo);
          }
        }
        else
        {
          ROS_ERROR("Invalid YAML file format. 'locations' key is missing or not a sequence.");
          return false;
        }
      }
      else
      {
        ROS_ERROR("Invalid YAML file format. Root node must be a map.");
        return false;
      }
    }
    catch (const std::exception &e)
    {
      ROS_ERROR("Failed to load parameters from the YAML file: %s. Error: %s", filePath_location_aricc.c_str(), e.what());
      return false;
    }
    return true;
  }

  void updateFilePaths() 
  {
    const char* rosPackagePath = std::getenv("ROS_PACKAGE_PATH");

    if (rosPackagePath) 
    {
      std::string pathList = rosPackagePath;
      size_t posHome = pathList.find("/home");

      if (posHome != std::string::npos) 
      {
        size_t posNextSlash = pathList.find('/', posHome + 1);
        size_t posEndWorkspace = pathList.find("/src", posNextSlash);

        if (posNextSlash != std::string::npos && posEndWorkspace != std::string::npos) 
        {
          std::string basePackagePath = pathList.substr(0, posNextSlash);
          std::string workspacePath = pathList.substr(posNextSlash + 1, posEndWorkspace - posNextSlash - 1);
          filePath_location_aricc = basePackagePath + "/" + workspacePath + "/src/re_machines/rc_work/aricc_rcwork_task/config/location.yaml";

          ROS_INFO("\nFile paths updated based on ROS_PACKAGE_PATH: %s\n", filePath_location_aricc.c_str());
          return;
        }
      }
    }

    ROS_ERROR("Workspace path not found in ROS_PACKAGE_PATH. Using default paths.");
  }

   void eventInCallBack(const std_msgs::String::ConstPtr &msg)
   {
      if (msg->data == "triggered")
      {
        if(getLocation())
        {
          ROS_INFO("Get Location Succeed.");
          triggered_flag_ = true;
        }
        else
          ROS_WARN("%s: Failed!", ros::this_node::getName().c_str());
      }
   }

    void waitForTrigger()
    {
      if (triggered_flag_)
      {
        ros::Duration(0.1).sleep(); // Adjust the sleep duration as needed
        ROS_INFO("Waiting");
        triggered_flag_ = false;
      }
    }

   void broadcast()
   {
     static tf::TransformBroadcaster br;
     tf::Transform transform;
     for (size_t i = 0; i < location_.size(); ++i)
     {
       transform.setOrigin(tf::Vector3(location_.at(i).x, location_.at(i).y,
                                         location_.at(i).z));
       tf::Quaternion q;
       q.setRPY(0, 0, location_.at(i).theta);
       transform.setRotation(q);
       br.sendTransform(tf::StampedTransform(transform, ros::Time::now(),
                                               "map", location_.at(i).place));
     }
   }
};

int main(int argc, char** argv)
{
  ros::init(argc, argv, "location_publisher");
  TfPublisher tf_pub;
  ros::Rate loop_rate(10.0);


  while (ros::ok())
  {
    tf_pub.waitForTrigger();
    tf_pub.broadcast();
    loop_rate.sleep();
    ros::spinOnce();;
  }

  return 0;
}
