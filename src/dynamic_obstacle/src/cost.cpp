/*#include <ros/ros.h>
#include <costmap_2d/costmap_2d.h>
#include <costmap_2d/costmap_2d_ros.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

class CostmapClearer {
public:
    CostmapClearer(tf2_ros::Buffer& tf_buffer)
        : tf_buffer_(tf_buffer) {
        // Initialize the costmap with a TF buffer
        costmap_ros_ = new costmap_2d::Costmap2DROS("global_costmap", tf_buffer_);
        costmap_ = costmap_ros_->getCostmap();

        ROS_INFO("CostmapClearer initialized.");
    }

    ~CostmapClearer() {
        delete costmap_ros_;
    }

    void clearRegion(double min_x, double min_y, double max_x, double max_y) {
        int mx_min, my_min, mx_max, my_max;

        // Convert world coordinates to map coordinates
        costmap_->worldToMapEnforceBounds(min_x, min_y, mx_min, my_min);
        costmap_->worldToMapEnforceBounds(max_x, max_y, mx_max, my_max);

        // Iterate over the region and clear it
        for (int mx = mx_min; mx <= mx_max; ++mx) {
            for (int my = my_min; my <= my_max; ++my) {
                costmap_->setCost(mx, my, costmap_2d::FREE_SPACE); // Set to free space
            }
        }

        ROS_INFO("Cleared specified region in costmap.");
    }

private:
    tf2_ros::Buffer& tf_buffer_;
    costmap_2d::Costmap2DROS* costmap_ros_;
    costmap_2d::Costmap2D* costmap_;
};

int main(int argc, char** argv) {
    ros::init(argc, argv, "costmap_clearer_node");
    ros::NodeHandle nh;

    // TF buffer and listener
    tf2_ros::Buffer tf_buffer;
    tf2_ros::TransformListener tf_listener(tf_buffer);

    // Instantiate CostmapClearer
    CostmapClearer clearer(tf_buffer);

    // Example: Clear a region
    double min_x = -100.0, min_y = -100.0, max_x = 100.0, max_y = 100.0;
    clearer.clearRegion(min_x, min_y, max_x, max_y);

    ros::spin();
    return 0;
}*/

/*#include <ros/ros.h>
#include <costmap_2d/costmap_2d_ros.h>
#include <geometry_msgs/PoseStamped.h>
#include <nav_msgs/OccupancyGrid.h>
#include <std_srvs/Empty.h>
#include <tf2_ros/transform_listener.h>  // Use tf2_ros for ROS Melodic

#include <costmap_2d/costmap_2d.h>
#include <costmap_2d/costmap_layer.h>
#include <costmap_2d/cost_values.h>

void clearRegionInPixels(costmap_2d::Costmap2D* costmap, unsigned int x_min, unsigned int y_min, unsigned int x_max, unsigned int y_max) {
    // Ensure the region is within map bounds
    unsigned int map_width = costmap->getSizeInCellsX();
    unsigned int map_height = costmap->getSizeInCellsY();

    if (x_min >= map_width || y_min >= map_height ||
        x_max >= map_width || y_max >= map_height) {
        ROS_WARN("Region is out of map bounds. Cannot clear.");
        return;
    }

    // Loop through the specified region and clear the cells
    for (unsigned int mx = x_min; mx <= x_max; ++mx) {
        for (unsigned int my = y_min; my <= y_max; ++my) {
            costmap->setCost(mx, my, costmap_2d::FREE_SPACE); // Set to free space
        }
    }

    ROS_INFO("Cleared the specified region in the costmap.");
}

int main(int argc, char** argv) {
    ros::init(argc, argv, "clear_costmap_region_pixels");
    ros::NodeHandle nh;

    // Create a costmap
    // costmap_2d::Costmap2D costmap(100, 100, 0.1, 0.0, 0.0); // 100x100 grid with 10cm resolution
    costmap_2d::Costmap2DROS costmap("global_costmap", nh);
    costmap.start();

    // Define the region to clear (in pixel/grid coordinates)
    unsigned int x_min = 1, y_min = 1, x_max = 99, y_max = 99;

    // Clear the user-defined region
    clearRegionInPixels(costmap.getCostmap(), x_min, y_min, x_max, y_max);

    return 0;
}*/

/*#include <ros/ros.h>
#include <nav_msgs/OccupancyGrid.h>
#include <std_srvs/Empty.h>

ros::Publisher costmap_pub;
ros::Subscriber costmap_sub;
nav_msgs::OccupancyGrid modified_costmap;
bool costmap_received = false;

// Callback to get the costmap
void costmapCallback(const nav_msgs::OccupancyGrid::ConstPtr& msg) {
    // Store the received costmap for modification
    modified_costmap = *msg;
    costmap_received = true;
}

// Timer callback to clear the region periodically
void clearRegionCallback(const ros::TimerEvent&) {
    if (!costmap_received) {
        ROS_WARN("Costmap data not received yet.");
        return;
    }

    // Define the region to clear
    int x_min = 0, x_max = 1000; // Example grid cell indices
    int y_min = 0, y_max = 1000;

    // Modify only the defined region
    for (int x = x_min; x < x_max; ++x) {
        for (int y = y_min; y < y_max; ++y) {
            int index = y * modified_costmap.info.width + x;
            if (index >= 0 && index < modified_costmap.data.size()) {
                modified_costmap.data[index] = 0; // Clear the cell (e.g., set to free space)
            }
        }
    }

    // Publish the modified costmap
    costmap_pub.publish(modified_costmap);
    ROS_INFO("Cleared specified region of the costmap.");
}

int main(int argc, char** argv) {
    ros::init(argc, argv, "cost_node");
    ros::NodeHandle nh;

    // Subscribe to the costmap
    costmap_sub = nh.subscribe("/move_base_node/global_costmap/costmap", 1, costmapCallback);

    // Publisher to the same costmap topic
    costmap_pub = nh.advertise<nav_msgs::OccupancyGrid>("/move_base_node/global_costmap/costmap", 1);

    // Timer to periodically clear the region every second
    ros::Timer timer = nh.createTimer(ros::Duration(1.0), clearRegionCallback);

    ros::spin();

    return 0;
}*/

#include <ros/ros.h>
#include <nav_msgs/Odometry.h>
#include <geometry_msgs/Twist.h>
#include <std_srvs/Empty.h>
#include <std_msgs/String.h>

std_msgs::String sub_command;
std_msgs::String condition;
bool active = false;

void dynamicCallback(const std_msgs::String::ConstPtr&text){
    sub_command.data = text->data;
    ROS_INFO("[COST HEAR]: %s", sub_command.data.c_str());

    condition.data = "ACTIVATE_FIRST_STATE";

    //ROS_INFO("Received Plan: %s : %s", sub_command.data.c_str(), condition.data.c_str());

    if(sub_command == condition) {
      active = true;
      sub_command.data = "";
    }
}

int main(int argc, char** argv) {
  ros::init(argc, argv, "cost_node");
  ros::NodeHandle nh;

  ros::ServiceClient clear_costmap_client = nh.serviceClient<std_srvs::Empty>("/move_base_node/clear_costmaps");
  ros::Subscriber plan_sub_ = nh.subscribe("/dynamic_plan", 10, dynamicCallback);

  if(!clear_costmap_client.waitForExistence(ros::Duration(5.0))) {
    ROS_ERROR("ERROR!");
    return -1;
  }

  ros::Rate rate(10.0);

  while (ros::ok()) {
    std_srvs::Empty srv;

    if(active) {
        if(clear_costmap_client.call(srv)) {
        ROS_INFO("[COST INFO]: GOOD");
        } else {
        ROS_ERROR("[COST INFO]: BAD");
        }
        active = false;
    }
    // ros::Duration(1.0).sleep();
    ros::spinOnce();
    rate.sleep(); // so rviz won't crash
  }

  return 0;
}