#include <ros/ros.h>
#include <sensor_msgs/LaserScan.h>
#include <cmath>
#include <limits>
#include <deque>
#include <std_msgs/String.h>
#include <sstream>

bool active = false;
std_msgs::String pub_command;
std_msgs::String sub_command;
std_msgs::String condition;

void dynamicCallback(const std_msgs::String::ConstPtr&text){
    sub_command.data = text->data;
    ROS_INFO("[DOS3 HEAR]: %s", sub_command.data.c_str());
    condition.data = "ACTIVATE_THIRD_STATE";

    // ROS_INFO("Received Plan: %s : %s", sub_command.data.c_str(), condition.data.c_str());

    if(sub_command == condition) {
      active = true;
      sub_command.data = "";
    }
}

class ObstacleDetector
{
public:
    ObstacleDetector()
        : prev_obstacle_in_neg_range_(false), prev_obstacle_in_pos_range_(false),
          debounce_count_neg_(0), debounce_count_pos_(0)
    {
        // Subscribe to the laser scan topic
        laser_sub_ = nh_.subscribe("/base_scan_front", 10, &ObstacleDetector::laserCallback, this);
        plan_pub_ = nh_.advertise<std_msgs::String>("/dynamic_plan", 10);
        plan_sub_ = nh_.subscribe("/dynamic_plan", 10, dynamicCallback);
    }

private:
    ros::NodeHandle nh_;
    ros::Subscriber laser_sub_;
    ros::Publisher plan_pub_;
    ros::Subscriber plan_sub_;

    
    
    // State variables to track the previous detection status
    bool prev_obstacle_in_neg_range_;
    bool prev_obstacle_in_pos_range_;
    bool middle_latch = true;

    // Debounce counters and thresholds
    int debounce_count_neg_;
    int debounce_count_pos_;
    const int debounce_threshold_ = 1; // Require 1 consecutive detections for confirmation

    

    void laserCallback(const sensor_msgs::LaserScan::ConstPtr& msg)
    {
        std_msgs::String text;
        std::stringstream ss;

        // Get the LaserScan parameters
        const std::vector<float>& ranges = msg->ranges;
        float angle_increment = msg->angle_increment;
        float angle_min = msg->angle_min;

        // Define -5 to 5 degrees in radians
        const float angle_negative_limit = -5.0 * M_PI / 180.0;
        const float angle_positive_limit = 5.0 * M_PI / 180.0;

        // Find indices corresponding to -5 to 0 degrees
        int neg_start_idx = std::max(0, (int)std::ceil((angle_negative_limit - angle_min) / angle_increment));
        int neg_end_idx = std::min((int)ranges.size() - 1, (int)std::floor((0.0 - angle_min) / angle_increment));

        // Find indices corresponding to 0 to 5 degrees
        int pos_start_idx = std::max(0, (int)std::ceil((0.0 - angle_min) / angle_increment));
        int pos_end_idx = std::min((int)ranges.size() - 1, (int)std::floor((angle_positive_limit - angle_min) / angle_increment));

        // Ensure indices are valid
        if (neg_start_idx >= ranges.size() || neg_end_idx < 0 || pos_start_idx >= ranges.size() || pos_end_idx < 0)
        {
            ROS_WARN("Invalid indices for LaserScan range.");
            return;
        }

        // Check for obstacles in each range
        bool obstacle_in_neg_range = false;
        bool obstacle_in_pos_range = false;

        // Check for obstacles in -5 to 0 degrees
        for (int i = neg_start_idx; i <= neg_end_idx; ++i)
        {
            if (i >= 0 && i < ranges.size() && std::isfinite(ranges[i]) && ranges[i] < 0.5) // Threshold distance (e.g., 0.5 meter)
            {
                obstacle_in_neg_range = true;
                break;
            }
        }

        // Check for obstacles in 0 to 5 degrees
        for (int i = pos_start_idx; i <= pos_end_idx; ++i)
        {
            if (i >= 0 && i < ranges.size() && std::isfinite(ranges[i]) && ranges[i] < 0.5) // Threshold distance (e.g., 0.5 meter)
            {
                obstacle_in_pos_range = true;
                break;
            }
        }

        // ROS_INFO("%s, %s", obstacle_in_neg_range ? "true" : "false", obstacle_in_pos_range ? "true" : "false");

        // Apply debounce logic for the negative range (-5 to 0 degrees)
        if (obstacle_in_neg_range && !obstacle_in_pos_range)
        {
            debounce_count_neg_++;
            if (debounce_count_neg_ == debounce_threshold_ && !middle_latch && active)
            {
                active = false;
                text.data = "PLAN LEFT";
                plan_pub_.publish(text);
                ROS_INFO("[DOS3 DONE]: PLAN LEFT");
                prev_obstacle_in_neg_range_ = true; // Update state after confirmed detection
            }
        }
        else
        {
            debounce_count_neg_ = 0;
            prev_obstacle_in_neg_range_ = false; // Reset state if no obstacle
        }

        // Apply debounce logic for the positive range (0 to 5 degrees)
        if (obstacle_in_pos_range && !obstacle_in_neg_range)
        {
            debounce_count_pos_++;
            if (debounce_count_pos_ == debounce_threshold_ && !middle_latch && active)
            {
                active = false;
                text.data = "PLAN RIGHT";
                plan_pub_.publish(text);
                ROS_INFO("[DOS3 DONE]: PLAN RIGHT");
                prev_obstacle_in_pos_range_ = true; // Update state after confirmed detection
            }
        }
        else
        {
            debounce_count_pos_ = 0;
            prev_obstacle_in_pos_range_ = false; // Reset state if no obstacle
        }

        // Middle latch
        if (obstacle_in_pos_range && obstacle_in_neg_range)
        {
            middle_latch = true;
        }
        else if (!obstacle_in_pos_range && !obstacle_in_neg_range)
        {
            middle_latch = false;
        }
    }
};

int main(int argc, char** argv)
{
    ros::init(argc, argv, "scan_node");
    ObstacleDetector detector;
    ros::spin();
    return 0;
}