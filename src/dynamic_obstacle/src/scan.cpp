#include <ros/ros.h>
#include <sensor_msgs/LaserScan.h>
#include <cmath>
#include <limits>
#include <deque>
#include <std_msgs/String.h>
#include <sstream>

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
    }

private:
    ros::NodeHandle nh_;
    ros::Subscriber laser_sub_;
    ros::Publisher plan_pub_;
    ros::Time reset_time = ros::Time::now();
    ros::Time current_time;
    ros::Duration elapsed_time;
    
    // State variables to track the previous detection status
    bool prev_obstacle_in_neg_range_;
    bool prev_obstacle_in_pos_range_;
    bool middle_latch = true;
    bool prev_middle_latch = true;

    // Debounce counters and thresholds
    int debounce_count_neg_;
    int debounce_count_pos_;
    const int debounce_threshold_ = 1; // Require 3 consecutive detections for confirmation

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
            if (i >= 0 && i < ranges.size() && std::isfinite(ranges[i]) && ranges[i] < 1.0) // Threshold distance (e.g., 1 meter)
            {
                obstacle_in_neg_range = true;
                break;
            }
        }

        // Check for obstacles in 0 to 5 degrees
        for (int i = pos_start_idx; i <= pos_end_idx; ++i)
        {
            if (i >= 0 && i < ranges.size() && std::isfinite(ranges[i]) && ranges[i] < 1.0) // Threshold distance (e.g., 1 meter)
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
            if (debounce_count_neg_ == debounce_threshold_ && !middle_latch)
            {
                text.data = "PLAN LEFT";
                plan_pub_.publish(text);
                ROS_INFO("PLAN LEFT");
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
            if (debounce_count_pos_ == debounce_threshold_ && !middle_latch)
            {
                text.data = "PLAN RIGHT";
                plan_pub_.publish(text);
                ROS_INFO("PLAN RIGHT");
                prev_obstacle_in_pos_range_ = true; // Update state after confirmed detection
            }
        }
        else
        {
            debounce_count_pos_ = 0;
            prev_obstacle_in_pos_range_ = false; // Reset state if no obstacle
        }

        // Middle latch
        if (obstacle_in_pos_range && obstacle_in_neg_range && !middle_latch)
        {
            middle_latch = true;
            current_time = ros::Time::now();
            elapsed_time = current_time - reset_time;
            reset_time = current_time;
            ROS_INFO("%.2f seconds outside middle", elapsed_time.toSec());
        }
        else if (!obstacle_in_pos_range && !obstacle_in_neg_range && middle_latch)
        {
            middle_latch = false;
            current_time = ros::Time::now();
            elapsed_time = current_time - reset_time;
            reset_time = current_time;
            ROS_INFO("%.2f seconds inside middle", elapsed_time.toSec());
        }

        // ROS_INFO("%s , %s", prev_obstacle_in_pos_range_ ? "TRUE" : "FALSE", prev_obstacle_in_neg_range_ ? "TRUE" : "FALSE");
    }
};

int main(int argc, char** argv)
{
    ros::init(argc, argv, "scan_node");
    ObstacleDetector detector;
    ros::spin();
    return 0;
}

/*#include <ros/ros.h>
#include <sensor_msgs/LaserScan.h>
#include <cmath>
#include <limits>

class ObstacleDetector
{
public:
    ObstacleDetector()
    {
        // Subscribe to the laser scan topic
        laser_sub_ = nh_.subscribe("/base_scan_front", 10, &ObstacleDetector::laserCallback, this);
    }

private:
    ros::NodeHandle nh_;
    ros::Subscriber laser_sub_;

    void laserCallback(const sensor_msgs::LaserScan::ConstPtr& msg)
    {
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
            if (i >= 0 && i < ranges.size() && std::isfinite(ranges[i]) && ranges[i] < 1.0) // Threshold distance (e.g., 1 meter)
            {
                obstacle_in_neg_range = true;
                break;
            }
        }

        // Check for obstacles in 0 to 5 degrees
        for (int i = pos_start_idx; i <= pos_end_idx; ++i)
        {
            if (i >= 0 && i < ranges.size() && std::isfinite(ranges[i]) && ranges[i] < 1.0) // Threshold distance (e.g., 1 meter)
            {
                obstacle_in_pos_range = true;
                break;
            }
        }

        // Print the results
        if (obstacle_in_neg_range && obstacle_in_pos_range)
        {
            ROS_INFO("Obstacle detected in both ranges (-5 to 0 and 0 to 5 degrees).");
        }
        else if (obstacle_in_neg_range)
        {
            ROS_INFO("Obstacle detected within -5 to 0 degrees.");
        }
        else if (obstacle_in_pos_range)
        {
            ROS_INFO("Obstacle detected within 0 to 5 degrees.");
        }
        else
        {
            ROS_INFO("No obstacle detected within +-5 degrees.");
        }
    }
};

int main(int argc, char** argv)
{
    ros::init(argc, argv, "obstacle_detector");
    ObstacleDetector detector;
    ros::spin();
    return 0;
}*/


/*#include <ros/ros.h>
#include <sensor_msgs/LaserScan.h>
#include <cmath>
#include <limits>

class ObstacleDetector
{
public:
    ObstacleDetector()
    {
        // Subscribe to the laser scan topic
        laser_sub_ = nh_.subscribe("/base_scan_front", 10, &ObstacleDetector::laserCallback, this);
    }

private:
    ros::NodeHandle nh_;
    ros::Subscriber laser_sub_;

    void laserCallback(const sensor_msgs::LaserScan::ConstPtr& msg)
    {
        // Get the LaserScan parameters
        const std::vector<float>& ranges = msg->ranges;
        float angle_increment = msg->angle_increment;
        float angle_min = msg->angle_min;
        float angle_max = msg->angle_max;

        // Define ±15 degrees in radians
        const float angle_limit = 5.0 * M_PI / 180.0;

        // Find indices corresponding to ±15 degrees
        int start_idx = std::max(0, (int)std::ceil((angle_limit - angle_min) / angle_increment));
        int end_idx = std::min((int)ranges.size() - 1, (int)std::floor((-angle_limit - angle_min) / angle_increment));

        // Ensure start_idx and end_idx are valid
        if (start_idx >= ranges.size() || end_idx < 0)
        {
            ROS_WARN("Invalid indices for LaserScan range.");
            return;
        }

        // Check for obstacles within range
        bool obstacle_detected = false;
        for (int i = end_idx; i <= start_idx; ++i)
        {
            if (i >= 0 && i < ranges.size() && std::isfinite(ranges[i]) && ranges[i] < 1.0) // Threshold distance (e.g., 1 meter)
            {
                obstacle_detected = true;
                break;
            }
        }

        // Print the result
        if (obstacle_detected)
        {
            ROS_INFO("Obstacle detected within +-5 degrees.");
        }
        else
        {
            ROS_INFO("No obstacle detected within +-5 degrees.");
        }
    }
};

int main(int argc, char** argv)
{
    ros::init(argc, argv, "obstacle_detector");
    ObstacleDetector detector;
    ros::spin();
    return 0;
}*/