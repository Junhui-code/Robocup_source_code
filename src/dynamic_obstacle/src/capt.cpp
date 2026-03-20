#include <ros/ros.h>
#include <sensor_msgs/LaserScan.h>
#include <vector>
#include <limits> // For std::numeric_limits
#include <cmath>  // For std::isnan, std::isinf>
#include <sstream> // For std::ostringstream
#include <geometry_msgs/Twist.h>
#include <std_msgs/String.h>

//float line[180];
//std::vector<float> line;
//XmlRpc::XmlRpcValue line;

class ObstacleDetector
{
public:
    ObstacleDetector()
    {
        // Subscribe to the laser scan topic
        laser_sub_ = nh_.subscribe("/base_scan_front", 10, &ObstacleDetector::lidarCallback, this);
        //plan_pub_ = nh_.advertise<std_msgs::String>("/dynamic_plan", 10);
        //plan_sub_ = nh_.subscribe("/dynamic_plan", 10, dynamicCallback);
        //vel_pub = nh_.advertise<geometry_msgs::Twist>("/cmd_vel_slow", 10);
        //nh_.getParam("boundary", line);
    }

private:
    ros::NodeHandle nh_;
    ros::Subscriber laser_sub_;
    //ros::Publisher plan_pub_;
    //ros::Publisher vel_pub;
    //ros::Subscriber plan_sub_;

    void lidarCallback(const sensor_msgs::LaserScan::ConstPtr& msg) {
        geometry_msgs::Twist mesg;

        // Fixed angular range: -90° to 90° (-PI/2 to PI/2 radians)
        float range_min = (-M_PI / 180) * 90;
        float range_max = (M_PI / 180) * 90;

        // Bin size as 5% of the total range
        float bin_size = (range_max - range_min) * (1.0 / 180.0); // 5% of range
        int num_bins = static_cast<int>((range_max - range_min) / bin_size);

        // Initialize bins to store minimum distances
        std::vector<float> min_distances(num_bins, std::numeric_limits<float>::infinity());

        // Iterate over all range measurements
        for (size_t i = 0; i < msg->ranges.size(); ++i) {
            float angle = msg->angle_min + i * msg->angle_increment; // Angle for this index
            float distance = msg->ranges[i];                        // Distance value

            // Skip invalid range values (e.g., NaN or infinity)
            if (std::isnan(distance) || std::isinf(distance)) {
                continue;
            }

            // Only process angles within the desired range
            if (angle >= range_min && angle <= range_max) {
                // Determine the bin index for the current angle
                int bin_index = static_cast<int>((angle - range_min) / bin_size);

                // Update the minimum distance for the bin
                if (distance < min_distances[bin_index]) {
                    min_distances[bin_index] = distance;
                }
            }
        }

        // Replace infinity values (empty bins) with a placeholder, e.g., -1
        for (float& dist : min_distances) {
            if (dist == std::numeric_limits<float>::infinity()) {
                dist = -1.0; // Use -1 to indicate no valid data in the bin
            }
        }

        // Convert the vector to a comma-separated string
        std::ostringstream oss;
        oss << "{";
        for (size_t i = 0; i < min_distances.size(); ++i) {
            oss << min_distances[i];
            if (i < min_distances.size() - 1) {
                oss << ", "; // for comma separation
            }
        }
        oss << "}";

        // Print the resulting array of minimum distances
        ROS_INFO("Capture: %s", oss.str().c_str());
    }
};

int main(int argc, char** argv)
{
    ros::init(argc, argv, "side_node");
    ObstacleDetector detector;
    ros::spin();
    return 0;
}