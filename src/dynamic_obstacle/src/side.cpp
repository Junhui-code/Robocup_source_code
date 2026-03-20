#include <ros/ros.h>
#include <sensor_msgs/LaserScan.h>
#include <vector>
#include <limits> // For std::numeric_limits
#include <cmath>  // For std::isnan, std::isinf>
#include <sstream> // For std::ostringstream
#include <geometry_msgs/Twist.h>
#include <std_msgs/String.h>

std::vector<float> pixel(180, 0);

/*float line[] = {0.257, 0.253, 0.25, 0.246, 0.242, 0.24, 0.239, 0.233, 0.231, 0.225, 0.224, 0.221, 0.217, 0.218, 0.22, 0.216, 0.216, 0.218, 0.21, 0.214, 0.219, 0.217, 0.205, 0.207, 0.202, 0.201, 0.196, 0.194, 0.199, 0.198, 0.191, 0.194, 0.193, 0.189, 0.189, 0.188, 0.185, 0.186, 0.189, 0.184, 0.187, 0.187, 0.179, 0.18, 0.186, 0.186, 0.181, 0.188, 0.187, 0.183, 0.181, 0.182, 0.186, 0.192, 0.183, 0.188, 0.186, 0.188, 0.191, 0.187, 0.192, 0.187, 0.197, 0.187, 0.199, 0.193, 0.201, 0.199, 0.202, 0.209, 0.209, 0.21, 0.204, 0.209, 0.215, 0.215, 0.228, 0.22, 0.225, 0.225, 0.233, 0.235, 0.243, 0.241, 0.24, 0.244, 0.25, 0.25, 0.253, 0.252, 0.251, 0.234, 0.238, 0.232, 0.229, 0.23, 0.221, 0.22, 0.22, 0.212, 0.211, 0.211, 0.208, 0.206, 0.206, 0.201, 0.199, 0.2, 0.2, 0.192, 0.194, 0.189, 0.187, 0.191, 0.19, 0.187, 0.189, 0.189, 0.183, 0.186, 0.179, 0.177, 0.178, 0.178, 0.181, 0.175, 0.175, 0.178, 0.179, 0.176, 0.175, 0.179, 0.176, 0.181, 0.178, 0.181, 0.179, 0.173, 0.179, 0.177, 0.183, 0.18, 0.184, 0.184, 0.181, 0.188, 0.184, 0.187, 0.191, 0.187, 0.187, 0.191, 0.192, 0.189, 0.197, 0.193, 0.199, 0.2, 0.199, 0.202, 0.204, 0.206, 0.207, 0.208, 0.206, 0.208, 0.214, 0.209, 0.215, 0.209, 0.22, 0.222, 0.221, 0.229, 0.232, 0.23, 0.235, 0.238, 0.241, 0.243};*/

/*float line[] = {0.232, 0.231, 0.235, 0.236, 0.235, 0.235, 0.237, 0.236, 0.239, 0.232, 0.236, 0.236, 0.232, 0.238, 0.238, 0.235, 0.24, 0.236, 0.248, 0.243, 0.251, 0.25, 0.251, 0.256, 0.258, 0.263, 0.259, 0.258, 0.262, 0.271, 0.274, 0.274, 0.277, 0.274, 0.276, 0.261, 0.256, 0.249, 0.244, 0.238, 0.23, 0.235, 0.229, 0.223, 0.224, 0.219, 0.21, 0.212, 0.207, 0.206, 0.195, 0.196, 0.198, 0.187, 0.184, 0.185, 0.185, 0.177, 0.183, 0.176, 0.172, 0.173, 0.173, 0.172, 0.166, 0.166, 0.164, 0.163, 0.161, 0.16, 0.162, 0.161, 0.159, 0.163, 0.153, 0.155, 0.158, 0.16, 0.155, 0.156, 0.155, 0.154, 0.153, 0.15, 0.149, 0.153, 0.15, 0.151, 0.157, 0.153, 0.154, 0.149, 0.149, 0.149, 0.151, 0.151, 0.149, 0.156, 0.149, 0.149, 0.153, 0.157, 0.157, 0.153, 0.158, 0.158, 0.159, 0.159, 0.156, 0.161, 0.166, 0.167, 0.159, 0.168, 0.169, 0.171, 0.169, 0.178, 0.179, 0.181, 0.177, 0.18, 0.182, 0.186, 0.189, 0.192, 0.196, 0.191, 0.202, 0.198, 0.208, 0.208, 0.213, 0.22, 0.215, 0.222, 0.228, 0.227, 0.229, 0.235, 0.239, 0.244, 0.254, 0.258, 0.262, 0.271, 0.273, 0.28, 0.279, 0.28, 0.282, 0.281, 0.281, 0.277, 0.278, 0.274, 0.27, 0.272, 0.27, 0.259, 0.264, 0.259, 0.256, 0.259, 0.256, 0.252, 0.256, 0.248, 0.25, 0.245, 0.247, 0.252, 0.249, 0.254, 0.247, 0.25, 0.246, 0.25, 0.246, 0.247};*/

/*float line[] = {0.258, 0.262, 0.262, 0.249, 0.26, 0.25, 0.249, 0.25, 0.246, 0.249, 0.249, 0.249, 0.249, 0.248, 0.247, 0.249, 0.248, 0.242, 0.246, 0.245, 0.243, 0.238, 0.243, 0.244, 0.239, 0.245, 0.243, 0.243, 0.25, 0.25, 0.249, 0.249, 0.25, 0.249, 0.245, 0.244, 0.243, 0.247, 0.231, 0.227, 0.224, 0.218, 0.216, 0.214, 0.209, 0.204, 0.196, 0.2, 0.195, 0.192, 0.19, 0.185, 0.182, 0.181, 0.17, 0.174, 0.173, 0.166, 0.158, 0.158, 0.159, 0.159, 0.154, 0.154, 0.154, 0.147, 0.155, 0.152, 0.152, 0.156, 0.153, 0.153, 0.147, 0.148, 0.148, 0.146, 0.145, 0.14, 0.143, 0.15, 0.144, 0.14, 0.142, 0.143, 0.141, 0.142, 0.148, 0.145, 0.143, 0.149, 0.144, 0.138, 0.144, 0.14, 0.14, 0.142, 0.148, 0.14, 0.145, 0.15, 0.144, 0.145, 0.147, 0.143, 0.151, 0.145, 0.15, 0.149, 0.154, 0.152, 0.152, 0.153, 0.152, 0.154, 0.16, 0.162, 0.164, 0.162, 0.163, 0.165, 0.166, 0.165, 0.173, 0.175, 0.178, 0.182, 0.182, 0.177, 0.185, 0.188, 0.192, 0.191, 0.194, 0.204, 0.205, 0.208, 0.21, 0.212, 0.216, 0.219, 0.228, 0.232, 0.235, 0.245, 0.245, 0.241, 0.243, 0.246, 0.243, 0.245, 0.243, 0.241, 0.241, 0.24, 0.237, 0.234, 0.243, 0.237, 0.237, 0.238, 0.232, 0.236, 0.238, 0.24, 0.238, 0.237, 0.235, 0.238, 0.233, 0.236, 0.237, 0.239, 0.248, 0.236, 0.246, 0.241, 0.245, 0.246, 0.245, 0.246};*/

float line[] = {0.274, 0.269, 0.273, 0.273, 0.276, 0.271, 0.275, 0.276, 0.273, 0.276, 0.275, 0.279, 0.287, 0.284, 0.282, 0.283, 0.285, 0.287, 0.291, 0.29, 0.295, 0.291, 0.29, 0.285, 0.282, 0.277, 0.273, 0.266, 0.259, 0.25, 0.241, 0.234, 0.229, 0.219, 0.214, 0.211, 0.203, 0.202, 0.194, 0.189, 0.184, 0.18, 0.185, 0.17, 0.169, 0.176, 0.177, 0.178, 0.186, 0.183, 0.182, 0.19, 0.199, 0.197, 0.211, 0.206, 0.215, 0.218, 0.224, 0.231, 0.24, 0.252, 0.26, 0.262, 0.271, 0.266, 0.261, 0.266, 0.266, 0.258, 0.258, 0.258, 0.258, 0.255, 0.253, 0.255, 0.248, 0.25, 0.246, 0.252, 0.246, 0.246, 0.243, 0.239, 0.238, 0.241, 0.246, 0.239, 0.243, 0.245, 0.242, 0.241, 0.239, 0.243, 0.242, 0.235, 0.243, 0.239, 0.246, 0.25, 0.247, 0.249, 0.249, 0.248, 0.251, 0.246, 0.257, 0.254, 0.258, 0.254, 0.262, 0.26, 0.262, 0.263, 0.262, 0.266, 0.261, 0.259, 0.249, 0.244, 0.234, 0.226, 0.22, 0.212, 0.206, 0.201, 0.2, 0.194, 0.191, 0.187, 0.181, 0.178, 0.174, 0.17, 0.169, 0.171, 0.166, 0.163, 0.164, 0.168, 0.174, 0.177, 0.187, 0.187, 0.193, 0.199, 0.202, 0.209, 0.216, 0.223, 0.229, 0.239, 0.249, 0.254, 0.261, 0.269, 0.272, 0.278, 0.293, 0.294, 0.297, 0.297, 0.288, 0.29, 0.287, 0.292, 0.289, 0.288, 0.291, 0.283, 0.287, 0.289, 0.289, 0.283, 0.279, 0.283, 0.281, 0.276, 0.274, 0.281};

//float line[180];
//std::vector<float> line;
//XmlRpc::XmlRpcValue line;

std_msgs::String condition;
std_msgs::String sub_command;
bool dir;

void dynamicCallback(const std_msgs::String::ConstPtr&text){
    sub_command.data = text->data;
    ROS_INFO("[DOS3 HEAR]: %s", sub_command.data.c_str());
    condition.data = "PLAN RIGHT";

    // ROS_INFO("Received Plan: %s : %s", sub_command.data.c_str(), condition.data.c_str());

    if(sub_command == condition) {
        dir = true;
    }else{
        dir = false;
    }
}

class ObstacleDetector
{
public:
    ObstacleDetector()
    {
        // Subscribe to the laser scan topic
        laser_sub_ = nh_.subscribe("/base_scan_front", 10, &ObstacleDetector::lidarCallback, this);
        plan_sub_ = nh_.subscribe("/dynamic_plan", 10, dynamicCallback);
        plan_pub_ = nh_.advertise<std_msgs::String>("/dynamic_plan", 10);
        //plan_sub_ = nh_.subscribe("/dynamic_plan", 10, dynamicCallback);
        vel_pub = nh_.advertise<geometry_msgs::Twist>("/cmd_vel_slow", 10);

        obs_pub = nh_.advertise<std_msgs::String>("/obstruction", 10);
        //nh_.getParam("boundary", line);
    }

private:
    ros::NodeHandle nh_;
    ros::Subscriber laser_sub_;
    ros::Subscriber plan_sub_;
    ros::Publisher plan_pub_;
    ros::Publisher vel_pub;

    ros::Publisher obs_pub;
    std_msgs::String text;
    //ros::Subscriber plan_sub_;
    

    double gotcha;
    double turn;
    double travel;
    double pre_travel = 0;
    int distance = 0;
    int max_distance = 40;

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

        gotcha = 0;

        for (size_t i = 0; i < min_distances.size(); ++i) {
            if(min_distances[i] > 0.0 && min_distances[i] < line[i]){
            pixel[i] = 1; //■▥□
            gotcha++;
            }else{
            pixel[i] = 0;
            }
        }

        if(gotcha > 8 || distance >= max_distance){
            text.data = "OBSTRUCTED";
            obs_pub.publish(text);
            // travel = 0.0;
        }else{
            text.data = "FREE";
            obs_pub.publish(text);
            /*travel = 0.4;
            distance++;*/
        }

        /*if(pre_travel != travel){
            mesg.linear.x = travel;
            mesg.angular.z = 0.00;
            vel_pub.publish(mesg);
        }

        pre_travel = travel;*/

        // Convert the vector to a comma-separated string
        std::ostringstream oss;
        oss << "{";
        for (size_t i = 0; i < min_distances.size(); ++i) {
            if(pixel[i] == 1){
                if(i < 90 && !dir || i >= 90 && dir) oss << "P";
                else oss << "X";
                //■▥□
            }else{
            oss << " ";
            }
            
            // oss << pixel[i];
            /*oss << min_distances[i];
            if (i < min_distances.size() - 1) {
                oss << ", "; // for comma separation
            }*/

            /*oss << line[i];
            if (i < 180 - 1) {
                oss << ", "; // for comma separation
            }*/
        }
        oss << "}";
        // Print the resulting array of minimum distances
        ROS_INFO("Dynamic Obstacle Tracker: %s, Exist: %.2f, Distance: %d", oss.str().c_str(), gotcha, distance);
        ROS_INFO("fgrfg: %s", dir ? "true" : "false");
    }
};

/*int main(int argc, char** argv) {
    ros::init(argc, argv, "lidar_processor"); // Initialize the ROS node
    ros::NodeHandle nh;

    // Subscribe to the LiDAR topic
    ros::Subscriber lidar_sub = nh.subscribe("/base_scan_front", 10, lidarCallback);

    // Spin to process callbacks
    ros::spin();

    return 0;
}*/

int main(int argc, char** argv)
{
    ros::init(argc, argv, "side_node");
    ObstacleDetector detector;
    ros::spin();
    return 0;
}