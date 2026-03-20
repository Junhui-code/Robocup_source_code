#include <ros/ros.h>
#include <sensor_msgs/LaserScan.h>
#include <vector>
#include <limits> // For std::numeric_limits
#include <cmath>  // For std::isnan, std::isinf>
#include <sstream> // For std::ostringstream

std::vector<float> pixel(90, 0);
std::vector<float> pre_pixel(90, 0);
std::vector<float> diff_pixel(90, 0);
double count;
double position;
double initial_position;
double damped_position = 0;
double weight[] = {1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16,15,14,13,12,11,10,9,8,7,6,5,4,3,2,1};
bool exist_dynamic_obstacle = false;
double gotcha;
double inertial_velocity = 0;
double acceleration = 0;
int index_position;
int index_velocity;
int state = 0;
int pre_state = 0;

void lidarCallback(const sensor_msgs::LaserScan::ConstPtr& msg) {
    // Fixed angular range: -90° to 90° (-PI/2 to PI/2 radians)
    float range_min = -M_PI / 4;
    float range_max = M_PI / 4;

    // Bin size as 5% of the total range
    float bin_size = (range_max - range_min) * (1.0 / 90.0); // 5% of range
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

    for (size_t i = 0; i < min_distances.size(); ++i) {
        if(min_distances[i] > 0.0 && min_distances[i] < 0.4 / sin(M_PI * (i + 45) / 180.0)){
          pixel[i] = 1; //■▥□
        }else{
          pixel[i] = 0;
        }
    }

    count = 0;
    position = 0;
    initial_position = 0;
    gotcha = 0;
    acceleration = 0;

    for (size_t i = 0; i < min_distances.size(); ++i) {
        diff_pixel[i] = pixel[i] - pre_pixel[i];
        pre_pixel[i] = pixel[i];

        int int_value = static_cast<int>(i);

        // if(index_position - int_value > 30 || int_value - index_position > 30) diff_pixel[i] = 0;

        if(index_position - int_value <= 16 && int_value - index_position <= 15){
            gotcha += pixel[i];
          }
        
        if(exist_dynamic_obstacle){
            if(index_position - int_value <= 16 && int_value - index_position <= 15){
              pixel[i] *= weight[int_value - index_position + 16];
            }else{
              pixel[i] = 0;
            }
        }

       if(pixel[i] > 0){
          count += pixel[i];
          position += i * pixel[i];
        }
    }

    if(gotcha < 10) exist_dynamic_obstacle = false;
    else exist_dynamic_obstacle = true;

    position /= count;
    if (!exist_dynamic_obstacle) {
      damped_position = position;
      inertial_velocity = 0;
    }

    // if (count != 0) damped_position = ((damped_position) * 3 + position) / 4;
    if (count != 0) {
      acceleration = 0.1 * (position - (damped_position + 1 * inertial_velocity));
    }
    inertial_velocity += acceleration - 0.1 * inertial_velocity;
    damped_position += inertial_velocity;
    index_position = damped_position;
    index_velocity = 50 * inertial_velocity;

    // Convert the vector to a comma-separated string
    std::ostringstream oss;
    oss << "[";
    for (size_t i = 0; i < min_distances.size(); ++i) {
        /*if(diff_pixel[i] == 1){
          oss << "P"; //■▥□
        }else if(diff_pixel[i] == -1){
          oss << "N";
        }else{
          oss << " ";
        }*/
        
        if(i == 45 - index_velocity){
          oss << "M";
        }else if(i == index_position){
          oss << "W";
        }else{
          oss << " ";
        }

        // oss << pixel[i];
        /*if (i < min_distances.size() - 1) {
            oss << " | "; // for comma separation
        }*/
    }
    oss << "]";

    if(exist_dynamic_obstacle){
      if(index_position > 45 - index_velocity) state = 1;
      else state = -1;
    }else{
      state = 0;
    }

    if(pre_state == -1 && state == 1){
      ROS_INFO("PLAN LEFT");
    }else if(pre_state == 1 && state == -1){
      ROS_INFO("PLAN RIGHT");
    }
    pre_state = state;
    // Print the resulting array of minimum distances
    ROS_INFO("Dynamic Obstacle Tracker: %s, Velocity: %.2f, State: %d, IPosition: %d, IVelocity: %d, Exist: %.2f", oss.str().c_str(), inertial_velocity, state, index_position, index_velocity, gotcha);
}

int main(int argc, char** argv) {
    ros::init(argc, argv, "lidar_processor"); // Initialize the ROS node
    ros::NodeHandle nh;

    // Subscribe to the LiDAR topic
    ros::Subscriber lidar_sub = nh.subscribe("/base_scan_front", 10, lidarCallback);

    // Spin to process callbacks
    ros::spin();

    return 0;
}