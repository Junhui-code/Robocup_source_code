#include <ros/ros.h>
#include <nav_msgs/GetPlan.h>
#include <geometry_msgs/PoseStamped.h>
#include <tf/tf.h>
#include <cmath>
#include <tf/transform_listener.h>

class PlanClient {
public:
    // Constructor
    PlanClient() {
        make_plan_client_ = nh_.serviceClient<nav_msgs::GetPlan>("/move_base_node/make_plan");
        tf_listener_.waitForTransform("map", "base_link", ros::Time(0), ros::Duration(3.0));
    }

    // Function to get plan distance
    double getPlanDistance(const geometry_msgs::PoseStamped& start_pose_base, const geometry_msgs::PoseStamped& goal_pose) {
        try {
            // Transform start pose from base_link to map frame
            geometry_msgs::PoseStamped start_pose_map;
            tf_listener_.transformPose("map", start_pose_base, start_pose_map);

            nav_msgs::GetPlan srv;
            srv.request.start = start_pose_map; // Use transformed start pose
            srv.request.goal = goal_pose;
            srv.request.tolerance = 0.1; // Set the tolerance value here (adjust as needed)
            if (make_plan_client_.call(srv)) {
                double distance = calculateDistance(srv.response.plan.poses);
                return distance;
            } else {
                ROS_ERROR("Failed to call service /move_base/make_plan");
                return -1.0;
            }
        } catch (const std::exception& e) {
            ROS_ERROR("Exception occurred: %s", e.what());
            return -1.0;
        }
    }


private:
    ros::NodeHandle nh_;
    ros::ServiceClient make_plan_client_;
    tf::TransformListener tf_listener_;

    double calculateDistance(const std::vector<geometry_msgs::PoseStamped>& plan) {
        double distance = 0.0;
        geometry_msgs::PoseStamped prev_pose;
        for (const auto& pose : plan) {
            if (!prev_pose.pose.position.x == 0.0 && !prev_pose.pose.position.y == 0.0) {
                double dx = pose.pose.position.x - prev_pose.pose.position.x;
                double dy = pose.pose.position.y - prev_pose.pose.position.y;
                distance += std::sqrt(dx * dx + dy * dy);
            }
            prev_pose = pose;
        }
        return distance;
    }
};

int main(int argc, char** argv) {
    ros::init(argc, argv, "plan_client");
    PlanClient plan_client;

    geometry_msgs::PoseStamped start_pose;
    start_pose.header.frame_id = "base_link";
    start_pose.pose.position.x = 0.0;
    start_pose.pose.position.y = 0.0;
    start_pose.pose.position.z = 0.0;
    start_pose.pose.orientation.w = 1.0;

    geometry_msgs::PoseStamped goal_pose;
    goal_pose.header.frame_id = "map";
    // Set the x-coordinate and y-coordinate of the waypoint "WS08" in the map frame
    goal_pose.pose.position.x = 0.721763;
    goal_pose.pose.position.y = -9.670489;
    goal_pose.pose.position.z = 0.0;
    goal_pose.pose.orientation.w = 1.0;

    double distance = plan_client.getPlanDistance(start_pose, goal_pose);
    if (distance >= 0.0) {
        ROS_INFO("Distance from base_link to WS08: %.2f meters", distance);
    } else {
        ROS_WARN("Failed to retrieve plan distance.");
    }

    return 0;
}
