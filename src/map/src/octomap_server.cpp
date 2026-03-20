#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <octomap_msgs/Octomap.h>
#include <octomap/OcTree.h>
#include <octomap/octomap.h>
#include <octomap_ros/conversions.h>

class OctomapUpdater {
public:
    OctomapUpdater() {
        ros::NodeHandle nh, pnh("~");

        pnh.param<std::string>("cloud_topic", cloud_topic_, "/map/extruded_wall");
        pnh.param<std::string>("map_frame", map_frame_, "map");
        pnh.param<double>("resolution", resolution_, 0.025);

        octree_ = std::make_shared<octomap::OcTree>(resolution_);

        cloud_sub_ = nh.subscribe(cloud_topic_, 1, &OctomapUpdater::cloudCallback, this);
        octomap_pub_ = nh.advertise<octomap_msgs::Octomap>("/octomap", 1);

        timer_ = nh.createTimer(ros::Duration(10.0), &OctomapUpdater::publishOctomap, this);

        ROS_INFO("Octomap Updater Node Started, listening to: %s", cloud_topic_.c_str());
    }

    void cloudCallback(const sensor_msgs::PointCloud2ConstPtr& cloud_msg) {
        latest_cloud_ = cloud_msg;  // Store latest point cloud
    }

    void publishOctomap(const ros::TimerEvent&) {
        if (!latest_cloud_) {
            ROS_WARN_THROTTLE(10, "No PointCloud2 received yet.");
            return;
        }

        ROS_INFO("Updating Octomap...");

        // Clear previous map
        octree_->clear();

        // Convert PointCloud2 to OctoMap-compatible point cloud
        octomap::Pointcloud octo_cloud;
        if (!octomap_ros::pointCloud2ToOctomap(*latest_cloud_, octo_cloud)) {
            ROS_ERROR("Failed to convert PointCloud2 to Octomap Pointcloud.");
            return;
        }

        // Insert the point cloud into the octree
        octree_->insertPointCloud(octo_cloud, octomap::point3d(0, 0, 0));  // Assume sensor at origin

        // Publish the octomap
        octomap_msgs::Octomap octomap_msg;
        octomap_msg.header.stamp = ros::Time::now();
        octomap_msg.header.frame_id = map_frame_;

        if (!octomap_msgs::fullMapToMsg(*octree_, octomap_msg)) {
            ROS_ERROR("Failed to serialize octree into Octomap message.");
            return;
        }

        octomap_pub_.publish(octomap_msg);
        ROS_INFO("Published updated Octomap.");
    }

private:
    ros::Subscriber cloud_sub_;
    ros::Publisher octomap_pub_;
    ros::Timer timer_;

    sensor_msgs::PointCloud2ConstPtr latest_cloud_;

    std::string cloud_topic_;
    std::string map_frame_;
    double resolution_;

    std::shared_ptr<octomap::OcTree> octree_;
};

int main(int argc, char** argv) {
    ros::init(argc, argv, "octomap_updater");
    OctomapUpdater updater;
    ros::spin();
    return 0;
}
