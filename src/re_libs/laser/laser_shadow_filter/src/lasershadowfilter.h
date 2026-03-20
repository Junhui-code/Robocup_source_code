#ifndef LASERSHADOWFILTER_H
#define LASERSHADOWFILTER_H


#include <ros/ros.h>
#include <dynamic_reconfigure/server.h>
#include "laser_shadow_filter/laser_shadow_filterConfig.h"
#include "sensor_msgs/LaserScan.h"
#include "tf/transform_datatypes.h"


class LaserShadowFilter
{
public:
    LaserShadowFilter();
    std::string m_logger_prefix;

    bool m_enable_debug;
    // actual variables used for computation
    int m_n_neighbors_to_check;
    int m_n_neighbors_for_valid_point;
    double m_search_radius;

    ros::NodeHandle m_nh;
    ros::Subscriber m_sub_scan;
    ros::Publisher m_pub_scan;

    void cbLaserScan(const sensor_msgs::LaserScan &scan);

    void reconfigureCallback(::laser_shadow_filter::laser_shadow_filterConfig &config, uint32_t level);
    dynamic_reconfigure::Server<::laser_shadow_filter::laser_shadow_filterConfig> m_config_server;
};

#endif // LASERSHADOWFILTER_H
