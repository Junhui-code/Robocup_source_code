//###############################################################
//# Copyright (C) 2020, AutonOHM (Nuremberg Instutute of Technology), All rights reserved.
//# Further regulations can be found in LICENSE file.           #
//###############################################################

/**
 * @file lasershadowfilter.h
 * @author Marco Masannek (marco.masannek@th-nuernberg.de)
 *
 * @brief Laser Shadow filter to delete false detections from a laserscan
 *
 * @version 0.1
 * @date 2020-1-10
 *
 * @copyright Copyright (c) 2020 AutonOHM (Nuremberg Instutute of Technology)
 *
 */


#include "lasershadowfilter.h"

LaserShadowFilter::LaserShadowFilter() :
    m_n_neighbors_to_check(3),
    m_n_neighbors_for_valid_point(3),
    m_search_radius(0.15)
{

    std::string pub_topic_scan, sub_topic_scan;
    ros::NodeHandle prvNh("~");

    prvNh.param("topic_pub_scan", pub_topic_scan, std::string("/laser_shadow_filter/scan_in"));
    prvNh.param("topic_sub_scan", sub_topic_scan,  std::string("/laser_shadow_filter/scan_out"));

    prvNh.param("enable_debug", m_enable_debug, true);
    prvNh.param("logger_prefix", m_logger_prefix, std::string("Laser Shadow Filter: "));


    m_sub_scan = m_nh.subscribe(sub_topic_scan, 1, &LaserShadowFilter::cbLaserScan, this);
    m_pub_scan = m_nh.advertise<sensor_msgs::LaserScan>(pub_topic_scan, 1);

    m_config_server.setCallback(boost::bind(&LaserShadowFilter::reconfigureCallback, this, _1, _2));


    ROS_INFO_STREAM(m_logger_prefix << "started");
}

void LaserShadowFilter::cbLaserScan(const sensor_msgs::LaserScan &scan)
{
    ros::Time t_begin = ros::Time::now();
    sensor_msgs::LaserScan scan_out = scan;

    // create x and y position for the laserscans
    std::vector<tf::Vector3> laser_points;

    double angle = scan.angle_min;
    for(auto& laser_scan : scan.ranges)
    {
        tf::Vector3 pos(0, 0, 0);
        if(laser_scan < scan.range_max)
        {
            pos.setX(std::cos(angle) * laser_scan);
            pos.setY(std::sin(angle) * laser_scan);
        }
        laser_points.push_back(pos);
        angle += scan.angle_increment;
    }

    int minIndex = 0;
    int maxIndex = laser_points.size() - 1;

    // check all pcl points for neighbors
    std::vector<int> indices_to_delete;
    tf::Vector3 position;

    int index_lowest_neighbor;
    int index_highest_neighbor;

    for(int index = minIndex; index < maxIndex; index++)
    {
        position = laser_points[index];

        // set bounds
        if( (index - m_n_neighbors_to_check) >= minIndex)
            index_lowest_neighbor = (index - m_n_neighbors_to_check);
        else
            index_lowest_neighbor = minIndex;

        if( (index + m_n_neighbors_to_check) <= maxIndex)
            index_highest_neighbor = (index + m_n_neighbors_to_check);
        else
            index_highest_neighbor = maxIndex;

        // check neighbors
        int n_valid_neighbors = 0;
        for(int index_neighbor = index_lowest_neighbor; index_neighbor <= index_highest_neighbor; index_neighbor++)
        {
            tf::Vector3 neighbor_position = laser_points[index_neighbor];

            // calculate position difference and add a good neighbor if true
            if(m_search_radius > std::abs(position.distance(neighbor_position)))
                ++n_valid_neighbors;
        }

        // check n neighbros
        if(n_valid_neighbors < m_n_neighbors_for_valid_point)
            indices_to_delete.push_back(index);
    }

    // delete shadows
    for(auto& index_to_delete : indices_to_delete)
    {
        scan_out.ranges[index_to_delete] = std::numeric_limits<float>::quiet_NaN();
    }


    m_pub_scan.publish(scan_out);
    // ROS_INFO_STREAM_COND(m_enable_debug, m_logger_prefix << "Finished clearing scan. Deleted "
    //                      << indices_to_delete.size() << " Points - calculation time: "
    //                      << (ros::Time::now() - t_begin).toSec());
}


void LaserShadowFilter::reconfigureCallback(laser_shadow_filter::laser_shadow_filterConfig &config, uint32_t level)
{
    ROS_INFO_STREAM(m_logger_prefix << "Received new Values for Dynamic Reconfigure");
    m_search_radius = config.search_radius;
    m_n_neighbors_for_valid_point = config.n_min_neighbors;
    m_n_neighbors_to_check = config.n_neighbors;
}



int main(int argc, char **argv)
{
    //supress pcl error outputs
    ros::init(argc, argv, "laser_shadow_filter");
    LaserShadowFilter lsf;
    ros::spin();

    exit(0);
}
