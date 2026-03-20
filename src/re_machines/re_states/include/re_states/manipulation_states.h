#pragma once

#include <ros/ros.h>
#include <re_states/enum_aliases.h>
#include <actionlib/server/simple_action_server.h>
#include <actionlib/client/simple_action_client.h>
// #include <re_perceive_depth/DepthAction.h>
#include <geometry_msgs/Point.h>

using enum_aliases::convert;

namespace manipulation_states
{
  class PerceiveDepth
  {
  //   private:
  //    typedef actionlib::SimpleActionClient<re_perceive_depth::DepthAction> AcDepth;
  //    boost::shared_ptr<AcDepth> client_perceive_depth_;

  //   public:
  //    PerceiveDepth();
  //    virtual ~PerceiveDepth();

  //    StateEnum perceiveDepth(double &depth_table_height_);
  //    StateEnum perceiveDepth(double &depth_table_height, const double object_detect_z);
  //    StateEnum perceiveDepthShelf(double &depth_table_height, double &shelf_adjacent_camera_offset, double &shelf_opposite_normal);
  //    StateEnum perceiveDepthShelf(double &depth_table_height, const double object_detect_z, double &shelf_adjacent_camera_offset, double &shelf_opposite_normal);
  };
}