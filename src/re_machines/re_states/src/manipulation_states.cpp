#include <re_states/manipulation_states.h>

namespace manipulation_states {
  // PerceiveDepth::PerceiveDepth() {
  //   std::string server = "re_perceive_depth_server";

  //   client_perceive_depth_.reset(new AcDepth(server, true));

  //   while (!client_perceive_depth_->waitForServer(ros::Duration(5.0))) {
  //     ROS_ERROR("Waiting for %s!", server.c_str());
  //   }
  // };

  // PerceiveDepth::~PerceiveDepth() {};

  // StateEnum PerceiveDepth::perceiveDepth(double &depth_table_height_,
  //                                         const double object_detect_z_) {
  //   re_perceive_depth::DepthGoal goal;
  //   goal.timeout = 100.0;
  //   goal.enable_shelf = false;
  //   goal.table_height = depth_table_height_;
  //   goal.object_detect_z = object_detect_z_;
  //   client_perceive_depth_->sendGoal(goal);
  //   if (client_perceive_depth_->waitForResult()) {
  //     actionlib::SimpleClientGoalState state = client_perceive_depth_->getState();
  //     depth_table_height_ = client_perceive_depth_->getResult()->table_height;
  //     return convert(state.toString());
  //   }
  //   return ACTIVE;
  // }

  // StateEnum PerceiveDepth::perceiveDepthShelf(double &depth_table_height_,
  //                                              const double object_detect_z_,
  //                                              double &shelf_adjacent_camera_offset,
  //                                              double &shelf_opposite_normal) {
  //   re_perceive_depth::DepthGoal goal;
  //   goal.timeout = 10.0;
  //   goal.enable_shelf = true;
  //   goal.table_height = depth_table_height_;
  //   goal.object_detect_z = object_detect_z_;
  //   client_perceive_depth_->sendGoal(goal);
  //   if (client_perceive_depth_->waitForResult()) {
  //     actionlib::SimpleClientGoalState state = client_perceive_depth_->getState();
  //     depth_table_height_ = client_perceive_depth_->getResult()->table_height;
  //     shelf_adjacent_camera_offset = client_perceive_depth_->getResult()->shelf_adjacent_camera_offset;
  //     shelf_opposite_normal = client_perceive_depth_->getResult()->shelf_opposite_normal;
  //     return convert(state.toString());
  //   }
  //   return ACTIVE;
  // }
}
