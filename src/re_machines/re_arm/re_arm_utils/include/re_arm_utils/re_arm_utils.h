#ifndef RE_ARM_UTILS_H
#define RE_ARM_UTILS_H

#include <ros/ros.h>

#include <re_states/enum_aliases.h>

// #include <robotis_manipulator/robotis_manipulator.h>
// #include "../include/robotis_manipulator/robotis_manipulator.h"
// #include "~/catkin_ws/src/re_libs/robotis-ros/robotis_manipulator/include/robotis_manipulator"

#include <aricc_vision_msgs/Object.h>
#include <aricc_laser_pipeline/BeamDist.h>
#include <aricc_laser_pipeline/BeamDistArray.h>

#include <geometry_msgs/Quaternion.h>
#include <geometry_msgs/Vector3.h>

#include <dynamic_reconfigure/DoubleParameter.h>
#include <dynamic_reconfigure/Reconfigure.h>
#include <dynamic_reconfigure/Config.h>

namespace re_arm_utils
{
  double findRotation(aricc_vision_msgs::Object object);

  geometry_msgs::Quaternion ori2QuatRobotis(geometry_msgs::Vector3 ori);

  bool objectSort(aricc_vision_msgs::Object i, aricc_vision_msgs::Object j);

  bool isBaseMoveEnoughRight(aricc_laser_pipeline::BeamDistArray beam_msg, ros::Time time_now);

  bool isBaseMoveEnoughLeft(aricc_laser_pipeline::BeamDistArray beam_msg, ros::Time time_now);

  size_t getEmptyTraySlot(std::vector<std::string> tray, size_t &slot);

  void updateItemListAndTray(std::vector<std::string> &items, std::vector<std::string> &tray,
                               aricc_vision_msgs::Object object, size_t slot);

  size_t getTraySlot(std::vector<std::string> tray, std::string item);

  void updateItemListAndTrayCavity(std::vector<std::string> &item_list,
                                     std::vector<std::string> &tray,
                                     std::string item,
                                     size_t slot);

  void updateItemListAndTrayPlace(std::vector<std::pair<std::string, std::string>> &items,
                                   std::vector<std::string> &tray,
                                   std::pair<std::string,std::string> best_item,
                                   size_t slot);

  void updateItemListAndTrayWhenFail(std::vector<std::string> &items, std::vector<std::string> &tray,
                               aricc_vision_msgs::Object object, size_t slot);

  void printItemsAndTray(std::vector<std::pair<std::string, std::string>> items,
                           std::vector<std::string> tray);

  StateEnum changeTableHeightParam(std::string detect_namespace,
                                     std::string param_name, double new_param);
}

#endif
