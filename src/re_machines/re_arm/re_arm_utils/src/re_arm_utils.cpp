#include <re_arm_utils/re_arm_utils.h>

namespace re_arm_utils
{
  double findRotation(const aricc_vision_msgs::Object object)
  {
    geometry_msgs::Vector3 ori;
    if (object.name == "M20" || object.name == "M30" ||
          object.name == "Bearing" || object.name == "Distance_Tube")
      ori.x = 0.0;
    else
      ori.x = -object.orientation.z;

    return ori.x;
  }

  // geometry_msgs::Quaternion ori2QuatRobotis(const geometry_msgs::Vector3 ori)
  // {
  //   Eigen::Quaterniond robotis_math;
  //   geometry_msgs::Quaternion quat;
  //   robotis_math = robotis_manipulator::math::convertRPYToQuaternion(ori.x, ori.y, ori.z);
  //   quat.w = robotis_math.w();
  //   quat.x = robotis_math.x();
  //   quat.y = robotis_math.y();
  //   quat.z = robotis_math.z();

  //   ROS_INFO("quat.w : %lf", quat.w);
  //   ROS_INFO("quat.x : %lf", quat.x);
  //   ROS_INFO("quat.y : %lf", quat.y);
  //   ROS_INFO("quat.z : %lf", quat.z);

  //   return quat;
  // }
  
  bool objectSort(aricc_vision_msgs::Object i, aricc_vision_msgs::Object j)
  {
    return (fabs(i.position.y) < fabs(j.position.y));
  }

  bool isBaseMoveEnoughRight(aricc_laser_pipeline::BeamDistArray beam_msg, ros::Time time_now)
  {
    double right_dist = 0;
    double right_angle = 89;

    double time_diff = (time_now - beam_msg.header.stamp).toSec();
    if (time_diff > 0.5)
      right_dist = DBL_MAX;
    else
    {
      for (unsigned int i = 0; i < beam_msg.values.size(); ++i)
      {
        if (beam_msg.values[i].angle == right_angle)
          right_dist = beam_msg.values[i].distance;
      }
    }

    if (right_dist < 0.29)
    {
      ROS_WARN("Right laser distance: %.3lf", right_dist);
      ROS_WARN("Obstacles by the right!");
      return true;
    }
    return false;
  }

  bool isBaseMoveEnoughLeft(aricc_laser_pipeline::BeamDistArray beam_msg, ros::Time time_now)
  {
    double left_dist = 0;
    double left_angle = -90;

    double time_diff = (time_now - beam_msg.header.stamp).toSec();
    if (time_diff > 0.5)
      left_dist = DBL_MAX;
    else
    {
      for (unsigned int i = 0; i < beam_msg.values.size(); ++i)
      {
        if (beam_msg.values[i].angle == left_angle)
          left_dist = beam_msg.values[i].distance;
      }
    }

    if (left_dist < 0.29)
    {
      ROS_WARN("Left laser distance: %.3lf", left_dist);
      ROS_WARN("Obstacles by the left!");
      return true;
    }
    return false;
  }

  size_t getEmptyTraySlot(std::vector<std::string> tray, size_t &slot)
  {
    std::vector<size_t> empty_slots;
    empty_slots.clear(); //it clear all the value that is inside the empty_slot vector.

    for (size_t i = 0; i < tray.size(); ++i)
    {
      if (tray.at(i) == "empty")
        empty_slots.push_back(i); //add "empty" element onto empty_slots vector if tray detected empty.
    }
    if (empty_slots.size() != 0) //Get the number of empty tray slot.
      slot = empty_slots[0];

    ROS_INFO("Slot: %lu, size: %lu", slot, empty_slots.size());

    return empty_slots.size();
  }

  void updateItemListAndTray(std::vector<std::string> &items, std::vector<std::string> &tray,
                               aricc_vision_msgs::Object object, size_t slot)
  {
    tray[slot] = object.name;
    std::vector<std::string>::iterator it_item;
    it_item = items.begin();
    for (; it_item != items.end(); ++it_item)
    {
      if (object.name == *it_item)
      {
        it_item = items.erase(it_item);
        break;
      }
    }

    std::string str = "Tray_state: [ ";
    for (size_t i = 0; i < tray.size(); ++i)
    {
      str += tray.at(i);
      str += " ";
    }
    str += "], Items: [ ";
    for (size_t i = 0; i < items.size(); ++i)
    {
      str += items.at(i);
      str += " ";
    }
    str += "]";
    ROS_INFO("%s", str.c_str());
  }

    void updateItemListAndTrayWhenFail(std::vector<std::string> &items, std::vector<std::string> &tray,
                               aricc_vision_msgs::Object object, size_t slot)
  {
    tray[slot] = "empty";
    std::vector<std::string>::iterator it_item;
    it_item = items.begin();
    for (; it_item != items.end(); ++it_item)
    {
      if (object.name == *it_item)
      {
        it_item = items.erase(it_item);
        break;
      }
    }

    std::string str = "Tray_state: [ ";
    for (size_t i = 0; i < tray.size(); ++i)
    {
      str += tray.at(i);
      str += " ";
    }
    str += "], Items: [ ";
    for (size_t i = 0; i < items.size(); ++i)
    {
      str += items.at(i);
      str += " ";
    }
    str += "]";
    ROS_INFO("%s", str.c_str());
  }

  size_t getTraySlot(std::vector<std::string> tray, std::string item)
  {
    for (std::vector<std::string>::iterator it = tray.begin(); it != tray.end(); ++it)
    {
      if (*it == item)
        return it - tray.begin();
    }
  }

  void updateItemListAndTrayCavity(std::vector<std::string> &item_list,
                                     std::vector<std::string> &tray,
                                     std::string item,
                                     size_t slot)
  {
    for (std::vector<std::string>::iterator it = item_list.begin(); it != item_list.end(); ++it)
    {
      if (*it == item)
      {
        it = item_list.erase(it);
        break;
      }
    }
    tray[slot] = "empty";

    std::string str = "Item_state: [ ";
    for (size_t i = 0; i < item_list.size(); ++i)
    {
      str += item_list.at(i);
      str += " ";
    }
    str += "], ";
    str += "Tray_state: [ ";
    for (size_t i = 0; i < tray.size(); ++i)
    {
      str += tray.at(i);
      str += " ";
    }
    str += "]";
    ROS_INFO("%s", str.c_str());
  }

  void updateItemListAndTrayPlace(std::vector<std::pair<std::string, std::string>> &items,
                                   std::vector<std::string> &tray,
                                   std::pair<std::string,std::string> best_item,
                                   size_t slot)
  {
    tray[slot] = "empty";
    std::vector<std::pair<std::string, std::string>>::iterator it;
    for (std::vector<std::pair<std::string, std::string>>::iterator it = items.begin();
           it != items.end(); )
    {
      if (it->first == best_item.first &&
            it->second == best_item.second)
      {
        items.erase(it);
        break;
       }
       else
         ++it;
    }
  }

  void printItemsAndTray(std::vector<std::pair<std::string, std::string>> items,
                           std::vector<std::string> tray)
  {
    std::vector<std::pair<std::string, std::string>>::iterator it;
    std::string str = "Items: [ ";
    for (it = items.begin(); it != items.end(); ++it)
    {
      str += "(";
      str += it->first;
      str += ", ";
      str += it->second;
      str += ") ";
    }
    str += " ], ";
    str += "Tray_state: [ ";
    for (size_t i = 0; i < tray.size(); ++i)
    {
      str += tray.at(i);
      str += " ";
    }
    str += "]";
    ROS_INFO("%s", str.c_str());
  }

  StateEnum changeTableHeightParam(std::string detect_namespace,
                                     std::string param_name, double new_param)
  {
    dynamic_reconfigure::ReconfigureRequest srv_req;
    dynamic_reconfigure::ReconfigureResponse srv_resp;
    dynamic_reconfigure::DoubleParameter double_param;
    dynamic_reconfigure::Config conf;
    double_param.name = param_name;
    double_param.value = new_param;
    conf.doubles.push_back(double_param);
    srv_req.config = conf;

    ros::NodeHandle target_nh = ros::NodeHandle(detect_namespace);
    std::string service_name = detect_namespace + "/set_parameters";
    unsigned int cnt = 0;
    double new_value = 0;

    while (1)
    {
      try
      {
        ros::service::call(service_name, srv_req, srv_resp);
        ROS_WARN("Setting %s/%s: %.3lf",
          target_nh.getNamespace().c_str(),
          param_name.c_str(), new_param);
      }
      catch (...)
      {
        ROS_ERROR("Something went wrong in the service call to dynamic_reconfigure");
        return ABORTED;
      }
      if (!target_nh.getParam(param_name, new_value))
      {
        ROS_ERROR("The %s, does not have parameter %s",
          target_nh.getNamespace().c_str(),
          param_name.c_str());
        return ABORTED;
      }
      if (new_value == new_param)
      {
        ROS_INFO("The %s, have parameter %s, new value is %.3lf",
          target_nh.getNamespace().c_str(),
          param_name.c_str(), new_value);
        break;
      }
      if (++cnt == 5)
      {
        ROS_ERROR("The %s, have parameter %s, current value is %.3lf, is not %.3lf",
          target_nh.getNamespace().c_str(), param_name.c_str(),
          new_value, new_param);
        return ABORTED;
      }
      ros::Duration(1.0).sleep();
    }
  }
}
