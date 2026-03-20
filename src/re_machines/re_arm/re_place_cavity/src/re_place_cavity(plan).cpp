#include <re_planning_msgs/DiagnosticAction.h>
#include <re_place_cavity/UnloadAction.h>

#include <aricc_utils/geometry_utils.h>
#include <aricc_vision_msgs/Object.h>
#include <aricc_vision_msgs/ObjectArray.h>

#include <re_arm_utils/manipulation_tasks.h>
#include <re_arm_utils/re_arm_utils.h>
#include <re_states/combined_states.h>

#include <geometry_msgs/Vector3.h> 
#include <geometry_msgs/Pose2D.h>

int stop = 0;
int numofmoveright = 0;

class PlaceCavity
{
  private:
   ros::NodeHandle nh_;
   ros::NodeHandle pnh_;

   ros::Subscriber sub_object_;

   bool is_new_goal_;

   boost::mutex mutex_;

   std::vector<aricc_vision_msgs::ObjectArray> object_msgs_;
   std::vector<aricc_vision_msgs::Object> best_holes_;
   std::vector<std::string> best_items_;

   ManipulationTask task_;
   MoveArmPtr gms_;
   MoveBaseLocalPtr gns_;
   PerceiveDepthPtr depth_;

   std::vector<std::string> tray_state_;
   unsigned int cnt_find_object_;
   size_t best_slot_;

   actionlib::SimpleActionServer<re_planning_msgs::DiagnosticAction> action_;
   std::string action_name_;
   re_planning_msgs::DiagnosticGoal goal_;
   re_planning_msgs::DiagnosticResult result_;
   re_place_cavity::UnloadGoal goal;
   re_place_cavity::UnloadResult result;

   ros::Time time_now_, time_start_;
   double rate_;
   double timeout_;

   std::string table_param_namespace_;
   std::string param_name_;

   double ik_duration_;

   double depth_table_height_;

   double offset_x_;
   double offset_y_;
   double offset_z_;
   double move_z_;
   double object_detect_z_;
   std::vector<Table> table_list_;

   std::vector<std::string> sweep_;

  public:
   PlaceCavity(std::string name) : nh_(""), pnh_("~"),
   is_new_goal_(true),
   cnt_find_object_(0),
   offset_x_(0), offset_y_(0), offset_z_(0), move_z_(0), object_detect_z_(0),
   action_(nh_, name, boost::bind(&PlaceCavity::executeCB, this, _1), false),
   action_name_(name)
   {}

   ~PlaceCavity(void) {}

   bool initAction()
   {
     if (!loadTables())
        return false;
     object_msgs_.clear();
     pnh_.param<double>("rate", rate_, 20);
     pnh_.param("table_param_namespace", table_param_namespace_, std::string("/aricc_dl_detection/dlRotatedRectFinder/"));
     pnh_.param("param_name", param_name_, std::string("z"));

     if (!loadSweep())
       return false;

     gms_ = MoveArmPtr(new MoveArm(pnh_));
     gns_ = MoveBaseLocalPtr(new MoveBaseLocal());
     //depth_ = PerceiveDepthPtr(new PerceiveDepth());

     task_.now = kArmLookTable;

     action_.start();
     ROS_INFO(ANSI_COLOR_GREEN "Starting %s..." ANSI_COLOR_RESET, action_name_.c_str());

     return true;
   }

   bool loadSweep()
   {
     XmlRpc::XmlRpcValue list;
     if (!pnh_.hasParam("sweep"))
     {
       ROS_ERROR("sweep does not exist!");
       return false;
     }
     pnh_.getParam("sweep", list);
     ROS_ASSERT(list.getType() == XmlRpc::XmlRpcValue::TypeArray);
     sweep_.clear();
     sweep_.resize(4);
     for (size_t  i = 0; i < list.size(); ++i)
     {
       XmlRpc::XmlRpcValue sweep_list = list[i]["gripper"];
       for (size_t j = 0; j < sweep_list.size(); ++j)
       {
         std::string gripper = static_cast<std::string>(sweep_list[j]);
         sweep_.push_back(gripper);
       }
     }
     auto isEmptyOrBlank = [](const std::string &s)
     {
       return s.find_first_not_of(" \t") == std::string::npos;
     };
     sweep_.erase(std::remove_if(sweep_.begin(), sweep_.end(), isEmptyOrBlank), sweep_.end());

     return true;
   }

   void initSubscribe()
   {
     sub_object_ = nh_.subscribe("object", 1, &PlaceCavity::objectCB, this);
   }

   void unsubscribe()
   {
     sub_object_.shutdown();
   }

   bool loadTables()
    {
      table_list_.clear();
      XmlRpc::XmlRpcValue table_list;
      if (pnh_.getParam("precision_stations", table_list))
      {
        ROS_ASSERT(table_list.getType() == XmlRpc::XmlRpcValue::TypeArray);
        if (table_list.getType() == XmlRpc::XmlRpcValue::TypeArray)
        {
          for (size_t i = 0; i < table_list.size(); ++i)
          {
            std::string height = std::string(table_list[i]["table_height"]);
            std::string offset_x = std::string(table_list[i]["offset_x"]);
            std::string offset_y = std::string(table_list[i]["offset_y"]);
            std::string offset_z = std::string(table_list[i]["offset_z"]);
            std::string move_z = std::string(table_list[i]["move_z"]);
            std::string object_detect_z = std::string(table_list[i]["object_detect_z"]);

            Table tb;
            tb.height = atof(height.c_str());
            tb.offset_x = atof(offset_x.c_str());
            tb.offset_y = atof(offset_y.c_str());
            tb.offset_z = atof(offset_z.c_str());
            tb.move_z = atof(move_z.c_str());
            tb.object_detect_z = atof(object_detect_z.c_str());
            table_list_.push_back(tb);
          }

          return true;
        }
      }
      else
        ROS_ERROR("Couldn`t load tables!");

      return false;
    }

   void objectCB(const aricc_vision_msgs::ObjectArray::ConstPtr &msg)
   {
     boost::mutex::scoped_lock lock(mutex_);
     ros::Time now = ros::Time::now();
     double time_diff = (now - msg->header.stamp).toSec();
     if (fabs(time_diff) < 0.5)
      object_msgs_.push_back(*msg);
   }

   StateEnum checkArmIK(aricc_vision_msgs::Object object, bool move_arm = false)
   {
     geometry_msgs::Point pos;
     geometry_msgs::Vector3 ori;
     geometry_msgs::Quaternion quat;
     pos = object.position;

     pos.x += offset_x_;
     pos.y += offset_y_;
     //pos.z = depth_table_height_ + offet_z_;
     pos.z = move_z_;

     ori.x = 0.0;
     if (best_holes_[0].name == "M20_100" && (object.orientation.z >= 2.618 && object.orientation.z <= 3.316))
       ori.x = 3.13;
     else
       ori.x = -object.orientation.z;
     ori.y = 1.570;
     ori.z = 0.0;

     quat = re_arm_utils::ori2QuatRobotis(ori);

     StateEnum state;
     if (move_arm)
     {
       state = gms_->moveArmIK(pos, quat, "pos+ori", ik_duration_);
       return state;
     }
     return ACTIVE;
   }

   StateEnum findHole(std::vector<std::string> items,
                        std::vector<std::string> &best_items,
                        std::vector<aricc_vision_msgs::Object> &best_holes)
   {
     boost::mutex::scoped_lock lock(mutex_);
     if (++cnt_find_object_ >= 20)
     {
       cnt_find_object_ = 0;
       object_msgs_.clear();
       return ABORTED;
     }

     ros::Time now = ros::Time::now();
     std::vector<aricc_vision_msgs::Object> detected_holes;
     detected_holes.clear();

     if (object_msgs_.size() == 0)
     {
       ROS_WARN("No object messages received!");
       return ACTIVE;
     }

     std::vector<aricc_vision_msgs::ObjectArray>::reverse_iterator rit = object_msgs_.rbegin();
     for (; rit != object_msgs_.rend(); ++rit)
     {
       double time_diff = (now - rit->header.stamp).toSec();
       if (time_diff > 0.5)
         continue;
       for (std::vector<aricc_vision_msgs::Object>::iterator itt = rit->objects.begin(); itt != rit->objects.end(); ++itt)
       {
         if (fabs(itt->position.y) >= 0.15)
           continue;
         detected_holes.push_back(*itt);
       }
     }
     int holes_size = detected_holes.size();
     if (holes_size == 0)
     {
       ROS_WARN("%s: Cannot receive object. size: %d/%lu", action_name_.c_str(), holes_size, object_msgs_.size());
       return ACTIVE;
     }

     std::vector<aricc_vision_msgs::Object> cd_holes;
     cd_holes.clear();

     for (std::vector<aricc_vision_msgs::Object>::iterator it = detected_holes.begin(); it != detected_holes.end(); ++it)
     {
       for (std::vector<std::string>::iterator itt = items.begin(); itt != items.end(); ++itt)
       {
         if ((it->name == "M20" || it->name == "M20_100") && it->name == *itt)
         {
           cd_holes.push_back(*it);
           break;
         }
         else if (it->name == *itt || itt->rfind(it->name) != std::string::npos && it->name != "M20" && it->name != "M20_100")
         {
           cd_holes.push_back(*it);
           break;
         }
       }
     }

     if (cd_holes.size() == 0)
       return ACTIVE;

     // Sort cavities by position y
     std::sort(cd_holes.begin(), cd_holes.end(), re_arm_utils::objectSort);
     // Merge the same holes
     std::vector<aricc_vision_msgs::Object> temp_holes;
     temp_holes.clear();
     temp_holes.push_back(cd_holes[0]);
     for (std::vector<aricc_vision_msgs::Object>::iterator it = cd_holes.begin(); it != cd_holes.end(); ++it)
     {
       bool same_name = false;
       for (std::vector<aricc_vision_msgs::Object>::iterator itt = temp_holes.begin(); itt != temp_holes.end(); ++itt)
       {
         if (it->name == itt->name)
           same_name = true;
       }
       if (!same_name)
         temp_holes.push_back(*it);
     }

     best_holes.clear();
     best_items.clear();
     for (std::vector<std::string>::iterator it = items.begin(); it != items.end(); ++it)
     {
       for (std::vector<aricc_vision_msgs::Object>::iterator itt = temp_holes.begin(); itt != temp_holes.end(); ++itt)
       {
         std::string key = itt->name;
         std::size_t found = it->rfind(key);
         if ((*it == "M20" || *it == "M20_100") && *it == itt->name.c_str())
         {
           best_holes.push_back(*itt);
           best_items.push_back(*it);
         }
         else if (found != std::string::npos && *it != "M20" && *it != "M20_100")
         {
           best_holes.push_back(*itt);
           best_items.push_back(*it);
         }
       }
     }
     object_msgs_.clear();
     cnt_find_object_ = 0;

     for (std::vector<aricc_vision_msgs::Object>::iterator it = best_holes.begin(); it != best_holes.end(); ++it)
     {
       ROS_INFO("Best_hole: %s:[%.3lf, %.3lf, %.3lf]",
                  it->name.c_str(),
                  it->position.x,
                  it->position.y,
                  aricc_utils::rad2Deg(it->orientation.z));
     }
     for (std::vector<std::string>::iterator it = best_items.begin(); it != best_items.end(); ++it)
       ROS_INFO("Best_item: %s", it->c_str());

     return SUCCEEDED;
   }

   StateEnum gripperSweep()
   {
     StateEnum state = gms_->moveGripper(sweep_[0].c_str());
     if (state == SUCCEEDED)
     {
       if (sweep_.size() != 0)
       sweep_.erase(sweep_.begin());
       if (sweep_.size() == 0 && state == SUCCEEDED)
       {
         loadSweep();
         return SUCCEEDED;
       }
     }
   }

   StateEnum taskStep(re_place_cavity::UnloadGoal goal)
   {
     if (task_.now != task_.last)
        ROS_INFO(ANSI_COLOR_GREEN "\n<-------- Task now: %s -------->\n"
                   ANSI_COLOR_RESET, task_.toString().c_str());

     task_.last = task_.now;
     StateEnum state;
     geometry_msgs::Pose2D basePose;
     basePose.x = 0;
     basePose.y = 0;
     basePose.theta = 0;

     switch (task_.now)
     {
       case kArmLookTable:
         state = gms_->moveArmJoints("arm_trajectory_look_table");
         if (state == SUCCEEDED)
         {
           ros::Duration(0.5).sleep();
           task_.now = kBaseMoveLeft;
         }
         break;

      // case kGetTableHeight:
      //   state = depth_->perceiveDepth();
      //   if (state == SUCCEEDED)
      //   {
      //     stop = 0;
      //     numofmoveright = 0;
      //     task_.now = kBaseMoveLeft;
      //   }
      //   break;

     case kFindHole:
       state = findHole(task_.items, best_items_, best_holes_);
       if (state == SUCCEEDED)
       task_.now = kBaseAlignHole;
       else if (state == ABORTED)
       task_.now = kBaseCheckState;
       break;

     case kBaseAlignHole:
       basePose.y = best_holes_[0].position.y + offset_y_;
       basePose.theta = 0.0;
       state = gns_->moveBaseLocal(basePose);
       if (state == SUCCEEDED)
       {
         ros::Duration(1.0).sleep();
         task_.now = kFindHoleBeforeUnload;
       }
       break;

     case kBaseCheckState:
       ROS_WARN("Number of move right is %d , stop is %d", numofmoveright, stop);
       if (numofmoveright > 2 || stop > 0)
         task_.now = kAbortTask;
       else
         task_.now = kBaseMoveRight;
       break;

     case kBaseMoveRight:
       basePose.x = 0.0;
       basePose.y = -0.20;
       basePose.theta = 0.0;
       state = gns_->moveBaseLocal(basePose);
       if (state == SUCCEEDED)
       {
         ros::Duration(1.0).sleep();
         numofmoveright += 1;
         task_.now = kFindHole;
       }
       break;

     case kBaseMoveLeft:
       basePose.x = 0.0;
       basePose.y = 0.25;
       basePose.theta = 0.0;
       state = gns_->moveBaseLocal(basePose);
       if (state == SUCCEEDED)
       {
         ros::Duration(1.0).sleep();
         task_.now = kFindHole;
       }
       break;

      case kStopBase:
        state = gns_->stopBase();
        if (state == SUCCEEDED)
        {
          ros::Duration(1.0).sleep();
          task_.now = kFindHoleBeforeUnload;
        }
        else if (state == ABORTED)
         return ABORTED;
        break;

     case kFindHoleBeforeUnload:
       state = findHole(task_.items, best_items_, best_holes_);
       if (state == SUCCEEDED)
         task_.now = kArmWaypoint1;
       else if (state == ABORTED)
         task_.now = kBaseCheckState;
       break;

     case kArmWaypoint1:
       state = gms_->moveArmJoints("arm_trajectory_waypoint_1");
       if (state == SUCCEEDED)
         task_.now = kGripperReady;
       break;

     case kGripperReady:
       state = gms_->moveGripper("gripper_open_ready");
       if (state == SUCCEEDED)
       {
         best_slot_ = re_arm_utils::getTraySlot(tray_state_, best_items_[0]);
         task_.now = kArmWaypoint2;
       }
       break;

     case kArmWaypoint2:
       if (best_slot_ == 0) {
         state = gms_->moveArmJoints("arm_trajectory_waypoint_1_to_above_tray_1");
         if (state == SUCCEEDED)
           task_.now = kArmGoTray;
       }
       if (best_slot_ == 1) {
         state = gms_->moveArmJoints("arm_trajectory_waypoint_1_to_left_waypoint");
         if (state == SUCCEEDED)
           task_.now = kArmLeftWaypointToTray;
       }
       if (best_slot_ == 2) {
         state = gms_->moveArmJoints("arm_trajectory_waypoint_1_to_above_tray_3");
         if (state == SUCCEEDED)
           task_.now = kArmGoTray;
      }
      break;

     case kArmLeftWaypointToTray:
        state = gms_->moveArmJoints("arm_trajectory_left_waypoint_to_above_tray_2");
        if (state == SUCCEEDED)
            task_.now = kArmGoTray;
        break;

     case kArmGoTray:
       if (best_slot_ == 0)
         state = gms_->moveArmJoints("arm_trajectory_go_tray_1");
       if (best_slot_ == 1)
         state = gms_->moveArmJoints("arm_trajectory_go_tray_2");
       if (best_slot_ == 2)
         state = gms_->moveArmJoints("arm_trajectory_go_tray_3");
       if (state == SUCCEEDED)
         task_.now = kGripperLoad;
       break;

     case kGripperLoad:
       state = gms_->closeGripper(best_items_[0].c_str());
       if (state == SUCCEEDED)
         task_.now = kArmToUnload1;
       break;

     case kArmToUnload1:
       if (best_slot_ == 0)
         state = gms_->moveArmJoints("arm_trajectory_leave_tray_1");
       if (best_slot_ == 1)
         state = gms_->moveArmJoints("arm_trajectory_leave_tray_2");
       if (best_slot_ == 2)
         state = gms_->moveArmJoints("arm_trajectory_leave_tray_3");
       if (state == SUCCEEDED)
         task_.now = kArmToUnload2;
       break;

     case kArmToUnload2:
       if (best_slot_ == 0) {
         state = gms_->moveArmJoints("arm_trajectory_above_tray_1_to_waypoint_1");
         if (state == SUCCEEDED)
            task_.now = kArmPreUnload;
       }
       if (best_slot_ == 1) {
         state = gms_->moveArmJoints("arm_trajectory_above_tray_2_to_left_waypoint");
         if (state == SUCCEEDED)
            task_.now = kArmToUnload3;
       }
       if (best_slot_ == 2) {
         state = gms_->moveArmJoints("arm_trajectory_above_tray_3_to_waypoint_1");
         if (state ==SUCCEEDED)
            task_.now = kArmPreUnload;
       }
       break;

      case kArmToUnload3:
        state = gms_->moveArmJoints("arm_trajectory_left_waypoint_to_waypoint_1");
        if (state == SUCCEEDED)
        {
          ros::Duration(1.2).sleep();
          task_.now = kArmPreUnload;
        }
        break;

     case kArmPreUnload:
       state = checkArmIK(best_holes_[0], true);
       if (state == SUCCEEDED)
         task_.now = kGripperUnload;
       break;

     case kGripperUnload:
       state = gms_->moveGripper("gripper_open_unload");
       if (state == SUCCEEDED)
         task_.now = kGripperSweep;
       break;

     case kGripperSweep:
       state = gripperSweep();
       if (state == SUCCEEDED)
         task_.now = kArmAfterUnload;
       break;

     case kArmAfterUnload:
       state = gms_->moveArmJoints("arm_trajectory_look_table_after_hole");
       if (state == SUCCEEDED)
       {
         re_arm_utils::updateItemListAndTrayCavity(task_.items, tray_state_,
                                                     best_items_[0], best_slot_);
         if (task_.items.size() == 0)
           task_.now = kFinishTask;
         else
           task_.now = kUpdateBestList;
       }
       break;

     case kUpdateBestList:
       if (best_holes_.size() != 0 && best_items_.size() != 0)
       {
         best_holes_.erase(best_holes_.begin());
         best_items_.erase(best_items_.begin());
       }
       ROS_INFO("Have %lu best holes", best_holes_.size());

       if (best_holes_.size() == 0 && best_items_.size() == 0)
       {
         if (numofmoveright > 4 || stop > 1)
           task_.now = kFinishTask;
         else
           task_.now = kBaseCheckState;
       }
       else
         task_.now = kBaseAlignHole;
       break;

       case kFinishTask:
         state = gms_->moveArmJoints("arm_trajectory_navigation");
         if (state == SUCCEEDED)
         return SUCCEEDED;

       case kAbortTask:
         stop = 0;
         numofmoveright = 0;
         if (goal_.previous_action_list[1].value.c_str() == goal_.next_action_list[1].value.c_str())
           state = gms_->moveArmJoints("arm_trajectory_look_table");
         else
           state = gms_->moveArmJoints("arm_trajectory_navigation");
         setAborted(result_, goal_, "Task is aborted!");
         return ABORTED;
     }
     return ACTIVE;
   }

   void resetState()
   {
     gns_->stopBase();
     is_new_goal_ = true;

     time_start_ = ros::Time::now();
     task_.now = kArmLookTable;

     unsubscribe();
   }

   StateEnum isGoalValid(re_planning_msgs::DiagnosticGoal goal_, re_place_cavity::UnloadGoal goal)
   {
     std::cout << "Goal parameter 1 (Key): " << goal_.current_action_list[1].key << std::endl;
     std::cout << "Goal parameter 1 (Value): " << goal_.current_action_list[1].value << std::endl;
     std::cout << "Goal parameter 2 (Key): " << goal_.current_action_list[2].key << std::endl;
     std::cout << "Goal parameter 2 (Value): " << goal_.current_action_list[2].value << std::endl;
     std::cout << "Goal parameter 3 (Key): " << goal_.current_action_list[3].key << std::endl;
     std::cout << "Goal parameter 3 (Value): " << goal_.current_action_list[3].value << std::endl;

     goal.timeout = 250;
     goal.items = {goal_.current_action_list[2].value.c_str()};
     goal.tray_state = {goal_.current_action_list[1].value.c_str()};

     ROS_INFO("%s: Accept goal", action_name_.c_str());

     // if (isnan(goal.timeout) || isinf(goal.timeout))
     // {
     //   ROS_ERROR("Goal has NAN item!");
     //   return ABORTED;
     // }
     // if (std::isnan(goal.table_height) || std::isinf(goal.table_height))
     // {
     //   ROS_ERROR("Goal has NAN item!");
     //   return ABORTED;
     // }
     //
     // size_t item_size = goal.items.size();
     // size_t tray_size = goal.tray_state.size();
     //
     // if (item_size < 0 || item_size > 3)
     // {
     //   ROS_ERROR("Item size is %lu, but it should be within [0,3]", item_size);
     //   return ABORTED;
     // }
     // if (tray_size < 0 || tray_size > 3)
     // {
     //   ROS_ERROR("Tray size is %lu, but it should be within [0,3]", tray_size);
     //   return ABORTED;
     // }

     std::string str_goal = "Goal:";
     std::ostringstream strs;
     strs << goal.timeout;
     str_goal += strs.str();
     str_goal += " Items: [ ";
     // for (size_t i = 0; i < item_size; ++i)
     // {
       str_goal += goal.items[0];
     //   str_goal += " ";
     // }
     str_goal += "], Tray: [ ";
     // for (size_t i = 0; i < tray_size; ++i)
     // {
       str_goal += goal.tray_state[0];
     //   str_goal += " ";
     // }
     str_goal += "]";
     ROS_INFO("%s", str_goal.c_str());

     timeout_ = goal.timeout;
     // tray_state_ = goal.tray_state;
     // if (tray_size == 0)
     //   return SUCCEEDED;
     // if (item_size == 0)
     //   return SUCCEEDED;

     for (size_t i = 0; i < table_list_.size(); ++i)
     {
       double diff = fabs(goal.table_height - table_list_[i].height);
       if (diff <= 0.0001)
       {
         offset_x_ = table_list_[i].offset_x;
         offset_y_ = table_list_[i].offset_y;
         offset_z_ = table_list_[i].offset_z;
         move_z_ = table_list_[i].move_z;
         object_detect_z_ = table_list_[i].object_detect_z;
         ROS_INFO("Got table params: %.3lf, %.3lf, %.3lf, %.3lf, %.3lf",
         offset_x_, offset_y_, offset_z_, move_z_, object_detect_z_);
         break;
       }
     }

     // if (re_arm_utils::changeTableHeightParam(table_param_namespace_,
     //                                            param_name_, object_detect_z_) == ABORTED)
     //   return ABORTED;
     //
     // std::vector<std::string> temp_tray = goal.tray_state;
     // std::vector<std::string> temp_items = goal.items;
     //
     // task_.items.clear();
     // std::vector<std::string>::iterator it_item;
     // std::vector<std::string>::iterator it_tray;
     // it_item = temp_items.begin();
     // for (; it_item != temp_items.end(); ++it_item)
     // {
     //   it_tray = temp_tray.begin();
     //   for (; it_tray != temp_tray.end(); )
     //   {
     //     if (*it_item == *it_tray)
     //     {
     //       task_.items.push_back(*it_item);
     //       it_tray = temp_tray.erase(it_tray);
     //       break;
     //     }
     //     ++it_tray;
     //   }
     // }
     // std::string str = "Final task items: [ ";
     // for (size_t i = 0; i < task_.items.size(); ++i)
     // {
     //   str += task_.items.at(i);
     //   str += " ";
     // }
     // str += "]";
     // ROS_INFO("%s", str.c_str());
     // if (task_.items.size() == 0)
     //   return SUCCEEDED;

     return ACTIVE;
   }

   void setAborted(re_planning_msgs::DiagnosticResult result, re_planning_msgs::DiagnosticGoal goal, std::string str = "")
   {
     ROS_ERROR("%s: Aborted, %s", action_name_.c_str(), str.c_str());
     // result.waypoint = goal.waypoint;
     action_.setAborted(result);
     resetState();
   }

   void setSucceeded(re_planning_msgs::DiagnosticResult result, re_planning_msgs::DiagnosticGoal goal)
   {
     ROS_INFO(ANSI_COLOR_GREEN "%s: Succeeded, take %.3lf s"
                ANSI_COLOR_RESET, action_name_.c_str(),
                (time_now_ - time_start_).toSec());
     // result.waypoint = goal.waypoint;
     action_.setSucceeded(result);
     resetState();
   }

   void setPreempted()
   {
     ROS_WARN("%s: Preempted", action_name_.c_str());
     action_.setPreempted();
     resetState();
   }

   void executeCB(const re_planning_msgs::DiagnosticGoalConstPtr &goal_msg)
   {
     goal_ = *goal_msg;

     StateEnum goal_state = isGoalValid(goal_, goal);

     if (goal_state == ABORTED)
     {
       setAborted(result_, goal_, "Goal is invalid!");
       return;
     }
     else if (goal_state == SUCCEEDED)
     {
       setSucceeded(result_, goal_);
       return;
     }
     ros::Rate r(rate_);

     while (action_.isActive() || ros::ok())
     {
       if (is_new_goal_)
       {
         initSubscribe();
         time_start_ = ros::Time::now();
         is_new_goal_ = false;
       }

       time_now_ = ros::Time::now();
       if ((time_now_ - time_start_).toSec() >= goal.timeout
             && goal.timeout != 0.0)
       {
         setAborted(result_, goal_, "Timeout!");
         return;
       }

       if (action_.isPreemptRequested())
       {
         if (action_.isNewGoalAvailable())
         {
           goal_ = *(action_.acceptNewGoal());
           StateEnum goal_state = isGoalValid(goal_, goal);
           if (goal_state == ABORTED)
           {
             setAborted(result_, goal_, "Goal is invalid!");
             return;
           }
           else if (goal_state == SUCCEEDED)
           {
             setSucceeded(result_, goal_);
             return;
           }
           else if (goal_state == ACTIVE)
           {
             ROS_INFO("%s: Accept new goal", action_name_.c_str());
             resetState();
           }
         }
         else
         {
           setPreempted();
           return;
         }
       }
       StateEnum state;
       state = taskStep(goal);
       if (state == SUCCEEDED)
       {
         setSucceeded(result_, goal_);
         return;
       }
       else if (state == ABORTED)
       {
         setAborted(result_, goal_, "Task is ABORTED");
         return;
       }
     }
   }
};

int main(int argc, char** argv)
{
  ros::init(argc, argv, "re_place_cavity_server");
  PlaceCavity action(ros::this_node::getName());
  if (!action.initAction())
    return 0;
  ros::spin();
  return 0;
}
