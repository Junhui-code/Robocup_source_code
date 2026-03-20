#include <re_planning_msgs/DiagnosticAction.h> 
#include <re_place_shelf/UnloadAction.h>

#include <aricc_utils/geometry_utils.h>
#include <aricc_vision_msgs/Object.h>
#include <aricc_vision_msgs/ObjectArray.h>

#include <re_arm_utils/manipulation_tasks.h>
#include <re_arm_utils/re_arm_utils.h>
#include <re_states/combined_states.h>

#include <geometry_msgs/Pose2D.h>

int stop = 0;
int numofmoveright = 0;

class PlaceShelf
{
  private:
   ros::NodeHandle nh_;
   ros::NodeHandle pnh_;

   bool is_new_goal_;

   std::vector<std::pair<std::string, std::string>> best_items_;

   ManipulationTask task_;
   MoveArmPtr gms_;
   MoveBaseLocalPtr gns_;

   std::vector<std::string> tray_state_;
   size_t best_slot_;

   actionlib::SimpleActionServer<re_planning_msgs::DiagnosticAction> action_;
   std::string action_name_;
   re_planning_msgs::DiagnosticGoal goal_;
   re_planning_msgs::DiagnosticResult result_;
   re_place_shelf::UnloadGoal goal;
   re_place_shelf::UnloadResult result;

   ros::Time time_now_, time_start_;
   double rate_;
   double timeout_;

   double offset_x_;
   double offset_y_;
   double offset_z_;
   double move_z_;
   double object_detect_z_;
   std::vector<Table> table_list_;

  public:
   PlaceShelf(std::string name) : nh_(""), pnh_("~"),
   is_new_goal_(true),
   action_(nh_, name, boost::bind(&PlaceShelf::executeCB, this, _1), false),
   action_name_(name)
   {}

   ~PlaceShelf(void) {}

   bool initAction()
   {
     pnh_.param<double>("rate", rate_, 20);

     gms_ = MoveArmPtr(new MoveArm(pnh_));
     gns_ = MoveBaseLocalPtr(new MoveBaseLocal());

     task_.now = kBaseCheckState;

     action_.start();
     ROS_INFO(ANSI_COLOR_GREEN "Starting %s..." ANSI_COLOR_RESET, action_name_.c_str());

     return true;
   }

   void unloadShelf(std::vector<std::pair<std::string, std::string>> items,
                      std::vector<std::pair<std::string,std::string>> &best_items)
   {
     best_items.clear();

     for (std::vector<std::pair<std::string, std::string>>::iterator it = items.begin(); it != items.end(); ++it)
       best_items.push_back(*it);

     for (std::vector<std::pair<std::string, std::string>>::iterator it = best_items.begin(); it != best_items.end(); ++it)
     {
       ROS_INFO("Best_item: [%s, %s]",
                  it->first.c_str(),
                  it->second.c_str());
     }
   }

   StateEnum taskStep(re_place_shelf::UnloadGoal goal)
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
       case kBaseCheckState:
         ROS_WARN("Number of move right is %d, stop is %d", numofmoveright, stop);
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
           numofmoveright += 1;
           task_.now = kUnloadShelf;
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
           task_.now = kUnloadShelf;
         }
         break;

       case kUnloadShelf:
         unloadShelf(task_.place_items, best_items_);
         best_slot_ = re_arm_utils::getTraySlot(tray_state_, best_items_[0].first);
         task_.now = kArmWaypoint1;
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
           best_slot_ = re_arm_utils::getTraySlot(tray_state_, best_items_[0].first);
           task_.now = kArmWaypoint2;
         }
         break;

      case kArmWaypoint2:
          if (best_slot_ == 0){
            state = gms_->moveArmJoints("arm_trajectory_waypoint_1_to_above_tray_1");
            if (state == SUCCEEDED)
              task_.now = kArmGoTray;
          }
          if (best_slot_ == 1){
            state = gms_->moveArmJoints("arm_trajectory_waypoint_1_to_left_waypoint");
            if (state == SUCCEEDED)
               task_.now = kArmLeftWaypointToTray;
          }
          if (best_slot_ == 2){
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
         state = gms_->closeGripper(best_items_[0].first.c_str());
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
         if (best_slot_ == 0){
            state = gms_->moveArmJoints("arm_trajectory_above_tray_1_to_waypoint_1");
            if (state == SUCCEEDED)
             task_.now = kArmBeforeShelf;
           }
         if (best_slot_ == 1){
            state = gms_->moveArmJoints("arm_trajectory_above_tray_2_to_left_waypoint");
            if (state == SUCCEEDED)
             task_.now = kArmToUnload3;
           }
         if (best_slot_ == 2){
            state = gms_->moveArmJoints("arm_trajectory_above_tray_3_to_waypoint_1");
            if (state ==SUCCEEDED)
             task_.now = kArmBeforeShelf;
           }
          break;

          // additional arm waypoint for tray 2
       case kArmToUnload3:
         state = gms_->moveArmJoints("arm_trajectory_left_waypoint_to_waypoint_1");
         if (state == SUCCEEDED)
           {
             ros::Duration(1.2).sleep();
             task_.now = kArmBeforeShelf;
           }
          break;

       case kArmBeforeShelf:
         state = gms_->moveArmJoints("arm_trajectory_before_shelf");
         if (state == SUCCEEDED)
           task_.now = kArmToShelf;
         break;

       case kArmToShelf:
         state = gms_->moveArmJoints("arm_trajectory_place_shelf");
         if (state == SUCCEEDED)
           task_.now = kGripperUnload;
         break;

       case kGripperUnload:
         state = gms_->moveGripper("gripper_open_unload");
         if (state == SUCCEEDED)
           task_.now = kArmAfterUnloadShelf;
         break;

       case kArmAfterUnloadShelf:
         state = gms_->moveArmJoints("arm_trajectory_shelf_to_navigation");
         if (state == SUCCEEDED)
         {
           re_arm_utils::updateItemListAndTrayPlace(task_.place_items, tray_state_,
                                                      best_items_[0], best_slot_);
           if (task_.place_items.size() == 0)
             task_.now = kFinishTask;
           else
           {
             if (best_items_.size() != 0)
               best_items_.erase(best_items_.begin());
             ROS_INFO("Have %lu best items", best_items_.size());
             task_.now = kBaseCheckState;
           }
         }
         break;

      case kFinishTask:
        state = gms_->moveGripper("gripper_open_wide");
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
     task_.now = kBaseCheckState;
   }

   StateEnum isGoalValid(re_planning_msgs::DiagnosticGoal goal_, re_place_shelf::UnloadGoal &goal)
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
     //
     // size_t item_size = goal.items.size();
     // size_t container_size = goal.containers.size();
     // size_t tray_size = goal.tray_state.size();
     //
     // if (item_size < 0 || item_size > 3)
     // {
     //   ROS_ERROR("Item size is %lu, but it should be within [0,3]", item_size);
     //   return ABORTED;
     // }
     // if (container_size < 0 || container_size > 3)
     // {
     //   ROS_ERROR("Container size is %lu, but it should be within [0,3]", item_size);
     //   return ABORTED;
     // }
     //
     // if (tray_size < 0 || tray_size > 3)
     // {
     //   ROS_ERROR("Tray size is %lu, but it should be within [0,3]", tray_size);
     //   return ABORTED;
     // }
     // if (item_size != container_size)
     // {
     //   ROS_ERROR("Item size should be same as container size!");
     //   return ABORTED;
     // }

     std::string key = "Container";
     // for (size_t i = 0; i < goal.containers.size(); ++i)
     // {
       std::size_t found = goal.containers[0].rfind(key);
       if (found != std::string::npos)
         return ABORTED;
     // }

     std::string str_goal = "Goal:";
     std::ostringstream strs;
     strs << goal.timeout;
     str_goal += strs.str();
     str_goal += " Items: [ ";
     // for (size_t i = 0; i < item_size; ++i)
     // {
       str_goal += goal.items[0];
       // str_goal += " ";
     // }
     str_goal += "], Container: [ ";
     // for (size_t i = 0; i < container_size; ++i)
     // {
       str_goal += goal.containers[0];
       // str_goal += " ";
     // }
     str_goal += "], Tray: [ ";
     // for (size_t i = 0; i < tray_size; ++i)
     // {
       str_goal += goal.tray_state[0];
       // str_goal += " ";
     // }
     str_goal += "]";
     ROS_INFO("%s", str_goal.c_str());

     timeout_ = goal.timeout;
     // tray_state_ = goal.tray_state;
     // if (tray_size == 0)
     //   return SUCCEEDED;
     // if (item_size == 0)
     //   return SUCCEEDED;
     // if (container_size == 0)
     //   return SUCCEEDED;

     // std::vector<std::string> temp_tray = goal.tray_state;
     //
     // std::vector<std::pair<std::string, std::string>> temp_items;
     // temp_items.clear();
     // for (unsigned int i = 0; i < goal.items.size(); ++i)
     //   temp_items.push_back(std::make_pair(goal.items.at(i), goal.containers.at(i)));
     //
     // task_.place_items.clear();
     // std::vector<std::pair<std::string, std::string>>::iterator it_item;
     // std::vector<std::string>::iterator it_tray;
     // it_item = temp_items.begin();
     // for (; it_item != temp_items.end(); ++it_item)
     // {
     //   it_tray = temp_tray.begin();
     //   for (; it_tray != temp_tray.end(); )
     //   {
     //     if (it_item->first == *it_tray)
     //     {
     //       task_.place_items.push_back(*it_item);
     //       it_tray = temp_tray.erase(it_tray);
     //       break;
     //     }
     //     ++it_tray;
     //   }
     // }
     //
     // ROS_INFO("Final task items: ");
     // re_arm_utils::printItemsAndTray(task_.place_items, tray_state_);
     // if (task_.place_items.size() == 0)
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
  ros::init(argc, argv, "re_place_shelf_server");
  PlaceShelf action(ros::this_node::getName());
  if (!action.initAction())
    return 0;
  ros::spin();
  return 0;
}
