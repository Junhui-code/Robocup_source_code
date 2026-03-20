#include <math.h>  

#include <re_planning_msgs/DiagnosticAction.h>
#include <re_place_object/UnloadPlanAction.h>

#include <aricc_utils/geometry_utils.h>
#include <aricc_vision_msgs/Object.h>
#include <aricc_vision_msgs/ObjectArray.h>

#include <re_arm_utils/manipulation_tasks.h>
#include <re_arm_utils/re_arm_utils.h>
#include <re_states/combined_states.h>

#include <std_msgs/String.h>
#include <geometry_msgs/Pose2D.h>
#include <algorithm>

int stop = 0;
int numofmoveright = 0;

class PlaceObject
{
  private:
   ros::NodeHandle nh_;
   ros::NodeHandle pnh_;

   ros::Subscriber sub_object_;
   ros::Subscriber sub_empty_space_;
   ros::Subscriber sub_es_status_;

   ros::Publisher pub_event_out_;

   bool is_new_goal_;

   boost::mutex mutex_;

   std::vector<aricc_vision_msgs::ObjectArray> object_msgs_;
   std::vector<aricc_vision_msgs::Object> best_containers_;
   std::vector<std::pair<std::string, std::string>> best_items_;

   std::vector<aricc_vision_msgs::ObjectArray> empty_space_msgs_;

   aricc_laser_pipeline::BeamDistArray beam_msg_;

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
   re_place_object::UnloadPlanGoal goal;
   re_place_object::UnloadPlanResult result;

   ros::Time time_now_, time_start_;
   double rate_;
   double timeout_;

   std::string container_1_param_namespace_;
   std::string container_2_param_namespace_;
   std::string param_name_;

   double ik_duration_;

   double depth_table_height_;

   double offset_x_;
   double offset_y_;
   double offset_z_;
   double move_z_;
   double object_detect_z_;
   std::vector<Table> table_list_;

   double gripper_length_;
   double gripper_pitch_angle_;
   std::string es_status_;
   int find_table_count = 0;

  public:
   PlaceObject(std::string name) : nh_(""), pnh_("~"),
   is_new_goal_(true),
   cnt_find_object_(0),
   offset_x_(0), offset_y_(0), offset_z_(0), move_z_(0), object_detect_z_(0),
   action_(nh_, name, boost::bind(&PlaceObject::executeCB, this, _1), false),
   action_name_(name)
   {}

   ~PlaceObject(void) {}

   bool initAction()
   {
     if (!loadTables())
        return false;
     object_msgs_.clear();
     pnh_.param<double>("rate", rate_, 20);
     pnh_.param<double>("gripper_length", gripper_length_, 0.20);
     pnh_.param<double>("gripper_pitch_angle", gripper_pitch_angle_, 1.0472);
     pnh_.param("container_1_param_namespace", container_1_param_namespace_, std::string("/aricc_2d_detection/container_1_detect_RotatedRectFinder/"));
     pnh_.param("container_2_param_namespace", container_2_param_namespace_, std::string("/aricc_2d_detection/container_2_detect_RotatedRectFinder/"));
     pnh_.param("param_name", param_name_, std::string("z"));

     gms_ = MoveArmPtr(new MoveArm(pnh_));
     gns_ = MoveBaseLocalPtr(new MoveBaseLocal());
     depth_ = PerceiveDepthPtr(new PerceiveDepth());

     pub_event_out_ = nh_.advertise<std_msgs::String>("re_empty_space_detection/event_in", 1);

     task_.now = kArmLookTable;

     action_.start();
     ROS_INFO(ANSI_COLOR_GREEN "Starting %s..." ANSI_COLOR_RESET, action_name_.c_str());

     return true;
   }

   void initSubscribe()
   {
     sub_object_ = nh_.subscribe("object", 1, &PlaceObject::objectCB, this);
     sub_empty_space_ = nh_.subscribe("empty_space", 1, &PlaceObject::emptySpaceCB, this);
     sub_es_status_ = nh_.subscribe("event_out", 1, &PlaceObject::esStatusCB, this);
   }

   void unsubscribe()
   {
     sub_object_.shutdown();
     sub_empty_space_.shutdown();
     sub_es_status_.shutdown();
   }

   bool loadTables()
   {
     table_list_.clear();
     XmlRpc::XmlRpcValue table_list;
     if (pnh_.getParam("workstations", table_list))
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

   double checkTableHeight(re_planning_msgs::DiagnosticGoal goal_) {
     table_list_.clear();
     XmlRpc::XmlRpcValue table_list;
     if (pnh_.getParam("locations", table_list)) {
       ROS_ASSERT(table_list.getType() == XmlRpc::XmlRpcValue::TypeArray);
       if (table_list.getType() == XmlRpc::XmlRpcValue::TypeArray) {
         for (size_t i = 0; i < table_list.size(); ++i) {
           if (goal_.previous_action_list[1].value == std::string( table_list[i]["place"] ))
            return atof(std::string(table_list[i]["height"]).c_str());
         }
       }
     }
      else
        ROS_ERROR("Couldn't load table height!");
   }

   void objectCB(const aricc_vision_msgs::ObjectArray::ConstPtr &msg)
   {
     boost::mutex::scoped_lock lock(mutex_);
     ros::Time now = ros::Time::now();
     double time_diff = (now - msg->header.stamp).toSec();
     if (fabs(time_diff) < 0.5)
       object_msgs_.push_back(*msg);
   }

   void emptySpaceCB(const aricc_vision_msgs::ObjectArray::ConstPtr &msg)
   {
     boost::mutex::scoped_lock lock(mutex_);
     empty_space_msgs_.push_back(*msg);
   }

   void esStatusCB(const std_msgs::String::ConstPtr &msg)
   {
     boost::mutex::scoped_lock lock(mutex_);
     es_status_ = msg->data;
   }

   StateEnum checkArmIK(aricc_vision_msgs::Object object, bool move_arm = false)
   {
     ROS_WARN("Iteration 0");
     geometry_msgs::Point pos;
     geometry_msgs::Vector3 ori;
     geometry_msgs::Quaternion quat;
     pos = object.position;

     double radian = M_PI_2 - gripper_pitch_angle_;
     double length = gripper_length_ * sin(radian);

     pos.x += offset_x_ - length;
     pos.y += offset_y_;
     pos.z = depth_table_height_ + offset_z_;
     //pos.z = move_z_;

     ori.x = 0.0;
     ori.y = gripper_pitch_angle_;
     ori.z = 0.0;
     ROS_WARN("Iteration 1");

     std::string key_1 = "Table";
     std::string key_2 = "Container";
     object.name = "Table";
     std::size_t found_1 = object.name.rfind(key_1);
     std::size_t found_2 = object.name.rfind(key_2);

     if (found_2 != std::string::npos)
     {
       pos.y = 0.0;
       pos.z += 0.085;
     }
     ROS_WARN("Iteration 2");

     quat = re_arm_utils::ori2QuatRobotis(ori);

     StateEnum state;
     if (move_arm)
     {
       state = gms_->moveArmIK(pos, quat, "pos+ori", ik_duration_);
       ROS_WARN("Iteration 3");
       return state;
     }
     return ACTIVE;
   }

   StateEnum findEmptySpaces(std::vector<std::pair<std::string, std::string>> items,
                               std::vector<std::pair<std::string, std::string>> &best_items,
                               std::vector<aricc_vision_msgs::Object> &best_containers)
   {
     if (es_status_.empty())
       return ACTIVE;
     else if (es_status_ == "failure")
     {
       ros::Duration(0.2).sleep();
       es_status_.clear();
       ROS_WARN("%s: Failed to find empty space!", action_name_.c_str());
       return ABORTED;
     }
     std::vector<aricc_vision_msgs::Object> empty_spaces;
     empty_spaces.clear();
     for (std::vector<aricc_vision_msgs::ObjectArray>::reverse_iterator rit = empty_space_msgs_.rbegin(); rit != empty_space_msgs_.rend(); ++rit)
     {
       for (std::vector<aricc_vision_msgs::Object>::iterator itt = rit->objects.begin(); itt != rit->objects.end(); ++itt)
       {
         if (fabs(itt->position.y) >= 0.10 || fabs(itt->position.x < 0.02) || itt->position.x > 0.12)
           continue;
         empty_spaces.push_back(*itt);
       }
     }
     int objects_size = empty_spaces.size();

     if (objects_size == 0)
     {
       ROS_WARN("%s: Cannot receive object. size: %d/%lu", action_name_.c_str(), objects_size, empty_space_msgs_.size());
       return ABORTED;
     }
     std::vector<aricc_vision_msgs::Object> cd_objects;
     cd_objects.clear();

     // std::vector<std::pair<std::string, std::string>> items_pair;
     // items_pair[0].first = items[0];
     // items_pair[0].second = "Table";

     for (std::vector<aricc_vision_msgs::Object>::iterator it = empty_spaces.begin(); it != empty_spaces.end(); ++it)
     {
       for (std::vector<std::pair<std::string, std::string>>::iterator itt = items.begin(); itt != items.end(); ++itt)
       {
         if (it->name == itt->second) // comparing containers i.e where to unload object
         {
           cd_objects.push_back(*it); // push back empty space X Y & ori to cd_objects array
           break;
         }
       }
     }

     if (cd_objects.size() == 0)
       return ACTIVE;
     // Sort objects by position y
     std::sort(cd_objects.begin(), cd_objects.end(), re_arm_utils::objectSort); // sort empty spaces based on y values
     best_containers.clear();
     best_items.clear();
     for (std::vector<std::pair<std::string, std::string>>::iterator it = items.begin(); it != items.end(); ++it) // iterate through items to unload
     {
       for (std::vector<aricc_vision_msgs::Object>::iterator itt = cd_objects.begin(); itt != cd_objects.end(); ++itt) // first item to first empty space...
       {
         if (it->second == itt->name)
         {
           best_containers.push_back(*itt);
           best_items.push_back(*it);
           cd_objects.erase(itt);
           break;
         }
       }
     }
     empty_space_msgs_.clear();
     es_status_.clear();
     ROS_WARN("Before best_containers");
     for (std::vector<aricc_vision_msgs::Object>::iterator it = best_containers.begin(); it != best_containers.end(); ++it)
     {
       ROS_INFO("Best_container: %s:[%.3lf, %.3lf, %.3lf]",
                  it->name.c_str(),
                  it->position.x,
                  it->position.y,
                  aricc_utils::rad2Deg(it->orientation.z));
     }

     ROS_WARN("After best_containers");
     for (std::vector<std::pair<std::string, std::string>>::iterator it = best_items.begin(); it != best_items.end(); ++it)
     {
       ROS_INFO("Best_item: [%s, %s]",
                  it->first.c_str(),
                  it->second.c_str());
     }
     return SUCCEEDED;
   }

   StateEnum findItemAndContainer(std::vector<std::string> items,
                                    std::vector<std::pair<std::string, std::string>> &best_items,
                                    std::vector<aricc_vision_msgs::Object> &best_containers)
   {
     boost::mutex::scoped_lock lock(mutex_);
     if (++cnt_find_object_ >= 20)
     {
       cnt_find_object_ = 0;
       object_msgs_.clear();
       return ABORTED;
     }

     ros::Time now = ros::Time::now();
     std::vector<aricc_vision_msgs::Object> detected_objects;
     detected_objects.clear();

     for (std::vector<aricc_vision_msgs::ObjectArray>::reverse_iterator rit = object_msgs_.rbegin(); rit != object_msgs_.rend(); ++rit)
     {
       double time_diff = (now - rit->header.stamp).toSec();
       if (time_diff > 0.5)
         continue;
       for (std::vector<aricc_vision_msgs::Object>::iterator itt = rit->objects.begin(); itt != rit->objects.end(); ++itt)
       {
         if (fabs(itt->position.y) >= 0.15 || itt->position.x < -0.05)
           continue;
         detected_objects.push_back(*itt);
       }
     }

     int objects_size = detected_objects.size();
     if (objects_size == 0)
     {
       ROS_WARN("%s: Cannot receive object. size: %d/%lu", action_name_.c_str(), objects_size, object_msgs_.size());
       return ACTIVE;
     }

     std::vector<aricc_vision_msgs::Object> cd_objects;
     cd_objects.clear();
     // for (std::vector<aricc_vision_msgs::Object>::iterator it = detected_objects.begin(); it != detected_objects.end(); ++it)
     // {
     //   for (std::vector<std::pair<std::string, std::string>>::iterator itt = items.begin(); itt != items.end(); ++itt)
     //   {
     //     if (it->name == itt->second)
     //     {
     //       cd_objects.push_back(*it);
     //       break;
     //     }
     //   }
     // }

     if (cd_objects.size() == 0)
     return ACTIVE;

     // Sort objects by position y
     std::sort(cd_objects.begin(), cd_objects.end(), re_arm_utils::objectSort);
     std::vector<aricc_vision_msgs::Object> temp_containers;
     temp_containers.clear();
     temp_containers.push_back(cd_objects[0]);
     for (std::vector<aricc_vision_msgs::Object>::iterator it = cd_objects.begin(); it != cd_objects.end(); ++it)
     {
       bool same_name = false;
       for (std::vector<aricc_vision_msgs::Object>::iterator itt = temp_containers.begin(); itt != temp_containers.end(); ++itt)
       {
         if (it->name == itt->name)
           same_name = true;
       }
       if (!same_name)
         temp_containers.push_back(*it);
     }

     best_containers.clear();
     best_items.clear();
     // for (std::vector<std::pair<std::string, std::string>>::iterator it = items.begin(); it != items.end(); ++it)
     // {
     //   for (std::vector<aricc_vision_msgs::Object>::iterator itt = temp_containers.begin(); itt != temp_containers.end(); ++itt)
     //   {
     //     if (it->second == itt->name)
     //     {
     //       best_containers.push_back(*itt);
     //       best_items.push_back(*it);
     //     }
     //   }
     // }
     object_msgs_.clear();
     cnt_find_object_ = 0;

     for (std::vector<aricc_vision_msgs::Object>::iterator it = best_containers.begin(); it != best_containers.end(); ++it)
     {
       ROS_INFO("Best_container: %s:[%.3lf, %.3lf, %.3lf]",
                  it->name.c_str(),
                  it->position.x,
                  it->position.y,
                  aricc_utils::rad2Deg(it->orientation.z));
     }

     for (std::vector<std::pair<std::string, std::string>>::iterator it = best_items.begin(); it != best_items.end(); ++it)
     {
       ROS_INFO("Best_item: [%s, %s]",
                  it->first.c_str(),
                  it->second.c_str());
     }
     return SUCCEEDED;
   }

   StateEnum taskStep(re_place_object::UnloadPlanGoal goal)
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
     std_msgs::String event_out;

     switch (task_.now)
     {
       case kArmLookTable:
         state = gms_->moveArmJoints("arm_trajectory_look_table");
         if (state == SUCCEEDED)
         {
           ros::Duration(0.5).sleep();
           task_.now = kGetTableHeight;
         }
         break;

      case kGetTableHeight:
        depth_table_height_ = checkTableHeight(goal_);
        state = depth_->perceiveDepth(depth_table_height_);
        if (state == SUCCEEDED)
          task_.now = kCheckPlacement;
        break;

      case kCheckPlacement:
        // std::string s1 = goal_.next_action_list[4].value.c_str();
        // std::string s2 = "CONTAINER";
        // if (s1.find(s2) != std::string::npos)
          // task_.now = kFindContainer;
        // else
         task_.now = kTriggerEmptySpace;
        break;

      case kTriggerEmptySpace:
        event_out.data = "trigger";
        pub_event_out_.publish(event_out);
        task_.now = kFindTable;
        break;

      case kFindTable:
        // best_containers_.name = "Table";
        state = findEmptySpaces(task_.place_items, best_items_, best_containers_);
        if (state == SUCCEEDED)
          task_.now = kArmWaypoint1;
        else if (state == ABORTED && find_table_count == 0){
          find_table_count += 1;
          task_.now = kBaseMoveLeft;
        }
        else if (state == ABORTED && find_table_count >= 1){
          find_table_count += 1;
          task_.now = kBaseMoveRight;
        }
        break;

      case kFindContainer:
        state = findItemAndContainer(goal.items, best_items_, best_containers_);
        if (state == SUCCEEDED)
         task_.now = kBaseAlignContainer;
        else if (state == ABORTED)
         task_.now = kBaseCheckState;
        break;

      case kBaseAlignContainer:
        basePose.y = best_containers_[0].position.y + offset_y_;
        basePose.theta = 0.0;
        state = gns_->moveBaseLocal(basePose);
        if (state == SUCCEEDED)
        {
          ros::Duration(1.0).sleep();
          task_.now = kArmWaypoint1;
        }
        break;

     case kBaseCheckState:
       ROS_INFO("Number of move right is %d , stop is %d", numofmoveright, stop);
       if (numofmoveright > 2 || stop > 0)
         task_.now = kFinishTask;
       else
         task_.now = kBaseMoveRight;
       break;

     case kBaseMoveRight:
       basePose.x = 0.0;
       basePose.y = -0.18;
       basePose.theta = 0.0;
       state = gns_->moveBaseLocal(basePose);
       if (re_arm_utils::isBaseMoveEnoughRight(beam_msg_, ros::Time::now()))
        {
          stop += 1;
          task_.now = kStopBase;
        }
       else if (state == SUCCEEDED)
       {
         numofmoveright += 1;
         ros::Duration(1.0).sleep();
         task_.now = kCheckPlacement;
       }
       break;

     case kBaseMoveLeft:
       basePose.x = 0.0;
       basePose.y = 0.18;
       basePose.theta = 0.0;
       state = gns_->moveBaseLocal(basePose);
       if (re_arm_utils::isBaseMoveEnoughLeft(beam_msg_, ros::Time::now()))
            task_.now = kStopBase;
       else if (state == SUCCEEDED)
       {
         ros::Duration(1.0).sleep();
         task_.now = kCheckPlacement;
       }
       break;

      case kStopBase:
        state = gns_->stopBase();
        if (state == SUCCEEDED)
        {
          ros::Duration(1.0).sleep();
          task_.now = kCheckPlacement;
        }
        else if (state == ABORTED)
          return ABORTED;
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
         // best_slot_ = re_arm_utils::getTraySlot(tray_state_, best_items_[0].first);
         std::cout << "Tray Number: " << goal.tray_state[0].substr(5,1) << std::endl;
         best_slot_ = stoi(goal.tray_state[0].substr(5,1)) - 1;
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
       std::cout << "goal_.current_action_list[2].value: " << goal_.current_action_list[2].value.c_str() << std::endl;
       ROS_WARN("goal_.current_action_list[2].value: %s", goal_.current_action_list[2].value.c_str());
       state = gms_->closeGripper(goal_.current_action_list[2].value.c_str());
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
          task_.now = kArmPreUnload;
        }
       if (best_slot_ == 1){
         state = gms_->moveArmJoints("arm_trajectory_above_tray_2_to_left_waypoint");
         if (state == SUCCEEDED)
          task_.now = kArmToUnload3;
        }
       if (best_slot_ == 2){
         state = gms_->moveArmJoints("arm_trajectory_above_tray_3_to_waypoint_1");
         if (state ==SUCCEEDED)
          task_.now = kArmPreUnload;
        }
       break;

      // additional arm waypoint for tray 2
      case kArmToUnload3:
        state = gms_->moveArmJoints("arm_trajectory_left_waypoint_to_waypoint_1");
        if (state == SUCCEEDED)
        {
          ros::Duration(1.2).sleep();
          task_.now = kArmPreUnload;
        }
       break;

     case kArmPreUnload:
       ROS_WARN("Before checkArmIK");
       state = checkArmIK(best_containers_[0], true);
       ROS_WARN("After checkArmIK");
       if (state == SUCCEEDED)
         task_.now = kGripperUnload;
       break;

     case kGripperUnload:
       state = gms_->moveGripper("gripper_open_unload");
       if (state == SUCCEEDED) {
         task_.place_items.erase(task_.place_items.begin());
         task_.now = kArmAfterUnload;
       }
       break;

     case kArmAfterUnload:
       state = gms_->moveArmJoints("arm_trajectory_waypoint_1");
       if (state == SUCCEEDED)
       {
         // re_arm_utils::updateItemListAndTrayPlace(task_.place_items, tray_state_,
         //                                            best_items_[0], best_slot_);
         if (goal.items.size() == 0)
           task_.now = kGripperOpenFully;
         else
           task_.now = kUpdateBestList;
       }
       break;

     case kUpdateBestList:
       if (best_containers_.size() != 0 && best_items_.size() != 0)
       {
         best_containers_.erase(best_containers_.begin());
         best_items_.erase(best_items_.begin());
       }

       ROS_INFO("Have %lu best containers", best_containers_.size());
       if (best_containers_.size() == 0 && best_items_.size() == 0)
         task_.now = kGripperOpenFully;
       else
       {
         if (best_containers_[0].name == "Table")
           task_.now = kGripperReady;
         else
           task_.now = kGripperOpenFully;
       }
       break;

     case kGripperOpenFully:
       state = gms_->moveGripper("gripper_open_wide");
       if (state == SUCCEEDED)
       {
         if (task_.place_items.size() == 0)
           task_.now = kFinishTask;
         else
           task_.now = kArmLookTableAgain;
       }
       break;

     case kArmLookTableAgain:
       state = gms_->moveArmJoints("arm_trajectory_look_table");
       if (state == SUCCEEDED)
         task_.now = kBaseCheckState;
       break;

     case kFinishTask:
       stop = 0;
       numofmoveright = 0;
       state = gms_->moveArmJoints("arm_trajectory_navigation");
       if (state == SUCCEEDED)
         return SUCCEEDED;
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

   StateEnum isGoalValid(re_planning_msgs::DiagnosticGoal goal_, re_place_object::UnloadPlanGoal &goal)
   {
     std::cout << "Current Goal" << std::endl;
     std::cout << "Goal parameter 1 (Key): " << goal_.current_action_list[1].key << std::endl;
     std::cout << "Goal parameter 1 (Value): " << goal_.current_action_list[1].value << std::endl;
     std::cout << "Goal parameter 2 (Key): " << goal_.current_action_list[2].key << std::endl;
     std::cout << "Goal parameter 2 (Value): " << goal_.current_action_list[2].value << std::endl;
     std::cout << "Goal parameter 3 (Key): " << goal_.current_action_list[3].key << std::endl;
     std::cout << "Goal parameter 3 (Value): " << goal_.current_action_list[3].value << std::endl;

     std::cout << "Previous Goal" << std::endl;
     std::cout << "Goal parameter 1 (Key): " << goal_.previous_action_list[1].key << std::endl;
     std::cout << "Goal parameter 1 (Value): " << goal_.previous_action_list[1].value << std::endl;
     std::cout << "Goal parameter 2 (Key): " << goal_.previous_action_list[2].key << std::endl;
     std::cout << "Goal parameter 2 (Value): " << goal_.previous_action_list[2].value << std::endl;
     std::cout << "Goal parameter 3 (Key): " << goal_.previous_action_list[3].key << std::endl;
     std::cout << "Goal parameter 3 (Value): " << goal_.previous_action_list[3].value << std::endl;

     std::cout << "Next Goal" << std::endl;
     std::cout << "Goal parameter 1 (Key): " << goal_.next_action_list[1].key << std::endl;
     std::cout << "Goal parameter 1 (Value): " << goal_.next_action_list[1].value << std::endl;
     std::cout << "Goal parameter 2 (Key): " << goal_.next_action_list[2].key << std::endl;
     std::cout << "Goal parameter 2 (Value): " << goal_.next_action_list[2].value << std::endl;
     // std::cout << "Goal parameter 3 (Key): " << goal_.next_action_list[3].key << std::endl;
     // std::cout << "Goal parameter 3 (Value): " << goal_.next_action_list[3].value << std::endl;

     goal.timeout = 250;
     std::string object = goal_.current_action_list[2].value.c_str();

     transform(object.begin(), object.end(), object.begin(), ::tolower);
     for (unsigned int j = 0; j < object.size(); j++) {
        if (j == 0)
           object[j] = toupper(object[j]);
        if (object[j] == '_' || object[j] == ' ')
           object[j + 1] = toupper(object[j + 1]);
     }
     std::cout << object << std::endl;

     goal.items = {object};
     goal.containers = {"Table"};
     goal.tray_state = {goal_.current_action_list[1].value.c_str()};

     ROS_INFO("%s: Accept goal", action_name_.c_str());

     // if (std::isnan(goal.timeout) || std::isinf(goal.timeout))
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
     str_goal += "], Container: [ ";
     // for (size_t i = 0; i < container_size; ++i)
     // {
     // str_goal += goal.containers[0];
     str_goal += "Table";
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
     // if (container_size == 0)
     //   return SUCCEEDED;

     for (size_t i = 0; i < table_list_.size(); ++i)
     {
       double diff = fabs(goal.table_height - table_list_[i].height);
       if (diff <= 0.0001)
       {
         depth_table_height_ = table_list_[i].height;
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

     // if (re_arm_utils::changeTableHeightParam(container_1_param_namespace_, param_name_,
     //                                            object_detect_z_) == ABORTED)
     //   return ABORTED;
     // if (re_arm_utils::changeTableHeightParam(container_2_param_namespace_, param_name_,
     //                                            object_detect_z_) == ABORTED)
     //   return ABORTED;
     //
     // std::vector<std::string> temp_tray = goal.tray_state;
     std::vector<std::pair<std::string, std::string>> temp_items;
     temp_items.clear();

     for (unsigned int i = 0; i < goal.items.size(); ++i)
       temp_items.push_back(std::make_pair(goal.items.at(i), goal.containers.at(i))); // pair object and its location to be unloaded

     task_.place_items.clear();
     std::vector<std::pair<std::string, std::string>>::iterator it_item;
     // std::vector<std::string>::iterator it_tray;
     it_item = temp_items.begin();

     for (; it_item != temp_items.end(); ++it_item)
     {
     //   it_tray = temp_tray.begin();
     //   for (; it_tray != temp_tray.end(); )
     //   {
     //     if (it_item->first == *it_tray)
     //     {
           task_.place_items.push_back(*it_item);
     //       it_tray = temp_tray.erase(it_tray);
           break;
     //     }
     //     ++it_tray;
     //   }
     }

     // ROS_INFO("Final task items: ");
     // re_arm_utils::printItemsAndTray(task_.place_items, tray_state_);
     if (task_.place_items.size() == 0)
       return SUCCEEDED;

     return ACTIVE;
   }

   void setAborted(re_planning_msgs::DiagnosticResult result, std::string str = "")
   {
     ROS_ERROR("%s: Aborted, %s", action_name_.c_str(), str.c_str());
     // result.tray_state = tray_state_;
     action_.setAborted(result);
     resetState();
   }

   void setSucceeded(re_planning_msgs::DiagnosticResult result)
   {
     ROS_INFO(ANSI_COLOR_GREEN "%s: Succeeded, take %.3lf s"
                ANSI_COLOR_RESET, action_name_.c_str(),
                (time_now_ - time_start_).toSec());
     // result.tray_state = tray_state_;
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
       setAborted(result_, "Goal is invalid!");
       return;
     }
     else if (goal_state == SUCCEEDED)
     {
       setSucceeded(result_);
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
         setAborted(result_, "Timeout!");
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
             setAborted(result_, "Goal is invalid!");
             return;
           }
           else if (goal_state == SUCCEEDED)
           {
             setSucceeded(result_);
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
         setSucceeded(result_);
         return;
       }
       else if (state == ABORTED)
       {
         setAborted(result_);
         return;
       }
     }
   }
};

int main(int argc, char** argv)
{
  ros::init(argc, argv, "re_place_object_server");
  PlaceObject action(ros::this_node::getName());
  if (!action.initAction())
    return 0;
  ros::spin();
  return 0;
}
