#include <re_pick_object/LoadAction.h>

#include <aricc_utils/geometry_utils.h>
#include <aricc_vision_msgs/Object.h>
#include <aricc_vision_msgs/ObjectArray.h>
#include "aricc_laser_pipeline/BeamDist.h"
#include "aricc_laser_pipeline/BeamDistArray.h"

#include <re_arm_utils/manipulation_tasks.h>
#include <re_arm_utils/re_arm_utils.h>
#include <re_states/combined_states.h>

#include <geometry_msgs/Vector3.h>
#include <geometry_msgs/Pose2D.h>

int stop = 0;
int numofmoveright = 0;
double base_position.y = 0;

class PickObject
{
  private:
   ros::NodeHandle nh_;
   ros::NodeHandle pnh_;

   ros::Subscriber sub_object_;
   ros::Subscriber sub_beam_;

   bool is_new_goal_;
   boost::mutex mutex_;
   boost::mutex beam_mutex_;

   std::vector<aricc_vision_msgs::ObjectArray> object_msgs_;
   std::vector<aricc_vision_msgs::Object> best_objects_;

   aricc_laser_pipeline::BeamDistArray beam_msg_;

   ManipulationTask task_;
   MoveArmPtr gms_;
   MoveBaseLocalPtr gns_;
   PerceiveDepthPtr depth_;

   std::vector<std::string> tray_state_;
   unsigned int cnt_find_object_;
   size_t best_slot_;

   actionlib::SimpleActionServer<re_pick_object::LoadAction> action_;
   std::string action_name_;
   re_pick_object::LoadGoal goal_;
   re_pick_object::LoadResult result_;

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


  public:
   PickObject(std::string name) : nh_(""), pnh_("~"),
   is_new_goal_(true),
   cnt_find_object_(0),
   offset_x_(0), offset_y_(0), offset_z_(0), move_z_(0), object_detect_z_(0),
   action_(nh_, name, boost::bind(&PickObject::executeCB, this, _1), false),
   action_name_(name)
   {}

   ~PickObject(void) {}

   bool initAction()
   {
     if (!loadTables())
        return false;
     object_msgs_.clear();
     pnh_.param<double>("rate", rate_, 20);
     // pnh_.param("table_param_namespace", table_param_namespace_, std::string("/aricc_dl_detection/dlRotatedRectFinder/"));
     pnh_.param("param_name", param_name_, std::string("z"));

     gms_ = MoveArmPtr(new MoveArm(pnh_));
     gns_ = MoveBaseLocalPtr(new MoveBaseLocal());
     depth_ = PerceiveDepthPtr(new PerceiveDepth());

     task_.now = kArmLookTable;

     action_.start();
     ROS_INFO(ANSI_COLOR_GREEN "Starting %s..." ANSI_COLOR_RESET, action_name_.c_str());

     return true;
   }

   void initSubscribe()
   {
     sub_object_ = nh_.subscribe("object", 1, &PickObject::objectCB, this);
     sub_beam_ = nh_.subscribe("laser", 1, &PickObject::beamCB, this);
   }

   void unsubscribe()
   {
     sub_object_.shutdown();
     sub_beam_.shutdown();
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

   void objectCB(const aricc_vision_msgs::ObjectArray::ConstPtr &msg)
   {
     boost::mutex::scoped_lock lock(mutex_);
     ros::Time now = ros::Time::now();
     double time_diff = (now - msg->header.stamp).toSec();
     if (fabs(time_diff) < 0.5)
       object_msgs_.push_back(*msg);
   }

   void beamCB(const aricc_laser_pipeline::BeamDistArray::ConstPtr &msg)
   {
     boost::mutex::scoped_lock lock(beam_mutex_);
     beam_msg_ = *msg;
   }

   StateEnum checkArmIK(aricc_vision_msgs::Object object, bool move_arm = false, bool move_arm_down = false)
   {
     geometry_msgs::Point pos;
     geometry_msgs::Vector3 ori;
     geometry_msgs::Quaternion quat;
     pos = object.position;

     pos.x += offset_x_;
     pos.y += offset_y_;
     pos.z = depth_table_height_ + offset_z_;
     //pos.z = move_z_;

     ori.x = re_arm_utils::findRotation(object);
     ori.y = 1.570;
     ori.z = 0.0;

     quat = re_arm_utils::ori2QuatRobotis(ori);

     StateEnum state;
     if (move_arm)
     {
       pos.z += 0.045;
       state = gms_->moveArmIK(pos, quat, "pos+ori", ik_duration_);
       return state;
     }
     else if (move_arm_down)
     {
       state = gms_->moveArmIK(pos, quat, "pos", ik_duration_);
       return state;
     }
     return ACTIVE;
   }

   StateEnum findObject(std::vector<std::string> items,
                          std::vector<aricc_vision_msgs::Object> &best_objects)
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
         if (fabs(itt->position.y) >= 0.20)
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

     std::string str = "\nDetected Objects: [ ";
     for (size_t i = 0; i < detected_objects.size(); ++i)
     {
       str += detected_objects.at(i).name;
       str += " ";
     }
     str += "]";
     ROS_INFO("%s", str.c_str());

     std::vector<aricc_vision_msgs::Object> cd_objects;
     cd_objects.clear();
     for (std::vector<aricc_vision_msgs::Object>::iterator it = detected_objects.begin(); it != detected_objects.end(); ++it)
     {
       for (std::vector<std::string>::iterator itt = items.begin(); itt != items.end(); ++itt)
       {
         if (it->name == *itt)
         {
           cd_objects.push_back(*it);
           break;
         }
       }
     }

     str = "\nCandidate objects: [ ";
     for (size_t i = 0; i < cd_objects.size(); ++i)
     {
       str += cd_objects.at(i).name;
       str += " ";
     }
     str += "]";
     ROS_INFO("%s", str.c_str());
     if (cd_objects.size() == 0)
     {
       ROS_WARN("No candidate objects!");
       return ACTIVE;
     }

     // Sort objects by position y
     std::sort(cd_objects.begin(), cd_objects.end(), re_arm_utils::objectSort);
     best_objects.clear();
     best_objects.push_back(cd_objects[0]);
     for (std::vector<aricc_vision_msgs::Object>::iterator it = cd_objects.begin(); it != cd_objects.end(); ++it)
     {
       bool same_name = false;
       for (std::vector<aricc_vision_msgs::Object>::iterator itt = best_objects.begin(); itt != best_objects.end(); ++itt)
       {
         if (it->name == itt->name)
           same_name = true;
       }
       if (!same_name)
         best_objects.push_back(*it);
     }
     object_msgs_.clear();
     cnt_find_object_ = 0;

     for (std::vector<aricc_vision_msgs::Object>::iterator it = best_objects.begin(); it != best_objects.end(); ++it)
     {
       ROS_INFO("Best_object: %s:[%.3lf, %.3lf, %.3lf]",
                  it->name.c_str(),
                  it->position.x,
                  it->position.y,
                  aricc_utils::rad2Deg(it->orientation.z));
     }
     return SUCCEEDED;
   }

   StateEnum taskStep()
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
           task_.now = kGetTableHeight;
         }
         break;

       case kGetTableHeight:
         state = depth_->perceiveDepth(depth_table_height_, object_detect_z_);
         if (state == SUCCEEDED)
         {
           stop = 0;
           numofmoveright = 0;
           task_.now = kBaseMoveLeft; //task_.now = kBaseMoveLeft
         }
         break;

       case kFindObject:
         state = findObject(task_.items, best_objects_);
         if (state == SUCCEEDED)
           task_.now = kBaseAlignObject;
         else if (state == ABORTED)
           task_.now = kBaseCheckState;
         break;

       case kBaseAlignObject:
         basePose.x = 0.0;
         basePose.y = best_objects_[0].position.y + offset_y_;
         basePose.theta = 0.0;
         state = gns_->moveBaseLocal(basePose);
         if (basePose.y > 0 && (re_arm_utils::isBaseMoveEnoughLeft(beam_msg_, ros::Time::now()) || base_position.y > 0.34))
           task_.now = kStopBase;
         else if (basePose.y < 0 && (re_arm_utils::isBaseMoveEnoughRight(beam_msg_, ros::Time::now()) || base_position.y < -0.34))
         {
           task_.now = kStopBase;
         }
         else if (state == SUCCEEDED)
         {
           base_position.y += basePose.y;
           task_.now = kStopBase;
         }
         break;

       case kBaseCheckState:
         ROS_WARN("Number of move right is %d, stop is %d!", numofmoveright, stop);
         if (numofmoveright > 2 || stop > 0)
           task_.now = kFinishTask;
         else if (stop > 0 && (re_arm_utils::isBaseMoveEnoughRight(beam_msg_, ros::Time::now()) || base_position.y < -0.34))
           task_.now = kBaseRecoverLeft;
         else
           task_.now = kBaseMoveRight;
         break;

       case kBaseMoveRight:
         basePose.x = 0.0;
         basePose.y = -0.18;
         basePose.theta = 0.0;
         state = gns_->moveBaseLocal(basePose);
         if (re_arm_utils::isBaseMoveEnoughRight(beam_msg_, ros::Time::now()) || base_position.y < -0.34)
          {
            stop += 1;
            task_.now = kStopBase;
          }
         else if (state == SUCCEEDED)
         {
           base_position.y += basePose.y;
           ros::Duration(1.0).sleep();
           numofmoveright += 1;
           task_.now = kFindObject;
         }
         break;

       case kBaseMoveLeft:
         basePose.x = 0.0;
         basePose.y = 0.18;
         basePose.theta = 0.0;
         state = gns_->moveBaseLocal(basePose);
         if (re_arm_utils::isBaseMoveEnoughLeft(beam_msg_, ros::Time::now()) || base_position.y > 0.34)
            task_.now = kStopBase;
         else if (state == SUCCEEDED)
         {
           base_position.y += basePose.y;
           ros::Duration(1.0).sleep();
           task_.now = kFindObject;
         }
         break;

       case kBaseRecoverLeft:
        basePose.x = 0.0;
        basePose.y = 18.0;
        basePose.theta = 0.0;
        state = gns_->moveBaseLocal(basePose);
        if (state == SUCCEEDED){
          base_position.y += basePose.y;
          task_.now = kStopBaseBeforeFinish;
        }
       case kBaseRecoverRight:
        basePose.x = 0.0;
        basePose.y = -18.0;
        basePose.theta = 0.0;
        state = gns_->moveBaseLocal(basePose);
        if (state == SUCCEEDED){
          base_position.y += basePose.y;
          task_.now = kFinishTask;
        }
        case kStopBase:
            state = gns_->stopBase();
            if (state == SUCCEEDED)
            {
              ros::Duration(1.0).sleep();
              task_.now = kFindObjectBeforeGrasp;
            }
            else if (state == ABORTED)
              return ABORTED;
            break;

       case kStopBaseBeforeFinish:
          state = state = gns_->stopBase();
          if (state == SUCCEEDED)
            task_.now = kFinishTask;
          if (state == ABORTED)
            return ABORTED;

       case kFindObjectBeforeGrasp:
         state = findObject(task_.items, best_objects_);
         if (state == SUCCEEDED)
           task_.now = kGripperReady;
         else if (state == ABORTED)
           task_.now = kBaseCheckState;
         ros::Duration(0.5).sleep();
         break;

       case kGripperReady:
         state = gms_->moveGripper("gripper_open_ready");
         if (state == SUCCEEDED)
           task_.now = kArmPreGrasp;
         break;

       case kArmPreGrasp:
         state = checkArmIK(best_objects_[0], true, false);
         if (state == SUCCEEDED)
           task_.now = kArmGoDown;
         break;

       case kArmGoDown:
         state = checkArmIK(best_objects_[0], false, true);
         if (state == SUCCEEDED)
         {
           ros::Duration(0.5).sleep();
           task_.now = kGripperLoad;
         }
         break;

       case kGripperLoad:
         state = gms_->closeGripper(best_objects_[0].name.c_str());
         if (state == SUCCEEDED)
         {
           re_arm_utils::getEmptyTraySlot(tray_state_, best_slot_);
           task_.now = kArmWaypoint1;
         }
         break;

       case kArmWaypoint1:
         state = gms_->moveArmJoints("arm_trajectory_waypoint_1");
         if (state == SUCCEEDED)
           task_.now = kArmWaypoint2;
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
           task_.now = kGripperUnload;
         break;

       case kGripperUnload:
         state = gms_->moveGripper("gripper_open_unload");
         if (state == SUCCEEDED)
           task_.now = kArmAfterLoad1;
         break;

       case kArmAfterLoad1:
         if (best_slot_ == 0)
           state = gms_->moveArmJoints("arm_trajectory_leave_tray_1");
         if (best_slot_ == 1)
           state = gms_->moveArmJoints("arm_trajectory_leave_tray_2");
         if (best_slot_ == 2)
           state = gms_->moveArmJoints("arm_trajectory_leave_tray_3");
         if (state == SUCCEEDED)
           task_.now = kArmAfterLoad2;
         break;

       case kArmAfterLoad2:
         if (best_slot_ == 0){
           state = gms_->moveArmJoints("arm_trajectory_above_tray_1_to_waypoint_1");
           if (state == SUCCEEDED)
            task_.now = kGripperOpenFully;
          }
         if (best_slot_ == 1){
           state = gms_->moveArmJoints("arm_trajectory_above_tray_2_to_left_waypoint");
           if (state == SUCCEEDED)
            task_.now = kArmAfterLoad3;
          }
         if (best_slot_ == 2){
           state = gms_->moveArmJoints("arm_trajectory_above_tray_3_to_waypoint_1");
           if (state == SUCCEEDED)
            task_.now = kGripperOpenFully;
          }
         break;

       case kArmAfterLoad3:
        state = gms_->moveArmJoints("arm_trajectory_left_waypoint_to_waypoint_1");
        if (state == SUCCEEDED)
          task_.now = kGripperOpenFully;
        break;

       case kGripperOpenFully:
         state = gms_->moveGripper("gripper_open_wide");
         if (state == SUCCEEDED)
           task_.now = kUpdateItemListAndTray;
         break;

// Changed if else statement sequence
       case kUpdateItemListAndTray:
         re_arm_utils::updateItemListAndTray(task_.items, tray_state_,
                                               best_objects_[0], best_slot_);
         if (task_.items.size() == 0 && (re_arm_utils::isBaseMoveEnoughRight(beam_msg_, ros::Time::now()) || base_position.y < -0.34))
           task_.now = kBaseRecoverLeft;
         else if (task_.items.size() == 0 && (re_arm_utils::isBaseMoveEnoughLeft(beam_msg_, ros::Time::now()) || base_position.y > 0.34)
           task_.now = kBaseRecoverRight;
         else if (task_.items.size() == 0)
             task_.now = kFinishTask;
         else
         {
           if (best_objects_.size() != 0)
             best_objects_.erase(best_objects_.begin());
           ROS_INFO("Have %lu best objects", best_objects_.size());
           task_.now = kArmLookTableAgain;
         }
         break;

       case kArmLookTableAgain:
         state = gms_->moveArmJoints("arm_trajectory_look_table");
         if (state == SUCCEEDED)
         {
           if (best_objects_.size() == 0)
             task_.now = kBaseCheckState;
           else
             task_.now = kBaseAlignObject;
         }
         break;

       case kUpdateBestObjectList:
         if (best_objects_.size() != 0)
         best_objects_.erase(best_objects_.begin());

         ROS_INFO("Have %lu best objects", best_objects_.size());
         if (best_objects_.size() == 0)
           task_.now = kBaseCheckState;
         else
           task_.now = kBaseAlignObject;
         break;

       case kFinishTask:
         stop = 0;
         numofmoveright = 0;
         state = gms_->moveArmJoints("arm_trajectory_navigation");
         if (state ==  SUCCEEDED)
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

   StateEnum isGoalValid(re_pick_object::LoadGoal goal)
   {
     ROS_INFO("%s: Accept goal", action_name_.c_str());

     if (std::isnan(goal.timeout) || std::isinf(goal.timeout))
     {
       ROS_ERROR("Goal has NAN item!");
       return ABORTED;
     }
     if (std::isnan(goal.table_height) || std::isinf(goal.table_height))
     {
       ROS_ERROR("Goal has NAN item!");
       return ABORTED;
     }

     size_t item_size = goal.items.size();
     size_t tray_size = goal.tray_state.size();

     if (item_size < 0 || item_size > 3)
     {
       ROS_ERROR("Item size is %lu, but it should be within [0,3]", item_size);
       return ABORTED;
     }
     if (tray_size < 0 || tray_size > 3)
     {
       ROS_ERROR("Tray size is %lu, but it should be within [0,3]", tray_size);
       return ABORTED;
     }

     std::string str = "Goal: ";
     std::ostringstream strs;
     strs << goal.timeout << ", " << goal.table_height;
     str += strs.str();
     str += ", Items: [ ";
     for (size_t i = 0; i < item_size; ++i)
     {
       str += goal.items.at(i);
       str += " ";
     }

     str += "], Tray: [ ";
     for (size_t i = 0; i < tray_size; ++i)
     {
       str += goal.tray_state.at(i);
       str += " ";
     }
     str += "]";
     ROS_INFO("%s", str.c_str());

     timeout_ = goal.timeout;
     tray_state_ = goal.tray_state;

     size_t slot;
     tray_size = re_arm_utils::getEmptyTraySlot(tray_state_, slot);
     if (tray_size == 0)
       return SUCCEEDED;
     if (item_size == 0)
       return SUCCEEDED;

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

     // if (re_arm_utils::changeTableHeightParam(table_param_namespace_,
     //                                            param_name_, object_detect_z_) == ABORTED)
     // return ABORTED;

     task_.items.clear();
     if (item_size <= tray_size)
       task_.items = goal.items;
     if (item_size > tray_size)
     {
       for (size_t i = 0; i < tray_size; ++i)
       task_.items.push_back(goal.items.at(i));
     }
     str = "Final task items: [ ";
     for (size_t i = 0; i < task_.items.size(); ++i)
     {
       str += task_.items.at(i);
       str += " ";
     }
     str += "]";
     ROS_INFO("%s", str.c_str());

     return ACTIVE;
   }

   void setAborted(re_pick_object::LoadResult result, std::string str = "")
   {
     ROS_ERROR("%s: Aborted, %s", action_name_.c_str(), str.c_str());
     result.tray_state = tray_state_;
     action_.setAborted(result);
     resetState();
   }

   void setSucceeded(re_pick_object::LoadResult result)
   {
     ROS_INFO(ANSI_COLOR_GREEN "%s: Succeeded, take %.3lf s"
                ANSI_COLOR_RESET, action_name_.c_str(),
                (time_now_ - time_start_).toSec());
     result.tray_state = tray_state_;
     action_.setSucceeded(result);
     resetState();
   }

   void setPreempted()
   {
     ROS_WARN("%s: Preempted!", action_name_.c_str());
     action_.setPreempted();
     resetState();
   }

   void executeCB(const re_pick_object::LoadGoalConstPtr &goal_msg)
   {
     goal_ = *goal_msg;
     StateEnum goal_state = isGoalValid(goal_);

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
       if ((time_now_ - time_start_).toSec() >= goal_.timeout
            && goal_.timeout != 0.0)
       {
         ros::Duration duration = (time_now_ - time_start_);
         ROS_INFO("Time diff: %lf secs", duration.toSec());   // debugging message
         setAborted(result_, "Timeout!");
         return;
       }

       if (action_.isPreemptRequested())
       {
         if (action_.isNewGoalAvailable())
         {
           goal_ = *(action_.acceptNewGoal());
           StateEnum goal_state = isGoalValid(goal_);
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
       state = taskStep();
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
  ros::init(argc, argv, "re_pick_object_server");
  PickObject action(ros::this_node::getName());
  if (!action.initAction())
    return 0;
  ros::spin();
  return 0;
}
