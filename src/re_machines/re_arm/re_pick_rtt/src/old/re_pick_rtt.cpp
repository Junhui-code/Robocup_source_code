#include <re_pick_rtt/LoadAction.h>

#include <aricc_utils/geometry_utils.h>
#include <aricc_vision_msgs/Object.h>
#include <aricc_vision_msgs/ObjectArray.h>

#include <re_arm_utils/manipulation_tasks.h>
#include <re_arm_utils/re_arm_utils.h>
#include <re_states/combined_states.h>

#include <pick_and_place_control/pick_and_place.h>
#include <gripper_controls/gripper.h>
#include <geometry_msgs/Vector3.h>
#include <geometry_msgs/Pose2D.h>
#include <tf2_ros/transform_broadcaster.h>
#include <geometry_msgs/TransformStamped.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <tf2_ros/transform_listener.h>
#include <std_msgs/String.h>
#include <geometry_msgs/Vector3.h>

class PickRTT
{
  private:

  tf2_ros::Buffer buffer_;
  tf2_ros::TransformListener listener_;
  moveit::planning_interface::MoveGroupInterface move_group;
  geometry_msgs::Pose move_target;
   ros::NodeHandle nh_;
   ros::NodeHandle pnh_;

   ros::Publisher state_publisher_;
   ros::Subscriber sub_dlc_; //sub deep learning controller
   ros::Subscriber sub_object_;
   

   bool is_new_goal_;

   boost::mutex mutex_;

   std::vector<aricc_vision_msgs::ObjectArray> object_msgs_;
   std::vector<aricc_vision_msgs::Object> best_objects_;

   ManipulationTask task_;
   PerceiveDepthPtr depth_;

   std::vector<std::string> tray_state_;
   unsigned int cnt_find_object_;
   size_t best_slot_;

   actionlib::SimpleActionServer<re_pick_rtt::LoadAction> action_;
   std::string action_name_;
   re_pick_rtt::LoadGoal goal_;
   re_pick_rtt::LoadResult result_;

   ros::Time time_now_, time_start_;
   double rate_;
   double timeout_;

   std::string table_param_namespace_;
   std::string param_name_;

   double depth_table_height_;

   double offset_x_;
   double offset_y_;
   double offset_z_;
   double move_z_;
   double object_detect_z_;
   std::vector<Table> table_list_;

   double ik_duration_;
   double timer_start_;
   double timer_end_;
   double duration_timer_;
   double pos_y2;
   int timer_started_;
   std::string object_wanted_;
   double time_offset_;

  public:
   PickRTT(std::string name) : nh_(""), pnh_("~"),
   is_new_goal_(true),
   cnt_find_object_(0),
   offset_x_(0), offset_y_(0), offset_z_(0), move_z_(0), object_detect_z_(0),
   action_(nh_, name, boost::bind(&PickRTT::executeCB, this, _1), false),
   action_name_(name),listener_(buffer_) , move_group("gluon_arm") 
   {}

   ~PickRTT(void) {}


bool LookTablePose()
{   
    // Log information that the robot is moving to LookTablePose
    ROS_INFO("Moving to LookTablePose");

    // Set the planning time for the move group to 10 seconds
    move_group.setPlanningTime(10);

    // Set the pose reference frame to "base_link1"
    move_group.setPoseReferenceFrame("base_link1");

    // Set the named target pose to "new_look_table_pose"
    move_group.setNamedTarget("new_look_table_pose");

    // Move the robot to the specified pose
    move_group.move();

    // Log information that the robot has finished moving to LookTablePose
    ROS_INFO("Finished Moving to LookTablePose");

    // Return true to indicate successful execution
    return true;
}


bool MoveIt()
{   
    // Log information that the robot is moving to the transformed pose
    ROS_INFO("Moving To Transformed Pose");

    // Update the target position based on offsets
    // move_target.position.x += offset_x_;
    move_target.position.y = 0;
    move_target.position.z = move_z_ + 0.1;

    // Set the planning time for the move group to 10 seconds
    move_group.setPlanningTime(10);

    // Set the pose reference frame to "base_link1"
    move_group.setPoseReferenceFrame("base_link1");

    // Set the pose target to the modified target position
    move_group.setPoseTarget(move_target);

    // Log information about the target pose
    ROS_INFO_STREAM("Target Pose: " << move_target);

    // Move the robot to the specified pose
    move_group.move();

    // Reset the target position to the original move_z_
    // move_target.position.z = move_z

    // Set the pose target to the updated target position
    // move_group.setPoseTarget(move_target);

    // Move the robot to the original move_z_
    // move_group.move();

    // Log information that the robot has finished moving to the transformed pose
    ROS_INFO("Finished Moving to Transformed Pose");

    // Return true to indicate successful execution
    return true;
}

 bool transformation()
{   
    // Log information that the pose is being transformed to base_link
    ROS_INFO("Transforming pose to base_link");

    // Log information about the name of the best object
    ROS_INFO_STREAM("Best Object Name: " << best_objects_[0].name);

    // Declare a variable for the transformed pose
    geometry_msgs::TransformStamped transformStamped1;

    try {
        // Attempt to lookup the transform from "best_objects_[0].name" to "base_link1"
        transformStamped1 = buffer_.lookupTransform("base_link1", best_objects_[0].name, ros::Time(0));
    } catch (tf2::TransformException &ex) {
        // Log an error message if the transform lookup fails
        ROS_ERROR("Failed to lookup transform: %s", ex.what());
    }

    // Update the move_target pose based on the transformed values
    move_target.position.x = transformStamped1.transform.translation.x;
    move_target.position.y = transformStamped1.transform.translation.y;
    move_target.position.z = transformStamped1.transform.translation.z;
    move_target.orientation.x = transformStamped1.transform.rotation.x;
    move_target.orientation.y = transformStamped1.transform.rotation.y;
    move_target.orientation.z = transformStamped1.transform.rotation.z;
    move_target.orientation.w = transformStamped1.transform.rotation.w;

    // Log information about the transformed pose
    ROS_INFO_STREAM("Transformed Pose: " << move_target);

    // Return true to indicate successful execution
    return true; 
}

   bool initAction()
   {
     if (!loadTables())
        return false;
     object_msgs_.clear();
     pnh_.param<double>("rate", rate_, 20);
     // pnh_.param("table_param_namespace", table_param_namespace_, std::string("/aricc_dl_detection/dlRotatedRectFinder/"));
     pnh_.param("param_name", param_name_, std::string("z"));

     task_.now = kArmLookTable;

     state_publisher_ = nh_.advertise<std_msgs::String>("pick_rtt/state",1);

     action_.start();
     ROS_INFO(ANSI_COLOR_GREEN "Starting %s..." ANSI_COLOR_RESET, action_name_.c_str());

     return true;
   }


   void initSubscribe()
   {
     sub_object_ = nh_.subscribe("object", 1, &PickRTT::objectCB, this);
    sub_dlc_ = nh_.subscribe("deep_learning_controller/broadcast", 1, &PickRTT::stateCB, this);
   }

   void unsubscribe()
   {
     sub_object_.shutdown();
     sub_dlc_.shutdown();
   }

   bool loadTables()
    {
      table_list_.clear();
      XmlRpc::XmlRpcValue table_list;
      if (pnh_.getParam("rotating_stations", table_list))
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

void stateCB(const std_msgs::String::ConstPtr &msg)
  {
    std_msgs::String output;
    output.data = task_.toString().c_str();
    state_publisher_.publish(output);
  }

void objectCB(const aricc_vision_msgs::ObjectArray::ConstPtr &msg)
{
    // Lock the mutex to ensure thread safety
    boost::mutex::scoped_lock lock(mutex_);

    // Declare variables for transform and transform broadcaster
    geometry_msgs::TransformStamped transformStamped;
    static tf2_ros::TransformBroadcaster tf_broadcaster;

    // Get the current time
    ros::Time now = ros::Time::now();

    // Calculate the time difference between the current time and the message timestamp
    double time_diff = (now - msg->header.stamp).toSec();
    
    // Check if the time difference is within a threshold
    if (fabs(time_diff) < 0.5)
    {
        // Iterate through each object in the received message
        for (const auto& last_object_ : msg->objects) {

            // Populate the transformStamped message
            transformStamped.header.stamp = ros::Time::now();
            transformStamped.header.frame_id = "camera_color_optical_frame"; 
            transformStamped.child_frame_id = last_object_.name; 
            transformStamped.transform.translation.x = -last_object_.position.y; 
            transformStamped.transform.translation.y = -last_object_.position.x; 
            transformStamped.transform.translation.z = last_object_.position.z;

            // Set the quaternion based on object orientation
            tf2::Quaternion q;
            q.setRPY(1.57, -1.57, -last_object_.orientation.z);
            transformStamped.transform.rotation.x = q.x();
            transformStamped.transform.rotation.y = q.y();
            transformStamped.transform.rotation.z = q.z();
            transformStamped.transform.rotation.w = q.w();

            // Add the object message to the object_msgs_ vector
            object_msgs_.push_back(*msg);

            // Broadcast the transform
            tf_broadcaster.sendTransform(transformStamped);
        }
    }
}



   StateEnum findObject(std::vector<std::string> items,
                          std::vector<aricc_vision_msgs::Object> &best_objects)
   {
     if (++cnt_find_object_ >= 1000)
     {
       cnt_find_object_ = 0;
       object_msgs_.clear();
       return ABORTED;
     }

     ros::Time now = ros::Time::now();
     std::vector<aricc_vision_msgs::Object> detected_objects;
     detected_objects.clear();

     std::vector<aricc_vision_msgs::Object> final_detect;
     final_detect.clear();

     if (object_msgs_.size() == 0)
     {
       ROS_WARN("No object msgs received!");
       return ACTIVE;
     }

     /*
     To detect object a second time and to stop the timer which is started below.
     object_msgs_ only updates when it enters this state, it will not be updated while code in this state is running.
     Only tries to detect again if timer has started, 0 = not started, 1 = started.
     */
     if (timer_started_ == 1)
     {
       std::vector<aricc_vision_msgs::ObjectArray>::reverse_iterator rit2 = object_msgs_.rbegin();

       for (; rit2 != object_msgs_.rend(); ++rit2)
       {
         for (std::vector<aricc_vision_msgs::Object>::iterator itt = rit2->objects.begin(); itt != rit2->objects.end(); ++itt)
         {
           final_detect.push_back(*itt);
           ROS_INFO("Detected object: %s:[X: %f, Y: %f]", final_detect.rbegin()->name.c_str(), final_detect.rbegin()->position.x, final_detect.rbegin()->position.y);

           // If the object is detected the second time and its position is not more than 2 cm away from where it was initially detected, timer stops.
           if (final_detect.begin()->name.c_str() == object_wanted_ && fabs(fabs(final_detect.begin()->position.y) - fabs(pos_y2)) < 0.010)
           {
             timer_end_ = ros::Time::now().toSec();
             duration_timer_ = timer_end_ - timer_start_ -2.0;
             ROS_INFO(ANSI_COLOR_GREEN "Timer has ended. Duration is %.3lf s"
                        ANSI_COLOR_RESET, duration_timer_);
             if (duration_timer_ < 2)
             {
               ROS_WARN("Restart!");
               timer_started_ = 0;
               object_msgs_.clear();
               return ACTIVE;
             }
             timer_started_ = 2;
             object_msgs_.clear();
             cnt_find_object_ = 0;
             final_detect.clear();
             ros::Duration(2.0).sleep();
             return SUCCEEDED;
           }
         }
         final_detect.clear();
       }
       object_msgs_.clear();
       return ACTIVE;
     }

     std::vector<aricc_vision_msgs::ObjectArray>::reverse_iterator rit = object_msgs_.rbegin();
     for (; rit != object_msgs_.rend(); ++rit)
     {
       double time_diff = (now - rit->header.stamp).toSec();
       if (time_diff > 0.5)
         continue;
       for (std::vector<aricc_vision_msgs::Object>::iterator itt = rit->objects.begin(); itt != rit->objects.end(); ++itt)
         detected_objects.push_back(*itt);
     }

     int objects_size = detected_objects.size();
     if (objects_size == 0)
       return ACTIVE;

     std::string str = "Detected objects: [ ";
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
         if (it->name == *itt && (fabs(it->position.y) < 0.02 || (fabs(it->position.y) < 0.03 && timer_started_ != 0)))
         {
           cd_objects.push_back(*it);
           if (timer_started_ == 0)
           {
             pos_y2 = it->position.y;
             ROS_WARN("Timer started!");
             timer_started_ = 1;
             timer_start_ = ros::Time::now().toSec();
           }
           break;
         }
       }
     }

     str = "Candidate objects: [ ";
     for (size_t i = 0; i < cd_objects.size(); ++i)
     {
       str += cd_objects.at(i).name;
       str += " ";
     }
     str += "]";
     ROS_INFO("%s", str.c_str());

     if (cd_objects.size() == 0)
       return ACTIVE;

     // Sort objects by position y
     std::sort(cd_objects.begin(), cd_objects.end(), re_arm_utils::objectSort);
     //ROS_INFO("cd_objects: %lu, items: %lu", cd_objects.size(), items.size());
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
     object_wanted_ = best_objects.at(0).name;
     ROS_INFO("Object wanted: %s", object_wanted_.c_str());

     ros::Duration(3.0).sleep();

     if (timer_started_ == 2){
       ROS_INFO("Timer started 2");
       return SUCCEEDED;
     }
     else
     {
       object_msgs_.clear();
       return ACTIVE;
     }
   }

   StateEnum taskStep()
   {
         Gripper gripper(nh_); 

     if (task_.now != task_.last)
       ROS_INFO(ANSI_COLOR_GREEN "\n<-------- Task now: %s -------->\n"
                  ANSI_COLOR_RESET, task_.toString().c_str());

     task_.last = task_.now;
     StateEnum state;

     switch (task_.now)
     {
       case kArmLookTable:
          gripper.open();
           ros::Duration(0.5).sleep();
           timer_started_ = 0;
           task_.now = kFindObject;
      
         break;

       case kGetTableHeight:
         if (state == SUCCEEDED)
         {
           timer_started_ = 0;
           task_.now = kFindObject;
         }
         break;

       case kFindObject:
         state = findObject(task_.items, best_objects_);
         if (state == SUCCEEDED)
         {
         task_.now = kGripperLoad;
         }
       break;

       case kArmPreGrasp:
         if (state == SUCCEEDED)
         {
           ROS_INFO("Duration timer: %.3lf", duration_timer_);
           double sleep_duration = duration_timer_ - ik_duration_ - time_offset_;
           ROS_WARN("Sleep duration is %.3lf s!", sleep_duration);
           ros::Duration(sleep_duration).sleep();
           task_.now = kGripperLoad;
         }
         break;

       case kGripperLoad:
        //  if (state == SUCCEEDED)
        //  {
           re_arm_utils::getEmptyTraySlot(tray_state_, best_slot_);
           transformation();
           task_.now = kArmWaypoint1;
         
         break;

       case kArmWaypoint1:
         MoveIt();
         ros::Duration(duration_timer_).sleep();
         gripper.closeHalf();
         task_.now = kArmWaypoint2;
       break;

       case kArmWaypoint2:
            if (best_slot_ == 0){
              if (state == SUCCEEDED)
               task_.now = kArmGoTray;
            }
            if (best_slot_ == 1){
              if (state == SUCCEEDED)
               task_.now = kArmLeftWaypointToTray;
            }
            if (best_slot_ == 2){
            if (state == SUCCEEDED)
              task_.now = kArmGoTray;
            }
            break;

       case kArmLeftWaypointToTray:
          if (state == SUCCEEDED)
            task_.now = kArmGoTray;
          break;

       case kArmGoTray:
         if (best_slot_ == 0)
         if (best_slot_ == 1)
         if (best_slot_ == 2)
         if (state == SUCCEEDED)
           task_.now = kGripperUnload;
       break;

       case kGripperUnload:
         if (state == SUCCEEDED)
           task_.now = kArmAfterLoad1;
       break;

       case kArmAfterLoad1:
         if (best_slot_ == 0)
         if (best_slot_ == 1)
         if (best_slot_ == 2)
         if (state == SUCCEEDED)
           task_.now = kArmAfterLoad2;
       break;

      case kArmAfterLoad2:
          if (best_slot_ == 0){
            if (state == SUCCEEDED)
             task_.now = kGripperOpenFully;
           }
          if (best_slot_ == 1){
            if (state == SUCCEEDED)
             task_.now = kArmAfterLoad3;
           }
          if (best_slot_ == 2){
            if (state == SUCCEEDED)
             task_.now = kGripperOpenFully;
           }
          break;

     case kArmAfterLoad3:
          if (state == SUCCEEDED)
            task_.now = kGripperOpenFully;

       case kGripperOpenFully:
         if (state == SUCCEEDED)
           task_.now = kUpdateItemListAndTray;
         break;

      case kUpdateItemListAndTray:
        re_arm_utils::updateItemListAndTray(task_.items, tray_state_,
                                              best_objects_[0], best_slot_);
        if (task_.items.size() == 0)
          task_.now = kFinishTask;
        else
          task_.now = kArmLookTableAgain;
        break;

       case kArmLookTableAgain:
         if (state == SUCCEEDED)
           task_.now = kFindObject;
         break;

       case kFinishTask:
         if (state ==  SUCCEEDED)
         return SUCCEEDED;
     }
     return ACTIVE;
   }

   void resetState()
   {
     is_new_goal_ = true;

     time_start_ = ros::Time::now();
     task_.now = kArmLookTable;

     unsubscribe();
   }

   StateEnum isGoalValid(re_pick_rtt::LoadGoal goal)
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
     //   return ABORTED;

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

   void setAborted(re_pick_rtt::LoadResult result, std::string str = "")
   {
     ROS_ERROR("%s: Aborted, %s", action_name_.c_str(), str.c_str());
     result.tray_state = tray_state_;
     action_.setAborted(result);
     resetState();
   }

   void setSucceeded(re_pick_rtt::LoadResult result)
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

   void executeCB(const re_pick_rtt::LoadGoalConstPtr &goal_msg)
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
  ros::init(argc, argv, "re_pick_rtt_server");
  ros::NodeHandle nh;
  PickRTT action(ros::this_node::getName());
  if (!action.initAction())
  {
     ROS_ERROR("Failed to initialize PickRTT action.");
  }
  ros::spin();
  return 0;
} 