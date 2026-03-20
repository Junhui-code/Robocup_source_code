#include <cot_pick/CotAction.h>

#include <aricc_utils/geometry_utils.h>
#include <aricc_vision_msgs/Object.h>
#include <aricc_vision_msgs/ObjectArray.h>
#include <ros_vosk/speech_recognition.h>
#include "aricc_laser_pipeline/BeamDist.h"
#include "aricc_laser_pipeline/BeamDistArray.h"
#include <re_arm_utils/manipulation_tasks.h>
#include <re_arm_utils/re_arm_utils.h>
#include <re_states/combined_states.h>
#include <gripper_controls/gripper.h>
#include <pick_and_place_control/pick_and_place.h>
#include <geometry_msgs/Vector3.h>
#include <geometry_msgs/Pose2D.h>
#include <tf2_ros/transform_broadcaster.h>
#include <geometry_msgs/TransformStamped.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <tf2_ros/transform_listener.h>
#include <std_msgs/String.h>



class CotPick
{
  private:
  		
// ROS Node Handles and Publishers
   ros::NodeHandle nh_;
   ros::NodeHandle pnh_;
   ros::Publisher pub_event_out_;
   ros::Publisher state_publisher_;
   ros::Subscriber sub_dlc_; //sub deep learning controller
   ros::Subscriber sub_object_;
   ros::Subscriber sub_beam_;
   ros::Subscriber sub_voice_;

   // TF2 Transform Listener and Buffer
    tf2_ros::Buffer buffer_;
    tf2_ros::TransformListener listener_;

   bool is_new_goal_;

   boost::mutex mutex_;
   boost::mutex beam_mutex_;

   // MoveIt MoveGroupInterface for Robot Manipulation
   moveit::planning_interface::MoveGroupInterface move_group;

   std::vector<aricc_vision_msgs::ObjectArray> object_msgs_;
   std::vector<aricc_vision_msgs::Object> best_objects_;
   std::vector<ros_vosk::speech_recognition> voice_commands_; // Change made here

   aricc_laser_pipeline::BeamDistArray beam_msg_;

   ManipulationTask task_;
   MoveBaseLocalPtr gns_;

   std::vector<std::string> tray_state_;
   unsigned int cnt_find_object_;
   size_t best_slot_;

   actionlib::SimpleActionServer<cot_pick::CotAction> action_;
   std::string action_name_;
   cot_pick::CotGoal goal_;
   cot_pick::CotResult result_;

   ros::Time time_now_, time_start_;
   double rate_;
   double timeout_;

  //  std::string table_param_namespace_;
   std::string param_name_;
   std::string command_type_;
   std::string command_type;
   std::string command_str_;
   double ik_duration_;
   double depth_table_height_;

   double offset_x_;
   double offset_y_;
   double offset_z_;
   double move_z_;
   double object_detect_z_;
   std::vector<Table> table_list_;

  std_msgs::String msg;


   // Status Variables
   int find_object_aborted = 0;
   int find_object_succeeded = 0;
   int try_pick_object_count = 0;

   double basePoseLeftY_;
   double basePoseRightY_;
   double X_offset_;
   double Y_offset_;
   double Z_offset_;
   double basePoseRecoverLeftY_;
   double basePoseRecoverRightY_;
   double find_delay_;

   int numofmoveright = 0;
   double basePosition_y = 0;

   // Target Pose for Robot Movement
   geometry_msgs::Pose move_target;

   // Gripper grip state
   double dynamixel_current_1=0;
   double dynamixel_current_2=0;

  public:
   CotPick(std::string name) : nh_(""), pnh_("~"),
   is_new_goal_(true),
   cnt_find_object_(0),
   offset_x_(0), offset_y_(0), offset_z_(0), move_z_(0), object_detect_z_(0),
   action_(nh_, name, boost::bind(&CotPick::executeCB, this, _1), false),
   action_name_(name),
   listener_(buffer_),
   move_group("gluon_arm")
   {}

    ~CotPick(void) {}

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
    ROS_INFO("Offest_y_ = %f", offset_y_);

    move_group.setGoalJointTolerance(0.001);
    move_group.setMaxAccelerationScalingFactor(1.0);
    move_group.setMaxVelocityScalingFactor(1.0);
    
    // Update the target position based on offsets
    move_target.position.x += offset_x_;
    move_target.position.y += offset_y_;
    move_target.position.z = move_z_+ 0.05;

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
    move_target.position.z = move_z_;

    // Set the pose target to the updated target position
    move_group.setPoseTarget(move_target);

    // Move the robot to the original move_z_
    move_group.move();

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

   TaskEnum checkGripper(){
    // Log information that the robot is moving to the transformed pose
    ROS_INFO("Leaving Station");

    //Increase speed and Accuracy of the arm
    move_group.setGoalJointTolerance(0.001);
    move_group.setMaxAccelerationScalingFactor(1.0);
    move_group.setMaxVelocityScalingFactor(1.0);

    // Update the target position based on offsets
    move_target.position.x += offset_x_;
    move_target.position.y += offset_y_;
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

    // Get gripper information
    ros::param::get("/dynamixel_current_0",dynamixel_current_1);
    ros::param::get("/dynamixel_current_1",dynamixel_current_2);

    // Check for success or failure
    if (dynamixel_current_1<=-100 || dynamixel_current_2 >= 100){
        ROS_INFO("Object received");
        task_.now = kGripperLoad;
        try_pick_object_count = 0;
      }
      else{
        ROS_WARN("Object loss");
        if (try_pick_object_count == 1){
          re_arm_utils::getEmptyTraySlot(tray_state_, best_slot_);
          re_arm_utils::updateItemListAndTrayWhenFail(task_.items, tray_state_, best_objects_[0], best_slot_);
          try_pick_object_count = 0;
          if (best_objects_.size() != 0){   
            best_objects_.erase(best_objects_.begin());
          }
          ROS_INFO("Have %lu best objects", best_objects_.size());
          }
          else{
            try_pick_object_count++;
          }
          
          task_.now = kArmLookTableAgain;
        }
    // Return for next task
    return task_.now;
   }

      bool initAction()
   {
     if (!loadTables())
        return false;
     object_msgs_.clear();
     pnh_.param<double>("rate", rate_, 20);
     // pnh_.param("table_param_namespace", table_param_namespace_, std::string("/aricc_dl_detection/dlRotatedRectFinder/"));
     pnh_.param("param_name", param_name_, std::string("z"));

     //Modular kBaseMoveLeft & kBaseMoveRight
     pnh_.param<double>("basePoseLeftY", basePoseLeftY_, 0.12);
     pnh_.param<double>("basePoseRightY", basePoseRightY_, -0.26);

     //Modular kBaseRecoverLeft & kBaseRecoverRight
     pnh_.param<double>("basePoseRecoverLeftY", basePoseRecoverLeftY_, 0.14);
     pnh_.param<double>("basePoseRecoverRightY", basePoseRecoverRightY_, -0.12);
     pnh_.param<double>("X_offset", X_offset_, 0);
     pnh_.param<double>("Y_offset", Y_offset_, 0);
     pnh_.param<double>("Z_offset", Z_offset_, 0);
     pnh_.param<double>("find_delay", find_delay_, 1.0);


     pnh_.param<std::string>("command_str", command_str_, "finish");
     pnh_.param<std::string>("command_type", command_type, "visual");
     command_type_ = command_type;

     gns_ = MoveBaseLocalPtr(new MoveBaseLocal());

     pub_event_out_ = nh_.advertise<std_msgs::String>("re_pick_led", 1);
     state_publisher_ = nh_.advertise<std_msgs::String>("pick_object/state",1);

     task_.now = kArmLookTable;
     action_.start();
     ROS_INFO(ANSI_COLOR_GREEN "Starting %s..." ANSI_COLOR_RESET, action_name_.c_str());

     return true;
   }

   void initSubscribe()
   {
     sub_object_ = nh_.subscribe("object", 1, &CotPick::objectCB, this);
     sub_dlc_ = nh_.subscribe("deep_learning_controller/broadcast", 1, &CotPick::stateCB, this);
     sub_beam_ = nh_.subscribe("laser", 1, &CotPick::beamCB, this);
     sub_voice_ = nh_.subscribe("voice", 1, &CotPick::voiceCB, this); // Change made here
   }

   void unsubscribe()
   {
     sub_object_.shutdown();
     sub_dlc_.shutdown();
     sub_beam_.shutdown();
     sub_voice_.shutdown(); // Change made here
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
    if (fabs(time_diff) < 2)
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

   void beamCB(const aricc_laser_pipeline::BeamDistArray::ConstPtr &msg)
   {
     boost::mutex::scoped_lock lock(beam_mutex_);
     beam_msg_ = *msg;
   }

   void voiceCB(const ros_vosk::speech_recognition::ConstPtr &msg)
   {
     boost::mutex::scoped_lock lock(beam_mutex_);
     voice_commands_.push_back(*msg);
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

// function to make SPlackie accept acoustic commands for COT technical challenge.
// Command words can be changed by changeing the 'command_str' value
   StateEnum WaitVoiceSignal()
   {
     boost::mutex::scoped_lock lock(mutex_);
     ros::Time now = ros::Time::now();

     if (voice_commands_.size() == 0)
     {
       ROS_WARN("No voice commands received!");
       return ACTIVE;
     }

     std::string command_str = command_str_;
     // if break, use iterator 
     for (size_t i = 0; i < voice_commands_.size(); ++i)
     {
       double time_diff = (now - voice_commands_[i].time_recognized).toSec();
       if (time_diff > 0.5)
         continue;
       size_t heard = voice_commands_.at(i).final_result.rfind(command_str);
       if (heard != std::string::npos)
         return SUCCEEDED;
     }

     return ACTIVE;
   }

   StateEnum waitSignal()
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
         detected_objects.push_back(*itt);
     }
     int objects_size = detected_objects.size();
     if (objects_size == 0)
     {
       ROS_WARN("%s: Cannot receive object. size: %d/%lu", action_name_.c_str(), objects_size, object_msgs_.size());
       return ACTIVE;
     }

     object_msgs_.clear();
     cnt_find_object_ = 0;
     std::string key = "Okay";
     for (size_t i = 0; i < detected_objects.size(); ++i)
     {
       size_t found = detected_objects.at(i).name.rfind(key);
       if (found != std::string::npos)
         return SUCCEEDED;
     }
     return ACTIVE;
   }

   StateEnum taskStep()
   {
     Gripper gripper(nh_); 
     PickAndPlace pick(nh_);
     if (task_.now != task_.last)
       ROS_INFO(ANSI_COLOR_GREEN "\n<-------- Task now: %s -------->\n"
                  ANSI_COLOR_RESET, task_.toString().c_str());
     task_.last = task_.now;

     StateEnum state;
     geometry_msgs::Pose2D basePose;
     basePose.x = 0.0;
     basePose.y = 0.0;
     basePose.theta = 0.0;

     switch (task_.now)
     {
       case kArmLookTable:
        LookTablePose();
        // Open the gripper
        gripper.open();         
        // if (state == SUCCEEDED)
           task_.now = kWaitSignal;
         break;

      //  case kGetTableHeight:
      //    state = depth_->perceiveDepth(depth_table_height_, object_detect_z_);
      //    if (state == SUCCEEDED)
      //      task_.now = kWaitSignal;
      //    break;

       case kWaitSignal:
         if (command_type_ == "visual")
           state = waitSignal();
         else
           state = WaitVoiceSignal();

         if (state == SUCCEEDED)
           task_.now = kGripperClap;
          //  task_.now = kFindObject;
         break;

       case kGripperClap:
         msg.data="default";
         pub_event_out_.publish(msg);
          gripper.closeTight();
          ros::Duration(1).sleep();
          gripper.open();
          task_.now = kFindObject;
         break;

       case kFindObject:
         state = findObject(task_.items, best_objects_);
         msg.data="findobject";
         pub_event_out_.publish(msg);
         if (state == SUCCEEDED)
           task_.now = kArmPreGrasp;
         break;

      //  case kGripperReady:
      //    //state = gms_->moveGripper("gripper_open_ready");
      //    gripper.open();
      //    task_.now = kArmPreGrasp;
      //    break;

       case kArmPreGrasp:
        //  state = checkArmIK(best_objects_[0], true, false);
        //  if (state == SUCCEEDED)
        msg.data="picking";
        pub_event_out_.publish(msg);
        ros::Duration(2).sleep();
        transformation();
        ros::Duration(1).sleep();
        task_.now = kArmGoDown;
         break;

       case kArmGoDown:
        MoveIt();
        ros::Duration(1).sleep();
        task_.now = kGripperLoad;
        break;

       case kGripperLoad:
         gripper.closeTight();
        msg.data = "placing";
        pub_event_out_.publish(msg);
         pick.setPose("b4_approach_tray");
        re_arm_utils::getEmptyTraySlot(tray_state_, best_slot_);
         task_.now = kArmWaypoint1;
         break;

       case kArmWaypoint1:
        // Set the named target for approaching the tray and move the arm
        move_group.setNamedTarget("approach_tray");
        move_group.move();

        // Proceed to the next state (kArmGoTray)
        task_.now = kArmGoTray;
      break;



      case kArmGoTray:
      // Check the best tray slot and perform corresponding actions
      if (best_slot_ == 0) {
        move_group.setNamedTarget("approach_tray_one");
        move_group.move();
        gripper.release();
    } else if (best_slot_ == 1) {
        move_group.setNamedTarget("approach_tray_two");
        move_group.move();
        gripper.release();
    } else if (best_slot_ == 2) {
        move_group.setNamedTarget("approach_tray_three");
        move_group.move();
        gripper.release();
    }

      // Move back to the general approach tray position
      move_group.setNamedTarget("approach_tray");
      move_group.move();

      // Proceed to updating the item list and tray state
      task_.now = kUpdateItemListAndTray;
      break;

      //  case kGripperUnload:
      //    state = gms_->moveGripper("gripper_open_unload");
      //    if (state == SUCCEEDED)
      //      task_.now = kArmAfterLoad1;
      //    break;

       case kUpdateItemListAndTray:
         re_arm_utils::updateItemListAndTray(task_.items, tray_state_,
                                               best_objects_[0], best_slot_);
         if (task_.items.size() == 0)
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
        LookTablePose();
        ros::Duration(find_delay_).sleep();
        task_.now = kArmLookTable;
        break;

        //  case kUpdateBestObjectList:
        //    if (best_objects_.size() != 0)
        //    best_objects_.erase(best_objects_.begin());

        //    ROS_INFO("Have %lu best objects", best_objects_.size());
        //    if (best_objects_.size() == 0)
        //      task_.now = kBaseCheckState;
        //    else
        //      task_.now = kBaseAlignObject;
        //    break;

       case kFinishTask:
         move_group.setNamedTarget("nav_pose");
         move_group.move();
         // Open the gripper and reset variables
         gripper.open();
         numofmoveright = 0;
         find_object_succeeded = 0;
         find_object_aborted = 0;
         basePosition_y = 0;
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

    StateEnum isGoalValid(cot_pick::CotGoal goal)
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

    void setAborted(cot_pick::CotResult result, std::string str = "")
    {
      ROS_ERROR("%s: Aborted, %s", action_name_.c_str(), str.c_str());
      result.tray_state = tray_state_;
      action_.setAborted(result);
      resetState();
    }

    void setSucceeded(cot_pick::CotResult result)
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

    void executeCB(const cot_pick::CotGoalConstPtr &goal_msg)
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
  ros::init(argc, argv, "cot_pick_server");
  CotPick cot_pick(ros::this_node::getName());
  if (!cot_pick.initAction())
    return 0;
  ros::spin();
  return 0;
}
