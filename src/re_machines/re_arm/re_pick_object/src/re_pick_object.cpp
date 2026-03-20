#include <re_pick_object/LoadAction.h>
#include <aricc_utils/geometry_utils.h>
#include <aricc_vision_msgs/Object.h>
#include <aricc_vision_msgs/ObjectArray.h>
#include "aricc_laser_pipeline/BeamDist.h"
#include "aricc_laser_pipeline/BeamDistArray.h"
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

#include <moveit_msgs/OrientationConstraint.h>
#include <moveit_msgs/Constraints.h>

#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit/planning_interface/planning_interface.h>
#include <moveit/robot_model_loader/robot_model_loader.h>

#include <splackie_speaker/speaker_lib.h>

int numofmoveright = 0;
double basePosition_y = 0;

class PickObject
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


// TF2 Transform Listener and Buffer
tf2_ros::Buffer buffer_;
tf2_ros::TransformListener listener_;

// MoveIt MoveGroupInterface for Robot Manipulation
moveit::planning_interface::MoveGroupInterface move_group;

// Action Server for re_pick_object::LoadAction
actionlib::SimpleActionServer<re_pick_object::LoadAction> action_;
std::string action_name_;
re_pick_object::LoadGoal goal_;
re_pick_object::LoadResult result_;

// Synchronization Mutexes
boost::mutex mutex_;
boost::mutex beam_mutex_;

// Object and Laser Message Containers
std::vector<aricc_vision_msgs::ObjectArray> object_msgs_;
std::vector<aricc_vision_msgs::Object> best_objects_;
aricc_laser_pipeline::BeamDistArray beam_msg_;

// Task and MoveBaseLocal Pointers
ManipulationTask task_;
MoveBaseLocalPtr gns_;

// Other Configuration Parameters
std::vector<std::string> tray_state_;
unsigned int cnt_find_object_;
size_t best_slot_;
ros::Time time_now_, time_start_;
double rate_;
double timeout_;
std::string table_param_namespace_;
std::string param_name_;
std_msgs::String msg;
double ik_duration_;
double depth_table_height_;
double offset_x_;
double offset_y_;
double offset_z_;
double move_z_;
double object_detect_z_;
std::vector<Table> table_list_;
bool is_new_goal_;

// Status Variables
int find_object_aborted = 0;
int find_object_succeeded = 0;
int try_pick_object_count = 0;

// Base Pose and Offset Parameters
double basePoseLeftY_;
double basePoseRightY_;
double X_offset_;
double Y_offset_;
double Z_offset_;
double basePoseRecoverLeftY_;
double basePoseRecoverRightY_;
double find_delay_;

// Target Pose for Robot Movement
geometry_msgs::Pose move_target;

// Gripper grip state
double dynamixel_current_1=0;
double dynamixel_current_2=0;

// ws
std::string ws;
double leftscalingfactor;
double rightscalingfactor;
double normal;
double reduced;
double stop;

splackie_speaker::SpeakerLib speaker_;
std::vector<std::string> object_names;


public:
  PickObject(std::string name) : nh_(""), pnh_("~"),
  is_new_goal_(true),
  cnt_find_object_(0),
  offset_x_(0), offset_y_(0), offset_z_(0), move_z_(0), object_detect_z_(0),
  action_(nh_, name, boost::bind(&PickObject::executeCB, this, _1), false),
  action_name_(name),listener_(buffer_) , move_group("gluon_arm"), speaker_(nh_)
   {   

   }

   ~PickObject(void) {}
    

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

// bool MoveIt()
// {
//     // Log information that the robot is moving to the transformed pose
//     ROS_INFO("Moving To Transformed Pose");

//     // Increase speed and accuracy of the arm
//     move_group.setGoalJointTolerance(0.001);
//     move_group.setMaxAccelerationScalingFactor(1.0);
//     move_group.setMaxVelocityScalingFactor(1.0);

//     // Update the target position based on offsets
//     move_target.position.x += offset_x_;
//     move_target.position.y += offset_y_;
//     move_target.position.z = move_z_ + 0.05;

//     // Set the planning time for the move group to 10 seconds
//     move_group.setPlanningTime(10);

//     // Set the pose reference frame to "base_link1"
//     move_group.setPoseReferenceFrame("base_link1");

//     // Get the current state of the robot
//     moveit::core::RobotStatePtr current_state = move_group.getCurrentState();
//     move_group.setStartState(*current_state);

//     // Set the pose target to the modified target position
//     move_group.setPoseTarget(move_target);

//     // Log information about the target pose
//     ROS_INFO_STREAM("Target Pose: " << move_target);

//     // Plan a trajectory to the target pose
//     moveit::planning_interface::MoveGroupInterface::Plan plan;
//     bool success = (move_group.plan(plan) == moveit::planning_interface::MoveItErrorCode::SUCCESS);

//     // Execute the planned trajectory if successful
//     if (success)
//     {
//         ROS_INFO("Plan found. Executing...");
//         move_group.execute(plan);
//     }
//     else
//     {
//         ROS_WARN("Failed to plan a trajectory.");
//         return false;
//     }

//     // Reset the target position to the original move_z_
//     move_target.position.z = move_z_;

//     // Set the pose target to the updated target position
//     move_group.setPoseTarget(move_target);

//     // Plan and move the robot to the original move_z_
//     success = (move_group.plan(plan) == moveit::planning_interface::MoveItErrorCode::SUCCESS);
//     if (success)
//     {
//         ROS_INFO("Plan found. Executing...");
//         move_group.execute(plan);
//     }
//     else
//     {
//         ROS_WARN("Failed to plan a trajectory to original position.");
//         return false;
//     }

//     // Log information that the robot has finished moving to the transformed pose
//     ROS_INFO("Finished Moving to Transformed Pose");

//     // Return true to indicate successful execution
//     return true;
// }

bool MoveIt()
{   
    // Log information that the robot is moving to the transformed pose
    ROS_INFO("Moving To Transformed Pose");

    //Increase speed and Accuracy of the arm
    move_group.setGoalJointTolerance(0.001);
    move_group.setMaxAccelerationScalingFactor(1.0);
    move_group.setMaxVelocityScalingFactor(1.0);

    // // Create orientation constraint
    // moveit_msgs::OrientationConstraint orientation_constraint;
    // orientation_constraint.header.frame_id = move_group.getPoseReferenceFrame();
    // orientation_constraint.link_name = move_group.getEndEffectorLink();
    // orientation_constraint.orientation = move_group.getCurrentPose().pose.orientation;
    // orientation_constraint.absolute_x_axis_tolerance = 0.4;
    // orientation_constraint.absolute_y_axis_tolerance = 0.4;
    // orientation_constraint.absolute_z_axis_tolerance = 0.4;
    // orientation_constraint.weight = 1.0;

    // // Create constraints message and add orientation constraint
    // moveit_msgs::Constraints constraints;
    // constraints.orientation_constraints.emplace_back(orientation_constraint);

    // // Set path constraints
    // move_group.setPathConstraints(constraints);

    // // checking for motion plan
    // move_target.position.x += offset_x_;
    // move_target.position.y += offset_y_;
    // move_target.position.z = move_z_;
    // move_group.setPoseTarget(move_target);
    // moveit::planning_interface::MoveGroupInterface::Plan plan;
    // bool success = (move_group.plan(plan) == moveit::planning_interface::MoveItErrorCode::SUCCESS);

    // // process the outcome
    // if (!success) {
    //     ROS_WARN("Failed to plan motion to target pose!");
    //     move_group.clearPathConstraints();

    //     // return false;
    // }

    // Update the target position based on offsets
    move_target.position.x += offset_x_;
    move_target.position.y += offset_y_;
    move_target.position.z = move_z_ + 0.05;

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

TaskEnum checkGripper(Gripper* gripper){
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
    if (dynamixel_current_1<=-100 && dynamixel_current_2 >= 100){
        ROS_INFO("Object received");
        task_.now = kGripperLoad;
        try_pick_object_count = 0;
      }
      else{
        ROS_WARN("Object loss");
        gripper->open();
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
          
          task_.now = kArmLookTable;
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
     pnh_.param<double>("normal", normal, 1.0);
     pnh_.param<double>("reduced", reduced, 0.5);
     pnh_.param<double>("stop", stop, 0.0);
     pnh_.param<double>("X_offset", X_offset_, 0);
     pnh_.param<double>("Y_offset", Y_offset_, 0);
     pnh_.param<double>("Z_offset", Z_offset_, 0);
     pnh_.param<double>("find_delay", find_delay_, 1.0);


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
     sub_object_ = nh_.subscribe("object", 1, &PickObject::objectCB, this);
     sub_dlc_ = nh_.subscribe("deep_learning_controller/broadcast", 1, &PickObject::stateCB, this);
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

    object_names.clear();

    // Get the current time
    ros::Time now = ros::Time::now();

    // Calculate the time difference between the current time and the message timestamp
    double time_diff = (now - msg->header.stamp).toSec();
    
    // Check if the time difference is within a threshold
    if (fabs(time_diff) < 2.0)
    {
        // Iterate through each object in the received message
        for (const auto& last_object_ : msg->objects) {

            // Populate the transformStamped message
            transformStamped.header.stamp = ros::Time::now();
            transformStamped.header.frame_id = "camera_color_optical_frame"; 
            transformStamped.child_frame_id = last_object_.name; 
            transformStamped.transform.translation.x = -last_object_.position.y; // add 0.01 offset to the coordinate as the tf seems to published further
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

            object_names.push_back(last_object_.name);

            // Broadcast the transform
            tf_broadcaster.sendTransform(transformStamped);
        }
    }
    else{
      ROS_WARN("Outdated Data");
    }
}
 

   StateEnum findObject(std::vector<std::string> items,
                          std::vector<aricc_vision_msgs::Object> &best_objects)
   {
     boost::mutex::scoped_lock lock(mutex_);
     if (++cnt_find_object_ >= 10)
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
       if (time_diff > 1.0){
         ROS_WARN("Eliminated by time diff");
         continue;
       }
       for (std::vector<aricc_vision_msgs::Object>::iterator itt = rit->objects.begin(); itt != rit->objects.end(); itt++)
       {
         if ((itt->position.y > 0.20)||(itt->position.y < -0.20)){// || (fabs(itt->position.y) < -0.2)) // CAleb 12/4/23 ori value: 0.20m
           ROS_INFO("Filtered Object:  %s:[%.3lf, %.3lf, %.3lf]", 
                  itt->name.c_str(),
                  itt->position.x,
                  itt->position.y,
                  aricc_utils::rad2Deg(itt->orientation.z));
           continue;
          }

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
     for (size_t i = 0; i < detected_objects.size(); i++)
     {
       str += detected_objects.at(i).name;
       str += " ";
     }
     str += "]";
     ROS_INFO("%s", str.c_str());

     std::vector<aricc_vision_msgs::Object> cd_objects;
     cd_objects.clear();
     for (std::vector<aricc_vision_msgs::Object>::iterator it = detected_objects.begin(); it != detected_objects.end(); it++)
     {
       for (std::vector<std::string>::iterator itt = items.begin(); itt != items.end(); itt++)
       {
         if (it->name == *itt)
         {
           cd_objects.push_back(*it);
           break;
         }
       }
     }

     str = "\nCandidate objects: [ ";
     for (size_t i = 0; i < cd_objects.size(); i++)
     {
       str += cd_objects.at(i).name;
       str += " ";
     }
     str += "]";
     ROS_INFO("%s", str.c_str());
     if (cd_objects.size() == 0)
     {
       ROS_WARN("No candidate objects!");
       return ABORTED;
     }

     // Sort objects by position y
     std::sort(cd_objects.begin(), cd_objects.end(), re_arm_utils::objectSort);
     best_objects.clear();
     object_names.clear();
     best_objects.push_back(cd_objects[0]);
     for (std::vector<aricc_vision_msgs::Object>::iterator it = cd_objects.begin(); it != cd_objects.end(); it++)
     {
       bool same_name = false;
       for (std::vector<aricc_vision_msgs::Object>::iterator itt = best_objects.begin(); itt != best_objects.end(); itt++)
       {
         if (it->name == itt->name)
           same_name = true;
       }
       if (!same_name)
         best_objects.push_back(*it);
         object_names.push_back(it->name);
     }
     object_msgs_.clear();
     cnt_find_object_ = 0;

     for (std::vector<aricc_vision_msgs::Object>::iterator it = best_objects.begin(); it != best_objects.end(); it++)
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
     // Initialise gripper library and manipulator library
     Gripper gripper(nh_); 
     PickAndPlace pick(nh_);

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
        // Move to the LookTablePose
        // LookTablePose();
        pick.setPose("new_look_table_pose");

        // Open the gripper
        gripper.open();

        // Proceed to the next state (kFindObject)
        ros::Duration(find_delay_).sleep();
        speaker_.say("detecting", object_names);

        task_.now = kFindObject;
        break;



        case kFindObject:
        ros::Duration(0.1).sleep();
        state = findObject(task_.items, best_objects_);
        msg.data="findobject";
        pub_event_out_.publish(msg);
        
        if (state == SUCCEEDED)
         {
           find_object_succeeded +=1;
           ROS_INFO(ANSI_COLOR_GREEN "find_object_succeeded count: %d" ANSI_COLOR_RESET, find_object_succeeded);
           //if(depth_table_height_==0.0 && fabs(best_objects_[0].position.y) > 0.05){
            //ROS_INFO("Aligning Object");
            //task_.now  = kBaseAlignObject;
           //}else{

           task_.now = kGripperReady;

           speaker_.say("picking", {object_names.front()});
           object_names.clear();
           msg.data="picking";
           pub_event_out_.publish(msg);
           //}
         }
        else if (state == ABORTED)
         {
          find_object_aborted += 1;
          ROS_WARN("find_object_aborted count: %d", find_object_aborted);
          if (find_object_aborted == 1){
              task_.now = kBaseMoveRight;
            }
          else if (find_object_aborted == 2){
             task_.now = kBaseCheckState;
            }
          else if (find_object_aborted >= 3){
            //  if(ws!="WS04")
             task_.now = kBaseRecoverRight;
            //  else
            //  task_.now = kFinishTask;
            }
         }
        break;

        case kBaseAlignObject:
          basePose.x = 0.0;
          basePose.y = best_objects_[0].position.y + offset_y_;
          basePose.theta = 0.0;
    
          basePosition_y += basePose.y; //added to store offset value from alignment to object
          // ROS_INFO("SPlackie's Base is Offset by: %d", alignoffset);
    
          state = gns_->moveBaseLocal(basePose);
          if (state == SUCCEEDED)
          {
            // ros::Duration(1.0).sleep();
            task_.now = kStopBase;
          }
        break;

       case kBaseCheckState:
         ROS_WARN("Number of move right is %d, basePosition_y is %lf ", numofmoveright, basePosition_y);
         task_.now = kBaseMoveLeft;
         break;

       case kBaseMoveRight:
         ws = ros::param::param<std::string>("manipulation_ws", "WS00");
         if(ws=="WS14"){
          // not moving
          leftscalingfactor = stop;
          rightscalingfactor = stop;
         }else if(ws=="WS6"){
          // not moving left
          leftscalingfactor = stop;
          rightscalingfactor = normal;
         }else if(ws==""){
          // move less right
          leftscalingfactor = normal;
          rightscalingfactor = reduced;
         }else if(ws==""){
          leftscalingfactor = 0.5;
          rightscalingfactor = 1.2;
         }else if(ws==""){
          // 
          leftscalingfactor = stop;
          rightscalingfactor = 2;
         }else if(ws==""){
          // not moving right
          leftscalingfactor = normal;
          rightscalingfactor = stop;
         }else{
          // normal movement
          leftscalingfactor = normal;
          rightscalingfactor = normal;
         }
         basePose.x = 0.0;
         basePose.y = (basePoseRightY_*rightscalingfactor)-basePosition_y; //-0.36
         basePose.theta = 0.0;
         state = gns_->moveBaseLocal(basePose);
         msg.data="moving";
         pub_event_out_.publish(msg);
        if (state == SUCCEEDED)
         {
           basePosition_y += basePose.y;
           numofmoveright = 1;
           task_.now = kStopBase;
         }
        break;

       case kBaseMoveLeft:
         basePose.x = 0.0;
         basePose.y = (basePoseLeftY_*leftscalingfactor)-basePosition_y; //0.18
        //  if (ws=="WS04"){
        //   basePose.y*=0;
        //  }
         basePose.theta = 0.0;
         state = gns_->moveBaseLocal(basePose);
         msg.data="moving";
         pub_event_out_.publish(msg);
        if (state == SUCCEEDED)
         {
           basePosition_y += basePose.y;
           numofmoveright = 2;
          //  if (ws=="WS04"){
          //  numofmoveright = 3;
          //  }
           task_.now = kStopBase;
         }
        break;
       
       // Changed by Kovan on 7 June 2023 for center POS before leaving WS 
       case kBaseRecoverLeft:
         basePose.x = 0.0;
         basePose.y = -basePosition_y;
         basePose.theta = 0.0;
         state = gns_->moveBaseLocal(basePose);
         msg.data="moving";
         pub_event_out_.publish(msg);
       if (state == SUCCEEDED)
        {
          basePosition_y += basePose.y;
          task_.now = kStopBaseBeforeFinish;
        }
       break;
        
       // Changed by Kovan on 7 June 2023 for center POS before leaving WS 
       case kBaseRecoverRight:
         basePose.x = 0.0;
         basePose.y = -basePosition_y;
         basePose.theta = 0.0;
         state = gns_->moveBaseLocal(basePose);
         msg.data="moving";
         pub_event_out_.publish(msg);
       if (state == SUCCEEDED)
        {
          basePosition_y += basePose.y;
          task_.now = kStopBaseBeforeFinish;
        }
       break;

       case kStopBase:
         basePose.x = 0.0;
         basePose.y = 0.0;
         basePose.theta = 0.0;
         state = gns_->moveBaseLocal(basePose);
         if (state == SUCCEEDED)
         {
          // ros::Duration(find_delay_).sleep(); //prev 1s france
          task_.now = kArmLookTable;
         }
         else if (state == ABORTED)
       return ABORTED;
       break;
       
       // Changed by Kovan on 7 June 2023 for center POS before leaving WS 
       case kStopBaseBeforeFinish:
         basePose.x = 0.0;
         basePose.y = 0.0;
         basePose.theta = 0.0;
         state = gns_->moveBaseLocal(basePose);
         if (state == SUCCEEDED){
	  pick.setPose("nav_pose");
	  task_.now = kFinishTask;
	  }
         if (state == ABORTED)
       return ABORTED;
       break;

      case kGripperReady:
        // Wait for a duration, perform a transformation, and move to the pre-grasp state
        ros::Duration(2).sleep();
        transformation();
        task_.now = kArmPreGrasp;
      break;


      case kArmPreGrasp:
        // Perform MoveIt, close the gripper on the best object, and proceed to the next state
        MoveIt();
        // ros::Duration(1).sleep();
        // gripper.closeGripper(best_objects_[0].name);
        gripper.closeTight();

        task_.now = checkGripper(&gripper);
      break;


      case kArmGoDown:
        // Proceed to updating the item list and tray state
        task_.now = kUpdateItemListAndTray;
      break;


      case kGripperLoad:
        // Get an empty tray slot, update the task state, and publish a message for placing
        re_arm_utils::getEmptyTraySlot(tray_state_, best_slot_);
        task_.now = kArmWaypoint1;

        // Publish a message for placing
        msg.data = "placing";
        pub_event_out_.publish(msg);
      break;

      case kArmWaypoint1:
        // Set the named target for approaching the tray and move the arm
        pick.setPose("b4_approach_tray");
        // move_group.clearPathConstraints();

        pick.setPose("approach_tray");

        // Proceed to the next state (kArmGoTray)
        task_.now = kArmGoTray;
      break;



      case kArmGoTray:
      // Check the best tray slot and perform corresponding actions
      if (best_slot_ == 0) {
        pick.setPose("approach_tray_one");
        gripper.release();
    } else if (best_slot_ == 1) {
        pick.setPose("approach_tray_two");
        gripper.release();
    } else if (best_slot_ == 2) {
        pick.setPose("approach_tray_three");
        gripper.release();
    }

      // Move back to the general approach tray position
      pick.setPose("approach_tray");

      // Proceed to updating the item list and tray state
      task_.now = kUpdateItemListAndTray;
      break;



       case kUpdateItemListAndTray:
         re_arm_utils::updateItemListAndTray(task_.items, tray_state_, best_objects_[0], best_slot_);
         if (task_.items.size() == 0) {

           if (numofmoveright == 1 ){//&& basePosition_y == basePoseRightY_){ // basePosition_y == 0.12
            //  if(ws!="WS04")
              task_.now = kBaseRecoverLeft;
            //  else
              // task_.now = kFinishTask;
           }
           else if (numofmoveright == 2){
             task_.now = kBaseRecoverRight; 
           }
           else{
            // if(ws!="WS04")
              task_.now = kBaseRecoverCentre;
            //  else
              // task_.now = kFinishTask;
           }
            //  task_.now = kBaseRecoverCentre; // DO NOT REMOVE 
             
         }
         else
         {
           if (best_objects_.size() != 0){   
             best_objects_.erase(best_objects_.begin());
           }
           ROS_INFO("Have %lu best objects", best_objects_.size());
           task_.now = kArmLookTable;
         }
         break;

      case kArmLookTableAgain:
        // Perform LookTablePose, wait for a duration, and transition to kArmLookTable
        // pick.setPose("new_look_table_pose");
        // ros::Duration(find_delay_).sleep();
        task_.now = kArmLookTable;
      break;

      case kBaseRecoverCentre:
         basePose.x = 0.0;
         basePose.y = -basePosition_y;
         basePose.theta = 0.0;
         state = gns_->moveBaseLocal(basePose);
         msg.data="moving";
         pub_event_out_.publish(msg);
       if (state == SUCCEEDED)
        {
          basePose.x = 0.0;
          basePose.y = 0.0;
          basePose.theta = 0.0;
          state = gns_->moveBaseLocal(basePose);
          if (state==SUCCEEDED){
            task_.now = kFinishTask;
          }
        }
      break;




    case kFinishTask:
      // Set the named target for navigation pose and move the arm
      pick.setPose("nav_pose");

      // Open the gripper and reset variables
      gripper.open();
      numofmoveright = 0;
      find_object_succeeded = 0;
      find_object_aborted = 0;
      basePosition_y = 0;

      speaker_.say("taskended", {});

    // Return SUCCEEDED to indicate successful completion
    return SUCCEEDED;

     }
     return ACTIVE;
   }

   void resetState()
   {
    //  gns_->stopBase();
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

       //time_now_ = ros::Time::now();
       ros::Duration duration = ((time_now_ = ros::Time::now()) - time_start_);
       if (duration.toSec() >= goal_.timeout
            && goal_.timeout != 0.0)
       {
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
    ros::NodeHandle nh;

      PickObject action(ros::this_node::getName());
      
      if (!action.initAction()) {
        ROS_ERROR("Failed to initialize PickObject action.");
      }
   
    ros::spin();
    return 0;
}
