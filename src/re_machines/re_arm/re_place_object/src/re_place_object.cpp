#include <math.h>
#include <iterator>

#include <re_place_object/UnloadAction.h>

#include <aricc_utils/geometry_utils.h>
#include <aricc_vision_msgs/Object.h>
#include <aricc_vision_msgs/ObjectArray.h>
#include <pick_and_place_control/pick_and_place.h>
#include <gripper_controls/gripper.h>
#include <re_arm_utils/manipulation_tasks.h>
#include <re_arm_utils/re_arm_utils.h>
#include <re_states/combined_states.h>

#include <std_msgs/String.h>
#include <geometry_msgs/Pose2D.h>

#include <tf2_ros/message_filter.h>  
#include <tf2_ros/transform_listener.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <message_filters/subscriber.h>

#include <splackie_speaker/speaker_lib.h>

int numofmoveleft = 0;
int numofmoveright = 0;
int stop = 0;
double basePosition_y = 0; //added

class PlaceObject
{
  private:

  // TF2 Transform Listener and Buffer
tf2_ros::Buffer buffer_;
tf2_ros::TransformListener listener_;

// MoveIt MoveGroupInterface for Robot Manipulation
geometry_msgs::Pose move_target;
geometry_msgs::Pose plan_target;

   ros::NodeHandle nh_;
   ros::NodeHandle pnh_;

   ros::Subscriber sub_object_;
   ros::Subscriber sub_empty_space_;
   ros::Subscriber sub_es_status_;
   ros::Subscriber sub_beam_;
   ros::Subscriber sub_dlc_; //sub deep learning controller

   ros::Publisher pub_event_out_;
   ros::Publisher LED_pub_;
   ros::Publisher state_publisher_;


   bool is_new_goal_;

   boost::mutex mutex_;
   boost::mutex beam_mutex_;

   std::vector<aricc_vision_msgs::ObjectArray> object_msgs_;
   std::vector<aricc_vision_msgs::Object> best_containers_;
   std::vector<std::pair<std::string, std::string>> best_items_;
   moveit::planning_interface::MoveGroupInterface move_group;
   moveit::planning_interface::MoveGroupInterface::Plan my_plan;
   bool my_plan_sucess = false;

   std::vector<aricc_vision_msgs::ObjectArray> empty_space_msgs_;

  //  tf2_ros::MessageFilter<aricc_vision_msgs::ObjectArray> tf2_filter_;
  //  message_filters::Subscriber<aricc_vision_msgs::ObjectArray> point_sub_;

   aricc_laser_pipeline::BeamDistArray beam_msg_;

   ManipulationTask task_;
   MoveBaseLocalPtr gns_;

   decltype(task_.place_items.begin()) remove_tray_iterator_;

   std::vector<std::string> tray_state_;
   unsigned int cnt_find_object_;
   int remove_tray_iterator;
   size_t best_slot_;
   unsigned short slot = 0;
   int best_slot__;
   actionlib::SimpleActionServer<re_place_object::UnloadAction> action_;
   std::string action_name_;
   re_place_object::UnloadGoal goal_;
   re_place_object::UnloadFeedback feedback_;
   re_place_object::UnloadResult result_;

   ros::Time time_now_, time_start_;
   double rate_;
   double timeout_;

   std::string container_1_param_namespace_;
   std::string container_2_param_namespace_;
   // std::string container_3_param_namespace_;
   std::string param_name_;
   double ik_duration_;
   double depth_table_height_;

   double offset_x_;
   double offset_y_;
   double offset_z_;
   double move_z_;
   double object_detect_z_;
   std::vector<Table> table_list_;

   bool en_empty_space_;  //enable and disable empty_space

   double gripper_length_;
   double gripper_pitch_angle_;
   std::string es_status_;
   int find_table_count = 0;
   int find_container_aborted = 0;

   double basePoseLeftY_;
   double basePoseRightY_;

   double basePoseRecoverLeftY_;
   double basePoseRecoverRightY_;

   double lowlimitx_;
   double highlimitx_;

   double preunload_timestate_;

   double arm_roll_angle_;

   double container_offset_;

   std_msgs::String led_msg;

   double limit_low_y;
   double limit_low_y_h0;
   double limit_low_y_h05;
   double limit_low_y_h10;
   double limit_low_y_h15;

   double limit_high_y;
   double limit_high_y_h0;
   double limit_high_y_h05;
   double limit_high_y_h10;
   double limit_high_y_h15;

   //ws scaling factor
   std::string ws;
   double leftscalingfactor;
   double rightscalingfactor;
   double normal;
   double reduced;
   double stop;

   splackie_speaker::SpeakerLib speaker_;
   std::vector<std::string> object_names;
  
  public:
   PlaceObject(std::string name) : nh_(""), pnh_("~"),
   is_new_goal_(true),
   cnt_find_object_(0),
   offset_x_(0), offset_y_(0), offset_z_(0), move_z_(0), object_detect_z_(0),
   action_(nh_, name, boost::bind(&PlaceObject::executeCB, this, _1), false),
   action_name_(name), move_group("gluon_arm") ,listener_(buffer_), speaker_(nh_)
   //tf2_filter_(point_sub_, buffer_, "base_link1", 10, 0) 
   {
      // point_sub_.subscribe(nh_, "/empty_spaces", 10);
      // tf2_filter_.registerCallback(boost::bind(&PlaceObject::emptySpaceCB, this, _1));
   }

   ~PlaceObject(void) {}

   bool initAction()
   { 

    best_slot__=0;

     if (!loadTables())
        return false;
     object_msgs_.clear();
     pnh_.param<double>("rate", rate_, 20);
     pnh_.param<double>("gripper_length", gripper_length_, 0.20);
     pnh_.param<double>("gripper_pitch_angle", gripper_pitch_angle_, 1.0472);
     pnh_.param("container_1_param_namespace", container_1_param_namespace_, std::string("/aricc_2d_detection/container_1_detect_RotatedRectFinder/"));
     pnh_.param("container_2_param_namespace", container_2_param_namespace_, std::string("/aricc_2d_detection/container_2_detect_RotatedRectFinder/"));
     // pnh_.param("container_3_param_namespace", container_3_param_namespace_, std::string("/aricc_2d_detection/container_3_detect_RotatedRectFinder/"));
     pnh_.param("param_name", param_name_, std::string("z"));

     // Modular kBaseMoveLeft & kBaseMoveRight
     pnh_.param<double>("basePoseLeftY", basePoseLeftY_, 0.18);
     pnh_.param<double>("basePoseRightY", basePoseRightY_, -0.20);

     // Modular kBaseRecoverLeft & kBaseRecoverRight
     pnh_.param<double>("basePoseRecoverLeftY", basePoseRecoverLeftY_, 0.14);
     pnh_.param<double>("basePoseRecoverRightY", basePoseRecoverRightY_, -0.12);

     // Modular lower and upper limit ROS x-coordinate: realsense empty space detection
     pnh_.param<double>("lowlimitx", lowlimitx_, 0.01); //ignore value here, changed in launch file
     pnh_.param<double>("highlimitx", highlimitx_, 0.20);

     pnh_.param<double>("preunload_timestate", preunload_timestate_, 0.20);

     pnh_.param<double>("arm_roll_angle", arm_roll_angle_, 0.0);

     pnh_.param<double>("container_offset", container_offset_, 0.085);

     pnh_.param<bool>("en_empty_space", en_empty_space_, false);

     pnh_.param<double>("limit_low_y_h10", limit_low_y_h10, -100.0);
     pnh_.param<double>("limit_high_y_h10", limit_high_y_h10, 100.0);
     pnh_.param<double>("limit_low_y_h0", limit_low_y_h0, -100.0);
     pnh_.param<double>("limit_high_y_h0", limit_high_y_h0, 100.0);
     pnh_.param<double>("limit_low_y_h05", limit_low_y_h05, -100.0);
     pnh_.param<double>("limit_high_y_h05", limit_high_y_h05, 100.0);
     pnh_.param<double>("limit_low_y_h15", limit_low_y_h15, -100.0);
     pnh_.param<double>("limit_high_y_h15", limit_high_y_h15, 100.0);

     pnh_.param<double>("normal", normal, 1.0);
     pnh_.param<double>("reduced", reduced, 0.5);
     pnh_.param<double>("stop", stop, 0.0);

     
    //  gms_ = MoveArmPtr(new MoveArm(pnh_));
     gns_ = MoveBaseLocalPtr(new MoveBaseLocal());
    //  depth_ = PerceiveDepthPtr(new PerceiveDepth());

     pub_event_out_ = nh_.advertise<std_msgs::String>("re_empty_space_detection/event_in", 1);
     state_publisher_ = nh_.advertise<std_msgs::String>("place_object/state",1);
     LED_pub_ = nh_.advertise<std_msgs::String>("re_pick_led", 1);

     task_.now = kArmLookTable;

     action_.start();
     ROS_INFO(ANSI_COLOR_GREEN "Starting %s..." ANSI_COLOR_RESET, action_name_.c_str());

     return true;
   }
  
  bool looktablepose()
{   
    ROS_INFO("MOVING IT");
    move_group.setPlanningTime(10);
    move_group.setPoseReferenceFrame("base_link1");
    move_group.setNamedTarget("new_look_table_pose");
    move_group.move();
    ROS_INFO("i have finish movinig");
    return true ;
}

bool MoveIt()
{   
    // Log information that the robot is moving to the transformed pose
    ROS_INFO("Moving To Transformed Pose");

    //Increase speed and Accuracy of the arm
    move_group.setGoalJointTolerance(0.001);
    move_group.setMaxAccelerationScalingFactor(1.0);
    move_group.setMaxVelocityScalingFactor(1.0);

    // Update the target position based on offsets
    move_target.position.x += offset_x_;
    move_target.position.y += offset_y_;
    move_target.position.z = move_z_ + 0.10;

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
    move_target.position.z = move_z_ + 0.015;

    // Set the pose target to the updated target position
    move_group.setPoseTarget(move_target);

        move_group.move();



    // Move the robot to the original move_z_
  

    // Log information that the robot has finished moving to the transformed pose
    ROS_INFO("Finished Moving to Transformed Pose");

    // Return true to indicate successful execution
    return true;
}

bool MoveItLeave()
{   
    // Log information that the robot is moving to the transformed pose
    ROS_INFO("Moving To Transformed Pose");

    //Increase speed and Accuracy of the arm
    move_group.setGoalJointTolerance(0.001);
    move_group.setMaxAccelerationScalingFactor(1.0);
    move_group.setMaxVelocityScalingFactor(1.0);

    // Update the target position based on offsets
    move_target.position.x += offset_x_;
    move_target.position.y += offset_y_;
    move_target.position.z = move_z_ + 0.15;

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

    // // Reset the target position to the original move_z_
    // move_target.position.z = move_z_ + 0.03;

    // // Set the pose target to the updated target position
    // move_group.setPoseTarget(move_target);

    //     move_group.move();



    // Move the robot to the original move_z_
  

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
    ROS_INFO_STREAM("Best Container Name: " << best_containers_[0].name);

    // Declare a variable for the transformed pose
    geometry_msgs::TransformStamped transformStamped1;

    try {
        // Attempt to lookup the transform from "best_objects_[0].name" to "base_link1"
        transformStamped1 = buffer_.lookupTransform("base_link1", best_containers_[0].name, ros::Time(0));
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

    my_plan_sucess = true;

    // Return true to indicate successful execution
    return true; 
}

 StateEnum transformationES()
{   
    // Log information that the pose is being transformed to base_link
    ROS_INFO("Transforming pose for empty space");

    if(empty_space_msgs_.size()==0){
      ROS_WARN("No Empty Space Detected");
      return ABORTED;
    }

    // Log information about the name of the best object
    // ROS_INFO_STREAM("Best Container Name: " << best_containers_[0].name);

    // Declare a variable for the transformed pose
    geometry_msgs::TransformStamped transformStamped1;

    try {
        // Attempt to lookup the transform from "best_objects_[0].name" to "base_link1"
        transformStamped1 = buffer_.lookupTransform("base_link1", "Table", ros::Time(0));
    } 
    catch (tf2::TransformException &ex) {
        // Log an error message if the transform lookup fails
        ROS_ERROR("Failed to lookup transform: %s", ex.what());
        return ABORTED;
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

    my_plan_sucess = true;

    // Return true to indicate successful execution
    return SUCCEEDED; 
}

// StateEnum transformationEmptySpace()
// {
//     ROS_INFO("Finding empty space...");

//     geometry_msgs::TransformStamped transformStamped1;
//     tf::Transformer transformer_es;
//     tf::StampedTransform transform_es;

//     std::string target_frame_es = "base_link1";
//     std::string source_frame_es = "Table";

//     // Get the current time
//     ros::Time initialize_time = ros::Time::now();

//     int i = 0;
    

//     try {
//         while (true) {
//             if (buffer_.canTransform(target_frame_es, source_frame_es, ros::Time(0), ros::Duration(5.0))) {
//                 transformStamped1 = buffer_.lookupTransform(target_frame_es, source_frame_es, ros::Time(0), ros::Duration(5.0));

//                 if (transformStamped1.transform.translation.x < 0.40 && transformStamped1.transform.translation.x > 0.30) {
//                     // Update the move_target pose based on the transformed values
//                     move_target.position.x = transformStamped1.transform.translation.x;
//                     move_target.position.y = transformStamped1.transform.translation.y;
//                     move_target.position.z = transformStamped1.transform.translation.z;
//                     move_target.orientation.x = transformStamped1.transform.rotation.x;
//                     move_target.orientation.y = transformStamped1.transform.rotation.y;
//                     move_target.orientation.z = transformStamped1.transform.rotation.z;
//                     move_target.orientation.w = transformStamped1.transform.rotation.w;

//                     plan_target = move_target;

//                     // Log information about the transformed pose
//                     ROS_INFO_STREAM("Transformed Pose: " << move_target);

//                     // Increase speed and accuracy of the arm
//                     move_group.setGoalJointTolerance(0.001);
//                     move_group.setMaxAccelerationScalingFactor(1.0);
//                     move_group.setMaxVelocityScalingFactor(1.0);

//                     // Update the target position based on offsets
//                     plan_target.position.x += offset_x_;
//                     plan_target.position.y += offset_y_;
//                     plan_target.position.z = move_z_ + 0.15;

//                     // Set the planning time for the move group to seconds
//                     move_group.setPlanningTime(3);

//                     // Set the pose reference frame to "base_link1"
//                     move_group.setPoseReferenceFrame("base_link1");

//                     // Log information about the target pose
//                     ROS_INFO_STREAM("Target Pose: " << plan_target);

//                     // Set the pose target to the modified target position
//                     move_group.setPoseTarget(plan_target);

//                     // Plan to the target pose
//                     my_plan_sucess = (move_group.plan(my_plan) == moveit::planning_interface::MoveItErrorCode::SUCCESS);

//                     // Check if planning was successful
//                     if (my_plan_sucess) {
//                         ROS_INFO("Plan found to target position.");
//                         empty_space_msgs_.clear();
//                         break;
//                     } else {
//                         ROS_WARN("No plan found to target position. Retrying...");
//                     }
//                 }
//             } else {
//               i++;
//               ROS_INFO_STREAM("i:" << i);
//             }

//             if (!my_plan_sucess && i == 3) {
//                 ROS_INFO_STREAM("i" << i);
//                 ROS_INFO_STREAM("my_plan_sucess " << my_plan_sucess);
//                 ROS_WARN("Plan failed, we'll try again next time");
//                 empty_space_msgs_.clear();
//                 return ABORTED;
//             }
//         }
//     } catch (tf2::TransformException &ex) {
//         // Log an error message if the transform lookup fails
//         ROS_ERROR("Failed to lookup transform: %s", ex.what());
//         my_plan_sucess = false;
//         return ABORTED;
//     }

//     // Return true to indicate successful execution
//     return SUCCEEDED;
// }

   void initSubscribe()
   {
     sub_object_ = nh_.subscribe("object", 1, &PlaceObject::objectCB, this);
     sub_empty_space_ = nh_.subscribe("empty_space", 1, &PlaceObject::emptySpaceCB, this);
     sub_es_status_ = nh_.subscribe("event_out", 1, &PlaceObject::esStatusCB, this);
     sub_beam_ = nh_.subscribe("laser", 1 ,&PlaceObject::beamCB, this);
     sub_dlc_ = nh_.subscribe("deep_learning_controller/broadcast", 1, &PlaceObject::stateCB, this);
   }

   void unsubscribe()
   {
     sub_object_.shutdown();
     sub_empty_space_.shutdown();
     sub_es_status_.shutdown();
     sub_beam_.shutdown();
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

    // Get the current time
    ros::Time now = ros::Time::now();

    // Calculate the time difference between the current time and the message timestamp
    double time_diff = (now - msg->header.stamp).toSec();
    
    // Check if the time difference is within a threshold
    if (fabs(time_diff) < 5)
    {
        // Iterate through each object in the received message
        for (const auto& last_object_ : msg->objects) {

            // Populate the transformStamped message
            transformStamped.header.stamp = ros::Time::now();
            transformStamped.header.frame_id = "camera_color_optical_frame"; 
            transformStamped.child_frame_id = last_object_.name; 
            transformStamped.transform.translation.x = -last_object_.position.y; 
            transformStamped.transform.translation.y = -last_object_.position.x; 
            transformStamped.transform.translation.z = last_object_.position.z ;

            // Set the quaternion based on object orientation
            tf2::Quaternion q;
            q.setRPY(1.57, -1.57, 0 );
            // q.setRPY(3.14, -1.57, -last_object_.orientation.z );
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

   void emptySpaceCB(const aricc_vision_msgs::ObjectArray::ConstPtr &msg)
   {
     boost::mutex::scoped_lock lock(mutex_);

    // Declare variables for transform and transform broadcaster
    geometry_msgs::TransformStamped transformStamped;
    static tf2_ros::TransformBroadcaster tf_broadcaster;

    // Get the current time
    ros::Time now = ros::Time::now();

    // Calculate the time difference between the current time and the message timestamp
    double time_diff = (now - msg->header.stamp).toSec();
    
    // Check if the time difference is within a threshold
    if (fabs(time_diff) < 2) //10
    {
        // Iterate through each empty space in the received message
        for (const auto& last_object_ : msg->objects) {

            // Populate the transformStamped message
            transformStamped.header.stamp = ros::Time::now();
            transformStamped.header.frame_id = "camera_depth_optical_frame"; 
            transformStamped.child_frame_id = last_object_.name; 
            transformStamped.transform.translation.x = -last_object_.position.y; 
            transformStamped.transform.translation.y = -last_object_.position.x; 
            transformStamped.transform.translation.z = last_object_.position.z ;
 
            // Set the quaternion based on object orientation
            tf2::Quaternion q;
            q.setRPY(0, -1.57, -last_object_.orientation.z );
            // q.setRPY(1.57, -1.57, 0 );
            transformStamped.transform.rotation.x = q.x();
            transformStamped.transform.rotation.y = q.y();
            transformStamped.transform.rotation.z = q.z();
            transformStamped.transform.rotation.w = q.w();

            empty_space_msgs_.push_back(*msg);

            // Broadcast the transform
            tf_broadcaster.sendTransform(transformStamped);
            // ROS_INFO_STREAM("tf: " << transformStamped);
            ros::Duration(2.0).sleep();
        }
    }
  }

   void esStatusCB(const std_msgs::String::ConstPtr &msg)
   {
     boost::mutex::scoped_lock lock(mutex_);
     es_status_ = msg->data;
   }

   void beamCB(const aricc_laser_pipeline::BeamDistArray::ConstPtr &msg)
   {
     boost::mutex::scoped_lock(beam_mutex_);
     beam_msg_ = *msg;
   }

  

   StateEnum findEmptySpaces(std::vector<std::pair<std::string, std::string>> items,
                               std::vector<std::pair<std::string, std::string>> &best_items,
                               std::vector<aricc_vision_msgs::Object> &best_containers)
   {
     if (es_status_.empty()){
       return ACTIVE;}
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
         // if (fabs(itt->position.y) >= 0.10 ||fabs(itt->position.x < 0.02) || itt->position.x > 0.12)
         if(fabs(itt->position.x < lowlimitx_) || itt->position.x > highlimitx_) 
         {
           ROS_INFO("Detected empty space out of limits!");
           continue;
         }
         empty_spaces.push_back(*itt);
       }
     }

     int objects_size = empty_spaces.size();
     if (objects_size == 0)
     {
       ROS_WARN("%s: Cannot receive object. size: %d/%lu", action_name_.c_str(), objects_size, empty_space_msgs_.size());
       return ABORTED;
     }


    // this is to differentiate the table and container, since we no longer using the container detection thus, can skip this loop
     std::vector<aricc_vision_msgs::Object> cd_objects;
     cd_objects.clear();

     for (std::vector<aricc_vision_msgs::Object>::iterator it = empty_spaces.begin(); it != empty_spaces.end(); ++it)
     {
       for (std::vector<std::pair<std::string, std::string>>::iterator itt = items.begin(); itt != items.end(); ++itt)
       {
         if (it->name == itt->second)
         {
           cd_objects.push_back(*it);
           break;
         }
       }
     }

     if (cd_objects.size() == 0)
       return ACTIVE;

     // Sort objects by position y from left to right
     std::sort(cd_objects.begin(), cd_objects.end(), re_arm_utils::objectSort);

     best_containers.clear();
     best_items.clear();
     for (std::vector<std::pair<std::string, std::string>>::iterator it = items.begin(); it != items.end(); ++it)
     {
       for (std::vector<aricc_vision_msgs::Object>::iterator itt = cd_objects.begin(); itt != cd_objects.end(); ++itt)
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
    //  empty_space_msgs_.clear();
     es_status_.clear();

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

   StateEnum findItemAndContainer(std::vector<std::pair<std::string, std::string>> items,
                                    std::vector<std::pair<std::string, std::string>> &best_items,
                                    std::vector<aricc_vision_msgs::Object> &best_containers)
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

     if (depth_table_height_ == 0.15){
      limit_low_y = limit_low_y_h15;
      limit_high_y = limit_high_y_h15;
     } 
     else if (depth_table_height_ == 0.05) {
      limit_low_y = limit_low_y_h05;
      limit_high_y = limit_high_y_h05;
     }
    else if (depth_table_height_ == 0.0) {
      limit_low_y = limit_low_y_h0;
      limit_high_y = limit_high_y_h0;
     }
     else {
      limit_low_y = limit_low_y_h10;
      limit_high_y = limit_high_y_h10;
     }
     for (std::vector<aricc_vision_msgs::ObjectArray>::reverse_iterator rit = object_msgs_.rbegin(); rit != object_msgs_.rend(); ++rit)
     {
       double time_diff = (now - rit->header.stamp).toSec();
       if (time_diff > 0.5)
         continue;
       for (std::vector<aricc_vision_msgs::Object>::iterator itt = rit->objects.begin(); itt != rit->objects.end(); ++itt)
       {
         if (itt->position.y >= limit_high_y || itt->position.y <= limit_low_y){//|| itt->position.x < -0.05)
           ROS_INFO("Filtered_container: %s:[%.3lf, %.3lf, %.3lf]",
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

     std::vector<aricc_vision_msgs::Object> cd_objects;
     cd_objects.clear();
     for (std::vector<aricc_vision_msgs::Object>::iterator it = detected_objects.begin(); it != detected_objects.end(); ++it)
     {
       for (std::vector<std::pair<std::string, std::string>>::iterator itt = items.begin(); itt != items.end(); ++itt)
       {
         if (it->name == itt->second)
         {
           cd_objects.push_back(*it);
           break;
         }
       }
     }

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
     for (std::vector<std::pair<std::string, std::string>>::iterator it = items.begin(); it != items.end(); ++it)
     {
       for (std::vector<aricc_vision_msgs::Object>::iterator itt = temp_containers.begin(); itt != temp_containers.end(); ++itt)
       {
         if (it->second == itt->name)
         {
           best_containers.push_back(*itt);
           best_items.push_back(*it);
         }
       }
     }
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
   void get_remove_tray_iterator_iterator(){
        // auto& remove_tray_iterator_ = task_.place_items.begin();
        remove_tray_iterator_ = task_.place_items.begin();
         std::advance(remove_tray_iterator_, remove_tray_iterator); // it now points to the fourth element
         return;
   }
   StateEnum taskStep()
   {

      Gripper gripper(nh_); 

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
       looktablepose();
       gripper.open();
       ros::Duration(1).sleep();
       task_.now = kCheckPlacement;
       break;

      case kGetTableHeight:
          task_.now = kCheckPlacement;

      case kCheckPlacement:
        if (task_.place_items[0].second == "Table")
        {
          if (en_empty_space_) {
            speaker_.say("detecting_empty_space", {});
	          task_.now = kTriggerEmptySpace;
          }
         else {
           my_plan_sucess = false;
           task_.now = kGripperReady;
         } 
        }
        else if (task_.place_items[0].second == "empty") 
        {
          task_.place_items.erase(task_.place_items.begin());
          best_slot_ ++ ;
          if (task_.place_items.size() == 0)
            task_.now = kFinishTask;
          else
            task_.now = kGetTableHeight;
        }
        else
        {
          task_.now = kFindContainer;
        }
        // task_.now = kFindTable;
        break;

      case kTriggerEmptySpace:
        event_out.data = "trigger";
        pub_event_out_.publish(event_out);
        task_.now = kFindTable;
        ros::Duration(2).sleep();
        break;

      case kFindTable:
        led_msg.data="findobject";
        LED_pub_.publish(led_msg);
        // if (find_table_count > 3)
        //   {
        //     task_.now = kGripperReady;
        //   }
         if (find_table_count >= 1)
          {
            task_.now = kGripperReady;
          }
        // state = findEmptySpaces(task_.place_items, best_items_, best_containers_);
        ros::Duration(2).sleep();
        state = transformationES();
        ROS_INFO_STREAM(state);
        // ros::Duration(1).sleep();
        if (state == SUCCEEDED){
          task_.now = kArmWaypoint1;
        }
        // if (state == ABORTED){
        //   find_table_count += 1;
        //   if (find_table_count >= 1)
        //   {
        //     task_.now = kGripperReady;
        //   }
        // }
       
        if (state == ABORTED){
          find_table_count += 1;
          if (find_table_count == 1)
          {
            task_.now = kBaseMoveLeft;
          }
          else if (find_table_count == 2)
          {
            task_.now = kBaseMoveRight;
          } 
          else if (find_table_count == 3)
          {
            // if(ws!="WS04")
              task_.now = kBaseRecoverLeft;
            //  else
            // task_.now = kFinishTask;
          }
        }
       
        break;

// If first if statement causes problems, remove it. 
      case kFindContainer:
        led_msg.data="findobject";
        LED_pub_.publish(led_msg);
        ros::Duration(0.125).sleep();
        if (find_container_aborted > 3)
          {
            task_.now = kGripperReady;
          }
        state = findItemAndContainer(task_.place_items, best_items_, best_containers_);
        if (state == SUCCEEDED)
        {
          led_msg.data="picking";
          LED_pub_.publish(led_msg);
          transformation();
          task_.now = kArmWaypoint1;
          // if (re_arm_utils::isBaseMoveEnoughLeft(beam_msg_, ros::Time::now()) || re_arm_utils::isBaseMoveEnoughRight(beam_msg_, ros::Time::now()))
          //   task_.now = kStopBaseContainer;
          // else
          //   task_.now = kBaseAlignContainer;
        }
        if (state == ABORTED){
          ROS_WARN("find_container_aborted count: %d", find_container_aborted);
          find_container_aborted += 1;
          if (find_container_aborted == 1)
          {
            task_.now = kBaseMoveLeft;
          }
          else if (find_container_aborted == 2)
          {
            task_.now = kBaseMoveRight;
          }
          else if (find_container_aborted == 3)
          {
            // if(ws!="WS04")
              task_.now = kBaseRecoverLeft;
            //  else
            // task_.now = kFinishTask;
          }
        }
        break;

      // case kBaseAlignContainer:
      //   basePose.y = best_containers_[0].position.y + offset_y_;
      //   basePose.theta = 0.0;
      //   state = gns_->moveBaseLocal(basePose);
      //   if (basePose.y > 0 && re_arm_utils::isBaseMoveEnoughLeft(beam_msg_, ros::Time::now()))
      //     task_.now = kStopBaseContainer;
      //   else if (basePose.y < 0 && re_arm_utils::isBaseMoveEnoughRight(beam_msg_, ros::Time::now()))
      //     task_.now = kStopBaseContainer;
      //   else if (state == SUCCEEDED)
      //   {
      //     ros::Duration(1.0).sleep();
      //     task_.now = kStopBaseContainer;
      //   }
      //   break;

     case kBaseCheckState:
       ROS_INFO("Number of move right is %d , basePosition_y is %d", numofmoveright, basePosition_y); //added
       if (numofmoveright == 3 || stop > 0)
         task_.now = kFinishTask;
       else
         task_.now = kBaseMoveRight;
       task_.now = kBaseMoveRight;
       break;

     case kBaseMoveRight:
       basePose.x = 0.0;
       basePose.y = (basePoseRightY_*rightscalingfactor)-basePosition_y;
       basePose.theta = 0.0;
       state = gns_->moveBaseLocal(basePose);
      if (state == SUCCEEDED)
       {
         basePosition_y += basePose.y; //added
         numofmoveright += 1;
         ros::Duration(1.0).sleep();
         task_.now = kStopBase;
       }
       break;

     case kBaseMoveLeft:
      ws = ros::param::param<std::string>("manipulation_ws", "WS00");
        if(ws=="WS14"){
          leftscalingfactor = stop;
          rightscalingfactor = stop;
         }else if(ws=="WS6"){
          leftscalingfactor = stop;
          rightscalingfactor = normal;
         }else if(ws==""){
          leftscalingfactor = normal;
          rightscalingfactor = reduced;
         }else if(ws==""){
          leftscalingfactor = 0.5;
          rightscalingfactor = 1.2;
         }else if(ws==""){
          leftscalingfactor = stop;
          rightscalingfactor = 2;
         }else if(ws==""){
          leftscalingfactor = normal;
          rightscalingfactor = stop;
         }else{
          leftscalingfactor = normal;
          rightscalingfactor = normal;
         }
       basePose.x = 0.0;
       basePose.y = (basePoseLeftY_*leftscalingfactor);
       basePose.theta = 0.0;
       state = gns_->moveBaseLocal(basePose);
       if (state == SUCCEEDED)
       {
         basePosition_y += basePose.y; //added
         numofmoveleft += 1;
         ROS_INFO("Move Left");
         ros::Duration(1.0).sleep();
         task_.now = kStopBase;
       }
       break;

    //  Changed by Kovan on 7 June 2023 for center POS before leaving WS 
     case kBaseRecoverLeft:
       basePose.x = 0.0;
       basePose.y = (basePoseRecoverLeftY_*rightscalingfactor);
       basePose.theta = 0.0;
       state = gns_->moveBaseLocal(basePose);
       if (state == SUCCEEDED)
       {
         basePosition_y += basePose.y;
         task_.now = kStopBaseBeforeFinish;
       }
       break;
    
    //  Changed by Kovan on 7 June 2023 for center POS before leaving WS 
     case kBaseRecoverRight:
       basePose.x = 0.0;
       basePose.y = (basePoseRecoverRightY_*leftscalingfactor);
       basePose.theta = 0.0;
       state = gns_->moveBaseLocal(basePose);
       if (state == SUCCEEDED)
       {if (state == SUCCEEDED)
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
         ros::Duration(1.0).sleep();
         task_.now = kCheckPlacement;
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
          if(task_.place_items.size()!=0)
          task_.now = kGripperReady;
          else
          task_.now = kFinishTask;
         }
         if (state == ABORTED)
          return ABORTED;
         break;

    //  case kStopBaseContainer:
    //   basePose.x = 0.0;
    //   basePose.y = 0.0;
    //   basePose.theta = 0.0;
    //   state = gns_->moveBaseLocal(basePose);
    //   if (state == SUCCEEDED)
    //   {
    //     task_.now = kArmWaypoint1;
    //   }

     case kArmWaypoint1:
       move_group.setPoseReferenceFrame("base_link1");
       move_group.setNamedTarget("approach_tray");
       move_group.move();
      
     
         task_.now = kGripperReady;
       break;

     case kGripperReady:
        speaker_.say("placing", {task_.place_items[0].first});

         gripper.open();
         move_group.setPoseReferenceFrame("base_link1");
         move_group.setNamedTarget("approach_tray");
         move_group.move();
        // best_slot_ = re_arm_utils::getTraySlot(tray_state_, task_.place_items[0].first);
///////////////////////////////////////////////////////////////////////
         if (task_.place_items[0].second == "Table"){
            ROS_INFO("Placing Table");
            remove_tray_iterator=0;
            best_slot_ = re_arm_utils::getTraySlot(tray_state_, task_.place_items[0].first);
         } 
         else {
          remove_tray_iterator=-1;
          bool best_slot_success;
//  ROS_INFO_STREAM("f maghe");

          for (auto& current_tasks_ : task_.place_items)
          {
//  ROS_INFO_STREAM("f maghes");

            remove_tray_iterator++;
            if (best_items_.size()!= 0 && best_items_[0].first == current_tasks_.first)
            {
                  // ROS_INFO_STREAM("f maghesh");
              best_slot_ = re_arm_utils::getTraySlot(tray_state_, current_tasks_.first);
              best_slot_success = true;
              break;

            } else{
              best_slot_success = false;
            }
          }
          if (!best_slot_success) {
// ROS_INFO_STREAM("f mahesh");
            remove_tray_iterator=0;
            best_slot_ = re_arm_utils::getTraySlot(tray_state_, task_.place_items[0].first);
          }
         }
////////////////////////////////////////////////////////

         ROS_INFO_STREAM(best_slot_);


         task_.now = kArmWaypoint2;
    
       break;

     case kArmWaypoint2:
       if (best_slot_ == 0){

        move_group.setPoseReferenceFrame("base_link1");
        move_group.setNamedTarget("approach_tray_one");
        move_group.move();
        task_.now = kArmGoTray;

       }
       if (best_slot_ == 1){

        move_group.setPoseReferenceFrame("base_link1");
        move_group.setNamedTarget("approach_tray_two");
        move_group.move();
        task_.now = kArmGoTray;
       }
       if (best_slot_ == 2){

        move_group.setPoseReferenceFrame("base_link1");
        move_group.setNamedTarget("approach_tray_three");
        move_group.move();
        task_.now = kArmGoTray;
       }
       break;


     case kArmGoTray:
       if (best_slot_ == 0)
       {
       
        move_group.setPoseReferenceFrame("base_link1");
        move_group.setNamedTarget("tray_one");
        move_group.move(); 
        gripper.closeHalf();
        move_group.setNamedTarget("approach_tray_one");
        move_group.move();

        task_.now = kGripperLoad;
        

       }      
       if (best_slot_ == 1)
       {
        move_group.setPoseReferenceFrame("base_link1");
        move_group.setNamedTarget("tray_two");
        move_group.move();
        gripper.closeHalf();
        move_group.setNamedTarget("approach_tray_two");
        move_group.move();
        task_.now = kGripperLoad;

        }
       if (best_slot_ == 2)
       {
        move_group.setPoseReferenceFrame("base_link1");
        move_group.setNamedTarget("tray_three");
        move_group.move();
        gripper.closeHalf();
        move_group.setNamedTarget("approach_tray_three");
        move_group.move();
        task_.now = kGripperLoad;
        }      
       break;

     case kGripperLoad:
      //  gripper.closeHalf();
       move_group.setPoseReferenceFrame("base_link1");
       move_group.setNamedTarget("approach_tray");
       move_group.move();
       move_group.setNamedTarget("b4_approach_tray");
       move_group.move();
       

       if(my_plan_sucess){   //my_plan_success created by Yan En & Mahesh (if any problem call 911)
        led_msg.data="dynamic_placing";
        LED_pub_.publish(led_msg);
        task_.now = kArmToUnload2;
       }
       else{
        led_msg.data="static_placing";
        LED_pub_.publish(led_msg);
        task_.now = kArmToUnload1;
       }
       break;

     case kArmToUnload1:
        ROS_WARN("Static placing");
       if (best_slot_ == 0){ 
          if(depth_table_height_ == 0){
            move_group.setPoseReferenceFrame("base_link1");
            move_group.setNamedTarget("place_one_0");
            move_group.move();
            gripper.release();

            task_.now = kArmAfterUnload;
          }

          if(depth_table_height_ == 0.05){
            move_group.setPoseReferenceFrame("base_link1");
            move_group.setNamedTarget("place_one_5");
            move_group.move();
            gripper.release();

            task_.now = kArmAfterUnload;
          }

         if(depth_table_height_ == 0.1){
            move_group.setPoseReferenceFrame("base_link1");
            move_group.setNamedTarget("place_one_10");
            move_group.move();
            gripper.release();

            task_.now = kArmAfterUnload;
          }

          if(depth_table_height_ == 0.15){
            move_group.setPoseReferenceFrame("base_link1");
            move_group.setNamedTarget("place_one_15");
            move_group.move();
            gripper.release();

            task_.now = kArmAfterUnload;
          }
       }

       if (best_slot_ == 1){ 
          if(depth_table_height_ == 0){
            move_group.setPoseReferenceFrame("base_link1");
            move_group.setNamedTarget("place_two_0");
            move_group.move();
            gripper.release();

            task_.now = kArmAfterUnload;
          }

          if(depth_table_height_ == 0.05){
            move_group.setPoseReferenceFrame("base_link1");
            move_group.setNamedTarget("place_two_5");
            move_group.move();
            gripper.release();

            task_.now = kArmAfterUnload;
          }

         if(depth_table_height_ == 0.1){
            move_group.setPoseReferenceFrame("base_link1");
            move_group.setNamedTarget("place_two_10");
            move_group.move();
            gripper.release();

            task_.now = kArmAfterUnload;
          }

          if(depth_table_height_ == 0.15){
            move_group.setPoseReferenceFrame("base_link1");
            move_group.setNamedTarget("place_two_15");
            move_group.move();
            gripper.release();

            task_.now = kArmAfterUnload;
          }
       }

       if (best_slot_ == 2){ 
          if(depth_table_height_ == 0){
            move_group.setPoseReferenceFrame("base_link1");
            move_group.setNamedTarget("place_three_0");
            move_group.move();
            gripper.release();

            task_.now = kArmAfterUnload;
          }

          if(depth_table_height_ == 0.05){
            move_group.setPoseReferenceFrame("base_link1");
            move_group.setNamedTarget("place_three_5");
            move_group.move();
            gripper.release();

            task_.now = kArmAfterUnload;
          }

         if(depth_table_height_ == 0.1){
            move_group.setPoseReferenceFrame("base_link1");
            move_group.setNamedTarget("place_three_10");
            move_group.move();
            gripper.release();

            task_.now = kArmAfterUnload;
          }

          if(depth_table_height_ == 0.15){
            move_group.setPoseReferenceFrame("base_link1");
            move_group.setNamedTarget("place_three_15");
            move_group.move();
            gripper.release();

            task_.now = kArmAfterUnload;
          }
       }
    
       
      break;

     case kArmToUnload2:
     ROS_INFO_STREAM("Executing plan");
        MoveIt();
        
        gripper.release();

        MoveItLeave();
  
        // move_target.position.z = move_z_ + 0.15;
    
        // move_group.setPoseTarget(move_target);
    
        // Move the robot to the original move_z_
        // move_group.move();
        best_containers_.clear();
        my_plan_sucess = false;
        task_.now = kArmAfterUnload;
        // task_.now = kFinishTask; //change here
        // }
      //  if (best_slot_ == 1)
      //   {
      //     MoveIt();
      //     task_.now = kArmAfterUnload;
      //   }
      //  if (best_slot_ == 2)
      //  {
      //      MoveIt();
      //     task_.now = kArmAfterUnload;
      //   }
      break; 


   

     case kArmAfterUnload:
  //////////////////////////////////////////////////
    
         tray_state_[best_slot_] = "empty";
         get_remove_tray_iterator_iterator();
          ROS_INFO_STREAM("Key: " << remove_tray_iterator_->first.c_str() 
                    << ", Value: " << remove_tray_iterator_->second.c_str());
         task_.place_items.erase(remove_tray_iterator_);
        //  ROS_INFO_STREAM(task_.place_items->first.c_str());
         best_slot_ ++ ;

    // ////////////////////////////////////////////////////
        // task_.place_items.erase(task_.place_items.begin());


        // ROS_INFO("test pls");
         if (task_.place_items.size() == 0){
           move_group.setNamedTarget("new_look_table_pose");
           move_group.move();
           if (find_table_count == 1 || find_container_aborted == 1)
          {
            task_.now = kBaseRecoverRight;
          }
          else if (find_table_count == 2 || find_container_aborted == 2)
          {
            // if(ws!="WS04")
              task_.now = kBaseRecoverLeft;
            //  else
            // task_.now = kFinishTask;
          } 
          else
            task_.now = kFinishTask;
         }
         else
            task_.now =kArmLookTable;

        //  if(best_containers_.empty())
        //    task_.now = kGripperReady;
        //    else
       break;

    //  case kUpdateBestList:
    //    if (best_containers_.size() != 0 && best_items_.size() != 0)
    //    {
    //      best_containers_.erase(best_containers_.begin());
    //      best_items_.erase(best_items_.begin());
    //    }

    //    ROS_INFO("Have %lu best containers", best_containers_.size());
    //    if (best_containers_.size() == 0 && best_items_.size() == 0)
    //      task_.now = kGripperOpenFully;
    //    else
    //    {
    //      if (best_containers_[0].name == "Table" || best_containers_.size() != 0)
    //        task_.now = kGripperReady;
    //      else
    //        task_.now = kGripperOpenFully;
    //    }
    //    break;

    //  case kGripperOpenFully:
    //   //  state = gms_->moveGripper("gripper_open_wide");
    //    if (state == SUCCEEDED)
    //    {
    //      if (task_.place_items.size() == 0){

    //       //  if (numofmoveright == 0 && basePosition_y == basePoseLeftY_){ //added
    //       //    task_.now = kBaseRecoverRight;
    //       //  }
    //       //  else if (numofmoveright == 1){
    //       //    task_.now = kBaseRecoverLeft; 
    //       //  }
    //       //  else 
    //          task_.now = kFinishTask; // DO NOT REMOVE (ori)
    //      }
    //      else
    //        task_.now = kArmLookTableAgain;
    //    }
    //    break;

    //  case kArmLookTableAgain:
    //   //  state = gms_->moveArmJoints("arm_trajectory_look_table");
    //    if (state == SUCCEEDED)
    //    {
    //      // task_.now = kCheckPlacement;
    //      if(numofmoveleft == 0 && basePosition_y == 0)
    //      {
    //         task_.now = kBaseMoveLeft;
    //      }
    //      else if (numofmoveleft == 1 && basePosition_y == basePoseLeftY_)
    //      {
    //         task_.now = kBaseMoveRight;
    //      }
    //      else
    //      {
    //         task_.now = kCheckPlacement;
    //      }
    //    }
    //    break;

     case kFinishTask:
       gripper.open();
       move_group.setNamedTarget("nav_pose");
       move_group.move();
       basePosition_y = 0; //added
       numofmoveright = 0;
       find_container_aborted = 0;
       find_table_count = 0;
       slot = 0 ;
      //  state = gms_->moveArmJoints("arm_trajectory_navigation");
      //  if (state == SUCCEEDED)

       speaker_.say("taskended", {});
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

   StateEnum isGoalValid(re_place_object::UnloadGoal goal)
   {
     ROS_INFO("%s: Accept goal", action_name_.c_str());

     if (isnan(goal.timeout) || isinf(goal.timeout))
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
     size_t container_size = goal.containers.size();
     size_t tray_size = goal.tray_state.size();

     if (item_size < 0 || item_size > 3)
     {
       ROS_ERROR("Item size is %lu, but it should be within [0,3]", item_size);
       return ABORTED;
     }
     if (container_size < 0 || container_size > 3)
     {
       ROS_ERROR("Container size is %lu, but it should be within [0,3]", item_size);
       return ABORTED;
     }
     if (tray_size < 0 || tray_size > 3)
     {
       ROS_ERROR("Tray size is %lu, but it should be within [0,3]", tray_size);
       return ABORTED;
     }
     if (item_size != container_size)
     {
       ROS_ERROR("Item size should be same as container size!");
       return ABORTED;
     }

     std::string str_goal = "Goal:";
     std::ostringstream strs;
     strs << goal.timeout;
     str_goal += strs.str();
     str_goal += " Items: [ ";
     for (size_t i = 0; i < item_size; ++i)
     {
       str_goal += goal.items[i];
       str_goal += " ";
     }
     str_goal += "], Container: [ ";
     for (size_t i = 0; i < container_size; ++i)
     {
       str_goal += goal.containers[i];
       str_goal += " ";
     }
     str_goal += "], Tray: [ ";
     for (size_t i = 0; i < tray_size; ++i)
     {
       str_goal += goal.tray_state[i];
       str_goal += " ";
     }
     str_goal += "]";
     ROS_INFO("%s", str_goal.c_str());

     timeout_ = goal.timeout;
     tray_state_ = goal.tray_state;
     if (tray_size == 0)
       return SUCCEEDED;
     if (item_size == 0)
       return SUCCEEDED;
     if (container_size == 0)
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

    //  if (re_arm_utils::changeTableHeightParam(container_1_param_namespace_, param_name_,
    //                                             object_detect_z_) == ABORTED)
    //    return ABORTED;
    //  if (re_arm_utils::changeTableHeightParam(container_2_param_namespace_, param_name_,
    //                                             object_detect_z_) == ABORTED)
      //  return ABORTED;
     // if (re_arm_utils::changeTableHeightParam(container_3_param_namespace_, param_name_,
     //                                            object_detect_z_) == ABORTED)
     //   return ABORTED;

     std::vector<std::string> temp_tray = goal.tray_state;
     std::vector<std::pair<std::string, std::string>> temp_items;
     temp_items.clear();

     for (unsigned int i = 0; i < goal.items.size(); ++i)
       temp_items.push_back(std::make_pair(goal.items.at(i), goal.containers.at(i))); // pair object and its location to be unloaded

     task_.place_items.clear();
     std::vector<std::pair<std::string, std::string>>::iterator it_item;
     std::vector<std::string>::iterator it_tray;
     it_item = temp_items.begin();

     for (; it_item != temp_items.end(); ++it_item)
     {
       it_tray = temp_tray.begin();
       for (; it_tray != temp_tray.end(); )
       {
         if (it_item->first == *it_tray)
         {
           task_.place_items.push_back(*it_item);
           it_tray = temp_tray.erase(it_tray);
           break;
         }
         ++it_tray;
       }
     }

     ROS_INFO("Final task items: ");
     re_arm_utils::printItemsAndTray(task_.place_items, tray_state_);
     if (task_.place_items.size() == 0)
       return SUCCEEDED;

     return ACTIVE;
   }

   void setAborted(re_place_object::UnloadResult result, std::string str = "")
   {
     ROS_ERROR("%s: Aborted, %s", action_name_.c_str(), str.c_str());
     result.tray_state = tray_state_;
     action_.setAborted(result);
     resetState();
   }

   void setSucceeded(re_place_object::UnloadResult result)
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
     ROS_WARN("%s: Preempted", action_name_.c_str());
     action_.setPreempted();
     resetState();
   }

   void executeCB(const re_place_object::UnloadGoalConstPtr &goal_msg)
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
  ros::init(argc, argv, "re_place_object_server");
      ros::NodeHandle nh;

  PlaceObject action(ros::this_node::getName());
      
      if (!action.initAction()) {
        ROS_ERROR("Failed to initialize PlaceObject action.");
      }
   
    ros::spin();
  return 0;
}
