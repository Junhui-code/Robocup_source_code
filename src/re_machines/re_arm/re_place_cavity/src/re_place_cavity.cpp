#include <re_place_cavity/UnloadAction.h>

#include <aricc_utils/geometry_utils.h>
#include <aricc_vision_msgs/Object.h>
#include <aricc_vision_msgs/ObjectArray.h>
 
#include <re_arm_utils/manipulation_tasks.h>
#include <re_arm_utils/re_arm_utils.h>
#include <re_states/combined_states.h>

#include <geometry_msgs/Vector3.h>
#include <geometry_msgs/Pose2D.h>

#include <tf2_ros/transform_broadcaster.h>
#include <geometry_msgs/TransformStamped.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <tf2_ros/transform_listener.h>

#include <gripper_controls/gripper.h>
#include <geometry_msgs/Vector3.h>
#include <geometry_msgs/Pose2D.h>
#include <std_msgs/String.h>

#include <pick_and_place_control/pick_and_place.h>

int numofmoveright = 0;
double basePosition_y = 0; //added
double alignoffset = 0;

class PlaceCavity
{
   private:
   // TF2 Buffer and Listener
    tf2_ros::Buffer buffer_;
    tf2_ros::TransformListener listener_;

    // Last object received
    aricc_vision_msgs::Object last_object_;

    // MoveIt Planning Group
    moveit::planning_interface::MoveGroupInterface move_group;

    // ROS String Message and String Stream
    std_msgs::String msg;
    std_msgs::String led_msg;
    std::stringstream ss;

    // ROS NodeHandles
    ros::NodeHandle nh_;
    ros::NodeHandle pnh_;

    ros::Publisher state_publisher_;
    ros::Publisher LED_pub_;
    ros::Subscriber sub_dlc_; //sub deep learning controller
    // Subscriber for Object
    ros::Subscriber sub_object_;

    // Mutex for Synchronization
    boost::mutex mutex_;

    // Object Arrays and Best Candidates
    std::vector<aricc_vision_msgs::ObjectArray> object_msgs_;
    std::vector<aricc_vision_msgs::Object> best_holes_;
    std::vector<std::string> best_items_;

    // Manipulation Task and MoveBaseLocal Pointer
    ManipulationTask task_;
    MoveBaseLocalPtr gns_;

    // Tray State and Counters
    std::vector<std::string> tray_state_;
    unsigned int cnt_find_object_;
    size_t best_slot_;

    // Action Server for Unload Action
    actionlib::SimpleActionServer<re_place_cavity::UnloadAction> action_;
    std::string action_name_;
    re_place_cavity::UnloadGoal goal_;
    re_place_cavity::UnloadResult result_;

    // Time-related Variables
    ros::Time time_now_, time_start_;

    // Rate and Timeout
    double rate_;
    double timeout_;

    // Parameters for Table and Depth
    // std::string table_param_namespace_;
    // std::string param_name_;

    // Inverse Kinematics Duration and Depth Table Height
    double ik_duration_;
    double depth_table_height_;

    // Offsets and Positions
    double offset_x_;
    double offset_y_;
    double offset_z_;
    double move_z_;
    double object_detect_z_;

    // List of Tables and Hole Finding Variables
    std::vector<Table> table_list_;
    int find_hole_aborted = 0;
    std::vector<std::string> sweep_;

    // Offsets for Transformations
    double X_offset_;
    double Y_offset_;
    double Z_offset_;

    // Delay for Finding
    double find_delay_;

    // Base Poses for Movement
    double basePoseLeftY_;
    double basePoseRightY_;
    double basePoseRecoverLeftY_;
    double basePoseRecoverRightY_;

    // Time state for Pre-unload
    double preunload_timestate_;

    // Move Target Pose
    geometry_msgs::Pose move_target;
    
    bool is_new_goal_;

    bool myplan = 1;
  


  public:
   PlaceCavity(std::string name) : nh_(""), pnh_("~"),
   is_new_goal_(true),
   cnt_find_object_(0),
   offset_x_(0), offset_y_(0), offset_z_(0), move_z_(0), object_detect_z_(0),
   action_(nh_, name, boost::bind(&PlaceCavity::executeCB, this, _1), false),
   action_name_(name),listener_(buffer_) , move_group("gluon_arm") 
   {}

   ~PlaceCavity(void) {}

 bool LookTablePose()
{   
    // Log information that the robot is moving to LookTablePose
    ROS_INFO("Moving to LookTablePose");

    // Set the planning time for the move group to 10 seconds
    move_group.setPlanningTime(10);

    // Set the pose reference frame to "base_link1"
    move_group.setPoseReferenceFrame("base_link1");

    // Set the named target pose to "look_table_pose1"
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
    move_target.position.x += offset_x_;
    move_target.position.y += offset_y_;
    move_target.position.z = move_z_ + 0.01;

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
    // move_target.position.z = move_z_;

    // // Set the pose target to the updated target position
    // move_group.setPoseTarget(move_target);

    // // Move the robot to the original move_z_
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
    ROS_INFO_STREAM("Best Object Name: " << best_holes_[0].name);

    // Declare a variable for the transformed pose
    geometry_msgs::TransformStamped transformStamped1;

    try {
        // Attempt to lookup the transform from "best_objects_[0].name" to "base_link1"
        transformStamped1 = buffer_.lookupTransform("base_link1", best_holes_[0].name, ros::Time(0));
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
    //  pnh_.param("table_param_namespace", table_param_namespace_, std::string("/aricc_dl_detection/dlRotatedRectFinder/"));
    //  pnh_.param("param_name", param_name_, std::string("z"));

     //Modular kBaseMoveLeft & kBaseMoveRight
     pnh_.param<double>("basePoseLeftY", basePoseLeftY_, 0.18);
     pnh_.param<double>("basePoseRightY", basePoseRightY_, -0.20);

     //Modular kBaseRecoverLeft & kBaseRecoverRight
     pnh_.param<double>("basePoseRecoverLeftY", basePoseRecoverLeftY_, 0.14);
     pnh_.param<double>("basePoseRecoverRightY", basePoseRecoverRightY_, -0.12);
     pnh_.param<double>("X_offset", X_offset_, 0);
     pnh_.param<double>("Y_offset", Y_offset_, 0);
     pnh_.param<double>("Z_offset", Z_offset_, 0);
     pnh_.param<double>("find_delay", find_delay_, 1.0);

     pnh_.param<double>("preunload_timestate", preunload_timestate_, 0.40);

     if (!loadSweep())
       return false;

     gns_ = MoveBaseLocalPtr(new MoveBaseLocal());

     state_publisher_ = nh_.advertise<std_msgs::String>("place_cavity/state",1);
     LED_pub_ = nh_.advertise<std_msgs::String>("re_pick_led", 1);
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
     sub_dlc_ = nh_.subscribe("deep_learning_controller/broadcast", 1, &PlaceCavity::stateCB, this);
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

  void stateCB(const std_msgs::String::ConstPtr &msg)
  {
    std_msgs::String output;
    output.data = task_.toString().c_str();
    state_publisher_.publish(output);
  }

   void objectCB(const aricc_vision_msgs::ObjectArray::ConstPtr &msg)
   {

    // Broadcasting logic outside the loop to create only one TransformBroadcaster
    geometry_msgs::TransformStamped transformStamped;
    static tf2_ros::TransformBroadcaster tf_broadcaster;

    boost::mutex::scoped_lock lock(mutex_);  // Assuming you have a mutex defined globally or as a member variable

    for (const auto& last_object_ : msg->objects) {
        // Broadcasting logic for each object
        // Create and broadcast a transform for the current object
        transformStamped.header.stamp = ros::Time::now();
        transformStamped.header.frame_id = "camera_color_optical_frame"; // Parent frame
        transformStamped.child_frame_id = last_object_.name; // Child frame
        transformStamped.transform.translation.x = -last_object_.position.y; // Object position x
        transformStamped.transform.translation.y = -last_object_.position.x; // Object position y
        transformStamped.transform.translation.z = last_object_.position.z;
        tf2::Quaternion q;
        q.setRPY(1.57, -1.57, -last_object_.orientation.z);
        transformStamped.transform.rotation.x = q.x(); // Rotation
        transformStamped.transform.rotation.y = q.y();
        transformStamped.transform.rotation.z = q.z();
        transformStamped.transform.rotation.w = q.w();
        object_msgs_.push_back(*msg);
        tf_broadcaster.sendTransform(transformStamped);
    }
   }


   StateEnum findHole(std::vector<std::string> items,
                        std::vector<std::string> &best_items,
                        std::vector<aricc_vision_msgs::Object> &best_holes)
   {
     boost::mutex::scoped_lock lock(mutex_);
     if (++cnt_find_object_ >= 3)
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
         if (fabs(itt->position.y) > 0.20)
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

     switch (task_.now)
     {
      case kArmLookTable:
    // Release the gripper before moving to the table pose
    gripper.open();

    // Move to the pose for looking at the table
    LookTablePose(); 

    // Set the next task to find a hole
    task_.now = kFindHole;

    // Add a delay for 1 second (adjust as needed)
    ros::Duration(1).sleep();
    break;



     case kFindHole:
     led_msg.data="findobject";
     LED_pub_.publish(led_msg);
    // Add a delay for 1 second (adjust as needed)
    ros::Duration(1.0).sleep();

    // Call the function to find a hole
    state = findHole(task_.items, best_items_, best_holes_);

    // Check the state of the hole-finding operation
    if (state == SUCCEEDED){
        led_msg.data="picking";
        LED_pub_.publish(led_msg);
        task_.now = kArmWaypoint1;
    }
    else if (state == ABORTED)
    {
        // Increment the find hole aborted count
        find_hole_aborted += 1;
        ROS_WARN("find_hole_aborted count: %d", find_hole_aborted);

        // Based on the aborted count, set the next task accordingly
        if (find_hole_aborted == 1)
            task_.now = kBaseMoveLeft;
        else if (find_hole_aborted == 2)
            task_.now = kBaseCheckState;
        else if (find_hole_aborted >= 3)
            task_.now = kBaseRecoverLeft;
    }
    break;


     case kBaseAlignHole:
       basePose.x = 0.0;
       basePose.y = best_holes_[0].position.y + offset_y_;
       basePose.theta = 0.0;

       alignoffset = basePose.y; //added to store offset value from alignment to object
       ROS_INFO("SPlackie's Base is Offset by: %d", alignoffset);

       state = gns_->moveBaseLocal(basePose);
       if (state == SUCCEEDED)
       {
         ros::Duration(1.0).sleep();
         task_.now = kFindHoleBeforeUnload;
       }
       break;

     case kBaseCheckState:
        ROS_WARN("Number of move right is %d , basePosition_y is %d", numofmoveright, basePosition_y);
        task_.now = kBaseMoveRight;
        break;

     case kBaseMoveRight:
       basePose.x = 0.0;
       basePose.y = basePoseRightY_; //-0.20
       basePose.theta = 0.0;
       state = gns_->moveBaseLocal(basePose);
       if (state == SUCCEEDED)
       {
         ros::Duration(1.0).sleep();
         numofmoveright += 1;
         task_.now = kArmLookTable;
       }
       break;

     case kBaseMoveLeft:
       basePose.x = 0.0;
       basePose.y = basePoseLeftY_; //0.25
       basePose.theta = 0.0;
       state = gns_->moveBaseLocal(basePose);
       if (state == SUCCEEDED)
       {
         ros::Duration(1.0).sleep();
         task_.now = kArmLookTable;
       }
       break;

     // Changed by Kovan on 7 June 2023 for center POS before leaving WS 
     case kBaseRecoverLeft:
       basePose.x = 0.0;
       basePose.y = basePoseRecoverLeftY_ - alignoffset;
       basePose.theta = 0.0;
       state = gns_->moveBaseLocal(basePose);
       if (state == SUCCEEDED)
       {
         basePosition_y += basePose.y;
         task_.now = kStopBaseBeforeFinish;
       }
       break;
    
     // Changed by Kovan on 7 June 2023 for center POS before leaving WS 
     case kBaseRecoverRight:
       basePose.x = 0.0;
       basePose.y = basePoseRecoverRightY_ - alignoffset;
       basePose.theta = 0.0;
       state = gns_->moveBaseLocal(basePose);
       if (state == SUCCEEDED)
       {
         basePosition_y += basePose.y;
         task_.now = kStopBaseBeforeFinish;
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

      // Changed by Kovan on 7 June 2023 for center POS before leaving WS 
      case kStopBaseBeforeFinish:
         basePose.x = 0.0;
         basePose.y = 0.0;
         basePose.theta = 0.0;
         state = gns_->moveBaseLocal(basePose);
         if (state == SUCCEEDED)
          task_.now = kRemoveObject;
         if (state == ABORTED)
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
    // Add a delay for 1 second (adjust as needed)
    ros::Duration(1.0).sleep();

    // Perform any necessary transformation
    transformation();

    // Set the pose reference frame and target for the move group
    move_group.setPoseReferenceFrame("base_link1");
    move_group.setNamedTarget("approach_tray");

    // Move the arm to the specified waypoint
    move_group.move();

    // Set the next task
    task_.now = kGripperReady;
    break;


     case kGripperReady:
    // Determine the best slot for the item on the tray
    best_slot_ = re_arm_utils::getTraySlot(tray_state_, best_items_[0]);
    gripper.open();
    // Set the next task
    task_.now = kArmWaypoint2;
    break;


     case kArmWaypoint2:
    ROS_INFO("%zu", best_slot_);

    // Move the arm to the approach pose based on the best slot
    if (best_slot_ == 0){
        move_group.setPoseReferenceFrame("base_link1");
        move_group.setNamedTarget("approach_tray_one");
        move_group.move();
    }
    else if (best_slot_ == 1){
        move_group.setPoseReferenceFrame("base_link1");
        move_group.setNamedTarget("approach_tray_two");
        move_group.move();
    }
    else if (best_slot_ == 2){
        move_group.setPoseReferenceFrame("base_link1");
        move_group.setNamedTarget("approach_tray_three");
        move_group.move();
    }

    // Set the next task
    task_.now = kArmGoTray;
    break;

case kArmGoTray:
    ROS_INFO_STREAM(best_slot_);

    // Move the arm to the tray pose based on the best slot
    if (best_slot_ == 0)
    {
        move_group.setPoseReferenceFrame("base_link1");
        move_group.setNamedTarget("tray_one");
        move_group.move(); 

        // Close the gripper on the selected hole
        gripper.closeHalf();

        // Move back to the approach pose for tray one
        move_group.setNamedTarget("approach_tray_one");
        move_group.move();

        // Set the next task
        task_.now = kGripperLoad;
    }      
    else if (best_slot_ == 1)
    {
        move_group.setPoseReferenceFrame("base_link1");
        move_group.setNamedTarget("tray_two");
        move_group.move();

        // Close the gripper on the selected hole
        gripper.closeHalf();

        // Move back to the approach pose for tray two
        move_group.setNamedTarget("approach_tray_two");
        move_group.move();

        // Set the next task
        task_.now = kGripperLoad;
    }
    else if (best_slot_ == 2)
    {
        move_group.setPoseReferenceFrame("base_link1");
        move_group.setNamedTarget("tray_three");
        move_group.move();

        // Close the gripper on the selected hole
        gripper.closeHalf();

        // Move back to the approach pose for tray three
        move_group.setNamedTarget("approach_tray_three");
        move_group.move();
    }     
      move_group.setNamedTarget("approach_tray");
      move_group.move();

      // Set the next task
      task_.now = kGripperLoad; 
    break;


     case kGripperLoad:
        led_msg.data="placing";
        LED_pub_.publish(led_msg);
        // Move the arm to the look table pose
        move_group.setPoseReferenceFrame("base_link1");
        move_group.setNamedTarget("new_look_table_pose");
        move_group.move();
        if(myplan==0){
          task_.now = kArmToUnload2;
        }else{
          task_.now = kArmToUnload1;
        }

    // Set the next task to move to the unload position
    // task_.now = kArmToUnload1;
      break;


     case kArmToUnload1:
        // Wait for 1 second
        ros::Duration(1).sleep();

        // Move the arm using MoveIt
        MoveIt();

        // Wait for 1 second
        ros::Duration(1).sleep();

        // Set the next task to unload the gripper
        task_.now = kGripperUnload;
      break;


  case kGripperUnload:
    // Release the gripper
    gripper.release();

    // Set the next task to perform gripper sweep
    task_.now = kGripperSweep;
    break;

case kGripperSweep:
    // Pause before sweeping right
    ros::Duration(1.6).sleep();

    // Execute gripper sweep to the right
    gripper.sweepRight();

    // Pause before sweeping left
    ros::Duration(1.6).sleep();

    // Execute gripper sweep to the left
    gripper.sweepLeft();

    // Pause before closing the gripper halfway
    ros::Duration(1.61).sleep();

    // Close the gripper halfway
    gripper.closeHalf();

    // Pause before releasing the gripper
    ros::Duration(1.601).sleep();

    // Release the gripper
    gripper.release();

    // Set the next task after gripper sweep
    task_.now = kArmAfterUnload;
    break;

    case kArmAfterUnload:
    // Update item list and tray state after unloading
    re_arm_utils::updateItemListAndTrayCavity(task_.items, tray_state_, best_items_[0], best_slot_);

    // Check if there are more items to process
    if (task_.items.size() == 0)
        task_.now = kFinishTask; // If no more items, finish the task
    else
        task_.now = kUpdateBestList; // If more items, update the best list
    break;

     case kUpdateBestList:

       if (best_holes_.size() == 0 && best_items_.size() == 0)
       {

         if (numofmoveright == 0 && basePosition_y == basePoseLeftY_){ // basePosition_y == 0.12
           task_.now = kBaseRecoverRight;
         }
         else if (numofmoveright == 1){
           task_.now = kBaseRecoverLeft; 
         }
         else 
           task_.now = kFinishTask; // DO NOT REMOVE 
       }

       if (best_holes_.size() != 0 && best_items_.size() != 0)
       {
         best_holes_.erase(best_holes_.begin());
         best_items_.erase(best_items_.begin());
         task_.now = kArmLookTable;
       }
       ROS_INFO("Have %lu best holes", best_holes_.size());

       break;

       case kRemoveObject:
        if(task_.items.size()!=0){
          myplan = 0;
          best_slot_ = re_arm_utils::getTraySlot(tray_state_, task_.items[0]);
          move_group.setPoseReferenceFrame("base_link1");
          move_group.setNamedTarget("approach_tray");

          // Move the arm to the specified waypoint
          move_group.move();
          task_.now = kArmWaypoint2;
        }else{
          myplan = 1;
          task_.now = kFinishTask;
        }
       break;

       case kArmToUnload2:
        ROS_WARN("Static placing");
        led_msg.data="static_placing";
        LED_pub_.publish(led_msg);

       if (best_slot_ == 0){
            move_group.setPoseReferenceFrame("base_link1");
            move_group.setNamedTarget("place_one_10");
            move_group.move();
            gripper.release();
       }


       if (best_slot_ == 1){
            move_group.setPoseReferenceFrame("base_link1");
            move_group.setNamedTarget("place_two_10");
            move_group.move();
            gripper.release();
       }


       if (best_slot_ == 2){
            move_group.setPoseReferenceFrame("base_link1");
            move_group.setNamedTarget("place_three_10");
            move_group.move();
            gripper.release();
       }

       move_group.setNamedTarget("b4_approach_tray");
       move_group.move();

       re_arm_utils::updateItemListAndTrayCavity(task_.items, tray_state_, task_.items[0], best_slot_);
       task_.now = kRemoveObject;
      break;


       case kFinishTask:
        move_group.setNamedTarget("b4_approach_tray");
        move_group.move();
        gripper.open();
        move_group.setNamedTarget("nav_pose");
        move_group.move();
         numofmoveright = 0;
         find_hole_aborted = 0;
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

   StateEnum isGoalValid(re_place_cavity::UnloadGoal goal)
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

    //  if (re_arm_utils::changeTableHeightParam(table_param_namespace_,
    //                                             param_name_, object_detect_z_) == ABORTED)
    //    return ABORTED;

     std::vector<std::string> temp_tray = goal.tray_state;
     std::vector<std::string> temp_items = goal.items;

     task_.items.clear();
     std::vector<std::string>::iterator it_item;
     std::vector<std::string>::iterator it_tray;
     it_item = temp_items.begin();
     for (; it_item != temp_items.end(); ++it_item)
     {
       it_tray = temp_tray.begin();
       for (; it_tray != temp_tray.end(); )
       {
         if (*it_item == *it_tray)
         {
           task_.items.push_back(*it_item);
           it_tray = temp_tray.erase(it_tray);
           break;
         }
         ++it_tray;
       }
     }
     std::string str = "Final task items: [ ";
     for (size_t i = 0; i < task_.items.size(); ++i)
     {
       str += task_.items.at(i);
       str += " ";
     }
     str += "]";
     ROS_INFO("%s", str.c_str());
     if (task_.items.size() == 0)
       return SUCCEEDED;

     return ACTIVE;
   }

   void setAborted(re_place_cavity::UnloadResult result, std::string str = "")
   {
     ROS_ERROR("%s: Aborted, %s", action_name_.c_str(), str.c_str());
     result.tray_state = tray_state_;
     action_.setAborted(result);
     resetState();
   }

   void setSucceeded(re_place_cavity::UnloadResult result)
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

   void executeCB(const re_place_cavity::UnloadGoalConstPtr &goal_msg)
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
  ros::init(argc, argv, "re_place_cavity_server");
  PlaceCavity action(ros::this_node::getName());
  if (!action.initAction())
    return 0;
  ros::spin();
  return 0;
}
