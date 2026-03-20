#include <math.h>


#include <re_pick_shelf/LoadAction.h>


#include <aricc_utils/geometry_utils.h>
#include <aricc_vision_msgs/Object.h>
#include <aricc_vision_msgs/ObjectArray.h>


#include <re_arm_utils/manipulation_tasks.h>
#include <re_arm_utils/re_arm_utils.h>
#include <re_states/combined_states.h>


#include <geometry_msgs/Vector3.h>
#include <geometry_msgs/Pose2D.h>


#include <pick_and_place_control/pick_and_place.h>
#include <gripper_controls/gripper.h>
#include <std_msgs/String.h>
#define PI 3.141592


int numofmoveright = 0;
double basePosition_y = 0; //added
double alignoffset = 0;


class PickShelf
{
  private:


     // TF2-related variables
    tf2_ros::Buffer buffer_;
    tf2_ros::TransformListener listener_;
    aricc_vision_msgs::Object last_object_;
    moveit::planning_interface::MoveGroupInterface move_group;
    geometry_msgs::Pose move_target;


    // ROS NodeHandles
    ros::NodeHandle nh_;
    ros::NodeHandle pnh_;


    ros::Publisher state_publisher_;
    ros::Publisher LED_pub_;
    ros::Subscriber sub_dlc_; //sub deep learning controller
    // ROS Subscribers and Mutexes
    ros::Subscriber sub_object_;
    ros::Subscriber sub_beam_;
    bool is_new_goal_;
    boost::mutex mutex_;
    boost::mutex beam_mutex_;


    // Object and Laser-related messages
    std::vector<aricc_vision_msgs::ObjectArray> object_msgs_;
    std::vector<aricc_vision_msgs::Object> best_objects_;
    aricc_laser_pipeline::BeamDistArray beam_msg_;


    // Task-related variables and pointers
    ManipulationTask task_;
    MoveBaseLocalPtr gns_;
    PerceiveDepthPtr depth_;


    // Tray-related state and counters
    std::vector<std::string> tray_state_;
    unsigned int cnt_find_object_;
    size_t best_slot_;


    // Action Server and Action-related variables
    actionlib::SimpleActionServer<re_pick_shelf::LoadAction> action_;
    std::string action_name_;
    re_pick_shelf::LoadGoal goal_;
    re_pick_shelf::LoadFeedback feedback_;
    re_pick_shelf::LoadResult result_;
    std_msgs::String msg;
    std_msgs::String led_msg;



    // Timing and Rate variables
    ros::Time time_now_, time_start_;
    double rate_;
    double timeout_;


    // Parameters and offsets
    std::string table_param_namespace_;
    std::string param_name_;
    double shelf_adjacent_camera_offset_;
    double shelf_opposite_normal_;
    double distance_to_initial_;
    double distance_to_object_;
    double ik_duration_;
    double depth_table_height_;
    double offset_x_;
    double offset_y_;
    double offset_z_;
    double move_z_;
    double object_detect_z_;
    std::vector<Table> table_list_;
    int find_object_aborted = 0;
    double diff_arm_x_;
    double gripper_length_;
    double gripper_pitch_angle_;
    double base_move_x_;
    double basePoseLeftY_;
    double basePoseRightY_;
    double basePoseRecoverLeftY_;
    double basePoseRecoverRightY_;
    double X_offset_;
    double Y_offset_;
    double Z_offset_;




  public:
   PickShelf(std::string name) : nh_(""), pnh_("~"),
   is_new_goal_(true),
   cnt_find_object_(0),
   offset_x_(0), offset_y_(0), offset_z_(0), move_z_(0), object_detect_z_(0),
   action_(nh_, name, boost::bind(&PickShelf::executeCB, this, _1), false),
   action_name_(name) ,listener_(buffer_) , move_group("gluon_arm") 
   {}


   ~PickShelf(void) {}


bool LookTablePose()
{   
    // Log information about the movement
    ROS_INFO("Moving to LookTablePose");


    // Set the planning time for MoveIt
    move_group.setPlanningTime(10);


    // Set the pose reference frame to "base_link1"
    move_group.setPoseReferenceFrame("base_link1");


    // Set the named target for the table pose
    move_group.setNamedTarget("shelf_ltp");


    // Log information about the move target
    // ROS_INFO_STREAM(move_target);


    // Execute the planned movement
    move_group.move();


    // Log information about the completion of the movement
    ROS_INFO("Finished Moving to LookTablePose");


    // Return true to indicate success
    return true;
}




bool ShelfPose()
{   
    // Log information about the movement
    ROS_INFO("Moving to ShelfPose");


    // Set the planning time for MoveIt
    move_group.setPlanningTime(10);


    // Set the pose reference frame to "base_link1"
    move_group.setPoseReferenceFrame("base_link1");


    // Set the named target for the shelf pose
    move_group.setNamedTarget("shelf_pose");


    // Execute the planned movement
    move_group.move();


    // Log information about the completion of the movement
    ROS_INFO("Finished Moving to ShelfPose");


    // Return true to indicate success
    return true;
}




bool PreShelfPose()
{   
    // Log information about the movement
    ROS_INFO("Moving to PreShelfPose");


    // Set the planning time for MoveIt
    move_group.setPlanningTime(10);


    // Set the pose reference frame to "base_link1"
    move_group.setPoseReferenceFrame("base_link1");


    // Set the named target for the pre-shelf pose
    move_group.setNamedTarget("pre_shelf_pose");


    // Execute the planned movement
    move_group.move();


    // Log information about the completion of the movement
    ROS_INFO("Finished Moving to PreShelfPose");


    // Return true to indicate success
    return true;
}




bool MoveIt()
{   
    // Log information about the movement
    ROS_INFO("Moving To Transformed Pose");


    // Uncomment the line below if you want to log information about move_target
    // ROS_INFO_STREAM(move_target);

    move_target.position.x += offset_x_ ;
    move_target.position.y += offset_y_ ;
    move_target.position.z = move_z_;
    move_group.setPoseTarget(move_target);
    moveit::planning_interface::MoveGroupInterface::Plan my_plan;
    bool success = (move_group.plan(my_plan) == moveit::planning_interface::MoveItErrorCode::SUCCESS);
    if (!success){
      return false;
    }else{
      move_group.setNamedTarget("shelf_pose");
      move_group.move();
    }
    // Adjust the position based on offsets
    move_target.position.x += offset_x_ ;
    move_target.position.y += offset_y_ ;
    move_target.position.z = move_z_ + 0.01;


    // Set the planning time for MoveIt
    move_group.setPlanningTime(10);


    // Set the pose reference frame to "base_link1"
    move_group.setPoseReferenceFrame("base_link1");


    // Set the pose target for the first movement
    move_group.setPoseTarget(move_target);


    // Log information about the updated move_target
    ROS_INFO_STREAM(move_target);


    // Execute the first planned movement
    move_group.move();


    // Adjust the position back to the original move_z_
    move_target.position.z = move_z_;


    // Set the pose target for the second movement
    move_group.setPoseTarget(move_target);


    // Execute the second planned movement
    move_group.move();


    // Log information about the completion of the movement
    ROS_INFO("Finished Moving to Transformed Pose");


    // Return true to indicate success
    return true;
}


bool MoveItleave()
{   
    // Log information about the movement
    ROS_INFO("Moving To Transformed Pose");


    // Uncomment the line below if you want to log information about move_target
    // ROS_INFO_STREAM(move_target);


    // Adjust the position based on offsets
    move_target.position.x += offset_x_ - 0.03;
    move_target.position.y += offset_y_ ;
    move_target.position.z = move_z_ + 0.01;


    // Set the planning time for MoveIt
    move_group.setPlanningTime(10);


    // Set the pose reference frame to "base_link1"
    move_group.setPoseReferenceFrame("base_link1");


    // Set the pose target for the first movement
    move_group.setPoseTarget(move_target);


    // Log information about the updated move_target
    ROS_INFO_STREAM(move_target);


    // Execute the first planned movement
    move_group.move();


    // Adjust the position back to the original move_z_
    // move_target.position.z = move_z_;


    // // Set the pose target for the second movement
    // move_group.setPoseTarget(move_target);


    // // Execute the second planned movement
    // move_group.move();


    // Log information about the completion of the movement
    ROS_INFO("Finished Moving to Transformed Pose");


    // Return true to indicate success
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
    // move_target.orientation.x = transformStamped1.transform.rotation.x;
    // move_target.orientation.y = transformStamped1.transform.rotation.y;
    // move_target.orientation.z = transformStamped1.transform.rotation.z;
    // move_target.orientation.w = transformStamped1.transform.rotation.w;


    move_target.orientation.x = -0.0209358;
    move_target.orientation.y = 0.497221;
    move_target.orientation.z = 0.00536841;
    move_target.orientation.w = 0.867355;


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
     pnh_.param<double>("diff_arm_x", diff_arm_x_, 0.086);
     pnh_.param<double>("gripper_length", gripper_length_, 0.20);
     pnh_.param<double>("gripper_pitch_angle", gripper_pitch_angle_, 1.0472);
     pnh_.param<double>("base_move_x", base_move_x_, 0.20);
     // pnh_.param("table_param_namespace", table_param_namespace_, std::string("/aricc_dl_detection/dlRotatedRectFinder/"));
     pnh_.param("param_name", param_name_, std::string("z"));


     //Modular kBaseMoveLeft & kBaseMoveRight
     pnh_.param<double>("basePoseLeftY", basePoseLeftY_, 0.13);
     pnh_.param<double>("basePoseRightY", basePoseRightY_, -0.18);


     //Modular kBaseRecoverLeft & kBaseRecoverRight
     pnh_.param<double>("basePoseRecoverLeftY", basePoseRecoverLeftY_, 0.14);
     pnh_.param<double>("basePoseRecoverRightY", basePoseRecoverRightY_, -0.12);


    pnh_.param<double>("X_offset", X_offset_, 0);
     pnh_.param<double>("Y_offset", Y_offset_, 0);


     gns_ = MoveBaseLocalPtr(new MoveBaseLocal());
     depth_ = PerceiveDepthPtr(new PerceiveDepth());


     state_publisher_ = nh_.advertise<std_msgs::String>("pick_shelf/state",1);
     LED_pub_ = nh_.advertise<std_msgs::String>("re_pick_led", 1);
     task_.now = kBaseMoveBack;


     action_.start();
     ROS_INFO(ANSI_COLOR_GREEN "Starting %s..." ANSI_COLOR_RESET, action_name_.c_str());


     return true;
   }


   void initSubscribe()
   {
     sub_object_ = nh_.subscribe("object", 1, &PickShelf::objectCB, this);
     sub_beam_ = nh_.subscribe("laser", 1, &PickShelf::beamCB, this);
     sub_dlc_ = nh_.subscribe("deep_learning_controller/broadcast", 1, &PickShelf::stateCB, this);
   }


   void unsubscribe()
   {
     sub_object_.shutdown();
     sub_beam_.shutdown();
     sub_dlc_.shutdown();
   }


   bool loadTables()
    {
      table_list_.clear();
      XmlRpc::XmlRpcValue table_list;
      if (pnh_.getParam("shelf_stations", table_list))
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


            // // Set the quaternion based on object orientation
            // tf2::Quaternion pitch_rotation;
            // pitch_rotation.setRPY(0,-0.785398,0);
            // tf2::Quaternion q;
      
            // q.setRPY(1.57, -1.57, -last_object_.orientation.z);
            // q = q*pitch_rotation;
            // q.setRPY(1.57, -1.57, -last_object_.orientation.z);
            
            //Set camera pitch
            tf2::Quaternion ref_blue;
            ref_blue.setRPY(0,0.698132, 0); //- when lowering,  + when increasing the pitch of the camera


            // Get object orientation
            tf2::Quaternion object;
            object.setRPY(-last_object_.orientation.z, 0, 0);


            tf2::Quaternion rotation_quat;
            rotation_quat.setRPY(1.57,-1.57,0);


            // Add final angle
            tf2::Quaternion pitch;
            pitch.setRPY(0,-0.785, 0);


            rotation_quat = rotation_quat*ref_blue*object*pitch;


            transformStamped.transform.rotation.x = rotation_quat.x();
            transformStamped.transform.rotation.y = rotation_quat.y();
            transformStamped.transform.rotation.z = rotation_quat.z();
            transformStamped.transform.rotation.w = rotation_quat.w();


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
       if (time_diff > 1.0)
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
       if(it->name == "M20_100"){
        ROS_WARN("Skipping M20_100");
        continue;
       }

       if(it->name != "M20"&&it->name != "M30"&&it->name != "Bearing2"){
        double obj_orientation = aricc_utils::rad2Deg(it->orientation.z);
        if(obj_orientation>60 || obj_orientation<-60){
          ROS_WARN("Skipping due to orientation");
          continue;
        }
       }
       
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

   TaskEnum checkGripper(Gripper* gripper){
        // Gripper grip state
        double dynamixel_current_1=0;
        double dynamixel_current_2=0;
        double dynamixel_x =-70;
        double dynamixel_y =70;
        ros::param::get("/dynamixel_current_0",dynamixel_current_1);
        ros::param::get("/dynamixel_current_1",dynamixel_current_2);
        // if (!best_objects_.empty() && best_objects_[0].name == "M20_100"){
        //   ROS_INFO("Closing tighter for M20_100");
        //   dynamixel_x = -110;
        //   dynamixel_y = 110;
        // }
        if (dynamixel_current_1<=dynamixel_x && dynamixel_current_2 >= dynamixel_y){
          ROS_INFO("Object received");
          // Get an empty tray slot using utility function
          re_arm_utils::getEmptyTraySlot(tray_state_, best_slot_);
          led_msg.data="placing";
          LED_pub_.publish(led_msg);
          task_.now = kBaseMoveBackAgain;
        }else{
          ROS_WARN("Object loss");
          gripper->openWide();
          re_arm_utils::getEmptyTraySlot(tray_state_, best_slot_);
          re_arm_utils::updateItemListAndTrayWhenFail(task_.items, tray_state_, best_objects_[0], best_slot_);
          if (task_.items.size() == 0)
          {
            ROS_INFO("No task left");
            move_group.setNamedTarget("shelf_leave");
            move_group.move();
            if (numofmoveright == 0 && basePosition_y == basePoseLeftY_){ // basePosition_y == 0.12
             ROS_INFO("Recover Right");
             task_.now = kBaseRecoverRight;
           }
           else if (numofmoveright == 1){
             ROS_INFO("Recover Left");
             task_.now = kBaseRecoverLeft; 
           }
           else{
             ROS_INFO("Recover Right");
             task_.now = kFinishTask; // DO NOT REMOVE
           } 
          }
          else
          {
            if (best_objects_.size() != 0)
              best_objects_.erase(best_objects_.begin());
            ROS_INFO("Have %lu best objects", best_objects_.size());
            ROS_INFO("Finding Next Object");
            task_.now = kArmLookShelf;
          }

        }
        return task_.now;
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

     case kBaseMoveBack://move forward
            basePose.x = -0.10;
            basePose.y = 0.0;
            basePose.theta = 0.0;
            state = gns_->moveBaseLocal(basePose);
            if (state == SUCCEEDED)
            {
              basePose.x = 0.0;
              basePose.y = 0.0;
              basePose.theta = 0.0;
              state = gns_->moveBaseLocal(basePose);
              if (state == SUCCEEDED)
                task_.now = kArmLookShelf;
            }
      break;

     case kArmLookShelf:
          // Perform the movement to look at the shelf (assuming LookTablePose is appropriate for the shelf)
          LookTablePose();


          // Pause for a short duration to allow for stabilization (adjust duration if needed)
          ros::Duration(0.5).sleep();


          // Open the gripper (assuming gripper is used and open is an appropriate function)
          gripper.openWide();


          // Pause for a short duration after opening the gripper (adjust duration if needed)
          ros::Duration(0.5).sleep();


          // Move to the next task of finding an object
          task_.now = kFindObject;
     break;


     case kFindObject:
          led_msg.data="findobject";
          LED_pub_.publish(led_msg);
          // ros::Duration(1).sleep();
          // Call the findObject function to identify objects and get the state
          state = findObject(task_.items, best_objects_);

          // Check the state to determine the next task
          if (state == SUCCEEDED)
        {
        // If object detection is successful, move to the gripper ready state
            task_.now = kGripperReady;
            led_msg.data="picking";
            LED_pub_.publish(led_msg);
        }
          else if (state == ABORTED)
        {
            // If object detection is aborted, update the count and handle accordingly
            find_object_aborted += 1;
            ROS_WARN("find_object_aborted count: %d", find_object_aborted);


            // Determine the next task based on the number of aborts
            if (find_object_aborted == 1)
           {
                task_.now = kBaseMoveLeft;
           }
            else if (find_object_aborted == 2)
           {
                task_.now = kBaseCheckState;
           }
            else if (find_object_aborted >= 3)
          {
            task_.now = kBaseRecoverLeft;
          }
        }
     break;




     case kBaseCheckState:
       ROS_WARN("Number of move right is %d, basePosition_y is %d!", numofmoveright, basePosition_y); //added


       task_.now = kBaseMoveRight;
     break;


     case kBaseMoveRight:
           basePose.x = 0.0;
           basePose.y = basePoseRightY_; //-0.18
           basePose.theta = 0.0;
           state = gns_->moveBaseLocal(basePose);
  
           if (state == SUCCEEDED)
           {
             ros::Duration(1.0).sleep();
             basePosition_y += basePose.y; //added
             numofmoveright += 1;
             task_.now = kStopBase;
           }
     break;




     case kBaseMoveLeft:
            basePose.x = 0.0;
            basePose.y = basePoseLeftY_; //0.18
            basePose.theta = 0.0;
            state = gns_->moveBaseLocal(basePose);
      
             if (state == SUCCEEDED)
            {
              ros::Duration(1.0).sleep();
              basePosition_y += basePose.y; //added
              task_.now = kStopBase;
            }
     break;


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
          ros::Duration(2.0).sleep(); //set delay to 2.0 so able to stabalise and detect object
          task_.now = kFindObject;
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
	 move_group.setNamedTarget("nav_pose");
          move_group.move();
	 task_.now = kFinishTask;
	}
        if (state == ABORTED)
        return ABORTED;
     break;




     case kGripperReady:
        // Perform a transformation (assumed to be related to the gripper)
        transformation();


        // Move to the next task of bringing the arm down
        task_.now = kArmGoDown;
     break;




     case kArmGoDown:
     {
        // Perform a transformed pose using MoveIt and check if there is motion plan
        bool moveitState = MoveIt();
        if (moveitState==false){

          find_object_aborted += 1;
          
          if (find_object_aborted == 1)
           {
                task_.now = kBaseMoveLeft;
           }
            else if (find_object_aborted == 2)
           {
                task_.now = kBaseCheckState;
           }
            else if (find_object_aborted >= 3)
          {
            task_.now = kBaseRecoverLeft;
          }
        }else{
          // Close the gripper on the best object
          gripper.closeTight();
          // if(!best_objects_.empty() && best_objects_[0].name == "M20_100"){
          //  gripper.move(1883,2213); 
          // }
          ShelfPose();
          task_.now = checkGripper(&gripper);
        } 


        // Move to the next task of loading the gripper
        
     break;
     }
        
     case kBaseMoveBackAgain:
        basePose.x = -0.05;
        basePose.y = 0.0;
        basePose.theta = 0.0;
        state = gns_->moveBaseLocal(basePose);
        if (state == SUCCEEDED)
        {
          task_.now = kGripperLoad;
        }
     break;


     case kGripperLoad:
        
        // MoveItleave();
        // LookTablePose();
        // Move to the shelf pose
        move_group.setNamedTarget("shelf_leave");
        move_group.move();


        // Move to a predefined pose before shelf pose
        // PreShelfPose();

        // Gripper grip state
        task_.now = kArmWaypoint1;
     break;

     case kArmWaypoint1:
        // Set the named target for approaching the tray
        move_group.setNamedTarget("approach_tray");


        // Move the arm to the specified waypoint
        move_group.move();


        // Move to the next task of actually approaching the tray
        task_.now = kArmGoTray;
     break;


     case kArmGoTray:
        // Check the best slot and set the named target accordingly
        if (best_slot_ == 0) {
           move_group.setNamedTarget("approach_tray_one");
           move_group.move();
           gripper.release();
       }
        if (best_slot_ == 1) {
           move_group.setNamedTarget("approach_tray_two");
           move_group.move();
           gripper.release();
       }
        if (best_slot_ == 2) {
           move_group.setNamedTarget("approach_tray_three");
           move_group.move();
           gripper.release();
       }


        // Move to a general approach tray position
        move_group.setNamedTarget("approach_tray");
        move_group.move();


        // Move to the next task of updating item list and tray
        task_.now = kUpdateItemListAndTray;
    break;






     case kUpdateItemListAndTray:
       re_arm_utils::updateItemListAndTray(task_.items, tray_state_,
                                             best_objects_[0], best_slot_);
       if (task_.items.size() == 0)
       {
         if (numofmoveright == 0 && basePosition_y == basePoseLeftY_)
          task_.now = kBaseRecoverRight;
         else if (numofmoveright == 1)
          task_.now = kBaseRecoverLeft;
         else{
	  move_group.setNamedTarget("nav_pose");
          move_group.move();
	 task_.now = kFinishTask;
	  }
       }
       else if (task_.items.size() == 0 && re_arm_utils::isBaseMoveEnoughRight(beam_msg_, ros::Time::now()))
         task_.now = kBaseRecoverLeft;
       else if (task_.items.size() == 0 && re_arm_utils::isBaseMoveEnoughLeft(beam_msg_, ros::Time::now()))
         task_.now = kBaseRecoverRight;
       else
       {
         if (best_objects_.size() != 0)
           best_objects_.erase(best_objects_.begin());
         ROS_INFO("Have %lu best objects", best_objects_.size());
         task_.now = kArmLookShelfAgain;
       }
       break;


     case kArmLookShelfAgain: 
        basePose.x = 0.05;
        basePose.y = 0.0;
        basePose.theta = 0.0;
        state = gns_->moveBaseLocal(basePose);
        if (state == SUCCEEDED)
        {
          basePose.x = 0.0;
          basePose.y = 0.0;
          basePose.theta = 0.0;
          state = gns_->moveBaseLocal(basePose);
          if (state == SUCCEEDED)
            task_.now = kArmLookShelf;
        }
     break;


     case kFinishTask:
       move_group.setNamedTarget("nav_pose");
       move_group.move();
       gripper.open();
       basePose.x = 0.10;
       basePose.y = 0.0;
       basePose.theta = 0.0;
       state = gns_->moveBaseLocal(basePose);
       if (state == SUCCEEDED){
        basePose.x = 0.0;
        basePose.y = 0.0;
        basePose.theta = 0.0;
        state = gns_->moveBaseLocal(basePose);
        if (state == SUCCEEDED)
          numofmoveright = 0;
          find_object_aborted = 0;
          return SUCCEEDED;
       }
       
     }
     return ACTIVE;
   }


   void resetState()
   {
     gns_->stopBase();
     is_new_goal_ = true;


     time_start_ = ros::Time::now();
     task_.now = kBaseMoveBack;


     unsubscribe();
   }


   StateEnum isGoalValid(re_pick_shelf::LoadGoal goal)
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


   void setAborted(re_pick_shelf::LoadResult result, std::string str = "")
   {
     ROS_ERROR("%s: Aborted, %s", action_name_.c_str(), str.c_str());
     result.tray_state = tray_state_;
     action_.setAborted(result);
     resetState();
   }


   void setSucceeded(re_pick_shelf::LoadResult result)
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


   void executeCB(const re_pick_shelf::LoadGoalConstPtr &goal_msg)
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
     time_start_ = ros::Time::now();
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
  ros::init(argc, argv, "re_pick_shelf_server");
  PickShelf action(ros::this_node::getName());
  if (!action.initAction())
    return 0;
  ros::spin();
  return 0;
}

