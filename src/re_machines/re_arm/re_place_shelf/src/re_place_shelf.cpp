#include <re_place_shelf/UnloadAction.h>
 
#include <aricc_utils/geometry_utils.h>
#include <aricc_vision_msgs/Object.h>
#include <aricc_vision_msgs/ObjectArray.h>

#include <re_arm_utils/manipulation_tasks.h>
#include <re_arm_utils/re_arm_utils.h>
#include <re_states/combined_states.h>

#include <geometry_msgs/Pose2D.h>
#include <pick_and_place_control/pick_and_place.h>

#include <gripper_controls/gripper.h>
#include <std_msgs/String.h>


int numofmoveright = 0;
// int stop = 0;
double basePosition_y = 0; //added

class PlaceShelf
{
  private:

 // MoveIt planning interface
moveit::planning_interface::MoveGroupInterface move_group;

ros::Publisher state_publisher_;
ros::Publisher LED_pub_;
ros::Subscriber sub_dlc_; //sub deep learning controller

// ROS NodeHandles
ros::NodeHandle nh_;
ros::NodeHandle pnh_;

// Flag to check if there is a new goal
bool is_new_goal_;

// List of best items represented as pairs (item name, tray slot)
std::vector<std::pair<std::string, std::string>> best_items_;

// Manipulation task and MoveBaseLocal pointer
ManipulationTask task_;
MoveBaseLocalPtr gns_;

// Tray state and best slot
std::vector<std::string> tray_state_;
size_t best_slot_;

// Action server for unloading
actionlib::SimpleActionServer<re_place_shelf::UnloadAction> action_;
std::string action_name_;
re_place_shelf::UnloadGoal goal_;
re_place_shelf::UnloadResult result_;
std_msgs::String msg;
std_msgs::String led_msg;


// Timing information
ros::Time time_now_, time_start_;
double rate_;
double timeout_;

// Offset and movement parameters
double offset_x_;
double offset_y_;
double offset_z_;
double move_z_;
double object_detect_z_;
std::vector<Table> table_list_;

// Base pose values for different directions and recovery
double basePoseLeftY_;
double basePoseRightY_;
double basePoseRecoverLeftY_;
double basePoseRecoverRightY_;

// Slot variable
unsigned short slot;


  
public:
    PlaceShelf(std::string name) : nh_(""), pnh_("~"),
                                   is_new_goal_(true),
                                   action_(nh_, name, boost::bind(&PlaceShelf::executeCB, this, _1), false),
                                   action_name_(name), move_group("gluon_arm")
    {
    }

    ~PlaceShelf(void) {}

    bool initAction()
    {
        pnh_.param<double>("rate", rate_, 20);

        // Modular kBaseMoveLeft & kBaseMoveRight
        pnh_.param<double>("basePoseLeftY", basePoseLeftY_, 0.13);
        pnh_.param<double>("basePoseRightY", basePoseRightY_, -0.18);

        // Modular kBaseRecoverLeft & kBaseRecoverRight
        pnh_.param<double>("basePoseRecoverLeftY", basePoseRecoverLeftY_, 0.14);
        pnh_.param<double>("basePoseRecoverRightY", basePoseRecoverRightY_, -0.12);

        //  gms_ = MoveArmPtr(new MoveArm(pnh_));
        gns_ = MoveBaseLocalPtr(new MoveBaseLocal());
        state_publisher_ = nh_.advertise<std_msgs::String>("place_shelf/state",1);
        LED_pub_ = nh_.advertise<std_msgs::String>("re_pick_led", 1);

        task_.now = kUnloadShelf;

        action_.start();
        ROS_INFO(ANSI_COLOR_GREEN "Starting %s..." ANSI_COLOR_RESET, action_name_.c_str());

        return true;
    }
  void initSubscribe()
   {
     sub_dlc_ = nh_.subscribe("deep_learning_controller/broadcast", 1, &PlaceShelf::stateCB, this);
    
   }

   void unsubscribe()
   {
     sub_dlc_.shutdown();
   }
  void stateCB(const std_msgs::String::ConstPtr &msg)
  {
    std_msgs::String output;
    output.data = task_.toString().c_str();
    state_publisher_.publish(output);
  }


    void unloadShelf(std::vector<std::pair<std::string, std::string>> items,
                     std::vector<std::pair<std::string, std::string>> &best_items)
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

    StateEnum taskStep()
    {

        Gripper gripper(nh_);

        if (task_.now != task_.last)
            ROS_INFO(ANSI_COLOR_GREEN "\n<-------- Task now: %s -------->\n"
                                     ANSI_COLOR_RESET,
                     task_.toString().c_str());

        task_.last = task_.now;
        StateEnum state;
        geometry_msgs::Pose2D basePose;
        basePose.x = 0;
        basePose.y = 0;
        basePose.theta = 0;

        switch (task_.now)
        {

        case kUnloadShelf:
            task_.now = kArmWaypoint1;
            break;

        // Move the robot arm to a specific waypoint for approaching the tray
        case kArmWaypoint1:
            led_msg.data="picking";
            LED_pub_.publish(led_msg);
            // Set the reference frame for the pose
            move_group.setPoseReferenceFrame("base_link1");

            // Set the named target for the pose (approach_tray)
            move_group.setNamedTarget("approach_tray");

            // Move the robot arm to the specified pose
            move_group.move();

            // Update the task state to indicate that the arm is ready for gripper action
            task_.now = kGripperReady;
            break;

        // Gripper is ready for the next action
        case kGripperReady:
            // Unload the shelf items to the tray
            unloadShelf(task_.place_items, best_items_);

            // Get the tray slot for the first item in the best_items list
            best_slot_ = re_arm_utils::getTraySlot(tray_state_, best_items_[0].first);

            // Release the gripper
            gripper.open();

            // Move to the next waypoint (kArmWaypoint2)
            task_.now = kArmWaypoint2;
            break;

        // Move to the specified tray approach waypoint based on the best_slot
        case kArmWaypoint2:
            // Check the best_slot value to determine the appropriate tray approach waypoint
            if (best_slot_ == 0)
            {
                move_group.setPoseReferenceFrame("base_link1");
                move_group.setNamedTarget("approach_tray_one");
                move_group.move();
                task_.now = kArmGoTray;
            }
            else if (best_slot_ == 1)
            {
                move_group.setPoseReferenceFrame("base_link1");
                move_group.setNamedTarget("approach_tray_two");
                move_group.move();
                task_.now = kArmGoTray;
            }
            else if (best_slot_ == 2)
            {
                move_group.setPoseReferenceFrame("base_link1");
                move_group.setNamedTarget("approach_tray_three");
                move_group.move();
                task_.now = kArmGoTray;
            }
            break;

        // Move to the specified tray waypoint based on the best_slot and close the gripper
        case kArmGoTray:
            // Check the best_slot value to determine the appropriate tray waypoint
            if (best_slot_ == 0)
            {
                move_group.setPoseReferenceFrame("base_link1");
                move_group.setNamedTarget("tray_one");
                move_group.move();
                gripper.closeGripper(best_items_[0].first);
                move_group.setNamedTarget("approach_tray_one");
                move_group.move();
                task_.now = kGripperLoad;
            }
            else if (best_slot_ == 1)
            {
                move_group.setPoseReferenceFrame("base_link1");
                move_group.setNamedTarget("tray_two");
                move_group.move();
                gripper.closeGripper(best_items_[0].first);
                move_group.setNamedTarget("approach_tray_two");
                move_group.move();
                task_.now = kGripperLoad;
            }
            else if (best_slot_ == 2)
            {
                move_group.setPoseReferenceFrame("base_link1");
                move_group.setNamedTarget("tray_three");
                move_group.move();
                gripper.closeGripper(best_items_[0].first);
                move_group.setNamedTarget("approach_tray_three");
                move_group.move();
                task_.now = kGripperLoad;
            }
            break;

        // Move the robot to the specified pose ('look_table_pose1') and transition to the next task ('kArmToUnload1')
        case kGripperLoad:
            move_group.setNamedTarget("approach_tray");
            move_group.move();
            led_msg.data="placing";
            LED_pub_.publish(led_msg);
            move_group.setPoseReferenceFrame("base_link1");
            move_group.setNamedTarget("b4_approach_tray");
            move_group.move();
            task_.now = kArmToUnload1;
            break;

        // case kBaseMoveBack://move forward
        //     basePose.x = 0.10;
        //     basePose.y = 0.0;
        //     basePose.theta = 0.0;
        //     state = gns_->moveBaseLocal(basePose);
        //     if (state == SUCCEEDED)
        //     {
        //       task_.now = kArmToUnload1;
        //     }
        // break;

        case kArmToUnload1:

            if (best_slot_ == 0)
            {
                move_group.setPoseReferenceFrame("base_link1");
                move_group.setNamedTarget("place_shelf");
                move_group.move();
                task_.now = kArmToUnload2;
            }
            if (best_slot_ == 1)
            {
                move_group.setPoseReferenceFrame("base_link1");
                move_group.setNamedTarget("place_shelf_two");
                move_group.move();
                task_.now = kArmToUnload2;
            }
            if (best_slot_ == 2)
            {
                move_group.setPoseReferenceFrame("base_link1");
                move_group.setNamedTarget("place_shelf_two");
                move_group.move();
                task_.now = kArmToUnload2;
            }

            break;

        case kArmToUnload2:
            if (best_slot_ == 0)
            {
                gripper.release();
                task_.now = kArmAfterUnloadShelf;
            }
            if (best_slot_ == 1)
            {
                gripper.release();
                task_.now = kArmAfterUnloadShelf;
            }
            if (best_slot_ == 2)
            {
                gripper.release();
                task_.now = kArmAfterUnloadShelf;
            }
            break;

        case kArmAfterUnloadShelf:

            re_arm_utils::updateItemListAndTrayPlace(task_.place_items, tray_state_,
                                                     best_items_[0], best_slot_);

            if (task_.place_items.size() == 0)
                task_.now = kFinishTask;
            else
                task_.now = kArmWaypoint1;

            break;

        case kFinishTask:
            move_group.setPoseReferenceFrame("base_link1");
            gripper.open();
            move_group.setNamedTarget("nav_pose");
            move_group.move();

            return SUCCEEDED;
        }
        return ACTIVE;
    }

   void resetState()
   {
     gns_->stopBase();
     is_new_goal_ = true;

     time_start_ = ros::Time::now();
     task_.now = kUnloadShelf;

     unsubscribe();
   }

   StateEnum isGoalValid(re_place_shelf::UnloadGoal goal)
   {
     ROS_INFO("%s: Accept goal", action_name_.c_str());

     if (isnan(goal.timeout) || isinf(goal.timeout))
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

     std::string key = "Container";
     for (size_t i = 0; i < goal.containers.size(); ++i)
     {
       std::size_t found = goal.containers[i].rfind(key);
       if (found != std::string::npos)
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

     std::vector<std::string> temp_tray = goal.tray_state;

     std::vector<std::pair<std::string, std::string>> temp_items;
     temp_items.clear();
     for (unsigned int i = 0; i < goal.items.size(); ++i)
       temp_items.push_back(std::make_pair(goal.items.at(i), goal.containers.at(i)));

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

   void setAborted(re_place_shelf::UnloadResult result, std::string str = "")
   {
     ROS_ERROR("%s: Aborted, %s", action_name_.c_str(), str.c_str());
     result.tray_state = tray_state_;
     action_.setAborted(result);
     resetState();
   }

   void setSucceeded(re_place_shelf::UnloadResult result)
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

   void executeCB(const re_place_shelf::UnloadGoalConstPtr &goal_msg)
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
  ros::init(argc, argv, "re_place_shelf_server");
  PlaceShelf action(ros::this_node::getName());
  if (!action.initAction())
    return 0;
  ros::spin();
  return 0;
}

