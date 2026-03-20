/* gripper.cpp */
#include "gripper_controls/gripper.h"

// Dynamixel
#include "dynamixel_workbench_msgs/DynamixelCommand.h"
#include "dynamixel_workbench_msgs/DynamixelStateList.h"
#include "dynamixel_workbench_msgs/DynamixelState.h"

#define DXL_RIGHT 2
#define DXL_LEFT 1
#define ADDRESS "Goal_Position"

ros::ServiceClient goal_dynamixel_command_client_;

Gripper::Gripper(ros::NodeHandle& nh) : node_handle(nh) {
    // Initialize the serviceClient.
    goal_dynamixel_command_client_ = nh.serviceClient<dynamixel_workbench_msgs::DynamixelCommand>("dynamixel_workbench/dynamixel_command");
    
}

bool Gripper::open() {
    // Set the variables to open the gripper.
    dynamixel_workbench_msgs::DynamixelCommand open;
    open.request.id_1 = DXL_LEFT; //ID1
    open.request.id_2 = DXL_RIGHT; //ID2
    open.request.addr_name_1 = ADDRESS;
    open.request.addr_name_2 = ADDRESS;
    open.request.value_1 = 2298; //open at 120 degree//2750; 
    open.request.value_2 = 1803; //open at 120 degree//1300;

    // Call dynamixel service to open the gripper.
    // If the call was successful -> "Gripper Opened" otherwise, "Failed to Open Gripper".
    if (goal_dynamixel_command_client_.call(open)) 

        ROS_INFO("Gripper Opened");
    else 
        ROS_ERROR("Failed to Open Gripper");
    
    return true; // Return true if the command was successful; otherwise, return false.
}

bool Gripper::openWide() {
    // Set the variables to open the gripper.
    dynamixel_workbench_msgs::DynamixelCommand open;
    open.request.id_1 = DXL_LEFT; //ID1
    open.request.id_2 = DXL_RIGHT; //ID2
    open.request.addr_name_1 = ADDRESS;
    open.request.addr_name_2 = ADDRESS;
    open.request.value_1 = 2898; //open at 120 degree//2750; 
    open.request.value_2 = 1203; //open at 120 degree//1300;

    // Call dynamixel service to open the gripper.
    // If the call was successful -> "Gripper Opened" otherwise, "Failed to Open Gripper".
    if (goal_dynamixel_command_client_.call(open)) 

        ROS_INFO("Gripper Opened");
    else 
        ROS_ERROR("Failed to Open Gripper");
    
    return true; // Return true if the command was successful; otherwise, return false.
}

bool Gripper::release() {
    // Set the variables to release a object from the gripper.
    dynamixel_workbench_msgs::DynamixelCommand release;
    release.request.id_1 = DXL_LEFT;
    release.request.id_2 = DXL_RIGHT;
    release.request.addr_name_1 = ADDRESS;
    release.request.addr_name_2 = ADDRESS;
    release.request.value_1 = 2198;
    release.request.value_2 = 1903;

    // Call dynamixel service to release the gripper.
    // If the call was successful -> "Gripper Released" otherwise, "Failed to Released Gripper".
    if (goal_dynamixel_command_client_.call(release)) 
    
        ROS_INFO("Gripper Released");
    else 
        ROS_ERROR("Failed to Released Gripper");


    return true; // Return true if the command was successful; otherwise, return false.
}

bool Gripper::closeHalf() {
    // Set the variables to close the gripper.
    dynamixel_workbench_msgs::DynamixelCommand close;
    close.request.id_1 = DXL_LEFT;
    close.request.id_2 = DXL_RIGHT;
    close.request.addr_name_1 = ADDRESS;
    close.request.addr_name_2 = ADDRESS;
    close.request.value_1 = 1933; // -Tighter +Loosen
    close.request.value_2 = 2163; // -Loosen +Tighten

    // Call dynamixel service to close the gripper.
    // If the call was successful -> "Gripper Closed" otherwise, "Failed to Close Gripper".
    if (goal_dynamixel_command_client_.call(close)) 

        ROS_INFO("Gripper close");
    else 
        ROS_ERROR("Failed to Close Gripper");

    return true; // Return true if the command was successful; otherwise, return false.
}

bool Gripper::closeTight() {
    // Set the variables to close the gripper half way.
    dynamixel_workbench_msgs::DynamixelCommand close_half;
    close_half.request.id_1 = DXL_LEFT;
    close_half.request.id_2 = DXL_RIGHT;
    close_half.request.addr_name_1 = ADDRESS;
    close_half.request.addr_name_2 = ADDRESS;
    close_half.request.value_1 = 1933;//1983; //close at 85 degree //1900;
    close_half.request.value_2 = 2163;//2113; //close at 85 degree//2297;

    // Call dynamixel service to close the gripper half way.
    // If the call was successful -> "Gripper Closed Half Way" otherwise, "Failed to Close Gripper Half Way".
    if (goal_dynamixel_command_client_.call(close_half))

        ROS_INFO("Gripper close_half");
    else 
        ROS_INFO("Failed to Close Gripper Half Way");

    return true; // Return true if the command was successful; otherwise, return false.
}

bool Gripper::sweepLeft() {
    // Set the variables to release a object from the gripper.
    dynamixel_workbench_msgs::DynamixelCommand release;
    release.request.id_1 = DXL_LEFT;
    release.request.id_2 = DXL_RIGHT;
    release.request.addr_name_1 = ADDRESS;
    release.request.addr_name_2 = ADDRESS;
    release.request.value_1 = 1900;
    release.request.value_2 = 1500;

    // Call dynamixel service to release the gripper.
    // If the call was successful -> "Gripper Released" otherwise, "Failed to Released Gripper".
    if (goal_dynamixel_command_client_.call(release)) 
    
        ROS_INFO("Gripper Released");
    else 
        ROS_ERROR("Failed to Released Gripper");


    return true; // Return true if the command was successful; otherwise, return false.
}

bool Gripper::sweepRight() {
    // Set the variables to release a object from the gripper.
    dynamixel_workbench_msgs::DynamixelCommand release;
    release.request.id_1 = DXL_LEFT;
    release.request.id_2 = DXL_RIGHT;
    release.request.addr_name_1 = ADDRESS;
    release.request.addr_name_2 = ADDRESS;
    release.request.value_1 = 2600;
    release.request.value_2 = 2200;

    // Call dynamixel service to release the gripper.
    // If the call was successful -> "Gripper Released" otherwise, "Failed to Released Gripper".
    if (goal_dynamixel_command_client_.call(release)) 
    
        ROS_INFO("Gripper Released");
    else 
        ROS_ERROR("Failed to Released Gripper");


    return true; // Return true if the command was successful; otherwise, return false.
}

bool Gripper::closeGripper(const std::string object_name) 
{
    if (object_name == "F20_20_B" || object_name == "F20_20_G" || 
       object_name == "M20_100" || object_name == "Axis" || object_name == "Wrench" 
       || object_name == "AllenKey" || object_name == "Axis2" 
       || object_name == "Drill" || object_name == "Screwdriver" 
       || object_name == "Cot_1" || object_name == "S40_40")
      closeTight();
    else
      closeHalf();
}

bool Gripper::move(int value_1, int value_2) { // Add parameters
    // Set the variables to release an object from the gripper.
    dynamixel_workbench_msgs::DynamixelCommand move;
    move.request.id_1 = DXL_LEFT;
    move.request.id_2 = DXL_RIGHT;
    move.request.addr_name_1 = ADDRESS;
    move.request.addr_name_2 = ADDRESS;
    move.request.value_1 = value_1; // Use parameter value_1
    move.request.value_2 = value_2; // Use parameter value_2

    // Call the dynamixel service    
    if (goal_dynamixel_command_client_.call(move)) {
        ROS_INFO("Action Success");
    } else {
        ROS_ERROR("Action Fail");
    }

    return true;
}

/* gripper.cpp */
// #include "gripper_controls/gripper.h"

// // Dynamixel
// #include "dynamixel_workbench_msgs/DynamixelCommand.h"
// #include "dynamixel_workbench_msgs/DynamixelStateList.h"
// #include "dynamixel_workbench_msgs/DynamixelState.h"

// #define DXL_LEFT 1
// #define DXL_RIGHT 2
// #define ADDRESS "Goal_Position"

// ros::ServiceClient goal_dynamixel_command_client_;

// Gripper::Gripper(ros::NodeHandle& nh_) : node_handle(nh_) {
//     // Initialize the serviceClient.
//     goal_dynamixel_command_client_ = nh_.serviceClient<dynamixel_workbench_msgs::DynamixelCommand>("dynamixel_workbench/dynamixel_command");
    
// }

// bool Gripper::open() {
//     // Set the variables to open the gripper.
//     dynamixel_workbench_msgs::DynamixelCommand open;
//     open.request.id_1 = DXL_LEFT;
//     open.request.id_2 = DXL_RIGHT;
//     open.request.addr_name_1 = ADDRESS;
//     open.request.addr_name_2 = ADDRESS;
//     open.request.value_1 = 300;
//     open.request.value_2 = 730;

//     // Call dynamixel service to open the gripper.
//     // If the call was successful -> "Gripper Opened" otherwise, "Failed to Open Gripper".
//     if (goal_dynamixel_command_client_.call(open)) 

//         ROS_INFO("Gripper Released");
//     else 
//         ROS_ERROR("Gripper is Fucked");
    
//     return true; // Return true if the command was successful; otherwise, return false.
// }


// bool Gripper::release() {
//     // Set the variables to release a object from the gripper.
//     dynamixel_workbench_msgs::DynamixelCommand release;
//     release.request.id_1 = DXL_LEFT;
//     release.request.id_2 = DXL_RIGHT;
//     release.request.addr_name_1 = ADDRESS;
//     release.request.addr_name_2 = ADDRESS;
//     release.request.value_1 = 460;
//     release.request.value_2 = 564;

//     // Call dynamixel service to release the gripper.
//     // If the call was successful -> "Gripper Released" otherwise, "Failed to Released Gripper".
//     if (goal_dynamixel_command_client_.call(release)) 
    
//         ROS_INFO("Gripper Released");
//     else 
//         ROS_ERROR("Failed to Released Gripper");


//     return true; // Return true if the command was successful; otherwise, return false.
// }

// bool Gripper::closeGripper(const std::string object_name) 
// {
//     if (object_name == "F20_20_B" || object_name == "F20_20_G" || 
//        object_name == "M20_100" || object_name == "Axis" || object_name == "Wrench" 
//        || object_name == "AllenKey" || object_name == "Axis2" 
//        || object_name == "Drill" || object_name == "Screwdriver" 
//        || object_name == "Housing " || object_name == "Spacer" || object_name == "Bearing")
//       close();
//     else
//       closeHalf();
// }


// bool Gripper::close() {
//     // Set the variables to close the gripper.
//     dynamixel_workbench_msgs::DynamixelCommand close;
//     close.request.id_1 = DXL_LEFT;
//     close.request.id_2 = DXL_RIGHT;
//     close.request.addr_name_1 = ADDRESS;
//     close.request.addr_name_2 = ADDRESS;
//     close.request.value_1 = 548;
//     close.request.value_2 = 476;

//     // Call dynamixel service to close the gripper.
//     // If the call was successful -> "Gripper Closed" otherwise, "Failed to Close Gripper".
//     if (goal_dynamixel_command_client_.call(close)) 

//         ROS_INFO("Gripper close");
//     else 
//         ROS_ERROR("Failed to Close Gripper");

//     return true; // Return true if the command was successful; otherwise, return false.
// }

// bool Gripper::closeHalf() {
//     // Set the variables to close the gripper half way.
//     dynamixel_workbench_msgs::DynamixelCommand close_half;
//     close_half.request.id_1 = DXL_LEFT;
//     close_half.request.id_2 = DXL_RIGHT;
//     close_half.request.addr_name_1 = ADDRESS;
//     close_half.request.addr_name_2 = ADDRESS;
//     close_half.request.value_1 = 524;
//     close_half.request.value_2 = 500;

//     // Call dynamixel service to close the gripper half way.
//     // If the call was successful -> "Gripper Closed Half Way" otherwise, "Failed to Close Gripper Half Way".
//     if (goal_dynamixel_command_client_.call(close_half))

//         ROS_INFO("Gripper close_half");
//     else 
//         ROS_INFO("Failed to Close Gripper Half Way");

//     return true; // Return true if the command was successful; otherwise, return false.
// }

// bool Gripper::closeLight() {
//     // Set the variables to close the gripper half way.
//     dynamixel_workbench_msgs::DynamixelCommand close_light;
//     close_light.request.id_1 = DXL_LEFT;
//     close_light.request.id_2 = DXL_RIGHT;
//     close_light.request.addr_name_1 = ADDRESS;
//     close_light.request.addr_name_2 = ADDRESS;
//     close_light.request.value_1 = 519;
//     close_light.request.value_2 = 505;

//     // Call dynamixel service to close the gripper half way.
//     // If the call was successful -> "Gripper Closed Half Way" otherwise, "Failed to Close Gripper Half Way".
//     if (goal_dynamixel_command_client_.call(close_light))

//         ROS_INFO("Gripper close_light");
//     else 
//         ROS_INFO("Failed to Close Gripper Half Way");

//     return true; // Return true if the command was successful; otherwise, return false.
// }

// bool Gripper::sweepLeft() {
//     // Set the variables to close the gripper half way.
//     dynamixel_workbench_msgs::DynamixelCommand sweep_left;
//     sweep_left.request.id_1 = DXL_LEFT;
//     sweep_left.request.id_2 = DXL_RIGHT;
//     sweep_left.request.addr_name_1 = ADDRESS;
//     sweep_left.request.addr_name_2 = ADDRESS;
//     sweep_left.request.value_1 = 434;
//     sweep_left.request.value_2 = 470;

//     // Call dynamixel service to close the gripper half way.
//     // If the call was successful -> "Gripper Closed Half Way" otherwise, "Failed to Close Gripper Half Way".
//     if (goal_dynamixel_command_client_.call(sweep_left))

//         ROS_INFO("Gripper sweep_left");
//     else 
//         ROS_INFO("Failed to Close Gripper Half Way");

//     return true; // Return true if the command was successful; otherwise, return false.
// }

// bool Gripper::sweepRight() {
//     // Set the variables to close the gripper half way.
//     dynamixel_workbench_msgs::DynamixelCommand sweep_right;
//     sweep_right.request.id_1 = DXL_LEFT;
//     sweep_right.request.id_2 = DXL_RIGHT;
//     sweep_right.request.addr_name_1 = ADDRESS;
//     sweep_right.request.addr_name_2 = ADDRESS;
//     sweep_right.request.value_1 = 554;
//     sweep_right.request.value_2 = 590;

//     // Call dynamixel service to close the gripper half way.
//     // If the call was successful -> "Gripper Closed Half Way" otherwise, "Failed to Close Gripper Half Way".
//     if (goal_dynamixel_command_client_.call(sweep_right))

//         ROS_INFO("Gripper sweep_right");
//     else 
//         ROS_INFO("Failed to Close Gripper Half Way");

//     return true; // Return true if the command was successful; otherwise, return false.
// }
