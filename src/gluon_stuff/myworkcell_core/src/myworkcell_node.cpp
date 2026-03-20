// #include <ros/ros.h>
// #include <myworkcell_core/LocalizePart.h>
// #include <moveit/move_group_interface/move_group_interface.h>
// #include <moveit/robot_model_loader/robot_model_loader.h>
// #include <moveit/robot_model/robot_model.h>
// #include <moveit/robot_state/robot_state.h>
// #include "dynamixel_workbench_msgs/DynamixelCommand.h"
// #include "dynamixel_workbench_msgs/DynamixelStateList.h"
// #include "dynamixel_workbench_msgs/DynamixelState.h"
// #include <gripper_controls/gripper.h>
// #include "pick_and_place_control/pick_and_place.h"
// #include <opencv2/core/core.hpp>
// #include <sensor_msgs/CameraInfo.h>
// #include "aricc_2d_vision/rotate_object_detection.h"
// #include "aricc_utils/geometry_utils.h"
// #define _USE_MATH_DEFINES
// #include <cmath>
// #define DXL_LEFT 1
// #define DXL_RIGHT 2
// #define ADDRESS "Goal_Position"


// // class ScanNPlan
// // {
// // public:
// //   ScanNPlan(ros::NodeHandle& nh) : nh_(nh), gripper(nh)
// //   {
// //     vision_client_ = nh.serviceClient<myworkcell_core::LocalizePart>("localize_part");
// //   }

// //   void start(const std::string& base_frame)
// //   {
// //     ROS_INFO("Attempting to localize part");

// //     double z_offset_above_object = getParameter("z_offset_above_object", 0.2);
// //     double z_offset_on_object = getParameter("z_offset_on_object", 0.1);

// //     // Localize the part
// //     ros::Duration(1.0).sleep();
// //     myworkcell_core::LocalizePart srv;
// //     srv.request.base_frame = base_frame;

// //     ROS_INFO_STREAM("Requesting pose in base frame: " << base_frame);

// //     if (!vision_client_.call(srv))
// //     {
// //       ROS_ERROR("Could not localize part");
// //       return;
// //     }
// //     ROS_INFO_STREAM("Part localized: " << srv.response);

// //     geometry_msgs::Pose move_target = srv.response.pose;

// //     move_target.position.z = z_offset_above_object;
// //     move_target.position.x -=0.005; // + is move up , - is go down
// //     move_target.position.y -= 0.005; // - is going right , + is going left

// //     ROS_INFO_STREAM("move_target: " << move_target);
// //     moveit::planning_interface::MoveGroupInterface move_group("gluon_arm");
// //     move_group.setGoalJointTolerance(0.001);

// //     gripper.open();
// //     // Plan for the robot to move to the part
// //     move_group.setPlanningTime(10);
// //     move_group.setPoseReferenceFrame(base_frame);
// //     move_group.setPoseTarget(move_target);
// //     move_group.move();

// //     move_target.position.z = z_offset_on_object;


// //     move_group.setPoseTarget(move_target);
// //     move_group.move();

// //     // Additional actions...

// //     gripper.closeHalf();

// //     move_group.setNamedTarget("look_table_pose1");
// //     move_group.move();
// //     move_group.setNamedTarget("approach_tray");
// //     move_group.move();
// //     move_group.setNamedTarget("approach_tray_three");
// //     move_group.move();
// //     move_group.setNamedTarget("tray_three");
// //     move_group.move();

// //   gripper.open();

// //     ROS_INFO("Arm is moving to look_table_pose1 position");

// //     move_group.setNamedTarget("approach_tray_three");
// //     move_group.move();
// //     move_group.setNamedTarget("approach_tray");
// //     move_group.move();
// //     move_group.setNamedTarget("look_table_pose1");
// //     move_group.move();
// //   }

// // private:
// //   ros::ServiceClient vision_client_;
// //   ros::NodeHandle nh_;
// //   Gripper gripper;

// //   double getParameter(const std::string& param_name, double default_value)
// //   {
// //     double param_value;
// //     if (!nh_.getParam(param_name, param_value)) {
// //       ROS_WARN("Parameter '%s' not found. Using default value.", param_name.c_str());
// //       param_value = default_value;
// //     }
// //     return param_value;
// //   }
// // };

// // int main(int argc, char** argv)
// // {
// //   ros::init(argc, argv, "myworkcell_node");
// //   ros::NodeHandle nh;
// //   ros::NodeHandle private_node_handle("~");
// //   ros::AsyncSpinner async_spinner(1);
// //   async_spinner.start();
// //   ROS_INFO("ScanNPlan node has been initialized");
// //   ScanNPlan app(nh);
// //   std::string base_frame;
// //   private_node_handle.param<std::string>("base_frame", base_frame, "world");
// //   ros::Duration(0.5).sleep();
// //   app.start(base_frame);
// //   ros::waitForShutdown();
// // }

// // 
// int main(int argc, char** argv)
// {
//     ros::init(argc, argv, "myworkcell_node");
//     ros::NodeHandle nh;
//     ros::AsyncSpinner async_spinner(1);
//     async_spinner.start();
//     PickAndPlace pick_and_place(nh);
//     // Define the loop rate (e.g., 1 Hz)
//     // ros::spinOnce();  // Process callbacks
//     ros::Duration(5.0).sleep();  // Introduce a 10-second delay
//     pick_and_place.transformation();  // Run transformation
//     pick_and_place.moveit();  // Run MoveIt

//     ros::waitForShutdown();
//     return 0;
// }

// #include <ros/ros.h>
// #include <tf2_ros/transform_listener.h>
// #include <geometry_msgs/TransformStamped.h>
// #include <gripper_controls/gripper.h>
// #include <moveit/move_group_interface/move_group_interface.h>
// #include <moveit/robot_model_loader/robot_model_loader.h>

// int main(int argc, char** argv)
// {
//     ros::init(argc, argv, "transform_listener");
//     ros::NodeHandle node;
//     tf2_ros::Buffer tfBuffer;
//     tf2_ros::TransformListener tfListener(tfBuffer);
//     geometry_msgs::Pose move_target;
//     ros::AsyncSpinner async_spinner(1);
//     async_spinner.start();
//     ros::Rate rate(1.0);
//     geometry_msgs::TransformStamped transformStamped;

//     Gripper gripper(node);
//     moveit::planning_interface::MoveGroupInterface arm_group("gluon_arm");

//     try
//     {
//         gripper.openWide();
//         bool object_detected = false;

//         // Loop until the object is detected
//         while (ros::ok() && !object_detected)
//         {
//             try
//             {
//                 transformStamped = tfBuffer.lookupTransform("base_link1", "S40_40_G", ros::Time(0));
//                 object_detected = true;  // Object detected
//             }
//             catch (tf2::TransformException &ex)
//             {
//                 ROS_WARN("Waiting for object: %s", ex.what());
//             }
//             rate.sleep();
//         }

//         // Proceed with the rest of the logic once the object is detected
//         ROS_INFO("Transform from 'base_link1' to 'S40_40_G':");
//         ROS_INFO("Translation: [%f, %f, %f]",
//                  transformStamped.transform.translation.x,
//                  transformStamped.transform.translation.y,
//                  transformStamped.transform.translation.z);
//         ROS_INFO("Rotation: [%f, %f, %f, %f]",
//                  transformStamped.transform.rotation.x,
//                  transformStamped.transform.rotation.y,
//                  transformStamped.transform.rotation.z,
//                  transformStamped.transform.rotation.w);

//         move_target.position.x = transformStamped.transform.translation.x + 0.03;
//         move_target.position.y = transformStamped.transform.translation.y;
//         move_target.position.z = 0.10;
//         move_target.orientation.x = transformStamped.transform.rotation.x;
//         move_target.orientation.y = transformStamped.transform.rotation.y;
//         move_target.orientation.z = transformStamped.transform.rotation.z;
//         move_target.orientation.w = transformStamped.transform.rotation.w;

//         arm_group.setGoalJointTolerance(0.005);
//         arm_group.setMaxAccelerationScalingFactor(1.0);
//         arm_group.setMaxVelocityScalingFactor(1.0);
//         arm_group.setPlanningTime(10);
//         arm_group.setPoseReferenceFrame("base_link1");

//         // Get the current state of the robot
//         moveit::core::RobotStatePtr current_state = arm_group.getCurrentState();
//         if (!current_state)
//         {
//             ROS_ERROR("Failed to get current state");
//             return 1;
//         }

//         arm_group.setStartState(*current_state);

//         // // proved working
//         // arm_group.setPoseTarget(move_target);
//         // arm_group.move();
//         ROS_INFO_STREAM(move_target);
//         ROS_INFO("_____________________________________________");
//         ROS_INFO_STREAM(*current_state);

//         // Possible Solutions
//         // current_state->setToDefaultValues();
//         // std::vector<double> seed_state(6,0.0);
//         // Get the joint model group
//         const robot_state::JointModelGroup* joint_model_group = current_state->getJointModelGroup("gluon_arm");

//         // Get the current joint values to use as a seed
//         std::vector<double> seed_state;
//         current_state->copyJointGroupPositions(joint_model_group, seed_state);

//         // Perform IK to find joint values for the desired pose
//         bool found_ik = current_state->setFromIK(
//             joint_model_group, 
//             move_target, 
//             "6_Link", 
//             20,    // Number of attempts
//             0.5   // Timeout in seconds
//         );

//         //Perform IK to find joint values for the desired pose
//         // bool found_ik = current_state->setFromIK(current_state->getJointModelGroup("gluon_arm"), move_target, "6_Link", 20, 10.0);
//         ROS_INFO_STREAM(found_ik);

//         if (found_ik)
//         {
//             ROS_INFO("IK solution found");
//             arm_group.setJointValueTarget(*current_state);
//         }
//         else
//         {
//             ROS_WARN("IK solution not found for the desired 3D coordinates");
//             return 1;
//         }

//         // Plan a trajectory to the target pose
//         moveit::planning_interface::MoveGroupInterface::Plan plan;
//         bool success = (arm_group.plan(plan) == moveit::planning_interface::MoveItErrorCode::SUCCESS);

//         // Execute the planned trajectory if successful
//         if (success)
//         {
//             ROS_INFO("Plan found. Executing...");
//             arm_group.execute(plan);
//         }
//         else
//         {
//             ROS_WARN("Failed to plan a trajectory.");
//             return 1;
//         }

//         ros::Duration(1.0).sleep();  // Sleep for 1 second to simulate waiting
//     }
//     catch (tf2::TransformException &ex)
//     {
//         ROS_WARN("%s", ex.what());
//     }

//     ros::waitForShutdown();
//     return 0;
// }



// #include <ros/ros.h>
// #include <tf2_ros/transform_listener.h>
// #include <geometry_msgs/TransformStamped.h>
// #include <gripper_controls/gripper.h>
// #include <moveit/move_group_interface/move_group_interface.h>
// #include <moveit/robot_model_loader/robot_model_loader.h>
// #include <moveit/robot_state/robot_state.h>
// #include <sstream>

// // Define the custom IK callback function
// bool ikCallbackFn(const robot_state::RobotState* state, const robot_state::JointModelGroup* group, const double* ik_solution) {
//     // Print the IK solution for debugging
//     std::vector<double> joint_values;
//     state->copyJointGroupPositions(group, joint_values);
//     std::stringstream ss;
//     ss << "IK Solution: ";
//     for (size_t i = 0; i < joint_values.size(); ++i) {
//         ss << joint_values[i];
//         if (i != joint_values.size() - 1) {
//             ss << ", ";
//         }
//     }
//     ROS_INFO_STREAM(ss.str());
//     return true;  // Always accept the IK solution for debugging purposes
// }

// int main(int argc, char** argv)
// {
//     ros::init(argc, argv, "transform_listener");
//     ros::NodeHandle node;
//     tf2_ros::Buffer tfBuffer;
//     tf2_ros::TransformListener tfListener(tfBuffer);
//     geometry_msgs::Pose move_target;
//     ros::AsyncSpinner async_spinner(1);
//     async_spinner.start();
//     ros::Rate rate(1.0);
//     geometry_msgs::TransformStamped transformStamped;

//     Gripper gripper(node);
//     moveit::planning_interface::MoveGroupInterface arm_group("gluon_arm");

//     try
//     {
//         gripper.openWide();
//         bool object_detected = false;

//         // Loop until the object is detected
//         while (ros::ok() && !object_detected)
//         {
//             try
//             {
//                 transformStamped = tfBuffer.lookupTransform("base_link1", "S40_40_G", ros::Time(0));
//                 object_detected = true;  // Object detected
//             }
//             catch (tf2::TransformException &ex)
//             {
//                 ROS_WARN("Waiting for object: %s", ex.what());
//             }
//             rate.sleep();
//         }

//         // Set up the target pose
//         move_target.position.x = transformStamped.transform.translation.x + 0.03;
//         move_target.position.y = transformStamped.transform.translation.y;
//         move_target.position.z = 0.10;
//         move_target.orientation = transformStamped.transform.rotation;

//         arm_group.setGoalJointTolerance(0.005);
//         arm_group.setMaxAccelerationScalingFactor(1.0);
//         arm_group.setMaxVelocityScalingFactor(1.0);
//         arm_group.setPlanningTime(10);
//         arm_group.setPoseReferenceFrame("base_link1");

//         // Get the current state of the robot
//         moveit::core::RobotStatePtr current_state = arm_group.getCurrentState();
//         if (!current_state)
//         {
//             ROS_ERROR("Failed to get current state");
//             return 1;
//         }


//         // Get the joint model group
//         const robot_state::JointModelGroup* joint_model_group = current_state->getJointModelGroup("gluon_arm");
//         // Reset the robot state to default values
//         current_state->setToDefaultValues(joint_model_group,"new_look_table_pose");

//         // Print the target pose and initial state for debugging
//         ROS_INFO_STREAM("Target Pose: " << move_target);
//         ROS_INFO_STREAM("Initial State: " << *current_state);

//         // Perform IK to find joint values for the desired pose
//         bool found_ik = current_state->setFromIK(
//             joint_model_group, 
//             move_target, 
//             "6_Link", 
//             100,  // Number of attempts
//             1.0,  // Timeout in seconds
//             ikCallbackFn
//         );

//         if (found_ik)
//         {
//             ROS_INFO("IK solution found");
            
//             // Get the IK solution
//             std::vector<double> ik_solution;
//             current_state->copyJointGroupPositions(joint_model_group, ik_solution);
            
//             // Print the IK solution
//             std::stringstream ss;
//             ss << "IK Solution: ";
//             for (size_t i = 0; i < ik_solution.size(); ++i)
//             {
//                 ss << ik_solution[i];
//                 if (i != ik_solution.size() - 1)
//                 {
//                     ss << ", ";
//                 }
//             }
//             ROS_INFO_STREAM(ss.str());

//             arm_group.setJointValueTarget(ik_solution);
//         }
//         else
//         {
//             ROS_WARN("IK solution not found for the desired 3D coordinates");
//             return 1;
//         }

//         // Plan and execute
//         moveit::planning_interface::MoveGroupInterface::Plan plan;
//         bool success = (arm_group.plan(plan) == moveit::planning_interface::MoveItErrorCode::SUCCESS);

//         if (success)
//         {
//             ROS_INFO("Plan found. Executing...");
//             arm_group.execute(plan);
//         }
//         else
//         {
//             ROS_WARN("Failed to plan a trajectory.");
//             return 1;
//         }

//         ros::Duration(1.0).sleep();
//     }
//     catch (tf2::TransformException &ex)
//     {
//         ROS_WARN("%s", ex.what());
//     }

//     ros::waitForShutdown();
//     return 0;
// }


// #include <ros/ros.h>
// #include <moveit/move_group_interface/move_group_interface.h>
// #include <moveit/planning_scene_interface/planning_scene_interface.h>
// #include <moveit/robot_state/conversions.h>
// #include <geometric_shapes/shape_operations.h>
// #include <tf2_ros/transform_listener.h>

// int main(int argc, char** argv)
// {
//     ros::init(argc, argv, "ik_test");
//     ros::NodeHandle node_handle;
//     ros::AsyncSpinner spinner(1);
//     tf2_ros::Buffer tfBuffer;
//     tf2_ros::TransformListener tfListener(tfBuffer);
//     spinner.start();
//     ros::Rate rate(1.0);

//     // Setup
//     static const std::string PLANNING_GROUP = "gluon_arm";
//     moveit::planning_interface::MoveGroupInterface move_group(PLANNING_GROUP);
//     moveit::planning_interface::PlanningSceneInterface planning_scene_interface;
//     geometry_msgs::TransformStamped transformStamped;

//     // Get Current State
//     moveit::core::RobotStatePtr current_state = move_group.getCurrentState();
//     bool object_detected = false;

//     while (ros::ok() && !object_detected)
//         {
//             try
//             {
//                 transformStamped = tfBuffer.lookupTransform("base_link1", "S40_40_G", ros::Time(0));
//                 object_detected = true;  // Object detected
//             }
//             catch (tf2::TransformException &ex)
//             {
//                 ROS_WARN("Waiting for object: %s", ex.what());
//             }
//             rate.sleep();
//         }

//     // Set target pose
//     geometry_msgs::Pose target_pose;
//     target_pose.position.x = transformStamped.transform.translation.x + 0.03;
//         target_pose.position.y = transformStamped.transform.translation.y;
//         target_pose.position.z = 0.40;
//         target_pose.orientation = transformStamped.transform.rotation;

//     // Print target pose for debugging
//     ROS_INFO_STREAM("Target Pose: " << target_pose);

//     // Now try direct IK solving
//     const robot_state::JointModelGroup* joint_model_group = current_state->getJointModelGroup(PLANNING_GROUP);

//     // Use fixed values for attempts and timeout
//     int attempts = 100;  // Number of attempts
//     double timeout = 5.0;  // Timeout in seconds

//     bool found_ik = current_state->setFromIK(joint_model_group, target_pose, "6_Link", attempts, timeout);

//     if (found_ik)
//     {
//         ROS_INFO("IK solution found directly!");
//         std::vector<double> ik_solution;
//         current_state->copyJointGroupPositions(joint_model_group, ik_solution);
        
//         ROS_INFO("Direct IK Solution:");
//         for (size_t i = 0; i < ik_solution.size(); ++i)
//         {
//             ROS_INFO("Joint %zu: %f", i, ik_solution[i]);
//         }

//         // Set the joint values to the IK solution
//         move_group.setJointValueTarget(ik_solution);

//         // Plan and execute
//         moveit::planning_interface::MoveGroupInterface::Plan plan;
//         bool success = (move_group.plan(plan) == moveit::planning_interface::MoveItErrorCode::SUCCESS);

//         if (success)
//         {
//             ROS_INFO("Plan found. Executing...");
//             move_group.execute(plan);
//         }
//         else
//         {
//             ROS_WARN("Failed to plan a trajectory.");
//             return 1;
//         }
//     }
//     else
//     {
//         ROS_ERROR("Failed to find IK solution directly!");
//         return 1;
//     }

//     ros::shutdown();
//     return 0;
// }

#include <ros/ros.h>
#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit/planning_scene_interface/planning_scene_interface.h>
#include <moveit/robot_state/conversions.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <moveit_visual_tools/moveit_visual_tools.h>

// Function to check if a solution is within joint limits
bool isWithinJointLimits(const std::vector<double>& solution, const robot_state::JointModelGroup* joint_model_group) {
    for (size_t i = 0; i < solution.size(); ++i) {
        const robot_model::JointModel* joint = joint_model_group->getJointModel(joint_model_group->getVariableNames()[i]);
        const robot_model::VariableBounds& bounds = joint->getVariableBounds()[0];
        if (solution[i] < bounds.min_position_ || solution[i] > bounds.max_position_) {
            ROS_WARN("Joint %zu is out of limits: %f", i, solution[i]);
            return false;
        }
    }
    return true;
}

int main(int argc, char** argv)
{
    ros::init(argc, argv, "ik_test");
    ros::NodeHandle node_handle;
    ros::AsyncSpinner spinner(1);
    spinner.start();

    static const std::string PLANNING_GROUP = "gluon_arm";
    moveit::planning_interface::MoveGroupInterface move_group(PLANNING_GROUP);
    moveit::planning_interface::PlanningSceneInterface planning_scene_interface;

    moveit_visual_tools::MoveItVisualTools visual_tools("base_link");
    visual_tools.deleteAllMarkers();

    moveit::core::RobotStatePtr current_state = move_group.getCurrentState();
    const robot_state::JointModelGroup* joint_model_group = current_state->getJointModelGroup(PLANNING_GROUP);

    // Set target pose
    geometry_msgs::Pose target_pose;
    target_pose.orientation.x = 0.11;
    target_pose.orientation.y = 0.68;
    target_pose.orientation.z = -0.10;
    target_pose.orientation.w = 0.708;
    target_pose.position.x = 0.28;
    target_pose.position.y = -0.06;
    target_pose.position.z = 0.2;

    ROS_INFO_STREAM("Target Pose: " << target_pose);
    visual_tools.publishAxisLabeled(target_pose, "target_pose");
    visual_tools.trigger();

    // Strategy 1: Relaxed IK
    ROS_INFO("Trying Relaxed IK...");
    move_group.setGoalPositionTolerance(0.01);  // 1cm
    move_group.setGoalOrientationTolerance(0.1);  // ~5.7 degrees

    // Strategy 2: Position-only IK
    ROS_INFO("Trying Position-only IK...");
    geometry_msgs::PoseStamped current_pose = move_group.getCurrentPose();
    geometry_msgs::Pose position_only_pose = target_pose;
    position_only_pose.orientation = current_pose.pose.orientation;

    // Strategy 3: Incremental Approach
    ROS_INFO("Trying Incremental Approach...");
    std::vector<geometry_msgs::Pose> waypoints;
    waypoints.push_back(current_pose.pose);
    waypoints.push_back(position_only_pose);
    waypoints.push_back(target_pose);

    moveit_msgs::RobotTrajectory trajectory;
    const double jump_threshold = 0.0;
    const double eef_step = 0.01;
    double fraction = move_group.computeCartesianPath(waypoints, eef_step, jump_threshold, trajectory);

    if (fraction == 1.0)
    {
        ROS_INFO("Cartesian path computed successfully. Planning and executing...");
        moveit::planning_interface::MoveGroupInterface::Plan plan;
        plan.trajectory_ = trajectory;
        move_group.execute(plan);
    }
    else
    {
        ROS_WARN("Cartesian path computation failed with %f fraction.", fraction);
    }

    // If all strategies fail, you might want to consider using a custom IK solver like TRAC-IK
    // This would require additional setup and is not included in this example

    ros::shutdown();
    return 0;
}