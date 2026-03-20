#include "ros/ros.h"
#include <atwork_commander_msgs/ObjectTask.h>
#include <atwork_commander_msgs/Transport.h>
#include <string>

bool message_printed = false;  // Flag to check if message has been printed

// Function to convert integer to string description
std::string getObjectDescription(int objectId) {
    switch (objectId) {
        case 11: return "F20_20_B";
        case 12: return "F20_20_G";
        case 13: return "S40_40_B";
        case 14: return "S40_40_G";
        case 15: return "M20_100";
        case 16: return "M20";
        case 17: return "M30";
        case 18: return "R20";
        case 20: return "Axis2";
        case 21: return "Bearing2";
        case 22: return "Housing";
        case 23: return "Motor2";
        case 24: return "Spacer";
        case 25: return "Screwdriver";
        case 26: return "Wrench";
        case 27: return "Drill";
        case 28: return "AllenKey";
        default: return "Unknown";
    }
}

// Function to convert integer to string description
std::string getContainerDescription(int containerId) {
    switch (containerId) {
        case 0: return "Table";
        case 40: return "CONTAINER_RED";
        case 41: return "CONTAINER_BLUE";
        case 50: return "F20_20_H";
        case 51: return "F20_20_V";
        case 52: return "F20_20_F";
        case 53: return "S40_40_H";
        case 54: return "S40_40_V";
        case 55: return "S40_40_F";
        case 56: return "M20_H";
        case 57: return "M20_V";
        case 58: return "M20_F";
        case 59: return "M20_100_H";
        case 60: return "M20_100_V";
        case 61: return "M20_100_F";
        case 62: return "M30_H";
        case 63: return "M30_V";
        case 64: return "M30_F";
        case 65: return "R20_H";
        case 66: return "R20_V";
        case 67: return "R20_F";
        default: return "Unknown";
    }
}

void taskCallback(const atwork_commander_msgs::ObjectTask::ConstPtr& msg)
{
    if (!message_printed){
        for (int i = 0; i < msg->subtasks.size(); i++){
            int objectId = msg->subtasks[i].object.object;
            int containerId = msg->subtasks[i].object.target;
            std::string objectName = getObjectDescription(objectId);  // Convert objectId to string using the switch
            std::string containerName = getContainerDescription(containerId);  // Convert containerId to string using the switch 

            ROS_INFO("Task Type: %s\n"
                    "Object Task Information:\n"
                    "  Object Number: %d (%s)\n"
                    "  Source: %s\n"
                    "  Destination: %s\n"
                    "  Container: %s\n"
                    "----------------------------------------",
                    msg->type.c_str(),
                    objectId,
                    objectName.c_str(),
                    msg->subtasks[i].source.c_str(),
                    msg->subtasks[i].destination.c_str(),
                    containerName.c_str());
            }
    message_printed = true;  // Set the flag to true after printing
    }
}

int main(int argc, char **argv)
{
    ros::init(argc, argv, "bag_reader");
    ros::NodeHandle n;

    ros::Subscriber sub = n.subscribe("atwork_commander/object_task", 1000, taskCallback);

    ros::spin();

    return 0;
}
