#ifndef ROBOTELEOP_H_
#define ROBOTELEOP_H_

#include <iostream>
#include <assert.h>

#include "ros/ros.h"
#include <geometry_msgs/Twist.h>
#include <sensor_msgs/Joy.h>
#include <std_msgs/Bool.h>


#include "trajectory_msgs/JointTrajectory.h"
#include "brics_actuator/CartesianWrench.h"
#include <boost/units/io.hpp>
#include <boost/units/systems/angle/degrees.hpp>
#include <boost/units/conversion.hpp>
#include "brics_actuator/JointPositions.h"
#include <boost/units/systems/si/length.hpp>
#include <boost/units/systems/si/plane_angle.hpp>
#include <boost/units/io.hpp>
#include <boost/units/systems/angle/degrees.hpp>
#include <boost/units/conversion.hpp>
#include <control_msgs/FollowJointTrajectoryActionGoal.h>

class RoboTeleop{
  public:
  	RoboTeleop();
  	~RoboTeleop();
    bool init();
  	void spin();

  private:
    ros::NodeHandle nh_;
    ros::Publisher pub_vel_;
    ros::Subscriber sub_joy_;
    ros::ServiceClient client_base_power_on_;
    ros::ServiceClient client_base_power_off_;

    bool base_power_on_;
    unsigned int rate_;
    int axis_linear_x_;
    int axis_linear_y_;
    int axis_angular_;
    double scale_linear_;
    double scale_angular_;

    std::map<int, std::string> button_to_command_; // added by Kovan

  	void loadParams();
    void moveBase();
    void switchBasePower();
    void executeTerminalCommand(const std::string &command); // added by Kovan
  	void joyCallback(const sensor_msgs::JoyConstPtr &msg);
};


#endif /* JOYSTICKTELEOP_H_ */
