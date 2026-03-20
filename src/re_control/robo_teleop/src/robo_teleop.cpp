#include <actionlib/client/simple_action_client.h>

#include "ros/ros.h"

#include <sensor_msgs/Joy.h>

#include <geometry_msgs/Twist.h>

#include <std_srvs/Empty.h>

#include <std_msgs/Bool.h>

#include <iostream>

#include <assert.h>

#include <cstdlib> // For system() function, added by Kovan

class RoboTeleop {
  public:
    RoboTeleop(): nh_("~"), rate_(5), base_power_on_(true) {}

    ~RoboTeleop() {
      pub_vel_.shutdown();
      sub_joy_.shutdown();
    }

    bool init() {
      loadParams();

      pub_vel_ = nh_.advertise < geometry_msgs::Twist > ("/cmd_vel", 1, true);
      sub_joy_ = nh_.subscribe("/joy", 1, & RoboTeleop::joyCallback, this);

      client_base_power_on_ = nh_.serviceClient < std_srvs::Empty > ("/base/switchOnMotors");
      client_base_power_off_ = nh_.serviceClient < std_srvs::Empty > ("/base/switchOffMotors");
      
      return true;
    }

    void spin() {
      ros::Rate loop_rate(rate_);
      while (nh_.ok()) {
        ros::spinOnce();
        loop_rate.sleep();
      }
    }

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
    //int enable_button_;
    double scale_linear_;
    double scale_angular_;

    std::map<int, std::string> button_to_command_; // added by Kovan

    void loadParams() {
      nh_.param < int > ("axis_linear_x", axis_linear_x_, 1);
      nh_.param < int > ("axis_linear_y", axis_linear_y_, 0);
      nh_.param < int > ("axis_angular", axis_angular_, 2);
      nh_.param < double > ("scale_linear", scale_linear_, 0.5);
      nh_.param < double > ("scale_angular", scale_angular_, 0.7);
      //nh_.param < int > ("enable_button", enable_button_, 5); // Set the enable button (default to RB)

      // Load button-to-command_ mappings from launch file parameters
      // Add more mappings for other buttons (more terminal commands) as needed, added by Kovan 
      nh_.getParam("button_x", button_to_command_[0]);
      nh_.getParam("button_a", button_to_command_[1]);
      nh_.getParam("button_b", button_to_command_[2]);
      nh_.getParam("button_y", button_to_command_[3]);
      nh_.getParam("button_LB", button_to_command_[4]);
      nh_.getParam("button_RB", button_to_command_[5]);
      nh_.getParam("button_LT", button_to_command_[6]);
      nh_.getParam("button_RT", button_to_command_[7]);

    }

    void moveBase(double axis_x, double axis_y, double axis_angular) {
      geometry_msgs::Twist msg_vel;
      msg_vel.linear.x = axis_x * scale_linear_;
      msg_vel.linear.y = axis_y * scale_linear_;
      msg_vel.angular.z = axis_angular * scale_angular_;

      ROS_INFO("X is %f, Y is %f, Z is %f", msg_vel.linear.x, msg_vel.linear.y, msg_vel.angular.z);
      pub_vel_.publish(msg_vel);
    }

    void switchBasePower() {
      std_srvs::Empty srv;
      if (base_power_on_) {
        //ROS_INFO("Switch off base");
        if (client_base_power_off_.call(srv)) base_power_on_ = false;
      } else {
        //ROS_INFO("Switch on base");
        if (client_base_power_on_.call(srv)) base_power_on_ = true;
      }
    }

    // Function added by Kovan
    void executeTerminalCommand(const std::string &command) {
      // Execute the terminal command using the system() function
      std::string full_command = "/bin/bash -i -c '" + command + "'";
      int result = std::system(full_command.c_str());

      if(result == 0) {
        ROS_INFO_STREAM("Executed terminal command: " << command);
      } else {
        ROS_INFO_STREAM("Failed to execute terminal command: " << command);
      }
    }

    void joyCallback(const sensor_msgs::JoyConstPtr &msg) {
      ros::Time now = ros::Time::now();

      if ((now - msg -> header.stamp).toSec() > 0.5) {
        ROS_WARN("robo_teleop: Joy msg received, but delayed %lf", (now - msg -> header.stamp).toSec());
        return;
      }

      if (msg -> axes.size() < 3) {
        ROS_ERROR("Too few joystick axes: %ld (expected more than 3)", msg -> axes.size());
        return;
      }

      // added by Kovan
      // Check if any mapped button is pressed and execute the corresponding terminal command
      for(const auto &button_command_pair : button_to_command_) {
        int button_index = button_command_pair.first;
        const std::string &command = button_command_pair.second;

        if((msg -> buttons.size() > button_index) && (msg -> buttons[button_index] == 1)) {
          executeTerminalCommand(command);
        }
      }

      if (msg -> buttons[4] == 1) {
        switchBasePower();
      }

      if (base_power_on_) {
        moveBase(msg -> axes[axis_linear_x_], msg -> axes[axis_linear_y_], msg -> axes[axis_angular_]);
      }
            // Check if the enable button is pressed
      // if (msg -> buttons[enable_button_] == 1) {
      //   if (base_power_on_) {
      //     moveBase(msg -> axes[axis_linear_x_], msg -> axes[axis_linear_y_], msg -> axes[axis_angular_]);
      //   }
      // }
    }
};

int main(int argc, char ** argv) {
  ros::init(argc, argv, "robo_teleop");
  RoboTeleop rt;
  if (!rt.init()) {
    ROS_ERROR("robo_teleop initialization error");
    return 0;
  }
  rt.spin();
  return 0;
}
