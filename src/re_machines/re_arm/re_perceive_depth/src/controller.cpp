#include <ros/ros.h>
#include <iostream>
#include <assert.h>

#include <actionlib/client/simple_action_client.h>
#include <re_perceive_depth/DepthAction.h>
#include <re_perceive_depth/ControllerConfig.h>
#include <dynamic_reconfigure/server.h>

#define ANSI_COLOR_GREEN "\x1b[32m"
#define ANSI_COLOR_RESET "\x1b[0m"

class PerceiveDepthController
{
  public:
   typedef actionlib::SimpleActionClient<re_perceive_depth::DepthAction> ActionClient;
   typedef re_perceive_depth::ControllerConfig Config;

   PerceiveDepthController() : pnh_("~")
   {
     client_.reset(new ActionClient("re_perceive_depth_server", true));

     if (!client_->waitForServer(ros::Duration(5.0)))
     {
       ROS_ERROR("re_perceive_depth_server is not executing!");
       return;
     }

     srv_ = boost::make_shared<dynamic_reconfigure::Server<Config>>(pnh_);
     dynamic_reconfigure::Server<Config>::CallbackType f;
     f = boost::bind(&PerceiveDepthController::configCallback, this, _1, _2);
     srv_->setCallback(f);

     pnh_.param<double>("depth_table_height", depth_table_height_, 0.10);
     pnh_.param<double>("object_detect_z", object_detect_z_, 0.408);

     ROS_INFO(ANSI_COLOR_GREEN "%s: Initialised" ANSI_COLOR_RESET, ros::this_node::getName().c_str());
   }

   ~PerceiveDepthController(void) {}

  private:
   ros::NodeHandle pnh_;

   boost::shared_ptr<ActionClient> client_;
   boost::shared_ptr<dynamic_reconfigure::Server<Config>> srv_;

   double timeout_;
   bool enable_shelf_;
   double depth_table_height_;
   double object_detect_z_;

   double table_height_;

   void configCallback(Config &config, uint32_t level)
   {
     timeout_ = config.timeout;
     enable_shelf_ = config.enable_shelf;
     depth_table_height_ = config.depth_table_height;
     object_detect_z_ = config.object_detect_z;
     if (config.run)
       perceiveDepth();
     config.run = false;
   }

   void perceiveDepth()
   {
     re_perceive_depth::DepthGoal goal;
     goal.timeout = timeout_;
     goal.enable_shelf = enable_shelf_;
     goal.table_height = depth_table_height_;
     goal.object_detect_z = object_detect_z_;
     client_->sendGoal(goal);
     ROS_INFO("Goal sent");

     if (client_->waitForResult())
     {
       actionlib::SimpleClientGoalState state = client_->getState();
       ROS_INFO("Action finished: %s", state.toString().c_str());
       double depth_table_height;
       depth_table_height = client_->getResult()->table_height;
       ROS_INFO("Table height: %f metres", depth_table_height);
     }
   }
};

int main(int argc, char **argv)
{
  ros::init(argc, argv, "re_perceive_depth_controller");
  PerceiveDepthController pd_controller;
  ros::Rate loop_rate(10.0);
  while (ros::ok())
  {
    loop_rate.sleep();
    ros::spinOnce();
  }
  return 0;
}
