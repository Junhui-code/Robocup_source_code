#include <ros/ros.h>
#include <iostream>
#include <assert.h>

#include <actionlib/client/simple_action_client.h>
#include <base_alignment/BaseAction.h>
#include <base_alignment/ControllerConfig.h>
#include "dynamic_reconfigure/server.h"

#define ANSI_COLOR_GREEN "\x1b[32m"
#define ANSI_COLOR_RESET "\x1b[0m"

class YoubotBaseAlignmentController
{
  public:
    typedef actionlib::SimpleActionClient<base_alignment::BaseAction> ActionClient;
    typedef base_alignment::ControllerConfig Config;

    YoubotBaseAlignmentController() : pnh_("~"), rate_(5)
    {
      client_.reset(new ActionClient("base_alignment_server", true));

      if (!client_->waitForServer(ros::Duration(5.0)))
      {
        ROS_ERROR("base_alignment_server is not excuting");
      }

      srv_ = boost::make_shared <dynamic_reconfigure::Server<Config>>(pnh_);
      dynamic_reconfigure::Server<Config>::CallbackType f;
      f = boost::bind (&YoubotBaseAlignmentController::configCallback, this, _1, _2);
      srv_->setCallback(f);

      pnh_.param<double>("align_dist", dist_, 0.2);

      ROS_INFO(ANSI_COLOR_GREEN "%s: Initialised" ANSI_COLOR_RESET, ros::this_node::getName().c_str());
    }

    ~YoubotBaseAlignmentController() {}

    void spin()
    {
      ros::Rate r(rate_);
      while(pnh_.ok())
      {
        ros::spinOnce();
        r.sleep();
      }
    }

  private:
    ros::NodeHandle pnh_;

    boost::shared_ptr<ActionClient> client_;
    boost::shared_ptr<dynamic_reconfigure::Server<Config>> srv_;

    unsigned int rate_;

    double timeout_;
    double dist_;

    void configCallback(Config &config, uint32_t level)
    {
      timeout_ = config.timeout;
      //dist_ = config.distance;
      moveBase();
    }

    void moveBase()
    {
      base_alignment::BaseGoal goal;
      goal.timeout  = timeout_;
      goal.distance = dist_;
      client_->sendGoal(goal);
      if (client_->waitForResult())
      {
        actionlib::SimpleClientGoalState state = client_->getState();
        ROS_INFO("Action finished: %s", state.toString().c_str());
      }
    }
};

int main(int argc, char **argv)
{
  ros::init(argc, argv, "base_alignment_controller");
  YoubotBaseAlignmentController rt_;
  rt_.spin();
  return 0;
}
