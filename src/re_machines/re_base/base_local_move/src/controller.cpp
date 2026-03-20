#include <ros/ros.h>
#include <iostream>
#include <assert.h>

#include <actionlib/client/simple_action_client.h>
#include <base_local_move/BaseAction.h>
#include <base_local_move/ControllerConfig.h>
#include "dynamic_reconfigure/server.h"

#include <aricc_utils/geometry_utils.h>
#include <geometry_msgs/Pose2D.h>

#define ANSI_COLOR_GREEN "\x1b[32m"
#define ANSI_COLOR_RESET "\x1b[0m"

class YoubotBaseLocalMoveController
{
  public:
    typedef actionlib::SimpleActionClient<base_local_move::BaseAction> ActionClient;
    typedef base_local_move::ControllerConfig Config;

    YoubotBaseLocalMoveController(): pnh_("~"), rate_(5)
    {
      client_.reset(new ActionClient("base_local_move_server", true));

      if (!client_->waitForServer(ros::Duration(5.0)))
      {
        ROS_ERROR("base_local_move_server is not excuting!");
      }

      srv_ = boost::make_shared <dynamic_reconfigure::Server<Config> > (pnh_);
      dynamic_reconfigure::Server<Config>::CallbackType f;
      f= boost::bind (&YoubotBaseLocalMoveController::configCallback, this, _1, _2);
      srv_->setCallback(f);

      pnh_.param<double>("x", dest_.x, 5);
      pnh_.param<double>("y", dest_.y, 5);
      double angle;
      pnh_.param<double>("theta", angle, 5);

      dest_.theta = aricc_utils::deg2Rad(angle);

      ROS_INFO(ANSI_COLOR_GREEN "%s: Initialised" ANSI_COLOR_RESET, ros::this_node::getName().c_str());
    }

    ~YoubotBaseLocalMoveController() {}

    void spin(){
      ros::Rate r(rate_);
      while (pnh_.ok())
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

    uint16_t timeout_;
    geometry_msgs::Pose2D dest_;

    void configCallback(Config &config, uint32_t level)
    {
      //boost::mutex::scoped_lock lock(mutex_);
      dest_.x = config.x;
      dest_.y = config.y;
      dest_.theta = aricc_utils::deg2Rad(config.theta);
      timeout_ = static_cast<uint16_t>(config.timeout);
      moveBase();
    }

    void moveBase()
    {
      base_local_move::BaseGoal goal;
      goal.timeout = timeout_;
      goal.destination = dest_;
      client_->sendGoal(goal);
    }
};

int main(int argc, char **argv)
{
  ros::init(argc, argv, "base_local_move_controller");
  YoubotBaseLocalMoveController rt_;
  rt_.spin();
  return 0;
}
