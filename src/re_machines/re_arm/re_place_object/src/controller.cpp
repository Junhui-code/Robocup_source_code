#include <ros/ros.h>
#include <iostream>
#include <assert.h>

#include <actionlib/client/simple_action_client.h>
#include <re_place_object/UnloadAction.h>
#include <re_place_object/ControllerConfig.h>
#include "dynamic_reconfigure/server.h"

#define ANSI_COLOR_GREEN "\x1b[32m"
#define ANSI_COLOR_RESET "\x1b[0m"

class PlaceObjectController
{
  public:
   typedef actionlib::SimpleActionClient<re_place_object::UnloadAction> ActionClient;
   typedef re_place_object::ControllerConfig Config;

   PlaceObjectController() : pnh_("~")
   {
     client_.reset(new ActionClient("re_place_object_server", true));
     if (!client_->waitForServer(ros::Duration(5.0)))
     {
       ROS_ERROR("re_place_object_server is not executing!");
       return;
     }

     srv_ = boost::make_shared<dynamic_reconfigure::Server<Config>>(pnh_);
     dynamic_reconfigure::Server<Config>::CallbackType f;
     f = boost::bind(&PlaceObjectController::configCallback, this, _1, _2);
     srv_->setCallback(f);

     tray_state_.clear();
     tray_state_.resize(3);
     items_.clear();

     pnh_.param<double>("table_height", table_height_, 0.1);
     pnh_.param<std::string>("tray_1", tray_state_[0], "empty");
     pnh_.param<std::string>("tray_2", tray_state_[1], "empty");
     pnh_.param<std::string>("tray_3", tray_state_[2], "empty");

     std::string item;
     for (unsigned int i = 0; i < tray_state_.size(); ++i)
     {
       std::string item_list = "item_";
       unsigned int j = 0;
       j = i + 1;
       item_list += std::to_string(j);
       if (pnh_.getParam(item_list.c_str(), item))
       {
         items_.push_back(item);
         ROS_INFO("Added item: %s", item.c_str());
       }
     }

     std::string container;
     for (unsigned int i = 0; i < tray_state_.size(); ++i)
     {
       std::string item_list = "container_";
       unsigned int j = 0;
       j = i + 1;
       item_list += std::to_string(j);
       if (pnh_.getParam(item_list.c_str(), item))
       {
         containers_.push_back(item);
         ROS_INFO("Added container: %s", item.c_str());
       }
     }

     ROS_INFO(ANSI_COLOR_GREEN "%s: Initialised" ANSI_COLOR_RESET, ros::this_node::getName().c_str());
   }

   ~PlaceObjectController(void) {}

  private:
   ros::NodeHandle pnh_;

   boost::shared_ptr<ActionClient> client_;
   boost::shared_ptr<dynamic_reconfigure::Server<Config>> srv_;

   double timeout_;
   double table_height_;
   std::vector<std::string> items_;
   std::vector<std::string> containers_;
   std::vector<std::string> tray_state_;

   void configCallback(Config &config, uint32_t level)
   {
     timeout_ = config.timeout;
     if (config.run)
       placeObject();
     config.run = false;
   }

   void placeObject()
   {
     re_place_object::UnloadGoal goal;
     goal.timeout = timeout_;
     goal.table_height = table_height_;
     goal.items = items_;
     goal.containers = containers_;
     goal.tray_state = tray_state_;
     client_->sendGoal(goal);
     ROS_INFO("Goal sent");

     if (client_->waitForResult())
     {
       actionlib::SimpleClientGoalState state = client_->getState();
       ROS_INFO("Action finished: %s", state.toString().c_str());

       std::vector<std::string> tray;
       tray = client_->getResult()->tray_state;
       std::string str = "Tray: [ ";
       for (size_t i = 0; i < tray.size(); ++i)
       {
          str += tray[i];
          str += " ";
       }
       str += "]";
       ROS_INFO("%s", str.c_str());
     }
   }
};

int main(int argc, char **argv)
{
  ros::init(argc, argv, "re_place_object_controller");
  PlaceObjectController po_controller;
  ros::Rate loop_rate(10.0);
  while (ros::ok())
  {
    loop_rate.sleep();
    ros::spinOnce();
  }
  return 0;
}
