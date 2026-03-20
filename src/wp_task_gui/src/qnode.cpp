/*****************************************************************************
** Includes
*****************************************************************************/

#include <ros/ros.h>
#include <ros/network.h>
#include <string>
#include <std_msgs/String.h>
#include <sstream>
#include <cstdio>
#include "../include/wp_task_gui/qnode.h"

#define DIR_NORTH 0.0

// using enum_aliases::convert;

/*****************************************************************************
** Namespaces
*****************************************************************************/

namespace wp_task_gui {

/*****************************************************************************
** Implementation
*****************************************************************************/

  QNode::QNode(int argc, char** argv ) 
      :init_argc(argc),
      init_argv(argv),
      n(""),
      priv_n("~")
  {
    if ( ! ros::master::check() ) {
      ROS_ERROR("ROS master is not available.");
      return;
    }
  }

  QNode::~QNode() 
  {
      if(ros::isStarted()) {
        ros::shutdown(); // explicitly needed since we use ros::start();
        ros::waitForShutdown();
      }
    wait();
  }

  bool QNode::init() 
  {

    ros::start();

    // msg publisher

    // msg subscriber
    
    // service client

    // action client

    // ROS params


    //This function is a method of 'QThread' class.
    //Create a new thread and execute the run() function of your subclass within that new thread.
    start();

    return true;
  }

  void QNode::run() 
  {
    ros::Rate loop_rate(10); // 10 Hz

    tf::TransformListener listener;

    while (ros::ok()) 
    {
      tf::StampedTransform transform;
      
      if (TabNumber == 0)
      {
        try
        {
          ros::Time now = ros::Time::now();
          listener.waitForTransform("/map", "/base_link", now, ros::Duration(1.0));

          listener.lookupTransform("/map", "/base_link", now, transform);

          // listener.lookupTransform("/map", "/base_link", ros::Time(1.0), transform);

          // X and Y coordinates of Waypoint
          double x = transform.getOrigin().x();
          double y = transform.getOrigin().y();

          // Orientation Direction of Waypoint
          tf::Quaternion q = transform.getRotation();
          tf::Matrix3x3 rotation_matrix(q);
          double roll, pitch, yaw_rad;
          rotation_matrix.getEulerYPR(yaw_rad, pitch, roll);

          if (yaw_rad > -M_PI && yaw_rad < 0)
          {
            yaw_rad = yaw_rad + 2 * M_PI;
          }

          std::vector<double> temp_coord;
          temp_coord.push_back(x);
          temp_coord.push_back(y);
          temp_coord.push_back(yaw_rad);

          present_base_coordinate = temp_coord;

          ros::spinOnce(); // Process any pending ROS events
          loop_rate.sleep(); // sleep to maintain the specified loop rate     
        }
        catch (tf::TransformException ex)
        {
          ROS_ERROR("Transform exception: %s", ex.what());
          continue;  
        }
      }
    }
    std::cout << "Ros shutdown, proceeding to close the gui." << std::endl;
    Q_EMIT rosShutdown(); // Emit a signal to indicates ROS shutdown
  }

  std::vector<double> QNode::getPresentBaseCoordinate()
  {
    return present_base_coordinate;
  }

  StateEnum QNode::moveBaseAlignment(double dist, std::string action, std::string workstation)
  {
    std::string server = "base_alignment_server";

    client_base_alignment_.reset(new AcBaseAlignment(server, true));

    while (!client_base_alignment_->waitForServer(ros::Duration(5.0)))
    {
      ROS_ERROR("Waiting for %s!", server.c_str());
    }
    
    base_alignment::BaseGoal goal;
    goal.timeout = 10.0;
    goal.distance = dist;
    goal.action = action;
    goal.workstation = workstation;
    client_base_alignment_->sendGoal(goal);
    if (client_base_alignment_->waitForResult())
    {
      actionlib::SimpleClientGoalState state = client_base_alignment_->getState();
      return enum_aliases::convert(state.toString());
    }
    return ACTIVE;
  }

  StateEnum QNode::moveBaseGlobal(geometry_msgs::Pose pose)
  {
    std::string server = "base_global_move_server";

    client_base_global_.reset(new AcBaseGlobal(server, true));

    while (!client_base_global_->waitForServer(ros::Duration(5.0)))
    {
      ROS_ERROR("Waiting for %s!", server.c_str());
    }
    
    base_global_move::BaseGoal goal;
    goal.timeout = 15.0;
    goal.destination = pose;
    client_base_global_->sendGoal(goal);
    if (client_base_global_->waitForResult())
    {
      actionlib::SimpleClientGoalState state = client_base_global_->getState();
      return enum_aliases::convert(state.toString());
    }
    return ACTIVE;
  }

  bool QNode::getLocation(std::string location_description, std::vector<Task> task_) 
  {
    XmlRpc::XmlRpcValue list;
    if(!priv_n.getParam("locations", list)) 
    {
      ROS_ERROR("locations does not exist!");
      return false;
    }

    for (int i = 0; i < list.size(); ++i) 
    {
      if (location_description == std::string(list[i]["place"]).c_str())
      {
        location_.position.x = atof(std::string(list[i]["x"]).c_str());
        location_.position.y = atof(std::string(list[i]["y"]).c_str());
        location_.position.z = atof(std::string(list[i]["z"]).c_str());
        align_dist_ = atof(std::string(list[i]["align"]).c_str());
        table_height_ = atof(std::string(list[i]["height"]).c_str());

        dir_ = atof(std::string(list[i]["dir"]).c_str());
        return true;
      }
    }

    ROS_ASSERT(list.getType() == XmlRpc::XmlRpcValue::TypeArray );
    return true;
  }

}  // namespace wp_task_gui
