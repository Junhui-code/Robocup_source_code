#include <re_states/navigation_states.h>

namespace navigation_states
{
  MoveBaseLocal::MoveBaseLocal()
  {
    std::string server = "base_local_move_server";

    client_base_local_.reset(new AcBaseLocal(server, true));

    while (!client_base_local_->waitForServer(ros::Duration(5.0)))
    {
      ROS_ERROR("Waiting for %s!", server.c_str());
    }
  };

  MoveBaseLocal::~MoveBaseLocal() {};

  StateEnum MoveBaseLocal::moveBaseLocal(geometry_msgs::Pose2D pose)
  {
    base_local_move::BaseGoal goal;
    goal.timeout = 60.0;
    goal.destination = pose;
    client_base_local_->sendGoal(goal);
    if (client_base_local_->waitForResult())
    {
      actionlib::SimpleClientGoalState state = client_base_local_->getState();
      return convert(state.toString());
    }
    return ACTIVE;
  }

  StateEnum MoveBaseLocal::stopBase()
  {
    geometry_msgs::Pose2D pose;
    pose.x = 0.0;
    pose.y = 0.0;
    pose.theta = 0.0;
    base_local_move::BaseGoal goal;
    goal.timeout = 60.0;
    goal.destination = pose;
    client_base_local_->sendGoal(goal);
    if (client_base_local_->waitForResult())
    {
      actionlib::SimpleClientGoalState state = client_base_local_->getState();
      return convert(state.toString());
    }
    return ACTIVE;
  }

  MoveBaseGlobal::MoveBaseGlobal()
  {
    std::string server = "base_global_move_server";

    client_base_global_.reset(new AcBaseGlobal(server, true));

    while (!client_base_global_->waitForServer(ros::Duration(5.0)))
    {
      ROS_ERROR("Waiting for %s!", server.c_str());
    }
  };

  MoveBaseGlobal::~MoveBaseGlobal() {};

  StateEnum MoveBaseGlobal::moveBaseGlobal(geometry_msgs::Pose pose)
  {
    base_global_move::BaseGoal goal;
    goal.timeout = 90.0;
    goal.destination = pose;
    client_base_global_->sendGoal(goal);
    if (client_base_global_->waitForResult())
    {
      actionlib::SimpleClientGoalState state = client_base_global_->getState();
      return convert(state.toString());
    }
    return ACTIVE;
  }

  MoveBaseAlignment::MoveBaseAlignment()
  {
    std::string server = "base_alignment_server";

    client_base_alignment_.reset(new AcBaseAlignment(server, true));

    while (!client_base_alignment_->waitForServer(ros::Duration(5.0)))
    {
      ROS_ERROR("Waiting for %s!", server.c_str());
    }
  };

  MoveBaseAlignment::~MoveBaseAlignment() {};

  StateEnum MoveBaseAlignment::moveBaseAlignment(double dist, std::string action,
                                                   std::string workstation)
  {
    base_alignment::BaseGoal goal;
    goal.timeout = 60.0;
    goal.distance = dist;
    goal.action = action;
    goal.workstation = workstation;
    client_base_alignment_->sendGoal(goal);
    if (client_base_alignment_->waitForResult())
    {
      actionlib::SimpleClientGoalState state = client_base_alignment_->getState();
      return convert(state.toString());
    }
    return ACTIVE;
  }
}
