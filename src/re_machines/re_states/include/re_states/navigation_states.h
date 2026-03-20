#ifndef NAVIGATION_STATES_H
#define NAVIGATION_STATES_H

#include <ros/ros.h>

#include <re_states/enum_aliases.h>

#include <actionlib/server/simple_action_server.h>
#include <actionlib/client/simple_action_client.h>
#include <base_local_move/BaseAction.h>
#include <base_global_move/BaseAction.h>
#include <base_alignment/BaseAction.h>

#include <geometry_msgs/Pose2D.h>

using enum_aliases::convert;

namespace navigation_states
{
  class MoveBaseLocal
  {
    private:
     typedef actionlib::SimpleActionClient<base_local_move::BaseAction> AcBaseLocal;

     boost::shared_ptr<AcBaseLocal> client_base_local_;

    public:
     MoveBaseLocal();
     virtual ~MoveBaseLocal();

     StateEnum moveBaseLocal(geometry_msgs::Pose2D pose);

     StateEnum stopBase();
  };

  class MoveBaseGlobal
  {
    private:
     typedef actionlib::SimpleActionClient<base_global_move::BaseAction> AcBaseGlobal;

     boost::shared_ptr<AcBaseGlobal> client_base_global_;

    public:
     MoveBaseGlobal();
     virtual ~MoveBaseGlobal();

     StateEnum moveBaseGlobal(geometry_msgs::Pose pose);
  };

  class MoveBaseAlignment
  {
    private:
     typedef actionlib::SimpleActionClient<base_alignment::BaseAction> AcBaseAlignment;

     boost::shared_ptr<AcBaseAlignment> client_base_alignment_;

    public:
     MoveBaseAlignment();
     virtual ~MoveBaseAlignment();

     StateEnum moveBaseAlignment(double dist, std::string action,
                                   std::string workstation);
  };

  class MoveBase : public MoveBaseLocal, public MoveBaseGlobal, public MoveBaseAlignment
  {
    public:
  };
}
#endif
