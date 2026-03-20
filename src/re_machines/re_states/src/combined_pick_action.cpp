#include <re_states/action_states.h>

namespace pick_states {
  PickObject::PickObject(double timeout) {
    timeout_ = timeout;

    std::string server = "re_pick_object_server";

    client_pick_object_.reset(new AcPickObject(server, true));

    while (!client_pick_object_->waitForServer(ros::Duration(5.0))) {
      ROS_ERROR("Waiting for %s!", server.c_str());
    }
  }

  PickObject::~PickObject() {}

  StateEnum PickObject::pickObject(std::vector<std::string> items, std::vector<std::string> &tray/*,
                                     double table_height*/) {
    re_pick_object::LoadGoal goal;
    goal.timeout = timeout_;
    goal.tray_state = tray;
    // goal.table_height = table_height;  // **********REMOVE**********
    goal.items = items;
    client_pick_object_->sendGoal(goal);
    if (client_pick_object_->waitForResult()) {
      actionlib::SimpleClientGoalState state = client_pick_object_->getState();
      tray = client_pick_object_->getResult()->tray_state;
      return convert(state.toString());
    }
    return ACTIVE;
  }
}