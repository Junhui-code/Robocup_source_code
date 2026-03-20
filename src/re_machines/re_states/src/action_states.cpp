#include <re_states/action_states.h>

namespace action_states
{
  PickObject::PickObject(double timeout)
  {
    timeout_ = timeout;

    std::string server = "re_pick_object_server";

    client_pick_object_.reset(new AcPickObject(server, true));

    while (!client_pick_object_->waitForServer(ros::Duration(5.0)))
    {
      ROS_ERROR("Waiting for %s!", server.c_str());
    }
  }

  PickObject::~PickObject() {};

  StateEnum PickObject::pickObject(std::vector<std::string> items, std::vector<std::string> &tray,
                                     double table_height)
  {
    re_pick_object::LoadGoal goal;
    goal.timeout = timeout_;
    goal.tray_state = tray;
    goal.table_height = table_height;
    goal.items = items;
    client_pick_object_->sendGoal(goal);
    if (client_pick_object_->waitForResult())
    {
      actionlib::SimpleClientGoalState state = client_pick_object_->getState();
      tray = client_pick_object_->getResult()->tray_state;
      return convert(state.toString());
    }
    return ACTIVE;
  }

  // StateEnum PickObject::plannerPickObject(re_planning_msgs::DiagnosticGoal goal)
  // {
  //   goal_.timeout = 250;
  //   goal_.items = {goal.parameters[2].value};
  //   goal_.tray_state = {goal.parameters[1].value};
  //
  //   std::cout << "Goal parameter 0 (Key): " << goal.parameters[0].key << std::endl;
  //   std::cout << "Goal parameter 0 (Value): " << goal.parameters[0].value << std::endl;
  //   std::cout << "Goal parameter 1 (Key): " << goal.parameters[1].key << std::endl;
  //   std::cout << "Goal parameter 1 (Value): " << goal.parameters[1].value << std::endl;
  //   std::cout << "Goal parameter 2 (Key): " << goal.parameters[2].key << std::endl;
  //   std::cout << "Goal parameter 2 (Value): " << goal.parameters[2].value << std::endl;
  //   std::cout << "Goal parameter 3 (Key): " << goal.parameters[3].key << std::endl;
  //   std::cout << "Goal parameter 3 (Value): " << goal.parameters[3].value << std::endl;
  //
  //   client_pick_object_->sendGoal(goal_);
  //   if (client_pick_object_->waitForResult())
  //   {
  //     actionlib::SimpleClientGoalState state = client_pick_object_->getState();
  //     // result = client_pick_object_->getResult()->result;
  //     return convert(state.toString());
  //   }
  //   return ACTIVE;
  // }

  PickShelf::PickShelf(double timeout)
  {
    timeout_ = timeout;

    std::string server = "re_pick_shelf_server";

    client_pick_shelf_.reset(new AcPickShelf(server, true));

    while (!client_pick_shelf_->waitForServer(ros::Duration(5.0)))
    {
      ROS_ERROR("Waiting for %s!", server.c_str());
    }
  }

  PickShelf::~PickShelf() {};

  StateEnum PickShelf::pickShelf(std::vector<std::string> items, std::vector<std::string> &tray,
                                   double table_height)
  {
    re_pick_shelf::LoadGoal goal;
    goal.timeout = timeout_;
    goal.tray_state = tray;
    goal.table_height = table_height;
    goal.items = items;
    client_pick_shelf_->sendGoal(goal);
    if (client_pick_shelf_->waitForResult())
    {
      actionlib::SimpleClientGoalState state = client_pick_shelf_->getState();
      tray = client_pick_shelf_->getResult()->tray_state;
      return convert(state.toString());
    }
    return ACTIVE;
  }

  PickRTT::PickRTT(double timeout)
  {
    timeout_ = timeout;

    std::string server = "re_pick_rtt_server";

    client_pick_rtt_.reset(new AcPickRTT(server, true));

    while (!client_pick_rtt_->waitForServer(ros::Duration(5.0)))
    {
      ROS_ERROR("Waiting for %s!", server.c_str());
    }
  }

  PickRTT::~PickRTT() {};

  StateEnum PickRTT::pickRTT(std::vector<std::string> items, std::vector<std::string> &tray,
                               double table_height)
  {
    re_pick_rtt::LoadGoal goal;
    goal.timeout = timeout_;
    goal.tray_state = tray;
    goal.table_height = table_height;
    goal.items = items;
    client_pick_rtt_->sendGoal(goal);
    if (client_pick_rtt_->waitForResult())
    {
      actionlib::SimpleClientGoalState state = client_pick_rtt_->getState();
      tray = client_pick_rtt_->getResult()->tray_state;
      return convert(state.toString());
    }
    return ACTIVE;
  }

  PlaceObject::PlaceObject(double timeout)
  {
    timeout_ = timeout;

    std::string server = "re_place_object_server";

    client_place_object_.reset(new AcPlaceObject(server, true));

    while (!client_place_object_->waitForServer(ros::Duration(5.0)))
    {
      ROS_ERROR("Waiting for %s!", server.c_str());
    }
  }

  PlaceObject::~PlaceObject() {}

  StateEnum PlaceObject::placeObject(std::vector<std::string> items, std::vector<std::string> containers,
                                       std::vector<std::string> &tray,
                                       double table_height)
  {
     re_place_object::UnloadGoal goal;
     goal.timeout = timeout_;
     goal.items = items;
     goal.tray_state = tray;
     goal.table_height = table_height;
     goal.containers = containers;
     client_place_object_->sendGoal(goal);
     if (client_place_object_->waitForResult())
     {
       actionlib::SimpleClientGoalState state = client_place_object_->getState();
       tray = client_place_object_->getResult()->tray_state;
       return convert(state.toString());
     }
     return ACTIVE;
  }

  PlaceCavity::PlaceCavity(double timeout)
  {
    timeout_ = timeout;

    std::string server = "re_place_cavity_server";

    client_place_cavity_.reset(new AcPlaceCavity(server, true));

    while (!client_place_cavity_->waitForServer(ros::Duration(5.0)))
    {
      ROS_ERROR("Waiting for %s!", server.c_str());
    }
  }

  PlaceCavity::~PlaceCavity() {}

  StateEnum PlaceCavity::placeCavity(std::vector<std::string> items, std::vector<std::string> &tray,
                                       double table_height)
  {
    re_place_cavity::UnloadGoal goal;
    goal.timeout = timeout_;
    goal.items = items;
    goal.tray_state = tray;
    goal.table_height = table_height;
    client_place_cavity_->sendGoal(goal);
    if (client_place_cavity_->waitForResult())
    {
      actionlib::SimpleClientGoalState state = client_place_cavity_->getState();
      tray = client_place_cavity_->getResult()->tray_state;
      return convert(state.toString());
    }
    return ACTIVE;
  }

  PlaceShelf::PlaceShelf(double timeout)
  {
    timeout_ = timeout;

    std::string server = "re_place_shelf_server";

    client_place_shelf_.reset(new AcPlaceShelf(server, true));

    while (!client_place_shelf_->waitForServer(ros::Duration(5.0)))
    {
      ROS_ERROR("Waiting for %s!", server.c_str());
    }
  }

  PlaceShelf::~PlaceShelf() {}

  StateEnum PlaceShelf::placeShelf(std::vector<std::string> items, std::vector<std::string> containers,
                                     std::vector<std::string> &tray)
  {
    re_place_shelf::UnloadGoal goal;
    goal.timeout = timeout_;
    goal.items = items;
    goal.containers = containers;
    goal.tray_state = tray;
    client_place_shelf_->sendGoal(goal);
    if (client_place_shelf_->waitForResult())
    {
      actionlib::SimpleClientGoalState state = client_place_shelf_->getState();
      tray = client_place_shelf_->getResult()->tray_state;
      return convert(state.toString());
    }
    return ACTIVE;
  }

  CotPick::CotPick(double timeout)
  {
    timeout_ = timeout;

    std::string server = "cot_pick_server";

    client_cot_pick_.reset(new AcCotPick(server, true));

    while (!client_cot_pick_->waitForServer(ros::Duration(5.0)))
    {
      ROS_ERROR("Waiting for %s!", server.c_str());
    }
  }

  CotPick::~CotPick() {}; 

  StateEnum CotPick::cotPick(std::vector<std::string> items, std::vector<std::string> &tray,
                               double table_height)
  {
    cot_pick::CotGoal goal;
    goal.timeout = timeout_;
    goal.tray_state = tray;
    goal.table_height = table_height;
    goal.items = items;
    client_cot_pick_->sendGoal(goal);
    if (client_cot_pick_->waitForResult())
    {
      actionlib::SimpleClientGoalState state = client_cot_pick_->getState();
      tray = client_cot_pick_->getResult()->tray_state;
      return convert(state.toString());
    }
    return ACTIVE;
  }

  // OctPick::OctPick(double timeout)
  // {
  //   timeout_ = timeout;

  //   std::string server = "oct_pick_server";

  //   client_oct_pick_.reset(new AcOctPick(server, true));

  //   while (!client_oct_pick_->waitForServer(ros::Duration(5.0)))
  //   {
  //     ROS_ERROR("Waiting for %s!", server.c_str());
  //   }
  // }

  // OctPick::~OctPick() {};

  // StateEnum OctPick::octPick(std::vector<std::string> items, std::vector<std::string> &tray,
  //                              double table_height)
  // {
  //   oct_pick::OctGoal goal;
  //   goal.timeout = timeout_;
  //   goal.tray_state = tray;
  //   goal.table_height = table_height;
  //   goal.items = items;
  //   client_oct_pick_->sendGoal(goal);
  //   if (client_oct_pick_->waitForResult())
  //   {
  //     actionlib::SimpleClientGoalState state = client_oct_pick_->getState();
  //     tray = client_oct_pick_->getResult()->tray_state;
  //     return convert(state.toString());
  //   }
  //   return ACTIVE;
  // }
}