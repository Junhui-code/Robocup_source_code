#include <re_states/action_states.h>

namespace palce_states {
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
}
