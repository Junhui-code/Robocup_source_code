#ifndef ACTION_STATES_H
#define ACTION_STATES_H

#include <ros/ros.h>

#include <re_states/enum_aliases.h>

#include <actionlib/server/simple_action_server.h>
#include <actionlib/client/simple_action_client.h>
#include <re_pick_object/LoadAction.h>
#include <re_pick_shelf/LoadAction.h>
#include <re_pick_rtt/LoadAction.h>
#include <re_place_object/UnloadAction.h>
#include <re_place_cavity/UnloadAction.h>
#include <re_place_shelf/UnloadAction.h>
#include <cot_pick/CotAction.h>
// #include <oct_pick/OctAction.h>

using enum_aliases::convert;

namespace action_states
{
  class PickObject
  {
    private:
     typedef actionlib::SimpleActionClient<re_pick_object::LoadAction> AcPickObject;

     double timeout_;

     boost::shared_ptr<AcPickObject> client_pick_object_;

    public:
     PickObject(double timeout);
     virtual ~PickObject();

     StateEnum pickObject(std::vector<std::string> items, std::vector<std::string> &tray,
                            double table_height);
  };

  class PickShelf
  {
    private:
     typedef actionlib::SimpleActionClient<re_pick_shelf::LoadAction> AcPickShelf;

     double timeout_;

     boost::shared_ptr<AcPickShelf> client_pick_shelf_;

    public:
     PickShelf(double timeout);
     virtual ~PickShelf();

     StateEnum pickShelf(std::vector<std::string> items, std::vector<std::string> &tray,
                           double table_height);
  };

  class PickRTT
  {
    private:
     typedef actionlib::SimpleActionClient<re_pick_rtt::LoadAction> AcPickRTT;

     double timeout_;

     boost::shared_ptr<AcPickRTT> client_pick_rtt_;

    public:
     PickRTT(double timeout);
     virtual ~PickRTT();

     StateEnum pickRTT(std::vector<std::string> items, std::vector<std::string> &tray,
                         double table_height);
  };

  class PlaceObject
  {
    private:
     typedef actionlib::SimpleActionClient<re_place_object::UnloadAction> AcPlaceObject;

     double timeout_;

     boost::shared_ptr<AcPlaceObject> client_place_object_;

    public:
     PlaceObject(double timeout);
     virtual ~PlaceObject();

     StateEnum placeObject(std::vector<std::string> items, std::vector<std::string> containers,
                             std::vector<std::string> &tray,
                             double table_height);
  };

  class PlaceCavity
  {
    private:
     typedef actionlib::SimpleActionClient<re_place_cavity::UnloadAction> AcPlaceCavity;

     double timeout_;

     boost::shared_ptr<AcPlaceCavity> client_place_cavity_;

    public:
     PlaceCavity(double timeout);
     virtual ~PlaceCavity();

     StateEnum placeCavity(std::vector<std::string> items, std::vector<std::string> &tray,
                             double table_height);
  };

  class PlaceShelf
  {
    private:
     typedef actionlib::SimpleActionClient<re_place_shelf::UnloadAction> AcPlaceShelf;

     double timeout_;

     boost::shared_ptr<AcPlaceShelf> client_place_shelf_;

    public:
     PlaceShelf(double timeout);
     virtual ~PlaceShelf();

     StateEnum placeShelf(std::vector<std::string> items, std::vector<std::string> containers,
                            std::vector<std::string> &tray);
  };

  class CotPick
  {
    private:
     typedef actionlib::SimpleActionClient<cot_pick::CotAction> AcCotPick;

     double timeout_;

     boost::shared_ptr<AcCotPick> client_cot_pick_;

    public:
     CotPick(double timeout);
     virtual ~CotPick();

     StateEnum cotPick(std::vector<std::string> items, std::vector<std::string> &tray,
                         double table_height);
  };

  // class OctPick
  // {
  //   private:
  //     typedef actionlib::SimpleActionClient<oct_pick::OctAction> AcOctPick;

  //     double timeout_;

  //     boost::shared_ptr<AcOctPick> client_oct_pick_;

  //   public:
  //     OctPick(double timeout);
  //     virtual ~OctPick();

  //     StateEnum octPick(std::vector<std::string> items, std::vector<std::string> &tray,
  //                      double table_height);
  // };

  class ActionStates : public PickObject, public PickShelf,public PlaceObject,
                       public PlaceCavity, public PlaceShelf , public PickRTT, public CotPick
  {
    public:
     ActionStates(double timeout) : PickObject(timeout), PickShelf(timeout),
      PlaceObject(timeout),
     PlaceCavity(timeout), PlaceShelf(timeout) , PickRTT(timeout), CotPick(timeout)
     
     {};

     virtual ~ActionStates() {};
  };
}
#endif