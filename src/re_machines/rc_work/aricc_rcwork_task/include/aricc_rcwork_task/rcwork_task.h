#ifndef RCWORK_TASK_H_
#define RCWORK_TASK_H_

#include <re_states/combined_states.h>

#include <geometry_msgs/Pose.h>
// #include <atwork_ros_msgs/BenchmarkState.h>
// #include <atwork_ros_msgs/TriggeredConveyorBeltStatus.h>
// #include <atwork_ros_msgs/Inventory.h>
// #include <atwork_ros_msgs/TaskInfo.h>
#include <aricc_utils/geometry_utils.h>

#include <atwork_commander_msgs/RobotState.h>
#include <atwork_commander_msgs/ObjectTask.h>
#include <atwork_commander_msgs/Transport.h>

enum TaskEnum
{
  kRobotMoveToTable,
  kRobotAlignToTable,
  kCheckManipulationTask,
  kRobotLoadObjectsFromTable,
  kRobotLoadObjectsFromShelf,
  kRobotLoadObjectsFromRTT,
  kRobotCotPick,
  kRobotOctPick,
  kRobotLoadObjectsFromBelt,
  kRobotUnloadObjectsToTable,
  kRobotUnloadObjectsToHole,
  kRobotUnloadObjectsToShelf,
  kRobotUnloadRTT,
  kCheckNextStation,
  kAlignStationCentre,
  kRobotMoveAway,
  kPause,
  kReturnTask,
  kCancel,
  kEmpty
};

#define DIR_NORTH 0.0

class WorkStation
{
  public:
    geometry_msgs::Pose location_;
    std::string location_description_;

    ros::NodeHandle nh_;

    bool getLocation(std::string place, std::string dir = "NULL")
    {
      XmlRpc::XmlRpcValue list;
      if (!nh_.getParam("waypoints:", list))
      {
        ROS_ERROR("waypoints does not exist!");
        return false;
      }
      //ROS_INFO("Found location list, size:%d",list.size());
      ROS_ASSERT(list.getType() == XmlRpc::XmlRpcValue::TypeArray);
      //ROS_INFO("%s", place.c_str());
      if (list.getType() == XmlRpc::XmlRpcValue::TypeArray)
      {
        for (size_t i = 0; i < list.size(); ++i)
        {
          if (std::string( list[i]["place"] ) == place)
          {
            location_description_ = place;
            location_.position.x =
            atof(std::string(list[i]["x"]).c_str());
            location_.position.y =
            atof(std::string(list[i]["y"]).c_str());
            location_.position.z =
            atof(std::string(list[i]["z"]).c_str());
          }
          return true;
        }
      }
      ROS_ERROR("%s is not in waypoints list",place.c_str());
    }
};

class RCworkTask
{
  public: 
    //the attribute of the RCWorkTask
    //Contained location, objects, table height and the action and more
    geometry_msgs::Pose location_;
    std::string location_description_;
    double table_height_;
    double align_dist_;
    int marks_;
    std::vector<std::string> objects_;
    std::vector<std::string> containers_;
    std::string action_;

    // Define the equality operator (gpt)
    bool operator==(const RCworkTask& other) const {
        return location_description_ == other.location_description_ &&
               location_ == other.location_ &&
               action_ == other.action_ &&
               table_height_ == other.table_height_ &&
               objects_ == other.objects_ &&
               containers_ == other.containers_;
               
    }
    
    unsigned int pause_;
    

    TaskEnum now_;
    TaskEnum last_;

    ros::NodeHandle nh_;

    RCworkTask(ros::NodeHandle nh) : //constructor for the RCworkTask Class
      now_(kRobotMoveToTable), last_(kEmpty),
      pause_(0),
      align_dist_(0)
    {
      objects_.clear(), containers_.clear(); 
      nh_ = nh;
    }

    ~RCworkTask() {} //destructor

    std::string toString() const //a toString function, changing all the case to respective string
    {
      switch (now_)
      {
        case kRobotMoveToTable:          return "kRobotMoveToTable";
        case kRobotAlignToTable:         return "kRobotAlignToTable";
        case kCheckManipulationTask:     return "kCheckManipulationTask";
        case kRobotLoadObjectsFromTable: return "kRobotLoadObjectsFromTable";
        case kRobotLoadObjectsFromShelf: return "kRobotLoadObjectsFromShelf";
        case kRobotLoadObjectsFromRTT:   return "kRobotLoadObjectsFromRTT";
        case kRobotCotPick:              return "kRobotCotPick";
        case kRobotOctPick:              return "kRobotOctPick";
        case kRobotLoadObjectsFromBelt:  return "kRobotLoadObjectsFromBelt";
        case kRobotUnloadObjectsToTable: return "kRobotUnloadObjectsToTable";
        case kRobotUnloadObjectsToHole:  return "kRobotUnLoadObjectsToHole";
        case kRobotUnloadObjectsToShelf: return "kRobotUnLoadObjectsToShelf";
        case kRobotUnloadRTT:            return "kRobotUnloadRTT";
        case kCheckNextStation:          return "kCheckNextStation";
        case kAlignStationCentre:        return "kAlignStationCentre";
        case kPause:                     return "kPause";
        case kReturnTask:                return "kReturnTask";
        case kCancel:                    return "kCancel";
        case kRobotMoveAway:             return "kRobotMoveAway";
        case kEmpty:                     return "kEmpty";

        default:
          ROS_ERROR("BUG: Unhandled State: %u", now_);
          break;
      }
      return "BUG-UNKNOWN";
    }

    /*
    bool getNavTask(atwork_ros_msgs::NavigationTask task)
    {
      std::string dir = "";
      if (task.orientation.data == 1) dir = "NORTH";
      if (task.orientation.data == 2) dir = "EAST";
      if (task.orientation.data == 3) dir = "SOUTH";
      if (task.orientation.data == 4) dir = "WEST";
      if (!getLocation( task.location.description.data, dir))
        return false;
      pause_ = task.wait_time.data.toSec();
      action_ = "EXIT";
      return true;
    }

    bool getTTaskSrc(atwork_ros_msgs::TransportationTask task)
    {
      if (!getLocation(task.source.description.data, "UNKNOWN"))
        return false;
      pause_ = 0;
      std::string str = task.source.description.data;
      //ROS_INFO("%s",str.c_str());
      std::string key_1 = "Rotating Table";
      std::string key_2 = "Conveyor Belt";
      std::string key_3 = "Workstation";
      std::string key_4 = "Shelf";
      std::size_t found_1 = str.rfind(key_1);
      std::size_t found_2 = str.rfind(key_2);
      std::size_t found_3 = str.rfind(key_3);
      std::size_t found_4 = str.rfind(key_4);
      if (found_1 != std::string::npos) action_ = "PICKUP_RTT";
      else if (found_2 != std::string::npos) action_ = "PICKUP_CBT";
      else if (found_3 != std::string::npos) action_ = "PICKUP_TABLE";
      else if (found_4 != std::string::npos) action_ = "PICKUP_SHELF";
      else
      {
        ROS_ERROR("%s is not in action list", str.c_str());
        return false;
      }
      objects_.clear();
      containers_.clear();
      std::string name = translateObjectName(task.object.description.data);
      objects_.push_back(name);
      containers_.push_back("Table");
      return true;
    }

    bool getTTaskDest(atwork_ros_msgs::TransportationTask task)
    {
      if (!getLocation(task.destination.description.data, "UNKNOWN"))
        return false;
      pause_ = 0;
      std::string str = task.destination.description.data;
      //ROS_INFO("%s",str.c_str());
      std::string key_1 = "Precision Platform";
      std::string key_2 = "Shelf";
      std::string key_3 = "Workstation";
      std::string key_4 = "Rotating Table";
      std::string key_5 = "Robot";
      std::string key_6 = "Conveyor Belt";
      std::size_t found_1 = str.rfind(key_1);
      std::size_t found_2 = str.rfind(key_2);
      std::size_t found_3 = str.rfind(key_3);
      std::size_t found_4 = str.rfind(key_4);
      std::size_t found_5 = str.rfind(key_5);
      std::size_t found_6 = str.rfind(key_6);
      if (found_1 != std::string::npos) action_ = "PLACE_HOLE";
      else if (found_2 != std::string::npos) action_ = "PLACE_SHELF";
      else if (found_3 != std::string::npos) action_ = "PLACE_TABLE";
      else if (found_4 != std::string::npos) action_ = "PLACE_RTT";
      else if (found_5 != std::string::npos) action_ = "PLACE_ROBOT";
      else if (found_6 != std::string::npos) action_ = "PLACE_TABLE";
      else
      {
        ROS_ERROR("%s is not in action list", str.c_str());
        return false;
      }
      objects_.clear();
      containers_.clear();
      std::string name = translateObjectName(task.object.description.data);
      objects_.push_back(name);
      std::string c = task.container.description.data;
      if (c == "") containers_.push_back("Table");
      else if (c == "Red Container" || c == "Blue Container")
      // Uncomment the line below if we are putting into containers
      //containers_.push_back(c);
      // Uncomment the line below if we are putting onto table
      //containers_.push_back("Table");
      else
        ROS_ERROR("%s is not in container list", c.c_str());
      return true;
    }

    std::string translateObjectName(std::string input)
    {
      if (input == "Small Black Alu. Profile")      return "F20_20_B";
      else if (input == "Small Grey Alu. Profile")  return "F20_20_G";
      else if (input == "Large Black Alu. Profile") return "S40_40_B";
      else if (input == "Large Grey Alu. Profile")  return "S40_40_G";
      else if (input == "Bolt")                     return "M20_100";
      else if (input == "Small Nut")                return "M20";
      else if (input == "Large Nut")                return "M30";
      else if (input == "Plastic Tube")             return "R20";
      else if (input == "Motor")                    return "Motor";
      else if (input == "Axis")                     return "Axis";
      else if (input == "Bearing Box")              return "Bearing_Box";
      else if (input == "Bearing")                  return "Bearing";
      else if (input == "Distance Tube")            return "Distance_Tube";
      else return "Unknown";
    }
    */

    bool getNavTask(std::string location, int orientation, int duration)
    {
      std::string dir = "";

      if (orientation == 1)
        dir = "NORTH";
      if (orientation == 2)
        dir = "EAST";
      if (orientation == 3)
        dir = "SOUTH";
      if (orientation == 4)
        dir = "WEST";

      if (!getLocation(location, dir))
        return false;
      pause_ = duration;
      action_ = "EXIT";
      return true;
    }

    bool getTTaskSrc(atwork_commander_msgs::Transport task) //'task is the topic data of /atworkcommander/ObjectTask
    {
      if(!getLocation(task.source, "UNKNOWN")) return false; //
      pause_ = 0;
      std::string str = task.source;
      //ROS_INFO("%s", str.c_str());
      std::string key_1 = "RT";
      std::string key_2 = "WS";
      std::string key_3 = "SH"; //shelf
      std::string key_4 = "Peter";
      //is to check the task.source is either RTT, Table or shelf.
      std::size_t found_1 = str.rfind(key_1);
      std::size_t found_2 = str.rfind(key_2);
      std::size_t found_3 = str.rfind(key_3);
      std::size_t found_4 = str.rfind(key_4);

      //
      if (found_1 != std::string::npos)      action_ = "PICKUP_RTT";
      else if (found_2 != std::string::npos) action_ = "PICKUP_TABLE";
      else if (found_3 != std::string::npos) action_ = "PICKUP_SHELF";
      else if (found_4 != std::string::npos) action_ = "PICKUP_TABLE";
      else
      {
        ROS_ERROR("%s is not in action list", str.c_str());
        return false;
      }

      objects_.clear();
      containers_.clear();
      std::string name = translateObjectName(task.object.object);
      objects_.push_back(name); //get the object name
      containers_.push_back("Table");
      return true;
    }

    bool getTTaskDest(atwork_commander_msgs::Transport task){
      if (!getLocation( task.destination, "UNKNOWN"))
        return false;
      pause_ = 0;
      std::string str = task.destination;
      //ROS_INFO("%s", str.c_str());

      std::string key_1 = "PP";
      std::string key_2 = "SH";
      std::string key_3 = "WS";
      std::string key_4 = "RT";
      std::string key_5 = "Robot";
      std::string key_6 = "Peter";


      std::size_t found_1 = str.rfind(key_1);
      std::size_t found_2 = str.rfind(key_2);
      std::size_t found_3 = str.rfind(key_3);
      std::size_t found_4 = str.rfind(key_4);
      std::size_t found_5 = str.rfind(key_5);
      std::size_t found_6 = str.rfind(key_6);

      if (found_1 != std::string::npos)      action_ = "PLACE_HOLE";
      else if (found_2 != std::string::npos) action_ = "PLACE_SHELF";
      else if (found_3 != std::string::npos) action_ = "PLACE_TABLE";
      else if (found_4 != std::string::npos) action_ = "PLACE_RTT";
      else if (found_5 != std::string::npos) action_ = "PLACE_ROBOT";
      else if (found_6 != std::string::npos) action_ = "PLACE_TABLE";
      else
      {
        ROS_ERROR("%s is not in action list", str.c_str());
        return false;
      }
      objects_.clear();
      containers_.clear();
      std::string name = translateObjectName(task.object.object);
      objects_.push_back(name);

      std::string c = "empty";
      int target = task.object.target;
      if (target == 40 )
        c = "Red Container";
      else if (target == 41)
        c = "Blue Container";

      if (c == "empty")
        containers_.push_back("Table");
      else if (c == "Red Container" || c == "Blue Container")
      {
        // Uncomment the line below if we are putting into containers
        containers_.push_back(c);
      }
      else
        ROS_ERROR("%s is not in container list", c.c_str());
      return true;
    }

    std::string translateObjectName(int input)
    {
      if (input == 11)         return "F20_20_B";
      else if (input == 12)    return "F20_20_G";
      else if (input == 13)    return "S40_40_B";
      else if (input == 14)    return "S40_40_G";
      else if (input == 15)    return "M20_100";
      else if (input == 16)    return "M20";
      else if (input == 17)    return "M30";
      else if (input == 18)    return "R20";
      else if (input == 20)    return "Axis2"; // Axis == Axis2
      else if (input == 21)    return "Bearing2"; // Bearing == Bearing2 
      else if (input == 22)    return "Housing"; 
      else if (input == 23)    return "Motor2"; // Motor == Motor2 
      else if (input == 24)    return "Spacer";
      else if (input == 25)    return "Screwdriver";
      else if (input == 26)    return "Wrench";
      else if (input == 27)    return "Drill";
      else if (input == 28)    return "AllenKey";
      else return "Unknown";
    }

    bool getLocation(std::string place, std::string dir = "NULL") //the place is source WS
    {
      XmlRpc::XmlRpcValue list;
      if (!nh_.getParam("locations", list)) //get the location parameter from ymal file and strong it into list 
      {
        ROS_ERROR("locations does not exist!");  
        return false;
      }
      //ROS_INFO("Found location list, size:%d",list.size());
      ROS_ASSERT(list.getType() == XmlRpc::XmlRpcValue::TypeArray); 
      //ROS_INFO("%s", place.c_str());
      if (list.getType() == XmlRpc::XmlRpcValue::TypeArray) 
      {
        for (size_t i = 0; i < list.size(); ++i) 
        {
          if (std::string( list[i]["place"] ) == place ) // to check if the source workstation is matching to any of the loacation object in loacation ymal file.
          { 
            //if yes, then load it into the geometry pose
            location_description_ = place;
            //get the position x, y and z for the task location 
            location_.position.x = 
            atof(std::string(list[i]["x"]).c_str());
            location_.position.y =
            atof(std::string(list[i]["y"]).c_str());
            location_.position.z =
            atof(std::string(list[i]["z"]).c_str());
            align_dist_ = atof(std::string(list[i]["align"]).c_str());
            table_height_ = atof(std::string(list[i]["height"]).c_str());
            if (dir == "UNKNOWN")
              getDirection(std::string(list[i]["dir"]));
            else
              getDirection(dir);
            return true;
          }
        }
        ROS_ERROR("%s is not in location list",place.c_str());
      }
    }

    bool getDirection(std::string dir)
    {
      double th = 0.0;
      //ROS_INFO("%s", dir.c_str());
      if (dir == "NORTH")      th = 0.0 * M_PI + DIR_NORTH;
      else if (dir == "WEST")  th = 0.5 * M_PI + DIR_NORTH;
      else if (dir == "SOUTH") th = 1.0 * M_PI + DIR_NORTH;
      else if (dir == "EAST")  th = 1.5 * M_PI + DIR_NORTH;
      else if (dir == "SOUTHEAST")  th = 1.25 * M_PI + DIR_NORTH;
      else if (dir == "SOUTHWEST")  th = 0.75 * M_PI + DIR_NORTH;
      else if (dir == "NORTHWEST")  th = 0.25 * M_PI + DIR_NORTH;
      else if (dir == "NORTHEAST")  th = 1.75 * M_PI + DIR_NORTH;
      else
      {
        try
        {
          th = std::stod(dir);
        }
        catch(const std::exception& e)
        {
          th = 0.0;
          ROS_WARN("[rcwork_task] %s is not in direction list, set as default 0", dir.c_str());
        }
      }
      aricc_utils::euler2Quat( 0.0, 0.0, th, location_.orientation );
      return true;
    }

    void printTask()
    {
      std::ostringstream strs;
      strs << std::endl;
      strs << "Location:" << location_description_ << std::endl;
      strs << "Position:[" << location_.position.x << "," << location_.position.y << "," << location_.position.z << "]" << std::endl;
      strs << "Orientation:[" << location_.orientation.x << "," << location_.orientation.y << "," << location_.orientation.z << ","<< location_.orientation.w << "]" << std::endl;
      strs << "Action:" << action_ << std::endl;
      strs << "Pause:" << pause_ << std::endl;
      strs << "Table Height:" << table_height_ << std::endl;
      strs << "Alignment:" << align_dist_ << std::endl;
      strs << "Objects:" << objects_.size() << std::endl;
      for (unsigned int j = 0; j < objects_.size(); ++j)
      {
          strs << "[" << objects_.at(j) << ", ";
          strs <<  containers_.at(j) << "]" << std::endl;
      }
      ROS_INFO("%s", strs.str().c_str());
    }

  private:
};

#endif
