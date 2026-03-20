#include <ros/ros.h>
#include <std_msgs/String.h>
#include <geometry_msgs/Pose.h>
#include <aricc_utils/geometry_utils.h>
#include <sstream>
#include <cot_generator/ShuffledTask.h>
#include <cot_generator/Transport.h>

#define DIR_NORTH 0.0

class CotPublisher
{
  public:
   CotPublisher() : nh_(""), pnh_("~")
   {
     if (!getTask());
      return;
   }

   ~CotPublisher(void) {}

   struct Tasks
   {
     int id;
     std::string location_description;
     std::string action;
     std::vector<std::string> objects;
     std::vector<std::string> containers;
   };

   std::vector<Tasks> task_;
   geometry_msgs::Pose location_;
   double table_height_;
   double align_dist_;

   ros::NodeHandle nh_;
   ros::NodeHandle pnh_;

   ros::Publisher pub_ = nh_.advertise<cot_generator::ShuffledTask>(std::string("/") + "atwork_commander" + "/shuffled_task", 1);

   bool getTask() {
    XmlRpc::XmlRpcValue list;
    if (!pnh_.getParam("tasks", list))
    {
      ROS_ERROR("tasks does not exist!");
      return false;
    }

    ROS_ASSERT( list.getType() == XmlRpc::XmlRpcValue::TypeArray );

    for(size_t i = 0; i < list.size(); ++i) {
      // access tasks.yaml file and get the parameters from tasks
      Tasks task;
      task.id = atof(std::string(list[i]["id"]).c_str());
      task.location_description = std::string(list[i]["place"]);
      task.action = std::string(list[i]["action"]);
      // access tasks.yaml file and get the parameters from objects array
      XmlRpc::XmlRpcValue object_list = list[i]["objects"];
      // access tasks.yaml file and get the parameters from containers array
      XmlRpc::XmlRpcValue container_list = list[i]["containers"];
      // access object_list and add the objects into the object field in task
      for (unsigned int j = 0; j < object_list.size(); ++j) {
        std::string object = static_cast<std::string>(object_list[j]);
        task.objects.push_back(object);
      }
      // access container_list and add the containers into the containers field in task
      for (unsigned int j = 0; j < container_list.size(); ++j) {
        std::string container = static_cast<std::string>(container_list[j]);
        task.containers.push_back(container);
      }
      // pushback each subtask into the task_ array
      task_.push_back(task);
    }
  }

   bool getLocation(std::string location_description, std::vector<Tasks> task_) {
    std::ostringstream strs;
    XmlRpc::XmlRpcValue list;
    if(!pnh_.getParam("locations", list)) {
      ROS_ERROR("locations does not exist!");
      return false;
    }

    for (int i = 0; i < list.size(); ++i) {
      if (location_description == std::string(list[i]["place"]).c_str()) {
        location_.position.x = atof(std::string(list[i]["x"]).c_str());
        location_.position.y = atof(std::string(list[i]["y"]).c_str());
        location_.position.z = atof(std::string(list[i]["z"]).c_str());
        align_dist_ = atof(std::string(list[i]["align"]).c_str());
        table_height_ = atof(std::string(list[i]["height"]).c_str());
        getDirection(std::string(list[i]["dir"]));
        return true;
      }
    }

    ROS_ASSERT( list.getType() == XmlRpc::XmlRpcValue::TypeArray );
    return true;
  }

  bool getDirection(std::string dir) {
    double th = 0.0;
    if( dir == "NORTH")      th = 0.0 * M_PI + DIR_NORTH;
    else if( dir == "WEST")  th = 0.5 * M_PI + DIR_NORTH;
    else if( dir == "SOUTH") th = 1.0 * M_PI + DIR_NORTH;
    else if( dir == "EAST")  th = 1.5 * M_PI + DIR_NORTH;
    else if( dir == "SOUTHEAST")  th = 1.25 * M_PI + DIR_NORTH;
    else if( dir == "SOUTHWEST")  th = 0.75 * M_PI + DIR_NORTH;
    else if( dir == "NORTHWEST")  th = 0.25 * M_PI + DIR_NORTH;
    else if( dir == "NORTHEAST")  th = 1.75 * M_PI + DIR_NORTH;
    else 
    {
      try
      {
        th = std::stod(dir);
      }
      catch(const std::exception& e)
      {
        th = 0.0;
        ROS_WARN("[cot_generator] %s is not in direction list, set as default 0", dir.c_str());
      }
    }
    aricc_utils::euler2Quat( 0.0, 0.0, th, location_.orientation );
    return true;
  }

  void printTask() {
    cot_generator::ShuffledTask msg;
    cot_generator::Transport msgs;
    msg.subtasks.clear();

    std::ostringstream strs;
    unsigned int pause_ = 0;
    for (size_t i = 0 ; i < task_.size() ; ++i) {
      getLocation(task_.at(i).location_description, task_);
      strs << std::endl;
      strs << "Location:" << task_.at(i).location_description << std::endl;
      strs << "Position:[" << location_.position.x << "," << location_.position.y << "," << location_.position.z << "]" << std::endl;
      strs << "Orientation:[" << location_.orientation.x << "," << location_.orientation.y << "," << location_.orientation.z << ","<< location_.orientation.w << "]" << std::endl;
      strs << "Action:" << task_.at(i).action << std::endl;
      strs << "Pause:" << pause_ << std::endl;
      strs << "Table Height:" << table_height_ << std::endl;
      strs << "Alignment:" << align_dist_ << std::endl;
      strs << "Objects:" << task_.at(i).objects.size() << std::endl;
      for (unsigned int j = 0; j < task_.at(i).objects.size(); ++j) {
          strs << "[" << task_.at(i).objects.at(j) << ", ";
          strs <<  task_.at(i).containers.at(j) << "]" << std::endl;
      }
      msgs.location_description = task_.at(i).location_description;
      msgs.location = location_;
      msgs.action = task_.at(i).action;
      msgs.pause = pause_;
      msgs.table_height = table_height_;
      msgs.align_dist = align_dist_;
      msgs.object = task_.at(i).objects;
      msgs.container = task_.at(i).containers;

      msg.subtasks.push_back(msgs);
    }
    pub_.publish(msg);
    ROS_INFO("%s", strs.str().c_str());
  }
};

int main(int argc, char** argv) {
  ros::init(argc, argv, "cot_generator");
  CotPublisher cot_pub;
  ros::Rate loop_rate(10);
  while (ros::ok())
  {
    cot_pub.printTask();
    loop_rate.sleep();
    ros::spinOnce();
  }
  return 0;
}
