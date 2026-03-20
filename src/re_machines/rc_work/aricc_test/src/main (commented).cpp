#include <ros/ros.h>

#include <aricc_rcwork_task/rcwork_task.h> 
 
#include <geometry_msgs/Pose2D.h>  

#include <cot_generator/ShuffledTask.h> 
#include <cot_generator/Transport.h> 

bool taskSort( RCworkTask i, RCworkTask j)
{
  return (i.objects_.size() > j.objects_.size());
}


class TEST
{
  private:
    MoveBasePtr gns_; 
    ActionStatesPtr gas_;

  public:
    TEST() :  //constructor
      pnh_("~"),
      refbox_received_(false),
      rate_(5)
      {}

    ~TEST(void)
    {
      sub_.shutdown();
    }

    bool init() //initialize the aricc test node
    {
      pnh_.param<double>("rate", rate_, 5);  
      pnh_.param<bool>("test_refbox", test_refbox_, false);
      pnh_.param<std::string>("team_name", team_name_, "RoboErectus");
      pnh_.param<std::string>("robot_name", robot_name_, "RoboErectus");
      pnh_.param<std::string>("refbox_name", refbox_name_,"atwork_commander");

      pnh_.param<double>("moveaway_x", moveaway_x_, -0.10); 

      sub_ = nh_.subscribe(std::string("/") + refbox_name_ + "/object_task", 1, &TEST::refCB, this);  //init the subscriber to subscribe to the topic of "/atworkcommander/object_task"
      sub_cot_ = nh_.subscribe(std::string("/") + refbox_name_ + "/shuffled_task", 1, &TEST::cotCB, this);


      robot_state_pub_ = nh_.advertise<atwork_commander_msgs::RobotState>(std::string("/") + refbox_name_ + "/robot_state", 1); //init the publisher to publish the data into "/atworkcommander/robot_state" 

      robot_state.sender.team_name = team_name_; 
      robot_state.sender.robot_name = robot_name_;

      accept_msg_ = false;

      tray_.clear(); //clear all the data in the tray vector
      tray_.resize(3, "empty"); 
      timeout_ = 250;

      if (test_refbox_)
        return true;

      gns_ = MoveBasePtr(new MoveBase());
      gas_ = ActionStatesPtr(new ActionStates(timeout_));

      ROS_INFO(ANSI_COLOR_GREEN "Starting aricc_test..." ANSI_COLOR_RESET);

      return true;
    }

    // void resetState()
    // {
    // }

    void spin() //
    {
      ros::Rate r(rate_);
      StateEnum state;
      while (nh_.ok())
      {
        r.sleep();
        if (r.cycleTime() > ros::Duration(1.0/rate_))
          ROS_WARN("MAIN TEST: Control desired rate of %.3lfHz... the loop actually took %.4lf seconds", rate_, r.cycleTime().toSec());

        robot_state_pub_.publish(robot_state);

        ros::spinOnce();
        if (!waitForRefbox())
          continue;
        state = taskStep();

        if (state == SUCCEEDED)
        {
          ros::Time time_now = ros::Time::now();
          ROS_INFO(ANSI_COLOR_GREEN "TEST: Succeeded, take %.3lf s" ANSI_COLOR_RESET,
            (time_now - time_start_).toSec());
          // resetState();
          break;
        }
        else if (state == ABORTED)
        {
          ros::Time time_now = ros::Time::now();
          ROS_ERROR("TEST: Aborted, take %.3lf s",
            (time_now - time_start_).toSec());
          // resetState();
          break;
        }
      }
    }

  private:
    ros::NodeHandle nh_, pnh_;
    ros::Time time_start_;
    ros::Subscriber sub_, sub_cot_;
    ros::Publisher robot_state_pub_;
    atwork_commander_msgs::RobotState robot_state;

    boost::mutex mutex_;
    double rate_;
    bool test_refbox_;
    double timeout_;
    std::string refbox_topic_;
    std::string refbox_name_;
    bool refbox_received_;

    bool accept_msg_;
    std::string team_name_;
    std::string robot_name_;
    std::vector<RCworkTask> tasks_;
    std::vector<std::string> tray_;

    double moveaway_x_;

    void cotCB(const cot_generator::ShuffledTask::ConstPtr &cotmsg)
    {
      boost::mutex::scoped_lock lock(mutex_);

      ROS_INFO("Received COT Tasks!");
      if (refbox_received_)
        return;

      cot_generator::ShuffledTask cotTask = *cotmsg;

      tasks_.clear();
      ROS_INFO("Start loading tasks");
      // Check if there is any task
      if (cotTask.subtasks.size() == 0)
        ROS_INFO("No tasks in the message");

      RCworkTask t_src(nh_);
      for (unsigned int i = 0; i < cotTask.subtasks.size(); ++i)
      {
        tasks_.push_back(t_src);
        tasks_.at(i).location_description_= cotTask.subtasks.at(i).location_description;
        tasks_.at(i).location_= cotTask.subtasks.at(i).location;
        tasks_.at(i).action_= cotTask.subtasks.at(i).action;
        tasks_.at(i).pause_= cotTask.subtasks.at(i).pause;
        tasks_.at(i).table_height_= cotTask.subtasks.at(i).table_height;
        tasks_.at(i).align_dist_= cotTask.subtasks.at(i).align_dist;
        tasks_.at(i).objects_ = cotTask.subtasks.at(i).object;
        tasks_.at(i).containers_ = cotTask.subtasks.at(i).container;
      }
      printTasks(tasks_);

      if (test_refbox_)
        return;
      refbox_received_ = true;
    }

    void refCB(const atwork_commander_msgs::ObjectTask::ConstPtr &msg)
    {
      boost::mutex::scoped_lock lock(mutex_);

      ROS_INFO("Received RefBox!");
      if (refbox_received_)
        return;

      atwork_commander_msgs::ObjectTask objTask = *msg; //allocate msg into the objTask

      accept_msg_ = true;
      // Check for target receipient
      for (int i = 0; i < objTask.execute_on.size(); i++)
      {
        if (objTask.execute_on[i].robot_name == robot_name_ && objTask.execute_on[i].team_name == team_name_)
          accept_msg_ = true;
      }
      if (!accept_msg_)
        return; //exit the function early

      if (!loadTasks(objTask)) //go to load task function
      {
        ROS_ERROR("Loading task error");
        return;
      }
      ROS_INFO("Shuffling Tasks"); 
      shuffleTasks(tasks_); //Shuffle the task 
      // Sequenced task
      printTasks(tasks_);

      if (test_refbox_)
        return;
      refbox_received_ = true;
    }

    bool waitForRefbox()
    {
      boost::mutex::scoped_lock lock(mutex_);
      if (!refbox_received_)
        time_start_ = ros::Time::now();
      return refbox_received_;
    }

    bool loadTasks(atwork_commander_msgs::ObjectTask msg)
    {
      tasks_.clear(); //clear the task
      ROS_INFO("Start loading tasks"); 
      // Check if there is any task
      if (msg.subtasks.size() == 0) //if there is no any subtask in the Object task msg
          ROS_INFO("No tasks in the message");

      for (unsigned int i = 0; i < msg.subtasks.size(); ++i) 
      {
          bool result = false; 
          RCworkTask t_src(nh_); //create a instance called t_src form the RCworkTask class
          result = t_src.getTTaskSrc(msg.subtasks[i]); //get the Source Task location and postion by comparing the topic data to the location.ymal file data 
          if (!result)
            return false;
          tasks_.push_back(t_src); //push back the data array into the tasks_.

          RCworkTask t_dest(nh_); //create another instance called t_dest from the RCworkTask Class
          result = t_dest.getTTaskDest(msg.subtasks[i]); 
          if (!result)
            return false;
          tasks_.push_back(t_dest);
      }

      // Add an exit task
      RCworkTask t_nav(nh_);
      bool result = t_nav.getNavTask("Exit", 3, 0);
      if (!result)
       return false;
      tasks_.push_back(t_nav);

      return true;
    }

    void printTasks(std::vector<RCworkTask> tasks)
    {
      ROS_INFO("Got %lu tasks", tasks.size());
      for (unsigned int i = 0; i < tasks.size(); ++i)
      {
        ROS_INFO("Task_%d",i);
        tasks.at(i).printTask();
      }
    }

    bool isSameLocation(RCworkTask task1, RCworkTask task2)
    {
      if (task1.location_description_ == task2.location_description_) //if both the elements's lacation_description inside the task vector is the same
        return true;
      return false;
    }

    bool hasObject(RCworkTask task, std::string object) //task is the place object task
    {
      for (unsigned int i = 0; i < task.objects_.size(); ++i)
      {
        if (task.objects_.at(i) == object) //comparing between the pick_up and place object  
          return true;
      }
      return false;
    }

    void mergeTasksByLocation(std::vector<RCworkTask> &tasks,
      int max_object = 3)
    {
      std::vector<RCworkTask>::iterator it = tasks.begin(); 
      for (; it != tasks.end(); ) //iterates throught the element in RCworkTask vector using iterators and ponts each element start from it.
      {
        std::vector<RCworkTask>::iterator itt = it+1; 
        for (; itt != tasks.end(); ) //iterates the elements again by starting from it+1.
        {
          if (isSameLocation(*itt,*it))
          {
            //combining the same task (it and itt) together
            it->objects_.push_back(itt->objects_.at(0)); 
            it->containers_.push_back(itt->containers_.at(0));
            //erase the itt task after combining both.
            itt = tasks.erase(itt);


            if(it->objects_.size() >= max_object) //if the object size inside the 'it' element is more than three. 
              break;
          }
          else
            ++itt;
        }
        ++it;
      }
    }

    void addTasks(std::vector<RCworkTask> &dest_tasks,
      std::vector<RCworkTask> src_tasks)
    {
      for (unsigned int i = 0; i < src_tasks.size(); ++i)
        dest_tasks.push_back(src_tasks.at(i));
    }

    void shuffleTasks(std::vector<RCworkTask> &tasks)
    {
      std::vector<RCworkTask> pickup_tasks;
      std::vector<RCworkTask> place_tasks;
      std::vector<RCworkTask> nav_tasks;

      pickup_tasks.clear();
      place_tasks.clear();
      nav_tasks.clear();

      //categorized the task into PICKUP, PLACE and EXIT cluster.
      for (unsigned int i = 0; i < tasks.size(); ++i)
      {
        std::string key_1 = "PICKUP";
        std::string key_2 = "PLACE";
        std::string key_3 = "EXIT";
        std::size_t found_1 = tasks.at(i).action_.rfind(key_1);
        std::size_t found_2 = tasks.at(i).action_.rfind(key_2);
        std::size_t found_3 = tasks.at(i).action_.rfind(key_3);

        if (found_1 != std::string::npos)
          pickup_tasks.push_back(tasks.at(i));
        else if (found_2 != std::string::npos)
          place_tasks.push_back(tasks.at(i));
        else if (found_3 != std::string::npos)
          nav_tasks.push_back(tasks.at(i));
      }

      // Merge tasks with same source location
      mergeTasksByLocation(pickup_tasks);

      // Sort pickup tasks by quantity of object
      std::sort(pickup_tasks.begin(), pickup_tasks.end(),taskSort);

      tasks.clear();
      std::vector<RCworkTask>::iterator it = pickup_tasks.begin(); //it is the iterations of Pick_Up task, start from first element.

      //this for loop is finding the place location of each object inside the pickup task, and push back it into temp_tasks vector.
      //then merge it into pickup and place task together, and push it into the vector.
      //then continue until the last pickup object task
      for (; it != pickup_tasks.end(); )
      {
        tasks.push_back(*it); //** push back the first element of the pickup task into the 'tasks' object.
        std::vector<RCworkTask>temp_tasks; //created a RCworkTask type's vector object called 'temp_tasks'.
        temp_tasks.clear();
        for (unsigned int i = 0; i < it->objects_.size(); ++i) //for loop i times, i is the number of object in the pick_up taks.
        {
          std::vector<RCworkTask>::iterator itt = place_tasks.begin();
          for (; itt != place_tasks.end(); ) //iterates throught the place task obj
          {
            if (hasObject(*itt, it->objects_.at(i))) //if the place task object is matching the pick task object 
            {
              //ROS_INFO("Current got tasks:%lu", tasks.size());
              temp_tasks.push_back(*itt); //
              //tasks.push_back(*itt);
              itt = place_tasks.erase(itt);
              break;
            }
            else
              ++itt;
          }
        }

        mergeTasksByLocation(temp_tasks); 
        addTasks(tasks, temp_tasks);
        ++it;
      }

      it = nav_tasks.begin();
      for (; it != nav_tasks.end(); )
      {
        tasks.push_back(*it);
        ++it;
      }
      //printTasks(nav_tasks);
    }

    void changeVisionState(double state_2d, double state_dl)
    {
      nh_.setParam("/aricc_2d_vision/Medium/vision_state" , state_2d);
      nh_.setParam("/aricc_2d_vision/Medium/vision_state_dl", state_dl);
    }

    void updateTaskList()
    {
      tasks_.erase(tasks_.begin());
      ROS_INFO("Task list left %lu tasks", tasks_.size());
    }

    StateEnum taskStep()
    {
      if (tasks_[0].now_ != tasks_[0].last_)
        ROS_INFO(ANSI_COLOR_GREEN "\n<-------- State now: %s -------->\n" ANSI_COLOR_RESET, tasks_[0].toString().c_str());

      tasks_[0].last_ = tasks_[0].now_;

      StateEnum state;
      geometry_msgs::Pose2D basePose;

      switch (tasks_[0].now_)
      {
        case kRobotMoveToTable:
          changeVisionState(1, 3);
          // Comment line below if any workstation is skipped
          state = gns_->moveBaseGlobal(tasks_[0].location_);
          // Uncomment code to skip cetain workstation
          // if (tasks_[0].location_description_ == "WS10" || tasks_[0].location_description_ == "WS18")
          // {
          //   ROS_INFO(ANSI_COLOR_GREEN "\nSkip WS\n");
          //   tasks_[0].now_ = kPause;
          // }
          // else {
          //   state = gns_->moveBaseGlobal(tasks_[0].location_);
          // }
         if (state == SUCCEEDED)
         {
            if (tasks_[0].action_ == "EXIT")
            {
              ROS_INFO("Task action EXIT!");
              tasks_[0].now_ = kPause;
            }
            else
            {
              ROS_WARN("Aligning to table!");
              tasks_[0].now_ = kRobotAlignToTable;
            }
         }
         else if (state == ABORTED)
         {
           ROS_INFO("global move base abort");
           tasks_[0].now_ = kCancel;
         }
         break;

        case kRobotAlignToTable:
          if (tasks_[0].align_dist_ < 0)
          {
            // START, EXIT, 0cm workstation; No alignment needed!
            basePose.x = 0.0;
            basePose.y = 0.0;
            basePose.theta = 0.0;
            state = gns_->moveBaseLocal(basePose);
          }
          else
            state = gns_->moveBaseAlignment(tasks_[0].align_dist_, "align_forward",
                                              tasks_[0].location_description_);
          if (state == SUCCEEDED)
          {
            // Temporarily used to avoid the base from continue moving after aligning due to unknown reason (Communication issue?) by stopping the base again
            basePose.x = 0.0;
            basePose.y = 0.0;
            basePose.theta = 0.0;
            state = gns_->moveBaseLocal(basePose);
            /////////////////////////////////////////

            tasks_[0].now_ = kCheckManipulationTask;
          }
          // tasks_[0].now_ = kCheckNextStation;
          else if (state == ABORTED)
            tasks_[0].now_ = kCancel;
          break;

        case kCheckManipulationTask:
          if (tasks_[0].action_ == "PICKUP_TABLE") tasks_[0].now_ = kRobotLoadObjectsFromTable;
          if (tasks_[0].action_ == "PICKUP_SHELF") tasks_[0].now_ = kRobotLoadObjectsFromShelf;
          if (tasks_[0].action_ == "PICKUP_RTT")   tasks_[0].now_ = kRobotLoadObjectsFromRTT;
          if (tasks_[0].action_ == "PICKUP_COT")   tasks_[0].now_ = kRobotCotPick;
          if (tasks_[0].action_ == "PICKUP_OCT")   tasks_[0].now_ = kRobotOctPick;
          if (tasks_[0].action_ == "PLACE_TABLE")  tasks_[0].now_ = kRobotUnloadObjectsToTable;
          if (tasks_[0].action_ == "PLACE_RTT")    tasks_[0].now_ = kRobotUnloadRTT;
          if (tasks_[0].action_ == "PLACE_SHELF")  tasks_[0].now_ = kRobotUnloadObjectsToShelf;
          if (tasks_[0].action_ == "PLACE_HOLE")   tasks_[0].now_ = kRobotUnloadObjectsToHole;
          if (tasks_[0].action_ == "PLACE_ROBOT")  tasks_[0].now_ = kRobotMoveAway;
          break;

        case kRobotLoadObjectsFromTable:
          changeVisionState(2,  1);
          state = gas_->pickObject(tasks_[0].objects_, tray_, tasks_[0].table_height_);
          if (state == SUCCEEDED || state == ABORTED)
            tasks_[0].now_ = kCheckNextStation;
         break;

        case kRobotLoadObjectsFromShelf:
          changeVisionState(2, 1);
          state = gas_->pickShelf(tasks_[0].objects_, tray_, tasks_[0].table_height_);
          if (state == SUCCEEDED || state == ABORTED)
            tasks_[0].now_ = kCheckNextStation;
          else if (state == SUCCEEDED || state == ABORTED)
            tasks_[0].now_ = kRobotAlignToTable;
         break;

        case kRobotLoadObjectsFromRTT:
          changeVisionState(2, 2);
          state = gas_->pickRTT(tasks_[0].objects_, tray_, tasks_[0].table_height_);
          if (state == SUCCEEDED || state == ABORTED)
            tasks_[0].now_ = kCheckNextStation;
         break;

        case kRobotCotPick:
          changeVisionState(2, 1);
          state = gas_->cotPick(tasks_[0].objects_, tray_, tasks_[0].table_height_);
          if (state == SUCCEEDED || state == ABORTED)
            tasks_[0].now_ = kCheckNextStation;
         break;

        case kRobotOctPick:
          changeVisionState(2, 3);
          state = gas_->octPick(tasks_[0].objects_, tray_, tasks_[0].table_height_);
          if (state == SUCCEEDED || state == ABORTED)
            tasks_[0].now_ = kCheckNextStation;
         break;

        case kRobotUnloadObjectsToTable:
        changeVisionState(2, 3);
          state = gas_->placeObject(tasks_[0].objects_, tasks_[0].containers_, tray_, tasks_[0].table_height_);
          if (state == SUCCEEDED || state == ABORTED)
            tasks_[0].now_ = kCheckNextStation;
          break;

        case kRobotUnloadRTT:
          changeVisionState(2, 3);
          state = gas_->placeObject(tasks_[0].objects_, tasks_[0].containers_, tray_, tasks_[0].table_height_);
          if (state == SUCCEEDED || state == ABORTED)
            tasks_[0].now_ = kCheckNextStation;
          break;

        case kRobotUnloadObjectsToHole:
          changeVisionState(2, 3);
          state = gas_->placeCavity(tasks_[0].objects_, tray_, tasks_[0].table_height_);
          if (state == SUCCEEDED || state == ABORTED)
            tasks_[0].now_ = kCheckNextStation;
          break;


        case kRobotUnloadObjectsToShelf:
          changeVisionState(2, 3);
          state = gas_->placeShelf(tasks_[0].objects_, tasks_[0].containers_, tray_);
          if (state == SUCCEEDED || state == ABORTED)
            tasks_[0].now_ = kCheckNextStation;
         break;

        case kCheckNextStation:
          if (tasks_[0].location_description_ == tasks_[1].location_description_)
            tasks_[0].now_ = kAlignStationCentre;
          else
            tasks_[0].now_ = kRobotMoveAway;
          break;

        case kAlignStationCentre:
          state = gns_->moveBaseAlignment(tasks_[1].align_dist_, "align_centre",
                                            tasks_[1].location_description_);
          if (state == SUCCEEDED)
          {
            sleep(tasks_[0].pause_);
            updateTaskList();
            tasks_[0].now_ = kCheckManipulationTask;
            if (tasks_.size() == 0)
              return SUCCEEDED;
          }
          break;

        case kRobotMoveAway:
          basePose.x = moveaway_x_; // -0.10
          basePose.y = 0.0;
          basePose.theta = 0.0;

          state = gns_->moveBaseLocal(basePose);
          if (state == SUCCEEDED)
            tasks_[0].now_ = kPause;
          else if (state == ABORTED)
            tasks_[0].now_ = kCancel;
          break;

        case kPause:
          sleep(tasks_[0].pause_);
          updateTaskList();
          if (tasks_.size() == 0)
            return SUCCEEDED;
          break;

        case kCancel:
          ROS_WARN("Task ABORTED, cancelling current task!");
          sleep(tasks_[0].pause_);
          updateTaskList();
          if (tasks_.size() == 0)
          {
            refbox_received_ = false;
            return ABORTED;
          }
          break;

        default:
        break;
      }
      return ACTIVE;
    }
};

int main(int argc, char **argv)
{
  ros::init(argc,argv, "aricc_test");

  TEST test; //contructor

  if (!test.init())
  {
    ROS_ERROR("RoboCup@Work Competition initialization failed!");
    return 0;
  }

  test.spin();
  return 0;
}
