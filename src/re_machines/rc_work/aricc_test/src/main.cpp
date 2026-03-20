#include <ros/ros.h> 

#include <aricc_rcwork_task/rcwork_task.h> 
 
#include <geometry_msgs/Pose2D.h>  

#include <cot_generator/ShuffledTask.h> 
#include <cot_generator/Transport.h> 
#include <std_msgs/String.h>

// Added by sk
#include <tf/transform_listener.h>
#include <geometry_msgs/PoseStamped.h>
#include <nav_msgs/GetPlan.h>
#include <tf/tf.h>
#include <vector>
#include <cmath>
#include <limits>
#include <algorithm>
#include <pick_and_place_control/pick_and_place.h> 
#include <unordered_set> 
#include <set>

#include <splackie_speaker/speaker_lib.h>


bool taskSort( RCworkTask i, RCworkTask j)
{
  return (i.objects_.size() > j.objects_.size());
}


class TEST
{
  private:
    ros::ServiceClient make_plan_client_;
    MoveBasePtr gns_;
    ActionStatesPtr gas_;

  public:
    TEST() :
      pnh_("~"),
      refbox_received_(false),
      rate_(5),
      speaker_(nh_)
      {}

    ~TEST(void)
    {
      sub_.shutdown();
    }

    bool init()
    {
      pnh_.param<double>("rate", rate_, 5);
      pnh_.param<bool>("test_refbox", test_refbox_, false);
      pnh_.param<std::string>("team_name", team_name_, "RoboErectus");
      pnh_.param<std::string>("robot_name", robot_name_, "RoboErectus");
      pnh_.param<std::string>("refbox_name", refbox_name_,"atwork_commander");
      pnh_.param<double>("moveaway_x", moveaway_x_, -0.10);
      pnh_.param<double>("specialmoveaway", specialmoveaway, -0.10);
      

      sub_ = nh_.subscribe(std::string("/") + refbox_name_ + "/object_task", 1, &TEST::refCB, this);
      pub_event_out_ = nh_.advertise<std_msgs::String>("re_pick_led", 1);

      // Subcribe to a topic "/refbox_name_/suffled_task", Queue size 1, cotCB callback.
      sub_cot_ = nh_.subscribe(std::string("/") + refbox_name_ + "/shuffled_task", 1, &TEST::cotCB, this);

      robot_state_pub_ = nh_.advertise<atwork_commander_msgs::RobotState>(std::string("/") + refbox_name_ + "/robot_state", 1);
      robot_state.sender.team_name = team_name_;
      robot_state.sender.robot_name = robot_name_;
      last_task = "Empty";
      make_plan_client_ = nh_.serviceClient<nav_msgs::GetPlan>("/move_base_node/make_plan");
      unsigned int cnt = 0;
      while (!make_plan_client_.waitForExistence(ros::Duration(5.0)))
      {
        ROS_ERROR("Check the navigation server [Please launch]");
        if (++cnt == 5)
          return false;
      }
      

      accept_msg_ = false;

      tray_.clear();
      tray_.resize(3, "empty");
      timeout_ = 250; //see re_states action_state if changing timeout for RTT

      if (test_refbox_) return true;

      gns_ = MoveBasePtr(new MoveBase());
      gas_ = ActionStatesPtr(new ActionStates(timeout_));

      ROS_INFO(ANSI_COLOR_GREEN "Starting aricc_test..." ANSI_COLOR_RESET);

      return true;
    }

    void spin()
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
          msg.data="success";
          pub_event_out_.publish(msg);
          ros::Time time_now = ros::Time::now();
          ROS_INFO(ANSI_COLOR_GREEN "TEST: Succeeded, take %.3lf s" ANSI_COLOR_RESET,
            (time_now - time_start_).toSec());
          // resetState();
          break;
        }
        else if (state == ABORTED)
        {
          msg.data="abort";
          pub_event_out_.publish(msg);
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
    ros::Publisher pub_event_out_;
    tf::TransformListener tf_listener_;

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
    std::string last_task;
    std::vector<RCworkTask> tasks_;
    std::vector<std::string> tray_;
    std::vector<std::string> visitedStations;
    bool sameloc_pick = false;
    std_msgs::String msg;
    double moveaway_x_;
    double specialmoveaway;
    splackie_speaker::SpeakerLib speaker_;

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
      //Print the task received by the committee
      printTasks(tasks_);

      for (size_t i = tasks_.size(); i-- > 0; )
      {
        // Inverse iterate to find indices of common elements and remove them
        for (size_t index = tasks_[i].objects_.size(); index-- > 0; ) {
            if (tasks_[i].objects_[index].find("Wrench") != std::string::npos || tasks_[i].objects_[index].find("AllenKey") != std::string::npos) {
                ROS_INFO("Wrench or AllenKey at index %zu", index);
                tasks_[i].objects_.erase(tasks_[i].objects_.begin() + index);
                tasks_[i].containers_.erase(tasks_[i].containers_.begin() + index);
            }
        }
      }
     
      ROS_INFO("New_task Tasks");
      std::vector<RCworkTask> pickup_tasks;
        for (auto& task : tasks_) {
          if (task.action_.find("PICKUP") != std::string::npos) {
            pickup_tasks.push_back(task);
          }
        }
        findTaskWithMostMarks(pickup_tasks, visitedStations);
      tasks_.at(0).printTask();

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

      atwork_commander_msgs::ObjectTask objTask = *msg;

      accept_msg_ = true;
      // Check for target receipient
      for (int i = 0; i < objTask.execute_on.size(); i++)
      {
        if (objTask.execute_on[i].robot_name == robot_name_ && objTask.execute_on[i].team_name == team_name_)
          accept_msg_ = true;
      }
      if (!accept_msg_)
        return;

      if (!loadTasks(objTask))
      {
        ROS_ERROR("Loading task error");
        return;
      }
      ROS_INFO("Shuffling Tasks");
      ROS_INFO("Ori_task Tasks");
      shuffleTasks(tasks_);

      for (size_t i = tasks_.size(); i-- > 0; )
      {
        // Inverse iterate to find indices of common elements and remove them
        for (size_t index = tasks_[i].objects_.size(); index-- > 0; ) {
            if (tasks_[i].objects_[index].find("Wrench") != std::string::npos || tasks_[i].objects_[index].find("AllenKey") != std::string::npos) {
                ROS_INFO("Wrench or AllenKey at index %zu", index);
                tasks_[i].objects_.erase(tasks_[i].objects_.begin() + index);
                tasks_[i].containers_.erase(tasks_[i].containers_.begin() + index);
            }
        }
      }
      // Sequenced task
      printTasks(tasks_);

      ROS_INFO("New_task Tasks");
      std::vector<RCworkTask> pickup_tasks;
          for (auto& task : tasks_) {
            if (task.action_.find("PICKUP") != std::string::npos) {
              pickup_tasks.push_back(task);
            }
          }
          findTaskWithMostMarks(pickup_tasks, visitedStations);
      tasks_.at(0).printTask();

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
      tasks_.clear();
      ROS_INFO("Start loading tasks");
      // Check if there is any task
      if (msg.subtasks.size() == 0)
          ROS_INFO("No tasks in the message");

      for (unsigned int i = 0; i < msg.subtasks.size(); ++i)
      {
          bool result = false;
          RCworkTask t_src(nh_);
          result = t_src.getTTaskSrc(msg.subtasks[i]);
          if (!result)
            return false;
          tasks_.push_back(t_src);

          RCworkTask t_dest(nh_);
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

    // Function to calculate marks for each task based on the number of objects, action type, and whether the station has been visited
    void calculateTaskMarks(RCworkTask& task, const std::vector<std::string>& visited_stations) {
        
            int num_objects = task.objects_.size();
            int pickup_shelf_marks, place_hole_marks, place_shelf_marks, normal_marks, pickup_rtt_marks;
            task.marks_ = 0;

            //set for launch file to configure the value
            pnh_.param("pickup_shelf_marks", pickup_shelf_marks, 200);
            pnh_.param("place_hole_marks", place_hole_marks, 200);
            pnh_.param("place_shelf_marks", place_shelf_marks, 150);
            pnh_.param("normal_marks", normal_marks, 100);
            pnh_.param("pickup_rtt_marks", pickup_rtt_marks, 1);

            if (task.action_ == "PICKUP_SHELF"){
              task.marks_ = num_objects * pickup_shelf_marks;
            }

            else if (task.action_ == "PLACE_HOLE") {
                task.marks_ = num_objects * place_hole_marks;   // Example: 150 marks per object for place actions
            }

            else if (task.action_ == "PLACE_SHELF") {
                task.marks_ = num_objects * place_shelf_marks;   // Example: 150 marks per object for place actions
            }

            else if (task.action_ == "PICKUP_TABLE") {
                task.marks_ = num_objects * normal_marks;  // Example: 100 marks per object for pickup actions
            }

            else if (task.action_ == "PLACE_TABLE"){
                task.marks_ = num_objects * normal_marks;
            }

            else if (task.action_ == "PICKUP_RTT") {
                task.marks_ = num_objects * pickup_rtt_marks;   // Example: 1 marks per object for place actions
            }

            // Add 100 marks if the station has not been visited
            if (std::find(visited_stations.begin(), visited_stations.end(), task.location_description_) == visited_stations.end()) 
            {
              task.marks_ += 100;
            }
            // if the task location == to last_location, and only for placing
            else if (task.location_description_ == last_task)
            {
              task.marks_ += 1000;
              sameloc_pick = true;
            }
    }

    // Function to find the task with the most objects and nearest location
    void findTaskWithMostMarks(std::vector<RCworkTask> &tasks, std::vector<std::string> &visited_stations) 
    {
      if (tasks.empty()) {
          ROS_WARN("No tasks to process.");
          return;
      }

      // Step 1: Calculate marks for all tasks
      for (auto &task : tasks) {
        calculateTaskMarks(task, visited_stations);
      }

      // Step 2: Find the highest marks
      int highest_marks = std::max_element(tasks.begin(), tasks.end(),
                                          [](const RCworkTask &a, const RCworkTask &b) {
                                              return a.marks_ < b.marks_;
                                          })->marks_;

      // Step 3: Collect all tasks with the highest marks
      std::vector<RCworkTask*> candidates;
      for (auto &task : tasks) {
          if (task.marks_ == highest_marks) {
              candidates.push_back(&task);
          }
    }

    // Step 4: Determine the nearest task if multiple candidates have the highest marks
    RCworkTask* nearest_task = findNearestTask(candidates);

    // Step 5: Move the nearest task with highest marks to the front if found
    if (nearest_task) {
        auto it = std::find(tasks_.begin(), tasks_.end(), *nearest_task);
        if (it != tasks_.end()) {
            std::iter_swap(tasks_.begin(), it);
            ROS_INFO("Moved the selected task with most marks and nearest location to the first position.");
        }
    }
  }

    RCworkTask* findNearestTask(std::vector<RCworkTask*> &candidates) {

        geometry_msgs::PoseStamped start_pose, start_pose_map;
        start_pose.header.frame_id = "base_link";
        start_pose.pose.orientation.w = 1.0;

        try {
            tf_listener_.waitForTransform("map", "base_link", ros::Time(0), ros::Duration(3.0));
            tf_listener_.transformPose("map", start_pose, start_pose_map);
        } catch (const tf::TransformException &ex) {
            ROS_ERROR("TF Exception: %s", ex.what());
            return nullptr;
        }

        double min_distance = std::numeric_limits<double>::max();
        RCworkTask* nearest_task = nullptr;

        for (auto* task : candidates) {
            nav_msgs::GetPlan srv;
            geometry_msgs::PoseStamped goal_pose_stamped;
            goal_pose_stamped.header.frame_id = "map";
            goal_pose_stamped.pose = task->location_;

            srv.request.start = start_pose_map;
            srv.request.goal = goal_pose_stamped;
            srv.request.tolerance = 0.1;

              if (make_plan_client_.call(srv) && !srv.response.plan.poses.empty()) {
                  double distance = calculateDistance(srv.response.plan.poses);
                  ROS_INFO("distance with %s is %f for %s", task -> location_description_.c_str(), distance, task -> action_.c_str());
                  if (distance < min_distance && distance != 0) {
                      min_distance = distance;
                      nearest_task = task;
                  }
              } else {
                  ROS_WARN("Failed to get plan for task.");
              }
          }
          
          return nearest_task;
    }

    double calculateDistance(const std::vector<geometry_msgs::PoseStamped>& plan) {
        double distance = 0.0;
        geometry_msgs::PoseStamped prev_pose;
        for (const auto& pose : plan) {
            if (!prev_pose.pose.position.x == 0.0 && !prev_pose.pose.position.y == 0.0) {
                double dx = pose.pose.position.x - prev_pose.pose.position.x;
                double dy = pose.pose.position.y - prev_pose.pose.position.y;
                distance += std::sqrt(dx * dx + dy * dy);
            }
            prev_pose = pose;
        }
        return distance;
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
      if (task1.location_description_ == task2.location_description_)
        return true;
      return false;
    }

    bool hasObject(RCworkTask task, std::string object)
    {
      for (unsigned int i = 0; i < task.objects_.size(); ++i)
      {
        if (task.objects_.at(i) == object)
          return true;
      }
      return false;
    }

    void mergeTasksByLocation(std::vector<RCworkTask> &tasks,
      int max_object = 3)
    {
      std::vector<RCworkTask>::iterator it = tasks.begin();
      for (; it != tasks.end(); )
      {
        std::vector<RCworkTask>::iterator itt = it+1;
        for (; itt != tasks.end(); )
        {
          if (isSameLocation(*itt,*it))
          {
            it->objects_.push_back(itt->objects_.at(0));
            it->containers_.push_back(itt->containers_.at(0));
            itt = tasks.erase(itt);
            if(it->objects_.size() >= max_object)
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
      std::vector<RCworkTask>::iterator it = pickup_tasks.begin();
      for (; it != pickup_tasks.end(); )
      {
        tasks.push_back(*it);
        std::vector<RCworkTask>temp_tasks;
        temp_tasks.clear();
        for (unsigned int i = 0; i < it->objects_.size(); ++i)
        {
          std::vector<RCworkTask>::iterator itt =place_tasks.begin();
          for (; itt != place_tasks.end(); )
          {
            if (hasObject(*itt, it->objects_.at(i)))
            {
              //ROS_INFO("Current got tasks:%lu", tasks.size());
              temp_tasks.push_back(*itt);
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

    void updateTaskList(std::string specialcase)
    {
      sameloc_pick = false;
      // erase the first task, so the next task_[1] becomes task_[0]
      if (tasks_[0].action_.find("PICKUP") != std::string::npos)
      {
        tasks_.erase(tasks_.begin());
      }
      else if (tasks_[0].action_.find("PLACE") != std::string::npos && tasks_[0].objects_.size() == 0)
      {
        tasks_.erase(tasks_.begin());
      }
      
      ROS_INFO("Task list left %lu tasks", tasks_.size());
      // "skip" represents the current location same as the last location
      // skip the whole process if the current action is "EXIT"
      // if (specialcase == "skip"){
      //   ROS_ERROR("Current location same as previous location");
      //   tasks_.at(0).printTask();
      //   tasks_[0].now_ = kRobotAlignToTable;
      //   return;
      // }
      // if (tasks_[0].action_ == "EXIT"){
      //   ROS_ERROR("Current task: EXIT");
      //   tasks_.at(0).printTask();
      //   return SUCCEEDED;
      // }

      // Determine the state of the tray
      int emptySlots = 0;
      for (const std::string& slot : tray_) {
          if (slot == "empty") {
              emptySlots++;
          }
      }

      // find task to pick on same station and able to pick
      for (int i = 0; i < tasks_.size(); ++i){
        if (tasks_[i].location_description_ == last_task && tasks_[i].objects_.size() <= emptySlots && tasks_[i].action_.find("PICKUP") != std::string::npos){
          std::swap(tasks_[0], tasks_[i]);
          // sameloc_pick is a global variable that indicate is there any task to pick on same station
          sameloc_pick = true;
          break;
        }
      }
      
      if (sameloc_pick){
        ROS_INFO("Object can be picked on same station");
      }
      // Perform different actions based on the state of the tray
      else if (emptySlots == 3) {
          // Tray is completely empty
          bool tasktopick = false;
          ROS_INFO("Tray is completely empty. Performing action for an empty tray.");
          // find the pick action with the most marks and nearest
          std::vector<RCworkTask> pickup_tasks;
          for (auto& task : tasks_) {
            if (task.action_.find("PICKUP") != std::string::npos) {
              pickup_tasks.push_back(task);
              tasktopick = true;
            }
          }
          if (tasktopick){
            findTaskWithMostMarks(pickup_tasks, visitedStations);
          } else {
              ROS_INFO("No any picking tasks");
              if (tasks_.empty()) {
                  ROS_INFO("No tasks available to check.");
                  return;
              }
              std::vector<RCworkTask> unvisitedTasks;  
              for (const auto& task : tasks_) {
                  auto found = std::find(visitedStations.begin(), visitedStations.end(), task.location_description_) != visitedStations.end();
                  if (!found) {
                      unvisitedTasks.push_back(task);
                  } else {
                      ROS_INFO("Location is visited and will be removed: %s", task.location_description_.c_str());
                  }
              }
              tasks_ = std::move(unvisitedTasks);  // Replace the old task list with the filtered list
          }



      } else if (emptySlots == 2) {
          // Tray has one object
          ROS_INFO("Tray contains one object. Performing action for tray with one object.");
          handleTrayWithOneObject();

      } else if (emptySlots == 1) {
          // Tray has two objects
          ROS_INFO("Tray contains two objects. Performing action for tray with two objects.");
          handleTrayWithTwoObject();

      } else if (emptySlots == 0) {
          // Tray is completely filled
          ROS_INFO("Tray is completely filled. Performing action for completely filled tray.");
          handleTrayWithFull();

      } else {
          // This case shouldn't occur unless there's an error in tray state
          ROS_ERROR("Invalid tray state detected. Performing default action.");
      }

      ROS_ERROR("Current task");
      tasks_.at(0).printTask();
    }

    void handleTrayWithOneObject(){
      // find pickup task with 2 object
          bool pickTwoObjects = false;
          std::vector<RCworkTask> pickup_task;
          for (auto& task : tasks_) {
              if (task.action_.find("PICKUP") != std::string::npos && task.objects_.size() <= 2) {
                  pickup_task.push_back(task);
                  pickTwoObjects = true;
              }
          }
          if (pickTwoObjects) {
            findTaskWithMostMarks(pickup_task, visitedStations);
          } else {
            // If there is no pick up 2 object, place the only object
            bool match_found = false;
            for (const auto& tray_object : tray_) {
                bool breakouter = false;  // This needs to be declared outside the innermost loop if used there.

                for (int i = 0; i < tasks_.size(); i++) {
                    if (tasks_[i].action_.find("PLACE") != std::string::npos) {
                        // Loop through each object in the task
                        for (const auto& task_object : tasks_[i].objects_) {
                            // if (tray_object.find(task_object) != std::string::npos || task_object.find(tray_object) != std::string::npos) 
                            if (tray_object == task_object)
                            {
                                ROS_INFO("Object on tray and action are found");
                                match_found = true;
                                std::swap(tasks_[0], tasks_[i]);
                                breakouter = true;
                                break;
                            }
                        }
                        if (breakouter) break;  // If a match is found, exit the loop over tasks
                    }
                }

                if (breakouter) break;  // If a match is found, exit the loop over tray objects
            }

            if (!match_found) {
                ROS_WARN("No matching objects found between the tray and the task objects");
            }

          }
      }
    
    void handleTrayWithTwoObject(){
       // Prioritize place action that can place both objects on the tray
          bool placeTwoObjects = false;
          for (int i = 0; i < tasks_.size(); ++i) {
              if (tasks_[i].action_.find("PLACE") != std::string::npos && tasks_[i].objects_.size() == 2) {
                  // Check if the objects on the tray match the objects in the task
                ROS_WARN("Placing task with 2 objs, %s", tasks_[i].location_description_.c_str());
                int check = 0;
                bool breakouter = false;
                for (const auto& tray_object : tray_) {
                  if (breakouter){
                    break;
                  }
                  for (const auto& task_object : tasks_[i].objects_){
                    if (task_object.find(tray_object) != std::string::npos){
                      ROS_INFO("comparing successful: %s and %s", task_object.c_str(), tray_object.c_str());
                      check +=1;             
                      if (check == 2){
                        breakouter = true;
                        break;
                      }
                    }
                  }
                }
                if (check == 2) {
                    placeTwoObjects = true;
                    std::swap(tasks_[0], tasks_[i]);
                    break;
                  } else {
                    ROS_INFO("No both object match");
                  }
              }
            }
            // filled the tray to full 
            if (!placeTwoObjects) {
              bool pickplaceObject = false;
              std::vector<RCworkTask> pickplace_task;
              std::unordered_set<int> addedTaskIndices;  // To prevent duplicates

              for (const auto& tray_object : tray_) {
                  for (int i = 0; i < tasks_.size(); i++) {
                      auto& task = tasks_[i];

                      // Handle PICKUP tasks with exactly one object
                      if (task.action_.find("PICKUP") != std::string::npos && task.objects_.size() == 1) {
                          if (addedTaskIndices.insert(i).second) { // Check if not already added
                              pickplace_task.push_back(task);
                              pickplaceObject = true;
                          }
                      }

                      // Handle PLACE tasks and check for matches with tray objects
                      if (task.action_.find("PLACE") != std::string::npos) {
                          for (const auto& task_object : task.objects_) {
                              // if (tray_object.find(task_object) != std::string::npos || task_object.find(tray_object) != std::string::npos) 
                              if (tray_object == task_object)
                              {
                                  if (addedTaskIndices.insert(i).second) { // Check if not already added
                                      pickplace_task.push_back(task);
                                      pickplaceObject = true;
                                      break; // Break after finding the first match to avoid duplicates
                                  }
                              }
                          }
                      }
                  }
              }

              if (pickplaceObject) { // Only call if there were any matches
                  findTaskWithMostMarks(pickplace_task, visitedStations);
              } else {
                  ROS_WARN("No tasks were found matching the criteria for pickup or place.");
              }
          }

        }
      
    
    void handleTrayWithFull(){
      // Check if any object string on the tray matches any of the task's objects for place actions
          bool match_found = false;
          bool placeTwoObjects = false;
          std::vector<RCworkTask> place_task;  // Flag to indicate when to break the outer loop
          for (int i = 0; i < tasks_.size(); ++i) {

              if (tasks_[i].action_.find("PLACE") != std::string::npos && tasks_[i].objects_.size() == 2) {
                  // Check if the objects on the tray match the objects in the task
                ROS_WARN("Placing task with 2 objs, %s", tasks_[i].location_description_.c_str());
                int check = 0;
                bool breakouter = false;
                for (const auto& tray_object : tray_) {
                  if (breakouter){
                    break;
                  }
                  for (const auto& task_object : tasks_[i].objects_){
                    if (task_object.find(tray_object) != std::string::npos){
                      ROS_INFO("comparing successful: %s and %s", task_object.c_str(), tray_object.c_str());
                      check +=1;             
                      if (check == 2){
                        breakouter = true;
                        break;
                      }
                    }
                  }
                }
                if (check == 2) {
                    placeTwoObjects = true;
                    std::swap(tasks_[0], tasks_[i]);
                    break;
                  } else {
                    ROS_INFO("No both object match");
                  }
              }
            }
            if (!placeTwoObjects) {
              std::unordered_set<int> addedTaskIndices;  // Keep track of added tasks to avoid duplicates

              for (const auto& tray_object : tray_) {
                  for (int i = 0; i < tasks_.size(); i++) {
                      if (tasks_[i].action_.find("PLACE") == std::string::npos) {
                          continue;  // Skip tasks that are not PLACE actions
                      }

                      bool matchFound = false;
                      for (const auto& task_object : tasks_[i].objects_) {
                          // Check both ways: tray object in task object and task object in tray object
                          // if (tray_object.find(task_object) != std::string::npos || task_object.find(tray_object) != std::string::npos) 
                          if (tray_object == task_object)
                          {
                              matchFound = true;
                              break;
                          }
                      }

                      if (matchFound && addedTaskIndices.insert(i).second) {
                          // If it's a new insertion (task not already added), add the task
                          place_task.push_back(tasks_[i]);
                          match_found = true; // Indicate that at least one match was found
                      }
                  }
              }

              if (!place_task.empty()) {
                  findTaskWithMostMarks(place_task, visitedStations);
              } else if (!match_found) {
                  ROS_WARN("No matching objects found between the tray and the task objects");
              }
          }
    }
    
    void updateVisitedStations(std::string station) {
      // Check if the station has not been visited already
      if (std::find(visitedStations.begin(), visitedStations.end(), station) == visitedStations.end()) {
          // If not visited, add it to the vector
          visitedStations.push_back(station);
        }
    }

    StateEnum taskStep()
    {
      if (tasks_[0].now_ != tasks_[0].last_)
        ROS_INFO(ANSI_COLOR_GREEN "\n<-------- State now: %s -------->\n"
          ANSI_COLOR_RESET, tasks_[0].toString().c_str());
      tasks_[0].last_ = tasks_[0].now_;

      StateEnum state;
      geometry_msgs::Pose2D basePose;


      switch (tasks_[0].now_)
      {
        case kRobotMoveToTable:
          msg.data="moving";
          pub_event_out_.publish(msg);
          speaker_.say("moving_to", {tasks_[0].location_description_});
          changeVisionState(1, 3);

          // Uncomment code to skip cetain workstation
          // this is mainly for competition
          // if (tasks_[0].location_description_ == "WS10" || tasks_[0].location_description_ == "WS18")
          // {
          //   ROS_INFO(ANSI_COLOR_GREEN "\nSkip WS\n");
          //   tasks_[0].now_ = kPause;
          // }
          // else {
          //   state = gns_->moveBaseGlobal(tasks_[0].location_);
          // }

          // Comment line below if any workstation is skipped
          state = gns_->moveBaseGlobal(tasks_[0].location_);
          if (state == SUCCEEDED)
          {
            if (tasks_[0].action_ == "EXIT")
            {
              ROS_INFO("Task action EXIT!");
              tasks_.erase(tasks_.begin());
              tasks_[0].now_ = kPause;
            }
            // else if (last_task == tasks_[0].location_description_)
            // {
            //   ROS_WARN("Same station to place");
            //   tasks_[0].now_ = kCheckManipulationTask;
            // }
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
          msg.data="aligning";
          pub_event_out_.publish(msg);
          if (tasks_[0].align_dist_ < 0)
          {
            // START, EXIT, 0cm workstation; No alignment needed!
            basePose.x = 0.0;
            basePose.y = 0.0;
            basePose.theta = 0.0;
            state = gns_->moveBaseLocal(basePose);
            ros::Duration(1.0).sleep();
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
            ros::Duration(1.0).sleep();
            /////////////////////////////////////////
            updateVisitedStations(tasks_[0].location_description_);
            tasks_[0].now_ = kCheckManipulationTask; //kCheckManipulationTask
          }
          // tasks_[0].now_ = kCheckNextStation;
          else if (state == ABORTED)
            tasks_[0].now_ = kCancel;
          break;

        case kCheckManipulationTask:
          ros::param::set("manipulation_ws",tasks_[0].location_description_);
          if (tasks_[0].action_ == "PICKUP_TABLE") tasks_[0].now_ = kRobotLoadObjectsFromTable;
          if (tasks_[0].action_ == "PICKUP_SHELF") tasks_[0].now_ = kRobotLoadObjectsFromShelf;
          if (tasks_[0].action_ == "PICKUP_RTT")   tasks_[0].now_ = kCheckNextStation; //kRobotLoadObjectsFromRTT
          if (tasks_[0].action_ == "PICKUP_COT")   tasks_[0].now_ = kRobotCotPick;
          if (tasks_[0].action_ == "PICKUP_OCT")   tasks_[0].now_ = kRobotOctPick;
          if (tasks_[0].action_ == "PLACE_TABLE")  tasks_[0].now_ = kRobotUnloadObjectsToTable;
          if (tasks_[0].action_ == "PLACE_RTT")    tasks_[0].now_ = kCheckNextStation;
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

        // case kRobotOctPick:
        //   changeVisionState(2, 3);
        //   state = gas_->octPick(tasks_[0].objects_, tray_, tasks_[0].table_height_);
        //   if (state == SUCCEEDED || state == ABORTED)
        //     tasks_[0].now_ = kCheckNextStation;
        //  break;

        case kRobotUnloadObjectsToTable:
        {
          changeVisionState(2, 3);
          // Convert tray_ to a set for quick lookup
          std::unordered_set<std::string> set1(tray_.begin(), tray_.end());

          state = gas_->placeObject(tasks_[0].objects_, tasks_[0].containers_, tray_, tasks_[0].table_height_);
          
          // Use a set to track common elements
          std::unordered_set<std::string> commonElements;

          // Find common elements between set1 and tasks_[0].objects_
          for (const auto& obj : tasks_[0].objects_) {
              if (set1.find(obj) != set1.end()) {
                  commonElements.insert(obj);
              }
          }

          // Inverse iterate to find indices of common elements and remove them
          for (size_t index = tasks_[0].objects_.size(); index-- > 0; ) {
              if (commonElements.find(tasks_[0].objects_[index]) != commonElements.end()) {
                  ROS_INFO("Common element at index %zu", index);
                  tasks_[0].objects_.erase(tasks_[0].objects_.begin() + index);
                  tasks_[0].containers_.erase(tasks_[0].containers_.begin() + index);
              }
          }

          if (state == SUCCEEDED || state == ABORTED)
            tasks_[0].now_ = kCheckNextStation;
          break;
        }
        // case kRobotUnloadRTT:
        //   changeVisionState(2, 3);
        //   state = gas_->placeObject(tasks_[0].objects_, tasks_[0].containers_, tray_, tasks_[0].table_height_);
        //   if (state == SUCCEEDED || state == ABORTED)
        //     tasks_[0].now_ = kCheckNextStation;
        //   break;

        case kRobotUnloadObjectsToHole:
        {
          changeVisionState(2, 3);
          // Convert tray_ to a set for quick lookup
          std::unordered_set<std::string> set1(tray_.begin(), tray_.end());

          state = gas_->placeCavity(tasks_[0].objects_, tray_, tasks_[0].table_height_);
          // Use a set to track common elements
          std::unordered_set<std::string> commonElements;

          // Find common elements between set1 and tasks_[0].objects_
          for (const auto& obj : tasks_[0].objects_) {
              if (set1.find(obj) != set1.end()) {
                  commonElements.insert(obj);
              }
          }

          // Inverse iterate to find indices of common elements and remove them
          for (size_t index = tasks_[0].objects_.size(); index-- > 0; ) {
              if (commonElements.find(tasks_[0].objects_[index]) != commonElements.end()) {
                  ROS_INFO("Common element at index %zu", index);
                  tasks_[0].objects_.erase(tasks_[0].objects_.begin() + index);
                  tasks_[0].containers_.erase(tasks_[0].containers_.begin() + index);
              }
          }

          if (state == SUCCEEDED || state == ABORTED)
            tasks_[0].now_ = kCheckNextStation;
          break;
        }

        case kRobotUnloadObjectsToShelf:
        {
          changeVisionState(2, 3);
          // Convert tray_ to a set for quick lookup
          std::unordered_set<std::string> set1(tray_.begin(), tray_.end());
          
          state = gas_->placeShelf(tasks_[0].objects_, tasks_[0].containers_, tray_);
          // Use a set to track common elements
          std::unordered_set<std::string> commonElements;

          // Find common elements between set1 and tasks_[0].objects_
          for (const auto& obj : tasks_[0].objects_) {
              if (set1.find(obj) != set1.end()) {
                  commonElements.insert(obj);
              }
          }

          // Inverse iterate to find indices of common elements and remove them
          for (size_t index = tasks_[0].objects_.size(); index-- > 0; ) {
              if (commonElements.find(tasks_[0].objects_[index]) != commonElements.end()) {
                  ROS_INFO("Common element at index %zu", index);
                  tasks_[0].objects_.erase(tasks_[0].objects_.begin() + index);
                  tasks_[0].containers_.erase(tasks_[0].containers_.begin() + index);
              }
          }
                        
          if (state == SUCCEEDED || state == ABORTED)
            tasks_[0].now_ = kCheckNextStation;
         break;
        }

        case kCheckNextStation:
          msg.data="checknextstation";
          pub_event_out_.publish(msg);
          // ROS_INFO("Running Into");
          // pick.setPose("nav_pose");
          // ROS_INFO("Exiting");
          //Save the performed task
          last_task = tasks_[0].location_description_;
          // update task list to avoid move away then align on same station
          updateTaskList("check tray");
          if (tasks_[0].action_ == "PICKUP_SHELF"){
            tasks_[0].now_ = kPause;
            sameloc_pick = false;
          } else if(sameloc_pick == true){
            tasks_[0].now_ = kCheckManipulationTask;
            sameloc_pick = false;
          } else {
            tasks_[0].now_ = kRobotMoveAway;
            sameloc_pick = false;
          }
          break;

        case kAlignStationCentre: //this is not using for now
          state = gns_->moveBaseAlignment(tasks_[1].align_dist_, "align_centre",
                                            tasks_[1].location_description_);
          if (state == SUCCEEDED)
          {
            sleep(tasks_[0].pause_);
            tasks_[0].now_ = kCheckManipulationTask;
            if (tasks_.size() == 0)
              return SUCCEEDED;
          }
          break;

        case kRobotMoveAway:
          // if(last_task == "WS02")
          // {
          //   ROS_INFO("WS02 turn 90 degree");
          //   basePose.x = specialmoveaway; // -0.2
          //   basePose.y = 0.0;
          //   basePose.theta = 0.0;
          //   state = gns_->moveBaseLocal(basePose);
          //   ros::Duration(1.0).sleep();
          //   //stop
          //   basePose.x = 0.0;
          //   basePose.y = 0.0;
          //   basePose.theta = 0.0;
          //   gns_->moveBaseLocal(basePose);
          //   ros::Duration(1.0).sleep();
          //   //rotate 90 degree counter clock
          //   basePose.x = 0.0;
          //   basePose.y = 0.0;
          //   basePose.theta = 1.57;
          //   gns_->moveBaseLocal(basePose);
          //   ros::Duration(2.0).sleep();
          // }
          // else
          // {
            basePose.x = moveaway_x_; // -0.10 //now is -0.115
            basePose.y = 0.0;
            basePose.theta = 0.0;
            state = gns_->moveBaseLocal(basePose);
            ros::Duration(1.0).sleep();
          // }

          if (state == SUCCEEDED)
          {
            basePose.x = 0.0;
            basePose.y = 0.0;
            basePose.theta = 0.0;
            gns_->moveBaseLocal(basePose);
            ros::Duration(1.0).sleep();
            tasks_[0].now_ = kPause;
          }
          else if (state == ABORTED)
          {
            basePose.x = 0.0;
            basePose.y = 0.0;
            basePose.theta = 0.0;
            gns_->moveBaseLocal(basePose);
            ros::Duration(1.0).sleep();
            tasks_[0].now_ = kCancel;
          }
          break;

        case kPause:
          sleep(tasks_[0].pause_);
          //pass in nothing
          // updateTaskList("check tray"); //check tray means nothing, just remove current task and continue
          
          if (tasks_.size() == 0)
            return SUCCEEDED;
          else {
            tasks_[0].now_ = kRobotMoveToTable;
          }
          break;

        case kCancel:
          ROS_WARN("Task ABORTED, cancelling current task!"); //check tray means nothing, just remove current task and continue
          sleep(tasks_[0].pause_);
          //pass in nothing
          if (tasks_.size() == 0)
          {
            refbox_received_ = false;
            return ABORTED;
          }
          else {
            tasks_[0].now_ = kRobotMoveToTable;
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
  
  TEST test;
  if (!test.init())
  {
    ROS_ERROR("RoboCup@Work Competition initialization failed!");
    return 0;
  }
  test.spin();
  return 0;
}
