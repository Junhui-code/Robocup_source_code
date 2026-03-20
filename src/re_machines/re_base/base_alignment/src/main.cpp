#include <ros/ros.h>
#include <stdio.h>
#include <stdlib.h>
#include <string>
#include <utility>
#include <iostream>
#include <assert.h>
#include <std_msgs/String.h> //delete


#include <actionlib/server/simple_action_server.h>
#include <actionlib/client/simple_action_client.h>
#include <base_alignment/BaseAction.h>
#include <base_local_move/BaseAction.h>

#include <geometry_msgs/Pose2D.h>
#include <tf/transform_listener.h>
#include <aricc_laser_pipeline/BeamDistArray.h>
#include <aricc_utils/geometry_utils.h>

#define ANSI_COLOR_GREEN "\x1b[32m"
#define ANSI_COLOR_RESET "\x1b[0m"

class BaseAction
{
  public:
    typedef actionlib::SimpleActionClient<base_local_move::BaseAction> ActionClient;

    enum StateEnum
    {
      ACTIVE,
      SUCCEEDED,
      ABORTED
    };

    enum TaskEnum
    {
      kAdjustAngle,
      kAdjustDist,
    };

  protected:
    ros::NodeHandle nh_, pnh_;

    ros::Subscriber sub_;
    
    ros::Publisher wait_pub_; //delete it if not working 

    boost::shared_ptr<ActionClient> client_;

    bool is_sent_goal_;

    boost::mutex mutex_;
    boost::mutex beam_mutex_;

    aricc_laser_pipeline::BeamDistArray beam_msg_;

    actionlib::SimpleActionServer<base_alignment::BaseAction> action_;
    std::string action_name_;
    base_alignment::BaseFeedback feedback_;
    base_alignment::BaseResult result_;

    std::string topic_name_;
    TaskEnum task_state_;

    ros::Time time_now_, time_start_;
    double rate_;

    double offset_y_;
    double limit_y_;
    double l_dist_, r_dist_, f_dist_, right_dist_;
    double l_angle_, r_angle_, f_angle_, right_angle_;
    double width_;
    bool angle_enable_;

    double timeout_;
    double align_dist_;

  public:
    BaseAction(std::string name) :
      pnh_("~"),
      is_sent_goal_(false),
      task_state_(kAdjustAngle),
      align_dist_(0),
      offset_y_(0),
      action_(nh_, name, boost::bind(&BaseAction::executeCB, this, _1), false),
      action_name_(name)
      {
        client_.reset(new ActionClient("base_local_move_server", true));

        while (!client_->waitForServer(ros::Duration(5.0)))
        {
          ROS_ERROR("Waiting for base_local_move actionlib!");
        }

        pnh_.param<double>("rate", rate_, 5.0);
        pnh_.param<double>("offset_y", offset_y_, 0.15);
        pnh_.param<double>("robot_width",  width_, 0.44528);
        pnh_.param<double>("align_dist",  align_dist_, 0.105);
        pnh_.param<double>("l_angle", l_angle_, -20.0);
        pnh_.param<double>("f_angle", f_angle_, 10.0);
        pnh_.param<double>("r_angle", r_angle_, 20.0);
        pnh_.param<double>("right_angle", right_angle_, 0);
        pnh_.param<std::string>("topic_name", topic_name_, "/aricc_laser_pipeline/GetBeamDist/output");
        pnh_.param<bool>("angle_enable", angle_enable_, true);

        
        wait_pub_ = nh_.advertise<std_msgs::String>("alignment_status", 1); // delete 

        action_.start();
        ROS_INFO(ANSI_COLOR_GREEN "Starting %s..." ANSI_COLOR_RESET, name.c_str());
      }

    ~BaseAction(void)
    {
      sub_.shutdown();
    }

    void subscribe()
    {
      sub_ = nh_.subscribe(topic_name_, 1, &BaseAction::beamDistCB, this);
      ROS_INFO("Start subscribing: %s", topic_name_.c_str());
    }

    void unsubscribe()
    {
      sub_.shutdown();
    }

    void beamDistCB(const aricc_laser_pipeline::BeamDistArray::ConstPtr &msg)
    {
      boost::mutex::scoped_lock lock(beam_mutex_);
      beam_msg_ = *msg;
      /*
      ROS_INFO("Beam msg: Data is older than %.3lf",  time_diff);
      double time_diff = (ros::Time::now() - beam_msg_.header.stamp).toSec();
      if (fabs(time_diff) < 0.5)
       beam_msg_.push_back(*msg);
      */
    }

    StateEnum stopBase()
    {
      geometry_msgs::Pose2D pose;
      pose.x = 0.0;
      pose.y = 0.0;
      pose.theta = 0.0;
      base_local_move::BaseGoal goal;
      goal.timeout = 60;
      goal.destination = pose;
      client_->sendGoal(goal);
      client_->waitForResult(ros::Duration(0.5));
      if (client_->getState().toString() == "SUCCEEDED")
      {
        is_sent_goal_ = false;
        return SUCCEEDED;
      }
      else if (client_->getState().toString() == "ABORTED")
      {
        is_sent_goal_ = false;
        return ABORTED;
      }
    }

    StateEnum moveBase(geometry_msgs::Pose2D pose)
    {
      if (!is_sent_goal_)
      {
        base_local_move::BaseGoal goal;
        goal.timeout = timeout_/2;
        goal.destination = pose;
        client_->sendGoal(goal);
        is_sent_goal_ = true;
        return ACTIVE;
      }
      if (client_->getState().toString() == "SUCCEEDED")
      {
        is_sent_goal_ = false;
        return SUCCEEDED;
      }
      else if (client_->getState().toString() == "ABORTED")
      {
        is_sent_goal_ = false;
        return ABORTED;
      }
      else
        return ACTIVE;
    }

    double calAdjustAngle()
    {
      double l_angle = aricc_utils::deg2Rad(l_angle_);
      double r_angle = aricc_utils::deg2Rad(r_angle_);
      //double l_angle = aricc_utils::deg2Rad(r_angle_);
      //double r_angle = aricc_utils::deg2Rad(l_angle_);

      double diff = fabs(l_dist_ - r_dist_);
      double dist_1 = fabs(l_dist_*sin(l_angle)) +
        fabs(r_dist_*sin(r_angle));
      double dist_2 = fabs(l_dist_*cos(l_angle)) -
        fabs(r_dist_*cos(r_angle));
      double angle = atan(dist_2/dist_1);
      // ROS_INFO("Dist: (%.3lf, %.3lf)", l_dist_, r_dist_);
      // ROS_INFO("Angle: (%.3lf, %.3lf)", angle, aricc_utils::rad2Deg(angle));
      return angle;
    }

    double calAdjustDist()
    {
      double front_dist = fabs(f_dist_ * cos(aricc_utils::deg2Rad(f_angle_)));
      // double dist = fabs(front_dist - align_dist_);
      double dist = front_dist - align_dist_;
      // ROS_WARN("Dist to move: (%.3lf, %.3lf), Front dist: (%.3lf), Laser dist: (%.3lf), Front angle: (%.3lf)",
      //            dist, align_dist_, front_dist, f_dist_, f_angle_);
      return dist;
    }

    StateEnum adjustAngle()
    {
      geometry_msgs::Pose2D goal;
      boost::mutex::scoped_lock lock(mutex_);

      // ROS_INFO("adjustAngle start");
      if (beam_msg_.values.empty())
      {
        goal.x = 0.0;
        goal.y = 0.0;
        goal.theta = 0.0;
        moveBase(goal);
        return ACTIVE;
      }
      // ROS_INFO("adjustAngle, beam_msg_ active");
      double time_diff = (ros::Time::now() - beam_msg_.header.stamp).toSec();
      if (time_diff > 0.5)
      {
        //ROS_WARN("Beam msg: Data is older than %.3lf",  time_diff);
        goal.x = 0.0;
        goal.y = 0.0;
        goal.theta = 0.0;
        moveBase(goal);
        return ACTIVE;
      }
      // ROS_INFO("adjustAngle, time_diff active");

      unsigned int result = 0;
      for (std::vector<aricc_laser_pipeline::BeamDist>::iterator it = beam_msg_.values.begin(); it != beam_msg_.values.end(); ++it)
      {
        // ROS_INFO("it angle: %.3lf", it->angle);
        // ROS_INFO("it dist: %.3lf", it->distance);
        // ROS_INFO("l angle: %.3lf", l_angle_);
        // ROS_INFO("r angle: %.3lf", r_angle_);
        // ROS_INFO("-----------------------------");
        if (it->angle == l_angle_)
        {
          l_dist_ = it->distance;
          result++;
        }
        if (it->angle == f_angle_)
        {
          f_dist_ = it->distance;
          result++;
        }
        if (it->angle == r_angle_)
        {
          r_dist_ = it->distance;
          result++;
        }
        if (it->angle == right_angle_)
        {
          right_dist_ = it->distance;
          result++;
        }
      }
      if (result != 4)
        return ACTIVE;

      // ROS_INFO("adjustAngle bfr calc");
      double angle = calAdjustAngle();
      // ROS_INFO("Angle: %.3lf", angle);
      if (isnan(angle) || isinf(angle))
        return ABORTED;
      goal.x = 0.0;
      goal.y = 0.0;
      goal.theta = -angle;
      StateEnum state = moveBase(goal);
      // ROS_INFO("Adjusting angle, state: %d", state);

      return state;
    }

    StateEnum adjustDist()
    {
      boost::mutex::scoped_lock lock(mutex_);

      if (beam_msg_.values.empty())
        return ACTIVE;
      double time_diff = (ros::Time::now() - beam_msg_.header.stamp).toSec();
      if (time_diff > 0.5)
      {
        ROS_WARN("Beam msg: Data is older than %.3lf!",  time_diff);
        return ACTIVE;
      }

      unsigned int result = 0;
      for (std::vector<aricc_laser_pipeline::BeamDist>::iterator it = beam_msg_.values.begin(); it !=  beam_msg_.values.end(); ++it)
      {
        if (it->angle == l_angle_)
        {
          l_dist_ = it->distance;
          result++;
        }
        if (it->angle == f_angle_)
        {
          f_dist_ = it->distance;
          result++;
        }
        if (it->angle == r_angle_)
        {
          r_dist_ = it->distance;
          result++;
        }
        if (it->angle == right_angle_)
        {
          right_dist_ = it->distance;
          result++;
        }
      }
      if (result != 4)
        return ACTIVE;

      geometry_msgs::Pose2D goal;
      double dist = calAdjustDist();
      if (isnan(dist) || isinf(dist))
        return ABORTED;
      goal.x = dist;

      /*
      // Calculate y distance
      double limit_dist = -(right_dist_ - (width_/2.0));
      if (offset_y_ <= limit_dist)
        goal.y = limit_dist;
      else
        goal.y = offset_y_;
      goal.theta = 0.0;
      */
      StateEnum state = moveBase(goal);
      //ROS_INFO("dist: %.3lf, %.3lf", right_dist_, limit_dist);
      return state;
    }

    StateEnum alignAngleForward()
    {
      StateEnum state;
      geometry_msgs::Pose2D basePose;

      switch (task_state_)
      {
        case kAdjustAngle:
          if (angle_enable_ == true)
          {
            // ROS_WARN("ANGLE!!!");
            state = adjustAngle();
          }
          else
            state = SUCCEEDED;

          if (state == SUCCEEDED)
            task_state_ = kAdjustDist;
          else if (state == ABORTED)
            return ABORTED;
          break;

        case kAdjustDist:
          state = adjustDist();
          if (state == SUCCEEDED)
            return SUCCEEDED;
          else if (state == ABORTED)
            return ABORTED;
          break;
      }
      return ACTIVE;
    }

    StateEnum alignCentre(std::string workstation)
    {
      tf::TransformListener listener;
      tf::StampedTransform transform;
      try
      {
        listener.waitForTransform("base_link", workstation, ros::Time(0),
                                   ros::Duration(3.0));
        listener.lookupTransform("base_link", workstation,
                                   ros::Time(0), transform);
      }
      catch (tf::TransformException &ex)
      {
        ROS_ERROR("%s", ex.what());
        return ABORTED;
      }

      geometry_msgs::Pose2D goal;
      goal.x = 0.0;
      goal.y = transform.getOrigin().y();
      goal.theta = 0.0;
      ROS_WARN("Aligning to station centre, y: %f", goal.y);
      StateEnum state = moveBase(goal);

      return state;
    }

    void resetState()
    {
      stopBase();
      is_sent_goal_ = false;
      time_start_ = ros::Time::now();
      task_state_ = kAdjustAngle;
      client_->cancelAllGoals();
      unsubscribe();
    }

    int isGoalValid(base_alignment::BaseGoal goal)
    {
      ROS_INFO("%s: Accept goal", action_name_.c_str());
      if (isnan(goal.timeout) || isinf(goal.timeout) ||
        isnan(goal.distance) || isinf(goal.distance) || (goal.action != "align_forward" &&
          goal.action != "align_centre"))
        return 0;

      ROS_INFO(ANSI_COLOR_GREEN "Goal: %.3lf, %.3lf, action: %s, workstation: %s" ANSI_COLOR_RESET,
                 goal.timeout, goal.distance, goal.action.c_str(), goal.workstation.c_str());

      timeout_ = goal.timeout;
      align_dist_ = goal.distance;

      return 1;
    }

    void setAborted(base_alignment::BaseResult result,
      std::string str = "")
    {
      ROS_ERROR("%s: Aborted, %s", action_name_.c_str(), str.c_str());
      action_.setAborted(result);
      resetState();
    }

    // void setSucceeded(base_alignment::BaseResult result)
    // {
    //   ROS_INFO(ANSI_COLOR_GREEN "%s: Succeeded, take %.3lf s" ANSI_COLOR_RESET,
    //     action_name_.c_str(),
    //     (time_now_ - time_start_).toSec());
    //   action_.setSucceeded(result);
    //   resetState();
    // }

    void setSucceeded(base_alignment::BaseResult result) //fromt here
    {
      ROS_INFO(ANSI_COLOR_GREEN "%s: Alignment succeeded, waiting for command..." ANSI_COLOR_RESET,
              action_name_.c_str());

      std_msgs::String msg;
      msg.data = "Alignment completed. Waiting for 10 seconds...";
      wait_pub_.publish(msg);

      ros::Duration(10.0).sleep();

      ROS_INFO(ANSI_COLOR_GREEN "%s: Voice detected, starting task" ANSI_COLOR_RESET,
              action_name_.c_str());

      action_.setSucceeded(result);
      resetState();
    }                  // to here, delete


    void setPreempted()
    {
      ROS_WARN("%s: Preempted", action_name_.c_str());
      action_.setPreempted();
      resetState();
    }

    void executeCB(const base_alignment::BaseGoalConstPtr &goal_msg)
    {
      base_alignment::BaseGoal goal = *goal_msg;
      resetState();

      if (isGoalValid(goal) == 0)
      {
        setAborted(result_,"Goal is invalid!");
        return;
      }
      subscribe();
      ros::Rate r(rate_);

      while (action_.isActive() || ros::ok())
      {
        time_now_ = ros::Time::now();
        if ((time_now_ - time_start_).toSec() >= goal.timeout &&
          goal.timeout != 0.0)
        {
          setAborted(result_, "Timeout!");
          return;
        }

        if (action_.isPreemptRequested())
        {
          if (action_.isNewGoalAvailable())
          {
            goal = *(action_.acceptNewGoal());
            if (isGoalValid(goal) == 0)
            {
              action_.setAborted(result_, "Goal is invalid!");
              return;
            }
            else
            {
              ROS_INFO("%s: Accept new goal", action_name_.c_str());
              resetState();
              subscribe();
            }
          }
          else
          {
            setPreempted();
            return;
          }
        }

        StateEnum state;
        if (goal.action == "align_forward")
          state = alignAngleForward();
        if (goal.action == "align_centre")
          state = alignCentre(goal.workstation);

        if (state == SUCCEEDED)
        {
          setSucceeded(result_);
          return;
        }
        else if (state == ABORTED)
        {
          setAborted(result_);
          return;
        }

        r.sleep();
        if (r.cycleTime() > ros::Duration(1.0/rate_))
          ROS_WARN("%s: Control desired rate of %.3lfHz... the loop actually took %.4lf seconds", action_name_.c_str(), rate_, r.cycleTime().toSec());
      }
    }
};

int main(int argc, char **argv)
{
  ros::init(argc, argv, "base_alignment_server");
  BaseAction action(ros::this_node::getName());
  ros::spin();
  return 0;
}
