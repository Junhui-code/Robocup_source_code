

/*****************************************************************************
** Ifdefs
*****************************************************************************/

#ifndef WP_TASK_GUI_QNODE_H_
#define WP_TASK_GUI_QNODE_H_

/*****************************************************************************
** Includes
*****************************************************************************/

#ifndef Q_MOC_RUN
#include <ros/ros.h>
#endif
#include <string>
#include <vector>
#include <QThread>
#include <QStringListModel>
#include <cmath>

#include <std_msgs/String.h>

#include <tf/tf.h>
#include <tf/transform_listener.h>

#include <assert.h>
#include <actionlib/client/simple_action_client.h>
#include <base_alignment/BaseAction.h>
#include <base_alignment/ControllerConfig.h>
#include <base_global_move/BaseAction.h>
#include "dynamic_reconfigure/server.h"
#include "../../../re_machines/re_states/include/re_states/enum_aliases.h"
#include <aricc_utils/geometry_utils.h>

#include <geometry_msgs/Pose2D.h>


/*****************************************************************************
** Namespaces
*****************************************************************************/

namespace wp_task_gui {

/*****************************************************************************
** Class
*****************************************************************************/
  class Task 
  {
    public:
      std::string id;
      std::string place;
      std::string action;
      std::vector<std::string> objects;
      std::vector<std::string> containers;
			
		geometry_msgs::Pose location_;
		double dir_;
		double tableHeight_;
		double alignDist_;

      enum class TestType 
      {
        BMT = 3, BTT1 = 4, BTT2 = 5,
        ATT1 = 7, ATT2 = 8, FINAL = 10
      };

      TestType testType;
  };

	class QNode : public QThread 
	{
		Q_OBJECT

	public:
		QNode(int argc, char** argv );
		virtual ~QNode();
		bool init();
		void run();

		StateEnum moveBaseAlignment(double dist, std::string action, std::string workstation);
		unsigned short int TabNumber;
		StateEnum moveBaseGlobal(geometry_msgs::Pose pose);

		/*********************
		** Logging
		**********************/
		enum LogLevel {
						Debug,
						Info,
						Warn,
						Error,
						Fatal
		};

		std::vector<double> getPresentBaseCoordinate();

		bool getLocation(std::string location_description, std::vector<Task> task_);
		double table_height_;
		double align_dist_;
		geometry_msgs::Pose location_;
		double dir_;

	Q_SIGNALS:
		void rosShutdown();

	private:
		int init_argc;
		char** init_argv;

		ros::NodeHandle n;
		ros::NodeHandle priv_n;
		
		// ROS Parameters

		// ROS Subscribers

		// ROS Service Clients

		// ROS Action Clients
		typedef actionlib::SimpleActionClient<base_alignment::BaseAction> AcBaseAlignment;
		boost::shared_ptr<AcBaseAlignment> client_base_alignment_;

		typedef actionlib::SimpleActionClient<base_global_move::BaseAction> AcBaseGlobal;
    	boost::shared_ptr<AcBaseGlobal> client_base_global_;
		

		std::vector<double> present_base_coordinate;
	};


}  // namespace wp_task_gui

#endif /* WP_TASK_GUI_QNODE_H_ */
