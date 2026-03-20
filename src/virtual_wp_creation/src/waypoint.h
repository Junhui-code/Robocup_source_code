#ifndef WayPoint_PANEL_H
#define WayPoint_PANEL_H

#ifndef Q_MOC_RUN

#include <tf2_ros/transform_listener.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/buffer.h>
#include <tf2/convert.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>

#include <QtGui>
#include <QVBoxLayout>
#include <QHBoxLayout>
#include <QPushButton>
#include <QLabel>
#include <QFrame>
#include <QTime>
#include <QTimer>
#include <geometry_msgs/PoseWithCovarianceStamped.h>
#include <geometry_msgs/TransformStamped.h>
#include <QDialog>
#include <QComboBox>
#include <QProcess>
#include <QCoreApplication>

#include "std_msgs/String.h"
#include <cmath>

#include <iostream>
#include <fstream>
#include <sstream>
#include <vector>
#include <string>
#include <ctime>

#include <rviz/visualization_manager.h>
#include <rviz/tool_manager.h>
#include <rviz/default_plugin/tools/pose_tool.h>

#include <aricc_utils/geometry_utils.h>

# include <rviz/panel.h>
#endif



namespace virtual_wp_creation
{
  class QLineEdit;
  class popupDialog;

  class WayPointPanel: public rviz::Panel
  {
    // This class uses Qt slots and is a subclass of QObject, so it needs
    // the Q_OBJECT macro.
    Q_OBJECT
   public:
    // QWidget subclass constructors usually take a parent widget
    // parameter (which usually defaults to 0).  At the same time,
    // pluginlib::ClassLoader creates instances by calling the default
    // constructor (with no arguments).  Taking the parameter and giving
    // a default of 0 lets the default constructor work and also lets
    // someone using the class for something else to pass in a parent
    // widget as they normally would with Qt.
    WayPointPanel( QWidget* parent = 0 );
    ~WayPointPanel();

    void initialPoseCallback(const geometry_msgs::PoseWithCovarianceStampedConstPtr& msg);

    // Then we finish up with protected member variables.
   private:

    popupDialog* popup_Dialog;
    bool firstLineEncountered;

    //Main Rviz Widget
    void QWidgetUI_init();
      //UI element    
      QTimer *timer;

      QLabel* wpGenActiveLabel;
      QLabel* RoboActiveLabel;
      QLabel* timeValueLabel;
      QLabel* locationCountLabel;

      QHBoxLayout* wpGen_layout;
      QHBoxLayout* robo_layout;
      QHBoxLayout* time_layout;
      QHBoxLayout* location_layout;
      QHBoxLayout* frameButton_layout;

      QVBoxLayout* layout;
      QVBoxLayout* button_layout;
      QVBoxLayout* label_layout;

      QPushButton* startButton;
      QPushButton* createNewWPButton;
      QPushButton* launchButton;

      QPushButton* undoButton;
      QPushButton* LoadWPButton;
      QPushButton* CancelButton;

      QFrame* wpFrame;


    // The current name of the output topic.
    QString output_topic_;

    //ROS publisher
    ros::Publisher refresh_tf_pb;

    // The ROS node handle.
    ros::NodeHandle nh_;

    //ROS Subscribers
    ros::Subscriber initialPoseSub;

    //tf2 transform
    tf2_ros::Buffer tfBuffer_;

    // The latest velocity values from the drive widget.
    float linear_velocity_;
    float angular_velocity_;

    //file path
    QString filePath_location_aricc;
    QString filePath_location_cot;
    QString filePath_task_cot;
    QString filePath_map_pgm;

    //For File Undo
    std::vector<std::string> fileContent_aricc;
    std::vector<std::string> fileContent_cot;
    bool readFileB4Undo(std::vector<std::string>& content, const QString& filename);
    void writeFile2Undo(const std::vector<std::string>& content, const QString& filename);

    //transfrom
    double x;
    double y;
    double z;
    double roll, pitch, yaw_rad;

    //Timer
    unsigned short int counter;
    unsigned short int timerInterval;
    QTime time;

    bool on_alr;


   private slots:
    void on_startButton_clicked();
    void updateFilePaths();
    void timerCallback();
    bool broadcast();
    void updateWSToYAMLFile(const QString& filePath, const QString workStation);
    void save_wp(const QString &filePath);
    void on_createNewWPButton_clicked();
    void on_launchButton_clicked();
    void on_undoButton_clicked();
    int countLocations(const QString &filePath);
  };

} // end namespace virtual_wp_creation

#endif // WayPoint_PANEL_H
