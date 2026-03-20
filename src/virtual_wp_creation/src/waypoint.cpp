#include <QPainter>
#include <QLineEdit>
#include <cstddef>

#include "waypoint.h"
#include "popupDialog.h"

#define ANSI_COLOR_GREEN "\x1b[32m"
#define ANSI_COLOR_RESET "\x1b[0m"

namespace virtual_wp_creation
{
  WayPointPanel::WayPointPanel( QWidget* parent )
    : rviz::Panel( parent )
    , linear_velocity_( 0 )
    , angular_velocity_( 0 )
  {
    QWidgetUI_init();

    // for timer counter
    timerInterval = 100;
    counter = 0;
    time = QTime(0, 0, 0);

    //Pop-Up Dialog
    popup_Dialog = new popupDialog(this);
    popup_Dialog->setWindowTitle("WayPoint Configuration");
    on_alr=false;

    //connect the signals to slots
    connect(startButton, &QPushButton::clicked, this, &WayPointPanel::on_startButton_clicked);

    connect(createNewWPButton, &QPushButton::clicked, this, &WayPointPanel::on_createNewWPButton_clicked);

    connect(launchButton, &QPushButton::clicked, this, &WayPointPanel::on_launchButton_clicked);
    connect(undoButton, &QPushButton::clicked, this, &WayPointPanel::on_undoButton_clicked);

    //subscriber
    initialPoseSub = nh_.subscribe("/initialpose", 1, &WayPointPanel::initialPoseCallback, this);
    
    //publisher
    refresh_tf_pb = nh_.advertise<std_msgs::String>("location_publisher/refresh_tf_event_in", 10);

    popup_Dialog->status = EMPTY;

  }

  WayPointPanel::~WayPointPanel()
  {
    // Clean up dynamically allocated resources

    // Delete any other dynamically allocated Qt objects
    delete startButton;
    delete createNewWPButton;
    delete launchButton;
    delete undoButton;
    delete LoadWPButton;
    delete CancelButton;
    delete wpGenActiveLabel;
    delete RoboActiveLabel;
    delete timeValueLabel;
    delete timer;

    // Delete layouts
    delete wpGen_layout;
    delete robo_layout;
    delete time_layout;
    delete button_layout;
    delete layout;
    delete wpFrame;
    
  }

  void WayPointPanel::QWidgetUI_init()
  {
    startButton         = new QPushButton("Start WayPoint Creation");
    createNewWPButton   = new QPushButton("Create New Way Point");
    launchButton        = new QPushButton("Launch WayPoint GUI");

    wpGenActiveLabel    = new QLabel("Inactive");
    RoboActiveLabel     = new QLabel("Inactive");
    timeValueLabel      = new QLabel("00:00:00");
    locationCountLabel  = new QLabel("0");

    wpGenActiveLabel  ->setStyleSheet("QLabel { color : red; }");
    RoboActiveLabel   ->setStyleSheet("QLabel { color : red; }");

    wpFrame = new QFrame;
    wpFrame->setFrameShape(QFrame::Box);
    wpFrame->setFrameShadow(QFrame::Raised);
    wpFrame->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
    wpFrame->setFixedHeight(50);

    wpGen_layout    = new QHBoxLayout;
    robo_layout     = new QHBoxLayout;
    time_layout     = new QHBoxLayout;
    location_layout = new QHBoxLayout;
    layout          = new QVBoxLayout;
    button_layout   = new QVBoxLayout;

    // wpGen_layout  ->setSpacing(4); 
    // robo_layout   ->setSpacing(4); 
    // time_layout   ->setSpacing(4); 
    layout        ->setSpacing(4);

    wpGen_layout    ->addWidget(new QLabel("WayPointCreation:"));
    robo_layout     ->addWidget(new QLabel("RoboState:"));
    time_layout     ->addWidget(new QLabel("Time taken: "));
    location_layout ->addWidget(new QLabel("Number of Locations: "));

    time_layout     ->addWidget(timeValueLabel);
    location_layout ->addWidget(locationCountLabel);
    wpGen_layout    ->addWidget(wpGenActiveLabel);
    robo_layout     ->addWidget(RoboActiveLabel);

    layout  ->addLayout(wpGen_layout);
    layout  ->addLayout(robo_layout);

    for (size_t i = 0; i < 3; ++i) 
      layout->addWidget(new QFrame);

    layout->addLayout(time_layout);
    layout->addLayout(location_layout);

    for (size_t i = 0; i < 4; ++i) 
      layout->addWidget(new QFrame);

    startButton->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
    createNewWPButton->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
    launchButton->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);

    button_layout->setSpacing(4);
    button_layout->addWidget(startButton);
    button_layout->addWidget(createNewWPButton);
    button_layout->addWidget(launchButton);

    layout->addLayout(button_layout);

    for (size_t i = 0; i < 3; ++i) 
      layout->addWidget(new QFrame);

    frameButton_layout = new QHBoxLayout;
    undoButton = new QPushButton("Undo");
    LoadWPButton = new QPushButton("Load WPs");
    CancelButton = new QPushButton("Cancel");

    frameButton_layout->addWidget(undoButton);
    frameButton_layout->addWidget(LoadWPButton);
    frameButton_layout->addWidget(CancelButton);

    wpFrame->setLayout(frameButton_layout);
    layout->addWidget(wpFrame);

    setLayout(layout);
    
    createNewWPButton->setDisabled(true);
    launchButton->setDisabled(true);
    undoButton->setDisabled(true);
    LoadWPButton->setDisabled(true);
    CancelButton->setDisabled(true);
  }

  void WayPointPanel::on_createNewWPButton_clicked()
  {
    rviz::ToolManager* tool_manager = vis_manager_->getToolManager();

    // Iterate over available tools to find the tool by name
    for (int i = 0; i < tool_manager->numTools(); ++i)
    {
        rviz::Tool* current_tool = tool_manager->getTool(i);
        if (current_tool && current_tool->getName() == "2D Pose Estimate")
        {
          // Found the tool, set it as the current tool
          tool_manager->setCurrentTool(current_tool);
          return;
        }
    }
  }

  void WayPointPanel::on_undoButton_clicked()
  {
    writeFile2Undo(fileContent_aricc, filePath_location_aricc);
    writeFile2Undo(fileContent_aricc, filePath_location_cot);

    std_msgs::String msg;
    msg.data = "triggered";
    refresh_tf_pb.publish(msg);

    locationCountLabel->setText(QString::fromStdString(std::to_string(countLocations(filePath_location_aricc))));
  }

  bool WayPointPanel::readFileB4Undo(std::vector<std::string>& content, const QString& filename)
  {
    content.clear();
    QFile file(filename);
    if (!file.open(QIODevice::ReadOnly | QIODevice::Text))
    {
      ROS_ERROR("Error opening file for reading: %s", filename.toStdString().c_str());
      return false;  // Return empty vector to indicate an error
    }

    QTextStream in(&file);

    while (!in.atEnd())
    {
      QString line = in.readLine();
      content.push_back(line.toStdString());
    }

    file.close();
    return true;
  }

  void WayPointPanel::writeFile2Undo(const std::vector<std::string>& content, const QString& filename)
  {
    std::fstream fileStream(filename.toStdString(), std::ios_base::in | std::ios_base::out);
    
    if (!fileStream.is_open())
    {
      ROS_ERROR("Error opening file for writing: %s", filename.toStdString().c_str());
      return;
    }

    // Clear and Rewrite the file content
    if (!content.empty()) // Ensure the 'fileContent' is not empty
    { 
      fileStream.close();
      fileStream.open(filename.toStdString(), std::ios_base::out | std::ios_base::trunc); //clearing the existing content before writing new content to it
    } 
    else 
    {
      ROS_WARN("File is empty, skipping resize[0]");
    }

    for (const std::string &line : content) 
    {
      fileStream << line << std::endl;
    }

    fileStream.close();
    ROS_INFO(ANSI_COLOR_GREEN "YAML file successfully modified.\n" ANSI_COLOR_RESET);
  }

  void WayPointPanel::on_launchButton_clicked()
  {
    QProcess *process = new QProcess(this);
    process->start("rosrun wp_task_gui wp_task_gui");
  }

  bool WayPointPanel::broadcast()
  {
    try
    {
      static tf2_ros::TransformBroadcaster br;
      geometry_msgs::TransformStamped transformStamped;
    
      transformStamped.header.stamp = ros::Time::now();
      transformStamped.header.frame_id = "map";
      transformStamped.child_frame_id = popup_Dialog->selectedWorkStation.toStdString();
    
      transformStamped.transform.translation.x = x;
      transformStamped.transform.translation.y = y;
      transformStamped.transform.translation.z = z;

      tf2::Quaternion q;
      q.setRPY(0, 0, yaw_rad);
      transformStamped.transform.rotation = tf2::toMsg(q);

      br.sendTransform(transformStamped);

      return true;
    }
    catch (const std::exception& e)
    {
      // Handle the exception, log it, or perform any necessary cleanup.
      // For example:
      ROS_ERROR("Exception in broadcast: %s", e.what());

      return false;
    }
  }

  void WayPointPanel::initialPoseCallback(
    const geometry_msgs::PoseWithCovarianceStampedConstPtr& msg)
  {
    try
    {
      x = msg->pose.pose.position.x;
      y = msg->pose.pose.position.y;
      z = 0.0;
    
      tf2::Quaternion q;
      tf2::fromMsg(msg->pose.pose.orientation, q);

      tf2::Matrix3x3 rotation_matrix(q);

      rotation_matrix.getEulerYPR(yaw_rad, pitch, roll);

      if (yaw_rad > -M_PI && yaw_rad < 0)
      {
        yaw_rad = yaw_rad + 2 * M_PI;
      }

      ROS_INFO("x: %f, y: %f, z: %f, yaw_rad: %f", x, y, z, yaw_rad);
    }
    catch(tf2::TransformException ex)
    {
      ROS_ERROR("Transform exception: %s", ex.what());
      return;
    }  

    if(on_alr) 
      popup_Dialog->exec();

  }

  void WayPointPanel::on_startButton_clicked()
  {
    timer = new QTimer(this);
    timer->start(timerInterval);
    on_alr = true;


    connect(timer, SIGNAL(timeout()), this, SLOT(timerCallback()));

    

    ROS_INFO("QTimer start : 100ms");
    createNewWPButton->setEnabled(true);
    launchButton     ->setEnabled(true);
    undoButton       ->setEnabled(true);
    LoadWPButton     ->setEnabled(true);
    CancelButton     ->setEnabled(true);

    startButton->setDisabled(true);
    updateFilePaths();
    locationCountLabel->setText(QString::fromStdString(std::to_string(countLocations(filePath_location_aricc))));
    wpGenActiveLabel  ->setStyleSheet("QLabel { color : green; }");
    wpGenActiveLabel  ->setText("Active");
  }

  void WayPointPanel::timerCallback() //update every 0.1s
  {
    counter++;
    if (counter >= 10) //if it is 1s
    {
      time = time.addSecs(1);
      timeValueLabel->setText(time.toString("hh:mm:ss"));
      counter = 0;
    }

    if (popup_Dialog->status == ENTERED)
    {
      readFileB4Undo    (fileContent_aricc, filePath_location_aricc);
      readFileB4Undo    (fileContent_cot, filePath_location_cot);
      updateWSToYAMLFile(filePath_location_aricc, popup_Dialog->selectedWorkStation);
      updateWSToYAMLFile(filePath_location_cot, popup_Dialog->selectedWorkStation);
      
      save_wp(filePath_location_aricc);
      save_wp(filePath_location_cot);
      firstLineEncountered = false;

      std_msgs::String msg;
      msg.data = "triggered";
      refresh_tf_pb.publish(msg);

      // if(broadcast());
      //   ROS_INFO("Transfrom completed");

      popup_Dialog->status = EMPTY;
      locationCountLabel->setText(QString::fromStdString(std::to_string(countLocations(filePath_location_aricc))));
    }
  }

  int WayPointPanel::countLocations(const QString &filePath)
  {
    QFile file(filePath);
    if (!file.open(QIODevice::ReadOnly | QIODevice::Text))
    {
      return 0; // Return 0 to indicate an error
    }

    QTextStream in(&file);
    unsigned char locationCount = 0;

    while (!in.atEnd())
    {
      QString line = in.readLine();
      if (line.contains("place:") && !line.contains("#"))
      {
        locationCount++;
      }
    }

    file.close();
    return locationCount;
  }

  void WayPointPanel::save_wp(const QString &filePath)
  {
    std::ofstream fileStream(filePath.toStdString(), std::ios_base::app);

    if (fileStream.is_open()) 
    {
      if (firstLineEncountered == true)
      {
        fileStream << "\n";
        auto now = std::chrono::system_clock::now();
        std::time_t currentTime = std::chrono::system_clock::to_time_t(now);
        std::tm* timeInfo = std::localtime(&currentTime);

        std::string lineTime = "### " + std::string(std::asctime(timeInfo));

        // Remove newline characters from the end of the string
        lineTime.erase(std::remove(lineTime.begin(), lineTime.end(), '\n'), lineTime.end());

        lineTime += " ###\n";

        fileStream << lineTime; // Insert an line before the first "place" line
      }

      fileStream << "- {place: '"  << popup_Dialog->selectedWorkStation.toStdString()  << "', x: '"              << std::to_string(x) 
                 << "', y: '"      << std::to_string(y)             << "', z: '0', dir: '"    << std::to_string(yaw_rad) 
                 << "', align: '"  << popup_Dialog->selectedAlignDistance.toStdString()<< "', height: '" << popup_Dialog->selectedTableHeight.toStdString() << "'}\n";

      fileStream.close();
      
      ROS_INFO("New line added to location YAML");
    } 
    else 
    {
      ROS_ERROR ("Failed to open location file for writing.");
    }
  }

  void WayPointPanel::updateWSToYAMLFile(const QString& filePath, const QString workStation)
  {
    std::string file_Path = filePath.toStdString();
    
    std::fstream fileStream(file_Path, std::ios_base::in | std::ios_base::out);
    
    std::vector<std::string> fileContent;
    std::string line;

    if (fileStream) 
    {
      // Read each line from the input file
      while (std::getline(fileStream, line)) 
      {
        QString qLine = QString::fromStdString(line);

        // Check if the line contains the selectedWorkStation
        if (qLine.contains(workStation) && !qLine.contains('#')) 
        {
          // If found it 
          continue;
        }
        else
          fileContent.push_back(line);
      }

      // Clear and Rewrite the file content
      if (!fileContent.empty()) // Ensure the 'fileContent' is not empty
      { 
        fileStream.close();
        fileStream.open(filePath.toStdString(), std::ios_base::out | std::ios_base::trunc); //clearing the existing content before writing new content to it
      } 
      else 
      {
        ROS_WARN("File is empty, skipping resize[0]");
      }

      for (const std::string &line : fileContent) 
      {
        fileStream << line << "\n";
      }

      fileStream.close();
      ROS_INFO(ANSI_COLOR_GREEN "YAML file successfully modified.\n" ANSI_COLOR_RESET);
    }
  }

  void WayPointPanel::updateFilePaths()
  {
    const char* rosPackagePath = std::getenv("ROS_PACKAGE_PATH");

    auto printPaths = [&]() 
    {
      ROS_INFO("location_yaml[aricc]: %s", filePath_location_aricc.toStdString().c_str());
      ROS_INFO("location_yaml[COT]: %s", filePath_location_cot.toStdString().c_str());
      ROS_INFO("task_yaml[COT]: %s", filePath_task_cot.toStdString().c_str());
    };
    if (rosPackagePath)
    {
      QStringList packagePaths = QString(rosPackagePath).split(":");
      for (const QString& packagePath : packagePaths)
      {
        if (packagePath.contains("/home"))
        {
          QString basePackagePath = packagePath + "/re_machines";
          filePath_location_aricc = basePackagePath + "/rc_work/aricc_rcwork_task/config/location.yaml";
          filePath_location_cot = basePackagePath + "/COT/cot_generator/config/locations.yaml";
          filePath_task_cot = basePackagePath + "/COT/cot_generator/config/tasks.yaml";
          filePath_map_pgm = basePackagePath + "/re_base/base_global_move/maps/map.pgm";

          ROS_INFO(ANSI_COLOR_GREEN "\nFile paths updated based on ROS_PACKAGE_PATH: \n" ANSI_COLOR_RESET);
          printPaths();
          return;
        }
      }

      ROS_ERROR("Workspace path not found in ROS_PACKAGE_PATH. Using default paths.");
      printPaths();
    }
    else
    {
      ROS_ERROR("ROS_PACKAGE_PATH environment variable is not set. Using default paths.");
      printPaths();
    }
  }

} // end namespace virtual_wp_creation

// Tell pluginlib about this class.  Every class which should be
// loadable by pluginlib::ClassLoader must have these two lines
// compiled in its .cpp file, outside of any namespace scope.
#include <pluginlib/class_list_macros.h>
PLUGINLIB_EXPORT_CLASS(virtual_wp_creation::WayPointPanel,rviz::Panel )
