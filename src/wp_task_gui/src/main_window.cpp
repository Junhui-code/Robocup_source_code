//This contains the implementation of the member functions declared in the header file.
/*****************************************************************************
** Includes
*****************************************************************************/

#include "../include/wp_task_gui/main_window.h"
#include <QtGui>
#include <iostream>
#include <QMessageBox>
#include <QDesktopServices>
#include <QUrl>
#include <QTextStream>
#include <QTextCharFormat>
#include <QTextCursor>
#include <fstream>
#include <sstream>
#include <chrono>
#include <ctime>
#include <iomanip>
#include <unordered_map>

// Declare the meta-type for const char*
Q_DECLARE_METATYPE(const char*);

/*****************************************************************************
** Namespaces
*****************************************************************************/

namespace wp_task_gui {

using namespace Qt;

/*****************************************************************************
** Implementation [MainWindow]
*****************************************************************************/

  //constructor for the class 'MainWindow'.
  //The 'QWidget *parent' parameter is a pointer to the parent widget.
  MainWindow::MainWindow(int argc, char** argv, QWidget *parent)
    : QMainWindow(parent) 

    //construct an object of the 'QNode' class.
    , qnode(argc,argv)
  {
    //Initializes the UI by setting up the UI components defined in the 'ui' object.
      //Connects the UI components to the corresponding objects and sets up the layout as defined in the UI file.
    ui.setupUi(this);

    QObject::connect(&qnode, SIGNAL(rosShutdown()), this, SLOT(close()));
    connect(ui.tabWidget_testStructure, SIGNAL(currentChanged(int)), this, SLOT(tabSelected()));

    qnode.init();
  }

  MainWindow::~MainWindow()
  {
    
  }

  void MainWindow::on_btn_start_timer_clicked(void)
  {
    timer = new QTimer(this);
    updateFilePaths();

    //connect the timeout() signal to the timerCallback() slot.
    connect(timer, SIGNAL(timeout()), this, SLOT(timerCallback()));

    //start the timer and the timer interval is 100ms.
    timer->start(100);
    writeLog("QTimer start : 100ms", Qt::black);

    //count the number of location in the yaml file.
    unsigned char numLocations = MainWindow::countLocations(filePath_location_aricc);
    if (numLocations != -1)
    {
      QString logMessage = "Number of locations: " + QString::number(numLocations); // Convert numLocations to QString
      writeLog(logMessage, Qt::black);
    }

    ui.btn_start_timer   ->setEnabled(false);
    ui.btn_init_wp_file  ->setEnabled(true);
    ui.btn_auto_align    ->setEnabled(true);
    ui.btn_location_file ->setEnabled(true);
    ui.btn_open_task_file->setEnabled(true);
    ui.btn_load_task     ->setEnabled(true);
    ui.btn_print_task    ->setEnabled(true);
    ui.btn_send_goal     ->setEnabled(true);
    ui.btn_save_wp      ->setEnabled(true);
  }

  void MainWindow::timerCallback()
  {
    this->base_coordinate = qnode.getPresentBaseCoordinate();

    tabNumber = ui.tabWidget->currentIndex();
    QNode *qPtr = &qnode;
    qPtr->TabNumber = tabNumber;

    if (tabNumber == 0)
    {
      if(this->base_coordinate.size() != 3)
      {
        writeLog("[ERROR] Robot Base Coordinate missing", Qt::red);
        return;
      }

      ui.X_cord->setText(QString::number(this->base_coordinate.at(0),'f', 8));
      ui.Y_cord->setText(QString::number(this->base_coordinate.at(1),'f', 8));
      ui.Dir_cord->setText(QString::number(this->base_coordinate.at(2),'f', 8));
    }
    else
    {

    }
  }

  void MainWindow::updateFilePaths()
  {
    const char* rosPackagePath = std::getenv("ROS_PACKAGE_PATH");

    auto printPaths = [&]() 
    {
      writeLog("location_yaml[aricc]: " + filePath_location_aricc, Qt::black);
      writeLog("loaction_yaml[COT]: " + filePath_location_cot, Qt::black);
      writeLog("task_yaml[COT]: " + filePath_task_cot, Qt::black);
    };

    if (rosPackagePath)
    {
      QStringList packagePaths = QString(rosPackagePath).split(":");
      for (const QString& packagePath : packagePaths)
      {
        if (packagePath.contains("home"))
        {
          QString basePackagePath = packagePath + "/re_machines";
          filePath_location_aricc = basePackagePath + "/rc_work/aricc_rcwork_task/config/location.yaml";
          filePath_location_cot = basePackagePath + "/COT/cot_generator/config/locations.yaml";
          filePath_task_cot = basePackagePath + "/COT/cot_generator/config/tasks.yaml";
          filePath_map_pgm = basePackagePath + "/re_base/base_global_move/maps/map.pgm";

          writeLog("File paths updated based on ROS_PACKAGE_PATH: ", Qt::green);
          printPaths();
          return;
        }
      }

      writeLog("[ERROR] Workspace path not found in ROS_PACKAGE_PATH. Using default paths.", Qt::red);
      printPaths();
    }
    else
    {
      writeLog("[Error] ROS_PACKAGE_PATH environment variable is not set. Using default paths.", Qt::red);
      printPaths();
    }
  }

  void MainWindow::on_btn_load_task_clicked()
  {
    initYAMLFile(filePath_task_cot);
    readTaskConfigNCombine();
    saveTaskConfigToFile();
  }

  void MainWindow::on_btn_print_task_clicked()
  {
    readTaskConfigNCombine();
    print_task();
  }

  void MainWindow::print_task()
  {
    writeLog("", Qt::black);
    writeLog("", Qt::black);
    writeLog("", Qt::black);
    for (size_t i = 0 ; i < tasksVector.size() ; ++i) 
    {
      qnode.getLocation(tasksVector.at(i).place, tasksVector);
      writeLog("-------------------------------", Qt::darkGreen);
      writeLog("Location: " + QString::fromStdString(tasksVector.at(i).place), Qt::darkBlue);
      writeLog("Action: " + QString::fromStdString(tasksVector.at(i).action), Qt::darkRed);
      // writeLog("Table Height:" + QString::number(qnode.table_height_), Qt::black);
      // writeLog("Aligment:" + QString::number(qnode.align_dist_), Qt::black);
      writeLog("Objects:" , Qt::black);
      for (unsigned char j = 0; j < tasksVector.at(i).objects.size(); ++j)
      {
        writeLog("[" + QString::fromStdString(tasksVector.at(i).objects.at(j)) + ", " + QString::fromStdString(tasksVector.at(i).containers.at(j)) + "]", Qt::black);
      }
      writeLog("-------------------------------", Qt::darkGreen);
    }
  }

  // Function to write task configurations to YAML file
  void MainWindow::readTaskConfigNCombine() 
  {
    // Determine test type and number of tasks
    QString test;
    unsigned char numTasks;
    tasksVector.clear();

    switch (taskTabNumber) 
    {
      case 0: test = "BMT"; numTasks = static_cast<unsigned char>(wp_task_gui::Task::TestType::BMT); break;
      case 1: test = "BTT1"; numTasks = static_cast<unsigned char>(wp_task_gui::Task::TestType::BTT1); break;
      case 2: test = "BTT2"; numTasks = static_cast<unsigned char>(wp_task_gui::Task::TestType::BTT2); break;
      case 3: test = "ATT1"; numTasks = static_cast<unsigned char>(wp_task_gui::Task::TestType::ATT1); break;
      case 4: test = "ATT2"; numTasks = static_cast<unsigned char>(wp_task_gui::Task::TestType::ATT2); break;
      case 5: test = "FINAL"; numTasks = static_cast<unsigned char>(wp_task_gui::Task::TestType::FINAL); break;
    }

    // Loop through tasks
    for (unsigned short int i = 1; i <= numTasks; ++i) 
    {
      // Generate combo box names
      QString objComboBoxName;
      QString srcComboBoxName;
      QString destComboBoxName;
      QString destContComboBoxName;

      unsigned short int formatIndex = (i <= 9) ? 1 : 2;
      objComboBoxName = QString(test + "_o%2").arg(i, formatIndex, 10);
      srcComboBoxName = QString(test + "_o%2_src").arg(i, formatIndex, 10);
      destComboBoxName = QString(test + "_o%2_dest").arg(i, formatIndex, 10);
      destContComboBoxName = (test == "ATT2" || test == "FINAL") ? QString(test + "_o%2_dest_cont").arg(i, formatIndex, 10) : "";

      // qDebug() << "obj ComboBox Name:" << objComboBoxName;
      // qDebug() << "src ComboBox Name:" << srcComboBoxName;
      // qDebug() << "dest ComboBox Name:" << destComboBoxName;
      // qDebug() << "dest cont ComboBox Name:" << destContComboBoxName;

      // Find combo boxes by name
      QComboBox* objComboBox = findChild<QComboBox*>(objComboBoxName);
      QComboBox* srcComboBox = findChild<QComboBox*>(srcComboBoxName);
      QComboBox* destComboBox = findChild<QComboBox*>(destComboBoxName);
      QComboBox* destContComboBox = (test == "ATT2" || test == "FINAL") ? findChild<QComboBox*>(destContComboBoxName) : nullptr;

      // Check for null pointers
      if (!objComboBox) { qCritical() << "[ERROR] objComboBox pointer is null."; }
      if (!srcComboBox) { qCritical() << "[ERROR] srcComboBox pointer is null."; }
      if (!destComboBox) { qCritical() << "[ERROR] destComboBox pointer is null."; }
      if ((test == "ATT2" || test == "FINAL") && !destContComboBox) { qCritical() << "[ERROR] destContComboBox pointer is null."; }

      // Get selected options from combo boxes
      QString obj = objComboBox->currentText();
      QString srcPlace = srcComboBox->currentText();
      QString destPlace = destComboBox->currentText();
      QString destContainer = (test == "ATT2" || test == "FINAL") ? destContComboBox->currentText() : "";

      // Initialize task struct
      wp_task_gui::Task task;
      QString action = determineAction(srcPlace, destPlace);

      // Populate task struct
      task.place = srcPlace.toStdString();
      task.action = action.toStdString();
      task.objects.push_back(obj.toStdString());
      task.containers.push_back(determineContainerAction(test, srcPlace, destPlace, destContainer).toStdString());

      // Initialize second task struct
      wp_task_gui::Task task2;
      action = (destPlace.startsWith("SH")) ? "PLACE_SHELF" : ((destPlace.startsWith("PP")) ? "PLACE_HOLE" : "PLACE_TABLE");

      // Populate second task struct
      task2.place = destPlace.toStdString();
      task2.action = action.toStdString();
      task2.objects.push_back(obj.toStdString());

      // Add container information for specific test types
      if (test == "ATT2" || test == "FINAL") 
      {
        task2.containers.push_back((action == "PLACE_TABLE") ? destContainer.toStdString() : "");
      } 
      else 
      {
        task2.containers.push_back((action == "PLACE_TABLE") ? "Table" : "");      
      }

      // Add task node to tasksVecotr
      tasksVector.push_back(task);
      tasksVector.push_back(task2);

    }
    
    combineTasks();
  }

  // Function to determine the action based on source and destination places
  QString MainWindow::determineAction(const QString& srcPlace, const QString& destPlace) 
  {
    return (srcPlace.startsWith("SH")) ? "PICKUP_SHELF" : "PICKUP_TABLE";
  }

  // Function to determine container action based on test type and places
  QString MainWindow::determineContainerAction(const QString& test, const QString& place, const QString& destPlace, const QString& destContainer) 
  {
    return ((test == "ATT2" || test == "FINAL") && place.startsWith("PP")) ? QString::fromStdString(destContainer.toStdString()) : "";
  }

  void MainWindow::saveTaskConfigToFile() 
  {
    std::ofstream fileStream;
    fileStream.open(filePath_task_cot.toStdString(), std::ios_base::app);

    if (fileStream.is_open()) 
    {
      unsigned short int id = 0;
      std::string line;

      // Iterate through tasks
      for (auto taskIt = tasksVector.begin(); taskIt != tasksVector.end(); ++taskIt, ++id)
      {
        const auto& task = *taskIt;

        fileStream << "- {id: '";
        
        if (id <= 10)
        {
          fileStream << "0" << id << "', place: " << task.place << ", action: " << task.action << ", objects: [";
          taskIt->id = "0" + id;
        }
        else
        {
          fileStream << id << "', place: " << task.place << ", action: " << task.action << ", objects: [";
          taskIt->id = id;
        }

        // Iterate through objects
        for (std::size_t i = 0; i < task.objects.size(); ++i) 
        {
          fileStream << "'" << task.objects[i] << "'";
          if (i < task.objects.size() - 1) 
          {
            fileStream << ", ";
          }
        }

          fileStream << "], containers: [";

        // Iterate through containers
        for (std::size_t i = 0; i < task.containers.size(); ++i) 
        {
          fileStream << "'" << task.containers[i] << "'";
          if (i < task.containers.size() - 1) 
          {
            fileStream << ", ";
          }
        }

        fileStream << "]}" << std::endl;
              
        writeLog("Task configuration written to task.yaml", Qt::green);
      } 
    }
    else 
    {
      writeLog("[ERROR] Could not open task.yaml for writing.", Qt::red);
    }
  }

  void MainWindow::combineTasks(unsigned char max_object) //max_object=3
  {
    std::vector<wp_task_gui::Task>::iterator taskIt = tasksVector.begin();

    for ( ; taskIt != tasksVector.end(); )
    {
      std::vector<wp_task_gui::Task>::iterator nextTaskIt = taskIt + 1;
      
      for ( ; nextTaskIt != tasksVector.end(); )
      {

        // Merge objects and containers
        if (isSamePlaceNAction(*nextTaskIt, *taskIt))
        {
          // Access the objects and containers from the nodes
          taskIt->objects.push_back(nextTaskIt->objects.at(0));
          taskIt->containers.push_back(nextTaskIt->containers.at(0));
          nextTaskIt = tasksVector.erase(nextTaskIt);
          if(taskIt->objects.size() >= max_object)
            break;
        }
        else
          ++nextTaskIt;
      }
      ++taskIt;
    }
  }

  // Implement your logic to compare places and actions here
  // For example, assuming each node has a "place" and "action" key
  bool MainWindow::isSamePlaceNAction(const wp_task_gui::Task& task1, const wp_task_gui::Task& task2)
  {
    std::string place1 = task1.place;
    std::string action1 = task1.action;

    std::string place2 = task2.place;
    std::string action2 = task2.action;

    return (place1 == place2) && (action1 == action2);
  }

  void MainWindow::tabSelected()
  {
    taskTabNumber = ui.tabWidget_testStructure->currentIndex();

    wp_task_gui::Workstation WS;

    if (!parseYamlFile(filePath_location_cot))
    {
        // Handle error
        writeLog("[Error] Failed to read and parse the task.yaml file in COT.", Qt::red);
        return;
    }

    
    float mintargetHeight;
    float maxtargetHeight;
    switch (taskTabNumber)
    {
      case 0: //BMT
        { 
          // Populate QComboBoxes for workstations with a height of 0.10
          float mintargetHeight = maxtargetHeight = 0.10;
          for (const auto& comboBoxName : QComboBoxHeaders::BMT_ws)
          {
            QComboBox* comboBox = findChild<QComboBox*>(comboBoxName);
            populateComboBox(comboBox, mintargetHeight, maxtargetHeight);
          }

          // Populate QComboBoxes with Basic object
          for (const auto& comboBoxName : QComboBoxHeaders::BMT_object)
          {
            QComboBox* comboBox = findChild<QComboBox*>(comboBoxName);
            populateComboBox(comboBox, ObjectSets::BasicObjectSet);
          }
        }
        break;

      case 1: //BTT1
        {
          // Populate QComboBoxes for workstations with a height of 0.10
          mintargetHeight = maxtargetHeight = 0.10;
          for (const auto& comboBoxName : QComboBoxHeaders::BTT1_ws)
          {
            QComboBox* comboBox = findChild<QComboBox*>(comboBoxName);
            populateComboBox(comboBox, mintargetHeight, maxtargetHeight);
          }

          // Populate QComboBoxes with Basic object
          for (const auto& comboBoxName : QComboBoxHeaders::BTT1_object)
          {
            QComboBox* comboBox = findChild<QComboBox*>(comboBoxName);
            populateComboBox(comboBox, ObjectSets::BasicObjectSet);
          }
        }
        
        break;

      case 2: //BTT2
        {
          // Populate QComboBoxes for workstations with a height of 0.0, 0.5, 0.10, 0.15
          mintargetHeight = 0.0;
          maxtargetHeight = 0.15;
          for (const auto& comboBoxName : QComboBoxHeaders::BTT2_ws)
          {
            QComboBox* comboBox = findChild<QComboBox*>(comboBoxName);
            populateComboBox(comboBox, mintargetHeight, maxtargetHeight);
          }

          // Populate QComboBoxes for workstations with Basic object
          for (const auto& comboBoxName : QComboBoxHeaders::BTT2_object)
          {
            QComboBox* comboBox = findChild<QComboBox*>(comboBoxName);
            populateComboBox(comboBox, ObjectSets::BasicObjectSet);
          }
        }
        
        break;

      case 3: //ATT1
        {
          // Populate QComboBoxes for workstations with a height of 0.0, 0.5, 0.10, 0.15
          mintargetHeight = 0.0;
          maxtargetHeight = 0.15;
          for (const auto& comboBoxName : QComboBoxHeaders::ATT1_ws)
          {
            QComboBox* comboBox = findChild<QComboBox*>(comboBoxName);
            populateComboBox(comboBox, mintargetHeight, maxtargetHeight);
          }

          // Populate QComboBoxes with Basic object
          for (const auto& comboBoxName : QComboBoxHeaders::ATT1_object)
          {
            QComboBox* comboBox = findChild<QComboBox*>(comboBoxName);
            populateComboBox(comboBox, ObjectSets::BasicObjectSet + ObjectSets::AdvancedObjectSet);
          }
        }
        break;

      case 4: //ATT2
        {
          // Populate QComboBoxes for workstations with a height of 0.0, 0.5, 0.10, 0.15
          mintargetHeight = 0.0;
          maxtargetHeight = 0.15;
          for (const auto& comboBoxName : QComboBoxHeaders::ATT2_ws)
          {
            QComboBox* comboBox = findChild<QComboBox*>(comboBoxName);
            populateComboBox(comboBox, mintargetHeight, maxtargetHeight);
          }

          // Populate QComboBoxes with Basic object
          for (const auto& comboBoxName : QComboBoxHeaders::ATT2_object)
          {
            QComboBox* comboBox = findChild<QComboBox*>(comboBoxName);
            populateComboBox(comboBox, ObjectSets::BasicObjectSet + ObjectSets::AdvancedObjectSet);
          }

          // Populate QComboBoxes with Container
          for (const auto& comboBoxName : QComboBoxHeaders::ATT2_container)
          {
            QComboBox* comboBox = findChild<QComboBox*>(comboBoxName);
            populateComboBox(comboBox, WS.containers);
          }
        }
        break;

      case 5: //FINAL
        {
          // Populate QComboBoxes for workstations with a height of 0.0, 0.5, 0.10, 0.15
          mintargetHeight = 0.0;
          maxtargetHeight = 0.15;
          for (const auto& comboBoxName : QComboBoxHeaders::FINAL_ws)
          {
            QComboBox* comboBox = findChild<QComboBox*>(comboBoxName);
            populateComboBox(comboBox, mintargetHeight, maxtargetHeight);
          }

          // Populate QComboBoxes with Basic object
          for (const auto& comboBoxName : QComboBoxHeaders::FINAL_object)
          {
            QComboBox* comboBox = findChild<QComboBox*>(comboBoxName);
            populateComboBox(comboBox, ObjectSets::BasicObjectSet + ObjectSets::AdvancedObjectSet);
          }

          // Populate QComboBoxes with Container
          for (const auto& comboBoxName : QComboBoxHeaders::FINAL_container)
          {
            QComboBox* comboBox = findChild<QComboBox*>(comboBoxName);
            populateComboBox(comboBox, WS.containers);
          }
        }
        break;
      
      default:
        break;
    }
  }

  // Function to print the data in the vector
  void MainWindow::printWorkstations() 
  {
    for (const auto& workstation : workstations) 
    {
      qDebug() << "Name:" << QString::fromStdString(workstation.name);
      qDebug() << "Height:" << workstation.height;
 
      qDebug() << "Containers:";
      for (const auto& container : workstation.containers) 
      {
        qDebug() << container;
      }
      qDebug() << "------------------------";
    }
  }

  // Function to read and parse the YAML file using std::fstream
  bool MainWindow::parseYamlFile(const QString& filePath)
  {
    std::ifstream file(filePath.toStdString());
    double th = 0.0;

    if (!file.is_open())
    {
      qDebug() << "Error opening file: " << filePath;
      return false;
    }

    wp_task_gui::Workstation ws;

    try
    {
      workstations.clear();
      std::stringstream buffer;
      buffer << file.rdbuf();

      // Attempt to parse YAML data
      YAML::Node yamlData = YAML::Load(buffer.str());

      // Extract workstation names and heights
      for (const auto& entry : yamlData["locations"]) 
      {
        ws.name = entry["place"].as<std::string>();
        ws.height = entry["height"].as<double>();
        ws.location_.position.x = entry["x"].as<double>();
        ws.location_.position.y = entry["y"].as<double>();
        ws.location_.position.z = entry["z"].as<double>();
        ws.dir_ = entry["dir"].as<double>();
        try
        {
          th = ws.dir_;
        }
        catch(const std::exception& e)
        {
          th = 0.0;
          writeLog("[cot_generator]" + QString::number(ws.dir_) +"is not in direction list, set as default 0", Qt::red);
        }
        aricc_utils::euler2Quat( 0.0, 0.0, th, ws.location_.orientation );
        workstations.push_back(ws);
      }

      // Close the file after reading
      file.close();
      return true;
    }
    catch (const YAML::Exception& e)
    {
      // Handle YAML parsing exception
      qDebug() << "Error parsing YAML: " << e.what();
      file.close();
      return false;
    }
  }



  // Function to populate a QComboBox with Table Height
  void MainWindow::populateComboBox(QComboBox* comboBox, float minHeight, float maxHeight)
  {
    if (!comboBox)
    {
        qDebug() << "Error: Provided workstation QComboBox is nullptr.";
        return;
    }

    if (minHeight > maxHeight)
    {
        qDebug() << "Error: minHeight is greater than maxHeight.";
        return;
    }

    comboBox->clear();

    for (const auto& workstation : workstations) 
    {
      if (workstation.name == "Robot" || workstation.name == "Exit")
        continue;

      //BMT, BTT1, BTT2 don't have Shelf, Precision Place, Turining Table
      if ( ( (minHeight == maxHeight) || (taskTabNumber == 2) ) && 
          (workstation.name.find("SH") != std::string::npos || workstation.name.find("PP") != std::string::npos || workstation.name.find("TT") != std::string::npos))
        continue;
      
      //ATT1 don't have Turning Table
      if ((taskTabNumber == 3) && 
          workstation.name.find("TT") != std::string::npos)
          continue;

      //ATT2 don't have Precision Place
      if ((taskTabNumber == 4) && 
          workstation.name.find("PP") != std::string::npos)
          continue;

      float height = workstation.height;
      if (height >= minHeight && height <= maxHeight) 
      {
        comboBox->addItem(QString::fromStdString(workstation.name));
      }
    }
  }

  // Function to populate a QComboBox with ObjectSet or Containers
  void MainWindow::populateComboBox(QComboBox* comboBox, const QStringList& list)
  {
    if (!comboBox)
    {
        qDebug() << "Error: Provided objectset or Containers QComboBox is nullptr.";
        return;
    }

    comboBox->clear();  // Clear existing items in the combo box

    for (const auto& object : list)
    {
      comboBox->addItem(object);
    }
  }

  void MainWindow::on_btn_location_file_clicked()
  {
    openYamlFileInVsCode(filePath_location_aricc);
    openYamlFileInVsCode(filePath_location_cot);
  }

  void MainWindow::on_btn_open_task_file_clicked()
  {
    openYamlFileInVsCode(filePath_task_cot);
  }

  void MainWindow::openYamlFileInVsCode(const QString &filePath)
  {
      QUrl fileUrl = QUrl::fromLocalFile(filePath);
      if (!QDesktopServices::openUrl(fileUrl))
      {
        writeLog("[Error] Failed to open the file in Visual Studio Code.", Qt::red);
      }
      else
      {
        writeLog("Opened the location.yaml file in Visual Studio Code.", Qt::green);
      }
  }

  //color that can be use: red, blue, green, black, white.
  void MainWindow::writeLog(QString str, Qt::GlobalColor color) 
  {
    ui.logging_w->moveCursor (QTextCursor::End); //Move cursor to End

    //Apply Text Color
    QTextCharFormat textFormat;
    textFormat.setForeground(QBrush(color));
    QTextCursor cursor = ui.logging_w->textCursor();
    cursor.mergeCharFormat(textFormat);
    ui.logging_w->setTextCursor(cursor);
    ui.logging_w->append(str); //Insert Text
  }

  unsigned char MainWindow::countLocations(const QString &filePath)
  {
    QFile file(filePath);
    if (!file.open(QIODevice::ReadOnly | QIODevice::Text))
    {
      writeLog ("[ERROR] Could not open file for reading", Qt::red);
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

  void MainWindow::on_btn_save_wp_clicked()
  { 
    QString selectedWorkStation = checkRadioBtnSelection(ui.select_work_station);
    checkRepeatedWorkstation(filePath_location_aricc, selectedWorkStation);
    checkRepeatedWorkstation(filePath_location_cot, selectedWorkStation);
    save_wp(filePath_location_aricc);
    save_wp(filePath_location_cot);
    firstLineEncountered = false;
  }

  void MainWindow::checkRepeatedWorkstation(const QString& filePath, const QString workStation)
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
        writeLog ("File is empty, skipping resize[0]" + filePath, Qt::darkYellow);
      }

      for (const std::string &line : fileContent) 
      {
        fileStream << line << "\n";
      }

      fileStream.close();
      writeLog ("YAML file successfully modified." + filePath, Qt::green);
    }
  }

  void MainWindow::save_wp(const QString &filePath)
  {
    QString selectedWorkStation = checkRadioBtnSelection(ui.select_work_station);
    QString selectedTableHeight = checkRadioBtnSelection(ui.table_height);
    QString selectedAlignDistance = checkRadioBtnSelection(ui.align_distance);

    double xValue = this->base_coordinate.at(0);
    double yValue = this->base_coordinate.at(1);
    double dirValue = this->base_coordinate.at(2);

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

      //Previous code
      /*fileStream << "- {place: '"  << selectedWorkStation.toStdString()  << "', x: '"              << std::to_string(xValue) 
                 << "', y: '"      << std::to_string(yValue)             << "', z: '0', dir: '"    << std::to_string(dirValue) 
                 << "', align: '"  << selectedAlignDistance.toStdString()<< "', height: '"  << selectedTableHeight.toStdString() << "'}\n";*/
      //Previous code


      //Below By Zhenyu
      double correctedTableHeight = selectedTableHeight.toDouble() / 100.0;
      
      fileStream << "- {place: '"  << selectedWorkStation.toStdString()  << "', x: '"              << std::to_string(xValue) 
                 << "', y: '"      << std::to_string(yValue)             << "', z: '0', dir: '"    << std::to_string(dirValue) 
                 << "', align: '"  << selectedAlignDistance.toStdString()<< "', height: '"  << correctedTableHeight << "'}\n";
      //Above By Zhenyu

      fileStream.close();
      
      writeLog ("New line added to the" + filePath, Qt::green);
    } 
    else 
    {
      writeLog ("[ERROR] Failed to open location file for writing." + filePath, Qt::red);
    }
  }

  QString MainWindow::checkRadioBtnSelection(QGroupBox *groupBox)// Function to check the selected table height radio button
  {
    // Find all radio buttons within the table_height QGroupBox
    QList<QRadioButton *> radioButtons = groupBox->findChildren<QRadioButton *>();

    // Iterate through each radio button
    for (auto radioButton : radioButtons) 
    {
      if (radioButton->isChecked()) 
      {
        QString objectName = radioButton->objectName(); // Obtain the object name of the selected radio button.

        if (groupBox->objectName() == "align_distance" || groupBox->objectName() == "table_height")
          objectName = objectName.mid(6);
        
        if (groupBox->objectName() == "align_distance")
        {
          if (objectName == "0cm")
            objectName = "-1.0";

          else if (objectName == "10cm")
            objectName = "0.045";
          
          else if (objectName == "15cm")
            objectName = "0.065";
          
          else if (objectName == "20cm")
            objectName = "0.115";

          else
            writeLog("[ERROR] The alignment distance can't be convert to write into yaml file", Qt::red);
        }

        // qDebug() << "Selected radio button: " << objectName;
        return objectName;

      }
    }
    // Return a default value in case no radio button is selected
    return QString();

  }

  void MainWindow::on_btn_init_wp_file_clicked()
  {
    initYAMLFile(filePath_location_aricc);
    initYAMLFile(filePath_location_cot);
    ui.btn_init_wp_file ->setEnabled(false);
  }

  void MainWindow::initYAMLFile(const QString &filePath) 
  {
    std::fstream fileStream(filePath.toStdString(), std::ios_base::in | std::ios_base::out);

    if (!fileStream.is_open()) 
    {
      writeLog("[ERROR] Could not open YAML file for reading and writing", Qt::red);
      return;
    }

    std::vector<std::string> fileContent;
    std::string line;

    bool tasksHeaderExists = false;
    bool locationsHeaderExists = false;

    // Read and Modify the File Content
    while (std::getline(fileStream, line)) 
    {
      QString qLine = QString::fromStdString(line);

      if (filePath == filePath_task_cot && qLine.contains("tasks:") && !qLine.contains("#"))
      {
        tasksHeaderExists = true;
      }

      if ((filePath == filePath_location_aricc || filePath == filePath_location_aricc) && qLine.contains("locations:") && !qLine.contains("#"))
      {
        locationsHeaderExists = true;
      }
      
      if (qLine.contains("place:") && std::count(line.begin(),line.end(), '#') <= 2) 
      {
        line = "#" + line; // Comment out the "place" lines
      }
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
      writeLog("[WARN] The file content is empty. Skipping file resize(0).", Qt::darkYellow);
    }

    if(!tasksHeaderExists && filePath == filePath_task_cot)
    {
      fileStream << "tasks:" << std::endl;
    }

    if(!locationsHeaderExists && (filePath == filePath_location_aricc || filePath == filePath_location_aricc))
    {
      fileStream << "locations:" << std::endl;
    }

    for (const std::string &line : fileContent) 
    {
      fileStream << line << "\n";
    }

    fileStream.close();
    writeLog("YAML file successfully modified.", Qt::green);
  }
  
  void MainWindow::on_btn_auto_align_clicked()
  {
    StateEnum state;
    QString selectedWorkStation = checkRadioBtnSelection(ui.select_work_station);
    double alignDist = (ui.dist_align->value() + 1.5) / 100.0;

    state = qnode.moveBaseAlignment(alignDist,"align_forward", selectedWorkStation.toStdString());
    if (state == SUCCEEDED)
    {
      writeLog("[Action SUCEEDED] robot aligned to work station", Qt::green);
    }
    else if (state == ABORTED)
    {
      writeLog("[Action ABORTED] base alignment aborted", Qt::red);
    }

  }

  void MainWindow::on_btn_send_goal_clicked()
  {
    if (!parseYamlFile(filePath_location_cot))
    {
        // Handle error
        writeLog("[Error] Failed to read and parse the task.yaml file in COT.", Qt::red);
        return;
    }
    
    StateEnum state;
    QString selectedWorkStation = checkRadioBtnSelection(ui.select_work_station);
    geometry_msgs::Pose Location;

    for (size_t i = 0 ; i < workstations.size() ; ++i)
    {
      if(workstations.at(i).name == selectedWorkStation.toStdString())
      {
        Location = workstations.at(i).location_;
      }
    }

    state = qnode.moveBaseGlobal(Location);
    if (state == SUCCEEDED)
    {
      writeLog("[Action SUCEEDED] robot Global Move base reached work station", Qt::green);
    }
    else if (state == ABORTED)
    {
      writeLog("[Action ABORTED] global move base abort", Qt::red);
    }
  }

  unsigned short int MainWindow::getTabNumber() const 
  {
    return tabNumber;
  }

} // namespace wp_task_gui