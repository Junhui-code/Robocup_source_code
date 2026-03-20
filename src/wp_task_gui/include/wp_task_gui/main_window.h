//This is the header file that contain the 'GUI_FENG' class declaration.

#ifndef WP_TASK_GUI_MAIN_WINDOW_H_
#define WP_TASK_GUI_MAIN_WINDOW_H_

/*****************************************************************************
** Includes
*****************************************************************************/

#include <QMainWindow>
#include "ui_main_window_wp.h"
#include "qnode.h"
#include "objectSet.h"
#include "QtComboBoxHeaders.h"
#include <QTimer>
#include <map>
#include <yaml-cpp/yaml.h>
#include <cstdlib>  

/*****************************************************************************
** Namespace
*****************************************************************************/

namespace wp_task_gui{

/*****************************************************************************
** Struc [WorkStation]
*****************************************************************************/

    struct Workstation 
    {
        std::string name;
        float height;


        QStringList containers = {"Table", "Red Container", "Blue Container"};
        

        geometry_msgs::Pose location_;
        double dir_;
    };

/*****************************************************************************
** Interface [MainWindow]
*****************************************************************************/
    class MainWindow : public QMainWindow
    {
        Q_OBJECT

        public:
            explicit MainWindow(int argc, char** argv, QWidget *parent = 0);
            ~MainWindow();
            void writeLog(QString str, Qt::GlobalColor color);
            unsigned short int getTabNumber() const;
            

        private slots:
            void timerCallback();

            void on_btn_start_timer_clicked(void);

            void on_btn_location_file_clicked();

            void on_btn_save_wp_clicked();

            void save_wp(const QString &filePath);

            void on_btn_init_wp_file_clicked();

            unsigned char countLocations(const QString &filePath);

            void initYAMLFile(const QString &filePath);

            QString checkRadioBtnSelection(QGroupBox *groupBox);
            
            void openYamlFileInVsCode(const QString &filePath);

            bool parseYamlFile(const QString& filePath);

            void populateComboBox(QComboBox* comboBox, float minHeight, float maxHeight);
            
            void printWorkstations();

            void populateComboBox(QComboBox* comboBox, const QStringList& list);

            void tabSelected();

            void readTaskConfigNCombine();

            void on_btn_load_task_clicked();

            void on_btn_print_task_clicked();

            void print_task();

            void on_btn_open_task_file_clicked();

            void on_btn_auto_align_clicked();

            QString determineAction(const QString& srcPlace, const QString& destPlace);

            QString determineContainerAction(const QString& test, const QString& place, const QString& destPlace, const QString& destContainer);

            void saveTaskConfigToFile();

            void combineTasks(unsigned char max_object = 3);
            
            bool isSamePlaceNAction(const wp_task_gui::Task& task1, const wp_task_gui::Task& task2);

            void updateFilePaths();

            void on_btn_send_goal_clicked();

            void checkRepeatedWorkstation(const QString& filePath, const QString workStation);

        private:
            Ui::MainWindowDesign ui;
            QNode qnode;
            QTimer *timer;
            QString filePath_location_aricc;
            QString filePath_location_cot;
            QString filePath_task_cot;
            QString filePath_map_pgm;
            std::vector<double> base_coordinate; 
            unsigned short int taskTabNumber;
            unsigned short int tabNumber;
            bool firstLineEncountered = true;
            std::vector<wp_task_gui::Task> tasksVector;
            std::vector<wp_task_gui::Workstation> workstations;
    };


}



#endif // MAIN_WINDOW.h
