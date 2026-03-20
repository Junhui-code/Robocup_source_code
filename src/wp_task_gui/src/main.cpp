//This file contains the main fucntion of my application.
//It serves as the entry point of my program
//Entry point of the program
//Initialize the Qt application and create the main window or any other necessary setup before running the event loop.

#include "../include/wp_task_gui/main_window.h"
#include <QApplication>
#include <QtGui>


int main(int argc, char *argv[])
{
    /*********************
    ** Qt
    **********************/

    QApplication app(argc, argv);
    ros::init(argc, argv, "wp_task_gui");
    wp_task_gui::MainWindow w(argc, argv);
    w.show();
    app.connect(&app, SIGNAL(lastWindowClosed()), &app, SLOT(quit()));
    int result = app.exec(); //start the event loop.
    
	return result;
} 
