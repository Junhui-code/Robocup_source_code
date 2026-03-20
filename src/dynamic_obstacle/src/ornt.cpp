#include "ros/ros.h"
#include <iostream>
#include <unistd.h> // For read() and STDIN_FILENO
#include <termios.h> // For non-blocking input handling
#include <geometry_msgs/Twist.h>

int rotational_speed = 0;
int max_rotational_speed = 30;
int translational_speed = 0;
int max_translational_speed = 30;

// Function to configure terminal to read input without waiting for Enter
void setNonBlockingInput() {
    termios t;
    tcgetattr(STDIN_FILENO, &t); // Get terminal attributes
    t.c_lflag &= ~ICANON; // Disable canonical mode
    t.c_lflag &= ~ECHO;   // Disable echo
    t.c_cc[VMIN] = 0;     // Minimum number of characters to read
    t.c_cc[VTIME] = 0;    // No timeout
    tcsetattr(STDIN_FILENO, TCSANOW, &t); // Apply attributes immediately
}

// Function to restore terminal to original settings
void restoreTerminal() {
    termios t;
    tcgetattr(STDIN_FILENO, &t);
    t.c_lflag |= ICANON; // Enable canonical mode
    t.c_lflag |= ECHO;   // Enable echo
    tcsetattr(STDIN_FILENO, TCSANOW, &t);
}

int main(int argc, char **argv) {
    // Initialize ROS
    ros::init(argc, argv, "real_time_keyboard_input");
    ros::NodeHandle nh;

    ros::Publisher vel_pub = nh.advertise<geometry_msgs::Twist>("/cmd_vel_slow", 10);
    ros::Rate rate(1);

    ROS_INFO("Real-Time Keyboard Input Node Started. Press 'q' to quit.");

    setNonBlockingInput(); // Configure terminal for non-blocking input

    char inputChar;
    while (ros::ok()) {
        ssize_t bytesRead = read(STDIN_FILENO, &inputChar, 1); // Non-blocking read

        geometry_msgs::Twist msg;

        ROS_INFO("%.2f, %.2f, %zd", translational_speed / 100.0, rotational_speed / 100.0, bytesRead); //

        if (bytesRead > 0) {
            // Key was pressed; log it
            ROS_INFO("Key pressed: %c", inputChar);

            // Exit on specific key (e.g., 'q')
            if (inputChar == '`') {
                if(rotational_speed < max_rotational_speed) rotational_speed += 2;
            } else if (inputChar == '1') {
                if(rotational_speed > -max_rotational_speed) rotational_speed += -2;
            } else if (inputChar == '-') {
                if(translational_speed < max_translational_speed) translational_speed += 1;
            } else if (inputChar == '+') {
                if(translational_speed > -max_translational_speed) translational_speed += -1;
            } else if (inputChar == 'q') {
                ROS_INFO("Exiting...");
                break;
            }

            msg.linear.x = translational_speed / 100.0;
            msg.angular.z = rotational_speed / 100.0;
            vel_pub.publish(msg);

        }else if((rotational_speed != 0 || translational_speed != 0)){
            if(rotational_speed > 0.0) rotational_speed -= 2;
            else if(rotational_speed < 0.0) rotational_speed += 2;
            if(translational_speed > 0.0) translational_speed -= 1;
            else if(translational_speed < 0.0) translational_speed += 1;
            msg.linear.x = translational_speed / 100.0;
            msg.angular.z = rotational_speed / 100.0;
            vel_pub.publish(msg);
        }

        // Small sleep to prevent CPU overuse
        usleep(35000); // Sleep for 35ms
        ros::spinOnce();
    }

    restoreTerminal(); // Restore terminal settings before exiting
    return 0;
}
