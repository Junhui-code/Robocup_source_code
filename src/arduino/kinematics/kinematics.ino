/*
  ARICCSPSTKsss 
  Eel Noraj
  Reivax Rege
  Naii Rohk
*/
//15/6/2021 works with current version of arduino mega 2560 all on serial 1 
//21/6/21 kinematics all right last edited n checked by Klee(jay)
//12/7/2021 fixed the swapped encoders - Iian

// Upload to PORT ttyACM0

#include <Arduino.h>
#include <SoftwareSerial.h>
#include <RoboClaw.h>

#include <ros.h>
#include <ros/time.h>
#include <stdlib.h>
#include <geometry_msgs/Twist.h>
#include <geometry_msgs/Quaternion.h>
#include <robo_base/RoboclawData.h> 
#include <sensor_msgs/JointState.h>
#include <tf/tf.h>
#include <tf/transform_broadcaster.h>
#include <nav_msgs/Odometry.h>
#include <math.h>

#include <std_msgs/String.h>

#include "Kinematics.h"

// Communication
#define ROS_BAUD_RATE 115200   //115200 og 57600
#define RC_BAUD_RATE 115200    //115200 57600

// RC Addresses
#define ADD_FRONT 0x80
#define ADD_REAR 0x81

#define MAX_SPEED 1.15              //m/s
#define MAX_ROTATE 1.0              //rad/s

// Kinematics constants
#define MOTOR_MAX_RPM 220           // motor's maximum rpm
#define WHEEL_DIAMETER 0.101859     // robot's wheel diameter expressed in meters
#define FR_WHEEL_DISTANCE 0.39      // distance between front wheel and rear wheel
#define LR_WHEEL_DISTANCE 0.39      // distance between left wheel and right wheel
#define PWM_BITS 7                  // microcontroller's PWM pin resolution. Arduino Uno/Mega Teensy is using 8 bits(0-255)

// Odom constants
#define EN2MS (60.00/1500)                  // Convert encoder pulse to ms
#define MS2EN (1500/60.00)                  // Convert ms to encoder pulse

#define ODOM_RATE 100.0                     // Rate at which the Odometry publishes (refer to the main loop)
#define ODOM_INTERVAL (1000.0/ODOM_RATE)    // Interval

#define CMD_RATE 30.0                       // Rate at which the command publishes (refer to the main loop)
#define CMD_INTERVAL (1000.0/CMD_RATE)      // Interval

//PI
#define PI 3.1415926535897932384626433832795


// The base and odometry frames
char baseFrame[] = "/base_footprint";
char odomFrame[] = "/odom";

unsigned long odom_timestamp = 0;
unsigned long cmd_timestamp = 0;
ros::Time current_time, last_time;

double x = 0.0, y = 0.0, theta = 0.0;
double prev_enc_fl = 0.0, prev_enc_fr = 0.0, prev_enc_bl = 0.0, prev_enc_br = 0.0;

ros::NodeHandle_<ArduinoHardware, 15, 15, 512, 1024> nh;
geometry_msgs::Twist vel_msg;
robo_base::RoboclawData data_msg;
sensor_msgs::JointState joint_state;

// Initialize
float linear_vel_x = 0.0;
float linear_vel_y = 0.0;
float angular_vel_z = 0.0;
float pos[4];

Kinematics kinematics(MOTOR_MAX_RPM, WHEEL_DIAMETER, FR_WHEEL_DISTANCE, LR_WHEEL_DISTANCE, PWM_BITS);

/* Hardware Serial (Tx Rx both works) */
RoboClaw roboclaw_front = RoboClaw(&Serial1,10000);
//boClaw roboclaw_front = RoboClaw(&Serial2,10000);

/* Software Serial (Tx is working, but Rx is not) */
// SoftwareSerial serial_front(18,11);
// RoboClaw roboclaw_front(&serial_front,10000);
// SoftwareSerial serial_back(19,10);
// RoboClaw roboclaw_front(&serial_back,10000);

// Publisher
ros::Publisher dataPub("/roboclaw_data", &data_msg);
ros::Publisher jointStatePub("/wheel_rotation", &joint_state);

void velCallback(const geometry_msgs::Twist &vel)
{
  Kinematics::output pwm;
  cmd_timestamp = millis();

  //simulated required velocities
  linear_vel_x =  vel.linear.x; //* 1.1;
  linear_vel_y =  vel.linear.y; //* 1.35;
  angular_vel_z =  vel.angular.z;

  if (linear_vel_x >= MAX_SPEED) linear_vel_x = MAX_SPEED;
  else if (linear_vel_x <= -MAX_SPEED) linear_vel_x = -MAX_SPEED;

  if (linear_vel_y >= MAX_SPEED) linear_vel_y = MAX_SPEED;
  else if (linear_vel_y <= -MAX_SPEED) linear_vel_y = -MAX_SPEED;

  if (angular_vel_z >= MAX_ROTATE) angular_vel_z = MAX_ROTATE;
  else if (angular_vel_z <= -MAX_ROTATE) angular_vel_z = -MAX_ROTATE;

  // Calculate the PWM for each motor
  pwm = kinematics.getPWM(linear_vel_x, linear_vel_y, angular_vel_z);

  // Publish command to Roboclaw
  //ORIGINAL CODE
  if (pwm.motor1 >= 0) roboclaw_front.ForwardM1(ADD_FRONT, pwm.motor1);
  else roboclaw_front.BackwardM1(ADD_FRONT, abs(pwm.motor1));

  if (pwm.motor2 >= 0) roboclaw_front.ForwardM2(ADD_FRONT, pwm.motor2);
  else roboclaw_front.BackwardM2(ADD_FRONT, abs(pwm.motor2));

  if (pwm.motor3 >= 0) roboclaw_front.ForwardM1(ADD_REAR, pwm.motor3);
  else roboclaw_front.BackwardM1(ADD_REAR, abs(pwm.motor3));

  if (pwm.motor4 >= 0) roboclaw_front.ForwardM2(ADD_REAR, pwm.motor4);
  else roboclaw_front.BackwardM2(ADD_REAR, abs(pwm.motor4));

  // In case front and back wheels are flipped
//  if (pwm.motor1 >= 0) roboclaw_front.ForwardM1(ADD_REAR, pwm.motor1);
//  else roboclaw_front.BackwardM1(ADD_REAR, abs(pwm.motor1));
//  
//  if (pwm.motor2 >= 0) roboclaw_front.ForwardM2(ADD_REAR, pwm.motor2);
//  else roboclaw_front.BackwardM2(ADD_REAR, abs(pwm.motor2));
//  
//  if (pwm.motor3 >= 0) roboclaw_front.ForwardM1(ADD_FRONT, pwm.motor3);
//  else roboclaw_front.BackwardM1(ADD_FRONT, abs(pwm.motor3));
//  
//  if (pwm.motor4 >= 0) roboclaw_front.ForwardM2(ADD_FRONT, pwm.motor4);
//  else roboclaw_front.BackwardM2(ADD_FRONT, abs(pwm.motor4));
  
}

void odometry(void) {
  // Odometry computation (communication with ros)
  odom_timestamp = millis();
  current_time = nh.now();

  // Forward kinematics
  uint8_t status1;
  bool error = false, valid1, valid2, valid3, valid4;
  double enc_fl = 0.0, enc_fr = 0.0, enc_bl = 0.0, enc_br = 0.0;
  double diff_fl = 0.0, diff_fr = 0.0, diff_bl = 0.0, diff_br = 0.0;

  // Reading encoder values and convert it into RPM
  // ORIGINAL CODE
  enc_fl = (double)((int32_t)roboclaw_front.ReadEncM1(ADD_FRONT, &status1, &valid1))*EN2MS;
  enc_fr = (double)((int32_t)roboclaw_front.ReadEncM2(ADD_FRONT, &status1, &valid2))*EN2MS;
  enc_bl = (double)((int32_t)roboclaw_front.ReadEncM1(ADD_REAR, &status1, &valid3))*EN2MS;
  enc_br = (double)((int32_t)roboclaw_front.ReadEncM2(ADD_REAR, &status1, &valid4))*EN2MS;
  
  // In case front and back wheels are flipped
//  enc_fl = (double)((int32_t)roboclaw_front.ReadEncM1(ADD_REAR, &status1, &valid1))*EN2MS;
//  enc_fr = (double)((int32_t)roboclaw_front.ReadEncM2(ADD_REAR, &status1, &valid2))*EN2MS;
//  enc_bl = (double)((int32_t)roboclaw_front.ReadEncM1(ADD_FRONT, &status1, &valid3))*EN2MS;
//  enc_br = (double)((int32_t)roboclaw_front.ReadEncM2(ADD_FRONT, &status1, &valid4))*EN2MS;

  if (!valid1) {
   nh.logwarn("Invalid, encoder 1 not found!");   
   error = true;
  }

  if (!valid2) {
    nh.logwarn("Invalid, encoder 2 not found!");
    error = true;
  }

  if (!valid3) {
    nh.logwarn("Invalid, encoder 3 not found!");
    error = true;
  }

  if (!valid4) {
    nh.logwarn("Invalid, encoder 4 not found!");
    error = true;
  }

  if (!error) {
    // Finding difference between current encoder and prev encoder values
    diff_fl = enc_fl - prev_enc_fl;
    diff_fr = enc_fr - prev_enc_fr;
    diff_bl = enc_bl - prev_enc_bl;
    diff_br = enc_br - prev_enc_br;

    // Storing previous values
    prev_enc_fl = enc_fl;
    prev_enc_fr = enc_fr;
    prev_enc_bl = enc_bl;
    prev_enc_br = enc_br;

    Kinematics::velocities vel;
    vel = kinematics.getVelocities(diff_fl, diff_fr, diff_bl, diff_br);

    double dt = (current_time - last_time).toSec();
    double delta_x =  (vel.linear_x*cos(theta) - vel.linear_y*sin(theta)) * dt * 0.979;
    double delta_y = (vel.linear_x*sin(theta) + vel.linear_y*cos(theta)) * dt * 0.8633;
    double delta_th = vel.angular_z * dt * 0.9786;

    x = data_msg.pose.position.x + delta_x;
    y = data_msg.pose.position.y + delta_y;
    theta += delta_th;

    // Update odometry lite msg
    /* Publish the distances and speeds on the odom topic.
       Set the timestamp to the last encoder time. */
    data_msg.header.stamp = nh.now(); //timestamp

    // Robot RPM for each motor
    data_msg.enc.enc_fl = diff_fl;
    data_msg.enc.enc_fr = diff_fr;
    data_msg.enc.enc_bl = diff_bl;
    data_msg.enc.enc_br = diff_br;

    // Robot pose & twist
    data_msg.pose.position.x = x;
    data_msg.pose.position.y = y;
    data_msg.pose.position.z = 0.0;
    data_msg.pose.orientation = tf::createQuaternionFromYaw(theta);
    
    data_msg.twist.linear.x = vel.linear_x;
    data_msg.twist.linear.y = vel.linear_y;
    data_msg.twist.angular.z = vel.angular_z; //theta; //*57.2958; //vel.angular_z;

    //Converting RPM to theta to find position of wheel
//    float radianPerSec, theta_wheel;
//    
//    radianPerSec = (diff_fl * 2 * PI) / 60;
//    theta_wheel = radianPerSec * dt;
//    pos[0] += theta_wheel;
//
//    radianPerSec = (diff_fr * 2 * PI) / 60;
//    theta_wheel = radianPerSec * dt;
//    pos[1] += theta_wheel;
//
//    radianPerSec = (diff_bl * 2 * PI) / 60;
//    theta_wheel = radianPerSec * dt;
//    pos[2] += theta_wheel;
//
//    radianPerSec = (diff_br * 2 * PI) / 60;
//    theta_wheel = radianPerSec * dt;
//    pos[3] += theta_wheel;
//
//    for (int i = 0; i < 4; i++) {
//      if (pos[i] > 3.14)
//      pos[i] = -3.14;
//      
//      else if (pos[i] < -3.14)
//        pos[i] = 3.14;
//    }
//
//    joint_state.header.stamp = nh.now();
//    char *wheel_name[] = {"wheel_joint_fl", "wheel_joint_fr", "wheel_joint_bl", "wheel_joint_br"};
//    float value[] = {0.0f, 0.0f, 0.0f, 0.0f};
//    joint_state.name_length = 4;
//    joint_state.name = wheel_name;
//    joint_state.position_length = 4;
//    joint_state.position = pos;
//    joint_state.velocity_length = 4;
//    joint_state.velocity = value;
//    joint_state.effort_length = 4;
//    joint_state.effort = value;

    dataPub.publish(&data_msg);
//    jointStatePub.publish(&joint_state);
    last_time = current_time;
  }

  else
    return;
}

// Subcriber
ros::Subscriber<geometry_msgs::Twist> velSub("/cmd_vel", velCallback);


void stopRobot(void)
{
  cmd_timestamp = millis();

  // Publish command to Roboclaw
  roboclaw_front.SpeedM1(ADD_FRONT, 0);    //front left
  roboclaw_front.SpeedM2(ADD_FRONT, 0);    //back right
  roboclaw_front.SpeedM1(ADD_REAR, 0);     //front left
  roboclaw_front.SpeedM2(ADD_REAR, 0);     //back right
}


void setup()
{
  Serial.begin(ROS_BAUD_RATE);
  roboclaw_front.begin(RC_BAUD_RATE);
  //roboclaw_front.begin(RC_BAUD_RATE);

  delay(1000);

  nh.getHardware()->setBaud(ROS_BAUD_RATE);
  nh.initNode();
  nh.subscribe(velSub);
  nh.advertise(dataPub);
  nh.advertise(jointStatePub);

  // --Initialize--
  data_msg.header.frame_id = odomFrame;
  data_msg.child_frame_id = baseFrame;
  
  odom_timestamp = millis();
  cmd_timestamp = millis();

  for (int i = 0; i < 4; i++) 
    pos[i] = 0.0;
    
  current_time = nh.now();
  last_time = nh.now();
}

void loop()
{
  unsigned long loop_timestamp = millis();

  // Update odom
  if ( (loop_timestamp-odom_timestamp) >= ODOM_INTERVAL ){
    odometry();
    odom_timestamp=loop_timestamp;
  }

  nh.spinOnce();
  

  // Stop if no more cmd_vel msgs
//  if ( (loop_timestamp-cmd_timestamp) >= CMD_INTERVAL )
//    stopRobot();

  //delay(1); - Delay cause memory loss, rosserial issue
}
