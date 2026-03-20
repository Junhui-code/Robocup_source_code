#include <ros.h>
#include <ArduinoHardware.h>
#include <std_msgs/Int32.h>
#include <std_msgs/String.h>
#include <FastLED.h>

#define NUM_LEDS 16
#define DATA_PIN 12
#define ROS_BAUD_RATE 115200

CRGB leds[NUM_LEDS];

ros::NodeHandle nh;

String one;


void messageCb(const std_msgs::String& nav_msg) {
  one = nav_msg.data;
}

ros::Subscriber<std_msgs::String> sub1("re_pick_led", messageCb);


void blinkColor(CRGB color) {
  fill_solid(leds, NUM_LEDS, color);
  FastLED.show();
  delay(235);
  fill_solid(leds, NUM_LEDS, CRGB::Black);
  FastLED.show();
  delay(235);
}

void displayColor(CRGB color) {
  fill_solid(leds, NUM_LEDS, color);
  FastLED.show();
  delay(235);
}

void setup() {
  Serial.begin(ROS_BAUD_RATE);
  delay(1000);

  FastLED.addLeds<WS2812B, DATA_PIN, GRB>(leds, NUM_LEDS);
  FastLED.setBrightness(255);

  nh.getHardware()->setBaud(ROS_BAUD_RATE);
  nh.initNode();
  nh.subscribe(sub1);
}

void loop() {
  if (one == "default") {
    displayColor(CRGB::White);
  } 
    // Navigation
    else if (one == "moving") {
    blinkColor(CRGB::DarkBlue);
  } else if (one == "checknextstation") {
    blinkColor(CRGB::Yellow);
  } else if (one == "success") {
    blinkColor(CRGB::Green);
  } else if (one == "abort") {
    blinkColor(CRGB::Red);
  } 
    // ARM
    else if (one == "findobject") {
    blinkColor(CRGB::Aqua);
  } else if (one == "picking") {
    blinkColor(CRGB::Chocolate);
  } else if (one == "placing") {
    blinkColor(CRGB::Purple);
  } 
  
  nh.spinOnce();
  delay(1);
}
