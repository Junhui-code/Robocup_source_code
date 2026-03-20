#include "splackie_speaker/speaker_lib.h"


namespace splackie_speaker {

SpeakerLib::SpeakerLib(ros::NodeHandle nh) : nh_(nh){
    pub_ = nh_.advertise<splackie_speaker::SpeakerState>("speaker/state", 10);
    //ROS_INFO("SpeakerLib initialized");
}

SpeakerLib::~SpeakerLib() {};

void SpeakerLib::say(const std::string& action, const std::vector<std::string>& objects) {
    SpeakerState msg;
    msg.action = action;
    msg.objects = objects;
    pub_.publish(msg);

    ROS_INFO_STREAM("SpeakerLib → Published: action=" << action << ", objects=["
                    << (objects.empty() ? "" : objects[0]));
    for (size_t i = 1; i < objects.size(); ++i) {
        ROS_INFO_STREAM(", " << objects[i]);
    }
    ROS_INFO_STREAM("]");
}

} // namespace splackie_speaker