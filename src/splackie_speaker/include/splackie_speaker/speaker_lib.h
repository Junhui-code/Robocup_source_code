#ifndef SPLACKIE_SPEAKER_LIB_H
#define SPLACKIE_SPEAKER_LIB_H

#include <ros/ros.h>
#include <splackie_speaker/SpeakerState.h>
#include <vector>
#include <string>

namespace splackie_speaker {

class SpeakerLib {
public:
    // Constructor
    SpeakerLib(ros::NodeHandle nh);
    virtual ~SpeakerLib();

    // Publish a command
    void say(const std::string& action, const std::vector<std::string>& objects = {});


private:
    ros::Publisher pub_;
    ros::NodeHandle nh_;
};

} // namespace splackie_speaker

#endif // SPLACKIE_SPEAKER_LIB_H
