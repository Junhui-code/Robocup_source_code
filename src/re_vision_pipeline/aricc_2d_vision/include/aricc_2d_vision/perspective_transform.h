//Last edited: 23/07/2019 By: Nix

#ifndef ARICC_2D_VISION_PERSPECTIVE_TRANSFORM_H_
#define ARICC_2D_VISION_PERSPECTIVE_TRANSFORM_H_

#include <aricc_topic_tools/connection_based_nodelet.h>
#include <aricc_2d_vision/PerspectiveTransformConfig.h>
#include <dynamic_reconfigure/server.h>
#include <sensor_msgs/Image.h>
#include <opencv2/opencv.hpp>

namespace aricc_2d_vision
{
  class PerspectiveTransform: public aricc_topic_tools::ConnectionBasedNodelet
  {
  public:
    typedef aricc_2d_vision::PerspectiveTransformConfig Config;

  protected:

    virtual void onInit();
    virtual void subscribe();
    virtual void unsubscribe();
    virtual void configCallback(Config &config, uint32_t level);
    virtual void execute(const sensor_msgs::Image::ConstPtr& image_msg);

    ros::Subscriber sub_;
    ros::Publisher pub_;
    boost::mutex mutex_;
    boost::shared_ptr<dynamic_reconfigure::Server<Config> > srv_;
    int x1_, x2_, x3_, x4_;
    int y1_, y2_, y3_, y4_;

  private:



  };
}

#endif
