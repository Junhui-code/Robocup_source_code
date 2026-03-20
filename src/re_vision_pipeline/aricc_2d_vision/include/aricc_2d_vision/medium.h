#ifndef ARICC_2D_VISION_MEDIUM_H_
#define ARICC_2D_VISION_MEDIUM_H_

#include <aricc_topic_tools/connection_based_nodelet.h>
#include <aricc_2d_vision/MediumConfig.h>
#include <dynamic_reconfigure/server.h>
#include <sensor_msgs/Image.h>
#include <opencv2/opencv.hpp>

namespace aricc_2d_vision
{
  class Medium: public aricc_topic_tools::ConnectionBasedNodelet
  {
    public:
      typedef aricc_2d_vision::MediumConfig Config;

    protected:

      virtual void onInit();
      virtual void subscribe();
      virtual void unsubscribe();
      virtual void configCallback(Config &config, uint32_t level);
      virtual void execute(const sensor_msgs::Image::ConstPtr &image_msg);
      virtual void execute_dl(const sensor_msgs::Image::ConstPtr &image_msg);
      virtual void execute_r(const sensor_msgs::Image::ConstPtr &image_msg);

      ros::Subscriber sub_;
      ros::Subscriber sub_dl;
      ros::Subscriber sub_rear;
      ros::Publisher pub_;
      ros::Publisher pub_barrier;
      ros::Publisher pub_barrier_r;
      ros::Publisher pub_container;
      ros::Publisher pub_shelf;
      ros::Publisher pub_dl_table;
      ros::Publisher pub_dl_rtt;
      ros::Publisher pub_dl_oct;
      boost::mutex mutex_;
      boost::shared_ptr<dynamic_reconfigure::Server<Config>> srv_;
      int vision_state_;
      int vision_state_dl_;
      double table_height_, shelf_height_, rtt_height_,height;

    private:

  };
}

#endif
