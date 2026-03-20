#include "aricc_2d_vision/medium.h"
#include <cv_bridge/cv_bridge.h>
#include <sensor_msgs/image_encodings.h>

namespace aricc_2d_vision
{
  void Medium::onInit()
  {
    ConnectionBasedNodelet::onInit();
    srv_ = boost::make_shared <dynamic_reconfigure::Server<Config> > (*pnh_);
    dynamic_reconfigure::Server<Config>::CallbackType f;
    f = boost::bind(&Medium::configCallback, this, _1, _2);
    srv_->setCallback (f);
    pnh_->param("vision_state", vision_state_, 0);
    pnh_->param("table_height", height);
    pub_barrier = advertise<sensor_msgs::Image>(*pnh_, "output/barrier", 1);
    pub_barrier_r = advertise<sensor_msgs::Image>(*pnh_, "output/barrier_r", 1);
    pub_container = advertise<sensor_msgs::Image>(*pnh_, "output/container", 1);
    pub_shelf = advertise<sensor_msgs::Image>(*pnh_, "output/shelf", 1);
    pub_dl_table = advertise<sensor_msgs::Image>(*pnh_, "output/dl", 1);
    pub_dl_rtt = advertise<sensor_msgs::Image>(*pnh_, "output/dl_rtt", 1);
    pub_dl_oct = advertise<sensor_msgs::Image>(*pnh_, "output/dl_oct", 1);
  }

  void Medium::subscribe()
  {
    sub_ = pnh_->subscribe("input", 1, &Medium::execute, this);
    sub_rear = pnh_->subscribe("input/rear", 1, &Medium::execute_r, this);
    sub_dl = pnh_->subscribe("input/dl", 1, &Medium::execute_dl, this);
  }

  void Medium::unsubscribe()
  {
    sub_.shutdown();
    sub_rear.shutdown();
    sub_dl.shutdown();
  }

  void Medium::configCallback(Config &config, uint32_t level)
  {
    boost::mutex::scoped_lock lock(mutex_);
    vision_state_ = config.vision_state;
    vision_state_dl_ = config.vision_state_dl;
  }

  void Medium::execute(const sensor_msgs::Image::ConstPtr &image_msg)
  {
    pnh_->getParam("/aricc_2d_vision/Medium/vision_state", vision_state_);

    cv::Mat output = cv_bridge::toCvShare(image_msg, image_msg->encoding)->image;
    if (vision_state_ == 0)
    {
      // Default
      pub_barrier.publish(cv_bridge::CvImage(image_msg->header, image_msg->encoding, output).toImageMsg());
      pub_barrier_r.publish(cv_bridge::CvImage(image_msg->header, image_msg->encoding, output).toImageMsg());
      pub_container.publish(cv_bridge::CvImage(image_msg->header, image_msg->encoding, output).toImageMsg());
    }
    else if (vision_state_ == 1)
    {
      // Navigation
      pub_barrier.publish(cv_bridge::CvImage(image_msg->header, image_msg->encoding, output).toImageMsg());
      pub_barrier_r.publish(cv_bridge::CvImage(image_msg->header, image_msg->encoding, output).toImageMsg());
    }
    else if (vision_state_ == 2)
    {
      // Table packages
      pub_container.publish(cv_bridge::CvImage(image_msg->header, image_msg->encoding, output).toImageMsg());
    }
    else if (vision_state_ = 3)
      return;
  }

  void Medium::execute_r(const sensor_msgs::Image::ConstPtr &image_msg)
  {
    pnh_->getParam("/aricc_2d_vision/Medium/vision_state", vision_state_);

    cv::Mat output_rear = cv_bridge::toCvShare(image_msg, image_msg->encoding)->image;
    if (vision_state_ == 0)
    {
      pub_barrier_r.publish(cv_bridge::CvImage(image_msg->header, image_msg->encoding, output_rear).toImageMsg());
    }
    else if (vision_state_ == 1)
    {
      pub_barrier_r.publish(cv_bridge::CvImage(image_msg->header, image_msg->encoding, output_rear).toImageMsg());
    }
  }

  void Medium::execute_dl(const sensor_msgs::Image::ConstPtr &image_msg)
  {
    pnh_->getParam("/aricc_2d_vision/Medium/vision_state_dl", vision_state_dl_);

    cv::Mat output_dl = cv_bridge::toCvShare(image_msg, image_msg->encoding)->image;
    if (vision_state_dl_ == 0)
    {
      // Default
      pub_dl_table.publish(cv_bridge::CvImage(image_msg->header, image_msg->encoding, output_dl).toImageMsg());
      pub_dl_rtt.publish(cv_bridge::CvImage(image_msg->header, image_msg->encoding, output_dl).toImageMsg());
    }
    else if (vision_state_dl_ == 1)
    {
      // Table
      pub_dl_table.publish(cv_bridge::CvImage(image_msg->header, image_msg->encoding, output_dl).toImageMsg());
    }
    else if (vision_state_dl_ == 2)
    {
      // RTT
      pub_dl_rtt.publish(cv_bridge::CvImage(image_msg->header, image_msg->encoding, output_dl).toImageMsg());
    }
    else if (vision_state_dl_ = 3)
    {
      // OCT
      pub_dl_oct.publish(cv_bridge::CvImage(image_msg->header, image_msg->encoding, output_dl).toImageMsg());
    }
    else
      return;
  }

}
  #include <pluginlib/class_list_macros.h>
  PLUGINLIB_EXPORT_CLASS (aricc_2d_vision::Medium, nodelet::Nodelet);
