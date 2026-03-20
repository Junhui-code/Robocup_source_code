#include "aricc_2d_vision/colour_finder.h"

namespace aricc_2d_vision{

  void ColourFinder::onInit(){
    ConnectionBasedNodelet::onInit();
    pnh_->param("h_high", h_high_, 10);
    pnh_->param("h_low",  h_low_, 10);

    pnh_->param("s_high", s_high_, 10);
    pnh_->param("s_low",  s_low_, 10);

    pnh_->param("v_high", v_high_, 10);
    pnh_->param("v_low",  v_low_, 10);
    pnh_->param("Blue_Barrier",  Blue_Barrier_, false);
    pnh_->param("b_h_high", b_h_high_, 10);
    pnh_->param("b_h_low",  b_h_low_, 10);

    pnh_->param("b_s_high", b_s_high_, 10);
    pnh_->param("b_s_low",  b_s_low_, 10);

    pnh_->param("b_v_high", b_v_high_, 10);
    pnh_->param("b_v_low",  b_v_low_, 10);
    pnh_->param("Red_Barrier",  Red_Barrier_, false);
    pnh_->param("r_h_high", r_h_high_, 10);
    pnh_->param("r_h_low",  r_h_low_, 10);

    pnh_->param("r_s_high", r_s_high_, 10);
    pnh_->param("r_s_low",  r_s_low_, 10);

    pnh_->param("r_v_high", r_v_high_, 10);
    pnh_->param("r_v_low",  r_v_low_, 10);

    srv_ = boost::make_shared <dynamic_reconfigure::Server<Config> > (*pnh_);
    dynamic_reconfigure::Server<Config>::CallbackType f =
      boost::bind (
        &ColourFinder::configCallback, this, _1, _2);
    srv_->setCallback (f);
    pub_ = advertise<sensor_msgs::Image>(*pnh_, "output", 1);
  }

  void ColourFinder::subscribe(){
    sub_ = pnh_->subscribe("input", 1, &ColourFinder::execute, this);
  }

  void ColourFinder::unsubscribe(){
    sub_.shutdown();
  }

  void ColourFinder::configCallback(
    Config &config, uint32_t level){
    boost::mutex::scoped_lock lock(mutex_);
    h_high_ = config.h_high;
    h_low_ = config.h_low;
    s_high_ = config.s_high;
    s_low_ = config.s_low;
    v_high_ = config.v_high;
    v_low_ = config.v_low;
    Blue_Barrier_=config.Blue_Barrier;
    b_h_high_ = config.b_h_high;
    b_h_low_ = config.b_h_low;
    b_s_high_ = config.b_s_high;
    b_s_low_ = config.b_s_low;
    b_v_high_ = config.b_v_high;
    b_v_low_ = config.b_v_low;
    Red_Barrier_=config.Red_Barrier;
    r_h_high_ = config.r_h_high;
    r_h_low_ = config.r_h_low;
    r_s_high_ = config.r_s_high;
    r_s_low_ = config.r_s_low;
    r_v_high_ = config.r_v_high;
    r_v_low_ = config.r_v_low;
  }

  void ColourFinder::execute(
    const sensor_msgs::Image::ConstPtr& image_msg){
    boost::mutex::scoped_lock lock(mutex_);

    //Convert input image to HSV colour space
    cv_bridge::CvImagePtr cv_ptr = cv_bridge::toCvCopy(
      image_msg, image_msg->encoding);
    cv::Mat image = cv_ptr->image;
    cv::Mat hsv_image;

    if (image_msg->encoding == sensor_msgs::image_encodings::BGR8) {
      cv::cvtColor(image, hsv_image, CV_BGR2HSV);
    }
    else if (image_msg->encoding == sensor_msgs::image_encodings::RGB8) {
      cv::cvtColor(image, hsv_image, CV_RGB2HSV);
    }
    else if (image_msg->encoding == sensor_msgs::image_encodings::BGRA8 ||
             image_msg->encoding == sensor_msgs::image_encodings::BGRA16) {
      cv::Mat tmp_image;
      cv::cvtColor(image, tmp_image, CV_BGRA2BGR);
      cv::cvtColor(tmp_image, hsv_image, CV_BGR2HSV);
    }
    else if (image_msg->encoding == sensor_msgs::image_encodings::RGBA8 ||
             image_msg->encoding == sensor_msgs::image_encodings::RGBA16) {
      cv::Mat tmp_image;
      cv::cvtColor(image, tmp_image, CV_RGBA2BGR);
      cv::cvtColor(tmp_image, hsv_image, CV_BGR2HSV);
    }
    else {
      NODELET_ERROR("unsupported format to HSV: %s", image_msg->encoding.c_str());
      return;
    }
    cv::Mat output = cv::Mat::zeros(hsv_image.rows, hsv_image.cols, CV_8UC1);
    //Generate Threshold Image

	//Nix: Checking values for yellow barrier tape
    cv::inRange(hsv_image, cv::Scalar(h_low_, s_low_, v_low_),
    cv::Scalar(h_high_, s_high_, v_high_), output);
	//Nix: HSV values for blueoutput barrier tape
    if (Blue_Barrier_ == true)
    {
      cv::Mat output2 = cv::Mat::zeros(hsv_image.rows, hsv_image.cols, CV_8UC1);
      b_h_high_= 186; // 129
      b_h_low_= 153;   // 83
      b_s_high_= 179; // 255
      b_s_low_= 103;  // 114
      b_v_high_= 214; // 255
      b_v_low_= 150;   // 79
      cv::inRange(hsv_image, cv::Scalar(b_h_low_, b_s_low_, b_v_low_),
      cv::Scalar(b_h_high_, b_s_high_, b_v_high_), output2);

      cv::Mat output3 = cv::Mat::zeros(hsv_image.rows, hsv_image.cols, CV_8UC1);
      cv::bitwise_or(output, output2, output3); //Nix: Basically the output accepts element from both input:)

      // cv::Mat output4 = cv::Mat::zeros(hsv_image.rows, hsv_image.cols, CV_8UC1);
      // r_h_high_= 0;
      // r_h_low_= 0;
      // r_s_high_= 0;
      // r_s_low_= 0;
      // r_v_high_= 0;
      // r_v_low_= 0;
      // cv::inRange(hsv_image, cv::Scalar(r_h_low_, r_s_low_, r_v_low_),
      // cv::Scalar(r_h_high_, r_s_high_, r_v_high_), output4);

      // cv::Mat output5 = cv::Mat::zeros(hsv_image.rows, hsv_image.cols, CV_8UC1);
      // cv::bitwise_or(output3 ,output4, output5); //Nix: Basically the output accepts element from both input:)

      pub_.publish(
        cv_bridge::CvImage(
          image_msg->header,
          sensor_msgs::image_encodings::MONO8,
          output3).toImageMsg());

    }
    else
    {
      pub_.publish(
        cv_bridge::CvImage(
          image_msg->header,
          sensor_msgs::image_encodings::MONO8,
          output).toImageMsg());
	   }

  }
}

#include <pluginlib/class_list_macros.h>
PLUGINLIB_EXPORT_CLASS (aricc_2d_vision::ColourFinder, nodelet::Nodelet);
