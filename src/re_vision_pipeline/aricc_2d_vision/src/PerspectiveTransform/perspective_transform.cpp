//Last edited: 23/07/2019 By: Nix

#include "aricc_2d_vision/perspective_transform.h"
#include <opencv2/opencv.hpp>
#include <cv_bridge/cv_bridge.h>
#include "aricc_2d_vision/image_utils.h"

namespace aricc_2d_vision
{
  void PerspectiveTransform::onInit() //Nic
  {
	//How to edit below

    /*ConnectionBasedNodelet::onInit();
    pnh_->param("approximate_sync", approximate_sync_, false);
    pub_image_ = advertise<sensor_msgs::Image>(
      *pnh_, "output", 1);
    pub_mask_ = advertise<sensor_msgs::Image>(
      *pnh_, "output/mask", 1); */ //Dont think we need, Nic

	//Edited version below
    ConnectionBasedNodelet::onInit();
    srv_ = boost::make_shared <dynamic_reconfigure::Server<Config> > (*pnh_);
    dynamic_reconfigure::Server<Config>::CallbackType f =
      boost::bind (
        &PerspectiveTransform::configCallback, this, _1, _2);
    srv_->setCallback (f);
    pub_ = advertise<sensor_msgs::Image>(*pnh_, "output", 1);
  }

  void PerspectiveTransform::subscribe() //Nic
  {
	//How to edit below
    /*sub_image_.subscribe(*pnh_, "input", 1);
    sub_mask_.subscribe(*pnh_, "input/mask", 1);
    if (approximate_sync_) {
      async_ = boost::make_shared<message_filters::Synchronizer<ApproximateSyncPolicy> >(100);
      async_->connectInput(sub_image_, sub_mask_);
      async_->registerCallback(boost::bind(&ApplyMaskImage::apply, this, _1, _2));
    }
    else {
      sync_ = boost::make_shared<message_filters::Synchronizer<SyncPolicy> >(100);
      sync_->connectInput(sub_image_, sub_mask_);
      sync_->registerCallback(boost::bind(&ApplyMaskImage::apply, this, _1, _2));
    }*/

	sub_ = pnh_->subscribe("input", 1, &PerspectiveTransform::execute, this);
  }

  void PerspectiveTransform::unsubscribe()
  {
    /*sub_image_.unsubscribe();
    sub_mask_.unsubscribe(); */

    sub_.shutdown(); //Nic, correct?
  }

  void PerspectiveTransform::configCallback(Config &config, uint32_t level){

    boost::mutex::scoped_lock lock(mutex_);
    x1_ = config.x1;
    y1_ = config.y1;
    x2_ = config.x2;
    y2_ = config.y2;
    x3_ = config.x3;
    y3_ = config.y3;
    x4_ = config.x4;
    y4_ = config.y4;
  }

  //void PerspectiveTransform::apply( //Nic, whats the difference between apply and execute.
  void PerspectiveTransform::execute( const sensor_msgs::Image::ConstPtr& image_msg /*,const sensor_msgs::Image::ConstPtr& mask_msg */) //Nic, Do we need mask_msg?
  {
    cv::Mat image = cv_bridge::toCvShare(image_msg,
                                         image_msg->encoding)->image; //ROS message type is RGB8, CVBrigde type is CV_8UC3
  /*  cv::Mat mask = cv_bridge::toCvShare(mask_msg,
                                        mask_msg->encoding)->image;
    if (image.cols != mask.cols || image.rows != mask.rows) {
      NODELET_ERROR("size of image and mask is different");
      NODELET_ERROR("image: %dx%dx", image.cols, image.rows);
      NODELET_ERROR("mask: %dx%dx", mask.cols, mask.rows);
      return;
    } */
//-------------------------------------------------------------------------------------------------------
    /*OpenCV coordinate ---->x
                        |
                        |
                        v y
    */
	//Declare variables
	cv::Point2f inputQuad[4];
	cv::Point2f outputQuad[4];
	cv::Mat matrix;
	cv::Mat output = cv::Mat::zeros (image.rows, image.cols, CV_8UC3);

    // 4 Arbitary points on input image and 4 corners of output
	inputQuad[0] = cv::Point2f( x1_, y1_);
	inputQuad[1] = cv::Point2f( x2_, y2_);
	inputQuad[2] = cv::Point2f( x3_, y3_);
	inputQuad[3] = cv::Point2f( x4_, y4_);

	/*for (int i=0; i<3; i++)
	{
	cv:cricle (image, inputQuad[i], 5, (0, 0, 255), -1);
	}*/

	outputQuad[0] = cv::Point2f( 0, 0);
	outputQuad[1] = cv::Point2f( 640, 0);
	outputQuad[2] = cv::Point2f( 640, 480);
	outputQuad[3] = cv::Point2f( 0, 480);

	//get transformation matrix
	matrix = cv::getPerspectiveTransform (inputQuad, outputQuad);
	//warp input image to output image
	cv::warpPerspective (image, output, matrix, output.size());
//---------------------------------------------------------------------------------------------------------
    /*cv::Rect region = boundingRectOfMaskImage(mask);
    cv::Mat clipped_mask = mask(region);
    pub_mask_.publish(cv_bridge::CvImage(
                        mask_msg->header,
                        mask_msg->encoding,
                        clipped_mask).toImageMsg());

    cv::Mat clipped_image = image(region);
    cv::Mat masked_image;
    clipped_image.copyTo(masked_image, clipped_mask);
    pub_image_.publish(cv_bridge::CvImage(
                         image_msg->header,
                         image_msg->encoding,
                         masked_image).toImageMsg()); */

    pub_.publish(cv_bridge::CvImage(			//Nic
                               image_msg->header,
                               image_msg->encoding,
                               output).toImageMsg());
  }
}

#include <pluginlib/class_list_macros.h>
PLUGINLIB_EXPORT_CLASS (aricc_2d_vision::PerspectiveTransform, nodelet::Nodelet); //Nic
