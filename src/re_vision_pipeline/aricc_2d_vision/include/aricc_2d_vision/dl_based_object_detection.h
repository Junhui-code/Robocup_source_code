#ifndef ARICC_2D_VISION_DL_BASED_OBJECT_DETECTION_H_
#define ARICC_2D_VISION_DL_BASED_OBJECT_DETECTION_H_

#include <aricc_vision_msgs/RotatedRectArray.h>
#include <aricc_vision_msgs/RotatedRect.h>
#include <aricc_vision_msgs/DlObjectArray.h>
#include <aricc_vision_msgs/DlObject.h>
#include <aricc_vision_msgs/ObjectArray.h>
#include <aricc_vision_msgs/Object.h>
#include <sensor_msgs/Image.h>
#include <sensor_msgs/image_encodings.h>
#include <sensor_msgs/CameraInfo.h>
#include <image_geometry/pinhole_camera_model.h>
#include <aricc_2d_vision/DlBasedObjectDetectionConfig.h>
#include <aricc_topic_tools/connection_based_nodelet.h>
#include <dynamic_reconfigure/server.h>
#include <message_filters/subscriber.h>
#include <message_filters/synchronizer.h>
#include <message_filters/sync_policies/exact_time.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <opencv2/highgui/highgui.hpp>
#include <opencv2/imgproc/imgproc.hpp>
#include <opencv2/opencv.hpp>
#include <cv_bridge/cv_bridge.h>

namespace aricc_2d_vision
{
  class DlBasedObjectDetection: public aricc_topic_tools::ConnectionBasedNodelet
  {
    public:
      typedef aricc_2d_vision::DlBasedObjectDetectionConfig Config;
      typedef message_filters::sync_policies::ExactTime<
      sensor_msgs::Image,
      sensor_msgs::CameraInfo,
      aricc_vision_msgs::RotatedRectArray,
      aricc_vision_msgs::DlObjectArray> SyncPolicy;
      typedef message_filters::sync_policies::ApproximateTime<
      sensor_msgs::Image,
      sensor_msgs::CameraInfo,
      aricc_vision_msgs::RotatedRectArray,
      aricc_vision_msgs::DlObjectArray> ApproxSyncPolicy;
      int found = 0;
      std::string temp_name = "error";
      double table_height_ = 0.0;
      double dynamic_depth_ = 0.0;

    protected:
      virtual void onInit();
      virtual void subscribe();
      virtual void unsubscribe();

    private:
      boost::mutex mutex_;
      message_filters::Subscriber<sensor_msgs::Image> sub_image_;
      message_filters::Subscriber<sensor_msgs::CameraInfo> sub_image_info_;
      message_filters::Subscriber<aricc_vision_msgs::RotatedRectArray> sub_rects_;
      message_filters::Subscriber<aricc_vision_msgs::DlObjectArray> sub_dl_;
      boost::shared_ptr<message_filters::Synchronizer<SyncPolicy>> sync_;
      boost::shared_ptr<message_filters::Synchronizer<ApproxSyncPolicy>> async_;
    	boost::shared_ptr<dynamic_reconfigure::Server<Config>> srv_;
      ros::Publisher pub_dl_;
      ros::Publisher pub_debug_image_;
      ros::Publisher pub_dl_image_;

      double width_tolerance_;
      double height_tolerance_;
      std::string list_title_;
      double center_tolerance_;
      bool debug_;
      bool print_info_;
      bool approximate_sync_;
      image_geometry::PinholeCameraModel model_;

      void configCallback(Config &config, uint32_t level);
	    std::string detect(aricc_vision_msgs::RotatedRect rect,aricc_vision_msgs::DlObject object);
      void execute(
        const sensor_msgs::Image::ConstPtr &image_msg,
        const sensor_msgs::CameraInfo::ConstPtr &camera_info_msg,
        const aricc_vision_msgs::RotatedRectArray::ConstPtr &msg,
        const aricc_vision_msgs::DlObjectArray::ConstPtr &objdetect);
      void pubDebug(cv::Mat &src,
        aricc_vision_msgs::ObjectArray msg_objects,
        aricc_vision_msgs::RotatedRectArray msg_rects);
  };
}

#endif
