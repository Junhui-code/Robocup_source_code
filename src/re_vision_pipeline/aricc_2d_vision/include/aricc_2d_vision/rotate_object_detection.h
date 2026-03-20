#ifndef RE_ROTATE_OBJECT_DETECTION_H_
#define RE_ROTATE_OBJECT_DETECTION_H_

#include <aricc_vision_msgs/RotateObjectArray.h>
#include <aricc_vision_msgs/RotateObject.h>
#include <aricc_vision_msgs/ObjectArray.h>
#include <aricc_vision_msgs/Object.h>
#include <sensor_msgs/Image.h>
#include <sensor_msgs/image_encodings.h>
#include <sensor_msgs/CameraInfo.h>
#include <image_geometry/pinhole_camera_model.h>
#include <message_filters/subscriber.h>
#include <message_filters/synchronizer.h>
#include <aricc_topic_tools/connection_based_nodelet.h>
#include <message_filters/sync_policies/exact_time.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <opencv2/highgui/highgui.hpp>
#include <opencv2/imgproc/imgproc.hpp>
#include <opencv2/opencv.hpp>
#include <cv_bridge/cv_bridge.h>

namespace aricc_2d_vision
{
  class RotateObjectDetection: public aricc_topic_tools::ConnectionBasedNodelet
  {
    public:
      typedef message_filters::sync_policies::ExactTime<
      sensor_msgs::Image,
      sensor_msgs::CameraInfo,
      aricc_vision_msgs::RotateObjectArray> SyncPolicy;
      typedef message_filters::sync_policies::ApproximateTime<
      sensor_msgs::Image,
      sensor_msgs::CameraInfo,
      aricc_vision_msgs::RotateObjectArray> ApproxSyncPolicy;
      double dynamic_depth_ = 0.0;
       bool enable_depth;
     double static_depth;

    protected:
      virtual void onInit();
      virtual void subscribe();
      virtual void unsubscribe();

    private:
     boost::mutex mutex_;
     message_filters::Subscriber<sensor_msgs::Image> sub_image_;
     message_filters::Subscriber<sensor_msgs::CameraInfo> sub_image_info_;
     message_filters::Subscriber<aricc_vision_msgs::RotateObjectArray> sub_dl_;
     boost::shared_ptr<message_filters::Synchronizer<SyncPolicy>> sync_;
     boost::shared_ptr<message_filters::Synchronizer<ApproxSyncPolicy>> async_;
     ros::Publisher pub_dl_;
     ros::Publisher pub_dl_image_;

     double width_tolerance_;
     double height_tolerance_;
     std::string list_title_;
     double center_tolerance_;
     bool debug_;
     bool print_info_;
     bool approximate_sync_;
     image_geometry::PinholeCameraModel model_;
     void execute(
        const sensor_msgs::Image::ConstPtr &image_msg,
        const sensor_msgs::CameraInfo::ConstPtr &camera_info_msg,
        const aricc_vision_msgs::RotateObjectArray::ConstPtr &objdetect);
  };
}

#endif
