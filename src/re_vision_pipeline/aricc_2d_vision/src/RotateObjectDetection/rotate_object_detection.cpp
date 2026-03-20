#include "aricc_2d_vision/rotate_object_detection.h"
#include "aricc_utils/geometry_utils.h"
#include "tf/transform_broadcaster.h"

namespace aricc_2d_vision
{

  void RotateObjectDetection::onInit()
  {
    ConnectionBasedNodelet::onInit();
    pnh_->param("center_tolerance", center_tolerance_, 0.03);
    pnh_->param("approximate_sync", approximate_sync_, false);
    pnh_->param("print_info", print_info_, false);
    pnh_->param("enable_depth", enable_depth, true);
    pnh_->param("static_depth", static_depth, 0.408);
    
    pub_dl_ = advertise<aricc_vision_msgs::ObjectArray>(*pnh_, "dl_output", 10); // original buffer value: 10
  }

  void RotateObjectDetection::subscribe()
  {
    sub_image_.subscribe(*pnh_, "input/image", 1);
    sub_image_info_.subscribe(*pnh_, "input/image_info", 1);
    sub_dl_.subscribe(*pnh_, "input/dl", 1);
    if (approximate_sync_)
    {
      async_ = boost::make_shared<message_filters::Synchronizer<ApproxSyncPolicy>> (100);
      async_->connectInput(sub_image_, sub_image_info_, sub_dl_);
      async_->registerCallback(boost::bind(&RotateObjectDetection::execute, this, _1, _2, _3));
    }
    else
    {
      sync_ = boost::make_shared<message_filters::Synchronizer<SyncPolicy>> (100);
      sync_->connectInput(sub_image_, sub_image_info_, sub_dl_);
      sync_->registerCallback(boost::bind(&RotateObjectDetection::execute, this, _1, _2, _3));
    }
  }

  void RotateObjectDetection::unsubscribe()
  {
    sub_image_.unsubscribe();
    sub_image_info_.unsubscribe();
    sub_dl_.unsubscribe();
  }

  void RotateObjectDetection::execute(
    const sensor_msgs::Image::ConstPtr &image_msg,
    const sensor_msgs::CameraInfo::ConstPtr &camera_info_msg,
    const aricc_vision_msgs::RotateObjectArray::ConstPtr &rotate_obj_detect
  ){
    boost::mutex::scoped_lock lock(mutex_);

    // change enable_depth at rotate_dl.launch to use static depth
    if (enable_depth==false){
      dynamic_depth_ = static_depth;
    } else {
      pnh_->getParam("/Dynamic_Depth_Param", dynamic_depth_); // plane height
    }
    
    image_geometry::PinholeCameraModel model_;
    model_.fromCameraInfo(camera_info_msg);

    cv::Point3d ray;
    cv::Mat drawing = cv_bridge::toCvCopy(
      image_msg, sensor_msgs::image_encodings::BGR8)->image;
    aricc_vision_msgs::RotateObjectArray detected_obj;
    detected_obj.items.clear();

    // Iterate through values recieved from yolov5 and do processing
    for (size_t i = 0; i < rotate_obj_detect->items.size(); i++)
    {
    //**** Convert pixel to 3d coordinate
    aricc_vision_msgs::RotateObject projected_dl;
    ray = model_.projectPixelTo3dRay(
      cv::Point2d(rotate_obj_detect->items.at(i).center.x, rotate_obj_detect->items.at(i).center.y));
    // Coordinates affected due to depth
    double alpha = dynamic_depth_/ray.z;
    projected_dl.name = rotate_obj_detect->items.at(i).name;
    projected_dl.center.x = -ray.y*alpha;
    projected_dl.center.y = -ray.x*alpha;
    projected_dl.center.z = ray.z*alpha;
    //****
    detected_obj.items.push_back(projected_dl);
      // pub_dl_image_.publish(cv_bridge::CvImage(
      //                          rotate_obj_detect->header,
      //                          sensor_msgs::image_encodings::BGR8,
      //                          drawing).toImageMsg());
    }
    aricc_vision_msgs::ObjectArray msg_detect_objects;
    msg_detect_objects.objects.clear();

    if (detected_obj.items.size() != 0) {
      for (int i = 0; i < detected_obj.items.size(); ++i){
            aricc_vision_msgs::Object msg_object;
		        // msg_object.position.x = detected_obj.items.at(i).center.x + 0.05;
		        msg_object.position.x = detected_obj.items.at(i).center.x + 0.03;
        	  msg_object.position.y = detected_obj.items.at(i).center.y;
        	  msg_object.position.z = dynamic_depth_;
        	  msg_object.orientation.x = 0.0; // roll
        		msg_object.orientation.y = 0.0; // pitch
        		msg_object.orientation.z = -rotate_obj_detect->items.at(i).imaginary;// yaw
            msg_object.name = detected_obj.items.at(i).name;
            if (msg_object.name == "Distance_Tube" || msg_object.name == "Bearing")
        			msg_object.orientation.z = 0.0;
        		msg_detect_objects.objects.push_back(msg_object);
      }
    }
    msg_detect_objects.header = msg_detect_objects.header;
    msg_detect_objects.header.stamp = ros::Time::now();
    pub_dl_.publish(msg_detect_objects);
  }
}

#include <pluginlib/class_list_macros.h>
PLUGINLIB_EXPORT_CLASS (aricc_2d_vision::RotateObjectDetection, nodelet::Nodelet);
