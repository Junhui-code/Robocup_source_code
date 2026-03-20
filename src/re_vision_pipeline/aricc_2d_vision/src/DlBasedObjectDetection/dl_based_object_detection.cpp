#include "aricc_2d_vision/dl_based_object_detection.h"
#include "aricc_utils/geometry_utils.h"
#include "tf/transform_broadcaster.h"

namespace aricc_2d_vision
{
  void DlBasedObjectDetection::onInit()
  {
    ConnectionBasedNodelet::onInit();
    pnh_->param("center_tolerance", center_tolerance_, 0.03);
    pnh_->param("approximate_sync", approximate_sync_, false);
    pnh_->param("debug", debug_, false);
    pnh_->param("print_info", print_info_, false);

    srv_ = boost::make_shared<dynamic_reconfigure::Server<Config>>(*pnh_);
    dynamic_reconfigure::Server<Config>::CallbackType f;
    f = boost::bind (&DlBasedObjectDetection::configCallback, this, _1, _2);
    srv_->setCallback(f);

    pub_dl_ = advertise<aricc_vision_msgs::ObjectArray>(*pnh_, "dl_output", 10); // original buffer value: 10
    pub_dl_image_ = advertise<sensor_msgs::Image>(*pnh_, "dl_detect", 1);

    if (debug_)
    {
      pub_debug_image_ = advertise<sensor_msgs::Image>(*pnh_, "dl_debug", 1);
    }
  }

  void DlBasedObjectDetection::subscribe()
  {
    sub_image_.subscribe(*pnh_, "input/image", 1);
    sub_image_info_.subscribe(*pnh_, "input/image_info", 1);
    sub_rects_.subscribe(*pnh_, "input/rects", 1);
    sub_dl_.subscribe(*pnh_, "input/dl", 1);
    if (approximate_sync_)
    {
      async_ = boost::make_shared<message_filters::Synchronizer<ApproxSyncPolicy>> (100);
      async_->connectInput(sub_image_, sub_image_info_, sub_rects_, sub_dl_);
      async_->registerCallback(boost::bind(&DlBasedObjectDetection::execute, this, _1, _2, _3, _4));
    }
    else
    {
      sync_ = boost::make_shared<message_filters::Synchronizer<SyncPolicy>> (100);
      sync_->connectInput(sub_image_, sub_image_info_, sub_rects_, sub_dl_);
      sync_->registerCallback(boost::bind(&DlBasedObjectDetection::execute, this, _1, _2, _3, _4));
    }
  }

  void DlBasedObjectDetection::unsubscribe()
  {
    sub_image_.unsubscribe();
    sub_image_info_.unsubscribe();
    sub_rects_.unsubscribe();
    sub_dl_.unsubscribe();
  }

  void DlBasedObjectDetection::configCallback(Config &config, uint32_t level)
  {
    boost::mutex::scoped_lock lock(mutex_);
    center_tolerance_ = config.center_tolerance;
    debug_ = config.debug;
    print_info_ = config.print_info;
  }

  std::string DlBasedObjectDetection::detect(
    aricc_vision_msgs::RotatedRect rect,
    aricc_vision_msgs::DlObject object)
  {
    double width = rect.width;
    double height = rect.height;
    double angle = aricc_utils::rad2Deg(rect.angle);
    geometry_msgs::Point center = rect.center;
    double center_x;
    double center_y;
    std::string object_name;
    object_name = object.name;
    center_x = object.center.x;
    center_y = object.center.y;
    double diff_center_x = fabs(center.x - center_x);
    double diff_center_y = fabs(center.y - center_y);

    if (print_info_)
    {
      NODELET_INFO("----------");
      NODELET_INFO("Contour Object: [%.3lf, %.3lf], [Center: %.3lf, %.3lf, Angle: %.3lf]",
        width, height, center.x, center.y, angle);
      NODELET_INFO("DL detected: %s:[%.3lf, %.3lf]",
        object_name.c_str(), center_x, center_y);
      NODELET_INFO("Center diff: [%.3lf, %.3lf]",
        diff_center_x, diff_center_y);
      NODELET_INFO("----------");
     }

    if (diff_center_x <= center_tolerance_ && diff_center_y <= center_tolerance_)
    {
      //ROS_INFO("Center matched: %s", object_name.c_str());
      return object_name;
    }

    return "Unknown";
  }

  void DlBasedObjectDetection::execute(
    const sensor_msgs::Image::ConstPtr &image_msg,
    const sensor_msgs::CameraInfo::ConstPtr &camera_info_msg,
    const aricc_vision_msgs::RotatedRectArray::ConstPtr &msg,
    const aricc_vision_msgs::DlObjectArray::ConstPtr &objdetect)
  {
    boost::mutex::scoped_lock lock(mutex_);

    pnh_->getParam("/re_perceive_depth_server/depth_object_detect_z", dynamic_depth_);

    image_geometry::PinholeCameraModel model_;
    model_.fromCameraInfo(camera_info_msg);

    cv::Point3d ray;
    cv::Mat drawing = cv_bridge::toCvCopy(
      image_msg, sensor_msgs::image_encodings::BGR8)->image;
    aricc_vision_msgs::DlObjectArray detected_obj;
    detected_obj.items.clear();
    cv::Scalar blue = cv::Scalar(255, 0, 0);

    for (size_t i = 0; i < objdetect->items.size(); ++i)
    {
      // Project center
      cv::Point2d p_2d;
      p_2d.x = objdetect->items.at(i).center.x;
      p_2d.y = objdetect->items.at(i).center.y;
      cv::Scalar color = blue;
      cv::putText(drawing, objdetect->items.at(i).name,
        p_2d, 1, 1, color, 1, 8);
      cv::circle(drawing, p_2d, 3, color, -1, 8, 0);

      //**** Convert pixel to 3d coordinate
      aricc_vision_msgs::DlObject projected_dl;
      ray = model_.projectPixelTo3dRay(
        cv::Point2d(objdetect->items.at(i).center.x, objdetect->items.at(i).center.y));
      // Coordinates affected due to depth
      double alpha = dynamic_depth_/ray.z;
      projected_dl.name = objdetect->items.at(i).name;
      projected_dl.center.x = -ray.y*alpha;
      projected_dl.center.y = -ray.x*alpha;
      projected_dl.center.z = ray.z*alpha;
      //****

      //ROS_INFO("Center_X: %lf, Center_Y: %lf ", projected_dl.center.x, projected_dl.center.y);
      detected_obj.items.push_back(projected_dl);
      pub_dl_image_.publish(cv_bridge::CvImage(
                               objdetect->header,
                               sensor_msgs::image_encodings::BGR8,
                               drawing).toImageMsg());
    }

    aricc_vision_msgs::RotatedRectArray rects_msg;
    rects_msg = *msg;

    aricc_vision_msgs::ObjectArray msg_detect_objects;
    msg_detect_objects.objects.clear();
    //ROS_INFO("Dl_object: %lu, Contour_object: %lu", detected_obj.items.size(), rects_msg.rects.size());
    std::vector<aricc_vision_msgs::RotatedRect>::iterator it;

    // Orientation
    if (detected_obj.items.size() != 0)
    {
      std::string name = "Unknown";
	    for (int i = 0; i < detected_obj.items.size(); ++i)
      {
        // Goes through the detected object
        found = 0 ;
        //ROS_INFO("Next object");
        if (rects_msg.rects.size() != 0)
        {
		      for (it = rects_msg.rects.begin(); it != rects_msg.rects.end(); ++it)
          {
            if (it->width >= 0.02 && it->height >= 0.02)
            {
              // Check if the center of the object and contour match
              name = detect(*it, detected_obj.items.at(i));
              if (name == "Unknown")
                continue;
            }
            else
              continue;

			      // ROS_INFO("Object dectected with contour");
			      aricc_vision_msgs::Object msg_object;
		        msg_object.position.x = detected_obj.items.at(i).center.x;
        	  msg_object.position.y = detected_obj.items.at(i).center.y;
        	  msg_object.position.z = dynamic_depth_;
        	  msg_object.orientation.x = 0.0;
        		msg_object.orientation.y = 0.0;
        		msg_object.orientation.z = it->angle;
        		msg_object.name = detected_obj.items.at(i).name;
        		if (msg_object.name == "M20" || msg_object.name == "M30")
            {
        			msg_object.orientation.z = 0.0;
        		}
        		found = 1;

        		msg_detect_objects.objects.push_back(msg_object);
         		break;
		      }

		      if (found == 0)
          {
            // 0 orientation
        		// ROS_INFO("Object detected without correct contour");
        		aricc_vision_msgs::Object msg_object;
        		msg_object.position.x = detected_obj.items.at(i).center.x;
        		msg_object.position.y = detected_obj.items.at(i).center.y;
        		msg_object.position.z = dynamic_depth_;
        		msg_object.orientation.x = 0.0;
        		msg_object.orientation.y = 0.0;
        		msg_object.orientation.z = 0.0;
        		msg_object.name = detected_obj.items.at(i).name;
            temp_name = msg_object.name;
            //ROS_INFO("No suitable contour, %s", temp_name.c_str());
        		if (msg_object.name == "M20" || msg_object.name == "M30")
            {
        		  msg_object.orientation.z = 0.0;
        		}
			      msg_detect_objects.objects.push_back(msg_object);
          }
        }
	      else
        {
          // Never detect any contour
			    // ROS_INFO("No contour");
			    aricc_vision_msgs::Object msg_object;
		      msg_object.position.x = detected_obj.items.at(i).center.x;
			    msg_object.position.y = detected_obj.items.at(i).center.y;
			    msg_object.position.z = dynamic_depth_;
			    msg_object.orientation.x = 0.0;
			    msg_object.orientation.y = 0.0;
			    msg_object.orientation.z = 0.0;
			    msg_object.name = detected_obj.items.at(i).name;
          temp_name = msg_object.name;
          //ROS_INFO("Zero contour, %s", temp_name.c_str());
			    if (msg_object.name == "M20" || msg_object.name == "M30")
          {
			      msg_object.orientation.z = 0.0;
			    }
			    msg_detect_objects.objects.push_back(msg_object);
		    }
      }
    }
    else
      rects_msg.rects.clear();

    msg_detect_objects.header = rects_msg.header;
    msg_detect_objects.header.stamp = ros::Time::now();
    pub_dl_.publish(msg_detect_objects);

    static tf::TransformBroadcaster br;
    tf::Transform transform;
    for (size_t j = 0; j < msg_detect_objects.objects.size(); ++j)
    {
      transform.setOrigin(tf::Vector3(dynamic_depth_, msg_detect_objects.objects.at(j).position.y,
                                        msg_detect_objects.objects.at(j).position.x));
      tf::Quaternion q;
      q.setRPY(0, 0, msg_detect_objects.objects.at(j).orientation.z);
      transform.setRotation(q);
      br.sendTransform(tf::StampedTransform(transform, ros::Time::now(),
                                              "Front_D435_color_frame", msg_detect_objects.objects.at(j).name));
    }

    if (debug_)
    {
      model_.fromCameraInfo(camera_info_msg);
      cv::Mat drawing = cv_bridge::toCvCopy(
        image_msg, sensor_msgs::image_encodings::BGR8)->image;
      pubDebug(drawing, msg_detect_objects, rects_msg);
    }
  }

  void DlBasedObjectDetection::pubDebug(cv::Mat &src,
    aricc_vision_msgs::ObjectArray msg_objects,
    aricc_vision_msgs::RotatedRectArray msg_rects)
    {
      cv::Scalar green = cv::Scalar(0, 255, 0);
      for (size_t i = 0; i < msg_objects.objects.size(); ++i)
      {
        cv::Point3d p_3d;
        cv::Point2d p_2d;
        cv::Scalar color = green;
        p_3d.x = -msg_objects.objects.at(i).position.y;
        p_3d.y = -msg_objects.objects.at(i).position.x;
        p_3d.z = msg_objects.objects.at(i).position.z;
        // Some bugs
        p_2d = model_.project3dToPixel(p_3d);
        cv::putText(src, msg_objects.objects.at(i).name,
          p_2d, 1, 1, color, 1, 8);
        cv::circle(src, p_2d, 3, color, -1, 8, 0);
        cv::Point2d vertices[4];
        if (msg_rects.rects.size() == i)
          break;
        for (size_t j = 0; j < 4; ++j)
        {
          p_3d.y = -msg_rects.rects.at(i).points.at(j).x;
          p_3d.x = -msg_rects.rects.at(i).points.at(j).y;
          p_3d.z = msg_rects.rects.at(i).points.at(j).z;
          vertices[j] =  model_.project3dToPixel(p_3d);
        }
        for (size_t j = 0; j < 4; ++j)
          cv::line(src, vertices[j], vertices[(j+1)%4], color);
      }

      pub_debug_image_.publish(cv_bridge::CvImage(
                               msg_rects.header,
                               sensor_msgs::image_encodings::BGR8,
                               src).toImageMsg());
  }
}

#include <pluginlib/class_list_macros.h>
PLUGINLIB_EXPORT_CLASS (aricc_2d_vision::DlBasedObjectDetection, nodelet::Nodelet);
