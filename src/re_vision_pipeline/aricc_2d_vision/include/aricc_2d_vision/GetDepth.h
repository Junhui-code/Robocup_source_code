#ifndef ARICC_2D_VISION_GET_DEPTH_H_
#define ARICC_2D_VISION_GET_DEPTH_H_

#include <aricc_topic_tools/connection_based_nodelet.h>
#include <sensor_msgs/PointCloud2.h>
#include <aricc_utils/geometry_utils.h>

namespace aricc_2d_vision{
  class GetDepth: public aricc_topic_tools::ConnectionBasedNodelet{
  public:

  protected:
    virtual void onInit();
    virtual void subscribe();
    virtual void unsubscribe();

  private:
    ros::Publisher pub_;
    ros::Subscriber sub_;
    std::vector<double> angle_list_;

    void execute( const sensor_msgs::PointCloud2::ConstPtr& msg);
  };
}

#endif
