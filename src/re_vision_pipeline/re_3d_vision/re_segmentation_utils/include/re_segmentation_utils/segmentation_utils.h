#ifndef SEGMENTATION_UTILS_H
#define SEGMENTATION_UTILS_H

#include <pcl/ModelCoefficients.h>
#include <pcl/features/normal_3d.h>
#include <pcl/features/normal_3d_omp.h>
#include <pcl/filters/passthrough.h>
#include <pcl/filters/project_inliers.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/kdtree/kdtree.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/sample_consensus/method_types.h>
#include <pcl/sample_consensus/model_types.h>
#include <pcl/segmentation/sac_segmentation.h>
#include <pcl/surface/convex_hull.h>

class Segmentation
{
  private:
   bool enable_passthrough_filter_;
   bool use_omp_;

   pcl::VoxelGrid<pcl::PointXYZRGB> voxel_grid_;
   pcl::PassThrough<pcl::PointXYZRGB> pass_through_;

   pcl::NormalEstimationOMP<pcl::PointXYZRGB, pcl::Normal> normal_estimation_omp_;
   pcl::NormalEstimation<pcl::PointXYZRGB, pcl::Normal> normal_estimation_;

   pcl::SACSegmentationFromNormals<pcl::PointXYZRGB, pcl::Normal> sac_;
   pcl::ProjectInliers<pcl::PointXYZRGB> project_inliers_;
   pcl::ConvexHull<pcl::PointXYZRGB> convex_hull_;

  public:
   Segmentation();
   virtual ~Segmentation();

   void setVoxelGridParams(double leaf_size, const std::string &field_name);

   void setPassthroughParams(bool enable_passthrough_filter, const std::string &field_name);

   void setNormalParams(double radius_search, bool use_omp = false);

   void setSACParams(int max_iterations, double distance_threshold, bool optimize_coefficients);

   pcl::PointCloud<pcl::PointXYZRGB>::Ptr segmentPlane(const pcl::PointCloud<pcl::PointXYZRGB>::ConstPtr &cloud,
                                                       pcl::PointCloud<pcl::PointXYZRGB>::Ptr &plane,
                                                       double &plane_height);
};
#endif
