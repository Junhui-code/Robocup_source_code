#include <re_segmentation_utils/segmentation_utils.h>

Segmentation::Segmentation() : use_omp_(false)
{
  normal_estimation_omp_.setSearchMethod(boost::make_shared<pcl::search::KdTree<pcl::PointXYZRGB>>());
  normal_estimation_.setSearchMethod(boost::make_shared<pcl::search::KdTree<pcl::PointXYZRGB>>());
};

Segmentation::~Segmentation() {};

void Segmentation::setVoxelGridParams(double leaf_size, const std::string &field_name)
{
  voxel_grid_.setLeafSize(leaf_size, leaf_size, leaf_size);
  voxel_grid_.setFilterFieldName(field_name);
}

void Segmentation::setPassthroughParams(bool enable_passthrough_filter, const std::string &field_name)
{
  enable_passthrough_filter_ = enable_passthrough_filter;
  pass_through_.setFilterFieldName(field_name);
}

void Segmentation::setNormalParams(double radius_search, bool use_omp)
{
  use_omp_ = use_omp;
  if (use_omp_)
    normal_estimation_omp_.setRadiusSearch(radius_search);
  else
    normal_estimation_.setRadiusSearch(radius_search);
}

void Segmentation::setSACParams(int max_iterations, double distance_threshold, bool optimize_coefficients)
{
  sac_.setMaxIterations(max_iterations);
  sac_.setDistanceThreshold(distance_threshold);
  sac_.setOptimizeCoefficients(optimize_coefficients);
}

pcl::PointCloud<pcl::PointXYZRGB>::Ptr Segmentation::segmentPlane(const pcl::PointCloud<pcl::PointXYZRGB>::ConstPtr &cloud,
                                                                  pcl::PointCloud<pcl::PointXYZRGB>::Ptr &plane,
                                                                  double &plane_height)
{
  pcl::PointCloud<pcl::PointXYZRGB>::Ptr filtered(new pcl::PointCloud<pcl::PointXYZRGB>);
  pcl::PointCloud<pcl::Normal>::Ptr normals(new pcl::PointCloud<pcl::Normal>);

  voxel_grid_.setInputCloud(cloud);
  voxel_grid_.filter(*filtered); // voxel grid downsampling

  if (enable_passthrough_filter_)
  {
    std::cout << "enable_passthrough_filter_" << std::endl;
    pass_through_.setInputCloud(filtered);
    pass_through_.filter(*filtered);
  }

  if (use_omp_)
  {
    std::cout << "use normal estimation omp" << std::endl;
    normal_estimation_omp_.setInputCloud(filtered);
    normal_estimation_omp_.compute(*normals);
  }
  else
  {
    std::cout << "use normal estimation" << std::endl;
    normal_estimation_.setInputCloud(filtered);
    normal_estimation_.compute(*normals); // surface normal estimation
  }

  pcl::PointIndices::Ptr inliers(new pcl::PointIndices);
  pcl::ModelCoefficients::Ptr coefficients(new pcl::ModelCoefficients);

  sac_.setModelType(pcl::SACMODEL_NORMAL_PARALLEL_PLANE);
  sac_.setMethodType(pcl::SAC_RANSAC);

  sac_.setInputCloud(filtered);
  sac_.setInputNormals(normals);
  sac_.segment(*inliers, *coefficients); // ransac algorithm to remove outliers

  if (inliers->indices.size() == 0)
  {
    std::cout << "Could not estimate a planar model for the given dataset.\n" << std::endl;
    return filtered;
  }

  project_inliers_.setModelType(pcl::SACMODEL_NORMAL_PARALLEL_PLANE);
  project_inliers_.setInputCloud(filtered);
  project_inliers_.setModelCoefficients(coefficients);
  project_inliers_.setIndices(inliers);
  project_inliers_.setCopyAllData(false);
  project_inliers_.filter(*plane);

  pcl::PointCloud<pcl::PointXYZRGB>::Ptr hull(new pcl::PointCloud<pcl::PointXYZRGB>);

  convex_hull_.setInputCloud(plane);
  convex_hull_.reconstruct(*hull); // construct convex hull

  double z = 0.0;
  for (int i = 0; i < hull->points.size(); ++i)
    z += hull->points[i].z;
  if (hull->points.size() > 0)
    z /= hull->points.size();

  plane_height = z;

  return filtered;
}
