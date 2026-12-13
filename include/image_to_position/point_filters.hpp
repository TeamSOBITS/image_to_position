#pragma once

#include <algorithm>

#include <pcl/common/point_tests.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

namespace image_to_position
{

// A camera-frame point that can be used: finite and in front of the camera
inline bool isValidOpticalPoint(const pcl::PointXYZ & pt)
{
  return pcl::isFinite(pt) && pt.z > 0.0f;
}

// Keep only the points for which keep(pt) is true; the cloud becomes unorganized
template<typename Pred>
void filterCloud(pcl::PointCloud<pcl::PointXYZ> & cloud, Pred keep)
{
  auto & pts = cloud.points;
  pts.erase(std::remove_if(pts.begin(), pts.end(), [&](const pcl::PointXYZ & p) {return !keep(p);}),
    pts.end());
  cloud.width = static_cast<uint32_t>(pts.size());
  cloud.height = 1;
}

}  // namespace image_to_position
