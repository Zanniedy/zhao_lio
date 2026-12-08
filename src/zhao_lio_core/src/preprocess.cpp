#include "zhao_lio/preprocess.h"

#include <algorithm>

namespace zhao_lio {

void preprocess(const ScanFrame& in, const Params& p, std::vector<LidarPoint>& out) {
  out.clear();
  out.reserve(in.points.size());
  const double min2 = p.blind_min * p.blind_min;
  const double max2 = p.blind_max * p.blind_max;
  const int step = std::max(1, p.point_filter_num);
  const Eigen::Matrix3d R_bl = p.self_filter_box_en ? p.effective_R_LI() : Eigen::Matrix3d::Identity();
  const Eigen::Vector3d t_bl = p.self_filter_box_en ? p.effective_t_LI() : Eigen::Vector3d::Zero();
  for (size_t i = 0; i < in.points.size(); i += step) {
    const LidarPoint& pt = in.points[i];
    if (!pt.xyz.allFinite()) continue;
    const double r2 = pt.xyz.squaredNorm();
    if (r2 < min2 || r2 > max2) continue;
    if (p.self_filter_box_en) {
      const Eigen::Vector3d pb = R_bl * pt.xyz.cast<double>() + t_bl;
      if (pb.x() >= p.self_filter_min.x() && pb.x() <= p.self_filter_max.x() &&
          pb.y() >= p.self_filter_min.y() && pb.y() <= p.self_filter_max.y() &&
          pb.z() >= p.self_filter_min.z() && pb.z() <= p.self_filter_max.z()) {
        continue;
      }
    }
    out.push_back(pt);
  }
}

void sort_by_time(std::vector<LidarPoint>& pts) {
  std::sort(pts.begin(), pts.end(), [](const LidarPoint& a, const LidarPoint& b) { return a.time < b.time; });
}

}  // namespace zhao_lio
