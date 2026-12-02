#pragma once

// Port of Point-LIO include/common_lib.h (branch point-lio-with-grid-map, 4b86a46).
// Deviations from the upstream file, all non-algorithmic:
// - PointType is asuka::PointT (bit-identical x/y/z/intensity/curvature floats; PCL 1.10
//   VoxelGrid parity verified against pcl::PointXYZINormal on real scans).
// - sensor_msgs::Imu payloads are carried as asuka::ImuData values.
// - dead upstream definitions are not ported (esti_normvector, PointTypeRGB, V3D/M3D aliases,
//   progress-bar and file-dir macros).
// - upstream `using namespace std/Eigen` removed; vendored IKFoM/ivox are byte-identical copies
//   under IKFoM_toolkit/ and ivox/ (see the per-file header notes there).

#include <deque>
#include <memory>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <pcl/point_cloud.h>

#include <asuka/core/types.hpp>
#include <asuka/modules/pointlio/so3_math.hpp>
#include <asuka/modules/pointlio/IKFoM_toolkit/esekfom/esekfom.hpp>
#include <asuka/modules/pointlio/ivox/ivox3d.h>

namespace asuka {
namespace pointlio {

// Internal point type: x/y/z/intensity/curvature(float, ms) carry the five fields the algorithm
// reads; ivox needs the float-specialized conversion below.
using PointType = asuka::PointT;
using PointCloud = pcl::PointCloud<PointType>;
using PointVector = asuka::PointVectorT;

}  // namespace pointlio
}  // namespace asuka

// ivox converts query points through ToEigen<float, 3, PointT>; the primary template would fall
// back to the generic path (with debug prints), so bind asuka's point type like the stock
// pcl::PointXYZINormal specialization next to it.
namespace faster_lio {

template <>
inline Eigen::Matrix<float, 3, 1> ToEigen<float, 3, asuka::pointlio::PointType>(const asuka::pointlio::PointType& pt) {
  return pt.getVector3fMap();
}

}  // namespace faster_lio

namespace asuka {
namespace pointlio {

using IVoxType = faster_lio::IVox<3, faster_lio::IVoxNodeType::DEFAULT, PointType>;

typedef MTK::vect<3, double> vect3;
typedef MTK::SO3<double> SO3;
typedef MTK::vect<1, double> vect1;
typedef MTK::vect<2, double> vect2;

MTK_BUILD_MANIFOLD(
  state_input,
  ((vect3, pos))((SO3, rot))((SO3, offset_R_L_I))((vect3, offset_T_L_I))((vect3, vel))((vect3, bg))((vect3, ba))(
    (vect3, gravity)));

MTK_BUILD_MANIFOLD(
  state_output,
  ((vect3, pos))((SO3, rot))((SO3, offset_R_L_I))((vect3, offset_T_L_I))((vect3, vel))((vect3, omg))((vect3, acc))(
    (vect3, gravity))((vect3, bg))((vect3, ba)));

MTK_BUILD_MANIFOLD(input_ikfom, ((vect3, acc))((vect3, gyro)));

MTK_BUILD_MANIFOLD(process_noise_input, ((vect3, ng))((vect3, na))((vect3, nbg))((vect3, nba)));

MTK_BUILD_MANIFOLD(process_noise_output, ((vect3, vel))((vect3, ng))((vect3, na))((vect3, nbg))((vect3, nba)));

#define DIM_STATE (24)
#define DIM_PROC_N (12)
#define NUM_MATCH_POINTS (5)

#define VEC_FROM_ARRAY(v) v[0], v[1], v[2]
#define MAT_FROM_ARRAY(v) v[0], v[1], v[2], v[3], v[4], v[5], v[6], v[7], v[8]

struct MeasureGroup {
  MeasureGroup() : lidar_beg_time(0.0), lidar_last_time(0.0), lidar(new PointCloud()) {}
  double lidar_beg_time;
  double lidar_last_time;
  // Immutable: the executor hands over const clouds, and upstream never mutates meas.lidar (its
  // in-place sort in the space_down_sample=false path now copies in process_once).
  PointCloud::ConstPtr lidar;
  std::deque<ImuData::ConstPtr> imu;
};

constexpr int kNumMatchPoints = NUM_MATCH_POINTS;

template <typename T>
T calc_dist(const PointType& p1, const PointType& p2) {
  T d = (p1.x - p2.x) * (p1.x - p2.x) + (p1.y - p2.y) * (p1.y - p2.y) + (p1.z - p2.z) * (p1.z - p2.z);
  return d;
}

template <typename T>
T calc_dist(const Eigen::Vector3d& p1, const PointType& p2) {
  T d = (p1(0) - p2.x) * (p1(0) - p2.x) + (p1(1) - p2.y) * (p1(1) - p2.y) + (p1(2) - p2.z) * (p1(2) - p2.z);
  return d;
}

template <typename T>
std::vector<int> time_compressing(const PointCloud::Ptr& point_cloud) {
  const int points_size = static_cast<int>(point_cloud->points.size());
  int j = 0;
  std::vector<int> time_seq;
  time_seq.reserve(points_size);
  for (int i = 0; i < points_size - 1; i++) {
    j++;
    if (point_cloud->points[i + 1].curvature > point_cloud->points[i].curvature) {
      time_seq.emplace_back(j);
      j = 0;
    }
  }
  time_seq.emplace_back(j + 1);
  return time_seq;
}

/* comment
plane equation: Ax + By + Cz + D = 0
convert to: A/D*x + B/D*y + C/D*z = -1
solve: A0*x0 = b0
where A0_i = [x_i, y_i, z_i], x0 = [A/D, B/D, C/D]^T, b0 = [-1, ..., -1]^T
normvec:  normalized x0
*/
template <typename T>
bool esti_plane(Eigen::Matrix<T, 4, 1>& pca_result, const PointVector& point, const T& threshold) {
  Eigen::Matrix<T, NUM_MATCH_POINTS, 3> A;
  Eigen::Matrix<T, NUM_MATCH_POINTS, 1> b;
  A.setZero();
  b.setOnes();
  b *= -1.0f;

  for (int j = 0; j < NUM_MATCH_POINTS; j++) {
    A(j, 0) = point[j].x;
    A(j, 1) = point[j].y;
    A(j, 2) = point[j].z;
  }

  Eigen::Matrix<T, 3, 1> normvec = A.colPivHouseholderQr().solve(b);

  T n = normvec.norm();
  pca_result(0) = normvec(0) / n;
  pca_result(1) = normvec(1) / n;
  pca_result(2) = normvec(2) / n;
  pca_result(3) = 1.0 / n;

  for (int j = 0; j < NUM_MATCH_POINTS; j++) {
    if (
      fabs(pca_result(0) * point[j].x + pca_result(1) * point[j].y + pca_result(2) * point[j].z + pca_result(3)) >
      threshold) {
      return false;
    }
  }
  return true;
}

}  // namespace pointlio
}  // namespace asuka
