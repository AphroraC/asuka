#pragma once

// Port of Point-LIO src/IMU_Processing.h (branch point-lio-with-grid-map, 4b86a46).
// Data-carrier substitutions only: sensor_msgs::Imu payloads are asuka::ImuData values, and the
// point type is asuka::PointT. Every state flag keeps the upstream name and update order.

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <spdlog/spdlog.h>

#include <asuka/core/types.hpp>
#include <asuka/modules/pointlio/common_lib.hpp>

namespace asuka {
namespace pointlio {

constexpr int kMaxIniCount = 100;

class ImuProcess {
public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  ImuProcess();
  ~ImuProcess();

  void Reset();
  void Process(const MeasureGroup& meas, PointCloud::Ptr cur_pcl_un_);
  void Set_init(Eigen::Vector3d& tmp_gravity, Eigen::Matrix3d& rot);

  Eigen::Matrix<double, 12, 12> state_cov = Eigen::Matrix<double, 12, 12>::Identity();
  bool imu_en{true};
  Eigen::Vector3d gravity_{Eigen::Vector3d::Zero()};
  Eigen::Vector3d mean_acc{Eigen::Vector3d::Zero()};
  bool imu_need_init_{true};
  bool after_imu_init_{false};
  bool b_first_frame_{true};
  double time_last_scan{0.0};
  Eigen::Vector3d cov_gyr_scale{Eigen::Vector3d(0.0001, 0.0001, 0.0001)};
  Eigen::Vector3d cov_vel_scale{Eigen::Vector3d(0.0001, 0.0001, 0.0001)};
  std::shared_ptr<spdlog::logger> logger{nullptr};  // set by the owner; falls back to the default logger

private:
  void IMU_init(const MeasureGroup& meas, int& N);
  Eigen::Vector3d mean_gyr{Eigen::Vector3d::Zero()};
  int init_iter_num{1};
};

inline bool time_list(const PointType& x, const PointType& y) {
  return (x.curvature < y.curvature);
}

}  // namespace pointlio
}  // namespace asuka
