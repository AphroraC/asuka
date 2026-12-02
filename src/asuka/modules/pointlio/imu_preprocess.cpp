// Port of Point-LIO src/IMU_Processing.cpp (branch point-lio-with-grid-map, 4b86a46).
// The upstream quirks are load-bearing for bit-exactness and are kept verbatim:
// - IMU_init restarts its running mean from the first sample of meas.imu on the very first call
//   (b_first_frame_), and sync_packages never clears meas.imu, so every frame during
//   initialization re-feeds the whole accumulated sample list (progress 1% -> 21% -> 61% -> 121%).
// - the completion scan still returns through the init branch without copying the scan; the
//   following scan (empty meas.imu) early-returns from Process, which is what lets the main loop
//   run its one-time rotation initialization on the stale previous cloud.

#include <asuka/modules/pointlio/imu_preprocess.hpp>

namespace asuka {
namespace pointlio {

ImuProcess::ImuProcess() : b_first_frame_(true), imu_need_init_(true) {
  imu_en = true;
  init_iter_num = 1;
  mean_acc = Eigen::Vector3d(0, 0, 0.0);
  mean_gyr = Eigen::Vector3d(0, 0, 0);
  after_imu_init_ = false;
  state_cov.setIdentity();
}

ImuProcess::~ImuProcess() {}

void ImuProcess::Reset() {
  (logger ? logger : spdlog::default_logger())->warn("Reset ImuProcess");
  mean_acc = Eigen::Vector3d(0, 0, 0.0);
  mean_gyr = Eigen::Vector3d(0, 0, 0);
  imu_need_init_ = true;
  init_iter_num = 1;
  after_imu_init_ = false;

  time_last_scan = 0.0;
}

void ImuProcess::Set_init(Eigen::Vector3d& tmp_gravity, Eigen::Matrix3d& rot) {
  /** 1. initializing the gravity, gyro bias, acc and gyro covariance
   ** 2. normalize the acceleration measurenments to unit gravity **/
  const Eigen::Matrix3d hat_grav = (Eigen::Matrix3d() << 0.0,
                                    gravity_(2),
                                    -gravity_(1),
                                    -gravity_(2),
                                    0.0,
                                    gravity_(0),
                                    gravity_(1),
                                    -gravity_(0),
                                    0.0)
                                     .finished();
  const double align_norm = (hat_grav * tmp_gravity).norm() / gravity_.norm() / tmp_gravity.norm();
  double align_cos = gravity_.transpose() * tmp_gravity;
  align_cos = align_cos / gravity_.norm() / tmp_gravity.norm();
  if (align_norm < 1e-6) {
    if (align_cos > 1e-6) {
      rot = Eigen::Matrix3d::Identity();
    } else {
      rot = -Eigen::Matrix3d::Identity();
    }
  } else {
    const Eigen::Vector3d align_angle = hat_grav * tmp_gravity / (hat_grav * tmp_gravity).norm() * acos(align_cos);
    rot = Exp(align_angle(0), align_angle(1), align_angle(2));
  }
}

void ImuProcess::IMU_init(const MeasureGroup& meas, int& N) {
  /** 1. initializing the gravity, gyro bias, acc and gyro covariance
   ** 2. normalize the acceleration measurenments to unit gravity **/
  (logger ? logger : spdlog::default_logger())->info("IMU Initializing: {:.1f} %", double(N) / kMaxIniCount * 100);
  Eigen::Vector3d cur_acc, cur_gyr;

  if (b_first_frame_) {
    Reset();
    N = 1;
    b_first_frame_ = false;
    const ImuData::ConstPtr& first = meas.imu.front();
    mean_acc = first->linear_acc;
    mean_gyr = first->angular_vel;
  }

  for (const ImuData::ConstPtr& imu : meas.imu) {
    cur_acc = imu->linear_acc;
    cur_gyr = imu->angular_vel;

    mean_acc += (cur_acc - mean_acc) / N;
    mean_gyr += (cur_gyr - mean_gyr) / N;

    N++;
  }
}

void ImuProcess::Process(const MeasureGroup& meas, PointCloud::Ptr cur_pcl_un_) {
  if (imu_en) {
    if (meas.imu.empty()) return;

    if (imu_need_init_) {
      /// The very first lidar frame
      IMU_init(meas, init_iter_num);

      imu_need_init_ = true;

      if (init_iter_num > kMaxIniCount) {
        (logger ? logger : spdlog::default_logger())->info("IMU Initializing: {:.1f} %", 100.0);
        imu_need_init_ = false;
        *cur_pcl_un_ = *(meas.lidar);
      }
      return;
    }
    if (!after_imu_init_) after_imu_init_ = true;
    *cur_pcl_un_ = *(meas.lidar);
    return;
  } else {
    *cur_pcl_un_ = *(meas.lidar);
    return;
  }
}

}  // namespace pointlio
}  // namespace asuka
