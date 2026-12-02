// Port of Point-LIO src/Estimator.cpp free functions (branch point-lio-with-grid-map, 4b86a46).
// Upstream keeps the process noise builders as free functions over file-scope parameter globals;
// in this port the parameters are instance state, so those two builders are member functions of
// OdometryEstimation (defined in odometry_estimation.cpp). Everything here is transcribed 1:1;
// the h_model_* observation functions are member functions there as well.

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <asuka/modules/pointlio/common_lib.hpp>
#include <asuka/modules/pointlio/odometry_estimation.hpp>

namespace asuka {
namespace pointlio {

Eigen::Matrix<double, 24, 1> get_f_input(state_input& s, const input_ikfom& in) {
  Eigen::Matrix<double, 24, 1> res = Eigen::Matrix<double, 24, 1>::Zero();
  vect3 omega;
  in.gyro.boxminus(omega, s.bg);
  const vect3 a_inertial = s.rot * (in.acc - s.ba);
  for (int i = 0; i < 3; i++) {
    res(i) = s.vel[i];
    res(i + 3) = omega[i];
    res(i + 12) = a_inertial[i] + s.gravity[i];
  }
  return res;
}

Eigen::Matrix<double, 30, 1> get_f_output(state_output& s, const input_ikfom& in) {
  (void)in;
  Eigen::Matrix<double, 30, 1> res = Eigen::Matrix<double, 30, 1>::Zero();
  const vect3 a_inertial = s.rot * s.acc;
  for (int i = 0; i < 3; i++) {
    res(i) = s.vel[i];
    res(i + 3) = s.omg[i];
    res(i + 12) = a_inertial[i] + s.gravity[i];
  }
  return res;
}

Eigen::Matrix<double, 24, 24> df_dx_input(state_input& s, const input_ikfom& in) {
  Eigen::Matrix<double, 24, 24> cov = Eigen::Matrix<double, 24, 24>::Zero();
  cov.template block<3, 3>(0, 12) = Eigen::Matrix3d::Identity();
  vect3 acc_;
  in.acc.boxminus(acc_, s.ba);
  vect3 omega;
  in.gyro.boxminus(omega, s.bg);
  cov.template block<3, 3>(12, 3) = -s.rot * MTK::hat(acc_);
  cov.template block<3, 3>(12, 18) = -s.rot;
  cov.template block<3, 3>(12, 21) = Eigen::Matrix3d::Identity();
  cov.template block<3, 3>(3, 15) = -Eigen::Matrix3d::Identity();
  return cov;
}

Eigen::Matrix<double, 30, 30> df_dx_output(state_output& s, const input_ikfom& in) {
  (void)in;
  Eigen::Matrix<double, 30, 30> cov = Eigen::Matrix<double, 30, 30>::Zero();
  cov.template block<3, 3>(0, 12) = Eigen::Matrix3d::Identity();
  cov.template block<3, 3>(12, 3) = -s.rot * MTK::hat(s.acc);
  cov.template block<3, 3>(12, 18) = s.rot;
  cov.template block<3, 3>(12, 21) = Eigen::Matrix3d::Identity();
  cov.template block<3, 3>(3, 15) = Eigen::Matrix3d::Identity();
  return cov;
}

}  // namespace pointlio
}  // namespace asuka
