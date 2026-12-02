#pragma once

// Port of Point-LIO src/laserMapping.cpp + li_initialization.{h,cpp} + Estimator.h (branch
// point-lio-with-grid-map, 4b86a46). Upstream owns this state as file-scope globals plus a
// 500 Hz polling main(); here it is class state driven by asuka's event executor, which delivers
// the same consumption order (see process_once). Publish-only upstream surfaces (path, rviz
// topics, per-point odometry when publish_odometry_without_downsample, debug file logs) are not
// ported; the numeric path (preprocess -> sync -> propagate/update -> map) is verbatim, quirks
// included (meas.imu never cleared, con_frame drops every 11th frame, the stale-cloud rotation
// init scan, lidar_end_time from pre-downsample point times).

#include <deque>
#include <memory>
#include <mutex>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <pcl/filters/voxel_grid.h>

#include <asuka/core/callbacks.hpp>
#include <asuka/core/cloud_preprocess.hpp>
#include <asuka/core/odometry_estimation.hpp>
#include <asuka/core/types.hpp>
#include <asuka/modules/pointlio/cloud_preprocess.hpp>
#include <asuka/modules/pointlio/common_lib.hpp>
#include <asuka/modules/pointlio/imu_preprocess.hpp>
#include <asuka/modules/pointlio/ivox/ivox3d.h>
#include <asuka/utility/config.hpp>
#include <asuka/utility/logging.hpp>

namespace asuka {
namespace pointlio {

// Upstream: mapping/avia.yaml joined with the launch <param> block (the launch overrides four
// values away from the code defaults: init_map_size 10, point_filter_num 1, filter_size_map 0.4,
// ivox_nearby_type 6).
struct OdometryEstimationParam {
  bool use_imu_as_input{false};
  bool prop_at_freq_of_imu{true};
  bool check_satu{true};
  bool space_down_sample{true};
  bool con_frame{false};
  int init_map_size{10};
  double filter_size_surf_min{0.5};
  double filter_size_map_min{0.4};
  int ivox_nearby_type{6};
  double ivox_grid_resolution{2.0};

  bool imu_en{true};
  bool extrinsic_est_en{false};
  double lidar_time_inte{0.1};
  double satu_acc{3.0};
  double satu_gyro{35.0};
  double acc_norm{1.0};
  double laser_point_cov{0.01};
  double acc_cov_output{500.0};
  double gyr_cov_output{1000.0};
  double b_acc_cov{0.0001};
  double b_gyr_cov{0.0001};
  double imu_meas_acc_cov{0.1};
  double imu_meas_omg_cov{0.1};
  double gyr_cov_input{0.01};
  double acc_cov_input{0.1};
  double vel_cov{20.0};
  float plane_thr{0.1f};
  double match_s{81.0};
  std::vector<double> gravity;
  std::vector<double> gravity_init;
  std::vector<double> extrinsic_t;
  std::vector<double> extrinsic_r;

  bool save_map_en{false};

};

// Free functions of upstream Estimator.cpp (pure functions of the state/input types).
Eigen::Matrix<double, 24, 1> get_f_input(state_input& s, const input_ikfom& in);
Eigen::Matrix<double, 30, 1> get_f_output(state_output& s, const input_ikfom& in);
Eigen::Matrix<double, 24, 24> df_dx_input(state_input& s, const input_ikfom& in);
Eigen::Matrix<double, 30, 30> df_dx_output(state_output& s, const input_ikfom& in);

class OdometryEstimation : public asuka::OdometryEstimation {
public:
  OdometryEstimation();
  ~OdometryEstimation() override;

  OdometryEstimation(const OdometryEstimation&) = delete;
  OdometryEstimation& operator=(const OdometryEstimation&) = delete;

  void insert_imu(const ImuData::ConstPtr& imu) override;
  void insert_frame(double stamp, const PointCloudT::ConstPtr& cloud) override;
  void insert_image(const ImageData::ConstPtr& image) override {}

  bool process_once() override;
  int workload() const override;

  // Upstream normalizes specific force internally (acc_avr * G_m_s2 / acc_norm)
  // and consumes raw header stamps: any ROS-layer scaling or time offset
  // changes the floats before the algorithm sees them and is irreversible. The
  // required values are pinned in docs/odometry.md.
  RosInputConstraints ros_constraints() const override { return RosInputConstraints{true, 1.0, 0.0, 0.0, 0.0}; }
  void stop() override;
  PointCloudT::Ptr save_map() override;

  std::shared_ptr<asuka::CloudPreprocess> cloud_preprocess() override { return cloud_preprocess_impl; }

private:
  // Upstream li_initialization.cpp callbacks, minus preprocessing (the ROS layer drives the
  // plugin's CloudPreprocess before insert_frame lands here).
  bool sync_packages(MeasureGroup& meas);

  // Upstream laserMapping.cpp helpers.
  void point_body_to_world(const PointType& pi_in, PointType& po);
  void point_body_lidar_to_imu(const PointType& pi_in, PointType& po);
  void map_incremental();
  void emit_key_frame();

  // Upstream Estimator.cpp h_model_*; called through esekfom plain-function callbacks, hence the
  // static trampoline + per-thread active pointer (same pattern as the fastlio frontend).
  void h_model_input(
    state_input& s,
    Eigen::Matrix3d cov_p,
    Eigen::Matrix3d cov_R,
    esekfom::dyn_share_modified<double>& ekfom_data);
  void h_model_output(
    state_output& s,
    Eigen::Matrix3d cov_p,
    Eigen::Matrix3d cov_R,
    esekfom::dyn_share_modified<double>& ekfom_data);
  void h_model_imu_output(state_output& s, esekfom::dyn_share_modified<double>& ekfom_data);
  Eigen::Matrix<double, 24, 24> process_noise_cov_input() const;
  Eigen::Matrix<double, 30, 30> process_noise_cov_output() const;
  static void h_model_input_trampoline(
    state_input& s,
    Eigen::Matrix3d cov_p,
    Eigen::Matrix3d cov_R,
    esekfom::dyn_share_modified<double>& ekfom_data) {
    active->h_model_input(s, cov_p, cov_R, ekfom_data);
  }
  static void h_model_output_trampoline(
    state_output& s,
    Eigen::Matrix3d cov_p,
    Eigen::Matrix3d cov_R,
    esekfom::dyn_share_modified<double>& ekfom_data) {
    active->h_model_output(s, cov_p, cov_R, ekfom_data);
  }
  static void h_model_imu_output_trampoline(state_output& s, esekfom::dyn_share_modified<double>& ekfom_data) {
    active->h_model_imu_output(s, ekfom_data);
  }

  static thread_local OdometryEstimation* active;

  OdometryEstimationParam param;

  // -- input buffers (upstream li_initialization.cpp globals) --
  std::deque<PointCloudT::ConstPtr> lidar_buffer;
  std::deque<double> time_buffer;
  std::deque<ImuData::ConstPtr> imu_deque;
  bool lidar_pushed{false};
  bool imu_pushed{false};
  bool lose_lid{false};
  int scan_count{0};
  int frame_ct{0};
  double time_con{0.0};
  PointCloudT::Ptr ptr_con{new PointCloudT()};
  double last_timestamp_lidar{-1.0};
  double last_timestamp_imu{-1.0};
  ImuData imu_last{};
  ImuData imu_next{};
  bool is_first_frame{true};

  // -- laserMapping.cpp main-loop globals --
  bool init_map{false};
  bool flg_first_scan{true};
  double lidar_end_time{0.0};
  double first_lidar_time{0.0};
  double first_imu_time{0.0};
  double time_current{0.0};
  double time_update_last{0.0};
  double time_predict_last_const{0.0};
  double t_last{0.0};
  double g_m_s2{9.81};
  MeasureGroup measures;

  PointCloudT::Ptr feats_undistort{new PointCloudT()};
  PointCloudT::Ptr feats_down_body{new PointCloudT()};
  PointCloudT::Ptr feats_down_world{new PointCloudT()};
  PointCloudT::Ptr init_feats_world{new PointCloudT()};
  PointCloudT::Ptr pcl_wait_save{new PointCloudT()};

  // -- Estimator.cpp globals --
  PointCloudT::Ptr normvec{new PointCloudT(100000, 1)};
  std::vector<int> time_seq;
  std::vector<Eigen::Vector3d> pbody_list;
  std::vector<PointVector> nearest_points;
  // Upstream-heritage fixed observation tables; scans beyond this bound are
  // rejected in process_once (they would index out of bounds).
  static constexpr int max_downsample_points = 100000;
  bool point_selected_surf[max_downsample_points];
  std::vector<Eigen::Matrix3d> crossmat_list;
  int effct_feat_num{0};
  int k{0};
  int idx{-1};
  Eigen::Vector3d angvel_avr{Eigen::Vector3d::Zero()};
  Eigen::Vector3d acc_avr{Eigen::Vector3d::Zero()};
  int feats_down_size{0};
  Eigen::Vector3d lidar_t_wrt_imu{Eigen::Vector3d::Zero()};
  Eigen::Matrix3d lidar_r_wrt_imu{Eigen::Matrix3d::Identity()};
  input_ikfom input_in;
  esekfom::esekf<state_input, 24, input_ikfom> kf_input;
  esekfom::esekf<state_output, 30, input_ikfom> kf_output;
  Eigen::Matrix<double, 24, 24> q_input;
  Eigen::Matrix<double, 30, 30> q_output;
  std::shared_ptr<IVoxType> ivox{nullptr};

  pcl::VoxelGrid<PointT> downsize_filter_surf;

  long frame_counter{0};

  std::shared_ptr<ImuProcess> p_imu{nullptr};
  std::shared_ptr<asuka::CloudPreprocess> cloud_preprocess_impl{nullptr};

  mutable std::mutex buffer_mutex;
  std::shared_ptr<spdlog::logger> logger{nullptr};
};

}  // namespace pointlio
}  // namespace asuka
