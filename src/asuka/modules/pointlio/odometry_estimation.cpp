// Port of Point-LIO src/laserMapping.cpp (main loop) + li_initialization.cpp (buffers and sync)
// + Estimator.cpp observation models, branch point-lio-with-grid-map commit 4b86a46.
//
// Structure mapping: upstream runs a 500 Hz polling loop over file-scope globals; here
// process_once() is one iteration of that loop (sync + one scan), invoked by asuka's executor
// until it returns false. All mutations happen on the executor worker thread, so the upstream
// buffer mutexes (commented out there) are not needed; workload() takes the mutex because it is
// read cross-thread for backpressure. Upstream debug/publish surfaces that carry no algorithm
// state (ros topics, path, per-point odometry, file logs) are omitted at the marked places.

#include <asuka/modules/pointlio/odometry_estimation.hpp>

#include <cstring>

#include <asuka/utility/config_impl.hpp>

namespace asuka {
namespace pointlio {

thread_local OdometryEstimation* OdometryEstimation::active = nullptr;

namespace {

Eigen::Matrix<double, 24, 24> reset_cov() {
  Eigen::Matrix<double, 24, 24> p_init = Eigen::Matrix<double, 24, 24>::Identity() * 0.1;
  p_init.block<3, 3>(21, 21) = Eigen::Matrix3d::Identity() * 0.0001;
  p_init.block<6, 6>(15, 15) = Eigen::Matrix<double, 6, 6>::Identity() * 0.001;
  return p_init;
}

Eigen::Matrix<double, 30, 30> reset_cov_output() {
  Eigen::Matrix<double, 30, 30> p_init_output = Eigen::Matrix<double, 30, 30>::Identity() * 0.01;
  p_init_output.block<3, 3>(21, 21) = Eigen::Matrix3d::Identity() * 0.0001;
  p_init_output.block<6, 6>(24, 24) = Eigen::Matrix<double, 6, 6>::Identity() * 0.001;
  return p_init_output;
}

}  // namespace

OdometryEstimation::OdometryEstimation() {
  logger = create_module_logger("odometry");

  const Config config = load_config("config_odometry");
  param.use_imu_as_input = config.param<bool>("odometry", "use_imu_as_input", false);
  param.prop_at_freq_of_imu = config.param<bool>("odometry", "prop_at_freq_of_imu", true);
  param.check_satu = config.param<bool>("odometry", "check_satu", true);
  param.space_down_sample = config.param<bool>("odometry", "space_down_sample", true);
  param.con_frame = config.param<bool>("odometry", "con_frame", false);
  param.init_map_size = config.param<int>("odometry", "init_map_size", 100);
  param.filter_size_surf_min = config.param<double>("odometry", "filter_size_surf", 0.5);
  param.filter_size_map_min = config.param<double>("odometry", "filter_size_map", 0.5);
  param.ivox_nearby_type = config.param<int>("odometry", "ivox_nearby_type", 18);
  param.ivox_grid_resolution = config.param<double>("mapping", "ivox_grid_resolution", 0.2);

  param.imu_en = config.param<bool>("mapping", "imu_en", true);
  param.extrinsic_est_en = config.param<bool>("mapping", "extrinsic_est_en", true);
  param.lidar_time_inte = config.param<double>("mapping", "lidar_time_inte", 0.1);
  param.satu_acc = config.param<double>("mapping", "satu_acc", 3.0);
  param.satu_gyro = config.param<double>("mapping", "satu_gyro", 35.0);
  param.acc_norm = config.param<double>("mapping", "acc_norm", 1.0);
  param.laser_point_cov = config.param<double>("mapping", "lidar_meas_cov", 0.1);
  param.acc_cov_output = config.param<double>("mapping", "acc_cov_output", 0.1);
  param.gyr_cov_output = config.param<double>("mapping", "gyr_cov_output", 0.1);
  param.b_acc_cov = config.param<double>("mapping", "b_acc_cov", 0.0001);
  param.b_gyr_cov = config.param<double>("mapping", "b_gyr_cov", 0.0001);
  param.imu_meas_acc_cov = config.param<double>("mapping", "imu_meas_acc_cov", 0.1);
  param.imu_meas_omg_cov = config.param<double>("mapping", "imu_meas_omg_cov", 0.1);
  param.gyr_cov_input = config.param<double>("mapping", "gyr_cov_input", 0.1);
  param.acc_cov_input = config.param<double>("mapping", "acc_cov_input", 0.1);
  param.vel_cov = config.param<double>("mapping", "vel_cov", 20.0);
  param.plane_thr = config.param<float>("mapping", "plane_thr", 0.05f);
  param.match_s = config.param<double>("mapping", "match_s", 81.0);
  param.gravity = config.param<std::vector<double>>("mapping", "gravity", {0.0, 0.0, -9.810});
  param.gravity_init = config.param<std::vector<double>>("mapping", "gravity_init", {0.0, 0.0, -9.810});
  param.extrinsic_t = config.param<std::vector<double>>("mapping", "extrinsic_T", {0.0, 0.0, 0.0});
  param.extrinsic_r = config.param<std::vector<double>>("mapping", "extrinsic_R", {1, 0, 0, 0, 1, 0, 0, 0, 1});
  param.save_map_en = config.param<bool>("mapping", "enable_map_saving", false);

  IVoxType::Options ivox_options;
  ivox_options.resolution_ = static_cast<float>(param.ivox_grid_resolution);
  if (param.ivox_nearby_type == 0) {
    ivox_options.nearby_type_ = IVoxType::NearbyType::CENTER;
  } else if (param.ivox_nearby_type == 6) {
    ivox_options.nearby_type_ = IVoxType::NearbyType::NEARBY6;
  } else if (param.ivox_nearby_type == 18) {
    ivox_options.nearby_type_ = IVoxType::NearbyType::NEARBY18;
  } else if (param.ivox_nearby_type == 26) {
    ivox_options.nearby_type_ = IVoxType::NearbyType::NEARBY26;
  } else {
    ivox_options.nearby_type_ = IVoxType::NearbyType::NEARBY18;
  }
  ivox = std::make_shared<IVoxType>(ivox_options);

  memset(point_selected_surf, true, sizeof(point_selected_surf));
  downsize_filter_surf.setLeafSize(param.filter_size_surf_min, param.filter_size_surf_min, param.filter_size_surf_min);

  lidar_t_wrt_imu << VEC_FROM_ARRAY(param.extrinsic_t);
  lidar_r_wrt_imu << MAT_FROM_ARRAY(param.extrinsic_r);

  if (param.extrinsic_est_en) {
    if (!param.use_imu_as_input) {
      kf_output.x_.offset_R_L_I = lidar_r_wrt_imu;
      kf_output.x_.offset_T_L_I = lidar_t_wrt_imu;
    } else {
      kf_input.x_.offset_R_L_I = lidar_r_wrt_imu;
      kf_input.x_.offset_T_L_I = lidar_t_wrt_imu;
    }
  }

  p_imu = std::make_shared<ImuProcess>();
  p_imu->imu_en = param.imu_en;
  p_imu->gravity_ << VEC_FROM_ARRAY(param.gravity);
  p_imu->logger = logger;

  cloud_preprocess_impl = std::make_shared<CloudPreprocess>();

  kf_input.init_dyn_share_modified_2h(get_f_input, df_dx_input, h_model_input_trampoline);
  kf_output
    .init_dyn_share_modified_3h(get_f_output, df_dx_output, h_model_output_trampoline, h_model_imu_output_trampoline);
  Eigen::Matrix<double, 24, 24> p_init = reset_cov();
  kf_input.change_P(p_init);
  Eigen::Matrix<double, 30, 30> p_init_output = reset_cov_output();
  kf_output.change_P(p_init_output);
  q_input = process_noise_cov_input();
  q_output = process_noise_cov_output();

  logger->debug("pointlio::OdometryEstimation initialized");
}

OdometryEstimation::~OdometryEstimation() {
  stop();
}

Eigen::Matrix<double, 24, 24> OdometryEstimation::process_noise_cov_input() const {
  Eigen::Matrix<double, 24, 24> cov;
  cov.setZero();
  cov.block<3, 3>(3, 3).diagonal() << param.gyr_cov_input, param.gyr_cov_input, param.gyr_cov_input;
  cov.block<3, 3>(12, 12).diagonal() << param.acc_cov_input, param.acc_cov_input, param.acc_cov_input;
  cov.block<3, 3>(15, 15).diagonal() << param.b_gyr_cov, param.b_gyr_cov, param.b_gyr_cov;
  cov.block<3, 3>(18, 18).diagonal() << param.b_acc_cov, param.b_acc_cov, param.b_acc_cov;
  return cov;
}

Eigen::Matrix<double, 30, 30> OdometryEstimation::process_noise_cov_output() const {
  Eigen::Matrix<double, 30, 30> cov;
  cov.setZero();
  cov.block<3, 3>(12, 12).diagonal() << param.vel_cov, param.vel_cov, param.vel_cov;
  cov.block<3, 3>(15, 15).diagonal() << param.gyr_cov_output, param.gyr_cov_output, param.gyr_cov_output;
  cov.block<3, 3>(18, 18).diagonal() << param.acc_cov_output, param.acc_cov_output, param.acc_cov_output;
  cov.block<3, 3>(24, 24).diagonal() << param.b_gyr_cov, param.b_gyr_cov, param.b_gyr_cov;
  cov.block<3, 3>(27, 27).diagonal() << param.b_acc_cov, param.b_acc_cov, param.b_acc_cov;
  return cov;
}

void OdometryEstimation::stop() {
  std::lock_guard<std::mutex> lock(buffer_mutex);
  lidar_buffer.clear();
  time_buffer.clear();
  imu_deque.clear();
  lidar_pushed = false;
  imu_pushed = false;
}

PointCloudT::Ptr OdometryEstimation::save_map() {
  if (!param.save_map_en) return nullptr;
  std::lock_guard<std::mutex> lock(buffer_mutex);
  return pcl_wait_save;
}

void OdometryEstimation::insert_imu(const ImuData::ConstPtr& imu) {
  std::lock_guard<std::mutex> lock(buffer_mutex);
  // Upstream imu_cbk: the timestamp transform (timediff_imu_wrt_lidar / time_lag_IMU_wtr_lidar)
  // is identity on every reachable path; the asuka ROS layer carries the equivalent
  // ros.imu_time_offset (=0 for this frontend, see D4). Loop back: drop the sample.
  const double timestamp = imu->stamp;
  if (timestamp < last_timestamp_imu) {
    logger->error("imu loop back, clear deque");
    return;
  }
  imu_deque.emplace_back(imu);
  last_timestamp_imu = timestamp;
}

void OdometryEstimation::insert_frame(double stamp, const PointCloudT::ConstPtr& cloud) {
  std::lock_guard<std::mutex> lock(buffer_mutex);
  // Upstream livox_pcl_cbk / standard_pcl_cbk: on loop back the frame is dropped (the buffer is
  // not cleared, despite the log text). stamp is the adjusted header stamp (offset 0 for this
  // frontend), so the comparison matches the upstream raw-stamp comparison.
  if (stamp < last_timestamp_lidar) {
    logger->error("lidar loop back, clear buffer");
    return;
  }
  last_timestamp_lidar = stamp;

  if (param.con_frame) {
    // Upstream frame merging: accumulate 10 frames re-anchored to the window start, emit the
    // merged cloud on the 11th frame (whose own points are discarded), restart the window.
    if (frame_ct == 0) {
      time_con = last_timestamp_lidar;
    }
    if (frame_ct < 10) {
      PointCloudT::Ptr mutable_cloud(new PointCloudT(*cloud));
      for (int i = 0; i < static_cast<int>(mutable_cloud->size()); i++) {
        mutable_cloud->points[i].curvature += (last_timestamp_lidar - time_con) * 1000;
        ptr_con->push_back(mutable_cloud->points[i]);
      }
      frame_ct++;
    } else {
      PointCloudT::Ptr ptr_con_i(new PointCloudT());
      *ptr_con_i = *ptr_con;
      lidar_buffer.push_back(ptr_con_i);
      time_buffer.push_back(time_con);
      ptr_con->clear();
      frame_ct = 0;
    }
  } else {
    if (cloud->points.size() > 0) {
      lidar_buffer.emplace_back(cloud);
      time_buffer.emplace_back(stamp);
    }
  }
}

int OdometryEstimation::workload() const {
  std::lock_guard<std::mutex> lock(buffer_mutex);
  return static_cast<int>(lidar_buffer.size());
}

bool OdometryEstimation::sync_packages(MeasureGroup& meas) {
  // buffer_mutex guards the input buffers for the cross-thread workload()
  // reader; the executor worker is the only writer, so taking the lock here
  // (like the fastlio frontend's sync_packages) closes the otherwise
  // unsynchronized write-read pair.
  std::lock_guard<std::mutex> lock(buffer_mutex);
  if (!param.imu_en) {
    if (!lidar_buffer.empty()) {
      if (!lidar_pushed) {
        meas.lidar = lidar_buffer.front();
        meas.lidar_beg_time = time_buffer.front();
        lose_lid = false;
        if (meas.lidar->points.size() < 1) {
          logger->warn("lose lidar");
          lose_lid = true;
        } else {
          double end_time = meas.lidar->points.back().curvature;
          for (const PointType& pt : meas.lidar->points) {
            if (pt.curvature > end_time) {
              end_time = pt.curvature;
            }
          }
          lidar_end_time = meas.lidar_beg_time + end_time / double(1000);
          meas.lidar_last_time = lidar_end_time;
        }
        lidar_pushed = true;
      }

      time_buffer.pop_front();
      lidar_buffer.pop_front();
      lidar_pushed = false;
      return !lose_lid;
    }
    return false;
  }

  if (lidar_buffer.empty() || imu_deque.empty()) {
    return false;
  }
  /*** push a lidar scan ***/
  if (!lidar_pushed) {
    lose_lid = false;
    meas.lidar = lidar_buffer.front();
    meas.lidar_beg_time = time_buffer.front();
    if (meas.lidar->points.size() < 1) {
      logger->warn("lose lidar");
      lose_lid = true;
    } else {
      double end_time = meas.lidar->points.back().curvature;
      for (const PointType& pt : meas.lidar->points) {
        if (pt.curvature > end_time) {
          end_time = pt.curvature;
        }
      }
      lidar_end_time = meas.lidar_beg_time + end_time / double(1000);
      meas.lidar_last_time = lidar_end_time;
    }
    lidar_pushed = true;
  }

  if (!lose_lid && (last_timestamp_imu < lidar_end_time)) {
    return false;
  }
  if (lose_lid && last_timestamp_imu < meas.lidar_beg_time + param.lidar_time_inte) {
    return false;
  }

  if (!lose_lid && !imu_pushed) {
    /*** push imu data, and pop from imu buffer ***/
    // Upstream quirk (load-bearing): meas.imu is never cleared (shrink_to_fit keeps the
    // elements), so initialization samples accumulate across frames and are re-fed into the
    // running mean on every init call.
    if (p_imu->imu_need_init_) {
      double imu_time = imu_deque.front()->stamp;
      imu_next = *imu_deque.front();
      meas.imu.shrink_to_fit();
      while (imu_time < lidar_end_time) {
        meas.imu.emplace_back(imu_deque.front());
        imu_last = imu_next;
        imu_deque.pop_front();
        if (imu_deque.empty()) break;
        imu_time = imu_deque.front()->stamp;
        imu_next = *imu_deque.front();
      }
    }
    imu_pushed = true;
  }

  if (lose_lid && !imu_pushed) {
    /*** push imu data, and pop from imu buffer ***/
    if (p_imu->imu_need_init_) {
      double imu_time = imu_deque.front()->stamp;
      meas.imu.shrink_to_fit();

      imu_next = *imu_deque.front();
      while (imu_time < meas.lidar_beg_time + param.lidar_time_inte) {
        meas.imu.emplace_back(imu_deque.front());
        imu_last = imu_next;
        imu_deque.pop_front();
        if (imu_deque.empty()) break;
        imu_time = imu_deque.front()->stamp;
        imu_next = *imu_deque.front();
      }
    }
    imu_pushed = true;
  }

  lidar_buffer.pop_front();
  time_buffer.pop_front();
  lidar_pushed = false;
  imu_pushed = false;
  return true;
}

bool OdometryEstimation::process_once() {
  active = this;
  if (!sync_packages(measures)) return false;

  if (flg_first_scan) {
    first_lidar_time = measures.lidar_beg_time;
    flg_first_scan = false;
    if (first_imu_time < 1) {
      first_imu_time = imu_next.stamp;
    }
    time_current = 0.0;
    if (param.imu_en) {
      kf_input.x_.gravity << VEC_FROM_ARRAY(param.gravity);
      kf_output.x_.gravity << VEC_FROM_ARRAY(param.gravity);

      {
        while (measures.lidar_beg_time > imu_next.stamp)  // if it is needed for the new map?
        {
          imu_deque.pop_front();
          if (imu_deque.empty()) {
            break;
          }
          imu_last = imu_next;
          imu_next = *imu_deque.front();
        }
      }
    } else {
      kf_input.x_.gravity << VEC_FROM_ARRAY(param.gravity);
      kf_output.x_.gravity << VEC_FROM_ARRAY(param.gravity);
      kf_output.x_.acc << VEC_FROM_ARRAY(param.gravity);
      kf_output.x_.acc *= -1;
      p_imu->imu_need_init_ = false;
    }
    g_m_s2 = std::sqrt(
      param.gravity[0] * param.gravity[0] + param.gravity[1] * param.gravity[1] + param.gravity[2] * param.gravity[2]);
  }

  /*** downsample the feature points in a scan ***/
  p_imu->Process(measures, feats_undistort);
  if (param.space_down_sample) {
    downsize_filter_surf.setInputCloud(feats_undistort);
    downsize_filter_surf.filter(*feats_down_body);
    std::sort(feats_down_body->points.begin(), feats_down_body->points.end(), time_list);
  } else {
    // The executor hands over an immutable cloud; upstream sorts the shared buffer in place,
    // so own a mutable copy (same data, one copy per scan in this configuration).
    feats_down_body = PointCloudT::Ptr(new PointCloudT(*measures.lidar));
    std::sort(feats_down_body->points.begin(), feats_down_body->points.end(), time_list);
  }
  {
    time_seq = time_compressing<int>(feats_down_body);
    feats_down_size = static_cast<int>(feats_down_body->points.size());
  }
  if (feats_down_size > max_downsample_points) {
    logger->error(
      "downsampled scan has {} points, above the {}-point observation tables; skipping scan",
      feats_down_size,
      max_downsample_points);
    return true;
  }

  if (!p_imu->after_imu_init_) {
    if (!p_imu->imu_need_init_) {
      Eigen::Vector3d tmp_gravity;
      if (param.imu_en) {
        tmp_gravity = -p_imu->mean_acc / p_imu->mean_acc.norm() * g_m_s2;
      } else {
        tmp_gravity << VEC_FROM_ARRAY(param.gravity_init);
        p_imu->after_imu_init_ = true;
      }
      Eigen::Matrix3d rot_init;
      p_imu->Set_init(tmp_gravity, rot_init);
      kf_input.x_.rot = rot_init;
      kf_output.x_.rot = rot_init;
      kf_output.x_.acc = -rot_init.transpose() * kf_output.x_.gravity;
    } else {
      return true;  // upstream: continue
    }
  }
  /*** initialize the map ***/
  if (!init_map) {
    feats_down_world->resize(feats_undistort->size());
    for (int i = 0; i < static_cast<int>(feats_undistort->size()); i++) {
      point_body_to_world(feats_undistort->points[i], feats_down_world->points[i]);
    }
    for (size_t i = 0; i < feats_down_world->size(); i++) {
      init_feats_world->points.emplace_back(feats_down_world->points[i]);
    }
    if (init_feats_world->size() < static_cast<size_t>(param.init_map_size)) {
      init_map = false;
    } else {
      ivox->AddPoints(init_feats_world->points);
      init_feats_world.reset(new PointCloud());
      init_map = true;
    }
    return true;  // upstream: continue
  }

  /*** ICP and Kalman filter update ***/
  normvec->resize(feats_down_size);
  feats_down_world->resize(feats_down_size);

  nearest_points.resize(feats_down_size);

  /*** iterated state estimation ***/
  // Upstream reserves then writes pbody_list/crossmat_list through operator[]; resize() gives the
  // same written values without the out-of-bounds indexing.
  pbody_list.resize(feats_down_size);
  crossmat_list.resize(feats_down_size);
  for (size_t i = 0; i < feats_down_body->size(); i++) {
    Eigen::Vector3d point_this(
      feats_down_body->points[i].x,
      feats_down_body->points[i].y,
      feats_down_body->points[i].z);
    pbody_list[i] = point_this;
    if (!param.extrinsic_est_en) {
      point_this = lidar_r_wrt_imu * point_this + lidar_t_wrt_imu;
      Eigen::Matrix3d point_crossmat;
      point_crossmat << SKEW_SYM_MATRX(point_this);
      crossmat_list[i] = point_crossmat;
    }
  }
  if (!param.use_imu_as_input) {
    bool imu_upda_cov = false;  // set-only upstream as well
    (void)imu_upda_cov;
    effct_feat_num = 0;
    /**** point by point update ****/
    if (time_seq.size() > 0) {
      const double pcl_beg_time = measures.lidar_beg_time;
      idx = -1;
      for (k = 0; k < static_cast<int>(time_seq.size()); k++) {
        PointType& point_body = feats_down_body->points[idx + time_seq[k]];

        time_current = point_body.curvature / 1000.0 + pcl_beg_time;

        if (is_first_frame) {
          if (param.imu_en) {
            while (time_current > imu_next.stamp) {
              imu_deque.pop_front();
              if (imu_deque.empty()) break;
              imu_last = imu_next;
              imu_next = *imu_deque.front();
            }
            angvel_avr = imu_last.angular_vel;
            acc_avr = imu_last.linear_acc;
          }
          is_first_frame = false;
          imu_upda_cov = true;
          time_update_last = time_current;
          time_predict_last_const = time_current;
        }
        if (param.imu_en && !imu_deque.empty()) {
          const bool last_imu = imu_next.stamp == imu_deque.front()->stamp;
          while (imu_next.stamp < time_predict_last_const && !imu_deque.empty()) {
            if (!last_imu) {
              imu_last = imu_next;
              imu_next = *imu_deque.front();
              break;
            } else {
              imu_deque.pop_front();
              if (imu_deque.empty()) break;
              imu_last = imu_next;
              imu_next = *imu_deque.front();
            }
          }
          bool imu_comes = time_current > imu_next.stamp;
          while (imu_comes) {
            imu_upda_cov = true;
            angvel_avr = imu_next.angular_vel;
            acc_avr = imu_next.linear_acc;

            /*** covariance update ***/
            double dt = imu_next.stamp - time_predict_last_const;
            kf_output.predict(dt, q_output, input_in, true, false);
            time_predict_last_const = imu_next.stamp;  // big problem

            {
              double dt_cov = imu_next.stamp - time_update_last;

              if (dt_cov > 0.0) {
                time_update_last = imu_next.stamp;

                kf_output.predict(dt_cov, q_output, input_in, false, true);
                kf_output.update_iterated_dyn_share_IMU();
              }
            }
            imu_deque.pop_front();
            if (imu_deque.empty()) break;
            imu_last = imu_next;
            imu_next = *imu_deque.front();
            imu_comes = time_current > imu_next.stamp;
          }
        }

        double dt = time_current - time_predict_last_const;
        if (!param.prop_at_freq_of_imu) {
          double dt_cov = time_current - time_update_last;
          if (dt_cov > 0.0) {
            kf_output.predict(dt_cov, q_output, input_in, false, true);
            time_update_last = time_current;
          }
        }
        kf_output.predict(dt, q_output, input_in, true, false);
        time_predict_last_const = time_current;

        if (feats_down_size < 1) {
          logger->warn("No point, skip this scan!");
          idx += time_seq[k];
          continue;
        }
        if (!kf_output.update_iterated_dyn_share_modified()) {
          idx = idx + time_seq[k];
          continue;
        }

        for (int j = 0; j < time_seq[k]; j++) {
          PointType& point_body_j = feats_down_body->points[idx + j + 1];
          PointType& point_world_j = feats_down_world->points[idx + j + 1];
          point_body_to_world(point_body_j, point_world_j);
        }

        idx += time_seq[k];
      }
    } else {
      if (!imu_deque.empty()) {
        imu_last = imu_next;
        imu_next = *imu_deque.front();

        while (imu_next.stamp > time_current && ((imu_next.stamp < measures.lidar_beg_time + param.lidar_time_inte))) {
          if (is_first_frame) {
            {
              {
                while (imu_next.stamp < measures.lidar_beg_time + param.lidar_time_inte) {
                  imu_deque.pop_front();
                  if (imu_deque.empty()) break;
                  imu_last = imu_next;
                  imu_next = *imu_deque.front();
                }
              }
              break;
            }
            angvel_avr = imu_last.angular_vel;
            acc_avr = imu_last.linear_acc;

            imu_upda_cov = true;
            time_update_last = time_current;
            time_predict_last_const = time_current;

            is_first_frame = false;
          }
          time_current = imu_next.stamp;

          if (!is_first_frame) {
            double dt = time_current - time_predict_last_const;
            {
              double dt_cov = time_current - time_update_last;
              if (dt_cov > 0.0) {
                kf_output.predict(dt_cov, q_output, input_in, false, true);
                time_update_last = time_current;
              }
              kf_output.predict(dt, q_output, input_in, true, false);
            }

            time_predict_last_const = time_current;

            angvel_avr = imu_next.angular_vel;
            acc_avr = imu_next.linear_acc;
            kf_output.update_iterated_dyn_share_IMU();
            imu_deque.pop_front();
            if (imu_deque.empty()) break;
            imu_last = imu_next;
            imu_next = *imu_deque.front();
          } else {
            imu_deque.pop_front();
            if (imu_deque.empty()) break;
            imu_last = imu_next;
            imu_next = *imu_deque.front();
          }
        }
      }
    }
  } else {
    bool imu_prop_cov = false;  // set-only upstream as well
    (void)imu_prop_cov;
    effct_feat_num = 0;
    if (time_seq.size() > 0) {
      const double pcl_beg_time = measures.lidar_beg_time;
      idx = -1;
      for (k = 0; k < static_cast<int>(time_seq.size()); k++) {
        PointType& point_body = feats_down_body->points[idx + time_seq[k]];
        time_current = point_body.curvature / 1000.0 + pcl_beg_time;
        if (is_first_frame) {
          while (time_current > imu_next.stamp) {
            imu_deque.pop_front();
            if (imu_deque.empty()) break;
            imu_last = imu_next;
            imu_next = *imu_deque.front();
          }
          imu_prop_cov = true;

          is_first_frame = false;
          t_last = time_current;
          time_update_last = time_current;
          {
            input_in.gyro = imu_last.angular_vel;
            input_in.acc = imu_last.linear_acc;
            input_in.acc = input_in.acc * g_m_s2 / param.acc_norm;
          }
        }

        while (time_current > imu_next.stamp) {
          imu_deque.pop_front();

          input_in.gyro = imu_last.angular_vel;
          input_in.acc = imu_last.linear_acc;
          input_in.acc = input_in.acc * g_m_s2 / param.acc_norm;
          double dt = imu_last.stamp - t_last;

          double dt_cov = imu_last.stamp - time_update_last;
          if (dt_cov > 0.0) {
            kf_input.predict(dt_cov, q_input, input_in, false, true);
            time_update_last = imu_last.stamp;
          }
          kf_input.predict(dt, q_input, input_in, true, false);
          t_last = imu_last.stamp;
          imu_prop_cov = true;

          if (imu_deque.empty()) break;
          imu_last = imu_next;
          imu_next = *imu_deque.front();
        }

        double dt = time_current - t_last;
        t_last = time_current;

        if (!param.prop_at_freq_of_imu) {
          double dt_cov = time_current - time_update_last;
          if (dt_cov > 0.0) {
            kf_input.predict(dt_cov, q_input, input_in, false, true);
            time_update_last = time_current;
          }
        }
        kf_input.predict(dt, q_input, input_in, true, false);

        if (feats_down_size < 1) {
          logger->warn("No point, skip this scan!");
          idx += time_seq[k];
          continue;
        }
        if (!kf_input.update_iterated_dyn_share_modified()) {
          idx = idx + time_seq[k];
          continue;
        }

        for (int j = 0; j < time_seq[k]; j++) {
          PointType& point_body_j = feats_down_body->points[idx + j + 1];
          PointType& point_world_j = feats_down_world->points[idx + j + 1];
          point_body_to_world(point_body_j, point_world_j);
        }

        idx = idx + time_seq[k];
      }
    } else {
      if (!imu_deque.empty()) {
        imu_last = imu_next;
        imu_next = *imu_deque.front();
        while (imu_next.stamp > time_current && ((imu_next.stamp < measures.lidar_beg_time + param.lidar_time_inte))) {
          if (is_first_frame) {
            {
              {
                while (imu_next.stamp < measures.lidar_beg_time + param.lidar_time_inte) {
                  imu_deque.pop_front();
                  if (imu_deque.empty()) break;
                  imu_last = imu_next;
                  imu_next = *imu_deque.front();
                }
              }

              break;
            }
            imu_prop_cov = true;

            t_last = time_current;
            time_update_last = time_current;
            input_in.gyro = imu_last.angular_vel;
            input_in.acc = imu_last.linear_acc;
            input_in.acc = input_in.acc * g_m_s2 / param.acc_norm;

            is_first_frame = false;
          }
          time_current = imu_next.stamp;

          if (!is_first_frame) {
            double dt = time_current - t_last;

            double dt_cov = time_current - time_update_last;
            if (dt_cov > 0.0) {
              time_update_last = imu_next.stamp;
            }

            t_last = imu_next.stamp;

            input_in.gyro = imu_next.angular_vel;
            input_in.acc = imu_next.linear_acc;
            input_in.acc = input_in.acc * g_m_s2 / param.acc_norm;
            imu_deque.pop_front();
            if (imu_deque.empty()) break;
            imu_last = imu_next;
            imu_next = *imu_deque.front();
          } else {
            imu_deque.pop_front();
            if (imu_deque.empty()) break;
            imu_last = imu_next;
            imu_next = *imu_deque.front();
          }
        }
      }
    }
  }

  /*** key frame (replaces upstream publish_odometry) ***/
  emit_key_frame();

  /*** add the feature points to map ***/
  if (feats_down_size > 4) {
    map_incremental();
  }

  /*** save accumulation (replaces the pcd_save_en branch of upstream publish_frame_world) ***/
  if (param.save_map_en) {
    // Upstream copies x/y/z/intensity into fresh points; a default PointT zeroes the rest, and
    // the PCD output layer reads exactly those four fields.
    for (const PointType& p : feats_down_world->points) {
      PointType out;
      out.x = p.x;
      out.y = p.y;
      out.z = p.z;
      out.intensity = p.intensity;
      pcl_wait_save->points.emplace_back(out);
    }
  }
  return true;
}

void OdometryEstimation::emit_key_frame() {
  // Upstream /cloud_registered_body semantics: the undistorted (per-point-time) cloud mapped into
  // the IMU frame with the final state or fixed extrinsic.
  PointCloudT::Ptr cloud_body(new PointCloudT());
  cloud_body->resize(feats_undistort->size());
  for (int i = 0; i < static_cast<int>(feats_undistort->size()); i++) {
    point_body_lidar_to_imu(feats_undistort->points[i], cloud_body->points[i]);
  }

  auto frame = std::make_shared<KeyFrame>();
  frame->id = frame_counter++;
  frame->stamp = measures.lidar_beg_time;
  frame->frame_id = FrameId::IMU;
  if (!param.use_imu_as_input) {
    frame->T_world_imu.linear() = kf_output.x_.rot;
    frame->T_world_imu.translation() = kf_output.x_.pos;
    frame->v_world_imu = kf_output.x_.vel;
    frame->imu_bias.head<3>() = kf_output.x_.bg;
    frame->imu_bias.tail<3>() = kf_output.x_.ba;
  } else {
    frame->T_world_imu.linear() = kf_input.x_.rot;
    frame->T_world_imu.translation() = kf_input.x_.pos;
    frame->v_world_imu = kf_input.x_.vel;
    frame->imu_bias.head<3>() = kf_input.x_.bg;
    frame->imu_bias.tail<3>() = kf_input.x_.ba;
  }
  frame->cloud_imu = cloud_body;

  Callbacks::on_new_frame(frame);
}

void OdometryEstimation::map_incremental() {
  PointVector points_to_add;
  const int cur_pts = static_cast<int>(feats_down_world->size());
  points_to_add.reserve(cur_pts);

  for (size_t i = 0; i < static_cast<size_t>(cur_pts); ++i) {
    /* decide if need add to map */
    PointType& point_world = feats_down_world->points[i];
    if (!nearest_points[i].empty()) {
      const PointVector& points_near = nearest_points[i];

      const Eigen::Vector3f center =
        ((point_world.getVector3fMap() / param.filter_size_map_min).array().floor() + 0.5) * param.filter_size_map_min;
      bool need_add = true;
      for (int readd_i = 0; readd_i < static_cast<int>(points_near.size()); readd_i++) {
        const Eigen::Vector3f dis_2_center = points_near[readd_i].getVector3fMap() - center;
        if (
          fabs(dis_2_center.x()) < 0.5 * param.filter_size_map_min &&
          fabs(dis_2_center.y()) < 0.5 * param.filter_size_map_min &&
          fabs(dis_2_center.z()) < 0.5 * param.filter_size_map_min) {
          need_add = false;
          break;
        }
      }
      if (need_add) {
        points_to_add.emplace_back(point_world);
      }
    } else {
      points_to_add.emplace_back(point_world);
    }
  }
  ivox->AddPoints(points_to_add);
}

void OdometryEstimation::point_body_to_world(const PointType& pi_in, PointType& po) {
  const Eigen::Vector3d p_body(pi_in.x, pi_in.y, pi_in.z);

  Eigen::Vector3d p_global;
  if (param.extrinsic_est_en) {
    if (!param.use_imu_as_input) {
      p_global = kf_output.x_.rot * (kf_output.x_.offset_R_L_I * p_body + kf_output.x_.offset_T_L_I) + kf_output.x_.pos;
    } else {
      p_global = kf_input.x_.rot * (kf_input.x_.offset_R_L_I * p_body + kf_input.x_.offset_T_L_I) + kf_input.x_.pos;
    }
  } else {
    if (!param.use_imu_as_input) {
      p_global = kf_output.x_.rot * (lidar_r_wrt_imu * p_body + lidar_t_wrt_imu) + kf_output.x_.pos;
    } else {
      p_global = kf_input.x_.rot * (lidar_r_wrt_imu * p_body + lidar_t_wrt_imu) + kf_input.x_.pos;
    }
  }

  po.x = p_global(0);
  po.y = p_global(1);
  po.z = p_global(2);
  po.intensity = pi_in.intensity;
}

void OdometryEstimation::point_body_lidar_to_imu(const PointType& pi_in, PointType& po) {
  const Eigen::Vector3d p_body_lidar(pi_in.x, pi_in.y, pi_in.z);
  Eigen::Vector3d p_body_imu;
  if (param.extrinsic_est_en) {
    if (!param.use_imu_as_input) {
      p_body_imu = kf_output.x_.offset_R_L_I * p_body_lidar + kf_output.x_.offset_T_L_I;
    } else {
      p_body_imu = kf_input.x_.offset_R_L_I * p_body_lidar + kf_input.x_.offset_T_L_I;
    }
  } else {
    p_body_imu = lidar_r_wrt_imu * p_body_lidar + lidar_t_wrt_imu;
  }
  po.x = p_body_imu(0);
  po.y = p_body_imu(1);
  po.z = p_body_imu(2);
  po.intensity = pi_in.intensity;
}

void OdometryEstimation::h_model_input(
  state_input& s,
  Eigen::Matrix3d cov_p,
  Eigen::Matrix3d cov_R,
  esekfom::dyn_share_modified<double>& ekfom_data) {
  (void)cov_p;
  (void)cov_R;
  Eigen::Matrix<float, 4, 1> pabcd;
  pabcd.setZero();
  normvec->resize(time_seq[k]);
  int effect_num_k = 0;
  for (int j = 0; j < time_seq[k]; j++) {
    PointType& point_body_j = feats_down_body->points[idx + j + 1];
    PointType& point_world_j = feats_down_world->points[idx + j + 1];
    point_body_to_world(point_body_j, point_world_j);
    const Eigen::Vector3d p_body = pbody_list[idx + j + 1];
    const double p_norm = p_body.norm();
    {
      PointVector& points_near = nearest_points[idx + j + 1];
      ivox->GetClosestPoint(point_world_j, points_near, NUM_MATCH_POINTS);
      if ((points_near.size() < NUM_MATCH_POINTS)) {
        point_selected_surf[idx + j + 1] = false;
      } else {
        point_selected_surf[idx + j + 1] = false;
        if (esti_plane(pabcd, points_near, param.plane_thr)) {
          const float pd2 =
            fabs(pabcd(0) * point_world_j.x + pabcd(1) * point_world_j.y + pabcd(2) * point_world_j.z + pabcd(3));
          if (p_norm > param.match_s * pd2 * pd2) {
            point_selected_surf[idx + j + 1] = true;
            normvec->points[j].x = pabcd(0);
            normvec->points[j].y = pabcd(1);
            normvec->points[j].z = pabcd(2);
            normvec->points[j].intensity = pabcd(3);
            effect_num_k++;
          }
        }
      }
    }
  }
  if (effect_num_k == 0) {
    ekfom_data.valid = false;
    return;
  }
  ekfom_data.M_Noise = param.laser_point_cov;
  ekfom_data.h_x.resize(effect_num_k, 12);
  ekfom_data.h_x = Eigen::MatrixXd::Zero(effect_num_k, 12);
  ekfom_data.z.resize(effect_num_k);
  int m = 0;

  for (int j = 0; j < time_seq[k]; j++) {
    if (point_selected_surf[idx + j + 1]) {
      const Eigen::Vector3d norm_vec(normvec->points[j].x, normvec->points[j].y, normvec->points[j].z);

      if (param.extrinsic_est_en) {
        const Eigen::Vector3d p_body = pbody_list[idx + j + 1];
        Eigen::Matrix3d p_crossmat, p_imu_crossmat;
        p_crossmat << SKEW_SYM_MATRX(p_body);
        const Eigen::Vector3d point_imu = s.offset_R_L_I * p_body + s.offset_T_L_I;
        p_imu_crossmat << SKEW_SYM_MATRX(point_imu);
        const Eigen::Vector3d C(s.rot.transpose() * norm_vec);
        const Eigen::Vector3d A(p_imu_crossmat * C);
        const Eigen::Vector3d B(p_crossmat * s.offset_R_L_I.transpose() * C);
        ekfom_data.h_x.block<1, 12>(m, 0) << norm_vec(0), norm_vec(1), norm_vec(2), VEC_FROM_ARRAY(A),
          VEC_FROM_ARRAY(B), VEC_FROM_ARRAY(C);
      } else {
        const Eigen::Matrix3d point_crossmat = crossmat_list[idx + j + 1];
        const Eigen::Vector3d C(s.rot.transpose() * norm_vec);
        const Eigen::Vector3d A(point_crossmat * C);
        ekfom_data.h_x.block<1, 12>(m, 0) << norm_vec(0), norm_vec(1), norm_vec(2), VEC_FROM_ARRAY(A), 0.0, 0.0, 0.0,
          0.0, 0.0, 0.0;
      }
      ekfom_data.z(m) = -norm_vec(0) * feats_down_world->points[idx + j + 1].x -
                        norm_vec(1) * feats_down_world->points[idx + j + 1].y -
                        norm_vec(2) * feats_down_world->points[idx + j + 1].z - normvec->points[j].intensity;

      m++;
    }
  }
  effct_feat_num += effect_num_k;
}

void OdometryEstimation::h_model_output(
  state_output& s,
  Eigen::Matrix3d cov_p,
  Eigen::Matrix3d cov_R,
  esekfom::dyn_share_modified<double>& ekfom_data) {
  (void)cov_p;
  (void)cov_R;
  Eigen::Matrix<float, 4, 1> pabcd;
  pabcd.setZero();
  normvec->resize(time_seq[k]);
  int effect_num_k = 0;
  for (int j = 0; j < time_seq[k]; j++) {
    PointType& point_body_j = feats_down_body->points[idx + j + 1];
    PointType& point_world_j = feats_down_world->points[idx + j + 1];
    point_body_to_world(point_body_j, point_world_j);
    const Eigen::Vector3d p_body = pbody_list[idx + j + 1];
    const double p_norm = p_body.norm();
    {
      PointVector& points_near = nearest_points[idx + j + 1];

      ivox->GetClosestPoint(point_world_j, points_near, NUM_MATCH_POINTS);

      if ((points_near.size() < NUM_MATCH_POINTS)) {
        point_selected_surf[idx + j + 1] = false;
      } else {
        point_selected_surf[idx + j + 1] = false;
        if (esti_plane(pabcd, points_near, param.plane_thr)) {
          const float pd2 =
            fabs(pabcd(0) * point_world_j.x + pabcd(1) * point_world_j.y + pabcd(2) * point_world_j.z + pabcd(3));
          if (p_norm > param.match_s * pd2 * pd2) {
            point_selected_surf[idx + j + 1] = true;
            normvec->points[j].x = pabcd(0);
            normvec->points[j].y = pabcd(1);
            normvec->points[j].z = pabcd(2);
            normvec->points[j].intensity = pabcd(3);
            effect_num_k++;
          }
        }
      }
    }
  }
  if (effect_num_k == 0) {
    ekfom_data.valid = false;
    return;
  }
  ekfom_data.M_Noise = param.laser_point_cov;
  ekfom_data.h_x.resize(effect_num_k, 12);
  ekfom_data.h_x = Eigen::MatrixXd::Zero(effect_num_k, 12);
  ekfom_data.z.resize(effect_num_k);
  int m = 0;
  for (int j = 0; j < time_seq[k]; j++) {
    if (point_selected_surf[idx + j + 1]) {
      const Eigen::Vector3d norm_vec(normvec->points[j].x, normvec->points[j].y, normvec->points[j].z);
      if (param.extrinsic_est_en) {
        const Eigen::Vector3d p_body = pbody_list[idx + j + 1];
        Eigen::Matrix3d p_crossmat, p_imu_crossmat;
        p_crossmat << SKEW_SYM_MATRX(p_body);
        const Eigen::Vector3d point_imu = s.offset_R_L_I * p_body + s.offset_T_L_I;
        p_imu_crossmat << SKEW_SYM_MATRX(point_imu);
        const Eigen::Vector3d C(s.rot.transpose() * norm_vec);
        const Eigen::Vector3d A(p_imu_crossmat * C);
        const Eigen::Vector3d B(p_crossmat * s.offset_R_L_I.transpose() * C);
        ekfom_data.h_x.block<1, 12>(m, 0) << norm_vec(0), norm_vec(1), norm_vec(2), VEC_FROM_ARRAY(A),
          VEC_FROM_ARRAY(B), VEC_FROM_ARRAY(C);
      } else {
        const Eigen::Matrix3d point_crossmat = crossmat_list[idx + j + 1];
        const Eigen::Vector3d C(s.rot.transpose() * norm_vec);
        const Eigen::Vector3d A(point_crossmat * C);
        ekfom_data.h_x.block<1, 12>(m, 0) << norm_vec(0), norm_vec(1), norm_vec(2), VEC_FROM_ARRAY(A), 0.0, 0.0, 0.0,
          0.0, 0.0, 0.0;
      }
      ekfom_data.z(m) = -norm_vec(0) * feats_down_world->points[idx + j + 1].x -
                        norm_vec(1) * feats_down_world->points[idx + j + 1].y -
                        norm_vec(2) * feats_down_world->points[idx + j + 1].z - normvec->points[j].intensity;

      m++;
    }
  }
  effct_feat_num += effect_num_k;
}

void OdometryEstimation::h_model_imu_output(state_output& s, esekfom::dyn_share_modified<double>& ekfom_data) {
  std::memset(ekfom_data.satu_check, false, 6);
  ekfom_data.z_IMU.block<3, 1>(0, 0) = angvel_avr - s.omg - s.bg;
  ekfom_data.z_IMU.block<3, 1>(3, 0) = acc_avr * g_m_s2 / param.acc_norm - s.acc - s.ba;
  ekfom_data.R_IMU << param.imu_meas_omg_cov, param.imu_meas_omg_cov, param.imu_meas_omg_cov, param.imu_meas_acc_cov,
    param.imu_meas_acc_cov, param.imu_meas_acc_cov;
  if (param.check_satu) {
    if (fabs(angvel_avr(0)) >= 0.99 * param.satu_gyro) {
      ekfom_data.satu_check[0] = true;
      ekfom_data.z_IMU(0) = 0.0;
    }

    if (fabs(angvel_avr(1)) >= 0.99 * param.satu_gyro) {
      ekfom_data.satu_check[1] = true;
      ekfom_data.z_IMU(1) = 0.0;
    }

    if (fabs(angvel_avr(2)) >= 0.99 * param.satu_gyro) {
      ekfom_data.satu_check[2] = true;
      ekfom_data.z_IMU(2) = 0.0;
    }

    if (fabs(acc_avr(0)) >= 0.99 * param.satu_acc) {
      ekfom_data.satu_check[3] = true;
      ekfom_data.z_IMU(3) = 0.0;
    }

    if (fabs(acc_avr(1)) >= 0.99 * param.satu_acc) {
      ekfom_data.satu_check[4] = true;
      ekfom_data.z_IMU(4) = 0.0;
    }

    if (fabs(acc_avr(2)) >= 0.99 * param.satu_acc) {
      ekfom_data.satu_check[5] = true;
      ekfom_data.z_IMU(5) = 0.0;
    }
  }
}

}  // namespace pointlio
}  // namespace asuka
