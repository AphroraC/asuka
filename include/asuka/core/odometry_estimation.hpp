#pragma once

#include <memory>
#include <string>

#include <asuka/core/cloud_preprocess.hpp>
#include <asuka/core/types.hpp>

namespace asuka {

class OdometryEstimation {
public:
  virtual ~OdometryEstimation() = default;

  virtual void insert_imu(const ImuData::ConstPtr& imu) = 0;
  virtual void insert_frame(double stamp, const PointCloudT::ConstPtr& cloud) = 0;

  virtual void insert_image(const ImageData::ConstPtr& image) = 0;

  virtual int workload() const = 0;
  virtual void stop() = 0;
  virtual PointCloudT::Ptr save_map() = 0;
  virtual bool process_once() = 0;

  virtual std::shared_ptr<CloudPreprocess> cloud_preprocess() = 0;

  // Constraints a frontend imposes on the ROS-layer input conditioning applied
  // in AsukaROS (config_ros: acc_scale / acc_threshold / imu_time_offset /
  // time_offset_lidar_to_imu). Unconstrained by default -- fastlio and fastlivo
  // renormalize the specific force internally and accept any unit convention. A
  // frontend that must consume raw, unscaled samples (pointlio divides by
  // acc_norm itself) reports its required values; AsukaROS throws at
  // construction when the loaded config_ros disagrees, turning a silent unit
  // mismatch into a startup error. See docs/odometry.md (pointlio section).
  struct RosInputConstraints {
    bool constrained{false};
    double acc_scale{1.0};
    double acc_threshold{0.0};
    double imu_time_offset{0.0};
    double time_offset_lidar_to_imu{0.0};
  };

  virtual RosInputConstraints ros_constraints() const = 0;

  static std::shared_ptr<OdometryEstimation> load_module(const std::string& so_name);

  static std::shared_ptr<OdometryEstimation> load_configured();

protected:
  OdometryEstimation() = default;
};

extern "C" OdometryEstimation* create_odometry_estimation();

}  // namespace asuka
