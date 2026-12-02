#pragma once

// Port of Point-LIO src/preprocess.{h,cpp}, live paths only (branch point-lio-with-grid-map,
// 4b86a46). Not ported (dead upstream code): the LOAM feature pipeline (give_feature / plane_judge
// / small_plane / edge_jump_judge / pub_func / pl_buff / pl_corn / orgtype) has no callers on this
// branch, and the process_cut_frame_* pair is unreachable (cut_frame_init is never assigned).
//
// asuka input-format mapping (the three asuka::CloudPreprocess overloads):
// - LivoxCustomPoint -> avia_handler verbatim (curvature = offset_time / 1e6f, ms).
// - LivoxPoint       -> the same avia algorithm; curvature is computed from the per-point absolute
//   nanosecond timestamps as offset_time := (int64)timestamp - (int64)first_point_timestamp,
//   then the identical uint32 -> float division, so the ms offsets are bit-identical to the
//   CustomMsg path (liantiao timestamps are 256 ns aligned integers).
// - RobosensePoint   -> hesai_handler verbatim (curvature = (timestamp - first) * time_unit_scale).
//
// Upstream quirks preserved: the duplicate-point filter compares each point against pl_full[i-1]
// (the previous RAW index, which is zero when the previous point was filtered out), and the
// det_range clamp uses the Preprocess constructor value (the readParameters DET_RANGE global is
// never propagated into the preprocessor upstream).

#include <memory>
#include <vector>

#include <pcl/point_cloud.h>
#include <spdlog/spdlog.h>

#include <asuka/core/cloud_preprocess.hpp>
#include <asuka/core/types.hpp>
#include <asuka/modules/pointlio/common_lib.hpp>

namespace asuka {
namespace pointlio {

enum LidarType { AVIA = 1, VELO16 = 2, OUST64 = 3, HESAIxt32 = 4 };
enum TimeUnit { SEC = 0, MS = 1, US = 2, NS = 3 };

class CloudPreprocess : public asuka::CloudPreprocess {
public:
  CloudPreprocess();

  PointCloudT::Ptr preprocess(double stamp, const pcl::PointCloud<LivoxPoint>::ConstPtr& raw) override;
  PointCloudT::Ptr preprocess(double stamp, const pcl::PointCloud<RobosensePoint>::ConstPtr& raw) override;
  PointCloudT::Ptr preprocess(double stamp, const pcl::PointCloud<LivoxCustomPoint>::ConstPtr& raw) override;

  // Upstream exposes these to readParameters; asuka loads them in the constructor instead.
  int point_filter_num{1};
  int N_SCANS{6};
  int SCAN_RATE{10};
  int time_unit{MS};
  double blind{0.01};

private:
  void avia_handler(const pcl::PointCloud<LivoxCustomPoint>::ConstPtr& msg);
  void avia_handler_livox_point(const pcl::PointCloud<LivoxPoint>::ConstPtr& raw);
  void hesai_handler(const pcl::PointCloud<RobosensePoint>::ConstPtr& raw);

  PointCloud pl_full;  // per-scan raw-indexed buffer; the avia dedupe anchors on pl_full[i-1]
  PointCloud pl_surf;
  double det_range{1000.0};  // Preprocess() constructor value; the upstream param never reaches here
  float time_unit_scale{1.0f};

  std::shared_ptr<spdlog::logger> logger{nullptr};
};

}  // namespace pointlio
}  // namespace asuka
